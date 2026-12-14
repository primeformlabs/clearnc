//! 3-Axis Milling flavor compiler: lowers validated ClearNC mill_3axis setups into MotionPlan.
//! Automatically preserves climb-milling traversal order across mirror_x / mirror_y transforms,
//! generates smooth rounded-corner polylines (`corner_rad`), full interior pocket clearing with
//! island avoidance, and outer-profile stock clearing.

use std::collections::HashMap;
use std::f64::consts::PI;

use serde_json::json;

use crate::expander::{EvalVal, EvaluatedContour, ExpandedOp, ExpandedProgram, Transform2D};
use crate::geom2d::{
    contour_is_pre_offset, contour_to_polygon, offset_polygon, polygon_bounds,
};
use crate::motion::{MotionPlan, Move, SetupMotion, SoftJawSpec};
use crate::units::Dimension;
use crate::validator::{
    drill_point_cone_height_mm, parse_iso_metric, program_uses_mill_referencing,
    resolve_explicit_depth_ref, resolve_length_ref, resolve_mill_comp_mode, resolve_op_points,
    LatheDepthRef, MillCompMode, MillLengthRef,
};

const CORNER_ARC_SEGS: usize = 8;
const CIRCLE_SEGS: usize = 32;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PickupMode {
    Manual,
    GuidedMacro,
    Probe,
}

impl PickupMode {
    pub fn resolve(pickup_mode: Option<&str>, has_probe: Option<bool>) -> Self {
        match pickup_mode.map(|s| s.trim().to_ascii_lowercase()).as_deref() {
            Some("probe" | "with_probe" | "auto_probe") => Self::Probe,
            Some("guided_macro" | "guided" | "macro") => Self::GuidedMacro,
            Some("manual" | "manual_pickup") => Self::Manual,
            _ => {
                if has_probe.unwrap_or(false) {
                    Self::Probe
                } else {
                    Self::Manual
                }
            }
        }
    }
}

pub fn compile_mill3(prog: &ExpandedProgram) -> MotionPlan {
    compile_mill3_with_pickup_mode(prog, PickupMode::Manual)
}

pub fn compile_mill3_with_options(prog: &ExpandedProgram, has_probe: bool) -> MotionPlan {
    compile_mill3_with_pickup_mode(
        prog,
        if has_probe { PickupMode::Probe } else { PickupMode::Manual },
    )
}

pub fn compile_mill3_with_pickup_mode(prog: &ExpandedProgram, pickup_mode: PickupMode) -> MotionPlan {
    compile_mill3_with_initial_cut_z(prog, pickup_mode, 0.0)
}

pub(crate) fn compile_mill3_with_initial_cut_z(
    prog: &ExpandedProgram,
    pickup_mode: PickupMode,
    initial_deepest_cut_z: f64,
) -> MotionPlan {
    let has_probe = pickup_mode == PickupMode::Probe;
    let is_guided = pickup_mode == PickupMode::GuidedMacro;
    let uses_phase3_ref = program_uses_mill_referencing(prog);
    let stock_dims = stock_xyz(&prog.stock);
    let mut tools_used = Vec::new();
    let mut setups = Vec::new();
    let mut published_datum_xy: HashMap<String, (crate::motion::Mat3i, f64, f64)> = HashMap::new();
    let mut published_datum_bounds: HashMap<String, (crate::motion::Mat3i, f64, f64, f64, f64)> = HashMap::new();
    let mut prev_mill3_stock: HashMap<usize, crate::op2_stock_clip::Mill3SetupStockState> = HashMap::new();
    let mut machined_faces: HashMap<&'static str, usize> = HashMap::new();
    // Cumulative full-face material removed per canonical Op-1 face (+X,-X,+Y,-Y,+Z,-Z)
    // so side-rotated setups (Op 2/3/4) know the exact remaining stock XY footprint and
    // skip facing passes over air previously removed in earlier setups.
    let mut faced_by_face = [0.0f64; 6];
    let face_axis_idx = |axis: &str| -> usize {
        match crate::motion::normalize_axis_label(axis) {
            "+X" => 0,
            "-X" => 1,
            "+Y" => 2,
            "-Y" => 3,
            "+Z" => 4,
            _ => 5,
        }
    };
    let setup_orientations = crate::motion::resolve_setup_orientations(&prog.setups);
    // Unified 3D IPW (In-Process Workpiece) block maintained across multi-axis 3-axis setups
    // (when any 90° side-rotated setup exists on block stock) so Op 2/3/4 pockets skip pure-air
    // Z-levels and concentric roughing rings already carved away by earlier setups.
    let has_side_setup_for_ipw = prog.setups.len() >= 2
        && prog
            .stock
            .get("form")
            .and_then(EvalVal::as_str)
            .map_or(true, |f| f.eq_ignore_ascii_case("block"))
        && setup_orientations.iter().any(|o| {
            matches!(o.declared_axis, "+X" | "-X" | "+Y" | "-Y")
                || matches!(
                    o.flip_mode,
                    "stand_left_up" | "stand_right_up" | "stand_front_up" | "stand_back_up"
                )
        });
    let mut ipw_vol_block: Option<crate::volumetric_mill3::VolumetricBlock3D> =
        if has_side_setup_for_ipw && stock_dims.0 > 1.0 && stock_dims.1 > 1.0 && stock_dims.2 > 1.0 {
            Some(crate::volumetric_mill3::VolumetricBlock3D::new_with_max_axis(
                stock_dims.0,
                stock_dims.1,
                stock_dims.2,
                72,
            ))
        } else {
            None
        };

    for (setup_pos, setup) in prog.setups.iter().enumerate() {
        let retract_z = q_or(setup.safety.get("retract_z"), 25.0);
        let base_clearance_z = q_or(setup.safety.get("clearance_z"), 2.0);
        let raised_stage_top_z = crate::workholding_stages::setup_stage_initial_surface(prog, setup)
            .map_or(0.0, |s| s.max_initial_z.max(0.0));
        let mut clearance_z = if raised_stage_top_z > 1e-4 {
            (raised_stage_top_z + base_clearance_z).min(retract_z)
        } else {
            base_clearance_z
        };
        let cut_dir = setup
            .safety
            .get("cut_direction")
            .and_then(EvalVal::as_str)
            .unwrap_or("climb");
        let safety_optional_stop = setup
            .safety
            .get("optional_stop")
            .and_then(EvalVal::as_bool)
            .unwrap_or(false);
        let resolved_ori = setup_orientations.get(setup_pos);
        let flip_mode = resolved_ori
            .map(|o| o.flip_mode)
            .unwrap_or_else(|| {
                crate::motion::normalize_flip_mode_or_default(
                    setup.workholding.get("flip").and_then(EvalVal::as_str),
                )
            });
        let cur_rot = resolved_ori
            .map(|o| o.rot)
            .unwrap_or(crate::motion::MAT3I_IDENTITY);
        let cur_rot_inv = crate::motion::mat3i_transpose(cur_rot);
        // Stock extents along this setup's own X/Y (face_mill passes, datum pickup positions, stock
        // roughing offsets): on a side setup they are not the Op 1 X/Y.
        let (sx, sy, sz_local) = crate::motion::setup_local_extents(cur_rot, stock_dims);
        let setup_fmap = crate::motion::SetupFaceMapping::from_rot(cur_rot);
        let rem_pos_x = faced_by_face[face_axis_idx(setup_fmap.right)].max(0.0);
        let rem_neg_x = faced_by_face[face_axis_idx(setup_fmap.left)].max(0.0);
        let rem_pos_y = faced_by_face[face_axis_idx(setup_fmap.fixed_jaw)].max(0.0);
        let rem_neg_y = faced_by_face[face_axis_idx(setup_fmap.movable_jaw)].max(0.0);
        let carried_sx = (sx - rem_neg_x - rem_pos_x).max(1.0);
        let carried_sy = (sy - rem_neg_y - rem_pos_y).max(1.0);
        let carried_xy_offset = (
            0.5 * (rem_neg_x - rem_pos_x),
            0.5 * (rem_neg_y - rem_pos_y),
        );
        let datum_frame = crate::datum_frame::resolve_mill3_xy_datum(prog, setup);
        let visual_margin_mm = datum_frame.visual_margin_mm;
        // Build setup-local 3D IPW frame (internal stock-center XY, raw top Z) so we can
        // snapshot prior setups' 3D carved void for air-cut trimming and carve this setup's cuts.
        let setup_raw_z_top = resolve_setup_raw_z_top(prog, setup, cur_rot, &setup_orientations);
        let ipw_vol_frame = ipw_vol_block.as_ref().map(|vb| {
            crate::volumetric_mill3::SetupFrame3D::new(vb.raw_dims, cur_rot, setup_raw_z_top)
        });
        let mut op2_stock_clip = crate::op2_stock_clip::clip_mill3_op2_stock(
            &prev_mill3_stock,
            setup,
            resolved_ori,
            sz_local,
        );
        if setup.index >= 2 {
            if let (Some(vb), Some(frame)) = (ipw_vol_block.as_ref(), ipw_vol_frame) {
                let grid = vb.snapshot_query(frame);
                if let Some(ref mut clip) = op2_stock_clip {
                    clip.vol_grid = Some(grid);
                } else {
                    let from_idx = resolved_ori.and_then(|o| o.from_setup).unwrap_or(1);
                    op2_stock_clip = Some(crate::op2_stock_clip::Mill3Op2StockClip::from_vol_grid(
                        from_idx, grid,
                    ));
                }
            }
        }

        let multi_work_offsets = crate::datum_frame::resolve_setup_work_offsets(setup);
        let station_order = crate::datum_frame::resolve_station_order(setup);
        let mut setup_work_offset = if let Some(first_wo) = multi_work_offsets.first() {
            first_wo.clone()
        } else {
            setup
                .datum
                .get("work_offset")
                .and_then(EvalVal::as_str)
                .filter(|s| !s.is_empty())
                .map(str::to_string)
                .unwrap_or_else(|| format!("G{}", 53 + setup.index))
        };
        for st in &setup.steps {
            for op in &st.ops {
                if matches!(op.kind.as_str(), "datum_pickup" | "locate_datum") {
                    if let Some(wo) = op.fields.get("work_offset").and_then(EvalVal::as_str) {
                        if !wo.is_empty()
                            && setup.datum.get("work_offset").is_none()
                            && multi_work_offsets.is_empty()
                        {
                            setup_work_offset = wo.to_string();
                        }
                    }
                }
            }
        }

        let mut moves = Vec::new();
        let mut active_tool: Option<String> = None;
        let mut at_z_home = true;
        let mut last_spindle_rpm: Option<f64> = None;
        let mut last_coolant: Option<String> = None;
        // Tracks `(leave_w_mm, z_top_mm, z_bot_mm)` of completed `profile_outside` passes per
        // `(contour_name, stage_index_opt)` so sequential radial roughing passes step strictly
        // monotonically inward within each workholding stage and Z-interval. Global `None` is ONLY
        // written when an unfiltered full-coverage op finishes all stages — single-stage / stage-filtered
        // ops (`stages: ["1A"]` / `skip_stages`) never suppress another stage's roughing (Issue #45 Bug #1).
        let mut outer_profile_cleared: HashMap<(String, Option<usize>), Vec<(f64, f64, f64)>> =
            HashMap::new();
        // Issue #45 #4: Track stage-clipped `pocket`/`rest_pocket` XY cutting centerlines
        // per `(contour_name, transform_sig, stage_idx)` so subsequent split `profile_inside`
        // finish passes never overrun the preceding stage's roughed pocket boundary and always
        // plunge in open air inside the roughed interior.
        let mut stage_pocket_cleared_segs: HashMap<(String, [i64; 7], usize), Vec<StagePocketClearedZone>> =
            HashMap::new();
        // PR #51 H1: Track actually-finished arc-length coverage bins per split `profile_inside`
        // ring `(contour_name, transform_sig, leave_w_um, z_top_um, z_bot_um, ring_idx)` after
        // pocket-clearance clipping & arc lead-in/out trimming so Stage k+1 inherits any shortened
        // seam wall and guarantees 100% continuous wall coverage with zero unmachined ridge.
        let mut split_inside_wall_covered: HashMap<(String, [i64; 7], i64, i64, i64, usize), Vec<bool>> =
            HashMap::new();
        // Issue #46 #3: Track consecutive compatible split `profile_outside` ops (same tool,
        // contour, stage, coolant, transform) so their clusters reorder into region-first order
        // (finish Left/Rear rough + finish completely before making one jump to Right/Front).
        let mut cross_op_profile_run: Option<CrossOpProfileRun> = None;
        // Pre-drilled pilot holes in this setup: (x, y, dia, z_top, full_dia_z_bottom)
        let mut drilled_pilots: Vec<(f64, f64, f64, f64, f64)> = Vec::new();
        // Per-setup exact 2D remaining-stock tracker for stock-aware rest machining
        let mut rest_stock = crate::rest_stock2d::RestStock2D::new();
        let mut op2_extra_cleared: Vec<crate::rest_stock2d::ClearedRecord> = Vec::new();
        let mut setup_face_from_max: Option<f64> = None;
        let mut setup_face_to_min: Option<f64> = None;
        // Issue #41: When profile-aware `face_mill` trims unused outer scrap margins,
        // track `(trimmed_bounds, uncut_rim_top_z)` so downstream `profile_outside` roughing
        // automatically raises its `z_top` to `uncut_rim_top_z` and never plunges/rapids into
        // the unfaced outer rim.
        let mut trimmed_face_rim: Option<((f64, f64, f64, f64), f64)> = None;
        // Cache one consistent profile-aware face_mill trim plan per logical multi-stage face_mill op
        // (keyed by source span `(line, col)`) so Stage 1A and Stage 1B share identical Y-row grids.
        let mut ms_face_trim_cache: HashMap<(usize, usize), Option<ProfileAwareFacePlan>> =
            HashMap::new();
        let mut deepest_emitted_cut_z: f64 = initial_deepest_cut_z;
        let setup_has_clamps = setup.workholding.get("clamps").is_some()
            || setup.workholding.get("keep_out").is_some()
            || setup.workholding.get("stages").is_some();
        let jaw_top_z: Option<f64> = q_opt(setup.workholding.get("jaw_top_z"));
        let mut active_clamps: Vec<crate::workholding_stages::StageClamp> = {
            if let Some(cfg) = crate::workholding_stages::extract_stage_config_for_setup(setup) {
                let start_idx = setup
                    .workholding
                    .get("_ms_start_stage")
                    .and_then(EvalVal::as_qty)
                    .map(|q| q.value.round() as usize)
                    .unwrap_or(0);
                cfg.stages
                    .get(start_idx)
                    .or_else(|| cfg.stages.first())
                    .map(|s| s.clamps.clone())
                    .unwrap_or_default()
            } else {
                match setup.workholding.get("keep_out").or_else(|| setup.workholding.get("clamps")) {
                    Some(EvalVal::List(items)) => items
                        .iter()
                        .enumerate()
                        .filter_map(|(ci, v)| crate::workholding_stages::parse_clamp_eval(v, ci))
                        .collect(),
                    _ => Vec::new(),
                }
            }
        };
        let mut cur_setup_datums: HashMap<String, (f64, f64)> = HashMap::new();
        let mut cur_setup_datum_bounds: HashMap<String, (f64, f64, f64, f64)> = HashMap::new();
        let mut setup_uses_g68 = false;
        let mut inprocess_probe_loop_counter: usize = 0;
        let mut contour_cut_snapshots: HashMap<String, crate::inprocess_probe::ContourCutSnapshot> =
            HashMap::new();

        // Track pocket->islands & island->pocket relationships in this setup so
        // `profile_inside` preserves islands and `profile_outside` on an island
        // updates the parent pocket instead of overwriting `outer_profile`.
        let mut pocket_islands: HashMap<String, Vec<String>> = HashMap::new();
        let mut island_parent: HashMap<String, String> = HashMap::new();
        for st in &setup.steps {
            for op in &st.ops {
                if matches!(op.kind.as_str(), "pocket" | "rest_pocket") {
                    if let Some(bname) = op.fields.get("boundary").and_then(EvalVal::as_str) {
                        if let Some(EvalVal::List(isl_list)) = op.fields.get("islands") {
                            let names: Vec<String> = isl_list
                                .iter()
                                .filter_map(|v| v.as_str().map(str::to_string))
                                .collect();
                            if !names.is_empty() {
                                for n in &names {
                                    island_parent.insert(n.clone(), bname.to_string());
                                }
                                pocket_islands.insert(bname.to_string(), names);
                            }
                        }
                    }
                }
            }
        }

        // Automatic pre-cut confirmation pause for Setup 2+ when cutting precedes
        // `locate_datum` / `datum_pickup` (e.g. facing off a raw carrier tab before
        // exposing datum slots/bores) and no explicit pause/reclamp precedes the first cut.
        let is_subsequent_setup =
            setup.index > 1 || setup.workholding.get("from_setup").is_some();
        let declared_axis = resolved_ori
            .map(|o| o.declared_axis)
            .unwrap_or_else(|| crate::motion::normalize_axis_label(&setup.orientation));
        let is_side_face_setup = crate::motion::is_side_axis(declared_axis);
        let mut side_reorient_header_notes: Vec<String> = Vec::new();
        let mut side_reorient_checklist: Vec<String> = Vec::new();
        if is_side_face_setup && is_subsequent_setup {
            let faces = crate::motion::SetupFaceMapping::from_rot(cur_rot);
            let annotate_face = |ax: &'static str| -> String {
                let base = crate::motion::SetupFaceMapping::face_name(ax);
                if let Some(&prev_op) = machined_faces.get(ax) {
                    format!("{base} [OP {prev_op} MACHINED]")
                } else {
                    base.to_string()
                }
            };
            let wh_type = setup
                .workholding
                .get("type")
                .and_then(EvalVal::as_str)
                .unwrap_or("vise");
            let (wh_label, support_label, ref_wall_label) = match wh_type {
                "angle_plate" => ("angle plate", "angle plate base", "angle plate vertical face (+Y)"),
                "soft_jaws" => ("soft jaws", "soft-jaw step", "fixed soft jaw (+Y)"),
                _ => ("vise", "parallels", "fixed jaw (+Y)"),
            };
            let up_desc = annotate_face(faces.up);
            let down_desc = annotate_face(faces.down);
            let fixed_desc = annotate_face(faces.fixed_jaw);
            let mov_desc = annotate_face(faces.movable_jaw);
            let left_desc = annotate_face(faces.left);
            let right_desc = annotate_face(faces.right);

            side_reorient_header_notes.push(format!(
                "SIDE-FACE RE-ORIENTATION: STAND {up_desc} UP | REST {down_desc} ON {}",
                support_label.to_ascii_uppercase()
            ));
            side_reorient_header_notes.push(format!(
                "FIXTURE FACES: {}={fixed_desc} | MOVABLE(-Y)={mov_desc} | LEFT(-X)={left_desc} | RIGHT(+X)={right_desc}",
                ref_wall_label.to_ascii_uppercase()
            ));
            side_reorient_header_notes.push(format!(
                "ROTATED STOCK: X={sx:.3} Y={sy:.3} Z={sz_local:.3} MM"
            ));

            side_reorient_checklist.push(format!(
                "1. Stand part so {up_desc} points UP (+Z spindle); rest {down_desc} flat on {support_label}"
            ));
            side_reorient_checklist.push(format!(
                "2. Clamp in {wh_label}: seat {fixed_desc} against {ref_wall_label} (left -X: {left_desc}, right +X: {right_desc})"
            ));
            side_reorient_checklist.push(format!(
                "3. Verify rotated stock X={sx:.2} Y={sy:.2} Z={sz_local:.2}mm and set {setup_work_offset} X0/Y0/Z0"
            ));
            side_reorient_checklist.push(format!(
                "4. Confirm {setup_work_offset} active and press Cycle Start to cut Op {}",
                setup.index
            ));
        }
        if is_subsequent_setup {
            let mut saw_explicit_pause_before_cut = false;
            let mut saw_datum_before_cut = false;
            let mut saw_cut_before_datum = false;
            let mut first_later_datum_op: Option<&ExpandedOp> = None;
            'scan_pre_cut: for st in &setup.steps {
                for op in &st.ops {
                    if !saw_cut_before_datum {
                        if matches!(op.kind.as_str(), "locate_datum" | "datum_pickup") {
                            saw_datum_before_cut = true;
                            break 'scan_pre_cut;
                        }
                        if matches!(
                            op.kind.as_str(),
                            "reclamp" | "clamp_swap" | "operator_stop" | "pause"
                        ) {
                            saw_explicit_pause_before_cut = true;
                        } else if !matches!(op.kind.as_str(), "dwell" | "check_tool") {
                            saw_cut_before_datum = true;
                        }
                    } else if matches!(op.kind.as_str(), "locate_datum" | "datum_pickup") {
                        first_later_datum_op = Some(op);
                        break 'scan_pre_cut;
                    }
                }
            }
            if saw_cut_before_datum && !saw_explicit_pause_before_cut {
                if let Some(later_datum_op) = first_later_datum_op {
                    let raw_flip = setup
                        .workholding
                        .get("flip")
                        .and_then(EvalVal::as_str)
                        .map(str::trim)
                        .filter(|s| !s.is_empty() && !s.eq_ignore_ascii_case("none"));
                    let wh_type = setup
                        .workholding
                        .get("type")
                        .and_then(EvalVal::as_str)
                        .unwrap_or("");
                    let (later_rot_kind, later_rot_datum) =
                        match later_datum_op.fields.get("rotation") {
                            Some(EvalVal::Call { name, kwargs, .. }) => (
                                name.as_str(),
                                kwargs
                                    .get("datum")
                                    .or_else(|| kwargs.get("datum_a"))
                                    .and_then(EvalVal::as_str)
                                    .unwrap_or(""),
                            ),
                            Some(v) => (v.as_str().unwrap_or(""), ""),
                            None => ("", ""),
                        };
                    let uses_fixed_jaw = later_rot_kind == "fixed_jaw";

                    let flip_phrase = raw_flip.map(|f| {
                        let clean = f.replace('_', " ").to_ascii_uppercase();
                        if clean.starts_with("FLIP ") {
                            clean
                        } else {
                            format!("FLIP {clean}")
                        }
                    });
                    let seat_clause = if wh_type == "vise" || uses_fixed_jaw {
                        if !later_rot_datum.is_empty() {
                            format!(
                                " in vise (seat {} flat against fixed jaw)",
                                later_rot_datum
                            )
                        } else {
                            " in vise (seat finished wall flat against fixed jaw)".to_string()
                        }
                    } else if !wh_type.is_empty() {
                        format!(" in {}", wh_type.replace('_', " "))
                    } else {
                        String::new()
                    };
                    let step1_line = if let Some(fp) = flip_phrase {
                        format!(
                            "1. {fp} & clamp workpiece for Op {}{seat_clause}",
                            setup.index
                        )
                    } else {
                        format!(
                            "1. Clamp workpiece for Op {}{seat_clause}",
                            setup.index
                        )
                    };

                    let (later_z_kind, later_z_kw) = match later_datum_op.fields.get("z") {
                        Some(EvalVal::Call { name, kwargs, .. }) => (name.as_str(), Some(kwargs)),
                        Some(v) => (v.as_str().unwrap_or(""), None),
                        None => ("", None),
                    };
                    let later_uses_parallels = matches!(
                        later_z_kind,
                        "parallels" | "parallels_top" | "parallels_z" | "parallels_plus_height"
                    ) || setup.workholding.get("parallels_top_z").is_some();
                    let parallels_h = later_z_kw
                        .and_then(|kw| {
                            q_opt(kw.get("part_thickness"))
                                .or_else(|| q_opt(kw.get("height")))
                                .or_else(|| q_opt(kw.get("top_z")).map(f64::abs))
                                .or_else(|| q_opt(kw.get("z")).map(f64::abs))
                        })
                        .or_else(|| q_opt(setup.datum.get("part_thickness")))
                        .or_else(|| q_opt(setup.workholding.get("parallels_top_z")).map(f64::abs))
                        .unwrap_or(0.0);
                    let step2_line = if later_uses_parallels && parallels_h > 1e-3 {
                        format!(
                            "2. Set {setup_work_offset} Z0 BEFORE cutting: touch parallels top -> set {setup_work_offset} Z0 = parallels + {parallels_h:.3}mm"
                        )
                    } else {
                        format!(
                            "2. Set {setup_work_offset} Z0 BEFORE cutting (confirm Z0 = finished top face)"
                        )
                    };
                    let step3_line = format!(
                        "3. Rough-center {setup_work_offset} X0/Y0 on stock (precision XY pickup will pause after preliminary cut)"
                    );
                    let step4_line = format!(
                        "4. Confirm {setup_work_offset} active and press Cycle Start to begin Step 1"
                    );
                    let pre_cut_checklist = if !side_reorient_checklist.is_empty() {
                        let mut combined = side_reorient_checklist.clone();
                        combined.push(step2_line);
                        combined.push(step3_line);
                        combined
                    } else {
                        vec![step1_line, step2_line, step3_line, step4_line]
                    };
                    let pre_cut_reason = format!(
                        "OP {} PRE-CUT SETUP: CLAMP & SET {} Z0 BEFORE STEP 1",
                        setup.index, setup_work_offset
                    );
                    moves.push(Move {
                        setup_title: setup.title.clone(),
                        step_index: 0,
                        step_title: format!("Op {} Pre-Cut Setup Confirmation", setup.index),
                        op_kind: "setup_pre_cut_pause".into(),
                        kind: "pause".into(),
                        source_line: setup
                            .steps
                            .first()
                            .and_then(|s| s.ops.first())
                            .map(|o| o.span.line)
                            .unwrap_or(0),
                        meta: json!({
                            "setup_pre_cut_pause": true,
                            "work_offset": setup_work_offset,
                            "reason": pre_cut_reason,
                            "checklist": pre_cut_checklist,
                        }),
                        ..Default::default()
                    });
                    at_z_home = true;
                    last_spindle_rpm = None;
                    last_coolant = None;
                } else if is_side_face_setup && !saw_datum_before_cut {
                    let suppress_pause = setup
                        .workholding
                        .get("pause")
                        .and_then(EvalVal::as_str)
                        .is_some_and(|p| p.eq_ignore_ascii_case("none"));
                    if !suppress_pause {
                        let reorient_reason = format!(
                            "OP {} SIDE-FACE RE-ORIENTATION: STAND {} UP & VERIFY {}",
                            setup.index, declared_axis, setup_work_offset
                        );
                        moves.push(Move {
                            setup_title: setup.title.clone(),
                            step_index: 0,
                            step_title: format!("Op {} Side-Face Re-Orientation", setup.index),
                            op_kind: "setup_reorient_pause".into(),
                            kind: "pause".into(),
                            source_line: setup
                                .steps
                                .first()
                                .and_then(|s| s.ops.first())
                                .map(|o| o.span.line)
                                .unwrap_or(setup.span.line),
                            meta: json!({
                                "setup_reorient_pause": true,
                                "work_offset": setup_work_offset,
                                "reason": reorient_reason,
                                "checklist": side_reorient_checklist,
                            }),
                            ..Default::default()
                        });
                        at_z_home = true;
                        last_spindle_rpm = None;
                        last_coolant = None;
                    }
                }
            }
        }

        let mut prev_step_already_done = false;
        let mut any_active_step = false;
        for (step_idx_in_setup, step) in setup.steps.iter().enumerate() {
            let step_already_done = step.already_done
                || (!step.ops.is_empty()
                    && step.ops.iter().all(|o| {
                        o.fields
                            .get("_already_done")
                            .and_then(EvalVal::as_bool)
                            .unwrap_or(false)
                    }));
            if !step_already_done {
                any_active_step = true;
            }
            if step_already_done != prev_step_already_done {
                flush_cross_op_profile_run(
                    &mut cross_op_profile_run,
                    &mut moves,
                    &mut last_spindle_rpm,
                );
            }
            if prev_step_already_done && !step_already_done {
                // Force a fresh tool call, H-offset, spindle start, and coolant on the first
                // active resumed step after any `already_done: true` skipped steps.
                active_tool = None;
                at_z_home = true;
                last_spindle_rpm = None;
                last_coolant = None;
            }
            let step_moves_start = moves.len();
            let mut skip_hole_ops_until: usize = 0;
            for (op_idx_in_step, op) in step.ops.iter().enumerate() {
                if op_idx_in_step < skip_hole_ops_until {
                    continue;
                }
                let base = Move {
                    setup_title: setup.title.clone(),
                    step_index: step.index,
                    step_title: step.title.clone(),
                    op_kind: op.kind.clone(),
                    source_line: op.span.line,
                    transform_label: op.transform.label.clone(),
                    ..Default::default()
                };

                // Issue #46 #3 + Issue #53 #2: Flush any pending cross-op split `profile_outside` or
                // `face_mill` run as soon as a non-matching op arrives (tool change, clamp_swap, pause,
                // different contour/boundary/stage/coolant), and disable cross-op reordering whenever
                // explicit strict ordering is requested (`tool_order: strict`, `step (order: strict)`,
                // or `order: strict`).
                let is_order_strict = crate::hole_opt::is_hole_order_strict(prog, setup, step, op);
                let op_cross_profile_key: Option<(String, String, String, usize, Option<String>, [i64; 7])> =
                    if !is_order_strict && !crate::inprocess_probe::has_inline_probe(op) {
                        let cool = op.fields.get("coolant").and_then(EvalVal::as_str).map(str::to_string);
                        let xsig = crate::workholding_stages::contour_transform_sig(&op.transform);
                        if op.kind == "profile_outside"
                            && op.fields.get("_ms_stage_mode").and_then(EvalVal::as_str) == Some("split")
                        {
                            if let (Some(tn), Some(cn), Some(si)) = (
                                op.fields.get("tool").and_then(EvalVal::as_str),
                                op.fields.get("contour").and_then(EvalVal::as_str),
                                op.fields
                                    .get("_ms_stage_index")
                                    .and_then(EvalVal::as_qty)
                                    .map(|q| q.value.round() as usize),
                            ) {
                                Some((op.kind.clone(), tn.to_string(), cn.to_string(), si, cool, xsig))
                            } else {
                                None
                            }
                        } else if op.kind == "face_mill" {
                            if let (Some(tn), Some(si)) = (
                                op.fields.get("tool").and_then(EvalVal::as_str),
                                op.fields
                                    .get("_ms_stage_index")
                                    .and_then(EvalVal::as_qty)
                                    .map(|q| q.value.round() as usize),
                            ) {
                                let bnd = op
                                    .fields
                                    .get("boundary")
                                    .and_then(EvalVal::as_str)
                                    .unwrap_or("")
                                    .to_string();
                                Some((op.kind.clone(), tn.to_string(), bnd, si, cool, xsig))
                            } else {
                                None
                            }
                        } else {
                            None
                        }
                    } else {
                        None
                    };
                let continues_cross_op = cross_op_profile_run
                    .as_ref()
                    .is_some_and(|r| op_cross_profile_key.as_ref() == Some(&r.key));
                if !continues_cross_op {
                    flush_cross_op_profile_run(&mut cross_op_profile_run, &mut moves, &mut last_spindle_rpm);
                }
                let mut cur_op_split_profile_ranges: Vec<((f64, f64), usize, usize)> = Vec::new();

                if op.kind == "clamp_swap" {
                    let reason = op
                        .fields
                        .get("pause_reason")
                        .and_then(EvalVal::as_str)
                        .unwrap_or("Reposition strap clamps");
                    let rel_names = extract_string_list(op.fields.get("release_clamps"));
                    let inst_clamps: Vec<crate::workholding_stages::StageClamp> =
                        match op.fields.get("install_clamps") {
                            Some(EvalVal::List(items)) => items
                                .iter()
                                .enumerate()
                                .filter_map(|(ci, v)| {
                                    crate::workholding_stages::parse_clamp_eval(v, ci)
                                })
                                .collect(),
                            _ => Vec::new(),
                        };
                    let inst_names: Vec<String> = match op.fields.get("install_clamps") {
                        Some(EvalVal::List(items)) => items
                            .iter()
                            .enumerate()
                            .filter_map(|(ci, v)| {
                                if let Some(s) = v.as_str() {
                                    Some(s.to_string())
                                } else {
                                    crate::workholding_stages::parse_clamp_eval(v, ci).map(|c| c.name)
                                }
                            })
                            .collect(),
                        _ => Vec::new(),
                    };
                    let wp_bounds =
                        crate::workholding_stages::setup_workpiece_xy_bounds(prog, setup);
                    let grip_note = crate::workholding_stages::format_clamp_group_grip_summary(
                        &inst_clamps,
                        &wp_bounds,
                    );
                    let lock_wo_label = if multi_work_offsets.len() > 1
                        && station_order == crate::datum_frame::StationOrder::ByTool
                    {
                        multi_work_offsets.join(", ")
                    } else {
                        setup_work_offset.clone()
                    };
                    let mut checklist = vec![format!("1. {reason}")];
                    if !inst_names.is_empty() {
                        let install_line = match grip_note {
                            Some(gn) => format!(
                                "2. INSTALL & TIGHTEN new clamps FIRST: {} ({gn}; keeps workpiece locked on {lock_wo_label})",
                                inst_names.join(", ")
                            ),
                            None => format!(
                                "2. INSTALL & TIGHTEN new clamps FIRST: {} (keeps workpiece locked on {lock_wo_label})",
                                inst_names.join(", ")
                            ),
                        };
                        checklist.push(install_line);
                        checklist.push(format!(
                            "3. THEN REMOVE released clamps completely from toolpath zone: {}",
                            rel_names.join(", ")
                        ));
                        checklist.push("4. Confirm workpiece did NOT move and new clamps are tight before Cycle Start".to_string());
                    } else {
                        checklist.push("2. Verify released clamps are completely removed from toolpath zone".to_string());
                        checklist.push("3. Confirm remaining clamps are tight before pressing Cycle Start".to_string());
                    }
                    if !at_z_home {
                        if last_coolant.is_some() {
                            moves.push(Move { kind: "coolant".into(), coolant: Some("off".into()), ..base.clone() });
                        }
                        moves.push(Move { kind: "rapid".into(), z: Some(retract_z), ..base.clone() });
                        if last_spindle_rpm.is_some() {
                            moves.push(Move { kind: "spindle".into(), spindle_dir: Some("stop".into()), ..base.clone() });
                        }
                    }
                    last_spindle_rpm = None;
                    last_coolant = None;
                    at_z_home = true;
                    // Update live active_clamps tracker: install new clamps first, then remove released clamps
                    for nc in &inst_clamps {
                        active_clamps.retain(|c| c.name != nc.name);
                        active_clamps.push(nc.clone());
                    }
                    if !rel_names.is_empty() {
                        active_clamps.retain(|c| !rel_names.iter().any(|rn| rn == &c.name));
                    } else if op.fields.get("release_clamps").and_then(EvalVal::as_str) == Some("all") {
                        let inst_set: std::collections::HashSet<&str> =
                            inst_clamps.iter().map(|c| c.name.as_str()).collect();
                        active_clamps.retain(|c| inst_set.contains(c.name.as_str()));
                    }
                    moves.push(Move {
                        kind: "pause".into(),
                        meta: json!({
                            "reason": reason,
                            "checklist": checklist,
                            "release_clamps": rel_names,
                            "install_clamps": inst_names,
                            "checkpoint": {
                                "kind": "clamp_swap",
                                "title": step.title,
                                "work_offset": setup_work_offset,
                                "action": "clamp_swap",
                                "checklist": checklist,
                                "confirm_label": "Confirm Clamps Swapped & Resume"
                            }
                        }),
                        ..base
                    });
                    continue;
                }

                if op.kind == "reclamp" {
                    let action = op
                        .fields
                        .get("action")
                        .and_then(EvalVal::as_str)
                        .unwrap_or("reseat_on_finished_walls");
                    let instruction = op
                        .fields
                        .get("instruction")
                        .and_then(EvalVal::as_str)
                        .unwrap_or("Re-seat workpiece cleanly against fixture references and tighten.");
                    let mut checklist = vec![format!("1. {instruction}")];
                    let mut uses_vise_stop = false;
                    if let Some(EvalVal::List(seats)) = op.fields.get("seats") {
                        for sv in seats {
                            if let EvalVal::Call { kwargs, .. } = sv {
                                let feat = kwargs.get("feature").and_then(EvalVal::as_str).unwrap_or("feature");
                                let ag = kwargs.get("against").and_then(EvalVal::as_str).unwrap_or("fixture");
                                if ag == "vise_stop" {
                                    uses_vise_stop = true;
                                }
                                checklist.push(format!(
                                    "{}. Seat {} firmly against {}",
                                    checklist.len() + 1,
                                    feat,
                                    ag.replace('_', " ")
                                ));
                            }
                        }
                    }
                    checklist.push(format!(
                        "{}. Verify clamps/vise tight and work zone clear before Cycle Start",
                        checklist.len() + 1
                    ));

                    let (title, confirm_label, cp_kind) = match action {
                        "reseat_on_finished_walls" => (
                            "Re-seat on Exposed Finished Walls",
                            "Confirm Re-Seated & Resume",
                            "reclamp",
                        ),
                        "mount_on_pins" => (
                            "Mount Part on Dowel Subplate Pins",
                            "Confirm Seated on Pins & Resume",
                            "reclamp",
                        ),
                        "clamp_swap" => (
                            "Reposition Clamps",
                            "Confirm Clamps Moved & Resume",
                            "clamp_swap",
                        ),
                        _ => (
                            "Flip & Clamp Workpiece",
                            "Confirm Clamped & Resume",
                            "flip",
                        ),
                    };
                    let release_names: Vec<String> = op
                        .fields
                        .get("release")
                        .or_else(|| op.fields.get("release_clamps"))
                        .and_then(|v| match v {
                            EvalVal::List(items) => Some(
                                items
                                    .iter()
                                    .filter_map(|it| it.as_str().map(str::to_string))
                                    .collect(),
                            ),
                            _ => None,
                        })
                        .unwrap_or_default();

                    let reason = format!("RECLAMP: {}", title.to_ascii_uppercase());
                    if !at_z_home {
                        if last_coolant.is_some() {
                            moves.push(Move { kind: "coolant".into(), coolant: Some("off".into()), ..base.clone() });
                        }
                        moves.push(Move { kind: "rapid".into(), z: Some(retract_z), ..base.clone() });
                        if last_spindle_rpm.is_some() {
                            moves.push(Move { kind: "spindle".into(), spindle_dir: Some("stop".into()), ..base.clone() });
                        }
                    }
                    last_spindle_rpm = None;
                    last_coolant = None;
                    at_z_home = true;
                    if !release_names.is_empty() {
                        active_clamps.retain(|c| !release_names.iter().any(|rn| rn == &c.name));
                    }
                    moves.push(Move {
                        kind: "pause".into(),
                        meta: json!({
                            "reason": reason,
                            "action": action,
                            "uses_vise_stop": uses_vise_stop,
                            "release_clamps": release_names,
                            "checklist": checklist,
                            "checkpoint": {
                                "kind": cp_kind,
                                "title": title,
                                "work_offset": setup_work_offset,
                                "action": action,
                                "checklist": checklist,
                                "confirm_label": confirm_label
                            }
                        }),
                        ..base
                    });
                    continue;
                }

                if op.kind == "locate_datum" {
                    let work_offset = op
                        .fields
                        .get("work_offset")
                        .and_then(EvalVal::as_str)
                        .filter(|s| !s.is_empty())
                        .unwrap_or(&setup_work_offset)
                        .to_string();
                    let wo_num: u64 = work_offset
                        .trim()
                        .trim_start_matches('G')
                        .trim_start_matches('g')
                        .parse()
                        .unwrap_or(53 + setup.index as u64);
                    let probe_tool = op
                        .fields
                        .get("probe_tool")
                        .and_then(EvalVal::as_str)
                        .unwrap_or("")
                        .to_string();
                    let manual_method = op
                        .fields
                        .get("manual_method")
                        .and_then(EvalVal::as_str)
                        .unwrap_or("manual_datum_locate")
                        .to_string();
                    let manual_note = op
                        .fields
                        .get("manual_note")
                        .and_then(EvalVal::as_str)
                        .unwrap_or("")
                        .to_string();

                    let (seed_kind, seed_kw) = match op.fields.get("seed") {
                        Some(EvalVal::Call { name, kwargs, .. }) => (name.as_str(), Some(kwargs)),
                        Some(v) => (v.as_str().unwrap_or("known_rough"), None),
                        None => ("known_rough", None),
                    };
                    let (xy_kind, xy_kw) = match op.fields.get("xy") {
                        Some(EvalVal::Call { name, kwargs, .. }) => (name.as_str(), Some(kwargs)),
                        Some(v) => (v.as_str().unwrap_or("bore"), None),
                        None => ("bore", None),
                    };
                    let (rot_kind, rot_kw) = match op.fields.get("rotation") {
                        Some(EvalVal::Call { name, kwargs, .. }) => (name.as_str(), Some(kwargs)),
                        Some(v) => (v.as_str().unwrap_or("fixed_jaw"), None),
                        None => ("fixed_jaw", None),
                    };
                    let (z_kind, z_kw) = match op.fields.get("z") {
                        Some(EvalVal::Call { name, kwargs, .. }) => (name.as_str(), Some(kwargs)),
                        Some(v) => (v.as_str().unwrap_or("fresh_faced_top"), None),
                        None => ("fresh_faced_top", None),
                    };

                    let map_datum_pt = |src_rot: crate::motion::Mat3i, px: f64, py: f64| -> (f64, f64) {
                        let rel = crate::motion::mat3i_mul(cur_rot_inv, src_rot);
                        let v = crate::motion::mat3i_apply_f64(rel, [px, py, 0.0]);
                        (v[0], v[1])
                    };
                    let flip_pt = |pt: (f64, f64)| -> (f64, f64) {
                        crate::motion::transform_xy_for_flip(pt.0, pt.1, flip_mode)
                    };

                    let xy_datum = xy_kw
                        .and_then(|kw| {
                            kw.get("datum")
                                .or_else(|| kw.get("x_datum"))
                                .or_else(|| kw.get("datum_a"))
                                .or_else(|| kw.get("contour"))
                                .and_then(EvalVal::as_str)
                        })
                        .unwrap_or("")
                        .to_string();
                    let datum_b = xy_kw
                        .and_then(|kw| kw.get("datum_b").and_then(EvalVal::as_str))
                        .or_else(|| rot_kw.and_then(|kw| kw.get("datum_b").and_then(EvalVal::as_str)))
                        .unwrap_or("")
                        .to_string();
                    let rot_datum = rot_kw
                        .and_then(|kw| {
                            kw.get("datum")
                                .or_else(|| kw.get("datum_a"))
                                .or_else(|| kw.get("contour"))
                                .and_then(EvalVal::as_str)
                        })
                        .unwrap_or("")
                        .to_string();

                    let two_feature_mode = matches!(xy_kind, "two_holes" | "two_bosses")
                        || matches!(rot_kind, "two_bores" | "two_bosses" | "two_features");

                    let nominal_dia = xy_kw
                        .and_then(|kw| {
                            q_opt(kw.get("dia_a"))
                                .or_else(|| q_opt(kw.get("dia")))
                                .or_else(|| q_opt(kw.get("rad")).map(|r| r * 2.0))
                        })
                        .unwrap_or(if two_feature_mode { 16.0 } else { 32.0 });
                    let dia_b = xy_kw
                        .and_then(|kw| q_opt(kw.get("dia_b")).or_else(|| q_opt(kw.get("dia"))))
                        .unwrap_or(nominal_dia);
                    let tol_dia = xy_kw
                        .and_then(|kw| q_opt(kw.get("tol")))
                        .unwrap_or(0.05);
                    let origin_mode = xy_kw
                        .and_then(|kw| kw.get("origin").and_then(EvalVal::as_str))
                        .unwrap_or("midpoint")
                        .to_string();

                    let is_two_slots = xy_kind == "two_slots";
                    let is_x_web = xy_kind == "x_web";
                    let is_end_wall = matches!(
                        xy_kind,
                        "end_wall" | "fixed_jaw_and_end_wall" | "left_wall" | "right_wall"
                    );
                    let is_parallels_z = matches!(z_kind, "parallels" | "parallels_top" | "parallels_z");

                    let end_side = xy_kw
                        .and_then(|kw| kw.get("side").and_then(EvalVal::as_str))
                        .unwrap_or(if xy_kind == "right_wall" { "right" } else { "left" })
                        .to_string();
                    let y_datum = xy_kw
                        .and_then(|kw| kw.get("y_datum").and_then(EvalVal::as_str))
                        .filter(|s| !s.is_empty())
                        .unwrap_or_else(|| if !rot_datum.is_empty() { rot_datum.as_str() } else { "fixed_jaw" })
                        .to_string();
                    let map_datum_bounds = |tag: &str| -> Option<(f64, f64, f64, f64)> {
                        if tag.is_empty() {
                            return None;
                        }
                        let &(src_rot, x0, x1, y0, y1) = published_datum_bounds.get(tag)?;
                        let corners = [
                            map_datum_pt(src_rot, x0, y0),
                            map_datum_pt(src_rot, x1, y0),
                            map_datum_pt(src_rot, x1, y1),
                            map_datum_pt(src_rot, x0, y1),
                        ];
                        let min_x = corners.iter().map(|c| c.0).fold(f64::INFINITY, f64::min);
                        let max_x = corners.iter().map(|c| c.0).fold(f64::NEG_INFINITY, f64::max);
                        let min_y = corners.iter().map(|c| c.1).fold(f64::INFINITY, f64::min);
                        let max_y = corners.iter().map(|c| c.1).fold(f64::NEG_INFINITY, f64::max);
                        Some((min_x, max_x, min_y, max_y))
                    };
                    let slot_a_bounds = map_datum_bounds(&xy_datum);
                    let slot_b_bounds = map_datum_bounds(&datum_b);

                    let slot_w_each = xy_kw
                        .and_then(|kw| q_opt(kw.get("slot_w")).or_else(|| q_opt(kw.get("width"))))
                        .or_else(|| {
                            if is_two_slots {
                                slot_a_bounds
                                    .or(slot_b_bounds)
                                    .map(|(x0, x1, _, _)| (x1 - x0).abs())
                                    .filter(|w| *w > 0.5)
                            } else {
                                None
                            }
                        })
                        .unwrap_or(10.0);
                    let rect_w = xy_kw
                        .and_then(|kw| {
                            if is_two_slots {
                                q_opt(kw.get("x_span")).or_else(|| q_opt(kw.get("w")))
                            } else {
                                q_opt(kw.get("w"))
                                    .or_else(|| q_opt(kw.get("width")))
                                    .or_else(|| q_opt(kw.get("x_span")))
                                    .or_else(|| q_opt(kw.get("slot_w")))
                            }
                        })
                        .or_else(|| {
                            if is_two_slots {
                                match (slot_a_bounds, slot_b_bounds) {
                                    (Some((ax0, ax1, _, _)), Some((bx0, bx1, _, _))) => {
                                        let span = ax1.max(bx1) - ax0.min(bx0);
                                        (span > 1.0).then_some(span)
                                    }
                                    _ => {
                                        if let (Some(&(ra, ax, ay)), Some(&(rb, bx, by))) = (
                                            published_datum_xy.get(&xy_datum),
                                            published_datum_xy.get(&datum_b),
                                        ) {
                                            let pa = map_datum_pt(ra, ax, ay);
                                            let pb = map_datum_pt(rb, bx, by);
                                            let span = (pb.0 - pa.0).abs() + slot_w_each;
                                            (span > 1.0).then_some(span)
                                        } else {
                                            None
                                        }
                                    }
                                }
                            } else if is_x_web || matches!(xy_kind, "rect_web" | "rect_pocket") {
                                slot_a_bounds
                                    .map(|(x0, x1, _, _)| (x1 - x0).abs())
                                    .filter(|w| *w > 1.0)
                            } else {
                                None
                            }
                        })
                        .unwrap_or_else(|| {
                            if xy_kind == "slot_center" {
                                12.0
                            } else if is_two_slots {
                                (sx * 0.8).max(40.0)
                            } else {
                                (sx * 0.5).max(30.0)
                            }
                        });
                    let rect_h = xy_kw
                        .and_then(|kw| {
                            q_opt(kw.get("h"))
                                .or_else(|| q_opt(kw.get("height")))
                                .or_else(|| q_opt(kw.get("length")))
                                .or_else(|| q_opt(kw.get("slot_len")))
                        })
                        .or_else(|| {
                            if is_two_slots || matches!(xy_kind, "rect_web" | "rect_pocket") {
                                slot_a_bounds
                                    .or(slot_b_bounds)
                                    .map(|(_, _, y0, y1)| (y1 - y0).abs())
                                    .filter(|h| *h > 1.0)
                            } else {
                                None
                            }
                        })
                        .unwrap_or_else(|| if matches!(xy_kind, "slot_center" | "two_slots") { 40.0 } else { (sy * 0.5).max(20.0) });
                    let x_offset_mm = xy_kw
                        .and_then(|kw| q_opt(kw.get("x_offset")).or_else(|| q_opt(kw.get("x"))))
                        .unwrap_or_else(|| {
                            if end_side.eq_ignore_ascii_case("right") {
                                sx * 0.5
                            } else {
                                -sx * 0.5
                            }
                        });
                    let y_offset_mm = xy_kw
                        .and_then(|kw| q_opt(kw.get("y_offset")).or_else(|| q_opt(kw.get("y"))))
                        .unwrap_or(sy * 0.5);
                    let slot_axis = xy_kw
                        .and_then(|kw| kw.get("axis").and_then(EvalVal::as_str))
                        .unwrap_or("x")
                        .to_string();
                    let start_deg = xy_kw
                        .and_then(|kw| q_opt(kw.get("start_deg")).or_else(|| q_opt(kw.get("start_angle"))))
                        .unwrap_or(-60.0);
                    let sweep_deg = xy_kw
                        .and_then(|kw| q_opt(kw.get("sweep_deg")).or_else(|| q_opt(kw.get("sweep"))))
                        .unwrap_or(120.0);

                    let edge_span = rot_kw
                        .and_then(|kw| q_opt(kw.get("span")))
                        .unwrap_or((sx * 0.6).max(60.0));
                    let parallels_part_h = z_kw
                        .and_then(|kw| {
                            q_opt(kw.get("part_thickness"))
                                .or_else(|| q_opt(kw.get("height")))
                                .or_else(|| q_opt(kw.get("top_z")).map(f64::abs))
                                .or_else(|| q_opt(kw.get("z")).map(f64::abs))
                        })
                        .or_else(|| q_opt(setup.datum.get("part_thickness")))
                        .or_else(|| q_opt(setup.workholding.get("parallels_top_z")).map(f64::abs))
                        .unwrap_or(0.0);
                    let z_surface = if is_parallels_z {
                        z_kw
                            .and_then(|kw| q_opt(kw.get("top_z")).or_else(|| q_opt(kw.get("z"))))
                            .unwrap_or(-parallels_part_h)
                    } else {
                        z_kw
                            .and_then(|kw| q_opt(kw.get("z")).or_else(|| q_opt(kw.get("expected_z"))))
                            .unwrap_or(0.0)
                    };
                    let z_tol = z_kw
                        .and_then(|kw| q_opt(kw.get("tol")))
                        .unwrap_or(0.2);
                    let z_at_xy = z_kw.and_then(|kw| tuple_xy(kw.get("at")));

                    let (cx, cy) = if let Some(&(src_rot, rx, ry)) = published_datum_xy.get(&xy_datum) {
                        map_datum_pt(src_rot, rx, ry)
                    } else if two_feature_mode {
                        (-sx * 0.25, 0.0)
                    } else {
                        (0.0, 0.0)
                    };
                    let (cx2, cy2) = if !datum_b.is_empty() {
                        if let Some(&(src_rot, rx, ry)) = published_datum_xy.get(&datum_b) {
                            map_datum_pt(src_rot, rx, ry)
                        } else {
                            (sx * 0.25, 0.0)
                        }
                    } else if two_feature_mode {
                        (sx * 0.25, 0.0)
                    } else {
                        (cx, cy)
                    };
                    let nom_span = ((cx2 - cx).powi(2) + (cy2 - cy).powi(2)).sqrt().max(1.0);

                    let edge_y = if let Some(&(src_rot, rx, ry)) = published_datum_xy.get(&rot_datum) {
                        if ry.abs() > 1.0 {
                            map_datum_pt(src_rot, rx, ry).1
                        } else {
                            -sy / 2.0
                        }
                    } else {
                        let raw_ry = sy / 2.0;
                        if raw_ry.abs() > 1.0 {
                            flip_pt((0.0, raw_ry)).1
                        } else {
                            -sy / 2.0
                        }
                    };

                    let use_probe = has_probe && !probe_tool.is_empty();
                    let use_guided = is_guided;
                    let g68_active = (use_probe || use_guided)
                        && (two_feature_mode
                            || matches!(
                                rot_kind,
                                "edge_two_point" | "slot_angle" | "two_bores" | "two_bosses" | "two_features"
                            ));
                    let from_datum = if !xy_datum.is_empty() { xy_datum.clone() } else { rot_datum.clone() };
                    let seed_feature = seed_kw
                        .and_then(|kw| kw.get("feature").and_then(EvalVal::as_str))
                        .map(str::to_string)
                        .unwrap_or_else(|| {
                            if !from_datum.is_empty() {
                                from_datum.clone()
                            } else {
                                "FIRST_FEATURE".to_string()
                            }
                        });
                    let seed_note = seed_kw
                        .and_then(|kw| kw.get("note").and_then(EvalVal::as_str))
                        .unwrap_or("Jog probe stylus roughly over first datum feature (+-2mm) then press Cycle Start")
                        .to_string();
                    let coarse_w = seed_kw
                        .and_then(|kw| q_opt(kw.get("w")).or_else(|| q_opt(kw.get("width"))))
                        .unwrap_or(sx);
                    let coarse_h = seed_kw
                        .and_then(|kw| q_opt(kw.get("h")).or_else(|| q_opt(kw.get("height"))))
                        .unwrap_or(sy);

                    let z_offset_mm = if is_parallels_z {
                        parallels_part_h
                    } else {
                        z_kw
                            .and_then(|kw| q_opt(kw.get("height")).or_else(|| q_opt(kw.get("z"))).or_else(|| q_opt(kw.get("expected_z"))))
                            .unwrap_or(0.0)
                    };

                    let build_datum_meta = |mode: &str,
                                            p_num_opt: Option<u64>,
                                            flip_note: String,
                                            m_method: &str,
                                            g68_flag: bool,
                                            checklist: Vec<String>,
                                            reason: String,
                                            checkpoint: serde_json::Value|
                     -> serde_json::Value {
                        let mut m = serde_json::Map::new();
                        m.insert("mode".into(), json!(mode));
                        m.insert("seed_kind".into(), json!(seed_kind));
                        m.insert("seed_feature".into(), json!(seed_feature));
                        m.insert("work_offset".into(), json!(work_offset));
                        m.insert("work_offset_num".into(), json!(wo_num));
                        if let Some(pn) = p_num_opt {
                            m.insert("p_num".into(), json!(pn));
                        }
                        m.insert("from_datum".into(), json!(from_datum));
                        m.insert("datum_b".into(), json!(datum_b));
                        m.insert("two_feature_mode".into(), json!(two_feature_mode));
                        m.insert("origin_mode".into(), json!(origin_mode));
                        m.insert("nominal_span_mm".into(), json!(r2(nom_span)));
                        m.insert("flip_note".into(), json!(flip_note));
                        m.insert("manual_method".into(), json!(m_method));
                        m.insert("manual_note".into(), json!(manual_note));
                        m.insert("xy_kind".into(), json!(xy_kind));
                        m.insert("rot_kind".into(), json!(rot_kind));
                        m.insert("z_kind".into(), json!(z_kind));
                        m.insert("datum_x".into(), json!(r2(cx)));
                        m.insert("datum_y".into(), json!(r2(cy)));
                        m.insert("datum_dia".into(), json!(r2(nominal_dia)));
                        m.insert("datum_x2".into(), json!(r2(cx2)));
                        m.insert("datum_y2".into(), json!(r2(cy2)));
                        m.insert("datum_dia2".into(), json!(r2(dia_b)));
                        m.insert("rect_w".into(), json!(r2(rect_w)));
                        m.insert("rect_h".into(), json!(r2(rect_h)));
                        m.insert("y_datum".into(), json!(y_datum));
                        m.insert("end_side".into(), json!(end_side));
                        m.insert("x_offset_mm".into(), json!(r2(x_offset_mm)));
                        m.insert("y_offset_mm".into(), json!(r2(y_offset_mm)));
                        m.insert("slot_axis".into(), json!(slot_axis));
                        m.insert("start_deg".into(), json!(r2(start_deg)));
                        m.insert("sweep_deg".into(), json!(r2(sweep_deg)));
                        m.insert("edge_y".into(), json!(r2(edge_y)));
                        m.insert("edge_span".into(), json!(r2(edge_span)));
                        m.insert("z_offset_mm".into(), json!(r2(z_offset_mm)));
                        m.insert("g68_active".into(), json!(g68_flag));
                        m.insert("checklist".into(), json!(checklist));
                        m.insert("reason".into(), json!(reason));
                        m.insert("checkpoint".into(), checkpoint);
                        serde_json::Value::Object(m)
                    };

                    if use_guided {
                        let p_num = wo_num.saturating_sub(53).clamp(1, 6);
                        let mut checklist = Vec::new();
                        if two_feature_mode {
                            setup_uses_g68 = true;
                            checklist.push(format!(
                                "1. #3006=1: Jog indicator/edge-finder to {} center -> captures #111=#5021, #112=#5022",
                                if from_datum.is_empty() { "Feature A" } else { &from_datum }
                            ));
                            checklist.push(format!(
                                "2. #3006=1: Jog indicator/edge-finder to {} center -> captures #113=#5021, #114=#5022",
                                if datum_b.is_empty() { "Feature B" } else { &datum_b }
                            ));
                            checklist.push(format!(
                                "3. #3006=1: Touch Z reference ({}) -> captures #103=#5023{}",
                                z_kind.replace('_', " "),
                                if z_offset_mm.abs() > 1e-4 { format!("+{:.2}", z_offset_mm) } else { String::new() }
                            ));
                            checklist.push(format!(
                                "4. Controller verifies span ({:.2}mm -> #3000=3), computes {} origin + #189=ATAN -> G10 L2 P{} ({}) + G68",
                                nom_span, origin_mode, p_num, work_offset
                            ));
                        } else if is_two_slots {
                            checklist.push(format!(
                                "1. #3006=1 (x2): Touch outer X wall of {} (#111) & outer X wall of {} (#113) -> verify span {:.2}mm -> #101=(#111+#113)/2",
                                if from_datum.is_empty() { "SLOT_A" } else { &from_datum },
                                if datum_b.is_empty() { "SLOT_B" } else { &datum_b },
                                rect_w
                            ));
                            checklist.push(format!(
                                "2. #3006=1 (x2): Touch +Y & -Y ends of {} (#112, #114) -> #102=(#112+#114)/2",
                                if from_datum.is_empty() { "SLOT_A" } else { &from_datum }
                            ));
                            checklist.push(format!(
                                "3. #3006=1: Touch Z reference ({}) -> captures #103=#5023{}",
                                z_kind.replace('_', " "),
                                if z_offset_mm.abs() > 1e-4 { format!("+{:.2}", z_offset_mm) } else { String::new() }
                            ));
                            checklist.push(format!(
                                "4. Controller verifies slot span & writes G10 L2 P{} X#101 Y#102 Z#103 ({})",
                                p_num, work_offset
                            ));
                        } else if is_x_web {
                            checklist.push(format!(
                                "1. #3006=1 (x2): Touch full-depth Left (-X) & Right (+X) end walls (#111, #113, W={:.2}mm) -> #101=(#111+#113)/2",
                                rect_w
                            ));
                            checklist.push(format!(
                                "2. #3006=1: Touch fixed vise jaw / {} Y face -> captures #102=#5022{}",
                                y_datum,
                                if y_offset_mm.abs() > 1e-4 { format!("-{:.2}", y_offset_mm) } else { String::new() }
                            ));
                            checklist.push(format!(
                                "3. #3006=1: Touch Z reference ({}) -> captures #103=#5023{}",
                                z_kind.replace('_', " "),
                                if z_offset_mm.abs() > 1e-4 { format!("+{:.2}", z_offset_mm) } else { String::new() }
                            ));
                            checklist.push(format!(
                                "4. Controller verifies X-web width & writes G10 L2 P{} X#101 Y#102 Z#103 ({})",
                                p_num, work_offset
                            ));
                        } else if is_end_wall {
                            checklist.push(format!(
                                "1. #3006=1: Touch full-depth {} end wall ({}) -> captures #101=#5021{:+.2}",
                                end_side,
                                if from_datum.is_empty() { "END_WALL" } else { &from_datum },
                                -x_offset_mm
                            ));
                            checklist.push(format!(
                                "2. #3006=1: Touch fixed vise jaw / {} Y face -> captures #102=#5022{:+.2}",
                                y_datum,
                                -y_offset_mm
                            ));
                            checklist.push(format!(
                                "3. #3006=1: Touch Z reference ({}) -> captures #103=#5023{}",
                                z_kind.replace('_', " "),
                                if z_offset_mm.abs() > 1e-4 { format!("+{:.2}", z_offset_mm) } else { String::new() }
                            ));
                            checklist.push(format!(
                                "4. Controller writes G10 L2 P{} X#101 Y#102 Z#103 ({})",
                                p_num, work_offset
                            ));
                        } else {
                            checklist.push(format!(
                                "1. #3006=1: Jog indicator/edge-finder to {} ({}) -> captures #101=#5021, #102=#5022",
                                if from_datum.is_empty() { xy_kind } else { &from_datum },
                                xy_kind.replace('_', " ")
                            ));
                            checklist.push(format!(
                                "2. #3006=1: Touch Z reference ({}) -> captures #103=#5023{}",
                                z_kind.replace('_', " "),
                                if z_offset_mm.abs() > 1e-4 { format!("+{:.2}", z_offset_mm) } else { String::new() }
                            ));
                            if g68_active {
                                setup_uses_g68 = true;
                                checklist.push(
                                    "3. #3006=1 (x2): Capture 2 angle reference points (#111/#112 & #113/#114) -> #189=ATAN -> G68 rotation"
                                        .to_string(),
                                );
                            }
                            checklist.push(format!(
                                "{}. Controller runs #3000 sanity checks & writes G10 L2 P{} X#101 Y#102 Z#103 ({})",
                                checklist.len() + 1,
                                p_num,
                                work_offset
                            ));
                        }
                        let reason = format!(
                            "GUIDED MACRO CAPTURE -> {} (G10 L2 P{})",
                            work_offset, p_num
                        );
                        let cp = json!({
                            "kind": "guided_capture",
                            "title": format!("Guided Macro Capture -> {}{}", work_offset, if g68_active { " + G68" } else { "" }),
                            "work_offset": work_offset,
                            "action": "guided_macro_capture",
                            "checklist": checklist,
                            "confirm_label": format!("Capture Position & Store {}", work_offset)
                        });
                        if !at_z_home {
                            if last_coolant.is_some() {
                                moves.push(Move { kind: "coolant".into(), coolant: Some("off".into()), ..base.clone() });
                            }
                            moves.push(Move { kind: "rapid".into(), z: Some(retract_z), ..base.clone() });
                            if last_spindle_rpm.is_some() {
                                moves.push(Move { kind: "spindle".into(), spindle_dir: Some("stop".into()), ..base.clone() });
                            }
                        }
                        last_spindle_rpm = None;
                        last_coolant = None;
                        at_z_home = true;
                        moves.push(Move {
                            kind: "pause".into(),
                            meta: build_datum_meta(
                                "guided_macro",
                                Some(p_num),
                                format!("Guided Macro Capture (#5021-#5023 -> G10 L2 P{})", p_num),
                                "guided_macro_b",
                                g68_active,
                                checklist,
                                reason,
                                cp,
                            ),
                            ..base
                        });
                    } else if !use_probe {
                        let mut checklist: Vec<String> = Vec::new();
                        let mut push_item = |text: String| {
                            let idx = checklist.len() + 1;
                            checklist.push(format!("{idx}. {text}"));
                        };
                        if is_two_slots {
                            let slot_a = if from_datum.is_empty() { "SLOT_A" } else { &from_datum };
                            let slot_b = if datum_b.is_empty() { "SLOT_B" } else { &datum_b };
                            push_item(format!(
                                "X0: Edge-finder outer X walls of {slot_a} & {slot_b} -> midpoint = {work_offset} X0 (check span + tip dia = {rect_w:.2}mm)"
                            ));
                            push_item(format!(
                                "Y0: Edge-finder +Y & -Y ends of {slot_a} -> midpoint = {work_offset} Y0 (check span + tip dia = {rect_h:.2}mm)"
                            ));
                        } else if is_x_web {
                            let web_lbl = if from_datum.is_empty() { "END_WALLS" } else { &from_datum };
                            push_item(format!(
                                "X0: Edge-finder midpoint across Left & Right end walls ({web_lbl}, W={rect_w:.2}mm) -> {work_offset} X0"
                            ));
                            push_item(format!(
                                "Y0: Touch fixed vise jaw ({y_datum}, shift {:+.2}mm) -> {work_offset} Y0",
                                -y_offset_mm
                            ));
                        } else if is_end_wall {
                            let wall_lbl = if from_datum.is_empty() { "END_WALL" } else { &from_datum };
                            push_item(format!(
                                "X0: Edge-finder on {end_side} end wall ({wall_lbl}, shift {:+.2}mm) -> {work_offset} X0",
                                -x_offset_mm
                            ));
                            push_item(format!(
                                "Y0: Touch fixed vise jaw ({y_datum}, shift {:+.2}mm) -> {work_offset} Y0",
                                -y_offset_mm
                            ));
                        } else if two_feature_mode {
                            push_item(format!(
                                "XY: Pick up {} ({}) & {} centers (span {:.2}mm) -> set {work_offset} XY ({origin_mode})",
                                if from_datum.is_empty() { "Feature A" } else { &from_datum },
                                xy_kind.replace('_', " "),
                                if datum_b.is_empty() { "Feature B" } else { &datum_b },
                                nom_span
                            ));
                        } else if let Some(preset_line) = match manual_method.as_str() {
                            "edge_finder" => Some(format!(
                                "Edge-finder pickup on {work_offset} XY edges (add stylus radius) -> set {work_offset} X0/Y0"
                            )),
                            "vise_stop" => Some(format!(
                                "Seat workpiece firmly against vise stop & fixed jaw -> confirm {work_offset} XY"
                            )),
                            "coaxial_indicator" => Some(format!(
                                "Sweep {} with coaxial indicator (<= 0.01mm TIR) -> set {work_offset} X0/Y0",
                                if from_datum.is_empty() { "datum bore/boss" } else { &from_datum }
                            )),
                            "parallel_z_touch" => Some(format!(
                                "Seat workpiece flush on parallels & touch off {work_offset} Z0"
                            )),
                            "wiggler" => Some(format!(
                                "Center wiggler on {work_offset} datum edge/center -> set {work_offset} X0/Y0"
                            )),
                            "zero_point_fixture" => Some(format!(
                                "Lock workpiece into zero-point fixture receiver -> confirm {work_offset} active"
                            )),
                            _ => None,
                        } {
                            push_item(preset_line);
                        } else if !from_datum.is_empty() {
                            push_item(format!(
                                "Pick up {work_offset} XY origin via {} ({from_datum})",
                                xy_kind.replace('_', " ")
                            ));
                        } else {
                            push_item(format!(
                                "Pick up {work_offset} XY origin via {}",
                                xy_kind.replace('_', " ")
                            ));
                        }
                        let rot_text = match rot_kind {
                            "edge_two_point" => format!(
                                "Tram {} parallel to X-axis with dial test indicator (<= 0.01mm over {:.0}mm)",
                                if rot_datum.is_empty() { "rear wall" } else { &rot_datum },
                                edge_span
                            ),
                            "slot_angle" => format!(
                                "Tram slot wall ({}) parallel to X-axis with dial test indicator",
                                if rot_datum.is_empty() { "datum slot" } else { &rot_datum }
                            ),
                            "fixed_jaw" => format!(
                                "Verify {} seated flat against fixed vise jaw (Z-rotation locked)",
                                if rot_datum.is_empty() { "finished wall" } else { &rot_datum }
                            ),
                            "dowel_pins" => "Verify workpiece seated flush on both subplate dowel pins (XY + angle locked)".to_string(),
                            "soft_jaw_pocket" => "Verify workpiece seated flush inside machined soft-jaw pocket".to_string(),
                            "two_bores" | "two_bosses" | "two_features" => format!(
                                "Indicate {} & {} (span {:.1}mm) to align X-axis angle",
                                if from_datum.is_empty() { "Feature A" } else { &from_datum },
                                if datum_b.is_empty() { "Feature B" } else { &datum_b },
                                nom_span
                            ),
                            _ => "Axisymmetric part - verify concentric alignment".to_string(),
                        };
                        push_item(rot_text);
                        if is_parallels_z && z_offset_mm > 1e-3 {
                            push_item(format!(
                                "Z0: Touch parallels top -> set {work_offset} Z = -{z_offset_mm:.3}mm ({work_offset} Z0 = parallels + {z_offset_mm:.3}mm finished top face)"
                            ));
                        } else {
                            push_item(format!(
                                "Set {work_offset} Z0 ({}) and verify {work_offset} active before Cycle Start",
                                z_kind.replace('_', " ")
                            ));
                        }
                        drop(push_item);
                        let trimmed_note = manual_note.trim();
                        if !trimmed_note.is_empty()
                            && !checklist.iter().any(|item| item.contains(trimmed_note))
                        {
                            let idx = checklist.len() + 1;
                            checklist.push(format!("{idx}. NOTE: {trimmed_note}"));
                        }
                        let reason = format!(
                            "CONFIRM {} DATUM LOCATED BEFORE CUTTING OP {}",
                            work_offset, setup.index
                        );
                        let cp = json!({
                            "kind": "locate_datum",
                            "title": format!("Locate {} Datum ({})", work_offset, xy_kind.replace('_', " ")),
                            "work_offset": work_offset,
                            "action": manual_method,
                            "checklist": checklist,
                            "confirm_label": format!("Confirm {} Datum Set & Resume", work_offset)
                        });
                        if !at_z_home {
                            if last_coolant.is_some() {
                                moves.push(Move { kind: "coolant".into(), coolant: Some("off".into()), ..base.clone() });
                            }
                            moves.push(Move { kind: "rapid".into(), z: Some(retract_z), ..base.clone() });
                            if last_spindle_rpm.is_some() {
                                moves.push(Move { kind: "spindle".into(), spindle_dir: Some("stop".into()), ..base.clone() });
                            }
                        }
                        last_spindle_rpm = None;
                        last_coolant = None;
                        at_z_home = true;
                        moves.push(Move {
                            kind: "pause".into(),
                            meta: build_datum_meta(
                                "manual",
                                None,
                                format!("XY: {} · Rot: {} · Z: {}", xy_kind, rot_kind, z_kind),
                                &manual_method,
                                false,
                                checklist,
                                reason,
                                cp,
                            ),
                            ..base
                        });
                    } else {
                        let p_num = wo_num.saturating_sub(53).clamp(1, 6);
                        let is_op_seed = seed_kind == "operator_seed";
                        let mut checklist = Vec::new();
                        if is_op_seed {
                            checklist.push(format!("1. {seed_note}"));
                            checklist.push(format!(
                                "2. Press Cycle Start: controller captures seed (#121/#122) then auto-probes {} -> {}",
                                if from_datum.is_empty() { xy_kind } else { &from_datum },
                                work_offset
                            ));
                        } else if seed_kind == "coarse_outer_then_fine" {
                            checklist.push("1. Confirm workpiece is clamped securely and spindle/probe path is unobstructed".to_string());
                            checklist.push(format!(
                                "2. Press Cycle Start: coarse outer web search (Q10.) -> fine {} probe -> {}",
                                xy_kind.replace('_', " "),
                                work_offset
                            ));
                        } else {
                            checklist.push("1. Confirm workpiece is clamped securely and spindle/probe path is unobstructed".to_string());
                            checklist.push(format!(
                                "2. Press Cycle Start to auto-probe {} ({}) -> {}",
                                if from_datum.is_empty() { xy_kind } else { &from_datum },
                                xy_kind.replace('_', " "),
                                work_offset
                            ));
                        }
                        if two_feature_mode {
                            checklist.push(format!(
                                "3. Probe measures {} & {}, validates {:.1}mm span (#3000=3), sets {} origin + G68 rotation",
                                if from_datum.is_empty() { "Feature A" } else { &from_datum },
                                if datum_b.is_empty() { "Feature B" } else { &datum_b },
                                nom_span,
                                origin_mode
                            ));
                        } else if g68_active {
                            checklist.push(
                                "3. Controller will run 2-point angle probe (G65 P9843) & enable G68 coordinate rotation"
                                    .to_string(),
                            );
                        }
                        let reason = if is_op_seed {
                            format!("SEED PROBE OVER {} THEN CYCLE START ({})", seed_feature, work_offset)
                        } else {
                            format!("CONFIRM WORKPIECE READY THEN CYCLE START TO AUTO-PROBE {}", work_offset)
                        };
                        let (cp_kind, cp_title, cp_action, cp_confirm) = if is_op_seed {
                            (
                                "operator_seed",
                                format!("Seed Probe Over {}", seed_feature),
                                "operator_seed",
                                "Seed Positioned & Run Probe".to_string(),
                            )
                        } else {
                            (
                                "locate_datum",
                                format!("Auto-Probe {} Datum{}", work_offset, if g68_active { " + G68" } else { "" }),
                                "auto_probe",
                                format!("Confirm & Start {} Auto-Probe", work_offset),
                            )
                        };
                        let cp = json!({
                            "kind": cp_kind,
                            "title": cp_title,
                            "work_offset": work_offset,
                            "action": cp_action,
                            "checklist": checklist,
                            "confirm_label": cp_confirm
                        });

                        if !at_z_home {
                            if last_coolant.is_some() {
                                moves.push(Move { kind: "coolant".into(), coolant: Some("off".into()), ..base.clone() });
                            }
                            moves.push(Move { kind: "rapid".into(), z: Some(retract_z), ..base.clone() });
                            if last_spindle_rpm.is_some() {
                                moves.push(Move { kind: "spindle".into(), spindle_dir: Some("stop".into()), ..base.clone() });
                            }
                        }
                        last_spindle_rpm = None;
                        last_coolant = None;
                        at_z_home = true;
                        moves.push(Move {
                            kind: "pause".into(),
                            meta: build_datum_meta(
                                "probe",
                                Some(p_num),
                                format!("Auto-Probe ({}) XY: {} · Rot: {} · Z: {}", seed_kind, xy_kind, rot_kind, z_kind),
                                &manual_method,
                                g68_active,
                                checklist,
                                reason,
                                cp,
                            ),
                            ..base.clone()
                        });

                        if !tools_used.contains(&probe_tool) {
                            tools_used.push(probe_tool.clone());
                        }
                        if setup_uses_g68 {
                            moves.push(Move { kind: "g69_cancel".into(), ..base.clone() });
                            setup_uses_g68 = false;
                        }
                        moves.push(Move {
                            kind: "tool_change".into(),
                            tool_name: Some(probe_tool.clone()),
                            ..base.clone()
                        });
                        active_tool = Some(probe_tool.clone());

                        let z_clear = (z_surface + 18.0).max(15.0).min(retract_z);
                        let z_probe = (z_surface - 5.0).min(-3.5);
                        let tip_rad = prog
                            .tools
                            .get(&probe_tool)
                            .and_then(|tf| tf.get("tip_dia").or_else(|| tf.get("dia")))
                            .and_then(EvalVal::as_qty)
                            .map(|q| q.value / 2.0)
                            .unwrap_or(3.0);

                        let pbase = Move {
                            tool_name: Some(probe_tool.clone()),
                            ..base.clone()
                        };

                        // 1. Probe ON
                        moves.push(Move {
                            kind: "probe".into(),
                            x: Some(r2(cx)),
                            y: Some(r2(cy)),
                            z: Some(r2(retract_z)),
                            feed: Some(3000.0),
                            feed_mode: Some("mm_min".into()),
                            meta: json!({ "probe_cycle": "on", "work_offset_num": wo_num }),
                            ..pbase.clone()
                        });
                        moves.push(Move {
                            kind: "probe".into(),
                            x: Some(r2(cx)),
                            y: Some(r2(cy)),
                            z: Some(r2(z_clear)),
                            feed: Some(3000.0),
                            feed_mode: Some("mm_min".into()),
                            meta: json!({ "probe_cycle": "protected", "work_offset_num": wo_num }),
                            ..pbase.clone()
                        });

                        // 1b. Optional coarse outer web bootstrap
                        if seed_kind == "coarse_outer_then_fine" {
                            let cw_half = coarse_w / 2.0 + tip_rad + 4.0;
                            let ch_half = coarse_h / 2.0 + tip_rad + 4.0;
                            moves.push(Move {
                                kind: "probe".into(),
                                x: Some(r2(0.0)),
                                y: Some(r2(0.0)),
                                z: Some(r2(z_clear)),
                                feed: Some(3000.0),
                                feed_mode: Some("mm_min".into()),
                                meta: json!({
                                    "probe_cycle": "coarse_outer",
                                    "w_mm": r2(coarse_w),
                                    "h_mm": r2(coarse_h),
                                    "work_offset_num": wo_num,
                                }),
                                ..pbase.clone()
                            });
                            for &(tx, ty) in &[(-cw_half, 0.0), (cw_half, 0.0), (0.0, -ch_half), (0.0, ch_half), (cx, cy)] {
                                moves.push(Move {
                                    kind: "probe".into(),
                                    x: Some(r2(tx)),
                                    y: Some(r2(ty)),
                                    z: Some(r2(z_clear)),
                                    feed: Some(1500.0),
                                    feed_mode: Some("mm_min".into()),
                                    meta: json!({ "probe_cycle": "visual" }),
                                    ..pbase.clone()
                                });
                            }
                        }

                        // 2. XY Primary Datum Probe Cycle
                        if two_feature_mode {
                            setup_uses_g68 = true;
                            let is_boss = matches!(xy_kind, "two_bosses") || matches!(rot_kind, "two_bosses");
                            let r_touch_a = if is_boss {
                                nominal_dia / 2.0 + tip_rad
                            } else {
                                (nominal_dia / 2.0 - tip_rad).max(2.0)
                            };
                            let r_touch_b = if is_boss {
                                dia_b / 2.0 + tip_rad
                            } else {
                                (dia_b / 2.0 - tip_rad).max(2.0)
                            };

                            // Feature A 4-point probe
                            moves.push(Move {
                                kind: "probe".into(),
                                x: Some(r2(cx)),
                                y: Some(r2(cy)),
                                z: Some(r2(z_probe)),
                                feed: Some(3000.0),
                                feed_mode: Some("mm_min".into()),
                                meta: json!({ "probe_cycle": "protected", "work_offset_num": wo_num }),
                                ..pbase.clone()
                            });
                            moves.push(Move {
                                kind: "probe".into(),
                                x: Some(r2(cx + r_touch_a)),
                                y: Some(r2(cy)),
                                z: Some(r2(z_probe)),
                                feed: Some(600.0),
                                feed_mode: Some("mm_min".into()),
                                meta: json!({
                                    "probe_cycle": "two_hole_a",
                                    "dia_mm": r2(nominal_dia),
                                    "tol_mm": tol_dia,
                                    "work_offset_num": wo_num,
                                }),
                                ..pbase.clone()
                            });
                            for &(tx, ty) in &[
                                (cx - r_touch_a, cy),
                                (cx, cy),
                                (cx, cy + r_touch_a),
                                (cx, cy - r_touch_a),
                                (cx, cy),
                            ] {
                                moves.push(Move {
                                    kind: "probe".into(),
                                    x: Some(r2(tx)),
                                    y: Some(r2(ty)),
                                    z: Some(r2(z_probe)),
                                    feed: Some(600.0),
                                    feed_mode: Some("mm_min".into()),
                                    meta: json!({ "probe_cycle": "visual" }),
                                    ..pbase.clone()
                                });
                            }
                            // Retract & glide protected to Feature B
                            moves.push(Move {
                                kind: "probe".into(),
                                x: Some(r2(cx)),
                                y: Some(r2(cy)),
                                z: Some(r2(z_clear)),
                                feed: Some(3000.0),
                                feed_mode: Some("mm_min".into()),
                                meta: json!({ "probe_cycle": "protected", "work_offset_num": wo_num }),
                                ..pbase.clone()
                            });
                            moves.push(Move {
                                kind: "probe".into(),
                                x: Some(r2(cx2)),
                                y: Some(r2(cy2)),
                                z: Some(r2(z_clear)),
                                feed: Some(3000.0),
                                feed_mode: Some("mm_min".into()),
                                meta: json!({ "probe_cycle": "protected_xy", "work_offset_num": wo_num }),
                                ..pbase.clone()
                            });
                            moves.push(Move {
                                kind: "probe".into(),
                                x: Some(r2(cx2)),
                                y: Some(r2(cy2)),
                                z: Some(r2(z_probe)),
                                feed: Some(3000.0),
                                feed_mode: Some("mm_min".into()),
                                meta: json!({ "probe_cycle": "protected", "work_offset_num": wo_num }),
                                ..pbase.clone()
                            });
                            // Feature B 4-point probe + span check + midpoint/origin + G10 + G68
                            moves.push(Move {
                                kind: "probe".into(),
                                x: Some(r2(cx2 + r_touch_b)),
                                y: Some(r2(cy2)),
                                z: Some(r2(z_probe)),
                                feed: Some(600.0),
                                feed_mode: Some("mm_min".into()),
                                meta: json!({
                                    "probe_cycle": "two_hole_b",
                                    "dia_mm": r2(dia_b),
                                    "tol_mm": tol_dia,
                                    "nominal_span_mm": r2(nom_span),
                                    "origin_mode": origin_mode,
                                    "work_offset": work_offset,
                                    "work_offset_num": wo_num,
                                    "p_num": p_num,
                                }),
                                ..pbase.clone()
                            });
                            for &(tx, ty) in &[
                                (cx2 - r_touch_b, cy2),
                                (cx2, cy2),
                                (cx2, cy2 + r_touch_b),
                                (cx2, cy2 - r_touch_b),
                                (cx2, cy2),
                            ] {
                                moves.push(Move {
                                    kind: "probe".into(),
                                    x: Some(r2(tx)),
                                    y: Some(r2(ty)),
                                    z: Some(r2(z_probe)),
                                    feed: Some(600.0),
                                    feed_mode: Some("mm_min".into()),
                                    meta: json!({ "probe_cycle": "visual" }),
                                    ..pbase.clone()
                                });
                            }
                            moves.push(Move {
                                kind: "probe".into(),
                                x: Some(r2(cx2)),
                                y: Some(r2(cy2)),
                                z: Some(r2(z_clear)),
                                feed: Some(3000.0),
                                feed_mode: Some("mm_min".into()),
                                meta: json!({ "probe_cycle": "protected", "work_offset_num": wo_num }),
                                ..pbase.clone()
                            });
                        } else if matches!(xy_kind, "bore" | "boss") {
                            let r_touch = if xy_kind == "boss" {
                                nominal_dia / 2.0 + tip_rad
                            } else {
                                (nominal_dia / 2.0 - tip_rad).max(2.0)
                            };
                            if xy_kind == "bore" {
                                moves.push(Move {
                                    kind: "probe".into(),
                                    x: Some(r2(cx)),
                                    y: Some(r2(cy)),
                                    z: Some(r2(z_probe)),
                                    feed: Some(3000.0),
                                    feed_mode: Some("mm_min".into()),
                                    meta: json!({ "probe_cycle": "protected", "work_offset_num": wo_num }),
                                    ..pbase.clone()
                                });
                            }
                            moves.push(Move {
                                kind: "probe".into(),
                                x: Some(r2(cx + r_touch)),
                                y: Some(r2(cy)),
                                z: Some(r2(z_probe)),
                                feed: Some(600.0),
                                feed_mode: Some("mm_min".into()),
                                meta: json!({
                                    "probe_cycle": xy_kind,
                                    "dia_mm": r2(nominal_dia),
                                    "tol_mm": tol_dia,
                                    "work_offset_num": wo_num,
                                }),
                                ..pbase.clone()
                            });
                            for &(tx, ty) in &[
                                (cx - r_touch, cy),
                                (cx, cy),
                                (cx, cy + r_touch),
                                (cx, cy - r_touch),
                                (cx, cy),
                            ] {
                                moves.push(Move {
                                    kind: "probe".into(),
                                    x: Some(r2(tx)),
                                    y: Some(r2(ty)),
                                    z: Some(r2(if xy_kind == "boss" { z_clear } else { z_probe })),
                                    feed: Some(600.0),
                                    feed_mode: Some("mm_min".into()),
                                    meta: json!({ "probe_cycle": "visual" }),
                                    ..pbase.clone()
                                });
                            }
                            moves.push(Move {
                                kind: "probe".into(),
                                x: Some(r2(cx)),
                                y: Some(r2(cy)),
                                z: Some(r2(z_clear)),
                                feed: Some(3000.0),
                                feed_mode: Some("mm_min".into()),
                                meta: json!({ "probe_cycle": "protected", "work_offset_num": wo_num }),
                                ..pbase.clone()
                            });
                        } else if matches!(xy_kind, "rect_web" | "rect_pocket") {
                            let is_web = xy_kind == "rect_web";
                            let hx = if is_web {
                                rect_w / 2.0 + tip_rad
                            } else {
                                (rect_w / 2.0 - tip_rad).max(2.0)
                            };
                            let hy = if is_web {
                                rect_h / 2.0 + tip_rad
                            } else {
                                (rect_h / 2.0 - tip_rad).max(2.0)
                            };
                            let z_touch = if is_web { z_probe } else { z_probe };
                            if !is_web {
                                moves.push(Move {
                                    kind: "probe".into(),
                                    x: Some(r2(cx)),
                                    y: Some(r2(cy)),
                                    z: Some(r2(z_touch)),
                                    feed: Some(3000.0),
                                    feed_mode: Some("mm_min".into()),
                                    meta: json!({ "probe_cycle": "protected", "work_offset_num": wo_num }),
                                    ..pbase.clone()
                                });
                            }
                            moves.push(Move {
                                kind: "probe".into(),
                                x: Some(r2(cx + hx)),
                                y: Some(r2(cy)),
                                z: Some(r2(if is_web { z_clear } else { z_touch })),
                                feed: Some(600.0),
                                feed_mode: Some("mm_min".into()),
                                meta: json!({
                                    "probe_cycle": xy_kind,
                                    "w_mm": r2(rect_w),
                                    "h_mm": r2(rect_h),
                                    "tol_mm": tol_dia,
                                    "work_offset_num": wo_num,
                                }),
                                ..pbase.clone()
                            });
                            for &(tx, ty) in &[
                                (cx - hx, cy),
                                (cx, cy),
                                (cx, cy + hy),
                                (cx, cy - hy),
                                (cx, cy),
                            ] {
                                moves.push(Move {
                                    kind: "probe".into(),
                                    x: Some(r2(tx)),
                                    y: Some(r2(ty)),
                                    z: Some(r2(if is_web { z_clear } else { z_touch })),
                                    feed: Some(600.0),
                                    feed_mode: Some("mm_min".into()),
                                    meta: json!({ "probe_cycle": "visual" }),
                                    ..pbase.clone()
                                });
                            }
                            moves.push(Move {
                                kind: "probe".into(),
                                x: Some(r2(cx)),
                                y: Some(r2(cy)),
                                z: Some(r2(z_clear)),
                                feed: Some(3000.0),
                                feed_mode: Some("mm_min".into()),
                                meta: json!({ "probe_cycle": "protected", "work_offset_num": wo_num }),
                                ..pbase.clone()
                            });
                        } else if xy_kind == "slot_center" {
                            let half_w = (rect_w / 2.0 - tip_rad).max(1.5);
                            let (p1, p2) = if slot_axis.eq_ignore_ascii_case("y") {
                                ((cx + half_w, cy), (cx - half_w, cy))
                            } else {
                                ((cx, cy + half_w), (cx, cy - half_w))
                            };
                            moves.push(Move {
                                kind: "probe".into(),
                                x: Some(r2(cx)),
                                y: Some(r2(cy)),
                                z: Some(r2(z_probe)),
                                feed: Some(3000.0),
                                feed_mode: Some("mm_min".into()),
                                meta: json!({ "probe_cycle": "protected", "work_offset_num": wo_num }),
                                ..pbase.clone()
                            });
                            moves.push(Move {
                                kind: "probe".into(),
                                x: Some(r2(p1.0)),
                                y: Some(r2(p1.1)),
                                z: Some(r2(z_probe)),
                                feed: Some(600.0),
                                feed_mode: Some("mm_min".into()),
                                meta: json!({
                                    "probe_cycle": "slot_center",
                                    "w_mm": r2(rect_w),
                                    "tol_mm": tol_dia,
                                    "slot_axis": slot_axis,
                                    "work_offset_num": wo_num,
                                }),
                                ..pbase.clone()
                            });
                            moves.push(Move {
                                kind: "probe".into(),
                                x: Some(r2(p2.0)),
                                y: Some(r2(p2.1)),
                                z: Some(r2(z_probe)),
                                feed: Some(600.0),
                                feed_mode: Some("mm_min".into()),
                                meta: json!({ "probe_cycle": "visual" }),
                                ..pbase.clone()
                            });
                            moves.push(Move {
                                kind: "probe".into(),
                                x: Some(r2(cx)),
                                y: Some(r2(cy)),
                                z: Some(r2(z_clear)),
                                feed: Some(3000.0),
                                feed_mode: Some("mm_min".into()),
                                meta: json!({ "probe_cycle": "protected", "work_offset_num": wo_num }),
                                ..pbase.clone()
                            });
                        } else if is_two_slots {
                            let half_sw = (slot_w_each / 2.0 - tip_rad).max(1.5);
                            let p_num = wo_num.saturating_sub(53).clamp(1, 6);
                            moves.push(Move {
                                kind: "probe".into(),
                                x: Some(r2(cx)),
                                y: Some(r2(cy)),
                                z: Some(r2(z_probe)),
                                feed: Some(3000.0),
                                feed_mode: Some("mm_min".into()),
                                meta: json!({ "probe_cycle": "protected", "work_offset_num": wo_num }),
                                ..pbase.clone()
                            });
                            moves.push(Move {
                                kind: "probe".into(),
                                x: Some(r2(cx + half_sw)),
                                y: Some(r2(cy)),
                                z: Some(r2(z_probe)),
                                feed: Some(600.0),
                                feed_mode: Some("mm_min".into()),
                                meta: json!({
                                    "probe_cycle": "two_slots_a",
                                    "slot_w_mm": r2(slot_w_each),
                                    "slot_len_mm": r2(rect_h),
                                    "tol_mm": tol_dia,
                                    "work_offset_num": wo_num,
                                }),
                                ..pbase.clone()
                            });
                            moves.push(Move {
                                kind: "probe".into(),
                                x: Some(r2(cx)),
                                y: Some(r2(cy)),
                                z: Some(r2(z_clear)),
                                feed: Some(3000.0),
                                feed_mode: Some("mm_min".into()),
                                meta: json!({ "probe_cycle": "protected", "work_offset_num": wo_num }),
                                ..pbase.clone()
                            });
                            moves.push(Move {
                                kind: "probe".into(),
                                x: Some(r2(cx2)),
                                y: Some(r2(cy2)),
                                z: Some(r2(z_clear)),
                                feed: Some(3000.0),
                                feed_mode: Some("mm_min".into()),
                                meta: json!({ "probe_cycle": "protected_xy", "work_offset_num": wo_num }),
                                ..pbase.clone()
                            });
                            moves.push(Move {
                                kind: "probe".into(),
                                x: Some(r2(cx2)),
                                y: Some(r2(cy2)),
                                z: Some(r2(z_probe)),
                                feed: Some(3000.0),
                                feed_mode: Some("mm_min".into()),
                                meta: json!({ "probe_cycle": "protected", "work_offset_num": wo_num }),
                                ..pbase.clone()
                            });
                            moves.push(Move {
                                kind: "probe".into(),
                                x: Some(r2(cx2 + half_sw)),
                                y: Some(r2(cy2)),
                                z: Some(r2(z_probe)),
                                feed: Some(600.0),
                                feed_mode: Some("mm_min".into()),
                                meta: json!({
                                    "probe_cycle": "two_slots_b",
                                    "slot_w_mm": r2(slot_w_each),
                                    "slot_len_mm": r2(rect_h),
                                    "tol_mm": tol_dia,
                                    "p_num": p_num,
                                    "work_offset": work_offset,
                                    "work_offset_num": wo_num,
                                }),
                                ..pbase.clone()
                            });
                            moves.push(Move {
                                kind: "probe".into(),
                                x: Some(r2(cx2)),
                                y: Some(r2(cy2)),
                                z: Some(r2(z_clear)),
                                feed: Some(3000.0),
                                feed_mode: Some("mm_min".into()),
                                meta: json!({ "probe_cycle": "protected", "work_offset_num": wo_num }),
                                ..pbase.clone()
                            });
                        } else if is_x_web {
                            let hx = rect_w / 2.0 + tip_rad;
                            moves.push(Move {
                                kind: "probe".into(),
                                x: Some(r2(cx + hx)),
                                y: Some(r2(cy)),
                                z: Some(r2(z_clear)),
                                feed: Some(600.0),
                                feed_mode: Some("mm_min".into()),
                                meta: json!({
                                    "probe_cycle": "x_web",
                                    "w_mm": r2(rect_w),
                                    "y_edge_mm": r2(y_offset_mm),
                                    "tol_mm": tol_dia,
                                    "work_offset_num": wo_num,
                                }),
                                ..pbase.clone()
                            });
                            moves.push(Move {
                                kind: "probe".into(),
                                x: Some(r2(cx)),
                                y: Some(r2(cy)),
                                z: Some(r2(z_clear)),
                                feed: Some(3000.0),
                                feed_mode: Some("mm_min".into()),
                                meta: json!({ "probe_cycle": "protected", "work_offset_num": wo_num }),
                                ..pbase.clone()
                            });
                        } else if is_end_wall {
                            moves.push(Move {
                                kind: "probe".into(),
                                x: Some(r2(x_offset_mm)),
                                y: Some(r2(y_offset_mm)),
                                z: Some(r2(z_clear)),
                                feed: Some(600.0),
                                feed_mode: Some("mm_min".into()),
                                meta: json!({
                                    "probe_cycle": "end_wall",
                                    "x_edge_mm": r2(x_offset_mm),
                                    "y_edge_mm": r2(y_offset_mm),
                                    "tol_mm": tol_dia,
                                    "work_offset_num": wo_num,
                                }),
                                ..pbase.clone()
                            });
                            moves.push(Move {
                                kind: "probe".into(),
                                x: Some(r2(cx)),
                                y: Some(r2(cy)),
                                z: Some(r2(z_clear)),
                                feed: Some(3000.0),
                                feed_mode: Some("mm_min".into()),
                                meta: json!({ "probe_cycle": "protected", "work_offset_num": wo_num }),
                                ..pbase.clone()
                            });
                        } else if xy_kind == "arc_three_point" {
                            let r_arc = (nominal_dia / 2.0 - tip_rad).max(2.0);
                            let a1 = start_deg.to_radians();
                            let a2 = (start_deg + sweep_deg * 0.5).to_radians();
                            let a3 = (start_deg + sweep_deg).to_radians();
                            moves.push(Move {
                                kind: "probe".into(),
                                x: Some(r2(cx)),
                                y: Some(r2(cy)),
                                z: Some(r2(z_probe)),
                                feed: Some(3000.0),
                                feed_mode: Some("mm_min".into()),
                                meta: json!({ "probe_cycle": "protected", "work_offset_num": wo_num }),
                                ..pbase.clone()
                            });
                            moves.push(Move {
                                kind: "probe".into(),
                                x: Some(r2(cx + r_arc * a1.cos())),
                                y: Some(r2(cy + r_arc * a1.sin())),
                                z: Some(r2(z_probe)),
                                feed: Some(600.0),
                                feed_mode: Some("mm_min".into()),
                                meta: json!({
                                    "probe_cycle": "arc_three_point",
                                    "dia_mm": r2(nominal_dia),
                                    "start_deg": r2(start_deg),
                                    "sweep_deg": r2(sweep_deg),
                                    "tol_mm": tol_dia,
                                    "work_offset_num": wo_num,
                                }),
                                ..pbase.clone()
                            });
                            for &ang in &[a2, a3] {
                                moves.push(Move {
                                    kind: "probe".into(),
                                    x: Some(r2(cx + r_arc * ang.cos())),
                                    y: Some(r2(cy + r_arc * ang.sin())),
                                    z: Some(r2(z_probe)),
                                    feed: Some(600.0),
                                    feed_mode: Some("mm_min".into()),
                                    meta: json!({ "probe_cycle": "visual" }),
                                    ..pbase.clone()
                                });
                            }
                            moves.push(Move {
                                kind: "probe".into(),
                                x: Some(r2(cx)),
                                y: Some(r2(cy)),
                                z: Some(r2(z_clear)),
                                feed: Some(3000.0),
                                feed_mode: Some("mm_min".into()),
                                meta: json!({ "probe_cycle": "protected", "work_offset_num": wo_num }),
                                ..pbase.clone()
                            });
                        }

                        // 3. 2-Point Edge / Slot Angle Probe + G68 Coordinate Rotation (when not already handled by two-feature)
                        if !two_feature_mode && matches!(rot_kind, "edge_two_point" | "slot_angle") {
                            setup_uses_g68 = true;
                            let half_span = (edge_span / 2.0).max(15.0);
                            let y_sign = if edge_y >= 0.0 { 1.0 } else { -1.0 };
                            let y_app = if rot_kind == "slot_angle" {
                                cy
                            } else {
                                edge_y + y_sign * (tip_rad + 6.0)
                            };
                            let y_touch = if rot_kind == "slot_angle" {
                                cy + (rect_w / 2.0 - tip_rad).max(1.5)
                            } else {
                                edge_y + y_sign * tip_rad
                            };
                            let z_edge = (z_surface - 4.0).min(-4.0);
                            let ang_cycle = if rot_kind == "slot_angle" { "slot_angle" } else { "edge_angle" };

                            // Point 1 at (-half_span, y_touch)
                            moves.push(Move {
                                kind: "probe".into(),
                                x: Some(r2(-half_span)),
                                y: Some(r2(y_app)),
                                z: Some(r2(z_clear)),
                                feed: Some(3000.0),
                                feed_mode: Some("mm_min".into()),
                                meta: json!({ "probe_cycle": "protected_xy", "work_offset_num": wo_num }),
                                ..pbase.clone()
                            });
                            moves.push(Move {
                                kind: "probe".into(),
                                x: Some(r2(-half_span)),
                                y: Some(r2(y_app)),
                                z: Some(r2(z_edge)),
                                feed: Some(3000.0),
                                feed_mode: Some("mm_min".into()),
                                meta: json!({ "probe_cycle": "protected", "work_offset_num": wo_num }),
                                ..pbase.clone()
                            });
                            moves.push(Move {
                                kind: "probe".into(),
                                x: Some(r2(-half_span)),
                                y: Some(r2(y_touch)),
                                z: Some(r2(z_edge)),
                                feed: Some(600.0),
                                feed_mode: Some("mm_min".into()),
                                meta: json!({
                                    "probe_cycle": ang_cycle,
                                    "span_half_mm": r2(half_span),
                                    "edge_y_mm": r2(if rot_kind == "slot_angle" { y_touch } else { edge_y }),
                                    "z_edge_mm": r2(z_edge),
                                    "work_offset_num": wo_num,
                                }),
                                ..pbase.clone()
                            });
                            // Point 2 at (+half_span, y_touch)
                            moves.push(Move {
                                kind: "probe".into(),
                                x: Some(r2(-half_span)),
                                y: Some(r2(y_app)),
                                z: Some(r2(z_edge)),
                                feed: Some(3000.0),
                                feed_mode: Some("mm_min".into()),
                                meta: json!({ "probe_cycle": "visual" }),
                                ..pbase.clone()
                            });
                            moves.push(Move {
                                kind: "probe".into(),
                                x: Some(r2(half_span)),
                                y: Some(r2(y_app)),
                                z: Some(r2(z_edge)),
                                feed: Some(3000.0),
                                feed_mode: Some("mm_min".into()),
                                meta: json!({ "probe_cycle": "visual" }),
                                ..pbase.clone()
                            });
                            moves.push(Move {
                                kind: "probe".into(),
                                x: Some(r2(half_span)),
                                y: Some(r2(y_touch)),
                                z: Some(r2(z_edge)),
                                feed: Some(600.0),
                                feed_mode: Some("mm_min".into()),
                                meta: json!({ "probe_cycle": "visual" }),
                                ..pbase.clone()
                            });
                            moves.push(Move {
                                kind: "probe".into(),
                                x: Some(r2(half_span)),
                                y: Some(r2(y_app)),
                                z: Some(r2(z_clear)),
                                feed: Some(3000.0),
                                feed_mode: Some("mm_min".into()),
                                meta: json!({ "probe_cycle": "protected", "work_offset_num": wo_num }),
                                ..pbase.clone()
                            });
                        }

                        // 4. Single-surface or Shelf Z probe
                        let (sx_z, sy_z) = z_at_xy.unwrap_or_else(|| {
                            if two_feature_mode {
                                ((cx + cx2) * 0.5, (cy + cy2) * 0.5)
                            } else if matches!(xy_kind, "bore" | "boss") {
                                let def_x = (cx + nominal_dia / 2.0 + 14.0)
                                    .clamp(-sx / 2.0 + 10.0, sx / 2.0 - 10.0);
                                (def_x, cy)
                            } else {
                                (0.0, 0.0)
                            }
                        });
                        let z_cycle = if z_kind == "shelf" {
                            "shelf_z"
                        } else if is_parallels_z {
                            "parallels_z"
                        } else {
                            "surface_z"
                        };
                        moves.push(Move {
                            kind: "probe".into(),
                            x: Some(r2(sx_z)),
                            y: Some(r2(sy_z)),
                            z: Some(r2(z_clear)),
                            feed: Some(3000.0),
                            feed_mode: Some("mm_min".into()),
                            meta: json!({ "probe_cycle": "protected_xy", "work_offset_num": wo_num }),
                            ..pbase.clone()
                        });
                        moves.push(Move {
                            kind: "probe".into(),
                            x: Some(r2(sx_z)),
                            y: Some(r2(sy_z)),
                            z: Some(r2(z_surface)),
                            feed: Some(600.0),
                            feed_mode: Some("mm_min".into()),
                            meta: json!({
                                "probe_cycle": z_cycle,
                                "z_surface_mm": r2(z_surface),
                                "tol_mm": r2(z_tol),
                                "work_offset_num": wo_num,
                            }),
                            ..pbase.clone()
                        });
                        moves.push(Move {
                            kind: "probe".into(),
                            x: Some(r2(sx_z)),
                            y: Some(r2(sy_z)),
                            z: Some(r2(z_clear)),
                            feed: Some(3000.0),
                            feed_mode: Some("mm_min".into()),
                            meta: json!({ "probe_cycle": "visual" }),
                            ..pbase.clone()
                        });

                        // 5. Probe OFF & retract
                        moves.push(Move {
                            kind: "probe".into(),
                            x: Some(r2(sx_z)),
                            y: Some(r2(sy_z)),
                            z: Some(r2(retract_z)),
                            feed: Some(3000.0),
                            feed_mode: Some("mm_min".into()),
                            meta: json!({ "probe_cycle": "off", "work_offset_num": wo_num }),
                            ..pbase
                        });
                    }
                    continue;
                }

                if op.kind == "datum_pickup" {
                    let work_offset = op
                        .fields
                        .get("work_offset")
                        .and_then(EvalVal::as_str)
                        .filter(|s| !s.is_empty())
                        .unwrap_or(&setup_work_offset)
                        .to_string();
                    let wo_num: u64 = work_offset
                        .trim()
                        .trim_start_matches('G')
                        .trim_start_matches('g')
                        .parse()
                        .unwrap_or(53 + setup.index as u64);
                    let from_datum = op
                        .fields
                        .get("from_datum")
                        .and_then(EvalVal::as_str)
                        .unwrap_or("")
                        .to_string();
                    let feature_type = op
                        .fields
                        .get("feature_type")
                        .and_then(EvalVal::as_str)
                        .unwrap_or("bore");
                    let nominal_dia = q_or(op.fields.get("nominal_dia"), 32.0);
                    let tol_dia = q_or(op.fields.get("tol_dia"), 0.05);
                    let z_surface = q_or(op.fields.get("z_surface"), 0.0);
                    let flip_note = op
                        .fields
                        .get("flip_note")
                        .and_then(EvalVal::as_str)
                        .unwrap_or("Flip workpiece and clamp securely in fixture")
                        .to_string();
                    let manual_method = op
                        .fields
                        .get("manual_method")
                        .and_then(EvalVal::as_str)
                        .unwrap_or("manual_datum_pickup")
                        .to_string();
                    let manual_note = op
                        .fields
                        .get("manual_note")
                        .and_then(EvalVal::as_str)
                        .unwrap_or("")
                        .to_string();
                    let probe_tool = op
                        .fields
                        .get("probe_tool")
                        .and_then(EvalVal::as_str)
                        .unwrap_or("")
                        .to_string();

                    let use_probe = has_probe && !probe_tool.is_empty();
                    if is_guided {
                        let p_num = wo_num.saturating_sub(53).clamp(1, 6);
                        let checklist = vec![
                            format!("1. {flip_note}"),
                            format!(
                                "2. #3006=1: Jog to {from_datum} ({feature_type}) -> #101=#5021, #102=#5022; touch Z -> #103=#5023"
                            ),
                            format!(
                                "3. Controller runs #3000 sanity check & writes G10 L2 P{p_num} X#101 Y#102 Z#103 ({work_offset})"
                            ),
                        ];
                        let reason = format!("GUIDED MACRO CAPTURE -> {work_offset} (G10 L2 P{p_num})");
                        if !at_z_home {
                            if last_coolant.is_some() {
                                moves.push(Move { kind: "coolant".into(), coolant: Some("off".into()), ..base.clone() });
                            }
                            moves.push(Move { kind: "rapid".into(), z: Some(retract_z), ..base.clone() });
                            if last_spindle_rpm.is_some() {
                                moves.push(Move { kind: "spindle".into(), spindle_dir: Some("stop".into()), ..base.clone() });
                            }
                        }
                        last_spindle_rpm = None;
                        last_coolant = None;
                        at_z_home = true;
                        moves.push(Move {
                            kind: "pause".into(),
                            meta: json!({
                                "mode": "guided_macro",
                                "work_offset": work_offset,
                                "work_offset_num": wo_num,
                                "p_num": p_num,
                                "from_datum": from_datum,
                                "flip_note": flip_note,
                                "manual_method": "guided_macro_b",
                                "manual_note": manual_note,
                                "z_offset_mm": r2(z_surface),
                                "g68_active": false,
                                "checklist": checklist,
                                "reason": reason,
                                "checkpoint": {
                                    "kind": "guided_capture",
                                    "title": format!("Guided Macro Capture -> {work_offset}"),
                                    "work_offset": work_offset,
                                    "action": "guided_macro_capture",
                                    "checklist": checklist,
                                    "confirm_label": format!("Capture Position & Store {work_offset}")
                                }
                            }),
                            ..base
                        });
                    } else if !use_probe {
                        let mut checklist = vec![format!("1. {flip_note}")];
                        if !manual_note.is_empty() {
                            checklist.push(format!("2. {manual_note}"));
                        } else {
                            checklist.push(format!(
                                "2. Pick up {work_offset} XY/Z datum from {from_datum} ({feature_type})"
                            ));
                        }
                        checklist.push(format!(
                            "3. Verify {work_offset} active on controller before pressing Cycle Start"
                        ));
                        let reason = format!(
                            "CONFIRM {} DATUM PICKUP BEFORE CUTTING OP {}",
                            work_offset, setup.index
                        );
                        if !at_z_home {
                            if last_coolant.is_some() {
                                moves.push(Move { kind: "coolant".into(), coolant: Some("off".into()), ..base.clone() });
                            }
                            moves.push(Move { kind: "rapid".into(), z: Some(retract_z), ..base.clone() });
                            if last_spindle_rpm.is_some() {
                                moves.push(Move { kind: "spindle".into(), spindle_dir: Some("stop".into()), ..base.clone() });
                            }
                        }
                        last_spindle_rpm = None;
                        last_coolant = None;
                        at_z_home = true;
                        moves.push(Move {
                            kind: "pause".into(),
                            meta: json!({
                                "mode": "manual",
                                "work_offset": work_offset,
                                "from_datum": from_datum,
                                "flip_note": flip_note,
                                "manual_method": manual_method,
                                "manual_note": manual_note,
                                "checklist": checklist,
                                "reason": reason,
                                "checkpoint": {
                                    "kind": "locate_datum",
                                    "title": step.title,
                                    "work_offset": work_offset,
                                    "action": "manual_pickup",
                                    "checklist": checklist,
                                    "confirm_label": format!("Confirm {} Datum Set & Resume", work_offset)
                                }
                            }),
                            ..base
                        });
                    } else {
                        let checklist = vec![
                            format!("1. {flip_note}"),
                            format!(
                                "2. Press Cycle Start to auto-probe {from_datum} ({feature_type} D{:.1}mm) & Z{:.1}mm -> {work_offset}",
                                nominal_dia, z_surface
                            ),
                        ];
                        let reason = format!(
                            "FLIP AND CLAMP FOR OP {} THEN CYCLE START TO AUTO-PROBE {}",
                            setup.index, work_offset
                        );
                        if !at_z_home {
                            if last_coolant.is_some() {
                                moves.push(Move { kind: "coolant".into(), coolant: Some("off".into()), ..base.clone() });
                            }
                            moves.push(Move { kind: "rapid".into(), z: Some(retract_z), ..base.clone() });
                            if last_spindle_rpm.is_some() {
                                moves.push(Move { kind: "spindle".into(), spindle_dir: Some("stop".into()), ..base.clone() });
                            }
                        }
                        last_spindle_rpm = None;
                        last_coolant = None;
                        at_z_home = true;
                        moves.push(Move {
                            kind: "pause".into(),
                            meta: json!({
                                "mode": "probe",
                                "work_offset": work_offset,
                                "from_datum": from_datum,
                                "flip_note": flip_note,
                                "manual_method": manual_method,
                                "manual_note": manual_note,
                                "checklist": checklist,
                                "reason": reason,
                                "checkpoint": {
                                    "kind": "locate_datum",
                                    "title": step.title,
                                    "work_offset": work_offset,
                                    "action": "auto_probe",
                                    "checklist": checklist,
                                    "confirm_label": format!("Confirm & Start {} Auto-Probe", work_offset)
                                }
                            }),
                            ..base.clone()
                        });

                        if !tools_used.contains(&probe_tool) {
                            tools_used.push(probe_tool.clone());
                        }
                        if setup_uses_g68 {
                            moves.push(Move { kind: "g69_cancel".into(), ..base.clone() });
                            setup_uses_g68 = false;
                        }
                        moves.push(Move {
                            kind: "tool_change".into(),
                            tool_name: Some(probe_tool.clone()),
                            ..base.clone()
                        });
                        active_tool = Some(probe_tool.clone());

                        // Resolve target datum XY (transformed from publishing setup into current setup)
                        let (cx, cy) = if let Some(&(src_rot, raw_cx, raw_cy)) =
                            published_datum_xy.get(&from_datum)
                        {
                            let rel = crate::motion::mat3i_mul(cur_rot_inv, src_rot);
                            let v = crate::motion::mat3i_apply_f64(rel, [raw_cx, raw_cy, 0.0]);
                            (v[0], v[1])
                        } else {
                            (0.0, 0.0)
                        };
                        let z_clear = (z_surface + 15.0).min(retract_z);
                        let z_probe = (z_surface - 7.5).min(-3.0);
                        let tip_rad = prog
                            .tools
                            .get(&probe_tool)
                            .and_then(|tf| tf.get("tip_dia").or_else(|| tf.get("dia")))
                            .and_then(EvalVal::as_qty)
                            .map(|q| q.value / 2.0)
                            .unwrap_or(3.0);

                        let pbase = Move {
                            tool_name: Some(probe_tool.clone()),
                            ..base.clone()
                        };
                        // 1. Probe ON
                        moves.push(Move {
                            kind: "probe".into(),
                            x: Some(r2(cx)),
                            y: Some(r2(cy)),
                            z: Some(r2(retract_z)),
                            feed: Some(3000.0),
                            feed_mode: Some("mm_min".into()),
                            meta: json!({
                                "probe_cycle": "on",
                                "work_offset_num": wo_num,
                            }),
                            ..pbase.clone()
                        });
                        // 2. Protected positioning above datum feature
                        moves.push(Move {
                            kind: "probe".into(),
                            x: Some(r2(cx)),
                            y: Some(r2(cy)),
                            z: Some(r2(z_clear)),
                            feed: Some(3000.0),
                            feed_mode: Some("mm_min".into()),
                            meta: json!({
                                "probe_cycle": "protected",
                                "work_offset_num": wo_num,
                            }),
                            ..pbase.clone()
                        });

                        if feature_type != "surface_z" {
                            let r_touch = if feature_type == "boss" {
                                nominal_dia / 2.0 + tip_rad
                            } else {
                                (nominal_dia / 2.0 - tip_rad).max(2.0)
                            };
                            // Protected plunge into bore center
                            moves.push(Move {
                                kind: "probe".into(),
                                x: Some(r2(cx)),
                                y: Some(r2(cy)),
                                z: Some(r2(z_probe)),
                                feed: Some(3000.0),
                                feed_mode: Some("mm_min".into()),
                                meta: json!({
                                    "probe_cycle": "protected",
                                    "work_offset_num": wo_num,
                                }),
                                ..pbase.clone()
                            });
                            // 4-point bore/boss probe touch (first move emits Renishaw G65 P9814)
                            let cycle_tag = if feature_type == "boss" { "boss" } else { "bore" };
                            moves.push(Move {
                                kind: "probe".into(),
                                x: Some(r2(cx + r_touch)),
                                y: Some(r2(cy)),
                                z: Some(r2(z_probe)),
                                feed: Some(600.0),
                                feed_mode: Some("mm_min".into()),
                                meta: json!({
                                    "probe_cycle": cycle_tag,
                                    "dia_mm": r2(nominal_dia),
                                    "tol_mm": tol_dia,
                                    "work_offset_num": wo_num,
                                }),
                                ..pbase.clone()
                            });
                            for &(tx, ty) in &[
                                (cx - r_touch, cy),
                                (cx, cy),
                                (cx, cy + r_touch),
                                (cx, cy - r_touch),
                                (cx, cy),
                            ] {
                                moves.push(Move {
                                    kind: "probe".into(),
                                    x: Some(r2(tx)),
                                    y: Some(r2(ty)),
                                    z: Some(r2(z_probe)),
                                    feed: Some(600.0),
                                    feed_mode: Some("mm_min".into()),
                                    meta: json!({ "probe_cycle": "visual" }),
                                    ..pbase.clone()
                                });
                            }
                            // Retract clear of bore
                            moves.push(Move {
                                kind: "probe".into(),
                                x: Some(r2(cx)),
                                y: Some(r2(cy)),
                                z: Some(r2(z_clear)),
                                feed: Some(3000.0),
                                feed_mode: Some("mm_min".into()),
                                meta: json!({
                                    "probe_cycle": "protected",
                                    "work_offset_num": wo_num,
                                }),
                                ..pbase.clone()
                            });
                        }

                        // 3. Single-surface Z probe on solid face adjacent to datum
                        let sx_z = (cx + nominal_dia / 2.0 + 14.0).clamp(-sx / 2.0 + 10.0, sx / 2.0 - 10.0);
                        let sy_z = cy;
                        moves.push(Move {
                            kind: "probe".into(),
                            x: Some(r2(sx_z)),
                            y: Some(r2(sy_z)),
                            z: Some(r2(z_clear)),
                            feed: Some(3000.0),
                            feed_mode: Some("mm_min".into()),
                            meta: json!({
                                "probe_cycle": "protected_xy",
                                "work_offset_num": wo_num,
                            }),
                            ..pbase.clone()
                        });
                        moves.push(Move {
                            kind: "probe".into(),
                            x: Some(r2(sx_z)),
                            y: Some(r2(sy_z)),
                            z: Some(r2(z_surface)),
                            feed: Some(600.0),
                            feed_mode: Some("mm_min".into()),
                            meta: json!({
                                "probe_cycle": "surface_z",
                                "z_surface_mm": r2(z_surface),
                                "work_offset_num": wo_num,
                            }),
                            ..pbase.clone()
                        });
                        moves.push(Move {
                            kind: "probe".into(),
                            x: Some(r2(sx_z)),
                            y: Some(r2(sy_z)),
                            z: Some(r2(z_clear)),
                            feed: Some(3000.0),
                            feed_mode: Some("mm_min".into()),
                            meta: json!({ "probe_cycle": "visual" }),
                            ..pbase.clone()
                        });
                        // 4. Probe OFF & retract
                        moves.push(Move {
                            kind: "probe".into(),
                            x: Some(r2(sx_z)),
                            y: Some(r2(sy_z)),
                            z: Some(r2(retract_z)),
                            feed: Some(3000.0),
                            feed_mode: Some("mm_min".into()),
                            meta: json!({
                                "probe_cycle": "off",
                                "work_offset_num": wo_num,
                            }),
                            ..pbase
                        });
                    }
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

                if op.kind == "optional_stop" {
                    let reason = op
                        .fields
                        .get("reason")
                        .or_else(|| op.fields.get("pause_reason"))
                        .or_else(|| op.fields.get("note"))
                        .and_then(EvalVal::as_str)
                        .map(str::trim)
                        .filter(|s| !s.is_empty())
                        .unwrap_or("OPTIONAL STOP");
                    if !at_z_home {
                        if last_coolant.is_some() {
                            moves.push(Move { kind: "coolant".into(), coolant: Some("off".into()), ..base.clone() });
                        }
                        moves.push(Move { kind: "rapid".into(), z: Some(retract_z), ..base.clone() });
                        if last_spindle_rpm.is_some() {
                            moves.push(Move { kind: "spindle".into(), spindle_dir: Some("stop".into()), ..base.clone() });
                        }
                    } else if last_spindle_rpm.is_some() {
                        moves.push(Move { kind: "spindle".into(), spindle_dir: Some("stop".into()), ..base.clone() });
                    }
                    last_spindle_rpm = None;
                    last_coolant = None;
                    at_z_home = true;
                    moves.push(Move {
                        kind: "optional_stop".into(),
                        tool_name: active_tool.clone(),
                        meta: json!({ "reason": reason }),
                        ..base.clone()
                    });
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
                    if !at_z_home {
                        if last_coolant.is_some() {
                            moves.push(Move { kind: "coolant".into(), coolant: Some("off".into()), ..base.clone() });
                        }
                        moves.push(Move { kind: "rapid".into(), z: Some(retract_z), ..base.clone() });
                        if last_spindle_rpm.is_some() {
                            moves.push(Move { kind: "spindle".into(), spindle_dir: Some("stop".into()), ..base.clone() });
                        }
                    }
                    last_spindle_rpm = None;
                    last_coolant = None;
                    at_z_home = true;
                    if has_probe {
                        if !chk_tool.is_empty() && active_tool.as_deref() != Some(chk_tool.as_str()) {
                            let tc_meta = if uses_phase3_ref {
                                build_mill_tool_ref_meta(setup, &chk_tool, tf, cut_dir)
                            } else {
                                serde_json::Value::Null
                            };
                            if setup_uses_g68 {
                                moves.push(Move { kind: "g69_cancel".into(), ..base.clone() });
                            }
                            moves.push(Move {
                                kind: "tool_change".into(),
                                tool_name: Some(chk_tool.clone()),
                                meta: tc_meta,
                                ..base.clone()
                            });
                            if setup_uses_g68 {
                                moves.push(Move { kind: "g68_restore".into(), ..base.clone() });
                            }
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
                                "OPERATOR CHECK: INSPECT TOOL '{}' FOR {} (TOL {:.3}MM)",
                                chk_tool.to_ascii_uppercase(),
                                mode.to_ascii_uppercase(),
                                tol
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

                if op.kind == "probe_adjust" {
                    let mut pctx = crate::inprocess_probe::ProbeCompileCtx {
                        prog,
                        setup,
                        moves: &mut moves,
                        tools_used: &mut tools_used,
                        active_tool: &mut active_tool,
                        last_spindle_rpm: &mut last_spindle_rpm,
                        last_coolant: &mut last_coolant,
                        at_z_home: &mut at_z_home,
                        retract_z,
                        clearance_z,
                        has_probe,
                        setup_uses_g68,
                        loop_counter: &mut inprocess_probe_loop_counter,
                        snapshots: &contour_cut_snapshots,
                    };
                    crate::inprocess_probe::compile_probe_adjust_op(op, &base, &mut pctx);
                    continue;
                }

                // Track datum_tag / datum_tags center coordinates for downstream setup probing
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
                    let (xy, bounds_opt) = if let Some(EvalVal::LinePath { start, end }) = op.fields.get("path") {
                        let p1 = op.transform.apply_xy(start.0, start.1);
                        let p2 = op.transform.apply_xy(end.0, end.1);
                        (
                            ((p1.0 + p2.0) / 2.0, (p1.1 + p2.1) / 2.0),
                            Some((p1.0.min(p2.0), p1.0.max(p2.0), p1.1.min(p2.1), p1.1.max(p2.1))),
                        )
                    } else {
                        let cont_opt = op
                            .fields
                            .get("boundary")
                            .or_else(|| op.fields.get("contour"))
                            .and_then(EvalVal::as_str)
                            .and_then(|n| prog.contours.get(n));
                        let cxy = cont_opt
                            .and_then(|c| contour_center_xy(c, &op.transform))
                            .or_else(|| resolve_op_points(op, prog).first().copied())
                            .unwrap_or((0.0, 0.0));
                        let bnds = cont_opt.and_then(|c| contour_bounds_xy(c, &op.transform));
                        (cxy, bnds)
                    };
                    for dtag in pub_tags {
                        cur_setup_datums.insert(dtag.clone(), xy);
                        if let Some(b) = bounds_opt {
                            cur_setup_datum_bounds.insert(dtag, b);
                        }
                    }
                }

                let tool_name = op
                    .fields
                    .get("tool")
                    .and_then(EvalVal::as_str)
                    .unwrap_or("")
                    .to_string();
                let empty_tool = HashMap::new();
                let tool = prog.tools.get(&tool_name).unwrap_or(&empty_tool);
                if !tool_name.is_empty() && !tools_used.contains(&tool_name) {
                    tools_used.push(tool_name.clone());
                }

                if !tool_name.is_empty() && active_tool.as_deref() != Some(tool_name.as_str()) {
                    if active_tool.is_some() {
                        if !at_z_home {
                            if last_coolant.is_some() {
                                moves.push(Move { kind: "coolant".into(), coolant: Some("off".into()), ..base.clone() });
                            }
                            moves.push(Move { kind: "rapid".into(), z: Some(retract_z), ..base.clone() });
                            if last_spindle_rpm.is_some() {
                                moves.push(Move { kind: "spindle".into(), spindle_dir: Some("stop".into()), ..base.clone() });
                            }
                        } else if last_spindle_rpm.is_some() {
                            moves.push(Move { kind: "spindle".into(), spindle_dir: Some("stop".into()), ..base.clone() });
                        }
                        let prev_already_stopped = moves.last().is_some_and(|m| {
                            matches!(
                                m.kind.as_str(),
                                "optional_stop" | "pause" | "clamp_swap" | "check_tool"
                            )
                        });
                        if safety_optional_stop && !prev_already_stopped {
                            moves.push(Move {
                                kind: "optional_stop".into(),
                                tool_name: active_tool.clone(),
                                meta: json!({
                                    "reason": format!(
                                        "OPTIONAL STOP BEFORE {}",
                                        tool_name.to_ascii_uppercase()
                                    ),
                                }),
                                ..base.clone()
                            });
                        }
                    }
                    let tc_meta = if uses_phase3_ref {
                        build_mill_tool_ref_meta(setup, &tool_name, tool, cut_dir)
                    } else {
                        serde_json::Value::Null
                    };
                    if setup_uses_g68 {
                        moves.push(Move { kind: "g69_cancel".into(), ..base.clone() });
                    }
                    moves.push(Move { kind: "tool_change".into(), tool_name: Some(tool_name.clone()), meta: tc_meta, ..base.clone() });
                    if setup_uses_g68 {
                        moves.push(Move { kind: "g68_restore".into(), ..base.clone() });
                    }
                    active_tool = Some(tool_name.clone());
                    last_spindle_rpm = None;
                    last_coolant = None;
                }

                // Spindle & coolant (deduplicated when modal state is unchanged on the same tool)
                let resolved_rpm = resolve_mill3_rpm(op, tool);
                if let Some(rpm) = resolved_rpm {
                    if last_spindle_rpm.is_none_or(|prev| (prev - rpm).abs() > 0.5) {
                        moves.push(Move {
                            kind: "spindle".into(),
                            spindle_rpm: Some(rpm),
                            spindle_dir: Some("cw".into()),
                            ..base.clone()
                        });
                        last_spindle_rpm = Some(rpm);
                    }
                }
                if let Some(c) = op.fields.get("coolant").and_then(EvalVal::as_str) {
                    if last_coolant.as_deref() != Some(c) {
                        moves.push(Move { kind: "coolant".into(), coolant: Some(c.into()), ..base.clone() });
                        last_coolant = Some(c.to_string());
                    }
                }

                let feed = mill_feed(op, tool);
                let op_moves_start = moves.len();
                at_z_home = false;

                match op.kind.as_str() {
                    "face_mill" => {
                        let raw_fz = q_or(op.fields.get("from_z"), 1.0);
                        let tz = q_or(op.fields.get("to_z"), 0.0);
                        let eff_fz = op2_stock_clip
                            .as_ref()
                            .map_or(raw_fz, |c| c.clip_face_mill_from_z(raw_fz, tz));
                        if eff_fz > tz + 1e-6 {
                            setup_face_from_max =
                                Some(setup_face_from_max.map_or(eff_fz, |p| p.max(eff_fz)));
                            setup_face_to_min =
                                Some(setup_face_to_min.map_or(tz, |p| p.min(tz)));
                        }
                        let ms_stage_idx = op
                            .fields
                            .get("_ms_stage_index")
                            .and_then(EvalVal::as_qty)
                            .map(|q| q.value.round() as usize);
                        let fm_bounds =
                            crate::workholding_stages::face_mill_boundary_bounds(prog, op, cut_dir);
                        let eff_sx_fm = sx + 2.0 * visual_margin_mm;
                        let eff_sy_fm = sy + 2.0 * visual_margin_mm;
                        let fm_step_down = q_or(op.fields.get("step_down"), 1.0).max(0.1);
                        let profile_trim_plan = if fm_bounds.is_none() && eff_fz > tz + 1e-6 {
                            let compute_plan = || {
                                let ds_env = collect_downstream_profile_envelope(
                                    prog,
                                    setup,
                                    step_idx_in_setup,
                                    op_idx_in_step,
                                    tz,
                                );
                                ds_env.and_then(|env| {
                                    plan_profile_aware_face_mill(
                                        op,
                                        tool,
                                        &prog.material,
                                        eff_sx_fm,
                                        eff_sy_fm,
                                        cut_dir,
                                        eff_fz,
                                        tz,
                                        fm_step_down,
                                        feed,
                                        &env,
                                    )
                                })
                            };
                            if ms_stage_idx.is_some() {
                                let cache_key = (op.span.line, op.span.column);
                                ms_face_trim_cache
                                    .entry(cache_key)
                                    .or_insert_with(compute_plan)
                                    .clone()
                            } else {
                                compute_plan()
                            }
                        } else {
                            None
                        };
                        let plan_tz = q_opt(op.fields.get("_ms_plan_to_z")).unwrap_or(tz);
                        let use_carried_ms_xy = fm_bounds.is_none()
                            && (rem_neg_x > 1e-4
                                || rem_pos_x > 1e-4
                                || rem_neg_y > 1e-4
                                || rem_pos_y > 1e-4);
                        let carried_ms_bounds = if use_carried_ms_xy {
                            let x0 = (-0.5 * sx + rem_neg_x - visual_margin_mm)
                                .min(0.5 * sx - rem_pos_x - 0.5);
                            let x1 = (0.5 * sx - rem_pos_x + visual_margin_mm).max(x0 + 1.0);
                            let y0 = (-0.5 * sy + rem_neg_y - visual_margin_mm)
                                .min(0.5 * sy - rem_pos_y - 0.5);
                            let y1 = (0.5 * sy - rem_pos_y + visual_margin_mm).max(y0 + 1.0);
                            Some((x0, x1, y0, y1))
                        } else {
                            fm_bounds
                        };
                        let staged_segs_opt = ms_stage_idx.and_then(|s_idx| {
                            let eff_sx = eff_sx_fm;
                            let eff_sy = eff_sy_fm;
                            let (ms_pass_ys, ms_ae_each, ms_x_left, ms_x_right, ms_is_one_way, ms_bounds) =
                                if let Some(ref tp) = profile_trim_plan {
                                    if !tp.along_y {
                                        let is_ow = op
                                            .fields
                                            .get("pattern")
                                            .and_then(EvalVal::as_str)
                                            .is_some_and(|p| p.eq_ignore_ascii_case("one_way"));
                                        (
                                            tp.pass_cross.clone(),
                                            tp.ae_each,
                                            tp.long_lo,
                                            tp.long_hi,
                                            is_ow,
                                            Some(tp.trimmed_bounds),
                                        )
                                    } else if use_carried_ms_xy {
                                        let layout = crate::workholding_stages::compute_face_mill_pass_layout_in_bounds(
                                            op,
                                            tool,
                                            carried_sx + 2.0 * visual_margin_mm,
                                            carried_sy + 2.0 * visual_margin_mm,
                                            cut_dir,
                                            None,
                                        );
                                        let shifted_ys: Vec<f64> = layout
                                            .pass_ys
                                            .into_iter()
                                            .map(|y| y + carried_xy_offset.1)
                                            .collect();
                                        (
                                            shifted_ys,
                                            layout.ae_each,
                                            layout.x_left + carried_xy_offset.0,
                                            layout.x_right + carried_xy_offset.0,
                                            layout.is_one_way,
                                            carried_ms_bounds,
                                        )
                                    } else {
                                        let layout = crate::workholding_stages::compute_face_mill_pass_layout_in_bounds(
                                            op, tool, eff_sx, eff_sy, cut_dir, fm_bounds,
                                        );
                                        (
                                            layout.pass_ys,
                                            layout.ae_each,
                                            layout.x_left,
                                            layout.x_right,
                                            layout.is_one_way,
                                            fm_bounds,
                                        )
                                    }
                                } else if use_carried_ms_xy {
                                    let layout = crate::workholding_stages::compute_face_mill_pass_layout_in_bounds(
                                        op,
                                        tool,
                                        carried_sx + 2.0 * visual_margin_mm,
                                        carried_sy + 2.0 * visual_margin_mm,
                                        cut_dir,
                                        None,
                                    );
                                    let shifted_ys: Vec<f64> = layout
                                        .pass_ys
                                        .into_iter()
                                        .map(|y| y + carried_xy_offset.1)
                                        .collect();
                                    (
                                        shifted_ys,
                                        layout.ae_each,
                                        layout.x_left + carried_xy_offset.0,
                                        layout.x_right + carried_xy_offset.0,
                                        layout.is_one_way,
                                        carried_ms_bounds,
                                    )
                                } else {
                                    let layout = crate::workholding_stages::compute_face_mill_pass_layout_in_bounds(
                                        op, tool, eff_sx, eff_sy, cut_dir, fm_bounds,
                                    );
                                    (
                                        layout.pass_ys,
                                        layout.ae_each,
                                        layout.x_left,
                                        layout.x_right,
                                        layout.is_one_way,
                                        fm_bounds,
                                    )
                                };
                            crate::workholding_stages::extract_stage_config_for_setup(setup).and_then(|cfg| {
                                let plan = crate::workholding_stages::plan_face_mill_stages_in_bounds(
                                    &cfg,
                                    eff_sx,
                                    eff_sy,
                                    tool,
                                    plan_tz,
                                    &ms_pass_ys,
                                    ms_ae_each,
                                    ms_x_left,
                                    ms_x_right,
                                    ms_is_one_way,
                                    cut_dir,
                                    ms_bounds,
                                );
                                plan.stage_passes.get(s_idx).cloned()
                            })
                        });
                        if let Some(ref tp) = profile_trim_plan {
                            if eff_fz > tz + 1e-6 {
                                trimmed_face_rim = Some((
                                    tp.trimmed_bounds,
                                    trimmed_face_rim.map_or(eff_fz, |(_, prev_z)| prev_z.max(eff_fz)),
                                ));
                            }
                        }
                        if let Some(ref segs) = staged_segs_opt {
                            let step_down = q_or(op.fields.get("step_down"), 1.0).max(0.1);
                            let force_eq_z = op.fields.get("equal_z_steps").and_then(EvalVal::as_bool).unwrap_or(false);
                            let fm_z_levels = compute_face_mill_z_levels(eff_fz, tz, step_down, force_eq_z);
                            let ms_emit_cad = op
                                .fields
                                .get("_ms_emit_cad")
                                .and_then(EvalVal::as_bool)
                                .unwrap_or(true);
                            let plunge_feed = (feed * 4.0).round() / 10.0;
                            let entry_feed = (feed * 7.5).round() / 10.0;
                            // Issue #46 Item #4: Cluster disjoint X-regions (e.g. Stage 1B Left end vs Right end)
                            // so each region completes ALL Z-levels down to `tz` before making ONE retract jump
                            // to the opposite end instead of bouncing across the plate on every Z-level!
                            // Partition into contiguous linked chains first so a Right-end linked segment can
                            // never be glued onto the Left-end cluster across a clamp!
                            let fm_tdia = q_or(tool.get("dia"), 50.0).max(5.0);
                            let mut seg_chains: Vec<Vec<&crate::workholding_stages::FaceMillPassSeg>> = Vec::new();
                            for seg in segs {
                                if seg.link_from_prev && !seg_chains.is_empty() {
                                    seg_chains.last_mut().unwrap().push(seg);
                                } else {
                                    seg_chains.push(vec![seg]);
                                }
                            }
                            let mut seg_clusters: Vec<Vec<&crate::workholding_stages::FaceMillPassSeg>> = Vec::new();
                            let mut cluster_xspans: Vec<(f64, f64)> = Vec::new();
                            let gap_tol = fm_tdia * 1.5;
                            for chain in seg_chains {
                                let c_min = chain
                                    .iter()
                                    .map(|s| s.x_start.min(s.x_end))
                                    .fold(f64::INFINITY, f64::min);
                                let c_max = chain
                                    .iter()
                                    .map(|s| s.x_start.max(s.x_end))
                                    .fold(f64::NEG_INFINITY, f64::max);
                                // Find all existing clusters whose X-interval overlaps or sits within
                                // `gap_tol` of `[c_min, c_max]` (merge them so a single contiguous
                                // region like Stage 1A never splits across `x = 0`, while clamp-separated
                                // Left/Right regions like Stage 1B stay cleanly disjoint!).
                                let matching: Vec<usize> = cluster_xspans
                                    .iter()
                                    .enumerate()
                                    .filter(|(_, &(x0, x1))| c_min <= x1 + gap_tol && c_max >= x0 - gap_tol)
                                    .map(|(i, _)| i)
                                    .collect();
                                if matching.is_empty() {
                                    seg_clusters.push(chain);
                                    cluster_xspans.push((c_min, c_max));
                                } else {
                                    let primary = matching[0];
                                    cluster_xspans[primary].0 = cluster_xspans[primary].0.min(c_min);
                                    cluster_xspans[primary].1 = cluster_xspans[primary].1.max(c_max);
                                    for &other in matching[1..].iter().rev() {
                                        let other_segs = seg_clusters.remove(other);
                                        let (ox0, ox1) = cluster_xspans.remove(other);
                                        seg_clusters[primary].extend(other_segs);
                                        cluster_xspans[primary].0 = cluster_xspans[primary].0.min(ox0);
                                        cluster_xspans[primary].1 = cluster_xspans[primary].1.max(ox1);
                                    }
                                    seg_clusters[primary].extend(chain);
                                }
                            }
                            let n_clusters = seg_clusters.len();
                            for (cl_idx, cl_segs) in seg_clusters.iter().enumerate() {
                                let cluster_move_start = moves.len();
                                let is_last_cl = cl_idx + 1 == n_clusters;
                                let mut z_cur = eff_fz;
                                for &z_next in &fm_z_levels {
                                    moves.push(Move { kind: "rapid".into(), z: Some(retract_z), ..base.clone() });
                                    for (idx, seg) in cl_segs.iter().enumerate() {
                                        if seg.link_from_prev && idx > 0 {
                                            moves.push(Move {
                                                kind: "linear".into(),
                                                x: Some(seg.x_start),
                                                y: Some(seg.y),
                                                z: Some(z_next),
                                                feed: Some(entry_feed),
                                                feed_mode: Some("mm_min".into()),
                                                ..base.clone()
                                            });
                                        } else {
                                            if idx > 0 {
                                                moves.push(Move { kind: "rapid".into(), z: Some(retract_z), ..base.clone() });
                                            }
                                            let (start_x, start_y) = seg.entry_xy.unwrap_or((seg.x_start, seg.y));
                                            moves.push(Move { kind: "rapid".into(), x: Some(start_x), y: Some(start_y), ..base.clone() });
                                            let (approach_z, drop_feed) = if seg.starts_in_air {
                                                ((z_next + 1.0).min(z_next + clearance_z).min(retract_z), entry_feed)
                                            } else {
                                                ((z_cur + clearance_z).min(retract_z), plunge_feed)
                                            };
                                            moves.push(Move { kind: "rapid".into(), z: Some(approach_z), ..base.clone() });
                                            moves.push(Move {
                                                kind: "linear".into(),
                                                z: Some(z_next),
                                                feed: Some(drop_feed),
                                                feed_mode: Some("mm_min".into()),
                                                ..base.clone()
                                            });
                                            if let Some((ex, _ey)) = seg.entry_xy {
                                                moves.push(Move {
                                                    kind: "linear".into(),
                                                    x: Some(ex),
                                                    y: Some(seg.y),
                                                    z: Some(z_next),
                                                    feed: Some(entry_feed),
                                                    feed_mode: Some("mm_min".into()),
                                                    ..base.clone()
                                                });
                                                if (ex - seg.x_start).abs() > 1e-3 {
                                                    moves.push(Move {
                                                        kind: "linear".into(),
                                                        x: Some(seg.x_start),
                                                        y: Some(seg.y),
                                                        z: Some(z_next),
                                                        feed: Some(feed),
                                                        feed_mode: Some("mm_min".into()),
                                                        ..base.clone()
                                                    });
                                                }
                                            }
                                        }
                                        moves.push(Move {
                                            kind: "linear".into(),
                                            x: Some(seg.x_end),
                                            y: Some(seg.y),
                                            z: Some(z_next),
                                            feed: Some(feed),
                                            feed_mode: Some("mm_min".into()),
                                            ..base.clone()
                                        });
                                    }
                                    if ms_emit_cad && is_last_cl {
                                        if let Some(last_mv) = moves.last_mut() {
                                            last_mv.meta = json!({
                                                "cad_event": {
                                                    "kind": "face",
                                                    "z_new": r2(z_next)
                                                }
                                            });
                                        }
                                    }
                                    moves.push(Move { kind: "rapid".into(), z: Some(retract_z), ..base.clone() });
                                    z_cur = z_next;
                                }
                                let cluster_move_end = moves.len();
                                if cluster_move_end > cluster_move_start && !cl_segs.is_empty() {
                                    let cx = cl_segs
                                        .iter()
                                        .map(|s| 0.5 * (s.x_start + s.x_end))
                                        .sum::<f64>()
                                        / (cl_segs.len() as f64);
                                    let cy = cl_segs.iter().map(|s| s.y).sum::<f64>()
                                        / (cl_segs.len() as f64);
                                    cur_op_split_profile_ranges.push((
                                        (cx, cy),
                                        cluster_move_start,
                                        cluster_move_end,
                                    ));
                                }
                            }
                            // Issue #46 Item #5 + Issue #41 safety guard: Once the final stage of a
                            // full-stock face_mill clears all raised stock down to Z <= 0, restore dynamic
                            // R-plane/clearance back to base_clearance_z (never drop clearance if selective
                            // `fm_bounds` or `trimmed_face_rim` left raised unfaced stock outside!).
                            if ms_emit_cad
                                && tz <= 1e-4
                                && fm_bounds.is_none()
                                && trimmed_face_rim.is_none()
                            {
                                clearance_z = base_clearance_z;
                            }
                        } else {
                            let use_carried_xy = fm_bounds.is_none() && profile_trim_plan.is_none();
                            let eff_sx = (if use_carried_xy { carried_sx } else { sx }) + 2.0 * visual_margin_mm;
                            let eff_sy = (if use_carried_xy { carried_sy } else { sy }) + 2.0 * visual_margin_mm;
                            let fm_moves_start = moves.len();
                            compile_face_mill_op(
                                op,
                                tool,
                                &prog.material,
                                eff_sx,
                                eff_sy,
                                fm_bounds,
                                profile_trim_plan.as_ref(),
                                retract_z,
                                clearance_z,
                                cut_dir,
                                feed,
                                op2_stock_clip.as_ref(),
                                &base,
                                &mut moves,
                            );
                            if use_carried_xy
                                && (carried_xy_offset.0.abs() > 1e-4 || carried_xy_offset.1.abs() > 1e-4)
                            {
                                for mv in &mut moves[fm_moves_start..] {
                                    if let Some(ref mut x) = mv.x {
                                        *x += carried_xy_offset.0;
                                    }
                                    if let Some(ref mut y) = mv.y {
                                        *y += carried_xy_offset.1;
                                    }
                                }
                            }
                        }
                    }
                    "pocket" | "rest_pocket" => {
                        if let Some(cont) = op
                            .fields
                            .get("boundary")
                            .and_then(EvalVal::as_str)
                            .and_then(|n| prog.contours.get(n))
                        {
                            let tdia = q_or(tool.get("dia"), 10.0);
                            let tr = tdia / 2.0;
                            let z_top = q_or(op.fields.get("z_top"), 0.0);
                            let z_bottom = q_opt(op.fields.get("z_bottom"))
                                .or_else(|| q_opt(op.fields.get("depth")).map(|d| z_top - d.abs()))
                                .unwrap_or(-10.0);
                            let step_down = q_or(op.fields.get("step_down"), 3.0).max(0.1);
                            let step_over_pct = q_or(op.fields.get("step_over"), 50.0).clamp(10.0, 90.0);
                            let step_over_mm = (tdia * step_over_pct / 100.0).max(0.1);
                            let leave_w = q_or(op.fields.get("leave_wall"), 0.0);
                            let leave_f = q_or(op.fields.get("leave_floor"), 0.0);
                            let plunge_feed = (feed * 3.5).round() / 10.0;
                            let safe_link_z = (z_top + clearance_z).max(clearance_z).min(retract_z);
                            let eff_inset = if contour_is_pre_offset(cont) { 0.0 } else { tr + leave_w };
                            let mat_env = crate::turning_geom::material_cutting_envelope(&prog.material);
                            // Full-slot engagement derating for opening passes (innermost clearing ring,
                            // newly entered multi-lobe regions, and initial annular grooves) when feed
                            // was programmed for partial radial step-over (e.g. 35% D).
                            let step_over_frac = (step_over_mm / tdia.max(0.5)).clamp(0.05, 1.0);
                            let slot_feed = if step_over_frac < 0.70 {
                                let slot_scale = if mat_env.work_hardening {
                                    (0.55 + 0.45 * step_over_frac).clamp(0.60, 0.85)
                                } else {
                                    (0.65 + 0.35 * step_over_frac).clamp(0.70, 0.90)
                                };
                                let flutes = q_or(tool.get("flutes"), 4.0).max(1.0);
                                let ttype_s = tool.get("type").and_then(EvalVal::as_str).unwrap_or("");
                                let fz_bounds = crate::turning_geom::milling_chip_load_bounds_for_envelope(
                                    &mat_env,
                                    "pocket",
                                    ttype_s,
                                    tdia,
                                );
                                let min_safe_feed = resolved_rpm.map_or(0.0, |rpm| {
                                    fz_bounds.diag_rubbing_min * rpm * flutes * 1.15
                                });
                                ((feed * slot_scale).max(min_safe_feed.min(feed)) * 10.0).round() / 10.0
                            } else {
                                feed
                            };

                            let mut island_contours: Vec<&EvaluatedContour> = Vec::new();
                            if let Some(EvalVal::List(isl_list)) = op.fields.get("islands") {
                                for iv in isl_list {
                                    if let Some(iname) = iv.as_str() {
                                        if let Some(ic) = prog.contours.get(iname) {
                                            island_contours.push(ic);
                                        }
                                    }
                                }
                            }
                            let island_zones: Vec<IslandZone> = island_contours
                                .iter()
                                .filter_map(|ic| {
                                    let exp = if contour_is_pre_offset(ic) { 0.0 } else { tr + leave_w };
                                    IslandZone::from_contour(ic, exp)
                                })
                                .collect();

                            let wall_pts = contour_polyline(cont, -eff_inset, &op.transform, true, cut_dir);
                            let allow_open_narrow_pocket = op.kind == "pocket"
                                && crate::adaptive_mill::resolve_setup_stock_box_2d(prog, setup, Some(cur_rot))
                                    .is_some_and(|st| {
                                        crate::adaptive_mill::resolve_open_pocket_edges(
                                            op,
                                            cont,
                                            &op.transform,
                                            st,
                                            tdia,
                                            leave_w,
                                        )
                                        .any()
                                    });
                            if !wall_pts.is_empty() || allow_open_narrow_pocket {
                                let entry_strategy = parse_entry_strategy(op, tdia);
                                let (use_helix, req_helix_r, helix_ramp_deg) = match entry_strategy {
                                    EntryStrategy::Helix { req_r, ramp_deg } => (true, req_r, ramp_deg),
                                    _ => (false, 0.0, 2.5),
                                };

                                let target_bot = z_bottom + leave_f;
                                let cad_boundary = contour_to_cad_json(cont, &op.transform);
                                let cad_islands: Vec<serde_json::Value> = island_contours
                                    .iter()
                                    .filter_map(|ic| contour_to_cad_json(ic, &op.transform))
                                    .collect();

                                let pocket_ms_start = moves.len();
                                if try_compile_multistage_split_pocket(
                                    prog,
                                    setup,
                                    op,
                                    tool,
                                    cont,
                                    &island_contours,
                                    &drilled_pilots,
                                    tdia,
                                    tr,
                                    eff_inset,
                                    z_top,
                                    z_bottom,
                                    target_bot,
                                    step_down,
                                    step_over_mm,
                                    leave_w,
                                    leave_f,
                                    feed,
                                    plunge_feed,
                                    retract_z,
                                    clearance_z,
                                    cut_dir,
                                    resolved_rpm,
                                    &entry_strategy,
                                    use_helix,
                                    req_helix_r,
                                    helix_ramp_deg,
                                    cad_boundary.as_ref(),
                                    &cad_islands,
                                    &mut deepest_emitted_cut_z,
                                    &base,
                                    &mut moves,
                                ) {
                                    // Issue #45 #4: Record stage-cleared pocket cutting centerlines so
                                    // subsequent split `profile_inside` never overruns this stage's pocket.
                                    if let (Some(cn), Some(si)) = (
                                        op.fields
                                            .get("boundary")
                                            .or_else(|| op.fields.get("contour"))
                                            .and_then(EvalVal::as_str),
                                        op.fields
                                            .get("_ms_stage_index")
                                            .and_then(EvalVal::as_qty)
                                            .map(|q| q.value.round() as usize),
                                    ) {
                                        if let Some((segs, lin_segs, min_cut_z)) =
                                            extract_xy_cutting_segs(&moves[pocket_ms_start..], z_top)
                                        {
                                            if let Some(zone) = StagePocketClearedZone::from_segs(
                                                tr,
                                                leave_w,
                                                min_cut_z,
                                                segs,
                                                lin_segs,
                                            ) {
                                                let xsig = crate::workholding_stages::contour_transform_sig(&op.transform);
                                                stage_pocket_cleared_segs
                                                    .entry((cn.to_string(), xsig, si))
                                                    .or_default()
                                                    .push(zone);
                                            }
                                        }
                                    }
                                } else if op.kind == "pocket"
                                    && crate::adaptive_mill::try_compile_adaptive_or_open_pocket(
                                        prog,
                                        setup,
                                        Some(cur_rot),
                                        op,
                                        tool,
                                        cont,
                                        &island_contours,
                                        &drilled_pilots,
                                        &active_clamps,
                                        jaw_top_z,
                                        tdia,
                                        z_top,
                                        z_bottom,
                                        step_down,
                                        leave_w,
                                        leave_f,
                                        feed,
                                        plunge_feed,
                                        retract_z,
                                        clearance_z,
                                        cut_dir,
                                        resolved_rpm,
                                        deepest_emitted_cut_z,
                                        &base,
                                        &mut moves,
                                    )
                                {
                                    // Handled by adaptive_mill (open-pocket outside-in, trochoidal, or 2D adaptive clearing).
                                } else if op.kind == "rest_pocket" {
                                    // True Stock-Aware & Corner-Only Rest Machining:
                                    // - Supports `from_tool:`, `prev_tool:`, and `prev_tool_dia:`.
                                    // - When prior clearing ops exist in `rest_stock` OR `prev_tool_dia`/`prev_tool`
                                    //   is explicitly specified (R_prev > R_cur), clips progressive wall & island
                                    //   peel layers against remaining uncut corner crescents with tangential arcs.
                                    let keep = eff_inset;
                                    let bname = op
                                        .fields
                                        .get("boundary")
                                        .or_else(|| op.fields.get("contour"))
                                        .and_then(EvalVal::as_str)
                                        .unwrap_or("");
                                    let rest_step_over_pct = q_or(op.fields.get("step_over"), 40.0).clamp(10.0, 90.0);
                                    let rest_step_over_mm = (tdia * rest_step_over_pct / 100.0).max(0.1);
                                    let peel_step = (rest_step_over_mm * 0.70).clamp(0.15, rest_step_over_mm);

                                    let island_keepouts_opt: Vec<Option<IslandKeepout2D>> = island_contours
                                        .iter()
                                        .map(|ic| build_island_keepout(ic, keep, &op.transform, cut_dir))
                                        .collect();
                                    let all_island_keepouts: Vec<&IslandKeepout2D> = island_keepouts_opt
                                        .iter()
                                        .filter_map(|k| k.as_ref())
                                        .collect();

                                    let to_rest_path = |cp: ContourPath2D| -> crate::rest_stock2d::RestPath2D {
                                        crate::rest_stock2d::RestPath2D {
                                            start: cp.start,
                                            segs: cp
                                                .segs
                                                .into_iter()
                                                .map(|s| match s {
                                                    PathSeg2D::Line { to } => crate::rest_stock2d::RestSeg2D::Line { to },
                                                    PathSeg2D::Arc { to, center, ccw } => {
                                                        crate::rest_stock2d::RestSeg2D::Arc { to, center, ccw }
                                                    }
                                                })
                                                .collect(),
                                        }
                                    };

                                    let wall0_raw: Vec<ContourPath2D> =
                                        contour_paths(cont, -keep, &op.transform, true, cut_dir)
                                            .into_iter()
                                            .flat_map(|wp| {
                                                wall_loop_outside_island_refs(&wp, &all_island_keepouts)
                                                    .unwrap_or_else(|| vec![wp])
                                            })
                                            .collect();
                                    let wall0_rest: Vec<crate::rest_stock2d::RestPath2D> =
                                        wall0_raw.iter().cloned().map(&to_rest_path).collect();

                                    let mut w_bbox = (
                                        f64::INFINITY,
                                        f64::NEG_INFINITY,
                                        f64::INFINITY,
                                        f64::NEG_INFINITY,
                                    );
                                    for p in &wall0_rest {
                                        let b = p.bbox();
                                        w_bbox.0 = w_bbox.0.min(b.0);
                                        w_bbox.1 = w_bbox.1.max(b.1);
                                        w_bbox.2 = w_bbox.2.min(b.2);
                                        w_bbox.3 = w_bbox.3.max(b.3);
                                    }

                                    let explicit_prev_dia = resolve_explicit_prev_tool_dia(op, prog);
                                    let synthetic_prev = explicit_prev_dia
                                        .filter(|&pd| pd > tdia + 0.05)
                                        .map(|pd| {
                                            build_synthetic_prev_tool_stock(
                                                cont,
                                                &island_contours,
                                                &op.transform,
                                                pd,
                                                leave_w,
                                                z_top,
                                                target_bot,
                                                cut_dir,
                                            )
                                        });
                                    let has_prior_stock = w_bbox.0.is_finite()
                                        && rest_stock.has_records_near(w_bbox, tr + 2.0);
                                    let sig = crate::rest_stock2d::transform_signature(&op.transform);
                                    let prefer_synthetic_prev = explicit_prev_dia
                                        .filter(|&pd| pd > tdia + 0.05)
                                        .is_some_and(|pd| {
                                            let matching_prior = rest_stock
                                                .infer_from_tool(bname, tdia, sig)
                                                .is_some_and(|p| {
                                                    (p.tool_dia - pd).abs() <= 0.25
                                                        && p.leave_wall <= leave_w + 0.05
                                                });
                                            !matching_prior
                                        });

                                    if (has_prior_stock || synthetic_prev.is_some()) && !wall0_rest.is_empty() {
                                        let eff_from_dia = explicit_prev_dia
                                            .or_else(|| {
                                                op.fields
                                                    .get("from_tool")
                                                    .and_then(EvalVal::as_str)
                                                    .and_then(|ft| prog.tools.get(ft))
                                                    .and_then(|t| q_opt(t.get("dia")))
                                            })
                                            .or_else(|| {
                                                rest_stock
                                                    .infer_from_tool(bname, tdia, sig)
                                                    .map(|p| p.tool_dia)
                                            })
                                            .unwrap_or(tdia * 2.0);

                                        let oracle_check = crate::rest_stock2d::RestCavityOracle {
                                            boundary: cont,
                                            islands: &island_contours,
                                            transform: &op.transform,
                                            keep,
                                        };
                                        let mut wall_layers: Vec<Vec<crate::rest_stock2d::RestPath2D>> =
                                            vec![wall0_rest];
                                        for k in 1..=20usize {
                                            let inset_k = keep + (k as f64) * peel_step;
                                            let layer_k: Vec<crate::rest_stock2d::RestPath2D> =
                                                contour_paths(cont, -inset_k, &op.transform, true, cut_dir)
                                                    .into_iter()
                                                    .flat_map(|wp| {
                                                        wall_loop_outside_island_refs(&wp, &all_island_keepouts)
                                                            .unwrap_or_else(|| vec![wp])
                                                    })
                                                    .map(&to_rest_path)
                                                    .filter(|rp| oracle_check.path_stays_at_inset(rp, inset_k))
                                                    .collect();
                                            if layer_k.is_empty() {
                                                break;
                                            }
                                            wall_layers.push(layer_k);
                                        }

                                        let mut island_layers: Vec<Vec<crate::rest_stock2d::RestPath2D>> =
                                            Vec::new();
                                        if !island_contours.is_empty() {
                                            let world_wall_poly: Option<Vec<(f64, f64)>> =
                                                plain_polygon(cont).map(|raw| {
                                                    raw.iter()
                                                        .map(|&(x, y)| op.transform.apply_xy(x, y))
                                                        .collect()
                                                });
                                            let max_isl_k = (((eff_from_dia * 0.5 - tr).max(0.0) / peel_step)
                                                .ceil() as usize)
                                                .clamp(0, 6);
                                            for k in 0..=max_isl_k {
                                                let extra = (k as f64) * peel_step;
                                                let mut layer_paths = Vec::new();
                                                for (idx, ic) in island_contours.iter().enumerate() {
                                                    let exp = if contour_is_pre_offset(ic) {
                                                        extra
                                                    } else {
                                                        keep + extra
                                                    };
                                                    let others: Vec<&IslandKeepout2D> = island_keepouts_opt
                                                        .iter()
                                                        .enumerate()
                                                        .filter(|&(j, _)| j != idx)
                                                        .filter_map(|(_, ko)| ko.as_ref())
                                                        .collect();
                                                    for ip in contour_paths(ic, exp, &op.transform, false, cut_dir) {
                                                        let in_wall = if let Some(ref wp) = world_wall_poly {
                                                            path_inside_polygon_clearance(&ip, wp, keep)
                                                                .unwrap_or_else(|| vec![ip])
                                                        } else {
                                                            island_loop_inside_wall(&ip, &wall_pts)
                                                                .unwrap_or_else(|| vec![ip])
                                                        };
                                                        for ip2 in in_wall {
                                                            let clear_isl =
                                                                wall_loop_outside_island_refs(&ip2, &others)
                                                                    .unwrap_or_else(|| vec![ip2]);
                                                            layer_paths.extend(
                                                                clear_isl
                                                                    .into_iter()
                                                                    .map(&to_rest_path)
                                                                    .filter(|rp| oracle_check.path_stays_at_inset(rp, keep)),
                                                            );
                                                        }
                                                    }
                                                }
                                                if layer_paths.is_empty() {
                                                    break;
                                                }
                                                island_layers.push(layer_paths);
                                            }
                                        }

                                        let rest_safe_link_z = if setup_has_clamps {
                                            retract_z
                                        } else {
                                            safe_link_z.max(clearance_z)
                                        };
                                        let candidates = crate::rest_stock2d::RestCandidateLayers {
                                            wall_layers,
                                            island_layers,
                                        };
                                        let params = crate::rest_stock2d::RestPlanParams {
                                            tool_r: tr,
                                            leave_wall: leave_w,
                                            step_over_mm: rest_step_over_mm,
                                            z_top,
                                            target_bot,
                                            step_down,
                                            retract_z,
                                            safe_link_z: rest_safe_link_z,
                                            clearance_z,
                                            feed,
                                            plunge_feed,
                                            climb: cut_dir != "conventional",
                                            oracle: crate::rest_stock2d::RestCavityOracle {
                                                boundary: cont,
                                                islands: &island_contours,
                                                transform: &op.transform,
                                                keep,
                                            },
                                            base_move: base.clone(),
                                            cad_event_template: cad_boundary.clone(),
                                            cad_islands: cad_islands.clone(),
                                            leave_floor: leave_f,
                                            synthetic_prev,
                                            prefer_synthetic_prev,
                                        };
                                        crate::rest_stock2d::plan_and_emit_rest_pocket(
                                            &rest_stock,
                                            &candidates,
                                            &params,
                                            &mut moves,
                                        );
                                    } else {
                                        // Standalone rest_pocket with no prior clearing in this setup:
                                        // preserve exact wall-loop path behavior.
                                        let raw_poly = plain_polygon(cont);
                                        let needs_exact_poly = raw_poly.as_ref().is_some_and(|raw| {
                                            polygon_offset_path(raw, -keep).is_none_or(|p| {
                                                !keeps_clear(&p, raw, keep, true)
                                                    || !offset_edges_keep_direction(raw, -keep)
                                            })
                                        });
                                        let clipped_paths: Option<Vec<ContourPath2D>> = if needs_exact_poly {
                                            Some(wall0_raw)
                                        } else if !all_island_keepouts.is_empty() {
                                            contour_path(cont, -keep, &op.transform, true, cut_dir).and_then(
                                                |wp| wall_loop_outside_island_refs(&wp, &all_island_keepouts),
                                            )
                                        } else {
                                            None
                                        };

                                        let mut z_cur = z_top;
                                        while z_cur > target_bot + 1e-6 {
                                            let z_next = (z_cur - step_down).max(target_bot);
                                            if let Some(ref paths) = clipped_paths {
                                                for wp in paths {
                                                    moves.push(Move { kind: "rapid".into(), z: Some(retract_z), ..base.clone() });
                                                    moves.push(Move { kind: "rapid".into(), x: Some(wp.start.0), y: Some(wp.start.1), ..base.clone() });
                                                    moves.push(Move { kind: "rapid".into(), z: Some(crate::cycle_opt::live_z_approach(z_cur, z_top, clearance_z, retract_z)), ..base.clone() });
                                                    moves.push(Move { kind: "linear".into(), z: Some(z_next), feed: Some(plunge_feed), feed_mode: Some("mm_min".into()), ..base.clone() });
                                                    emit_contour_path_moves_scaled(
                                                        &mut moves,
                                                        wp,
                                                        z_next,
                                                        feed,
                                                        if tr > 0.1 { Some((tr, cut_dir != "conventional")) } else { None },
                                                        &base,
                                                    );
                                                    moves.push(Move { kind: "rapid".into(), z: Some(retract_z), ..base.clone() });
                                                }
                                            } else {
                                                emit_closed_loop(
                                                    &mut moves,
                                                    &base,
                                                    &wall_pts,
                                                    z_cur,
                                                    z_next,
                                                    retract_z,
                                                    clearance_z,
                                                    feed,
                                                    plunge_feed,
                                                );
                                            }
                                            if let Some(ref cb) = cad_boundary {
                                                attach_cad_to_last_cut(
                                                    &mut moves,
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
                                            z_cur = z_next;
                                        }
                                    }
                                } else if island_zones.is_empty() {
                                    // No islands: concentric climb-milled offset rings with true G02/G03 corner & circle arcs
                                    let rings = build_concentric_pocket_paths(
                                        cont,
                                        eff_inset,
                                        step_over_mm,
                                        &op.transform,
                                        cut_dir,
                                    );
                                    // In a polygon pocket that isn't convex, a straight move between
                                    // rings, or a helix about a ring's centroid, can cross the walls:
                                    // each is checked against them.
                                    let keep = eff_inset;
                                    let wall_poly: Option<Vec<(f64, f64)>> = plain_polygon(cont)
                                        .map(|raw| {
                                            raw.iter()
                                                .map(|&(x, y)| op.transform.apply_xy(x, y))
                                                .collect()
                                        });
                                    let wall = wall_poly.as_deref();
                                    let inv_tf = |p: (f64, f64)| -> (f64, f64) {
                                        let rx = p.0 - op.transform.tx;
                                        let ry = p.1 - op.transform.ty;
                                        let det = op.transform.a * op.transform.d - op.transform.b * op.transform.c;
                                        if det.abs() < 1e-12 {
                                            (rx, ry)
                                        } else {
                                            (
                                                (op.transform.d * rx - op.transform.b * ry) / det,
                                                (-op.transform.c * rx + op.transform.a * ry) / det,
                                            )
                                        }
                                    };
                                    enum ShapeFit {
                                        Rect { cx: f64, cy: f64, hx: f64, hy: f64, cr: f64 },
                                        Circle { cx: f64, cy: f64, rad: f64 },
                                        Slot { p1: (f64, f64), p2: (f64, f64), rad: f64 },
                                    }
                                    let shape_fit = if wall.is_none() {
                                        cont.items.iter().rev().find_map(|it| match it.kind.as_str() {
                                            "rect" => {
                                                let (cx, cy) = tuple_xy(it.fields.get("center")).unwrap_or((0.0, 0.0));
                                                let (w, h) = tuple_xy(it.fields.get("size")).unwrap_or((40.0, 40.0));
                                                let (hx, hy) = (w * 0.5, h * 0.5);
                                                let cr = q_or(it.fields.get("corner_rad"), 0.0).clamp(0.0, hx.min(hy));
                                                Some(ShapeFit::Rect { cx, cy, hx, hy, cr })
                                            }
                                            "circle" => {
                                                let (cx, cy) = tuple_xy(it.fields.get("center")).unwrap_or((0.0, 0.0));
                                                let rad = q_opt(it.fields.get("dia"))
                                                    .map(|d| d * 0.5)
                                                    .or_else(|| q_opt(it.fields.get("rad")))
                                                    .unwrap_or(10.0);
                                                Some(ShapeFit::Circle { cx, cy, rad })
                                            }
                                            "polygon" => {
                                                let p1 = tuple_xy(it.fields.get("from"))?;
                                                let p2 = tuple_xy(it.fields.get("to"))?;
                                                let width = q_opt(it.fields.get("width"))?;
                                                Some(ShapeFit::Slot { p1, p2, rad: width * 0.5 })
                                            }
                                            _ => None,
                                        })
                                    } else {
                                        None
                                    };
                                    let concave_arc = if tr > 0.1 { Some((tr, cut_dir != "conventional")) } else { None };
                                    // For narrow elongated slots in work-hardening alloys (Stainless / Titanium),
                                    // use center-out trochoidal semicircular peeling (ae <= 25% D) instead of
                                    // 100% full-width concentric slotting.
                                    struct TrochSlotSpec {
                                        cx: f64,
                                        cy: f64,
                                        ux: f64,
                                        uy: f64,
                                        half_c: f64,
                                        r_peel: f64,
                                        det: f64,
                                    }
                                    let troch_slot: Option<TrochSlotSpec> = if mat_env.work_hardening {
                                        let det = op.transform.a * op.transform.d - op.transform.b * op.transform.c;
                                        if (det.abs() - 1.0).abs() < 0.02 {
                                            match shape_fit {
                                                Some(ShapeFit::Rect { cx, cy, hx, hy, cr }) => {
                                                    let short_h = hx.min(hy);
                                                    let long_h = hx.max(hy);
                                                    let r_peel = short_h - eff_inset;
                                                    let half_c = (long_h - short_h).max(0.0);
                                                    if cr >= short_h * 0.85
                                                        && short_h * 2.0 <= tdia * 3.0
                                                        && long_h >= short_h * 2.0
                                                        && r_peel >= 0.4
                                                        && half_c > 0.5
                                                    {
                                                        let (ux, uy) = if hy >= hx { (0.0, 1.0) } else { (1.0, 0.0) };
                                                        Some(TrochSlotSpec { cx, cy, ux, uy, half_c, r_peel, det })
                                                    } else {
                                                        None
                                                    }
                                                }
                                                Some(ShapeFit::Slot { p1, p2, rad }) => {
                                                    let dx = p2.0 - p1.0;
                                                    let dy = p2.1 - p1.1;
                                                    let len = dx.hypot(dy);
                                                    let r_peel = rad - eff_inset;
                                                    if rad * 2.0 <= tdia * 3.0
                                                        && len >= rad * 2.0
                                                        && r_peel >= 0.4
                                                        && len > 1.0
                                                    {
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
                                            }
                                        } else {
                                            None
                                        }
                                    } else {
                                        None
                                    };
                                    // Helper to measure radial clearance from a setup-space point to pocket wall.
                                    let point_wall_clearance = |pt: (f64, f64), ring_poly: Option<&[(f64, f64)]>| -> Option<f64> {
                                        if let Some(w) = wall {
                                            return point_inside_polygon(pt, w).then(|| point_clearance(pt, w));
                                        }
                                        if let Some(ref fit) = shape_fit {
                                            let (lx, ly) = inv_tf(pt);
                                            let d = match *fit {
                                                ShapeFit::Rect { cx, cy, hx, hy, cr } => {
                                                    let dx = (lx - cx).abs();
                                                    let dy = (ly - cy).abs();
                                                    if cr > 1e-6 && dx > hx - cr && dy > hy - cr {
                                                        cr - (dx - (hx - cr)).hypot(dy - (hy - cr))
                                                    } else {
                                                        (hx - dx).min(hy - dy)
                                                    }
                                                }
                                                ShapeFit::Circle { cx, cy, rad } => {
                                                    rad - (lx - cx).hypot(ly - cy)
                                                }
                                                ShapeFit::Slot { p1, p2, rad } => {
                                                    rad - point_segment_distance((lx, ly), p1, p2)
                                                }
                                            };
                                            return (d > 0.0).then_some(d);
                                        }
                                        if let Some(rp) = ring_poly {
                                            if rp.len() >= 3 && point_inside_polygon(pt, rp) {
                                                return Some(keep + point_clearance(pt, rp));
                                            }
                                        }
                                        None
                                    };
                                    // A helix into a ring: prefer an already-drilled pilot hole inside the
                                    // pocket covering this Z pass, else the true analytic/area center where
                                    // there is room for it, else the spot with most room, narrowed to fit.
                                    let helix =
                                        |ring: &ContourPath2D, z_hi: f64, z_lo: f64| -> Option<((f64, f64), f64)> {
                                            if !(use_helix && req_helix_r > 0.2) {
                                                return None;
                                            }
                                            let ring_poly = if wall.is_none() && shape_fit.is_none() {
                                                Some(ring.outline())
                                            } else {
                                                None
                                            };
                                            let target_center = if let Some(ref fit) = shape_fit {
                                                let center_local = match *fit {
                                                    ShapeFit::Rect { cx, cy, .. } => (cx, cy),
                                                    ShapeFit::Circle { cx, cy, .. } => (cx, cy),
                                                    ShapeFit::Slot { p1, p2, .. } => {
                                                        ((p1.0 + p2.0) * 0.5, (p1.1 + p2.1) * 0.5)
                                                    }
                                                };
                                                op.transform.apply_xy(center_local.0, center_local.1)
                                            } else {
                                                ring.centroid()
                                            };
                                            // Priority 1: snap helix entry onto a pre-drilled pilot hole
                                            // covering this Z cut inside the pocket (prevents off-center
                                            // interrupted edge-chopping against a drilled pilot lip).
                                            let mut best_pilot: Option<((f64, f64), f64, f64, f64)> = None;
                                            for &(px, py, pdia, pz_top, pz_bot) in &drilled_pilots {
                                                if pz_top < z_hi - 0.1 || pz_bot > z_lo + 0.1 || pdia < tdia * 0.5 {
                                                    continue;
                                                }
                                                let Some(clr) = point_wall_clearance((px, py), ring_poly.as_deref()) else {
                                                    continue;
                                                };
                                                let avail_r = clr - keep - 0.05;
                                                if avail_r <= 0.2 {
                                                    continue;
                                                }
                                                let hr = if pdia >= tdia + 0.5 {
                                                    // Fit inside the open pilot bore whenever possible
                                                    let inside_pilot_r = ((pdia - tdia) * 0.5 - 0.05).max(0.0);
                                                    if inside_pilot_r > 0.2 {
                                                        req_helix_r.min(inside_pilot_r).min(avail_r)
                                                    } else {
                                                        req_helix_r.min(avail_r)
                                                    }
                                                } else {
                                                    req_helix_r.min(avail_r)
                                                };
                                                if hr <= 0.2 {
                                                    continue;
                                                }
                                                let dist_c = (px - target_center.0).hypot(py - target_center.1);
                                                let replace = match best_pilot {
                                                    None => true,
                                                    Some((_, _, prev_dia, prev_d)) => {
                                                        pdia > prev_dia + 0.1
                                                            || ((pdia - prev_dia).abs() <= 0.1 && dist_c < prev_d)
                                                    }
                                                };
                                                if replace {
                                                    best_pilot = Some(((px, py), hr, pdia, dist_c));
                                                }
                                            }
                                            if let Some((p_xy, hr, _, _)) = best_pilot {
                                                return Some((p_xy, hr));
                                            }

                                            // Priority 2: true geometric center of analytic shape / ring centroid
                                            let Some(w) = wall else {
                                                if let Some(ref fit) = shape_fit {
                                                    let (center_local, room) = match *fit {
                                                        ShapeFit::Rect { cx, cy, hx, hy, .. } => {
                                                            ((cx, cy), hx.min(hy))
                                                        }
                                                        ShapeFit::Circle { cx, cy, rad } => ((cx, cy), rad),
                                                        ShapeFit::Slot { p1, p2, rad } => {
                                                            (((p1.0 + p2.0) * 0.5, (p1.1 + p2.1) * 0.5), rad)
                                                        }
                                                    };
                                                    let center_xy =
                                                        op.transform.apply_xy(center_local.0, center_local.1);
                                                    if room >= keep + req_helix_r - 1e-6 {
                                                        return Some((center_xy, req_helix_r));
                                                    }
                                                    let r = req_helix_r.min(room - keep - 0.05);
                                                    return (r > 0.2).then_some((center_xy, r));
                                                }
                                                // Non-polygon / non-ShapeFit contour: verify helix circle fits strictly
                                                // inside the already-inset toolpath ring before allowing helical entry.
                                                let rp = ring_poly.as_deref().unwrap_or(&[]);
                                                if rp.len() < 3 {
                                                    return None;
                                                }
                                                if point_inside_polygon(target_center, rp)
                                                    && point_clearance(target_center, rp) >= req_helix_r
                                                {
                                                    return Some((target_center, req_helix_r));
                                                }
                                                let (spot, room) = helix_spot(ring, rp);
                                                let r = req_helix_r.min(room - 0.05);
                                                return (point_inside_polygon(spot, rp) && r > 0.2)
                                                    .then_some((spot, r));
                                            };
                                            if point_inside_polygon(target_center, w)
                                                && point_clearance(target_center, w) >= keep + req_helix_r
                                            {
                                                return Some((target_center, req_helix_r));
                                            }
                                            let (spot, room) = helix_spot(ring, w);
                                            let r = req_helix_r.min(room - keep - 0.05);
                                            (r > 0.2).then_some((spot, r))
                                        };
                                    let pocket_comp_mode = resolve_mill_comp_mode(op, tool);
                                    let crc_code = if cut_dir == "conventional" { "G42" } else { "G41" };
                                    let nominal_wall_paths: Vec<ContourPath2D> =
                                        if pocket_comp_mode == MillCompMode::Controller {
                                            let nom_inset = if contour_is_pre_offset(cont) { 0.0 } else { leave_w };
                                            contour_paths(cont, -nom_inset, &op.transform, true, cut_dir)
                                        } else {
                                            Vec::new()
                                        };
                                    let ring_outlines: Vec<Vec<(f64, f64)>> = if op2_stock_clip.is_some() {
                                        rings.iter().map(ContourPath2D::outline).collect()
                                    } else {
                                        Vec::new()
                                    };
                                    let mut z_cur = z_top;
                                    let mut first_z_level = true;
                                    while z_cur > target_bot + 1e-6 {
                                        let z_next = (z_cur - step_down).max(target_bot);
                                        if let Some(ref clip) = op2_stock_clip {
                                            if clip.is_pocket_level_cleared(&ring_outlines, tr, z_next, z_cur) {
                                                z_cur = z_next;
                                                continue;
                                            }
                                        }
                                        let entry_z_top = z_cur.max(deepest_emitted_cut_z);
                                        let level_retract_z = if first_z_level { retract_z } else { safe_link_z };
                                        first_z_level = false;
                                        moves.push(Move { kind: "rapid".into(), z: Some(level_retract_z), ..base.clone() });
                                        if let Some(ref ts) = troch_slot {
                                            // Center-out trochoidal peeling for narrow work-hardening slots:
                                            // never exceeds min(step_over, 25% D) radial engagement.
                                            let vx = -ts.uy;
                                            let vy = ts.ux;
                                            let to_world = |s: f64, t: f64| -> (f64, f64) {
                                                op.transform.apply_xy(
                                                    ts.cx + s * ts.ux + t * vx,
                                                    ts.cy + s * ts.uy + t * vy,
                                                )
                                            };
                                            let step_s = step_over_mm.min(tdia * 0.25).max(0.4);
                                            // Issue #46 Item #8: Low-ae trochoidal narrow-slot peeling (`step_s <= 16% D`)
                                            // should not crawl at 25% feed (`F540 -> F135`); keep a 0.50 floor.
                                            let peel_floor = if step_s <= tdia * 0.16 + 1e-6 { 0.50 } else { 0.35 };
                                            let peel_scale = (ts.r_peel / (ts.r_peel + tr)).clamp(peel_floor, 1.0);
                                            let peel_arc_feed = if peel_scale < 0.92 {
                                                ((feed * peel_scale) * 10.0).round() / 10.0
                                            } else {
                                                feed
                                            };
                                            let climb_ccw = (cut_dir != "conventional") ^ (ts.det < 0.0);
                                            let arc_kind = if climb_ccw { "arc_ccw" } else { "arc_cw" };
                                            let t_sign = if cut_dir != "conventional" { 1.0 } else { -1.0 };

                                            // Prefer a pre-drilled pilot hole on the slot centerline covering this Z pass
                                            let mut s_entry = 0.0f64;
                                            let mut pilot_dia: Option<f64> = None;
                                            for &(px, py, pdia, pz_top, pz_bot) in &drilled_pilots {
                                                if pz_top < z_cur - 0.1 || pz_bot > z_next + 0.1 || pdia < tdia * 0.5 {
                                                    continue;
                                                }
                                                let (lx, ly) = inv_tf((px, py));
                                                let s_p = (lx - ts.cx) * ts.ux + (ly - ts.cy) * ts.uy;
                                                let t_p = (lx - ts.cx) * vx + (ly - ts.cy) * vy;
                                                if t_p.abs() <= 0.35 && s_p.abs() <= ts.half_c + 0.1 {
                                                    if pilot_dia.is_none_or(|d| pdia > d) {
                                                        s_entry = s_p.clamp(-ts.half_c, ts.half_c);
                                                        pilot_dia = Some(pdia);
                                                    }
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
                                                    let eff_ramp = if pilot_dia.is_some_and(|d| d >= tdia * 0.65) {
                                                        helix_ramp_deg.max(8.0).min(12.0)
                                                    } else {
                                                        helix_ramp_deg
                                                    };
                                                    emit_helix_entry(
                                                        &mut moves,
                                                        &base,
                                                        (entry_c.0 + hr, entry_c.1),
                                                        entry_c,
                                                        entry_z_top,
                                                        z_next,
                                                        clearance_z,
                                                        eff_ramp,
                                                        plunge_feed,
                                                    );
                                                    opened_r = hr;
                                                } else {
                                                    moves.push(Move { kind: "rapid".into(), x: Some(entry_c.0), y: Some(entry_c.1), ..base.clone() });
                                                    moves.push(Move { kind: "rapid".into(), z: Some(crate::cycle_opt::live_z_approach(entry_z_top, z_top, clearance_z, retract_z)), ..base.clone() });
                                                    moves.push(Move { kind: "linear".into(), z: Some(z_next), feed: Some(plunge_feed), feed_mode: Some("mm_min".into()), ..base.clone() });
                                                }
                                            } else if pilot_clears_tool || !use_helix {
                                                moves.push(Move { kind: "rapid".into(), x: Some(entry_c.0), y: Some(entry_c.1), ..base.clone() });
                                                moves.push(Move { kind: "rapid".into(), z: Some(crate::cycle_opt::live_z_approach(entry_z_top, z_top, clearance_z, retract_z)), ..base.clone() });
                                                moves.push(Move { kind: "linear".into(), z: Some(z_next), feed: Some(plunge_feed), feed_mode: Some("mm_min".into()), ..base.clone() });
                                            }

                                            // 2. Concentrically open entry circle up to full peel radius r_peel
                                            let mut cur_r = (opened_r + step_s).min(ts.r_peel);
                                            loop {
                                                let r_scale = (cur_r / (cur_r + tr)).clamp(peel_floor, 1.0);
                                                let r_feed = if r_scale < 0.92 {
                                                    ((feed * r_scale) * 10.0).round() / 10.0
                                                } else {
                                                    feed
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

                                            // 3. Peel +u side (s_entry -> +half_c)
                                            let mut s_prev = s_entry;
                                            while s_prev < ts.half_c - 1e-4 {
                                                let s_next = (s_prev + step_s).min(ts.half_c);
                                                let p_back = to_world(s_prev, -ts.r_peel * t_sign);
                                                if (p_back.0 - cur_pos.0).hypot(p_back.1 - cur_pos.1) > 1e-3 {
                                                    moves.push(Move { kind: "linear".into(), x: Some(p_back.0), y: Some(p_back.1), z: Some(z_next), feed: Some(feed), feed_mode: Some("mm_min".into()), ..base.clone() });
                                                }
                                                let p_start = to_world(s_next, -ts.r_peel * t_sign);
                                                let p_end = to_world(s_next, ts.r_peel * t_sign);
                                                let p_ctr = to_world(s_next, 0.0);
                                                moves.push(Move { kind: "linear".into(), x: Some(p_start.0), y: Some(p_start.1), z: Some(z_next), feed: Some(peel_arc_feed), feed_mode: Some("mm_min".into()), ..base.clone() });
                                                moves.push(Move { kind: arc_kind.into(), x: Some(p_end.0), y: Some(p_end.1), z: Some(z_next), i: Some(p_ctr.0 - p_start.0), j: Some(p_ctr.1 - p_start.1), feed: Some(peel_arc_feed), feed_mode: Some("mm_min".into()), ..base.clone() });
                                                cur_pos = p_end;
                                                s_prev = s_next;
                                            }

                                            // 4. Peel -u side (s_entry -> -half_c)
                                            if s_entry > -ts.half_c + 1e-4 {
                                                let p_mid = to_world(s_prev, 0.0);
                                                moves.push(Move { kind: "linear".into(), x: Some(p_mid.0), y: Some(p_mid.1), z: Some(z_next), feed: Some(feed), feed_mode: Some("mm_min".into()), ..base.clone() });
                                                moves.push(Move { kind: "linear".into(), x: Some(entry_c.0), y: Some(entry_c.1), z: Some(z_next), feed: Some(feed), feed_mode: Some("mm_min".into()), ..base.clone() });
                                                cur_pos = entry_c;
                                                let mut s_prev_n = s_entry;
                                                while s_prev_n > -ts.half_c + 1e-4 {
                                                    let s_next_n = (s_prev_n - step_s).max(-ts.half_c);
                                                    // Negating u also negates v so (u_neg, v_neg) stays right-handed!
                                                    let p_back = to_world(s_prev_n, ts.r_peel * t_sign);
                                                    if (p_back.0 - cur_pos.0).hypot(p_back.1 - cur_pos.1) > 1e-3 {
                                                        moves.push(Move { kind: "linear".into(), x: Some(p_back.0), y: Some(p_back.1), z: Some(z_next), feed: Some(feed), feed_mode: Some("mm_min".into()), ..base.clone() });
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

                                            // 5. Final perimeter wall cleanup pass (removes any side-wall peel cusps)
                                            let mut at: Option<(f64, f64)> = Some(cur_pos);
                                            if pocket_comp_mode == MillCompMode::Cam {
                                                if let Some(outer_ring) = rings.last() {
                                                    let near_wall = outer_ring.starting_nearest(cur_pos);
                                                    moves.push(Move {
                                                        kind: "linear".into(),
                                                        x: Some(near_wall.start.0),
                                                        y: Some(near_wall.start.1),
                                                        z: Some(z_next),
                                                        feed: Some(feed),
                                                        feed_mode: Some("mm_min".into()),
                                                        ..base.clone()
                                                    });
                                                    emit_contour_path_moves_scaled(
                                                        &mut moves,
                                                        &near_wall,
                                                        z_next,
                                                        feed,
                                                        concave_arc,
                                                        &base,
                                                    );
                                                }
                                            } else {
                                                let finish_paths: Vec<ContourPath2D> =
                                                    if pocket_comp_mode == MillCompMode::Controller
                                                        && !nominal_wall_paths.is_empty()
                                                    {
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
                                                        &mut moves,
                                                        fp,
                                                        entry_z_top,
                                                        z_next,
                                                        safe_link_z,
                                                        clearance_z,
                                                        plunge_feed,
                                                        feed,
                                                        crc_code,
                                                        pocket_comp_mode,
                                                        lead_d,
                                                        lead_out_d,
                                                        lead_arc_r,
                                                        true,
                                                        tr,
                                                        at.is_some(),
                                                        &base,
                                                    );
                                                    at = None;
                                                }
                                            }
                                            if let Some(ref cb) = cad_boundary {
                                                attach_cad_to_last_cut(
                                                    &mut moves,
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
                                        } else if !rings.is_empty() {
                                            let mut at: Option<(f64, f64)> = None;
                                            let rough_end = if pocket_comp_mode != MillCompMode::Cam && rings.len() > 1 {
                                                rings.len() - 1
                                            } else if pocket_comp_mode != MillCompMode::Cam {
                                                0
                                            } else {
                                                rings.len()
                                            };
                                            for (ring_idx, ring) in rings[..rough_end].iter().enumerate() {
                                                if let Some(ref clip) = op2_stock_clip {
                                                    if let Some(outline) = ring_outlines.get(ring_idx) {
                                                        if clip.is_polyline_cleared(outline, tr, z_next, z_cur) {
                                                            continue;
                                                        }
                                                    }
                                                }
                                                // Always step to the nearest point on the next concentric ring
                                                // instead of traversing diagonally across the pocket to ring.start.
                                                let reach = |p: (f64, f64)| {
                                                    let near = ring.starting_nearest(p);
                                                    let far = |q: (f64, f64)| {
                                                        (q.0 - p.0).hypot(q.1 - p.1)
                                                    };
                                                    let prefer_orig = far(ring.start) <= far(near.start) + 0.5;
                                                    let Some(w) = wall else {
                                                        return Some(if prefer_orig { ring.clone() } else { near });
                                                    };
                                                    if prefer_orig && link_keeps_clear(p, ring.start, w, keep) {
                                                        return Some(ring.clone());
                                                    }
                                                    link_keeps_clear(p, near.start, w, keep)
                                                        .then_some(near)
                                                };
                                                // The cutter stays down only to go on to the ring around
                                                // the one it cut: one beside it is in a part of the pocket
                                                // not yet opened at this depth, entered afresh.
                                                let around = |p: &(f64, f64)| {
                                                    wall.is_none()
                                                        || point_inside_polygon(*p, &ring.outline())
                                                };
                                                let mut path = at.filter(around).and_then(reach);
                                                let is_fresh_entry = path.is_none();
                                                let mut entered_helix_r = 0.0f64;
                                                if path.is_none() {
                                                    // Entering afresh: lift off the floor first, if on it.
                                                    if at.is_some() {
                                                        moves.push(Move { kind: "rapid".into(), z: Some(safe_link_z), ..base.clone() });
                                                    }
                                                    // If a pre-drilled pilot hole wider than the cutter covers
                                                    // entry_z_top..z_next inside this pocket, drop directly down
                                                    // the open pilot instead of burning solid-stock helical turns!
                                                    let open_pilot_xy = drilled_pilots
                                                        .iter()
                                                        .filter(|&&(px, py, pdia, pz_top, pz_bot)| {
                                                            pdia >= tdia + 0.1
                                                                && pz_top >= entry_z_top - 0.1
                                                                && pz_bot <= z_next + 0.1
                                                                && point_wall_clearance((px, py), None)
                                                                    .is_some_and(|c| c >= keep - 0.05)
                                                        })
                                                        .max_by(|a, b| a.2.total_cmp(&b.2))
                                                        .map(|&(px, py, pdia, _, _)| (px, py, pdia));
                                                    if let Some((px, py, pdia)) = open_pilot_xy {
                                                        entered_helix_r = pdia * 0.5;
                                                        moves.push(Move { kind: "rapid".into(), x: Some(px), y: Some(py), ..base.clone() });
                                                        moves.push(Move {
                                                            kind: "rapid".into(),
                                                            z: Some(crate::cycle_opt::live_z_approach(entry_z_top, z_top, clearance_z, retract_z)),
                                                            ..base.clone()
                                                        });
                                                        moves.push(Move {
                                                            kind: "linear".into(),
                                                            z: Some(z_next),
                                                            feed: Some(plunge_feed),
                                                            feed_mode: Some("mm_min".into()),
                                                            ..base.clone()
                                                        });
                                                        path = reach((px, py));
                                                        if path.is_none() {
                                                            moves.push(Move { kind: "rapid".into(), z: Some(safe_link_z), ..base.clone() });
                                                        }
                                                    } else if let Some(((cx, cy), hr)) = helix(ring, entry_z_top, z_next) {
                                                        entered_helix_r = hr;
                                                        emit_helix_entry(
                                                            &mut moves,
                                                            &base,
                                                            (cx + hr, cy),
                                                            (cx, cy),
                                                            entry_z_top,
                                                            z_next,
                                                            clearance_z,
                                                            helix_ramp_deg,
                                                            plunge_feed,
                                                        );
                                                        path = reach((cx + hr, cy));
                                                        if path.is_none() {
                                                            moves.push(Move { kind: "rapid".into(), z: Some(safe_link_z), ..base.clone() });
                                                        }
                                                    }
                                                }
                                                // Opening pass (first ring OR freshly entered secondary lobe) plows
                                                // a 100%-width full slot when it extends past the helix bore; derate
                                                // feed accordingly so the cutter is not overloaded on 100% engagement.
                                                let is_full_slot_ring = if ring_idx == 0 || is_fresh_entry {
                                                    let pts = ring.outline();
                                                    let (mut rx0, mut rx1, mut ry0, mut ry1) =
                                                        (f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY);
                                                    for &(px, py) in &pts {
                                                        rx0 = rx0.min(px);
                                                        rx1 = rx1.max(px);
                                                        ry0 = ry0.min(py);
                                                        ry1 = ry1.max(py);
                                                    }
                                                    let max_span = (rx1 - rx0).max(ry1 - ry0);
                                                    !use_helix || max_span > 2.0 * entered_helix_r + 0.5
                                                } else {
                                                    false
                                                };
                                                let ring_feed = if is_full_slot_ring { slot_feed } else { feed };
                                                let path = match path {
                                                    Some(path) => {
                                                        moves.push(Move {
                                                            kind: "linear".into(),
                                                            x: Some(path.start.0),
                                                            y: Some(path.start.1),
                                                            z: Some(z_next),
                                                            feed: Some(ring_feed),
                                                            feed_mode: Some("mm_min".into()),
                                                            ..base.clone()
                                                        });
                                                        path
                                                    }
                                                    None => match entry_strategy {
                                                        EntryStrategy::Ramp { angle_deg } => {
                                                            emit_path_ramp_entry(
                                                                &mut moves,
                                                                &base,
                                                                ring,
                                                                entry_z_top,
                                                                z_next,
                                                                clearance_z,
                                                                angle_deg,
                                                                plunge_feed,
                                                                ring_feed,
                                                            )
                                                        }
                                                        _ => {
                                                            moves.push(Move { kind: "rapid".into(), x: Some(ring.start.0), y: Some(ring.start.1), ..base.clone() });
                                                            moves.push(Move { kind: "rapid".into(), z: Some(crate::cycle_opt::live_z_approach(entry_z_top, z_top, clearance_z, retract_z)), ..base.clone() });
                                                            moves.push(Move { kind: "linear".into(), z: Some(z_next), feed: Some(plunge_feed), feed_mode: Some("mm_min".into()), ..base.clone() });
                                                            ring.clone()
                                                        }
                                                    },
                                                };
                                                emit_contour_path_moves_scaled(
                                                    &mut moves,
                                                    &path,
                                                    z_next,
                                                    ring_feed,
                                                    concave_arc,
                                                    &base,
                                                );
                                                at = Some(path.end());
                                            }
                                            if pocket_comp_mode != MillCompMode::Cam {
                                                let finish_paths: Vec<ContourPath2D> =
                                                    if pocket_comp_mode == MillCompMode::Controller
                                                        && !nominal_wall_paths.is_empty()
                                                    {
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
                                                for fp in &finish_paths {
                                                    emit_crc_contour_pass(
                                                        &mut moves,
                                                        fp,
                                                        entry_z_top,
                                                        z_next,
                                                        safe_link_z,
                                                        clearance_z,
                                                        plunge_feed,
                                                        feed,
                                                        crc_code,
                                                        pocket_comp_mode,
                                                        lead_d,
                                                        lead_out_d,
                                                        lead_arc_r,
                                                        true,
                                                        tr,
                                                        at.is_some(),
                                                        &base,
                                                    );
                                                    at = None;
                                                }
                                            }
                                            if let Some(ref cb) = cad_boundary {
                                                attach_cad_to_last_cut(
                                                    &mut moves,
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
                                        }
                                        let end_z = if z_next > target_bot + 1e-6 {
                                            safe_link_z
                                        } else {
                                            retract_z
                                        };
                                        moves.push(Move { kind: "rapid".into(), z: Some(end_z), ..base.clone() });
                                        deepest_emitted_cut_z = deepest_emitted_cut_z.min(z_next);
                                        z_cur = z_next;
                                    }
                                } else if let Some((acx, acy, r_in, r_out)) =
                                    concentric_annulus_params(cont, &island_contours)
                                {
                                    // Concentric annular ring pocket (e.g. O-ring seal groove):
                                    // true G02/G03 180° circular arcs with zero retract hops inside each Z level.
                                    let r_lo = (r_in + tr + leave_w).max(0.5);
                                    let r_hi = (r_out - tr - leave_w).max(r_lo);
                                    let mut ring_radii = Vec::new();
                                    if r_hi - r_lo < 1e-3 {
                                        ring_radii.push((r_lo + r_hi) * 0.5);
                                    } else {
                                        let mut cur_r = r_lo;
                                        while cur_r < r_hi - 1e-3 && ring_radii.len() < 40 {
                                            ring_radii.push(cur_r);
                                            cur_r += step_over_mm;
                                        }
                                        ring_radii.push(r_hi);
                                    }
                                    let climb = cut_dir == "climb";
                                    let (wcx, wcy) = op.transform.apply_xy(acx, acy);

                                    let annulus_polys: Vec<Vec<(f64, f64)>> = if op2_stock_clip.is_some() {
                                        ring_radii
                                            .iter()
                                            .map(|&rad| {
                                                (0..=32)
                                                    .map(|k| {
                                                        let a = (k as f64) * (2.0 * PI / 32.0);
                                                        op.transform.apply_xy(acx + rad * a.cos(), acy + rad * a.sin())
                                                    })
                                                    .collect()
                                            })
                                            .collect()
                                    } else {
                                        Vec::new()
                                    };
                                    let mut z_cur = z_top;
                                    while z_cur > target_bot + 1e-6 {
                                        let z_next = (z_cur - step_down).max(target_bot);
                                        if let Some(ref clip) = op2_stock_clip {
                                            if clip.is_pocket_level_cleared(&annulus_polys, tr, z_next, z_cur) {
                                                z_cur = z_next;
                                                continue;
                                            }
                                        }
                                        let entry_z_top = z_cur.max(deepest_emitted_cut_z);
                                        let first_r = ring_radii[0];
                                        let (sx0, sy0) = op.transform.apply_xy(acx + first_r, acy);
                                        moves.push(Move { kind: "rapid".into(), z: Some(retract_z), ..base.clone() });
                                        if let EntryStrategy::Ramp { angle_deg } = entry_strategy {
                                            let (sx_neg, sy_neg) = op.transform.apply_xy(acx - first_r, acy);
                                            let want_ccw = if ring_radii.len() > 1 { !climb } else { climb };
                                            let ramp_ring = ContourPath2D {
                                                start: (sx0, sy0),
                                                segs: vec![
                                                    PathSeg2D::Arc { to: (sx_neg, sy_neg), center: (wcx, wcy), ccw: want_ccw },
                                                    PathSeg2D::Arc { to: (sx0, sy0), center: (wcx, wcy), ccw: want_ccw },
                                                ],
                                            };
                                            emit_path_ramp_entry(
                                                &mut moves,
                                                &base,
                                                &ramp_ring,
                                                entry_z_top,
                                                z_next,
                                                clearance_z,
                                                angle_deg,
                                                plunge_feed,
                                                slot_feed,
                                            );
                                        } else {
                                            moves.push(Move { kind: "rapid".into(), x: Some(sx0), y: Some(sy0), ..base.clone() });
                                            moves.push(Move { kind: "rapid".into(), z: Some(crate::cycle_opt::live_z_approach(entry_z_top, z_top, clearance_z, retract_z)), ..base.clone() });
                                            moves.push(Move {
                                                kind: "linear".into(),
                                                z: Some(z_next),
                                                feed: Some(plunge_feed),
                                                feed_mode: Some("mm_min".into()),
                                                ..base.clone()
                                            });
                                        }

                                        for (r_idx, &rad) in ring_radii.iter().enumerate() {
                                            let (p_pos_x, p_pos_y) = op.transform.apply_xy(acx + rad, acy);
                                            let (p_neg_x, p_neg_y) = op.transform.apply_xy(acx - rad, acy);
                                            let ring_feed = if r_idx == 0 { slot_feed } else { feed };
                                            if r_idx > 0 {
                                                moves.push(Move {
                                                    kind: "linear".into(),
                                                    x: Some(p_pos_x),
                                                    y: Some(p_pos_y),
                                                    z: Some(z_next),
                                                    feed: Some(feed),
                                                    feed_mode: Some("mm_min".into()),
                                                    ..base.clone()
                                                });
                                            }
                                            // Inner island ring climbs CW; outer pocket wall climbs CCW (preserved across mirror)
                                            let want_ccw = if r_idx == 0 && ring_radii.len() > 1 {
                                                !climb
                                            } else {
                                                climb
                                            };
                                            let arc_kind = if want_ccw { "arc_ccw" } else { "arc_cw" };
                                            moves.push(Move {
                                                kind: arc_kind.into(),
                                                x: Some(p_neg_x),
                                                y: Some(p_neg_y),
                                                z: Some(z_next),
                                                i: Some(wcx - p_pos_x),
                                                j: Some(wcy - p_pos_y),
                                                feed: Some(ring_feed),
                                                feed_mode: Some("mm_min".into()),
                                                ..base.clone()
                                            });
                                            moves.push(Move {
                                                kind: arc_kind.into(),
                                                x: Some(p_pos_x),
                                                y: Some(p_pos_y),
                                                z: Some(z_next),
                                                i: Some(wcx - p_neg_x),
                                                j: Some(wcy - p_neg_y),
                                                feed: Some(ring_feed),
                                                feed_mode: Some("mm_min".into()),
                                                ..base.clone()
                                            });
                                        }

                                        if let Some(ref cb) = cad_boundary {
                                            attach_cad_to_last_cut(
                                                &mut moves,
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

                                        moves.push(Move { kind: "rapid".into(), z: Some(retract_z), ..base.clone() });
                                        deepest_emitted_cut_z = deepest_emitted_cut_z.min(z_next);
                                        z_cur = z_next;
                                    }
                                } else {
                                    // Full interior raster clearing WITH island avoidance + climb-milled wall & island arc loops
                                    let keep = eff_inset;
                                    let local_wall_poly = plain_polygon(cont);
                                    let world_wall_poly: Option<Vec<(f64, f64)>> = local_wall_poly
                                        .as_ref()
                                        .map(|raw| {
                                            raw.iter()
                                                .map(|&(x, y)| op.transform.apply_xy(x, y))
                                                .collect()
                                        });
                                    let entry_local = find_island_safe_entry(cont, keep, &island_zones, req_helix_r);
                                    let raster_segs = build_island_clipped_raster(cont, keep, step_over_mm, &island_zones);
                                    let island_keepouts: Vec<Option<IslandKeepout2D>> = island_contours
                                        .iter()
                                        .map(|ic| {
                                            let exp = if contour_is_pre_offset(ic) { 0.0 } else { tr + leave_w };
                                            build_island_keepout(ic, exp, &op.transform, cut_dir)
                                        })
                                        .collect();
                                    let all_island_keepouts: Vec<&IslandKeepout2D> =
                                        island_keepouts.iter().flatten().collect();
                                    let wall_paths: Vec<ContourPath2D> =
                                        contour_paths(cont, -keep, &op.transform, true, cut_dir)
                                            .into_iter()
                                            .flat_map(|wp| {
                                                wall_loop_outside_island_refs(&wp, &all_island_keepouts)
                                                    .unwrap_or_else(|| vec![wp])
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
                                                .filter_map(|(_, k)| k.as_ref())
                                                .collect();
                                            contour_paths(ic, exp, &op.transform, false, cut_dir)
                                                .into_iter()
                                                .flat_map(|ip| {
                                                    if let Some(ref wp) = world_wall_poly {
                                                        path_inside_polygon_clearance(&ip, wp, keep)
                                                            .unwrap_or_else(|| vec![ip])
                                                    } else {
                                                        island_loop_inside_wall(&ip, &wall_pts)
                                                            .unwrap_or_else(|| vec![ip])
                                                    }
                                                })
                                                .flat_map(move |ip| {
                                                    wall_loop_outside_island_refs(&ip, &others)
                                                        .unwrap_or_else(|| vec![ip])
                                                })
                                        })
                                        .collect();

                                    let has_island_pocket_work = entry_local.is_some()
                                        || !raster_segs.is_empty()
                                        || !wall_paths.is_empty()
                                        || !island_paths.is_empty();
                                    let (world_raster_segs, island_loop_polys): (
                                        Vec<((f64, f64), (f64, f64))>,
                                        Vec<Vec<(f64, f64)>>,
                                    ) = if op2_stock_clip.is_some() {
                                        let rsegs = raster_segs
                                            .iter()
                                            .map(|&(a, b)| {
                                                (
                                                    op.transform.apply_xy(a.0, a.1),
                                                    op.transform.apply_xy(b.0, b.1),
                                                )
                                            })
                                            .collect();
                                        let mut lps: Vec<Vec<(f64, f64)>> =
                                            wall_paths.iter().map(ContourPath2D::outline).collect();
                                        lps.extend(island_paths.iter().map(ContourPath2D::outline));
                                        (rsegs, lps)
                                    } else {
                                        (Vec::new(), Vec::new())
                                    };
                                    let mut z_cur = z_top;
                                    while has_island_pocket_work && z_cur > target_bot + 1e-6 {
                                        let z_next = (z_cur - step_down).max(target_bot);
                                        if let Some(ref clip) = op2_stock_clip {
                                            if clip.is_raster_and_loops_cleared(
                                                &world_raster_segs,
                                                &island_loop_polys,
                                                tr,
                                                z_next,
                                                z_cur,
                                            ) {
                                                z_cur = z_next;
                                                continue;
                                            }
                                        }
                                        let entry_z_top = z_cur.max(deepest_emitted_cut_z);
                                        moves.push(Move { kind: "rapid".into(), z: Some(retract_z), ..base.clone() });

                                        // 1. Island-safe entry plunge (helical or vertical; ramp enters along raster segments below)
                                        let mut cur_local: Option<(f64, f64)> = None;
                                        let entry_local = if matches!(entry_strategy, EntryStrategy::Ramp { .. }) && !raster_segs.is_empty() {
                                            None
                                        } else {
                                            entry_local
                                        };
                                        if let Some((ex, ey, hr)) = entry_local {
                                            let (wx, wy) = op.transform.apply_xy(ex, ey);
                                            if use_helix && hr > 0.25 {
                                                let (hx, hy) = op.transform.apply_xy(ex + hr, ey);
                                                emit_helix_entry(
                                                    &mut moves,
                                                    &base,
                                                    (hx, hy),
                                                    (wx, wy),
                                                    entry_z_top,
                                                    z_next,
                                                    clearance_z,
                                                    helix_ramp_deg,
                                                    plunge_feed,
                                                );
                                                cur_local = Some((ex + hr, ey));
                                            } else {
                                                moves.push(Move { kind: "rapid".into(), x: Some(wx), y: Some(wy), ..base.clone() });
                                                moves.push(Move { kind: "rapid".into(), z: Some(crate::cycle_opt::live_z_approach(entry_z_top, z_top, clearance_z, retract_z)), ..base.clone() });
                                                moves.push(Move { kind: "linear".into(), z: Some(z_next), feed: Some(plunge_feed), feed_mode: Some("mm_min".into()), ..base.clone() });
                                                cur_local = Some((ex, ey));
                                            }
                                        }

                                        // 2. Interior raster segments clipped cleanly around islands
                                        for &(p0, p1) in &raster_segs {
                                            let (w0x, w0y) = op.transform.apply_xy(p0.0, p0.1);
                                            let (w1x, w1y) = op.transform.apply_xy(p1.0, p1.1);
                                            let can_link = cur_local.is_some_and(|prev| {
                                                let d = ((p0.0 - prev.0).powi(2) + (p0.1 - prev.1).powi(2)).sqrt();
                                                d <= step_over_mm * 2.5
                                                    && segment_clear_of_islands(prev, p0, &island_zones)
                                                    && local_wall_poly
                                                        .as_deref()
                                                        .is_none_or(|w| link_keeps_clear(prev, p0, w, keep))

                                            });
                                            if can_link {
                                                moves.push(Move {
                                                    kind: "linear".into(),
                                                    x: Some(w0x),
                                                    y: Some(w0y),
                                                    z: Some(z_next),
                                                    feed: Some(feed),
                                                    feed_mode: Some("mm_min".into()),
                                                    ..base.clone()
                                                });
                                            } else {
                                                if cur_local.is_some() {
                                                    moves.push(Move { kind: "rapid".into(), z: Some(safe_link_z), ..base.clone() });
                                                }
                                                let non_center_cutting = tool
                                                    .get("center_cutting")
                                                    .and_then(EvalVal::as_bool)
                                                    == Some(false)
                                                    || matches!(
                                                        tool.get("type").and_then(EvalVal::as_str),
                                                        Some("face_mill" | "shell_mill" | "fly_cutter" | "indexable_end_mill")
                                                    );
                                                let ramp_angle = match entry_strategy {
                                                    EntryStrategy::Ramp { angle_deg } => Some(angle_deg),
                                                    EntryStrategy::Helix { .. } if non_center_cutting => {
                                                        let seg_len = (w1x - w0x).hypot(w1y - w0y);
                                                        if seg_len >= 0.5 {
                                                            Some(helix_ramp_deg.max(3.0))
                                                        } else {
                                                            None
                                                        }
                                                    }
                                                    _ => None,
                                                };
                                                if let Some(angle_deg) = ramp_angle {
                                                    emit_zigzag_ramp(
                                                        &mut moves,
                                                        &base,
                                                        (w0x, w0y),
                                                        (w1x, w1y),
                                                        entry_z_top,
                                                        z_next,
                                                        clearance_z,
                                                        angle_deg,
                                                        plunge_feed,
                                                        feed,
                                                    );
                                                } else {
                                                    moves.push(Move { kind: "rapid".into(), x: Some(w0x), y: Some(w0y), ..base.clone() });
                                                    moves.push(Move { kind: "rapid".into(), z: Some(crate::cycle_opt::live_z_approach(entry_z_top, z_top, clearance_z, safe_link_z)), ..base.clone() });
                                                    moves.push(Move { kind: "linear".into(), z: Some(z_next), feed: Some(plunge_feed), feed_mode: Some("mm_min".into()), ..base.clone() });
                                                }
                                            }
                                            moves.push(Move {
                                                kind: "linear".into(),
                                                x: Some(w1x),
                                                y: Some(w1y),
                                                z: Some(z_next),
                                                feed: Some(feed),
                                                feed_mode: Some("mm_min".into()),
                                                ..base.clone()
                                            });
                                            cur_local = Some(p1);
                                        }

                                        // 3. Climb-milled outer pocket perimeter pass(es) clipped clear of islands (true G02/G03 arcs!)
                                        let pocket_comp_mode = resolve_mill_comp_mode(op, tool);
                                        let crc_code = if cut_dir == "conventional" { "G42" } else { "G41" };
                                        let wall_for_cut: Vec<ContourPath2D> =
                                            if pocket_comp_mode == MillCompMode::Controller {
                                                let nom_inset = if contour_is_pre_offset(cont) { 0.0 } else { leave_w };
                                                contour_paths(cont, -nom_inset, &op.transform, true, cut_dir)
                                            } else {
                                                wall_paths.clone()
                                            };
                                        for wp in &wall_for_cut {
                                            if pocket_comp_mode != MillCompMode::Cam {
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
                                                emit_crc_contour_pass(
                                                    &mut moves,
                                                    wp,
                                                    entry_z_top,
                                                    z_next,
                                                    safe_link_z,
                                                    clearance_z,
                                                    plunge_feed,
                                                    feed,
                                                    crc_code,
                                                    pocket_comp_mode,
                                                    lead_d,
                                                    lead_out_d,
                                                    lead_arc_r,
                                                    true,
                                                    tr,
                                                    true,
                                                    &base,
                                                );
                                            } else {
                                                moves.push(Move { kind: "rapid".into(), z: Some(safe_link_z), ..base.clone() });
                                                moves.push(Move { kind: "rapid".into(), x: Some(wp.start.0), y: Some(wp.start.1), ..base.clone() });
                                                moves.push(Move { kind: "rapid".into(), z: Some(crate::cycle_opt::live_z_approach(entry_z_top, z_top, clearance_z, safe_link_z)), ..base.clone() });
                                                moves.push(Move { kind: "linear".into(), z: Some(z_next), feed: Some(plunge_feed), feed_mode: Some("mm_min".into()), ..base.clone() });
                                                emit_contour_path_moves_scaled(
                                                    &mut moves,
                                                    wp,
                                                    z_next,
                                                    feed,
                                                    if tr > 0.1 { Some((tr, cut_dir != "conventional")) } else { None },
                                                    &base,
                                                );
                                            }
                                        }

                                        // 4. Climb-milled island perimeter pass(es) (true G02/G03 arcs!)
                                        for ipath in &island_paths {
                                            moves.push(Move { kind: "rapid".into(), z: Some(safe_link_z), ..base.clone() });
                                            moves.push(Move { kind: "rapid".into(), x: Some(ipath.start.0), y: Some(ipath.start.1), ..base.clone() });
                                            moves.push(Move { kind: "rapid".into(), z: Some(crate::cycle_opt::live_z_approach(entry_z_top, z_top, clearance_z, safe_link_z)), ..base.clone() });
                                            moves.push(Move { kind: "linear".into(), z: Some(z_next), feed: Some(plunge_feed), feed_mode: Some("mm_min".into()), ..base.clone() });
                                            emit_contour_path_moves(&mut moves, ipath, z_next, feed, &base);
                                        }

                                        if let Some(ref cb) = cad_boundary {
                                            attach_cad_to_last_cut(
                                                &mut moves,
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

                                        moves.push(Move { kind: "rapid".into(), z: Some(retract_z), ..base.clone() });
                                        deepest_emitted_cut_z = deepest_emitted_cut_z.min(z_next);
                                        z_cur = z_next;
                                    }
                                }
                            }
                        }
                    }
                    "profile_outside" | "profile_inside" | "edge_break" | "slot" => {
                        let tdia = q_or(tool.get("dia"), 10.0);
                        let tr = tdia / 2.0;
                        let plunge_feed = (feed * 4.0).round() / 10.0;
                        let prof_comp_mode = if matches!(op.kind.as_str(), "profile_outside" | "profile_inside") {
                            resolve_mill_comp_mode(op, tool)
                        } else {
                            MillCompMode::Cam
                        };
                        let crc_code = if cut_dir == "conventional" { "G42" } else { "G41" };
                        let (z_top, z_bot, step_down, inside, offset, leave_w) = if op.kind == "edge_break" {
                            let zf = q_or(op.fields.get("z_face"), 0.0);
                            let sz = q_or(op.fields.get("size"), 0.5);
                            // Same cone model the validator checks the tip against: the tip runs
                            // `tip_offset` below the chamfer, the flank meets the wall at `z_face - size`.
                            let tip_r = tool
                                .get("tip_dia")
                                .and_then(EvalVal::as_qty)
                                .map(|q| q.value * 0.5)
                                .unwrap_or_else(|| q_or(tool.get("tip_rad"), 0.2))
                                .max(0.0);
                            let tip_off = q_or(op.fields.get("tip_offset"), 0.5).max(0.0);
                            let half_tan = (q_or(tool.get("angle"), 90.0).clamp(10.0, 170.0) * 0.5).to_radians().tan();
                            let center_off = tip_r + tip_off * half_tan;
                            let ins = op.fields.get("side").and_then(EvalVal::as_str) == Some("inside");
                            (zf, zf - (sz + tip_off), (sz + tip_off).max(0.1), ins, if ins { -center_off } else { center_off }, 0.0)
                        } else {
                            let mut zt = q_or(op.fields.get("z_top"), 0.0);
                            let zb = q_opt(op.fields.get("z_bottom"))
                                .or_else(|| q_opt(op.fields.get("depth")).map(|d| zt - d.abs()))
                                .unwrap_or(-10.0);
                            // Issue #41: When profile-aware face_mill left an uncut outer scrap rim at
                            // `rim_z_top`, raise `profile_outside` roughing `z_top` to `rim_z_top` so the
                            // endmill never rapids or plunges into the unfaced outer rim. Once outer roughing
                            // has cleared the rim down to `zb`, subsequent finish passes stay at faced `zt`.
                            if op.kind == "profile_outside" {
                                if let Some((_rim_bounds, rim_z_top)) = trimmed_face_rim {
                                    if zt < rim_z_top - 1e-4 {
                                        let cn_here = op
                                            .fields
                                            .get("contour")
                                            .and_then(EvalVal::as_str)
                                            .unwrap_or("");
                                        let si_here = op
                                            .fields
                                            .get("_ms_stage_index")
                                            .and_then(EvalVal::as_qty)
                                            .map(|q| q.value.round() as usize);
                                        let already_cleared_rim = !cn_here.is_empty() && {
                                            let has_key = |sk: Option<usize>| -> bool {
                                                outer_profile_cleared
                                                    .get(&(cn_here.to_string(), sk))
                                                    .is_some_and(|hist| {
                                                        hist.iter().any(|&(_, hzt, hzb)| hzt >= rim_z_top - 1e-4 && hzb <= zb + 1e-6)
                                                    })
                                            };
                                            has_key(None)
                                                || si_here.is_some_and(|si| has_key(Some(si)))
                                        };
                                        if !already_cleared_rim {
                                            zt = zt.max(rim_z_top);
                                        }
                                    }
                                }
                            }
                            let sd = q_or(op.fields.get("step_down"), 5.0).max(0.1);
                            let lw = q_or(op.fields.get("leave_wall"), 0.0);
                            let ins = op.kind == "profile_inside";
                            let eff_off = if prof_comp_mode == MillCompMode::Controller {
                                if ins { -lw } else { lw }
                            } else if ins {
                                -(tr + lw)
                            } else {
                                tr + lw
                            };
                            (zt, zb, sd, ins, eff_off, lw)
                        };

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
                        let contour_name = op
                            .fields
                            .get("contour")
                            .or_else(|| {
                                if op.kind == "slot" {
                                    op.fields.get("path").or_else(|| op.fields.get("boundary"))
                                } else {
                                    None
                                }
                            })
                            .and_then(EvalVal::as_str);
                        let (profile_sides_all, profile_sides_mask, profile_sides_label): (bool, [bool; 4], String) =
                            if op.kind == "profile_outside" {
                                match op.fields.get("sides") {
                                    None => (true, [true; 4], "all".into()),
                                    Some(v) if v.as_str().is_some() => match v.as_str().unwrap() {
                                        "all" => (true, [true; 4], "all".into()),
                                        "x_ends" => (false, [false, true, false, true], "x_ends".into()),
                                        "left" => (false, [false, true, false, false], "left".into()),
                                        "right" => (false, [false, false, false, true], "right".into()),
                                        "y_ends" => (false, [true, false, true, false], "y_ends".into()),
                                        "front" => (false, [true, false, false, false], "front".into()),
                                        "rear" => (false, [false, false, true, false], "rear".into()),
                                        other => (true, [true; 4], other.to_string()),
                                    },
                                    Some(EvalVal::List(items)) => {
                                        let mut mask = [false; 4];
                                        let mut names = Vec::new();
                                        for it in items {
                                            if let Some(s) = it.as_str() {
                                                names.push(s);
                                                match s {
                                                    "all" => mask = [true; 4],
                                                    "x_ends" => { mask[1] = true; mask[3] = true; }
                                                    "y_ends" => { mask[0] = true; mask[2] = true; }
                                                    "front" => mask[0] = true,
                                                    "left" => mask[1] = true,
                                                    "rear" => mask[2] = true,
                                                    "right" => mask[3] = true,
                                                    _ => {}
                                                }
                                            }
                                        }
                                        let is_all = mask.iter().all(|&b| b) || mask.iter().all(|&b| !b);
                                        (is_all, mask, names.join(","))
                                    }
                                    Some(_) => (true, [true; 4], "all".into()),
                                }
                            } else {
                                (true, [true; 4], "all".into())
                            };
                        let profile_sides = profile_sides_label.as_str();
                        let prof_rest_prev_dia: Option<f64> = if op.kind == "profile_inside"
                            && op.fields.get("_ms_stage_mode").and_then(EvalVal::as_str) != Some("split")
                        {
                            resolve_explicit_prev_tool_dia(op, prog).or_else(|| {
                                op.fields
                                    .get("from_tool")
                                    .and_then(EvalVal::as_str)
                                    .and_then(|ft| prog.tools.get(ft))
                                    .and_then(|t| q_opt(t.get("dia")))
                            })
                        } else {
                            None
                        };
                        let mut handled_profile_corner_rest = false;
                        if let (Some(prev_dia), Some(cname)) = (prof_rest_prev_dia.filter(|&d| d > tdia + 0.05), contour_name) {
                            if let Some(cont) = prog.contours.get(cname) {
                                let keep = if contour_is_pre_offset(cont) { 0.0 } else { tr + leave_w };
                                let rest_step_over_pct = q_or(op.fields.get("step_over"), 40.0).clamp(10.0, 90.0);
                                let rest_step_over_mm = (tdia * rest_step_over_pct / 100.0).max(0.1);
                                let peel_step = (rest_step_over_mm * 0.70).clamp(0.15, rest_step_over_mm);
                                let isl_contours: Vec<&EvaluatedContour> = pocket_islands
                                    .get(cname)
                                    .map(|names| {
                                        names
                                            .iter()
                                            .filter_map(|inm| prog.contours.get(inm))
                                            .collect()
                                    })
                                    .unwrap_or_default();
                                let isl_keepouts_opt: Vec<Option<IslandKeepout2D>> = isl_contours
                                    .iter()
                                    .map(|ic| build_island_keepout(ic, keep, &op.transform, cut_dir))
                                    .collect();
                                let all_isl_keepouts: Vec<&IslandKeepout2D> = isl_keepouts_opt
                                    .iter()
                                    .filter_map(|k| k.as_ref())
                                    .collect();
                                let to_rest_path = |cp: ContourPath2D| -> crate::rest_stock2d::RestPath2D {
                                    crate::rest_stock2d::RestPath2D {
                                        start: cp.start,
                                        segs: cp
                                            .segs
                                            .into_iter()
                                            .map(|s| match s {
                                                PathSeg2D::Line { to } => crate::rest_stock2d::RestSeg2D::Line { to },
                                                PathSeg2D::Arc { to, center, ccw } => {
                                                    crate::rest_stock2d::RestSeg2D::Arc { to, center, ccw }
                                                }
                                            })
                                            .collect(),
                                    }
                                };
                                let wall0_rest: Vec<crate::rest_stock2d::RestPath2D> =
                                    contour_paths(cont, -keep, &op.transform, true, cut_dir)
                                        .into_iter()
                                        .flat_map(|wp| {
                                            wall_loop_outside_island_refs(&wp, &all_isl_keepouts)
                                                .unwrap_or_else(|| vec![wp])
                                        })
                                        .map(&to_rest_path)
                                        .collect();
                                if !wall0_rest.is_empty() {
                                    let oracle_check = crate::rest_stock2d::RestCavityOracle {
                                        boundary: cont,
                                        islands: &isl_contours,
                                        transform: &op.transform,
                                        keep,
                                    };
                                    let mut wall_layers: Vec<Vec<crate::rest_stock2d::RestPath2D>> = vec![wall0_rest];
                                    for k in 1..=20usize {
                                        let inset_k = keep + (k as f64) * peel_step;
                                        let layer_k: Vec<crate::rest_stock2d::RestPath2D> =
                                            contour_paths(cont, -inset_k, &op.transform, true, cut_dir)
                                                .into_iter()
                                                .flat_map(|wp| {
                                                    wall_loop_outside_island_refs(&wp, &all_isl_keepouts)
                                                        .unwrap_or_else(|| vec![wp])
                                                })
                                                .map(&to_rest_path)
                                                .filter(|rp| oracle_check.path_stays_at_inset(rp, inset_k))
                                                .collect();
                                        if layer_k.is_empty() {
                                            break;
                                        }
                                        wall_layers.push(layer_k);
                                    }
                                    let synthetic_prev = build_synthetic_prev_tool_stock(
                                        cont,
                                        &isl_contours,
                                        &op.transform,
                                        prev_dia,
                                        leave_w,
                                        z_top,
                                        z_bot,
                                        cut_dir,
                                    );
                                    let sig = crate::rest_stock2d::transform_signature(&op.transform);
                                    let matching_prior = rest_stock
                                        .infer_from_tool(cname, tdia, sig)
                                        .is_some_and(|p| {
                                            (p.tool_dia - prev_dia).abs() <= 0.25
                                                && p.leave_wall <= leave_w + 0.05
                                        });
                                    let rest_safe_link_z = if setup_has_clamps {
                                        retract_z
                                    } else {
                                        (z_top + clearance_z).max(clearance_z).min(retract_z)
                                    };
                                    let cad_boundary = contour_to_cad_json(cont, &op.transform);
                                    let cad_islands: Vec<serde_json::Value> = isl_contours
                                        .iter()
                                        .filter_map(|ic| contour_to_cad_json(ic, &op.transform))
                                        .collect();
                                    let candidates = crate::rest_stock2d::RestCandidateLayers {
                                        wall_layers,
                                        island_layers: Vec::new(),
                                    };
                                    let params = crate::rest_stock2d::RestPlanParams {
                                        tool_r: tr,
                                        leave_wall: leave_w,
                                        step_over_mm: rest_step_over_mm,
                                        z_top,
                                        target_bot: z_bot,
                                        step_down,
                                        retract_z,
                                        safe_link_z: rest_safe_link_z,
                                        clearance_z,
                                        feed,
                                        plunge_feed,
                                        climb: cut_dir != "conventional",
                                        oracle: crate::rest_stock2d::RestCavityOracle {
                                            boundary: cont,
                                            islands: &isl_contours,
                                            transform: &op.transform,
                                            keep,
                                        },
                                        base_move: base.clone(),
                                        cad_event_template: cad_boundary,
                                        cad_islands,
                                        leave_floor: 0.0,
                                        synthetic_prev: Some(synthetic_prev),
                                        prefer_synthetic_prev: !matching_prior,
                                    };
                                    crate::rest_stock2d::plan_and_emit_rest_pocket(
                                        &rest_stock,
                                        &candidates,
                                        &params,
                                        &mut moves,
                                    );
                                    handled_profile_corner_rest = true;
                                }
                            }
                        }
                        if handled_profile_corner_rest {
                            // Corner-only rest-machining already emitted targeted corner arcs!
                        } else {
                        let is_non_jaw_sides = op.kind == "profile_outside"
                            && !profile_sides_all
                            && !profile_sides_mask[0]
                            && !profile_sides_mask[2]
                            && (profile_sides_mask[1] || profile_sides_mask[3]);
                        let mut slot_cad_boundary: Option<serde_json::Value> = None;
                        let (mut passes, line_flat_info): (Vec<(ContourPath2D, bool)>, Option<(f64, f64, f64)>) = match op.fields.get("path") {
                            Some(EvalVal::LinePath { start, end }) => {
                                let p1 = op.transform.apply_xy(start.0, start.1);
                                let p2 = op.transform.apply_xy(end.0, end.1);
                                if op.kind == "slot" && !is_cyl_stock {
                                    let slot_w = q_opt(op.fields.get("width")).unwrap_or(tdia).max(tdia);
                                    slot_cad_boundary = Some(obround_capsule_cad_json(p1, p2, slot_w));
                                }
                                let flat_meta = if (p1.1 - p2.1).abs() < 1e-3 {
                                    Some((p1.0.min(p2.0), p1.0.max(p2.0), p1.1))
                                } else {
                                    None
                                };
                                let (a, b) = if op.transform.is_reflected() { (p2, p1) } else { (p1, p2) };
                                (
                                    vec![(
                                        ContourPath2D {
                                            start: a,
                                            segs: vec![PathSeg2D::Line { to: b }],
                                        },
                                        true,
                                    )],
                                    flat_meta,
                                )
                            }
                            _ => {
                                let cont = contour_name.and_then(|n| prog.contours.get(n));
                                let mut rings: Vec<(ContourPath2D, bool)> = Vec::new();
                                if let Some(c) = cont {
                                    if op.kind == "slot" {
                                        if !is_cyl_stock {
                                            slot_cad_boundary = contour_to_cad_json(c, &op.transform);
                                        }
                                        let slot_inset = if contour_is_pre_offset(c) { 0.0 } else { tr + leave_w };
                                        if let Some((p1, p2, r_half)) = slot_contour_geom(c) {
                                            if slot_inset <= r_half + 1e-6 {
                                                if (r_half - slot_inset).abs() < 1e-3 {
                                                    let a = op.transform.apply_xy(p1.0, p1.1);
                                                    let b = op.transform.apply_xy(p2.0, p2.1);
                                                    let (a, b) = if op.transform.is_reflected() { (b, a) } else { (a, b) };
                                                    rings.push((
                                                        ContourPath2D {
                                                            start: a,
                                                            segs: vec![PathSeg2D::Line { to: b }],
                                                        },
                                                        true,
                                                    ));
                                                } else {
                                                    for r in contour_paths(c, -slot_inset, &op.transform, true, cut_dir) {
                                                        rings.push((r, true));
                                                    }
                                                }
                                            }
                                        } else if pocket_local_bounds(c, slot_inset).is_some() {
                                            for r in contour_paths(c, -slot_inset, &op.transform, true, cut_dir) {
                                                rings.push((r, true));
                                            }
                                        }
                                    } else if op.kind == "profile_outside" && !profile_sides_all {
                                        let poly = contour_polyline(c, 0.0, &op.transform, false, cut_dir);
                                        if !poly.is_empty() {
                                            let mut min_x = f64::INFINITY;
                                            let mut max_x = f64::NEG_INFINITY;
                                            let mut min_y = f64::INFINITY;
                                            let mut max_y = f64::NEG_INFINITY;
                                            for &(px, py) in &poly {
                                                min_x = min_x.min(px);
                                                max_x = max_x.max(px);
                                                min_y = min_y.min(py);
                                                max_y = max_y.max(py);
                                            }
                                            let stock_min_x = -sx * 0.5;
                                            let stock_max_x = sx * 0.5;
                                            let stock_min_y = -sy * 0.5;
                                            let stock_max_y = sy * 0.5;
                                            let y_lo = min_y.min(stock_min_y) - tr - 3.0;
                                            let y_hi = max_y.max(stock_max_y) + tr + 3.0;
                                            let x_lo = min_x.min(stock_min_x) - tr - 3.0;
                                            let x_hi = max_x.max(stock_max_x) + tr + 3.0;
                                            let step_r = op
                                                .fields
                                                .get("step_over")
                                                .and_then(EvalVal::as_qty)
                                                .map(|q| {
                                                    if q.dimension == Dimension::Percent {
                                                        (tdia * (q.value / 100.0)).max(0.25)
                                                    } else {
                                                        q.value.max(0.25)
                                                    }
                                                })
                                                .unwrap_or_else(|| (tdia * 0.65).max(1.0));
                                            let trigger_over = if op.fields.contains_key("step_over") {
                                                step_r * 1.10
                                            } else {
                                                tdia * 0.75
                                            };
                                            let fin_off = if contour_is_pre_offset(c) { 0.0 } else { offset };
                                            let cam_fin_off = if contour_is_pre_offset(c) { 0.0 } else { tr + leave_w };
                                            let flip_dir = (cut_dir == "conventional") ^ op.transform.is_reflected();

                                            // Check for rounded-rectangle corner_rad (from op override or rect contour)
                                            let rect_cr_opt = c.items.iter().find_map(|it| {
                                                if it.kind == "rect" {
                                                    let (cx, cy) = tuple_xy(it.fields.get("center")).unwrap_or((0.0, 0.0));
                                                    let (w, h) = tuple_xy(it.fields.get("size")).unwrap_or((40.0, 40.0));
                                                    let cr_raw = q_opt(op.fields.get("corner_rad"))
                                                        .unwrap_or_else(|| q_or(it.fields.get("corner_rad"), 0.0));
                                                    if cr_raw > 0.01 {
                                                        Some((cx, cy, w, h, cr_raw))
                                                    } else {
                                                        None
                                                    }
                                                } else {
                                                    None
                                                }
                                            });

                                            if let Some((cx, cy, w, h, cr_raw)) = rect_cr_opt {
                                                // Issue #40 Limitation #2: Rounded-rectangle partial-sides profiling!
                                                // Partition selected sides (CW cycle: 0=front, 1=left, 2=rear, 3=right)
                                                // into maximal contiguous CW runs so adjacent sides sweep seamlessly
                                                // around shared corner arcs with ZERO double-cutting or 90° steps.
                                                let hx0 = w * 0.5;
                                                let hy0 = h * 0.5;
                                                let cr0 = cr_raw.clamp(0.01, hx0.min(hy0) - 1e-3);
                                                let mask = profile_sides_mask;
                                                let mut runs: Vec<Vec<usize>> = Vec::new();
                                                // Find a start index where prev is false and cur is true
                                                for start_i in 0..4 {
                                                    let prev_i = (start_i + 3) % 4;
                                                    if mask[start_i] && !mask[prev_i] {
                                                        let mut run = Vec::new();
                                                        let mut cur = start_i;
                                                        while mask[cur] && run.len() < 4 {
                                                            run.push(cur);
                                                            cur = (cur + 1) % 4;
                                                        }
                                                        runs.push(run);
                                                    }
                                                }
                                                // Map world stock bounds into contour-local frame (exact for axis-aligned transforms)
                                                let (w_cx, w_cy) = op.transform.apply_xy(cx, cy);
                                                let loc_stock_x0 = cx - (w_cx - stock_min_x).max(hx0);
                                                let loc_stock_x1 = cx + (stock_max_x - w_cx).max(hx0);
                                                let loc_stock_y0 = cy - (w_cy - stock_min_y).max(hy0);
                                                let loc_stock_y1 = cy + (stock_max_y - w_cy).max(hy0);
                                                let loc_x_lo = (cx - hx0).min(loc_stock_x0) - tr - 3.0;
                                                let loc_x_hi = (cx + hx0).max(loc_stock_x1) + tr + 3.0;
                                                let loc_y_lo = (cy - hy0).min(loc_stock_y0) - tr - 3.0;
                                                let loc_y_hi = (cy + hy0).max(loc_stock_y1) + tr + 3.0;

                                                let build_rounded_run = |run: &[usize], off: f64, add_open_air_ext: bool| -> ContourPath2D {
                                                    let hx = hx0 + off;
                                                    let hy = hy0 + off;
                                                    let c_sw = (cx - hx0 + cr0, cy - hy0 + cr0);
                                                    let c_nw = (cx - hx0 + cr0, cy + hy0 - cr0);
                                                    let c_ne = (cx + hx0 - cr0, cy + hy0 - cr0);
                                                    let c_se = (cx + hx0 - cr0, cy - hy0 + cr0);

                                                    let sw_bot = (c_sw.0, cy - hy);
                                                    let sw_left = (cx - hx, c_sw.1);
                                                    let nw_left = (cx - hx, c_nw.1);
                                                    let nw_top = (c_nw.0, cy + hy);
                                                    let ne_top = (c_ne.0, cy + hy);
                                                    let ne_right = (cx + hx, c_ne.1);
                                                    let se_right = (cx + hx, c_se.1);
                                                    let se_bot = (c_se.0, cy - hy);

                                                    let ext_x_lo = loc_x_lo.min(cx - hx - 2.0);
                                                    let ext_x_hi = loc_x_hi.max(cx + hx + 2.0);
                                                    let ext_y_lo = loc_y_lo.min(cy - hy - 2.0);
                                                    let ext_y_hi = loc_y_hi.max(cy + hy + 2.0);

                                                    // Entry point + first corner arc for side `s`:
                                                    // 0=front (entry SE), 1=left (entry SW), 2=rear (entry NW), 3=right (entry NE)
                                                    let entry_ext_pt = |s: usize| -> (f64, f64) {
                                                        match s {
                                                            0 => (ext_x_hi, c_se.1),
                                                            1 => (c_sw.0, ext_y_lo),
                                                            2 => (ext_x_lo, c_nw.1),
                                                            _ => (c_ne.0, ext_y_hi),
                                                        }
                                                    };
                                                    let entry_arc_start = |s: usize| -> (f64, f64) {
                                                        match s {
                                                            0 => se_right,
                                                            1 => sw_bot,
                                                            2 => nw_left,
                                                            _ => ne_top,
                                                        }
                                                    };
                                                    let entry_arc = |s: usize| -> PathSeg2D {
                                                        match s {
                                                            0 => PathSeg2D::Arc { to: se_bot, center: c_se, ccw: false },
                                                            1 => PathSeg2D::Arc { to: sw_left, center: c_sw, ccw: false },
                                                            2 => PathSeg2D::Arc { to: nw_top, center: c_nw, ccw: false },
                                                            _ => PathSeg2D::Arc { to: ne_right, center: c_ne, ccw: false },
                                                        }
                                                    };
                                                    let wall_end = |s: usize| -> (f64, f64) {
                                                        match s {
                                                            0 => sw_bot,
                                                            1 => nw_left,
                                                            2 => ne_top,
                                                            _ => se_right,
                                                        }
                                                    };
                                                    let exit_arc = |s: usize| -> PathSeg2D {
                                                        match s {
                                                            0 => PathSeg2D::Arc { to: sw_left, center: c_sw, ccw: false },
                                                            1 => PathSeg2D::Arc { to: nw_top, center: c_nw, ccw: false },
                                                            2 => PathSeg2D::Arc { to: ne_right, center: c_ne, ccw: false },
                                                            _ => PathSeg2D::Arc { to: se_bot, center: c_se, ccw: false },
                                                        }
                                                    };
                                                    let exit_ext_pt = |s: usize| -> (f64, f64) {
                                                        match s {
                                                            0 => (ext_x_lo, c_sw.1),
                                                            1 => (c_nw.0, ext_y_hi),
                                                            2 => (ext_x_hi, c_ne.1),
                                                            _ => (c_se.0, ext_y_lo),
                                                        }
                                                    };

                                                    let first = run[0];
                                                    let last = *run.last().unwrap();
                                                    let mut segs: Vec<PathSeg2D> = Vec::new();
                                                    let start = if add_open_air_ext {
                                                        let ep = entry_ext_pt(first);
                                                        let sp = entry_arc_start(first);
                                                        if (sp.0 - ep.0).hypot(sp.1 - ep.1) > 1e-4 {
                                                            segs.push(PathSeg2D::Line { to: sp });
                                                        }
                                                        ep
                                                    } else {
                                                        entry_arc_start(first)
                                                    };

                                                    for &s in run {
                                                        segs.push(entry_arc(s));
                                                        let from_w = match entry_arc(s) {
                                                            PathSeg2D::Arc { to, .. } => to,
                                                            PathSeg2D::Line { to } => to,
                                                        };
                                                        let to_w = wall_end(s);
                                                        if (to_w.0 - from_w.0).hypot(to_w.1 - from_w.1) > 1e-4 {
                                                            segs.push(PathSeg2D::Line { to: to_w });
                                                        }
                                                    }
                                                    segs.push(exit_arc(last));
                                                    if add_open_air_ext {
                                                        let from_e = match exit_arc(last) {
                                                            PathSeg2D::Arc { to, .. } => to,
                                                            PathSeg2D::Line { to } => to,
                                                        };
                                                        let xp = exit_ext_pt(last);
                                                        if (xp.0 - from_e.0).hypot(xp.1 - from_e.1) > 1e-4 {
                                                            segs.push(PathSeg2D::Line { to: xp });
                                                        }
                                                    }

                                                    // Transform CW local path to world space and honor cut_dir / reflection
                                                    let reflected = op.transform.is_reflected();
                                                    let t_start = op.transform.apply_xy(start.0, start.1);
                                                    let t_segs = segs
                                                        .into_iter()
                                                        .map(|seg| match seg {
                                                            PathSeg2D::Line { to } => PathSeg2D::Line {
                                                                to: op.transform.apply_xy(to.0, to.1),
                                                            },
                                                            PathSeg2D::Arc { to, center, ccw } => PathSeg2D::Arc {
                                                                to: op.transform.apply_xy(to.0, to.1),
                                                                center: op.transform.apply_xy(center.0, center.1),
                                                                ccw: if reflected { !ccw } else { ccw },
                                                            },
                                                        })
                                                        .collect();
                                                    let world_path = ContourPath2D {
                                                        start: t_start,
                                                        segs: t_segs,
                                                    };
                                                    if flip_dir {
                                                        world_path.reversed()
                                                    } else {
                                                        world_path
                                                    }
                                                };

                                                for run in &runs {
                                                    let mut over = 0.0f64;
                                                    for &s in run {
                                                        let side_over = match s {
                                                            0 => (min_y - leave_w) - stock_min_y,
                                                            1 => (min_x - leave_w) - stock_min_x,
                                                            2 => stock_max_y - (max_y + leave_w),
                                                            _ => stock_max_x - (max_x + leave_w),
                                                        };
                                                        over = over.max(side_over);
                                                    }
                                                    // Also include corner protrusion so square raw stock corners peel smoothly
                                                    let dx_c = ((stock_max_x - w_cx) - (hx0 - cr0))
                                                        .max((w_cx - stock_min_x) - (hx0 - cr0))
                                                        .max(0.0);
                                                    let dy_c = ((stock_max_y - w_cy) - (hy0 - cr0))
                                                        .max((w_cy - stock_min_y) - (hy0 - cr0))
                                                        .max(0.0);
                                                    let corner_over = (dx_c.hypot(dy_c) - (cr0 + leave_w)).max(0.0);
                                                    over = over.max(corner_over);

                                                    if !contour_is_pre_offset(c) && over > trigger_over {
                                                        let mut offs = Vec::new();
                                                        let mut off = cam_fin_off + step_r;
                                                        while off < cam_fin_off + over && offs.len() < 200 {
                                                            offs.push(off);
                                                            off += step_r;
                                                        }
                                                        offs.reverse();
                                                        for roff in offs {
                                                            rings.push((build_rounded_run(run, roff, true), false));
                                                        }
                                                    }
                                                    let fin_ext = prof_comp_mode != MillCompMode::Controller;
                                                    rings.push((build_rounded_run(run, fin_off, fin_ext), true));
                                                }
                                            } else {
                                                let make_seg = |a: (f64, f64), b: (f64, f64)| -> ContourPath2D {
                                                    let (s, e) = if flip_dir { (b, a) } else { (a, b) };
                                                    ContourPath2D {
                                                        start: s,
                                                        segs: vec![PathSeg2D::Line { to: e }],
                                                    }
                                                };
                                                let mut selected_sides: Vec<&str> = Vec::new();
                                                if profile_sides_mask[1] { selected_sides.push("left"); }
                                                if profile_sides_mask[3] { selected_sides.push("right"); }
                                                if profile_sides_mask[0] { selected_sides.push("front"); }
                                                if profile_sides_mask[2] { selected_sides.push("rear"); }
                                                let explicit_rad_stock = q_opt(op.fields.get("radial_stock")).filter(|&v| v >= 0.0);
                                                for side in selected_sides {
                                                    let raw_over = match side {
                                                        "left" => (min_x - leave_w) - stock_min_x,
                                                        "right" => stock_max_x - (max_x + leave_w),
                                                        "front" => (min_y - leave_w) - stock_min_y,
                                                        "rear" => stock_max_y - (max_y + leave_w),
                                                        _ => 0.0,
                                                    };
                                                    // Issue #46 Item #2: Honor explicit `radial_stock` (and avoid bogus air pre-passes!)
                                                    let over = explicit_rad_stock
                                                        .map_or(raw_over, |rs| raw_over.min(rs));
                                                    if !contour_is_pre_offset(c) && over > trigger_over {
                                                        let mut offs = Vec::new();
                                                        let mut off = cam_fin_off + step_r;
                                                        while off < cam_fin_off + over && offs.len() < 200 {
                                                            offs.push(off);
                                                            off += step_r;
                                                        }
                                                        offs.reverse();
                                                        for roff in offs {
                                                            let path = match side {
                                                                "left" => make_seg((min_x - roff, y_lo), (min_x - roff, y_hi)),
                                                                "right" => make_seg((max_x + roff, y_hi), (max_x + roff, y_lo)),
                                                                "rear" => make_seg((x_lo, max_y + roff), (x_hi, max_y + roff)),
                                                                "front" => make_seg((x_hi, min_y - roff), (x_lo, min_y - roff)),
                                                                _ => continue,
                                                            };
                                                            rings.push((path, false));
                                                        }
                                                    }
                                                    let fin_path = match side {
                                                        "left" => make_seg((min_x - fin_off, y_lo), (min_x - fin_off, y_hi)),
                                                        "right" => make_seg((max_x + fin_off, y_hi), (max_x + fin_off, y_lo)),
                                                        "rear" => make_seg((x_lo, max_y + fin_off), (x_hi, max_y + fin_off)),
                                                        "front" => make_seg((x_hi, min_y - fin_off), (x_lo, min_y - fin_off)),
                                                        _ => continue,
                                                    };
                                                    rings.push((fin_path, true));
                                                }
                                            }
                                        }
                                    } else {
                                        let eff_offset = if contour_is_pre_offset(c) { 0.0 } else { offset };
                                        // For outer profile roughing on oversized stock (walls + raw corners),
                                        // add radial step-in passes from the current remaining stock inward
                                        // (strictly monotonic per stage: never jumping back outside a wall
                                        // allowance already cleared in this stage or globally, and never
                                        // letting Stage 1A's split roughing suppress Stage 1B's radial roughing!).
                                        if op.kind == "profile_outside"
                                            && !contour_is_pre_offset(c)
                                            && !contour_name.is_some_and(|n| island_parent.contains_key(n))
                                        {
                                            let cname_str = contour_name.unwrap_or("");
                                            let ms_stage_mode = op
                                                .fields
                                                .get("_ms_stage_mode")
                                                .and_then(EvalVal::as_str);
                                            let ms_stage_idx = op
                                                .fields
                                                .get("_ms_stage_index")
                                                .and_then(EvalVal::as_qty)
                                                .map(|q| q.value.round() as usize);
                                            let ms_emit_cad_here = op
                                                .fields
                                                .get("_ms_emit_cad")
                                                .and_then(EvalVal::as_bool)
                                                .unwrap_or(true);
                                            let op_step_over_mm = op
                                                .fields
                                                .get("step_over")
                                                .and_then(EvalVal::as_qty)
                                                .map(|q| {
                                                    if q.dimension == Dimension::Percent {
                                                        (tdia * (q.value / 100.0)).max(0.25)
                                                    } else {
                                                        q.value.max(0.25)
                                                    }
                                                });
                                            let is_stage_filtered = op.fields.contains_key("stages")
                                                || op.fields.contains_key("skip_stages")
                                                || op.fields.contains_key("_step_stages")
                                                || op.fields.contains_key("_step_skip_stages");
                                            let prev_cleared_lw = if !cname_str.is_empty() {
                                                // A prior allowance `cand_lw` only covers this op's Z-span
                                                // `[z_bot, z_top]` if the union of recorded `(zt, zb)` bands
                                                // with `lw <= cand_lw` spans the ENTIRE `[z_bot, z_top]` interval!
                                                let min_covering_lw = |hist: &[(f64, f64, f64)]| -> Option<f64> {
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
                                                        let target_lo = z_bot.min(z_top);
                                                        let target_hi = z_top.max(z_bot);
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
                                                };
                                                let mut combined: Vec<(f64, f64, f64)> = Vec::new();
                                                if let Some(h) = outer_profile_cleared.get(&(cname_str.to_string(), None)) {
                                                    combined.extend_from_slice(h);
                                                }
                                                if let Some(si) = ms_stage_idx {
                                                    if let Some(h) = outer_profile_cleared.get(&(cname_str.to_string(), Some(si))) {
                                                        combined.extend_from_slice(h);
                                                    }
                                                }
                                                min_covering_lw(&combined)
                                            } else {
                                                None
                                            };
                                            let explicit_radial_stock = q_opt(op.fields.get("radial_stock")).filter(|&v| v >= 0.0);
                                            let eff_prev_cleared_lw = match (explicit_radial_stock, prev_cleared_lw) {
                                                (Some(rs), Some(plw)) => Some(plw.min(leave_w + rs)),
                                                (Some(rs), None) => Some(leave_w + rs),
                                                (None, plw) => plw,
                                            };
                                            let extra_paths = outer_stock_rough_passes(
                                                c,
                                                sx,
                                                sy,
                                                is_cyl_stock,
                                                visual_margin_mm,
                                                tr,
                                                leave_w,
                                                eff_prev_cleared_lw,
                                                op_step_over_mm,
                                                &op.transform,
                                                cut_dir,
                                                &prog.material,
                                                tool,
                                            );
                                            for r in extra_paths {
                                                rings.push((r, false));
                                            }
                                            if !cname_str.is_empty() {
                                                let rec = (leave_w, z_top, z_bot);
                                                if let Some(si) = ms_stage_idx {
                                                    outer_profile_cleared
                                                        .entry((cname_str.to_string(), Some(si)))
                                                        .or_default()
                                                        .push(rec);
                                                    if ms_stage_mode == Some("split")
                                                        && ms_emit_cad_here
                                                        && !is_stage_filtered
                                                    {
                                                        outer_profile_cleared
                                                            .entry((cname_str.to_string(), None))
                                                            .or_default()
                                                            .push(rec);
                                                    }
                                                } else {
                                                    outer_profile_cleared
                                                        .entry((cname_str.to_string(), None))
                                                        .or_default()
                                                        .push(rec);
                                                }
                                            }
                                        }
                                        for r in contour_paths(c, eff_offset, &op.transform, inside, cut_dir) {
                                            rings.push((r, true));
                                        }
                                    }
                                }
                                (rings, None)
                            }
                        };

                        let ms_emit_cad = op
                            .fields
                            .get("_ms_emit_cad")
                            .and_then(EvalVal::as_bool)
                            .unwrap_or(true);
                        // Issue #45 #4: Preserve full closed interior contour polygon BEFORE stage
                        // splitting so open split `profile_inside` segments still know their real
                        // 2D interior width/centerline for open-air interior plunge & arc lead-in.
                        let full_inside_outline: Option<Vec<(f64, f64)>> = if inside {
                            passes.first().map(|(r, _)| r.outline())
                        } else {
                            None
                        };
                        let mut stage_pocket_zones_here: Vec<StagePocketClearedZone> = Vec::new();
                        let mut split_stage_ctx: Option<(crate::workholding_stages::WorkholdingStage, f64)> = None;
                        let mut split_blend_overlap_mm: f64 = 0.0;
                        let mut split_inside_pass_metas: Vec<Option<SplitInsidePassMeta>> = Vec::new();
                        let mut split_profile_clusters: Option<Vec<Vec<(ContourPath2D, bool)>>> = None;
                        if op.fields.get("_ms_stage_mode").and_then(EvalVal::as_str) == Some("split") {
                            if let (Some(s_idx), Some(cfg)) = (
                                op.fields.get("_ms_stage_index").and_then(EvalVal::as_qty).map(|q| q.value.round() as usize),
                                crate::workholding_stages::extract_stage_config_for_setup(setup),
                            ) {
                                split_blend_overlap_mm = cfg.blend_overlap_mm;
                                let is_controller_mode = prof_comp_mode == MillCompMode::Controller;
                                if inside && op.kind == "profile_inside" {
                                    if let Some(cn) = contour_name {
                                        let xsig = crate::workholding_stages::contour_transform_sig(&op.transform);
                                        for st_prev in 0..=s_idx {
                                            if let Some(zs) = stage_pocket_cleared_segs.get(&(cn.to_string(), xsig, st_prev)) {
                                                // H3: Only pockets that actually cut down to at least `z_bot`
                                                // may certify interior open-air plunge & wall backing!
                                                stage_pocket_zones_here.extend(
                                                    zs.iter().filter(|z| z.covers_z(z_bot)).cloned(),
                                                );
                                            }
                                        }
                                    }
                                }
                                let min_stage = op
                                    .fields
                                    .get("_ms_min_stage")
                                    .and_then(EvalVal::as_qty)
                                    .map(|q| q.value.round() as usize)
                                    .unwrap_or(0);
                                let face_plans = crate::workholding_stages::face_mill_plans_for_setup(
                                    prog, setup, &cfg,
                                );
                                let milled_owned = if op.kind == "edge_break" {
                                    if let Some(cn) = contour_name {
                                        let xsig = crate::workholding_stages::contour_transform_sig(&op.transform);
                                        crate::workholding_stages::contour_milled_plans_for_setup(
                                            prog, setup, &cfg, cn, xsig, &face_plans,
                                        )
                                    } else {
                                        Vec::new()
                                    }
                                } else {
                                    Vec::new()
                                };
                                let milled_refs: Vec<&crate::workholding_stages::ContourMilledStagePlan> =
                                    milled_owned.iter().collect();
                                let eb_off = if op.kind == "edge_break" {
                                    let pre_off = contour_name
                                        .and_then(|n| prog.contours.get(n))
                                        .is_some_and(contour_is_pre_offset);
                                    if pre_off { 0.0 } else { offset }
                                } else {
                                    0.0
                                };
                                let mut clipped = Vec::new();
                                let req_lead_arc_r = if matches!(op.kind.as_str(), "profile_outside" | "profile_inside") {
                                    parse_lead_arc_rad(op.fields.get("lead_in"))
                                } else {
                                    None
                                };
                                for (ring_idx, (ring, is_fin)) in passes.into_iter().enumerate() {
                                    if inside && op.kind == "profile_inside" {
                                        // H1 + H2 + H3: Plan split `profile_inside` bins directly against:
                                        // (a) Stage `0..s_idx` ACTUAL finished wall coverage (post pocket-clip &
                                        //     post arc-trimming!),
                                        // (b) Stage `s_idx` clamp clearance (accounting for Controller nominal wall
                                        //     offset `+ tr` along inward normal!) + top-face readiness, and
                                        // (c) Cumulative Stage `0..=s_idx` depth-certified pocket wall backing.
                                        // Any wall shortened in Stage 1A is automatically inherited by Stage 1B
                                        // plus `blend_overlap_mm`, guaranteeing 100% continuous wall coverage!
                                        let cn_key = contour_name.unwrap_or("").to_string();
                                        let xsig = crate::workholding_stages::contour_transform_sig(&op.transform);
                                        let cov_key = (
                                            cn_key,
                                            xsig,
                                            (leave_w * 1000.0).round() as i64,
                                            (z_top * 1000.0).round() as i64,
                                            (z_bot * 1000.0).round() as i64,
                                            ring_idx,
                                        );
                                        let planned = plan_split_profile_inside_for_stage(
                                            &cfg,
                                            s_idx,
                                            min_stage,
                                            &ring,
                                            tool,
                                            tr,
                                            crc_code,
                                            is_controller_mode,
                                            z_top,
                                            z_bot,
                                            &face_plans,
                                            &stage_pocket_zones_here,
                                            split_inside_wall_covered.get(&cov_key).map(Vec::as_slice),
                                            req_lead_arc_r,
                                            &cov_key,
                                        );
                                        for (sub_p_clipped, is_full_closed, meta) in planned {
                                            // H3: Guard `open_crc_ok` cleanly for split `profile_inside`
                                            // (only finish passes `leave_w <= 0.05` or Controller mode use CRC/arc;
                                            // interior plunge & full clamp-segment checks run inside
                                            // `emit_crc_contour_pass_with_outline`).
                                            let open_crc_ok = !is_full_closed
                                                && is_fin
                                                && (leave_w <= 0.05 || is_controller_mode);
                                            clipped.push((sub_p_clipped, is_fin && (is_full_closed || open_crc_ok)));
                                            split_inside_pass_metas.push(Some(meta));
                                        }
                                        continue;
                                    }
                                    let prefer_whole = is_fin && (op.kind == "edge_break" || leave_w <= 1e-6);
                                    let cplan = crate::workholding_stages::plan_contour_stages_with_milled(
                                        &cfg,
                                        &ring,
                                        tool,
                                        z_top,
                                        z_bot,
                                        min_stage,
                                        prefer_whole,
                                        &face_plans,
                                        eb_off,
                                        &milled_refs,
                                    );
                                    if let Some(spaths) = cplan.stage_paths.get(s_idx) {
                                        let wants_crc_or_arc = prof_comp_mode != MillCompMode::Cam
                                            || req_lead_arc_r.is_some();
                                        let stg_opt = cfg.stages.get(s_idx);
                                        for (sub_p_raw, is_full_closed) in spaths {
                                            let sub_p = sub_p_raw;
                                            let open_crc_ok = if !*is_full_closed && is_fin && wants_crc_or_arc && leave_w <= 0.05 {
                                                if let Some(stg) = stg_opt {
                                                    let lead_chk = req_lead_arc_r
                                                        .unwrap_or(2.0)
                                                        .max(2.0);
                                                    let start_ok = path_start_tangent(sub_p).is_some_and(|t| {
                                                        let n = if crc_code == "G42" { (t.1, -t.0) } else { (-t.1, t.0) };
                                                        let lead_pt = (sub_p.start.0 + n.0 * lead_chk, sub_p.start.1 + n.1 * lead_chk);
                                                        crate::workholding_stages::segment_clear_of_stage(
                                                            lead_pt.0, lead_pt.1, sub_p.start.0, sub_p.start.1,
                                                            stg, tool, z_bot, cfg.clamp_clearance_mm,
                                                        )
                                                    });
                                                    let end_ok = path_end_pt_and_tangent(sub_p).is_some_and(|(ep, t)| {
                                                        let n = if crc_code == "G42" { (t.1, -t.0) } else { (-t.1, t.0) };
                                                        let lead_pt = (ep.0 + n.0 * lead_chk, ep.1 + n.1 * lead_chk);
                                                        crate::workholding_stages::segment_clear_of_stage(
                                                            ep.0, ep.1, lead_pt.0, lead_pt.1,
                                                            stg, tool, z_bot, cfg.clamp_clearance_mm,
                                                        )
                                                    });
                                                    start_ok && end_ok
                                                } else {
                                                    false
                                                }
                                            } else {
                                                false
                                            };
                                            clipped.push((sub_p_raw.clone(), is_fin && (*is_full_closed || open_crc_ok)));
                                        }
                                    }
                                }
                                if let Some(st) = cfg.stages.get(s_idx) {
                                    split_stage_ctx = Some((st.clone(), cfg.clamp_clearance_mm));
                                }
                                if op.kind == "profile_outside" && !clipped.is_empty() {
                                    let clusters = cluster_split_contour_passes(clipped, tdia);
                                    passes = clusters.iter().flat_map(|c| c.iter().cloned()).collect();
                                    split_profile_clusters = Some(clusters);
                                } else {
                                    passes = clipped;
                                }
                            }
                        }

                        if !passes.is_empty() {
                            let op_moves_start = moves.len();
                            let slot_entry = if op.kind == "slot" {
                                parse_entry_strategy(op, tdia)
                            } else {
                                EntryStrategy::Plunge
                            };
                            let lead_arc_r = if matches!(op.kind.as_str(), "profile_outside" | "profile_inside") {
                                parse_lead_arc_rad(op.fields.get("lead_in"))
                            } else {
                                None
                            };
                            let safe_link_z = if setup_has_clamps {
                                retract_z
                            } else {
                                (z_top + clearance_z).max(clearance_z).min(retract_z)
                            };
                            let lead_d = if prof_comp_mode == MillCompMode::Controller {
                                q_opt(op.fields.get("lead_in")).unwrap_or(tr + 2.0).max(tr + 1.5)
                            } else {
                                q_opt(op.fields.get("lead_in")).unwrap_or(2.0).max(1.5)
                            };
                            let lead_out_d = if prof_comp_mode == MillCompMode::Controller {
                                q_opt(op.fields.get("lead_out")).unwrap_or(lead_d).max(tr + 1.5)
                            } else {
                                q_opt(op.fields.get("lead_out")).unwrap_or(lead_d).max(1.5)
                            };

                            let build_cad_event = |z_level: f64| -> Option<serde_json::Value> {
                                if !ms_emit_cad {
                                    return None;
                                }
                                if op.kind == "edge_break" {
                                    if z_level <= z_bot + 1e-6 {
                                        let c = contour_name.and_then(|n| prog.contours.get(n))?;
                                        let cj = contour_to_cad_json(c, &op.transform)?;
                                        let sz = q_or(op.fields.get("size"), 0.5);
                                        let side_str = if inside { "inside" } else { "outside" };
                                        return Some(json!({
                                            "kind": "edge_break",
                                            "contour": cj,
                                            "side": side_str,
                                            "z_face": r2(z_top),
                                            "size": r2(sz),
                                        }));
                                    }
                                    return None;
                                }
                                if op.kind == "slot" && !is_cyl_stock {
                                    let cj = slot_cad_boundary.as_ref()?;
                                    return Some(json!({
                                        "kind": "pocket",
                                        "boundary": cj,
                                        "islands": [],
                                        "z_top": r2(z_top),
                                        "z_bottom": r2(z_level),
                                        "wall_alw": r2(leave_w),
                                        "floor_alw": 0.0,
                                        "tool_rad": r2(tr),
                                    }));
                                }
                                if let Some((fx0, fx1, fy_plane)) = line_flat_info {
                                    return Some(json!({
                                        "kind": "flat_cut",
                                        "x_min": r2(fx0),
                                        "x_max": r2(fx1),
                                        "y_plane": r2(fy_plane),
                                        "z_top": r2(z_top),
                                        "z_bottom": r2(z_level),
                                    }));
                                }
                                if op.kind == "profile_inside" {
                                    let cname = contour_name?;
                                    let c = prog.contours.get(cname)?;
                                    let cj = contour_to_cad_json(c, &op.transform)?;
                                    let isl_json: Vec<serde_json::Value> = pocket_islands
                                        .get(cname)
                                        .map(|names| {
                                            names
                                                .iter()
                                                .filter_map(|inm| prog.contours.get(inm))
                                                .filter_map(|ic| contour_to_cad_json(ic, &op.transform))
                                                .collect()
                                        })
                                        .unwrap_or_default();
                                    return Some(json!({
                                        "kind": "pocket",
                                        "boundary": cj,
                                        "islands": isl_json,
                                        "z_top": r2(z_top),
                                        "z_bottom": r2(z_level),
                                        "wall_alw": r2(leave_w),
                                        "floor_alw": 0.0,
                                        "tool_rad": r2(tr),
                                    }));
                                }
                                if op.kind == "profile_outside" {
                                    let cname = contour_name?;
                                    if let Some(parent_name) = island_parent.get(cname) {
                                        if !profile_sides_all {
                                            return None;
                                        }
                                        let pc = prog.contours.get(parent_name)?;
                                        let pcj = contour_to_cad_json(pc, &op.transform)?;
                                        let isl_json: Vec<serde_json::Value> = pocket_islands
                                            .get(parent_name)
                                            .map(|names| {
                                                names
                                                    .iter()
                                                    .filter_map(|inm| prog.contours.get(inm))
                                                    .filter_map(|ic| contour_to_cad_json(ic, &op.transform))
                                                    .collect()
                                            })
                                            .unwrap_or_default();
                                        return Some(json!({
                                            "kind": "pocket",
                                            "boundary": pcj,
                                            "islands": isl_json,
                                            "z_top": r2(z_top),
                                            "z_bottom": r2(z_level),
                                            "wall_alw": r2(leave_w),
                                            "floor_alw": 0.0,
                                            "tool_rad": r2(tr),
                                        }));
                                    }
                                    let c = prog.contours.get(cname)?;
                                    let cj = if profile_sides_all {
                                        contour_to_cad_json(c, &op.transform)?
                                    } else {
                                        partial_side_outer_cad_json(
                                            c,
                                            op,
                                            &op.transform,
                                            profile_sides_mask,
                                            sx,
                                            sy,
                                            cut_dir,
                                        )?
                                    };
                                    return Some(json!({
                                        "kind": "outer_profile",
                                        "contour": cj,
                                        "z_top": r2(z_top),
                                        "z_bottom": r2(z_level),
                                        "wall_alw": r2(leave_w),
                                    }));
                                }
                                None
                            };

                            let helix_mode = if matches!(op.kind.as_str(), "profile_outside" | "profile_inside")
                                && profile_sides_all
                            {
                                crate::profile_opt::resolve_profile_helix_mode(op, z_top, z_bot, step_down)
                            } else {
                                crate::profile_opt::ProfileHelixMode {
                                    enabled: false,
                                    max_ramp_deg: None,
                                }
                            };
                            let slot_ramp_mode = if op.kind == "slot" {
                                crate::profile_opt::resolve_slot_ramp_mode(op, z_top, z_bot, step_down)
                            } else {
                                crate::profile_opt::SlotRampMode {
                                    continuous: false,
                                    max_ramp_deg: 5.0,
                                }
                            };

                            let has_helical_profile = helix_mode.enabled
                                && passes.iter().any(|(p, _)| {
                                    crate::profile_opt::is_closed_path(p)
                                        && crate::profile_opt::path_total_length(p) >= 1.0
                                });
                            let use_continuous_slot = slot_ramp_mode.continuous
                                && passes.iter().all(|(p, _)| {
                                    let min_len = if crate::profile_opt::is_closed_path(p) { 1.0 } else { 0.5 };
                                    crate::profile_opt::path_total_length(p) >= min_len
                                });

                            if has_helical_profile {
                                for (p_idx, (path, is_finish_pass)) in passes.iter().enumerate() {
                                    let hop_z = if p_idx == 0 { retract_z } else { safe_link_z };
                                    let is_last_pass = p_idx + 1 == passes.len();
                                    let pass_is_closed = crate::profile_opt::is_closed_path(path)
                                        && crate::profile_opt::path_total_length(path) >= 1.0;
                                    if pass_is_closed {
                                        let hparams = crate::profile_opt::HelicalProfileParams {
                                            z_top,
                                            z_bot,
                                            step_down,
                                            max_ramp_deg: helix_mode.max_ramp_deg,
                                            hop_z,
                                            clearance_z,
                                            plunge_feed,
                                            feed,
                                            crc_code,
                                            comp_mode: if *is_finish_pass { prof_comp_mode } else { MillCompMode::Cam },
                                            lead_in_mm: lead_d,
                                            lead_out_mm: lead_out_d,
                                            arc_rad_opt: if *is_finish_pass { lead_arc_r } else { None },
                                            use_lead: *is_finish_pass,
                                            inside_contour: inside,
                                            tool_r: tr,
                                            base: &base,
                                        };
                                        crate::profile_opt::emit_helical_contour_profile(
                                            &mut moves,
                                            path,
                                            &hparams,
                                            |z_lvl| if is_last_pass { build_cad_event(z_lvl) } else { None },
                                        );
                                    } else {
                                        // Open roughing corner-clip arc: both endpoints lie strictly
                                        // in open air (>= 1.5mm outside raw stock), so step down
                                        // continuously in open air using bidirectional zigzag arcs
                                        // with ZERO mid-depth Z retracts!
                                        let rev_path = path.reversed();
                                        moves.push(Move { kind: "rapid".into(), z: Some(hop_z), ..base.clone() });
                                        moves.push(Move {
                                            kind: "rapid".into(),
                                            x: Some(path.start.0),
                                            y: Some(path.start.1),
                                            ..base.clone()
                                        });
                                        let approach_z = crate::cycle_opt::live_z_approach(z_top, z_top, clearance_z, hop_z);
                                        moves.push(Move { kind: "rapid".into(), z: Some(approach_z), ..base.clone() });
                                        let mut z_cur = z_top;
                                        let mut z_idx = 0usize;
                                        while z_cur > z_bot + 1e-6 {
                                            let z_next = (z_cur - step_down).max(z_bot);
                                            moves.push(Move {
                                                kind: "linear".into(),
                                                z: Some(z_next),
                                                feed: Some(plunge_feed),
                                                feed_mode: Some("mm_min".into()),
                                                ..base.clone()
                                            });
                                            let leg = if z_idx % 2 == 0 { path } else { &rev_path };
                                            emit_contour_path_moves_scaled(
                                                &mut moves,
                                                leg,
                                                z_next,
                                                feed,
                                                None,
                                                &base,
                                            );
                                            z_idx += 1;
                                            z_cur = z_next;
                                        }
                                    }
                                    let end_z = if is_last_pass { retract_z } else { safe_link_z };
                                    moves.push(Move { kind: "rapid".into(), z: Some(end_z), ..base.clone() });
                                }
                            } else if use_continuous_slot {
                                for (p_idx, (path, _)) in passes.iter().enumerate() {
                                    let hop_z = if p_idx == 0 { retract_z } else { safe_link_z };
                                    let is_last_pass = p_idx + 1 == passes.len();
                                    let sparams = crate::profile_opt::ContinuousSlotParams {
                                        z_top,
                                        z_bot,
                                        step_down,
                                        max_ramp_deg: slot_ramp_mode.max_ramp_deg,
                                        hop_z,
                                        clearance_z,
                                        plunge_feed,
                                        feed,
                                        base: &base,
                                    };
                                    crate::profile_opt::emit_continuous_zigzag_slot(
                                        &mut moves,
                                        path,
                                        &sparams,
                                        |z_lvl| if is_last_pass { build_cad_event(z_lvl) } else { None },
                                    );
                                    let end_z = if is_last_pass { retract_z } else { safe_link_z };
                                    moves.push(Move { kind: "rapid".into(), z: Some(end_z), ..base.clone() });
                                }
                            } else if let Some(ref clusters) = split_profile_clusters {
                                // Region-first bidirectional split `profile_outside`:
                                // 1. Finish ALL Z-levels and radial passes on one side completely before making
                                //    ONE single `retract_z` jump to the next side.
                                // 2. Reverse each subsequent pass on the same side to start right from the X/Y
                                //    end we just finished at (no wasted end-to-end return jumps!).
                                // 3. Step directly across adjacent same-Z radial passes when clear of clamps,
                                //    and on Z-level changes exit outward past raw material, drop in open air
                                //    right at that end, and feed back in to cut the return pass!
                                let climb_here = cut_dir != "conventional";
                                // Issue #46 Item #6: Honor explicit climb-only / one-way mode on split profile_outside
                                let climb_only_split = op
                                    .fields
                                    .get("climb_only")
                                    .and_then(EvalVal::as_bool)
                                    .unwrap_or(false)
                                    || op
                                        .fields
                                        .get("pattern")
                                        .and_then(EvalVal::as_str)
                                        .is_some_and(|p| p.eq_ignore_ascii_case("one_way"));
                                let entry_feed = (feed * 0.75).max(plunge_feed);
                                // Issue #46 Item #7: High-feed open-air reposition outside stock (safe for Lean 4
                                // RAPID_LATERAL_BELOW_CLEARANCE while avoiding slow G01 F450 crawling in air!).
                                let open_air_reposition_feed = (feed * 4.0).clamp(1800.0, 4000.0);
                                let force_eq_z_prof = op.fields.get("equal_z_steps").and_then(EvalVal::as_bool).unwrap_or(false);
                                let prof_z_levels = compute_balanced_z_levels(z_top, z_bot, step_down, force_eq_z_prof);
                                let same_side_link_z = (z_top + clearance_z).max(clearance_z).min(retract_z);
                                let stage_ref = split_stage_ctx
                                    .as_ref()
                                    .map(|(st, clr)| (st, tool, z_bot, *clr));
                                let is_pt_open_air = |p: (f64, f64)| -> bool {
                                    p.0.abs() >= sx * 0.5 + tr + 1.5 || p.1.abs() >= sy * 0.5 + tr + 1.5
                                };
                                let seg_is_open_air = |a: (f64, f64), b: (f64, f64)| -> bool {
                                    (0..=8).all(|k| {
                                        let t = (k as f64) / 8.0;
                                        is_pt_open_air((a.0 + (b.0 - a.0) * t, a.1 + (b.1 - a.1) * t))
                                    })
                                };
                                let seg_clear_clamps = |a: (f64, f64), b: (f64, f64)| -> bool {
                                    stage_ref.map_or(true, |(st, tl, zb, clr)| {
                                        crate::workholding_stages::segment_clear_of_stage(
                                            a.0, a.1, b.0, b.1, st, tl, zb, clr,
                                        )
                                    })
                                };

                                for (c_idx, cluster_passes) in clusters.iter().enumerate() {
                                    let cluster_move_start = moves.len();
                                    let is_last_cluster = c_idx + 1 == clusters.len();
                                    let mut cur_xy: Option<(f64, f64)> = None;
                                    let mut cur_z_pos: Option<f64> = None;
                                    let mut cur_in_open_air = false;
                                    let mut z_cur = z_top;
                                    for (z_pass_idx, &z_next) in prof_z_levels.iter().enumerate() {
                                        for (p_idx, (path, is_finish_pass)) in cluster_passes.iter().enumerate() {
                                            // Issue #46 Item #9: Verify tangential arc lead-in/out against active stage clamps;
                                            // if an arc lead swings into a neighboring clamp, degrade gracefully to clamp-safe
                                            // perpendicular linear G41/G42 lead-in/out (or non-CRC split pass if even linear hits).
                                            let crc_plan: Option<Option<f64>> =
                                                if (prof_comp_mode != MillCompMode::Cam || lead_arc_r.is_some())
                                                    && *is_finish_pass
                                                {
                                                    let arc_clear = lead_arc_r.and_then(|req_r| {
                                                        let t_s = path_start_tangent(path)?;
                                                        let (ep, t_e) = path_end_pt_and_tangent(path)?;
                                                        let n_s = if crc_code == "G42" { (t_s.1, -t_s.0) } else { (-t_s.1, t_s.0) };
                                                        let n_e = if crc_code == "G42" { (t_e.1, -t_e.0) } else { (-t_e.1, t_e.0) };
                                                        let lin_d = if prof_comp_mode == MillCompMode::Controller {
                                                            lead_d.max(tr + 1.5)
                                                        } else {
                                                            (req_r * 0.35).clamp(0.5, 2.0)
                                                        };
                                                        let c_in = (path.start.0 + n_s.0 * req_r, path.start.1 + n_s.1 * req_r);
                                                        let a_in = (c_in.0 - t_s.0 * req_r, c_in.1 - t_s.1 * req_r);
                                                        let l_in = (a_in.0 + n_s.0 * lin_d, a_in.1 + n_s.1 * lin_d);
                                                        let arc_in_mid = (
                                                            c_in.0 + (-t_s.0 - n_s.0) * req_r * std::f64::consts::FRAC_1_SQRT_2,
                                                            c_in.1 + (-t_s.1 - n_s.1) * req_r * std::f64::consts::FRAC_1_SQRT_2,
                                                        );
                                                        let c_out = (ep.0 + n_e.0 * req_r, ep.1 + n_e.1 * req_r);
                                                        let a_out = (c_out.0 + t_e.0 * req_r, c_out.1 + t_e.1 * req_r);
                                                        let l_out = (a_out.0 + n_e.0 * lin_d, a_out.1 + n_e.1 * lin_d);
                                                        let arc_out_mid = (
                                                            c_out.0 + (t_e.0 - n_e.0) * req_r * std::f64::consts::FRAC_1_SQRT_2,
                                                            c_out.1 + (t_e.1 - n_e.1) * req_r * std::f64::consts::FRAC_1_SQRT_2,
                                                        );
                                                        let ok = seg_clear_clamps(l_in, a_in)
                                                            && seg_clear_clamps(a_in, arc_in_mid)
                                                            && seg_clear_clamps(arc_in_mid, path.start)
                                                            && seg_clear_clamps(a_in, path.start)
                                                            && seg_clear_clamps(a_in, c_in)
                                                            && seg_clear_clamps(ep, arc_out_mid)
                                                            && seg_clear_clamps(arc_out_mid, a_out)
                                                            && seg_clear_clamps(ep, a_out)
                                                            && seg_clear_clamps(ep, c_out)
                                                            && seg_clear_clamps(a_out, l_out);
                                                        ok.then_some(req_r)
                                                    });
                                                    if arc_clear.is_some() {
                                                        Some(arc_clear)
                                                    } else if prof_comp_mode != MillCompMode::Cam {
                                                        let (ls, le) = contour_path_lead_points(path, crc_code, lead_d, lead_out_d);
                                                        let ep = path.end();
                                                        if seg_clear_clamps(ls, path.start) && seg_clear_clamps(ep, le) {
                                                            Some(None)
                                                        } else {
                                                            None
                                                        }
                                                    } else {
                                                        None
                                                    }
                                                } else {
                                                    None
                                                };
                                            if let Some(eff_arc_r) = crc_plan {
                                                let is_closed_crc = crate::profile_opt::is_closed_path(path);
                                                let hop_z = if (z_pass_idx == 0 && p_idx == 0)
                                                    || !is_closed_crc
                                                    || (split_stage_ctx.is_some() && p_idx > 0)
                                                {
                                                    retract_z
                                                } else {
                                                    safe_link_z
                                                };
                                                moves.push(Move { kind: "rapid".into(), z: Some(hop_z), ..base.clone() });
                                                emit_crc_contour_pass(
                                                    &mut moves,
                                                    path,
                                                    z_cur,
                                                    z_next,
                                                    safe_link_z,
                                                    clearance_z,
                                                    plunge_feed,
                                                    feed,
                                                    crc_code,
                                                    prof_comp_mode,
                                                    lead_d,
                                                    lead_out_d,
                                                    eff_arc_r,
                                                    inside,
                                                    tr,
                                                    false,
                                                    &base,
                                                );
                                                cur_xy = None;
                                                cur_z_pos = None;
                                                cur_in_open_air = false;
                                            } else {
                                                let is_closed = crate::profile_opt::is_closed_path(path);
                                                let (opt_path, reversed) = if is_closed {
                                                    (
                                                        crate::profile_opt::rotate_to_longest_straight_midpoint(path),
                                                        false,
                                                    )
                                                } else if climb_only_split {
                                                    (path.clone(), false)
                                                } else if let Some(prev_xy) = cur_xy {
                                                    let end_pt = path_end_pt_and_tangent(path)
                                                        .map(|(p, _)| p)
                                                        .unwrap_or(path.start);
                                                    let d_start = (prev_xy.0 - path.start.0)
                                                        .hypot(prev_xy.1 - path.start.1);
                                                    let d_end = (prev_xy.0 - end_pt.0)
                                                        .hypot(prev_xy.1 - end_pt.1);
                                                    if d_end + 1e-3 < d_start {
                                                        (path.reversed(), true)
                                                    } else {
                                                        (path.clone(), false)
                                                    }
                                                } else {
                                                    (path.clone(), false)
                                                };
                                                // Reversing an open contour flips travel tangent, so flip `climb`
                                                // so outward open-air normal still points strictly OUTSIDE stock!
                                                let eff_climb = climb_here ^ reversed;
                                                let entry_air = if !is_closed {
                                                    path_start_tangent(&opt_path).and_then(|tan| {
                                                        open_air_point_for_split_profile(
                                                            opt_path.start,
                                                            tan,
                                                            eff_climb,
                                                            sx,
                                                            sy,
                                                            tdia,
                                                            stage_ref,
                                                        )
                                                    })
                                                } else {
                                                    None
                                                };
                                                let exit_air = if !is_closed {
                                                    path_end_pt_and_tangent(&opt_path).and_then(|(end_pt, tan)| {
                                                        open_air_point_for_split_profile(
                                                            end_pt,
                                                            tan,
                                                            eff_climb,
                                                            sx,
                                                            sy,
                                                            tdia,
                                                            stage_ref,
                                                        )
                                                    })
                                                } else {
                                                    None
                                                };

                                                let plunge_pt = entry_air.unwrap_or(opt_path.start);
                                                let plunge_in_air =
                                                    entry_air.is_some() || is_pt_open_air(plunge_pt);
                                                let mut linked_without_retract = false;

                                                // Case 1: Same-Z direct radial stepover right at the current end
                                                if !is_closed {
                                                    if let (Some(prev_xy), Some(prev_z)) = (cur_xy, cur_z_pos) {
                                                        if (prev_z - z_next).abs() < 1e-4 {
                                                            let d_direct = (opt_path.start.0 - prev_xy.0)
                                                                .hypot(opt_path.start.1 - prev_xy.1);
                                                            if !cur_in_open_air
                                                                && d_direct <= tdia * 0.85
                                                                && seg_clear_clamps(prev_xy, opt_path.start)
                                                            {
                                                                if d_direct > 1e-4 {
                                                                    moves.push(Move {
                                                                        kind: "linear".into(),
                                                                        x: Some(opt_path.start.0),
                                                                        y: Some(opt_path.start.1),
                                                                        z: Some(z_next),
                                                                        feed: Some(entry_feed),
                                                                        feed_mode: Some("mm_min".into()),
                                                                        ..base.clone()
                                                                    });
                                                                }
                                                                linked_without_retract = true;
                                                            } else if cur_in_open_air
                                                                && plunge_in_air
                                                                && seg_is_open_air(prev_xy, plunge_pt)
                                                                && seg_clear_clamps(prev_xy, plunge_pt)
                                                                && seg_clear_clamps(plunge_pt, opt_path.start)
                                                            {
                                                                if (plunge_pt.0 - prev_xy.0)
                                                                    .hypot(plunge_pt.1 - prev_xy.1)
                                                                    > 1e-4
                                                                {
                                                                    if z_next >= clearance_z - 1e-4 {
                                                                        moves.push(Move {
                                                                            kind: "rapid".into(),
                                                                            x: Some(plunge_pt.0),
                                                                            y: Some(plunge_pt.1),
                                                                            ..base.clone()
                                                                        });
                                                                    } else {
                                                                        moves.push(Move {
                                                                            kind: "linear".into(),
                                                                            x: Some(plunge_pt.0),
                                                                            y: Some(plunge_pt.1),
                                                                            z: Some(z_next),
                                                                            feed: Some(open_air_reposition_feed),
                                                                            feed_mode: Some("mm_min".into()),
                                                                            ..base.clone()
                                                                        });
                                                                    }
                                                                }
                                                                if (opt_path.start.0 - plunge_pt.0)
                                                                    .hypot(opt_path.start.1 - plunge_pt.1)
                                                                    > 1e-4
                                                                {
                                                                    moves.push(Move {
                                                                        kind: "linear".into(),
                                                                        x: Some(opt_path.start.0),
                                                                        y: Some(opt_path.start.1),
                                                                        z: Some(z_next),
                                                                        feed: Some(entry_feed),
                                                                        feed_mode: Some("mm_min".into()),
                                                                        ..base.clone()
                                                                    });
                                                                }
                                                                linked_without_retract = true;
                                                            }
                                                        }
                                                    }
                                                }

                                                // Case 2: Open-air Z-stepdown right at the same end (exit outward past
                                                // raw material if needed, drop vertically in open air to z_next, feed in!)
                                                if !linked_without_retract && !is_closed && plunge_in_air {
                                                    if let (Some(prev_xy), Some(prev_z)) = (cur_xy, cur_z_pos) {
                                                        let d_to_air = (plunge_pt.0 - prev_xy.0)
                                                            .hypot(plunge_pt.1 - prev_xy.1);
                                                        let can_reach_air = (cur_in_open_air
                                                            && seg_is_open_air(prev_xy, plunge_pt)
                                                            && seg_clear_clamps(prev_xy, plunge_pt))
                                                            || (!cur_in_open_air
                                                                && d_to_air <= tdia * 3.5
                                                                && seg_clear_clamps(prev_xy, plunge_pt));
                                                        if can_reach_air && seg_clear_clamps(plunge_pt, opt_path.start) {
                                                            if d_to_air > 1e-4 {
                                                                moves.push(Move {
                                                                    kind: "linear".into(),
                                                                    x: Some(plunge_pt.0),
                                                                    y: Some(plunge_pt.1),
                                                                    z: Some(prev_z),
                                                                    feed: Some(entry_feed),
                                                                    feed_mode: Some("mm_min".into()),
                                                                    ..base.clone()
                                                                });
                                                            }
                                                            if (prev_z - z_next).abs() > 1e-4 {
                                                                moves.push(Move {
                                                                    kind: "linear".into(),
                                                                    z: Some(z_next),
                                                                    feed: Some(entry_feed),
                                                                    feed_mode: Some("mm_min".into()),
                                                                    ..base.clone()
                                                                });
                                                            }
                                                            if (opt_path.start.0 - plunge_pt.0)
                                                                .hypot(opt_path.start.1 - plunge_pt.1)
                                                                > 1e-4
                                                            {
                                                                moves.push(Move {
                                                                    kind: "linear".into(),
                                                                    x: Some(opt_path.start.0),
                                                                    y: Some(opt_path.start.1),
                                                                    z: Some(z_next),
                                                                    feed: Some(entry_feed),
                                                                    feed_mode: Some("mm_min".into()),
                                                                    ..base.clone()
                                                                });
                                                            }
                                                            linked_without_retract = true;
                                                        }
                                                    }
                                                }

                                                // Case 3: Standard safe rapid hop (first pass of cluster or clamp-blocked link)
                                                if !linked_without_retract {
                                                    let can_low_link = if z_pass_idx == 0 && p_idx == 0 {
                                                        false
                                                    } else if let Some(prev_xy) = cur_xy {
                                                        seg_clear_clamps(prev_xy, plunge_pt)
                                                    } else {
                                                        false
                                                    };
                                                    let hop_z = if can_low_link { same_side_link_z } else { retract_z };
                                                    moves.push(Move { kind: "rapid".into(), z: Some(hop_z), ..base.clone() });
                                                    moves.push(Move { kind: "rapid".into(), x: Some(plunge_pt.0), y: Some(plunge_pt.1), ..base.clone() });
                                                    let approach_z = crate::cycle_opt::live_z_approach(z_cur, z_top, clearance_z, hop_z);
                                                    moves.push(Move { kind: "rapid".into(), z: Some(approach_z), ..base.clone() });
                                                    let z_drop_feed = if plunge_in_air { entry_feed } else { plunge_feed };
                                                    moves.push(Move { kind: "linear".into(), z: Some(z_next), feed: Some(z_drop_feed), feed_mode: Some("mm_min".into()), ..base.clone() });
                                                    if entry_air.is_some() {
                                                        moves.push(Move {
                                                            kind: "linear".into(),
                                                            x: Some(opt_path.start.0),
                                                            y: Some(opt_path.start.1),
                                                            z: Some(z_next),
                                                            feed: Some(entry_feed),
                                                            feed_mode: Some("mm_min".into()),
                                                            ..base.clone()
                                                        });
                                                    }
                                                }

                                                emit_contour_path_moves_scaled(
                                                    &mut moves,
                                                    &opt_path,
                                                    z_next,
                                                    feed,
                                                    None,
                                                    &base,
                                                );

                                                let opt_end = path_end_pt_and_tangent(&opt_path)
                                                    .map(|(p, _)| p)
                                                    .unwrap_or(opt_path.start);
                                                let next_can_direct_step = if !is_closed
                                                    && p_idx + 1 < cluster_passes.len()
                                                {
                                                    let (next_p, next_fin) = &cluster_passes[p_idx + 1];
                                                    let next_uses_crc = (prof_comp_mode != MillCompMode::Cam
                                                        || lead_arc_r.is_some())
                                                        && *next_fin;
                                                    if next_uses_crc || crate::profile_opt::is_closed_path(next_p) {
                                                        false
                                                    } else {
                                                        let next_end = path_end_pt_and_tangent(next_p)
                                                            .map(|(p, _)| p)
                                                            .unwrap_or(next_p.start);
                                                        let d0 = (opt_end.0 - next_p.start.0)
                                                            .hypot(opt_end.1 - next_p.start.1);
                                                        let d1 = (opt_end.0 - next_end.0)
                                                            .hypot(opt_end.1 - next_end.1);
                                                        let near = if d1 + 1e-3 < d0 {
                                                            next_end
                                                        } else {
                                                            next_p.start
                                                        };
                                                        d0.min(d1) <= tdia * 0.85
                                                            && seg_clear_clamps(opt_end, near)
                                                    }
                                                } else {
                                                    false
                                                };

                                                if next_can_direct_step {
                                                    cur_xy = Some(opt_end);
                                                    cur_z_pos = Some(z_next);
                                                    cur_in_open_air = is_pt_open_air(opt_end);
                                                } else if let Some(ex_pt) = exit_air {
                                                    moves.push(Move {
                                                        kind: "linear".into(),
                                                        x: Some(ex_pt.0),
                                                        y: Some(ex_pt.1),
                                                        z: Some(z_next),
                                                        feed: Some(feed),
                                                        feed_mode: Some("mm_min".into()),
                                                        ..base.clone()
                                                    });
                                                    cur_xy = Some(ex_pt);
                                                    cur_z_pos = Some(z_next);
                                                    cur_in_open_air = true;
                                                } else {
                                                    cur_xy = Some(opt_end);
                                                    cur_z_pos = Some(z_next);
                                                    cur_in_open_air = is_pt_open_air(opt_end);
                                                }
                                            }
                                        }

                                        if is_last_cluster {
                                            if let Some(ev) = build_cad_event(z_next) {
                                                attach_cad_to_last_cut(&mut moves, ev);
                                            }
                                        }

                                        z_cur = z_next;
                                    }
                                    // Retract once to `retract_z` after completing this entire side/cluster
                                    moves.push(Move { kind: "rapid".into(), z: Some(retract_z), ..base.clone() });
                                    let cluster_move_end = moves.len();
                                    if cluster_move_end > cluster_move_start {
                                        let centroid = cluster_passes_centroid(cluster_passes);
                                        cur_op_split_profile_ranges.push((centroid, cluster_move_start, cluster_move_end));
                                    }
                                }
                            } else {
                                let force_eq_z_prof = op.fields.get("equal_z_steps").and_then(EvalVal::as_bool).unwrap_or(false);
                                let prof_z_levels = compute_balanced_z_levels(z_top, z_bot, step_down, force_eq_z_prof);
                                let has_depth_certified_pocket = !stage_pocket_zones_here.is_empty();
                                let use_inside_safe_lead = inside
                                    && op.kind == "profile_inside"
                                    && split_stage_ctx.is_some()
                                    && has_depth_certified_pocket;
                                let has_split_lead_guards = inside
                                    && op.kind == "profile_inside"
                                    && split_stage_ctx.is_some();
                                let inside_lead_ok = |pt: (f64, f64)| -> bool {
                                    let clamp_ok = split_stage_ctx.as_ref().map_or(true, |(st, clr)| {
                                        crate::workholding_stages::point_clear_of_stage(
                                            pt.0, pt.1, st, tool, z_bot, *clr,
                                        )
                                    });
                                    let pocket_ok = !has_depth_certified_pocket
                                        || stage_pocket_zones_here.iter().any(|z| z.covers_interior_pt(pt, tr));
                                    clamp_ok && pocket_ok
                                };
                                let inside_lead_seg_ok = |a: (f64, f64), b: (f64, f64)| -> bool {
                                    split_stage_ctx.as_ref().map_or(true, |(st, clr)| {
                                        crate::workholding_stages::segment_clear_of_stage(
                                            a.0, a.1, b.0, b.1, st, tool, z_bot, *clr,
                                        )
                                    })
                                };
                                let mut z_cur = z_top;
                                for (z_pass_idx, &z_next) in prof_z_levels.iter().enumerate() {
                                    for (p_idx, (path, is_finish_pass)) in passes.iter().enumerate() {
                                        let hop_z = if z_pass_idx == 0 && p_idx == 0 {
                                            retract_z
                                        } else {
                                            safe_link_z
                                        };
                                        moves.push(Move { kind: "rapid".into(), z: Some(hop_z), ..base.clone() });
                                        let (trim_s_mm, trim_e_mm) = if (prof_comp_mode != MillCompMode::Cam || lead_arc_r.is_some() || use_inside_safe_lead) && *is_finish_pass {
                                            emit_crc_contour_pass_with_outline(
                                                &mut moves,
                                                path,
                                                z_cur,
                                                z_next,
                                                safe_link_z,
                                                clearance_z,
                                                plunge_feed,
                                                feed,
                                                crc_code,
                                                prof_comp_mode,
                                                lead_d,
                                                lead_out_d,
                                                lead_arc_r,
                                                inside,
                                                tr,
                                                false,
                                                full_inside_outline.as_deref(),
                                                if has_split_lead_guards {
                                                    Some(&inside_lead_ok)
                                                } else {
                                                    None
                                                },
                                                if has_split_lead_guards {
                                                    Some(&inside_lead_seg_ok)
                                                } else {
                                                    None
                                                },
                                                split_blend_overlap_mm,
                                                &base,
                                            )
                                        } else {
                                            let opt_path = if matches!(
                                                op.kind.as_str(),
                                                "profile_outside" | "profile_inside" | "edge_break"
                                            ) {
                                                crate::profile_opt::rotate_to_longest_straight_midpoint(path)
                                            } else {
                                                path.clone()
                                            };
                                            let cut_path = match slot_entry {
                                                EntryStrategy::Ramp { angle_deg }
                                                | EntryStrategy::Helix { ramp_deg: angle_deg, .. } => {
                                                    emit_path_ramp_entry(
                                                        &mut moves,
                                                        &base,
                                                        &opt_path,
                                                        z_cur,
                                                        z_next,
                                                        clearance_z,
                                                        angle_deg,
                                                        plunge_feed,
                                                        feed,
                                                    )
                                                }
                                                EntryStrategy::Plunge => {
                                                    moves.push(Move { kind: "rapid".into(), x: Some(opt_path.start.0), y: Some(opt_path.start.1), ..base.clone() });
                                                    moves.push(Move { kind: "rapid".into(), z: Some(crate::cycle_opt::live_z_approach(z_cur, z_top, clearance_z, hop_z)), ..base.clone() });
                                                    moves.push(Move { kind: "linear".into(), z: Some(z_next), feed: Some(plunge_feed), feed_mode: Some("mm_min".into()), ..base.clone() });
                                                    opt_path
                                                }
                                            };
                                            emit_contour_path_moves_scaled(
                                                &mut moves,
                                                &cut_path,
                                                z_next,
                                                feed,
                                                if inside && op.kind != "edge_break" && tr > 0.1 {
                                                    Some((tr, cut_dir != "conventional"))
                                                } else {
                                                    None
                                                },
                                                &base,
                                            );
                                            (0.0, 0.0)
                                        };
                                        if z_pass_idx == 0 {
                                            if let Some(Some(meta)) = split_inside_pass_metas.get(p_idx) {
                                                mark_split_inside_coverage(
                                                    &mut split_inside_wall_covered,
                                                    meta,
                                                    trim_s_mm,
                                                    trim_e_mm,
                                                );
                                            }
                                        }
                                    }

                                    // Emit progressive CAD event on the final cutting move of this Z pass
                                    if let Some(ev) = build_cad_event(z_next) {
                                        attach_cad_to_last_cut(&mut moves, ev);
                                    }

                                    let end_z = if z_next <= z_bot + 1e-6 { retract_z } else { safe_link_z };
                                    moves.push(Move { kind: "rapid".into(), z: Some(end_z), ..base.clone() });
                                    z_cur = z_next;
                                }
                            }
                            if is_non_jaw_sides {
                                for mv in &mut moves[op_moves_start..] {
                                    let mut obj = match std::mem::take(&mut mv.meta) {
                                        serde_json::Value::Object(m) => m,
                                        _ => serde_json::Map::new(),
                                    };
                                    obj.insert("non_jaw_sides".into(), json!(true));
                                    obj.insert("profile_sides".into(), json!(profile_sides));
                                    mv.meta = serde_json::Value::Object(obj);
                                }
                            }
                        }
                        }
                    }
                    "engrave" => {
                        crate::engrave_tslot::compile_engrave_op(
                            &mut moves,
                            &base,
                            op,
                            prog,
                            retract_z,
                            clearance_z,
                            feed,
                        );
                    }
                    "t_slot" => {
                        crate::engrave_tslot::compile_tslot_op(
                            &mut moves,
                            &base,
                            op,
                            prog,
                            setup,
                            tool,
                            retract_z,
                            clearance_z,
                            feed,
                        );
                    }
                    "thread_mill" => {
                        let mut raw_pts = resolve_op_points(op, prog);
                        let mut end_idx = op_idx_in_step + 1;
                        while let Some(nop) = step.ops.get(end_idx) {
                            if crate::hole_opt::can_coalesce_hole_ops(op, nop) {
                                raw_pts.extend(resolve_op_points(nop, prog));
                                end_idx += 1;
                            } else {
                                break;
                            }
                        }
                        skip_hole_ops_until = end_idx;
                        let strict = crate::hole_opt::is_hole_order_strict(prog, setup, step, op);
                        let prior_xy = crate::hole_opt::last_tool_xy_since_change(&moves);
                        let ordered_pts =
                            crate::hole_opt::optimize_hole_order(&raw_pts, prior_xy, strict);
                        let hole_ctx = crate::hole_opt::HoleClearanceContext::for_setup_at(
                            prog,
                            setup,
                            step.index,
                            op_idx_in_step,
                        );
                        crate::thread_mill::compile_thread_mill_op_with_points(
                            &mut moves,
                            &base,
                            op,
                            prog,
                            tool,
                            &ordered_pts,
                            Some(&hole_ctx),
                            retract_z,
                            clearance_z,
                            feed,
                        );
                    }
                    "spot_drill" | "drill" | "countersink" | "ream" | "bore" | "circle_mill" | "tap" => {
                        let mut raw_pts = resolve_op_points(op, prog);
                        let mut end_idx = op_idx_in_step + 1;
                        while let Some(nop) = step.ops.get(end_idx) {
                            if crate::hole_opt::can_coalesce_hole_ops(op, nop) {
                                raw_pts.extend(resolve_op_points(nop, prog));
                                end_idx += 1;
                            } else {
                                break;
                            }
                        }
                        skip_hole_ops_until = end_idx;
                        let strict = crate::hole_opt::is_hole_order_strict(prog, setup, step, op);
                        let prior_xy = crate::hole_opt::last_tool_xy_since_change(&moves);
                        let pts = crate::hole_opt::optimize_hole_order(&raw_pts, prior_xy, strict);
                        if !pts.is_empty() && crate::validator::is_orbital_countersink_op(op, tool) {
                            let hole_ctx = crate::hole_opt::HoleClearanceContext::for_setup_at(
                                prog,
                                setup,
                                step.index,
                                op_idx_in_step,
                            );
                            emit_orbital_countersink_op(
                                &mut moves,
                                &base,
                                op,
                                prog,
                                tool,
                                &pts,
                                &drilled_pilots,
                                &hole_ctx,
                                setup_has_clamps,
                                retract_z,
                                clearance_z,
                                cut_dir,
                                feed,
                            );
                        } else if !pts.is_empty() && crate::validator::is_helical_bore_op(op, tool) {
                            let hole_ctx = crate::hole_opt::HoleClearanceContext::for_setup_at(
                                prog,
                                setup,
                                step.index,
                                op_idx_in_step,
                            );
                            emit_helical_bore_op(
                                &mut moves,
                                &base,
                                op,
                                tool,
                                &pts,
                                &mut drilled_pilots,
                                &hole_ctx,
                                setup_has_clamps,
                                retract_z,
                                clearance_z,
                                cut_dir,
                                feed,
                                resolved_rpm,
                                &mut last_spindle_rpm,
                            );
                        } else if !pts.is_empty() {
                            let z_top = q_or(op.fields.get("z_top"), 0.0);
                            let depth = q_or(op.fields.get("depth"), 10.0);
                            let peck = q_or(op.fields.get("peck"), 0.0);
                            let dwell_s = q_or(op.fields.get("dwell"), 0.0);
                            let rpm = resolved_rpm.unwrap_or(800.0);
                            let (ckind, use_feed, pitch_opt) = if op.kind == "tap" {
                                let spec = tool.get("spec").and_then(EvalVal::as_str).unwrap_or("M6x1.0");
                                let pitch = parse_iso_metric(spec).map(|(_, p)| p).unwrap_or(1.0);
                                ("cycle_tap", (rpm * pitch * 100.0).round() / 100.0, Some(pitch))
                            } else if peck > 0.0 {
                                ("cycle_peck", feed, None)
                            } else {
                                ("cycle_drill", feed, None)
                            };
                            let tool_angle_opt = q_opt(tool.get("angle"));
                            let tool_type = tool.get("type").and_then(EvalVal::as_str).unwrap_or("");
                            let (hole_kind, tip_angle_deg) = match op.kind.as_str() {
                                "spot_drill" => (
                                    "spot",
                                    tool_angle_opt.unwrap_or(if tool_type == "center_drill" { 60.0 } else { 90.0 }),
                                ),
                                "center_drill" => (
                                    "spot",
                                    tool_angle_opt.unwrap_or(if tool_type == "spot_drill" { 90.0 } else { 60.0 }),
                                ),
                                "countersink" => ("countersink", tool_angle_opt.unwrap_or(90.0)),
                                "drill" => (
                                    "drill",
                                    if crate::process_health::is_udrill_type(tool_type) {
                                        180.0
                                    } else {
                                        tool_angle_opt.unwrap_or(118.0)
                                    },
                                ),
                                "tap" => ("tap", 180.0),
                                "bore" => ("bore", 180.0),
                                "ream" => ("ream", 180.0),
                                _ => ("drill", tool_angle_opt.unwrap_or(118.0)),
                            };
                            let hole_dia = if op.kind == "tap" {
                                tool.get("spec")
                                    .and_then(EvalVal::as_str)
                                    .and_then(parse_iso_metric)
                                    .map(|(d, _)| d)
                                    .unwrap_or_else(|| q_or(tool.get("dia"), 6.0))
                            } else {
                                q_or(tool.get("dia"), 6.0)
                            };
                            let explicit_dref = if op.kind == "drill"
                                && matches!(tool_type, "twist_drill" | "u_drill" | "indexable_drill")
                            {
                                resolve_explicit_depth_ref(op, tool)
                            } else {
                                None
                            };
                            let tip_cone_h = if explicit_dref == Some(LatheDepthRef::FullDia)
                                && !crate::process_health::is_udrill_type(tool_type)
                            {
                                drill_point_cone_height_mm(hole_dia, tip_angle_deg)
                            } else {
                                0.0
                            };
                            let eff_depth = if tip_cone_h > 0.0 {
                                ((depth + tip_cone_h) * 1000.0).round() / 1000.0
                            } else {
                                depth
                            };
                            let z_bot_hole = z_top - eff_depth;
                            // Live-Z stepped drilling: when drilling inside an already-cleared pocket cavity,
                            // drop R-plane vertically to `cleared_floor + min(clearance_z, 1.5mm)` instead of
                            // slow-feeding through empty air from original `z_top`.
                            let live_z_top = if op.kind == "drill" {
                                crate::cycle_opt::cleared_drill_surface_z(
                                    &rest_stock,
                                    &pts,
                                    hole_dia,
                                    z_top,
                                    z_bot_hole,
                                )
                                .unwrap_or(z_top)
                            } else {
                                z_top
                            };
                            let r_plane = crate::cycle_opt::live_z_drill_r_plane(live_z_top, clearance_z);
                            let live_cycle_depth = (live_z_top - z_bot_hole).max(0.1);
                            let peck_mode = if ckind == "cycle_peck" {
                                let explicit_pm = crate::cycle_opt::parse_peck_mode_val(
                                    op.fields.get("peck_mode"),
                                )
                                .ok()
                                .flatten();
                                Some(crate::cycle_opt::resolve_peck_mode(
                                    explicit_pm,
                                    &prog.material,
                                    live_cycle_depth,
                                    hole_dia,
                                ))
                            } else {
                                None
                            };
                            let hole_ctx = crate::hole_opt::HoleClearanceContext::for_setup_at(
                                prog,
                                setup,
                                step.index,
                                op_idx_in_step,
                            );
                            let hop_plans = crate::hole_opt::plan_hole_hops(
                                &pts,
                                ckind == "cycle_tap",
                                &hole_ctx,
                                r_plane,
                                retract_z,
                                clearance_z,
                                hole_dia * 0.5,
                                Some(tool),
                            );
                            let prev_was_same_hole_cycle = ckind != "cycle_tap"
                                && moves.last().is_some_and(|m| {
                                    matches!(m.kind.as_str(), "cycle_drill" | "cycle_peck")
                                        && m.meta["return_plane"].as_str() != Some("G99")
                                        && m.step_index == step.index
                                        && m.step_title == step.title
                                });
                            if !prev_was_same_hole_cycle {
                                moves.push(Move { kind: "rapid".into(), z: Some(retract_z), ..base.clone() });
                            }
                            for (hole_idx, (px, py)) in pts.into_iter().enumerate() {
                                let hop = hop_plans[hole_idx];
                                if op.kind == "drill" {
                                    drilled_pilots.push((px, py, hole_dia, z_top, z_top - depth));
                                }
                                moves.push(Move { kind: "rapid".into(), x: Some(px), y: Some(py), ..base.clone() });
                                let mut hole_meta = json!({
                                    "z_top_mm": live_z_top,
                                    "r_plane_mm": r_plane,
                                    "depth_mm": live_cycle_depth,
                                    "peck_mm": peck,
                                    "retract_z_mm": retract_z,
                                    "return_plane": hop.return_mode.as_gcode(),
                                    "pitch_mm": pitch_opt,
                                    "dwell_seconds": if dwell_s > 0.0 { Some(dwell_s) } else { None },
                                    "cad_event": {
                                        "kind": "hole",
                                        "x": r2(px),
                                        "y": r2(py),
                                        "z_top": r2(z_top),
                                        "depth": r2(eff_depth),
                                        "dia": r2(hole_dia),
                                        "hole_kind": hole_kind,
                                        "tip_angle_deg": tip_angle_deg,
                                    }
                                });
                                if let Some(pm) = peck_mode {
                                    hole_meta["peck_mode"] = json!(pm.as_str());
                                }
                                if hop.next_hop_obstructed {
                                    hole_meta["next_hop_obstructed"] = json!(true);
                                }
                                if let Some(dref) = explicit_dref {
                                    hole_meta["depth_ref"] = json!(dref.as_str());
                                    hole_meta["nominal_depth_mm"] = json!(depth);
                                    if tip_cone_h > 0.0 {
                                        hole_meta["tip_cone_mm"] = json!((tip_cone_h * 1000.0).round() / 1000.0);
                                    }
                                }
                                moves.push(Move {
                                    kind: ckind.into(),
                                    x: Some(px),
                                    y: Some(py),
                                    z: Some(z_top - eff_depth),
                                    feed: Some(use_feed),
                                    feed_mode: Some("mm_min".into()),
                                    spindle_rpm: Some(rpm),
                                    meta: hole_meta,
                                    ..base.clone()
                                });
                                if hop.emit_retract_after {
                                    moves.push(Move { kind: "rapid".into(), z: Some(retract_z), ..base.clone() });
                                }
                            }
                            let last_was_g99 = hop_plans.last().is_some_and(|h| {
                                h.return_mode == crate::hole_opt::HoleReturnMode::LowPlaneG99
                            });
                            let next_is_same_hole_tool = ckind != "cycle_tap"
                                && !last_was_g99
                                && step.ops.get(end_idx).is_some_and(|nop| {
                                    matches!(
                                        nop.kind.as_str(),
                                        "spot_drill" | "drill" | "countersink" | "ream" | "bore"
                                    ) && nop.fields.get("tool").and_then(EvalVal::as_str)
                                        == Some(tool_name.as_str())
                                        && !crate::validator::is_orbital_countersink_op(nop, tool)
                                        && !crate::validator::is_helical_bore_op(nop, tool)
                                });
                            if !next_is_same_hole_tool {
                                moves.push(Move { kind: "rapid".into(), z: Some(retract_z), ..base.clone() });
                            }
                        }
                    }
                    "sampled_surface" | "raw_toolpath" => {
                        let op_retract = q_or(op.fields.get("retract_z"), retract_z).max(retract_z);
                        emit_raw_toolpath_moves(&mut moves, &base, op, feed, op_retract);
                        // Bug #6: Recognize full-top facing done via raw_toolpath/sampled_surface
                        // so Op 2 stock carryover accurately tracks removed_top_alw & cleared volume.
                        let tr = q_or(tool.get("dia"), 10.0) * 0.5;
                        let mut cut_z_min = f64::INFINITY;
                        let mut cut_z_max = f64::NEG_INFINITY;
                        let mut x_lo = f64::INFINITY;
                        let mut x_hi = f64::NEG_INFINITY;
                        let mut y_lo = f64::INFINITY;
                        let mut y_hi = f64::NEG_INFINITY;
                        let mut cur_x: Option<f64> = None;
                        let mut cur_y: Option<f64> = None;
                        let mut cur_z: Option<f64> = None;
                        for mv in &moves[op_moves_start..] {
                            let nx = mv.x.or(cur_x);
                            let ny = mv.y.or(cur_y);
                            let nz = mv.z.or(cur_z);
                            if matches!(mv.kind.as_str(), "linear" | "arc_cw" | "arc_ccw") {
                                let moved_xy = match (cur_x, cur_y, nx, ny) {
                                    (Some(px), Some(py), Some(qx), Some(qy)) => (qx - px).hypot(qy - py) > 0.5,
                                    _ => false,
                                };
                                if moved_xy {
                                    if let Some(z) = nz {
                                        cut_z_min = cut_z_min.min(z);
                                        cut_z_max = cut_z_max.max(z);
                                    }
                                    for x in [cur_x, nx].into_iter().flatten() {
                                        x_lo = x_lo.min(x);
                                        x_hi = x_hi.max(x);
                                    }
                                    for y in [cur_y, ny].into_iter().flatten() {
                                        y_lo = y_lo.min(y);
                                        y_hi = y_hi.max(y);
                                    }
                                }
                            }
                            cur_x = nx;
                            cur_y = ny;
                            cur_z = nz;
                        }
                        if cut_z_min.is_finite() {
                            let covers_top = x_lo.is_finite()
                                && x_lo - tr <= -sx * 0.5 + 1.0
                                && x_hi + tr >= sx * 0.5 - 1.0
                                && y_lo - tr <= -sy * 0.5 + 1.0
                                && y_hi + tr >= sy * 0.5 - 1.0;
                            let is_face_tool = tool.get("type").and_then(EvalVal::as_str) == Some("face_mill");
                            let raw_z_top = q_opt(op.fields.get("z_top"))
                                .or_else(|| {
                                    if is_face_tool || covers_top {
                                        op2_stock_clip.as_ref().and_then(|c| c.carried_top_z)
                                    } else {
                                        None
                                    }
                                })
                                .or_else(|| {
                                    q_opt(prog.stock.get("allowance_top"))
                                        .or_else(|| q_opt(prog.stock.get("allowance_face")))
                                })
                                .unwrap_or_else(|| cut_z_max.max(0.0));
                            let raw_z_bot = q_opt(op.fields.get("z_bottom")).unwrap_or(cut_z_min);
                            if (covers_top || is_face_tool) && raw_z_top > raw_z_bot + 1e-6 {
                                setup_face_from_max =
                                    Some(setup_face_from_max.map_or(raw_z_top, |p| p.max(raw_z_top)));
                                setup_face_to_min =
                                    Some(setup_face_to_min.map_or(raw_z_bot, |p| p.min(raw_z_bot)));
                            }
                            let z_hi = raw_z_top.max(cut_z_max).max(0.0);
                            crate::op2_stock_clip::record_mill3_outer_profile_moves(
                                tr * 2.0,
                                z_hi,
                                &moves[op_moves_start..],
                                (0.0, 0.0, retract_z),
                                &mut op2_extra_cleared,
                            );
                        }
                    }
                    "level_rough" | "surface_finish" => {
                        if op.fields.contains_key("moves") {
                            let op_retract = q_or(op.fields.get("retract_z"), retract_z).max(retract_z);
                            emit_raw_toolpath_moves(&mut moves, &base, op, feed, op_retract);
                        } else {
                            emit_level_rough_or_surface_finish(
                                &mut moves,
                                &base,
                                prog,
                                op,
                                tool,
                                sx,
                                sy,
                                retract_z,
                                clearance_z,
                                cut_dir,
                                feed,
                            );
                        }
                    }
                    _ => {}
                }

                // Track deepest emitted cutting Z in this setup (for Lean 4 SafetyGate plunge safety)
                if op_moves_start < moves.len() {
                    for mv in &moves[op_moves_start..] {
                        if matches!(
                            mv.kind.as_str(),
                            "linear"
                                | "arc_cw"
                                | "arc_ccw"
                                | "cycle_drill"
                                | "cycle_peck"
                                | "cycle_bore"
                                | "cycle_ream"
                                | "cycle_tap"
                        ) {
                            if let Some(z) = mv.z {
                                deepest_emitted_cut_z = deepest_emitted_cut_z.min(z);
                            }
                        }
                    }
                }

                // Update per-setup 2D remaining-stock tracker from actual emitted toolpath moves
                if matches!(
                    op.kind.as_str(),
                    "pocket" | "rest_pocket" | "profile_inside" | "slot" | "level_rough" | "drill" | "bore" | "circle_mill" | "ream"
                ) && op_moves_start < moves.len()
                {
                    let init_x = moves[..op_moves_start]
                        .iter()
                        .rev()
                        .find_map(|m| m.x)
                        .unwrap_or(0.0);
                    let init_y = moves[..op_moves_start]
                        .iter()
                        .rev()
                        .find_map(|m| m.y)
                        .unwrap_or(0.0);
                    let init_z = moves[..op_moves_start]
                        .iter()
                        .rev()
                        .find_map(|m| m.z)
                        .unwrap_or(retract_z);
                    let op_tdia = q_or(tool.get("dia"), 0.0);
                    let tip_ang = q_opt(tool.get("angle"));
                    let is_twist = tool.get("type").and_then(EvalVal::as_str) == Some("twist_drill");
                    rest_stock.record_op_moves(
                        op,
                        &tool_name,
                        op_tdia,
                        tip_ang,
                        is_twist,
                        &moves[op_moves_start..],
                        (init_x, init_y, init_z),
                    );
                } else if op.kind == "profile_outside" && op_moves_start < moves.len() {
                    let init_x = moves[..op_moves_start]
                        .iter()
                        .rev()
                        .find_map(|m| m.x)
                        .unwrap_or(0.0);
                    let init_y = moves[..op_moves_start]
                        .iter()
                        .rev()
                        .find_map(|m| m.y)
                        .unwrap_or(0.0);
                    let init_z = moves[..op_moves_start]
                        .iter()
                        .rev()
                        .find_map(|m| m.z)
                        .unwrap_or(retract_z);
                    let op_tdia = q_or(tool.get("dia"), 0.0);
                    let op_zt = q_or(op.fields.get("z_top"), 0.0);
                    crate::op2_stock_clip::record_mill3_outer_profile_moves(
                        op_tdia,
                        op_zt,
                        &moves[op_moves_start..],
                        (init_x, init_y, init_z),
                        &mut op2_extra_cleared,
                    );
                }

                // Phase 3 ball-end / bull-nose length_ref: ball_center Z shift (+R in programmed Z)
                if resolve_length_ref(tool) == MillLengthRef::BallCenter {
                    let ttype = tool.get("type").and_then(EvalVal::as_str).unwrap_or("");
                    let shift_r = if ttype == "ball_end_mill" {
                        q_or(tool.get("dia"), 10.0) * 0.5
                    } else if ttype == "bull_nose_end_mill" {
                        q_or(tool.get("tip_rad"), 0.0)
                    } else {
                        0.0
                    };
                    if shift_r > 1e-6 {
                        for mv in &mut moves[op_moves_start..] {
                            if matches!(mv.kind.as_str(), "rapid" | "linear" | "arc_cw" | "arc_ccw") {
                                if let Some(z) = mv.z {
                                    mv.z = Some(((z + shift_r) * 10000.0).round() / 10000.0);
                                }
                                let mut obj = match std::mem::take(&mut mv.meta) {
                                    serde_json::Value::Object(m) => m,
                                    _ => serde_json::Map::new(),
                                };
                                obj.insert("length_ref".into(), json!("ball_center"));
                                obj.insert("ball_center_shift_mm".into(), json!(shift_r));
                                mv.meta = serde_json::Value::Object(obj);
                            }
                        }
                    }
                }

                // Capture finish contour snapshot for explicit `probe_adjust` & inline `verify_size`
                if matches!(op.kind.as_str(), "profile_inside" | "profile_outside" | "pocket") {
                    let plunge_f = q_opt(op.fields.get("plunge_feed"))
                        .unwrap_or_else(|| (feed * 0.3).clamp(120.0, 500.0));
                    if let Some(snap) = crate::inprocess_probe::capture_contour_cut_snapshot(
                        op,
                        &moves[op_moves_start..],
                        &base,
                        &tool_name,
                        resolved_rpm,
                        last_coolant.as_deref(),
                        retract_z,
                        clearance_z,
                        plunge_f,
                    ) {
                        let key = snap.contour_name.clone();
                        contour_cut_snapshots.insert(key.clone(), snap);
                        if crate::inprocess_probe::has_inline_probe(op) {
                            let snap_clone = contour_cut_snapshots.get(&key).cloned();
                            let mut pctx = crate::inprocess_probe::ProbeCompileCtx {
                                prog,
                                setup,
                                moves: &mut moves,
                                tools_used: &mut tools_used,
                                active_tool: &mut active_tool,
                                last_spindle_rpm: &mut last_spindle_rpm,
                                last_coolant: &mut last_coolant,
                                at_z_home: &mut at_z_home,
                                retract_z,
                                clearance_z,
                                has_probe,
                                setup_uses_g68,
                                loop_counter: &mut inprocess_probe_loop_counter,
                                snapshots: &contour_cut_snapshots,
                            };
                            crate::inprocess_probe::maybe_compile_inline_probe(
                                op,
                                snap_clone.as_ref(),
                                &base,
                                &mut pctx,
                            );
                        }
                    }
                }

                // Issue #46 #3: Register this op's split `profile_outside` clusters into the
                // active cross-op region-first buffer so consecutive same-tool/contour/stage ops
                // finish each side completely before jumping to the opposite side.
                if let Some(key) = op_cross_profile_key {
                    if !cur_op_split_profile_ranges.is_empty() {
                        let entry = CrossOpProfileOpEntry {
                            op_rpm: resolved_rpm,
                            spindle_base: base.clone(),
                            clusters: cur_op_split_profile_ranges,
                        };
                        if let Some(ref mut run) = cross_op_profile_run {
                            if run.key == key {
                                run.ops.push(entry);
                            } else {
                                flush_cross_op_profile_run(&mut cross_op_profile_run, &mut moves, &mut last_spindle_rpm);
                                cross_op_profile_run = Some(CrossOpProfileRun {
                                    key,
                                    initial_rpm: resolved_rpm,
                                    ops: vec![entry],
                                });
                            }
                        } else {
                            cross_op_profile_run = Some(CrossOpProfileRun {
                                key,
                                initial_rpm: resolved_rpm,
                                ops: vec![entry],
                            });
                        }
                    } else {
                        flush_cross_op_profile_run(&mut cross_op_profile_run, &mut moves, &mut last_spindle_rpm);
                    }
                }
            }
            if step_already_done {
                flush_cross_op_profile_run(&mut cross_op_profile_run, &mut moves, &mut last_spindle_rpm);
                for mv in &mut moves[step_moves_start..] {
                    if let Some(obj) = mv.meta.as_object_mut() {
                        obj.insert("already_done".into(), json!(true));
                    } else {
                        mv.meta = json!({ "already_done": true });
                    }
                }
            }
            prev_step_already_done = step_already_done;
        }
        flush_cross_op_profile_run(&mut cross_op_profile_run, &mut moves, &mut last_spindle_rpm);

        if !moves.is_empty() && any_active_step {
            let tail = Move {
                setup_title: setup.title.clone(),
                step_index: setup.steps.last().map(|s| s.index).unwrap_or(0),
                step_title: setup.steps.last().map(|s| s.title.clone()).unwrap_or_default(),
                op_kind: "setup_end".into(),
                source_line: setup.span.line,
                ..Default::default()
            };
            moves.push(Move { kind: "coolant".into(), coolant: Some("off".into()), ..tail.clone() });
            moves.push(Move { kind: "rapid".into(), z: Some(retract_z), ..tail.clone() });
            if setup_uses_g68 {
                moves.push(Move { kind: "g69_cancel".into(), ..tail.clone() });
            }
            moves.push(Move { kind: "spindle".into(), spindle_dir: Some("stop".into()), ..tail });
        }

        let g52_shift = extract_xyz_tuple(
            setup
                .datum
                .get("g52_shift")
                .or_else(|| setup.datum.get("shift")),
        );
        let mut datum_comments = extract_string_list(
            setup
                .datum
                .get("instructions")
                .or_else(|| setup.datum.get("notes")),
        );
        if !side_reorient_header_notes.is_empty() {
            datum_comments.extend(side_reorient_header_notes);
        }
        if datum_frame.is_rough_visual() || datum_frame.is_corner() {
            let corner_notes = datum_frame.header_comments(&setup_work_offset);
            datum_comments.extend(corner_notes.iter().cloned());
            if datum_frame.is_rough_visual() {
                let first_is_pause = moves.first().is_some_and(|m| m.kind == "pause");
                if first_is_pause {
                    if let Some(first_mv) = moves.first_mut() {
                        let mut existing: Vec<serde_json::Value> = first_mv
                            .meta
                            .get("checklist")
                            .and_then(|v| v.as_array())
                            .cloned()
                            .unwrap_or_default();
                        let mut combined: Vec<serde_json::Value> = corner_notes
                            .iter()
                            .map(|s| json!(s))
                            .collect();
                        combined.append(&mut existing);
                        if let Some(obj) = first_mv.meta.as_object_mut() {
                            obj.insert("checklist".into(), serde_json::Value::Array(combined));
                        }
                    }
                } else if !moves.is_empty() {
                    let pause_mv = Move {
                        kind: "pause".into(),
                        meta: json!({
                            "reason": format!(
                                "ROUGH VISUAL CORNER PICKUP (+/-{:.1}MM)",
                                visual_margin_mm
                            ),
                            "checklist": corner_notes,
                        }),
                        setup_title: setup.title.clone(),
                        step_index: 0,
                        step_title: format!("Setup {} Pre-Cut Checklist", setup.index),
                        op_kind: "pause".into(),
                        source_line: setup.span.line,
                        ..Default::default()
                    };
                    moves.insert(0, pause_mv);
                }
            }
        }
        if uses_phase3_ref {
            let x0 = setup
                .datum
                .get("x_zero")
                .and_then(EvalVal::as_str)
                .unwrap_or(datum_frame.x_zero.canonical_str());
            let y0 = setup
                .datum
                .get("y_zero")
                .and_then(EvalVal::as_str)
                .unwrap_or(datum_frame.y_zero.canonical_str());
            let z0 = setup
                .datum
                .get("z_zero")
                .or_else(|| setup.datum.get("z0"))
                .and_then(EvalVal::as_str)
                .unwrap_or("top_of_part");
            datum_comments.push(format!(
                "REF: DATUM {setup_work_offset} | X0={} Y0={} Z0={}",
                x0.to_ascii_uppercase(),
                y0.to_ascii_uppercase(),
                z0.to_ascii_uppercase()
            ));
        }
        if let Some(note) = setup
            .workholding
            .get("_ms_stage_filter_note")
            .and_then(EvalVal::as_str)
        {
            datum_comments.push(note.to_ascii_uppercase());
        }
        let mut soft_jaw = extract_soft_jaw_spec(prog, setup, retract_z, clearance_z);
        for (k, (dx, dy)) in cur_setup_datums {
            published_datum_xy.insert(k, (cur_rot, dx, dy));
        }
        for (k, (x0, x1, y0, y1)) in cur_setup_datum_bounds {
            published_datum_bounds.insert(k, (cur_rot, x0, x1, y0, y1));
        }

        let mut removed_top_alw = match (setup_face_from_max, setup_face_to_min) {
            (Some(fz), Some(tz)) if fz > tz => fz - tz,
            _ => 0.0,
        };
        let mut effective_local_stock_z = sz_local;
        let mut effective_faced_to_z = setup_face_to_min;
        let mut setup_cleared = rest_stock.records;
        setup_cleared.extend(op2_extra_cleared);
        // Carry forward prior facing & thickness removal across multi-setup chains (Bug #6)
        if let Some(ref clip) = op2_stock_clip {
            if let Some(prev) = prev_mill3_stock.get(&clip.from_setup) {
                if crate::motion::is_same_axis(&prev.orientation, &setup.orientation) {
                    if prev.local_stock_z > 0.5 {
                        effective_local_stock_z = prev.local_stock_z;
                    }
                    let extra_removed = match (prev.faced_to_z, setup_face_to_min) {
                        (Some(prev_tz), Some(cur_tz)) if cur_tz < prev_tz - 1e-6 => prev_tz - cur_tz,
                        (None, _) => removed_top_alw,
                        _ => 0.0,
                    };
                    removed_top_alw = prev.removed_top_alw + extra_removed;
                    effective_faced_to_z = match (prev.faced_to_z, setup_face_to_min) {
                        (Some(a), Some(b)) => Some(a.min(b)),
                        (Some(a), None) => Some(a),
                        (None, b) => b,
                    };
                    setup_cleared.extend(clip.cleared_records.iter().cloned());
                } else if crate::motion::is_opposite_axis(&prev.orientation, &setup.orientation) {
                    let prev_z = if prev.local_stock_z > 0.5 {
                        prev.local_stock_z
                    } else {
                        sz_local
                    };
                    effective_local_stock_z = (prev_z - prev.removed_top_alw).max(0.0);
                    setup_cleared.extend(clip.cleared_records.iter().cloned());
                }
            }
        }
        let setup_z_zero_mode = setup
            .datum
            .get("z_zero")
            .or_else(|| setup.datum.get("z0"))
            .and_then(EvalVal::as_str)
            .unwrap_or("")
            .trim()
            .to_ascii_lowercase();
        prev_mill3_stock.insert(
            setup.index,
            crate::op2_stock_clip::Mill3SetupStockState {
                setup_index: setup.index,
                orientation: setup.orientation.clone(),
                rot: cur_rot,
                local_stock_z: effective_local_stock_z,
                z_zero_mode: setup_z_zero_mode,
                removed_top_alw,
                faced_to_z: effective_faced_to_z,
                cleared_records: setup_cleared,
            },
        );
        if trimmed_face_rim.is_none() {
            let mut full_fz: Option<f64> = q_opt(setup.workholding.get("_ms_max_initial_stock_z"))
                .filter(|&z| z > 0.0);
            let mut full_tz: Option<f64> = None;
            for st in &setup.steps {
                for op in &st.ops {
                    if op.kind == "face_mill"
                        && op.fields.get("boundary").is_none()
                        && op.fields.get("contour").is_none()
                    {
                        let op_fz = q_opt(op.fields.get("from_z"));
                        let op_tz = q_or(op.fields.get("to_z"), 0.0);
                        if let Some(EvalVal::List(stage_items)) = op.fields.get("stage_z") {
                            for it in stage_items {
                                if let EvalVal::Call { kwargs, .. } = it {
                                    if kwargs.get("skip").and_then(EvalVal::as_bool).unwrap_or(false) {
                                        if let Some(az) = q_opt(kwargs.get("already_at_z")) {
                                            full_tz = Some(full_tz.map_or(az, |p| p.min(az)));
                                        }
                                    } else {
                                        let sfz = q_opt(kwargs.get("from_z")).or(op_fz).unwrap_or(0.0);
                                        let stz = q_opt(kwargs.get("to_z")).unwrap_or(op_tz);
                                        if sfz > stz + 1e-6 {
                                            full_fz = Some(full_fz.map_or(sfz, |p| p.max(sfz)));
                                            full_tz = Some(full_tz.map_or(stz, |p| p.min(stz)));
                                        }
                                    }
                                }
                            }
                        } else if let Some(fz) = op_fz {
                            if fz > op_tz + 1e-6 {
                                full_fz = Some(full_fz.map_or(fz, |p| p.max(fz)));
                                full_tz = Some(full_tz.map_or(op_tz, |p| p.min(op_tz)));
                            }
                        }
                    }
                }
            }
            if let (Some(hi), Some(lo)) = (full_fz, full_tz) {
                let up_idx = face_axis_idx(setup_fmap.up);
                faced_by_face[up_idx] += (hi - lo).max(0.0);
            }
        }
        machined_faces.entry(declared_axis).or_insert(setup.index);

        enforce_setup_rapid_plunge_safety(&mut moves, retract_z, clearance_z, initial_deepest_cut_z);

        // Carve this setup's internal stock-center cuts into the unified 3D IPW block so
        // downstream 90° side-rotated setups know every cavity, notch, and slot already removed.
        if let (Some(vb), Some(frame)) = (ipw_vol_block.as_mut(), ipw_vol_frame) {
            vb.carve_setup_moves(&frame, &moves, &prog.tools);
        }

        // Apply native corner G54/G55 XY origin shift (no-op when stock_center).
        if datum_frame.is_shifted() {
            for mv in &mut moves {
                datum_frame.shift_move_in_place(mv);
            }
            if let Some(ref mut sj) = soft_jaw {
                for pt in &mut sj.pocket_points {
                    pt.0 += datum_frame.shift_x;
                    pt.1 += datum_frame.shift_y;
                }
            }
        }

        let setup_station_order = if multi_work_offsets.len() >= crate::datum_frame::MIN_MULTI_VISE_STATIONS {
            let single_tc = moves.iter().filter(|m| m.kind == "tool_change").count();
            let expanded_moves = expand_setup_multi_vise(
                &moves,
                &multi_work_offsets,
                station_order,
                retract_z,
                clearance_z,
            );
            let actual_tc = expanded_moves.iter().filter(|m| m.kind == "tool_change").count();
            let by_station_tc = if single_tc <= 1 {
                single_tc
            } else {
                let first_t = moves
                    .iter()
                    .find(|m| m.kind == "tool_change")
                    .and_then(|m| m.tool_name.as_deref());
                let last_t = moves
                    .iter()
                    .rev()
                    .find(|m| m.kind == "tool_change")
                    .and_then(|m| m.tool_name.as_deref());
                if first_t.is_some() && first_t == last_t {
                    single_tc + (multi_work_offsets.len() - 1) * single_tc.saturating_sub(1)
                } else {
                    single_tc * multi_work_offsets.len()
                }
            };
            let saved_tc = by_station_tc.saturating_sub(actual_tc);
            let stations_line = format!("MULTI-VISE STATIONS: {}", multi_work_offsets.join(", "));
            let summary_line = match station_order {
                crate::datum_frame::StationOrder::ByTool => {
                    let plural = if saved_tc == 1 { "TOOL CHANGE" } else { "TOOL CHANGES" };
                    format!(
                        "MULTI-VISE: {} STATIONS, BY_TOOL SHARING, {} {} SAVED",
                        multi_work_offsets.len(),
                        saved_tc,
                        plural
                    )
                }
                crate::datum_frame::StationOrder::ByStation => {
                    format!(
                        "MULTI-VISE: {} STATIONS, BY_STATION ORDER",
                        multi_work_offsets.len()
                    )
                }
            };
            datum_comments.insert(0, summary_line);
            datum_comments.insert(0, stations_line);
            moves = expanded_moves;
            Some(station_order.as_str().to_string())
        } else {
            None
        };

        setups.push(SetupMotion {
            index: setup.index,
            title: setup.title.clone(),
            orientation: setup.orientation.clone(),
            work_offset: setup_work_offset,
            work_offsets: multi_work_offsets,
            station_order: setup_station_order,
            g52_shift,
            datum_comments,
            soft_jaw,
            flipped: false,
            setup_pause: None,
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

#[derive(Debug, Clone)]
enum MultiViseUnit {
    Barrier {
        pre_shutdown: Vec<Move>,
        moves: Vec<Move>,
    },
    ToolBlock {
        pre_shutdown: Vec<Move>,
        tool_change_seq: Vec<Move>,
        initial_spindle: Option<Move>,
        initial_coolant: Option<Move>,
        cuts: Vec<Move>,
        tool_name: Option<String>,
    },
}

fn is_shutdown_move(mv: &Move) -> bool {
    (mv.kind == "coolant" && mv.coolant.as_deref() == Some("off"))
        || (mv.kind == "spindle" && mv.spindle_dir.as_deref() == Some("stop"))
        || (mv.kind == "rapid" && mv.x.is_none() && mv.y.is_none() && mv.z.is_some())
}

fn is_unit_boundary_after_shutdown(moves: &[Move], idx: usize) -> Option<usize> {
    let mut k = idx;
    while k < moves.len() && is_shutdown_move(&moves[k]) {
        k += 1;
    }
    if k < moves.len() {
        let next = &moves[k];
        let is_boundary = matches!(
            next.kind.as_str(),
            "tool_change" | "pause" | "optional_stop" | "check_tool" | "inprocess_probe"
        ) || (next.kind == "g69_cancel"
            && moves.get(k + 1).is_some_and(|m| m.kind == "tool_change"));
        if is_boundary {
            return Some(k);
        }
    }
    None
}

fn update_motion_tracking(
    mv: &Move,
    retract_z: f64,
    clearance_z: f64,
    cur_z: &mut f64,
    cur_rpm: &mut Option<f64>,
    cur_coolant: &mut Option<String>,
    loaded_tool: &mut Option<String>,
) {
    match mv.kind.as_str() {
        "tool_change" => {
            *loaded_tool = mv.tool_name.clone();
            *cur_rpm = None;
            *cur_coolant = None;
            *cur_z = retract_z;
        }
        "pause" => {
            *cur_rpm = None;
            *cur_coolant = None;
            *cur_z = retract_z;
        }
        "spindle" => {
            if mv.spindle_dir.as_deref() == Some("stop") {
                *cur_rpm = None;
            } else if let Some(rpm) = mv.spindle_rpm {
                *cur_rpm = Some(rpm);
            }
        }
        "coolant" => {
            if mv.coolant.as_deref() == Some("off") {
                *cur_coolant = None;
            } else if let Some(ref c) = mv.coolant {
                *cur_coolant = Some(c.clone());
            }
        }
        "rapid" | "linear" | "arc_cw" | "arc_ccw" => {
            if let Some(z) = mv.z {
                *cur_z = z;
            }
        }
        "cycle_drill" | "cycle_peck" => {
            let use_g99 = mv.meta["return_plane"].as_str() == Some("G99");
            *cur_z = if use_g99 {
                mv.meta["r_plane_mm"].as_f64().unwrap_or(clearance_z)
            } else {
                mv.meta["retract_z_mm"].as_f64().unwrap_or(retract_z)
            };
        }
        "cycle_tap" => {
            *cur_z = mv.meta["r_plane_mm"].as_f64().unwrap_or(clearance_z);
        }
        _ => {}
    }
}

fn make_work_offset_switch_move(
    target_wo: &str,
    station_index_1based: usize,
    station_count: usize,
    template: &Move,
) -> Move {
    Move {
        kind: "work_offset_switch".into(),
        work_offset: Some(target_wo.to_string()),
        meta: json!({
            "work_offset": target_wo,
            "station_index": station_index_1based,
            "station_count": station_count,
        }),
        setup_title: template.setup_title.clone(),
        step_index: template.step_index,
        step_title: template.step_title.clone(),
        op_kind: "work_offset_switch".into(),
        source_line: template.source_line,
        ..Default::default()
    }
}

fn with_wo(mv: &Move, wo: &str) -> Move {
    let mut c = mv.clone();
    c.work_offset = Some(wo.to_string());
    c
}

fn decompose_single_station_moves(body: &[Move]) -> Vec<MultiViseUnit> {
    let mut units = Vec::new();
    let mut i = 0usize;

    while i < body.len() {
        let mut pre_shutdown = Vec::new();
        if let Some(boundary) = is_unit_boundary_after_shutdown(body, i) {
            if boundary > i {
                pre_shutdown.extend_from_slice(&body[i..boundary]);
                i = boundary;
            }
        }
        if i >= body.len() {
            if !pre_shutdown.is_empty() {
                units.push(MultiViseUnit::Barrier {
                    pre_shutdown: Vec::new(),
                    moves: pre_shutdown,
                });
            }
            break;
        }

        // Single-move or paired barriers: pause, optional_stop, check_tool, inprocess_probe..end
        if matches!(body[i].kind.as_str(), "pause" | "optional_stop" | "check_tool") {
            units.push(MultiViseUnit::Barrier {
                pre_shutdown,
                moves: vec![body[i].clone()],
            });
            i += 1;
            continue;
        }
        if body[i].kind == "inprocess_probe" {
            let mut bmoves = vec![body[i].clone()];
            i += 1;
            while i < body.len() {
                let is_end = body[i].kind == "inprocess_probe_end";
                bmoves.push(body[i].clone());
                i += 1;
                if is_end {
                    break;
                }
            }
            units.push(MultiViseUnit::Barrier {
                pre_shutdown,
                moves: bmoves,
            });
            continue;
        }

        // Tool block (either starts with [g69_cancel?, tool_change, g68_restore?] or continues
        // directly after a pause/barrier with the already-loaded tool).
        let mut tool_change_seq = Vec::new();
        let mut tool_name: Option<String> = None;
        if body[i].kind == "g69_cancel"
            && body.get(i + 1).is_some_and(|m| m.kind == "tool_change")
        {
            tool_change_seq.push(body[i].clone());
            i += 1;
        }
        if i < body.len() && body[i].kind == "tool_change" {
            tool_name = body[i].tool_name.clone();
            tool_change_seq.push(body[i].clone());
            i += 1;
            if i < body.len() && body[i].kind == "g68_restore" {
                tool_change_seq.push(body[i].clone());
                i += 1;
            }
        }

        let mut initial_spindle: Option<Move> = None;
        let mut initial_coolant: Option<Move> = None;
        if i < body.len()
            && body[i].kind == "spindle"
            && body[i].spindle_dir.as_deref() != Some("stop")
        {
            initial_spindle = Some(body[i].clone());
            i += 1;
        }
        if i < body.len()
            && body[i].kind == "coolant"
            && body[i].coolant.as_deref() != Some("off")
        {
            initial_coolant = Some(body[i].clone());
            i += 1;
        }

        let mut cuts = Vec::new();
        let mut has_probe = false;
        while i < body.len() {
            if is_unit_boundary_after_shutdown(body, i).is_some() {
                break;
            }
            if body[i].kind == "probe" {
                has_probe = true;
            }
            if tool_name.is_none() && body[i].tool_name.is_some() {
                tool_name = body[i].tool_name.clone();
            }
            cuts.push(body[i].clone());
            i += 1;
        }

        // Touch-probe sequences (e.g., locate_datum auto-probe) stay as atomic barriers so
        // probing order is never split across cutting tools.
        if has_probe {
            let mut bmoves = tool_change_seq;
            if let Some(s) = initial_spindle {
                bmoves.push(s);
            }
            if let Some(c) = initial_coolant {
                bmoves.push(c);
            }
            bmoves.extend(cuts);
            units.push(MultiViseUnit::Barrier {
                pre_shutdown,
                moves: bmoves,
            });
        } else {
            units.push(MultiViseUnit::ToolBlock {
                pre_shutdown,
                tool_change_seq,
                initial_spindle,
                initial_coolant,
                cuts,
                tool_name,
            });
        }
    }

    units
}

/// Expand a single-station `mill_3axis` move list across 2..=6 work offsets (`G54`..`G59` / `G54.1 P1`..`P6`)
/// in either `ByTool` (tool-sharing across all stations before tool change) or `ByStation` order.
fn expand_setup_multi_vise(
    single_moves: &[Move],
    stations: &[String],
    order: crate::datum_frame::StationOrder,
    retract_z: f64,
    clearance_z: f64,
) -> Vec<Move> {
    if stations.len() < crate::datum_frame::MIN_MULTI_VISE_STATIONS || single_moves.is_empty() {
        return single_moves.to_vec();
    }

    let first_setup_end = single_moves
        .iter()
        .position(|m| m.op_kind == "setup_end")
        .unwrap_or(single_moves.len());
    let (pre_end, tail_moves) = single_moves.split_at(first_setup_end);

    let leading_pause_count = pre_end
        .iter()
        .take_while(|m| m.kind == "pause")
        .count();
    let (leading_pauses, body) = pre_end.split_at(leading_pause_count);

    let units = decompose_single_station_moves(body);
    let mut out: Vec<Move> = Vec::with_capacity(single_moves.len() * stations.len() + stations.len() * 8);

    let first_wo = &stations[0];
    let mut active_wo = first_wo.clone();
    let mut cur_z = retract_z;
    let mut cur_rpm: Option<f64> = None;
    let mut cur_coolant: Option<String> = None;
    let mut loaded_tool: Option<String> = None;

    for pm in leading_pauses {
        let m = with_wo(pm, &active_wo);
        update_motion_tracking(
            &m,
            retract_z,
            clearance_z,
            &mut cur_z,
            &mut cur_rpm,
            &mut cur_coolant,
            &mut loaded_tool,
        );
        out.push(m);
    }

    let ensure_retract = |out: &mut Vec<Move>, cur_z: &mut f64, active_wo: &str, tpl: &Move| {
        if *cur_z < retract_z - 1e-4 {
            out.push(Move {
                kind: "rapid".into(),
                z: Some(retract_z),
                work_offset: Some(active_wo.to_string()),
                tool_name: tpl.tool_name.clone(),
                setup_title: tpl.setup_title.clone(),
                step_index: tpl.step_index,
                step_title: tpl.step_title.clone(),
                op_kind: tpl.op_kind.clone(),
                source_line: tpl.source_line,
                ..Default::default()
            });
            *cur_z = retract_z;
        }
    };

    match order {
        crate::datum_frame::StationOrder::ByTool => {
            for unit in &units {
                match unit {
                    MultiViseUnit::Barrier { pre_shutdown, moves } => {
                        for mv in pre_shutdown {
                            let m = with_wo(mv, &active_wo);
                            update_motion_tracking(
                                &m,
                                retract_z,
                                clearance_z,
                                &mut cur_z,
                                &mut cur_rpm,
                                &mut cur_coolant,
                                &mut loaded_tool,
                            );
                            out.push(m);
                        }
                        for mv in moves {
                            let m = with_wo(mv, &active_wo);
                            update_motion_tracking(
                                &m,
                                retract_z,
                                clearance_z,
                                &mut cur_z,
                                &mut cur_rpm,
                                &mut cur_coolant,
                                &mut loaded_tool,
                            );
                            out.push(m);
                        }
                    }
                    MultiViseUnit::ToolBlock {
                        pre_shutdown,
                        tool_change_seq,
                        initial_spindle,
                        initial_coolant,
                        cuts,
                        ..
                    } => {
                        for mv in pre_shutdown {
                            let m = with_wo(mv, &active_wo);
                            update_motion_tracking(
                                &m,
                                retract_z,
                                clearance_z,
                                &mut cur_z,
                                &mut cur_rpm,
                                &mut cur_coolant,
                                &mut loaded_tool,
                            );
                            out.push(m);
                        }
                        for mv in tool_change_seq {
                            let m = with_wo(mv, &active_wo);
                            update_motion_tracking(
                                &m,
                                retract_z,
                                clearance_z,
                                &mut cur_z,
                                &mut cur_rpm,
                                &mut cur_coolant,
                                &mut loaded_tool,
                            );
                            out.push(m);
                        }

                        let tpl = cuts
                            .first()
                            .or_else(|| tool_change_seq.last())
                            .or(initial_spindle.as_ref())
                            .or(initial_coolant.as_ref())
                            .unwrap_or(&single_moves[0]);

                        if active_wo != *first_wo {
                            ensure_retract(&mut out, &mut cur_z, &active_wo, tpl);
                            out.push(make_work_offset_switch_move(
                                first_wo,
                                1,
                                stations.len(),
                                tpl,
                            ));
                            active_wo = first_wo.clone();
                        }

                        if let Some(ref sp) = initial_spindle {
                            if cur_rpm.is_none_or(|r| {
                                sp.spindle_rpm.is_some_and(|nr| (r - nr).abs() > 0.5)
                            }) {
                                let m = with_wo(sp, &active_wo);
                                update_motion_tracking(
                                    &m,
                                    retract_z,
                                    clearance_z,
                                    &mut cur_z,
                                    &mut cur_rpm,
                                    &mut cur_coolant,
                                    &mut loaded_tool,
                                );
                                out.push(m);
                            }
                        }
                        if let Some(ref cl) = initial_coolant {
                            if cur_coolant != cl.coolant {
                                let m = with_wo(cl, &active_wo);
                                update_motion_tracking(
                                    &m,
                                    retract_z,
                                    clearance_z,
                                    &mut cur_z,
                                    &mut cur_rpm,
                                    &mut cur_coolant,
                                    &mut loaded_tool,
                                );
                                out.push(m);
                            }
                        }

                        for (st_i, st_wo) in stations.iter().enumerate() {
                            if st_i > 0 {
                                ensure_retract(&mut out, &mut cur_z, &active_wo, tpl);
                                if active_wo != *st_wo {
                                    out.push(make_work_offset_switch_move(
                                        st_wo,
                                        st_i + 1,
                                        stations.len(),
                                        tpl,
                                    ));
                                    active_wo = st_wo.clone();
                                }
                                if let Some(ref sp) = initial_spindle {
                                    if cur_rpm.is_none_or(|r| {
                                        sp.spindle_rpm.is_some_and(|nr| (r - nr).abs() > 0.5)
                                    }) {
                                        let m = with_wo(sp, &active_wo);
                                        update_motion_tracking(
                                            &m,
                                            retract_z,
                                            clearance_z,
                                            &mut cur_z,
                                            &mut cur_rpm,
                                            &mut cur_coolant,
                                            &mut loaded_tool,
                                        );
                                        out.push(m);
                                    }
                                }
                                if let Some(ref cl) = initial_coolant {
                                    if cur_coolant != cl.coolant {
                                        let m = with_wo(cl, &active_wo);
                                        update_motion_tracking(
                                            &m,
                                            retract_z,
                                            clearance_z,
                                            &mut cur_z,
                                            &mut cur_rpm,
                                            &mut cur_coolant,
                                            &mut loaded_tool,
                                        );
                                        out.push(m);
                                    }
                                }
                            }
                            for mv in cuts {
                                let m = with_wo(mv, st_wo);
                                update_motion_tracking(
                                    &m,
                                    retract_z,
                                    clearance_z,
                                    &mut cur_z,
                                    &mut cur_rpm,
                                    &mut cur_coolant,
                                    &mut loaded_tool,
                                );
                                out.push(m);
                            }
                        }
                    }
                }
            }
        }
        crate::datum_frame::StationOrder::ByStation => {
            for (st_i, st_wo) in stations.iter().enumerate() {
                for (u_idx, unit) in units.iter().enumerate() {
                    match unit {
                        MultiViseUnit::Barrier { pre_shutdown, moves } => {
                            if u_idx == 0 && st_i > 0 && active_wo != *st_wo {
                                let tpl = moves.first().unwrap_or(&single_moves[0]);
                                ensure_retract(&mut out, &mut cur_z, &active_wo, tpl);
                                out.push(make_work_offset_switch_move(
                                    st_wo,
                                    st_i + 1,
                                    stations.len(),
                                    tpl,
                                ));
                                active_wo = st_wo.clone();
                            }
                            for mv in pre_shutdown {
                                let m = with_wo(mv, &active_wo);
                                update_motion_tracking(
                                    &m,
                                    retract_z,
                                    clearance_z,
                                    &mut cur_z,
                                    &mut cur_rpm,
                                    &mut cur_coolant,
                                    &mut loaded_tool,
                                );
                                out.push(m);
                            }
                            for mv in moves {
                                let mut m = with_wo(mv, &active_wo);
                                if m.op_kind == "clamp_swap" && active_wo != *first_wo {
                                    if let Some(arr) = m.meta.get_mut("checklist").and_then(|v| v.as_array_mut()) {
                                        let from_pat = format!("locked on {first_wo})");
                                        let to_pat = format!("locked on {active_wo})");
                                        for item in arr.iter_mut() {
                                            if let Some(s) = item.as_str() {
                                                if s.contains(&from_pat) {
                                                    *item = serde_json::Value::String(s.replace(&from_pat, &to_pat));
                                                }
                                            }
                                        }
                                    }
                                }
                                update_motion_tracking(
                                    &m,
                                    retract_z,
                                    clearance_z,
                                    &mut cur_z,
                                    &mut cur_rpm,
                                    &mut cur_coolant,
                                    &mut loaded_tool,
                                );
                                out.push(m);
                            }
                        }
                        MultiViseUnit::ToolBlock {
                            pre_shutdown,
                            tool_change_seq,
                            initial_spindle,
                            initial_coolant,
                            cuts,
                            tool_name,
                        } => {
                            let tpl = cuts
                                .first()
                                .or_else(|| tool_change_seq.last())
                                .or(initial_spindle.as_ref())
                                .or(initial_coolant.as_ref())
                                .unwrap_or(&single_moves[0]);

                            if u_idx == 0 && st_i > 0 {
                                let needs_tool_change =
                                    !tool_change_seq.is_empty() && loaded_tool != *tool_name;
                                if needs_tool_change {
                                    // Shutdown previous station's tool cleanly before switching to Tool 1
                                    if cur_coolant.is_some() {
                                        let m = Move {
                                            kind: "coolant".into(),
                                            coolant: Some("off".into()),
                                            work_offset: Some(active_wo.clone()),
                                            setup_title: tpl.setup_title.clone(),
                                            step_index: tpl.step_index,
                                            step_title: tpl.step_title.clone(),
                                            op_kind: tpl.op_kind.clone(),
                                            source_line: tpl.source_line,
                                            ..Default::default()
                                        };
                                        update_motion_tracking(
                                            &m,
                                            retract_z,
                                            clearance_z,
                                            &mut cur_z,
                                            &mut cur_rpm,
                                            &mut cur_coolant,
                                            &mut loaded_tool,
                                        );
                                        out.push(m);
                                    }
                                    ensure_retract(&mut out, &mut cur_z, &active_wo, tpl);
                                    if cur_rpm.is_some() {
                                        let m = Move {
                                            kind: "spindle".into(),
                                            spindle_dir: Some("stop".into()),
                                            work_offset: Some(active_wo.clone()),
                                            setup_title: tpl.setup_title.clone(),
                                            step_index: tpl.step_index,
                                            step_title: tpl.step_title.clone(),
                                            op_kind: tpl.op_kind.clone(),
                                            source_line: tpl.source_line,
                                            ..Default::default()
                                        };
                                        update_motion_tracking(
                                            &m,
                                            retract_z,
                                            clearance_z,
                                            &mut cur_z,
                                            &mut cur_rpm,
                                            &mut cur_coolant,
                                            &mut loaded_tool,
                                        );
                                        out.push(m);
                                    }
                                    for mv in tool_change_seq {
                                        let m = with_wo(mv, &active_wo);
                                        update_motion_tracking(
                                            &m,
                                            retract_z,
                                            clearance_z,
                                            &mut cur_z,
                                            &mut cur_rpm,
                                            &mut cur_coolant,
                                            &mut loaded_tool,
                                        );
                                        out.push(m);
                                    }
                                    if active_wo != *st_wo {
                                        out.push(make_work_offset_switch_move(
                                            st_wo,
                                            st_i + 1,
                                            stations.len(),
                                            tpl,
                                        ));
                                        active_wo = st_wo.clone();
                                    }
                                } else {
                                    // Same tool already loaded: retract safely and switch station
                                    ensure_retract(&mut out, &mut cur_z, &active_wo, tpl);
                                    if active_wo != *st_wo {
                                        out.push(make_work_offset_switch_move(
                                            st_wo,
                                            st_i + 1,
                                            stations.len(),
                                            tpl,
                                        ));
                                        active_wo = st_wo.clone();
                                    }
                                }
                            } else {
                                for mv in pre_shutdown {
                                    let m = with_wo(mv, &active_wo);
                                    update_motion_tracking(
                                        &m,
                                        retract_z,
                                        clearance_z,
                                        &mut cur_z,
                                        &mut cur_rpm,
                                        &mut cur_coolant,
                                        &mut loaded_tool,
                                    );
                                    out.push(m);
                                }
                                for mv in tool_change_seq {
                                    let m = with_wo(mv, &active_wo);
                                    update_motion_tracking(
                                        &m,
                                        retract_z,
                                        clearance_z,
                                        &mut cur_z,
                                        &mut cur_rpm,
                                        &mut cur_coolant,
                                        &mut loaded_tool,
                                    );
                                    out.push(m);
                                }
                            }

                            if let Some(ref sp) = initial_spindle {
                                if cur_rpm.is_none_or(|r| {
                                    sp.spindle_rpm.is_some_and(|nr| (r - nr).abs() > 0.5)
                                }) {
                                    let m = with_wo(sp, &active_wo);
                                    update_motion_tracking(
                                        &m,
                                        retract_z,
                                        clearance_z,
                                        &mut cur_z,
                                        &mut cur_rpm,
                                        &mut cur_coolant,
                                        &mut loaded_tool,
                                    );
                                    out.push(m);
                                }
                            }
                            if let Some(ref cl) = initial_coolant {
                                if cur_coolant != cl.coolant {
                                    let m = with_wo(cl, &active_wo);
                                    update_motion_tracking(
                                        &m,
                                        retract_z,
                                        clearance_z,
                                        &mut cur_z,
                                        &mut cur_rpm,
                                        &mut cur_coolant,
                                        &mut loaded_tool,
                                    );
                                    out.push(m);
                                }
                            }
                            for mv in cuts {
                                let m = with_wo(mv, st_wo);
                                update_motion_tracking(
                                    &m,
                                    retract_z,
                                    clearance_z,
                                    &mut cur_z,
                                    &mut cur_rpm,
                                    &mut cur_coolant,
                                    &mut loaded_tool,
                                );
                                out.push(m);
                            }
                        }
                    }
                }
            }
        }
    }

    for tm in tail_moves {
        out.push(with_wo(tm, &active_wo));
    }

    out
}

/// Resolve explicit previous roughing tool diameter from `prev_tool_dia` or `prev_tool`.
fn resolve_explicit_prev_tool_dia(op: &ExpandedOp, prog: &ExpandedProgram) -> Option<f64> {
    q_opt(op.fields.get("prev_tool_dia")).or_else(|| {
        op.fields
            .get("prev_tool")
            .and_then(EvalVal::as_str)
            .and_then(|pt| prog.tools.get(pt))
            .and_then(|t| q_opt(t.get("dia")))
    })
}

/// Build an exact 2D synthetic previous-tool cleared stock slice for corner-only rest machining.
#[allow(clippy::too_many_arguments)]
fn build_synthetic_prev_tool_stock(
    cont: &EvaluatedContour,
    island_contours: &[&EvaluatedContour],
    tf: &Transform2D,
    prev_dia: f64,
    leave_w: f64,
    z_top: f64,
    target_bot: f64,
    cut_dir: &str,
) -> crate::rest_stock2d::ZLevelStock {
    let prev_r = (prev_dia * 0.5).max(0.1);
    let keep_prev = if contour_is_pre_offset(cont) {
        0.0
    } else {
        prev_r + leave_w
    };
    let to_rest_path = |cp: ContourPath2D| -> crate::rest_stock2d::RestPath2D {
        crate::rest_stock2d::RestPath2D {
            start: cp.start,
            segs: cp
                .segs
                .into_iter()
                .map(|s| match s {
                    PathSeg2D::Line { to } => crate::rest_stock2d::RestSeg2D::Line { to },
                    PathSeg2D::Arc { to, center, ccw } => {
                        crate::rest_stock2d::RestSeg2D::Arc { to, center, ccw }
                    }
                })
                .collect(),
        }
    };
    let prev_isl_ko_opt: Vec<Option<IslandKeepout2D>> = island_contours
        .iter()
        .map(|ic| build_island_keepout(ic, keep_prev, tf, cut_dir))
        .collect();
    let prev_isl_ko: Vec<&IslandKeepout2D> = prev_isl_ko_opt.iter().flatten().collect();
    let prev_wall_paths: Vec<crate::rest_stock2d::RestPath2D> =
        contour_paths(cont, -keep_prev, tf, true, cut_dir)
            .into_iter()
            .flat_map(|wp| {
                wall_loop_outside_island_refs(&wp, &prev_isl_ko).unwrap_or_else(|| vec![wp])
            })
            .map(&to_rest_path)
            .collect();
    let mut prev_island_paths = Vec::new();
    for (idx, ic) in island_contours.iter().enumerate() {
        let exp = if contour_is_pre_offset(ic) { 0.0 } else { keep_prev };
        let others: Vec<&IslandKeepout2D> = prev_isl_ko_opt
            .iter()
            .enumerate()
            .filter(|&(j, _)| j != idx)
            .filter_map(|(_, ko)| ko.as_ref())
            .collect();
        for ip in contour_paths(ic, exp, tf, false, cut_dir) {
            let clear_isl =
                wall_loop_outside_island_refs(&ip, &others).unwrap_or_else(|| vec![ip]);
            prev_island_paths.extend(clear_isl.into_iter().map(&to_rest_path));
        }
    }
    crate::rest_stock2d::ZLevelStock::from_synthetic_prev_tool(
        cont,
        island_contours,
        tf,
        &prev_wall_paths,
        &prev_island_paths,
        prev_r,
        leave_w,
        z_top,
        target_bot,
    )
}

#[allow(clippy::too_many_arguments)]
fn emit_level_rough_or_surface_finish(
    moves: &mut Vec<Move>,
    base: &Move,
    prog: &ExpandedProgram,
    op: &ExpandedOp,
    tool: &HashMap<String, EvalVal>,
    sx: f64,
    sy: f64,
    retract_z: f64,
    clearance_z: f64,
    cut_dir: &str,
    feed: f64,
) {
    let is_finish = op.kind == "surface_finish";
    let tdia = q_or(tool.get("dia"), 10.0).max(0.5);
    let tr = tdia * 0.5;
    let tool_type = tool.get("type").and_then(EvalVal::as_str).unwrap_or("");
    let ball_r = q_opt(tool.get("ball_rad"))
        .or_else(|| q_opt(tool.get("tip_rad")))
        .or_else(|| q_opt(tool.get("corner_rad")))
        .unwrap_or(tr)
        .max(0.25);
    let corner_rad = q_opt(tool.get("ball_rad"))
        .or_else(|| q_opt(tool.get("tip_rad")))
        .or_else(|| q_opt(tool.get("corner_rad")))
        .unwrap_or_else(|| if tool_type == "ball_end_mill" { tr } else { 0.0 });

    let z_top = q_or(op.fields.get("z_top"), 0.0);
    let z_bottom = q_opt(op.fields.get("z_bottom"))
        .or_else(|| q_opt(op.fields.get("depth")).map(|d| z_top - d.abs()))
        .unwrap_or(-5.0);
    let leave_s = q_or(op.fields.get("leave_stock"), 0.0);
    let leave_w = q_or(op.fields.get("leave_wall"), leave_s);
    let leave_f = q_or(op.fields.get("leave_floor"), leave_s);
    let target_bot = z_bottom + leave_f;
    if target_bot >= z_top - 1e-6 {
        return;
    }

    let explicit_step_over_mm = match op.fields.get("step_over").and_then(EvalVal::as_qty) {
        Some(q) if q.dimension == Dimension::Percent => Some((tdia * (q.value / 100.0)).max(0.25)),
        Some(q) if q.dimension == Dimension::Length => Some(q.value.max(0.25)),
        _ => None,
    };

    let step_down = if is_finish {
        q_opt(op.fields.get("step_down"))
            .map(|v| v.max(0.1))
            .unwrap_or_else(|| (z_top - target_bot).max(0.1))
    } else {
        q_or(op.fields.get("step_down"), (tdia * 0.25).clamp(0.5, 4.0)).max(0.1)
    };

    let finish_plan = if is_finish {
        Some(crate::surf3d_opt::plan_steep_and_shallow_finish(
            z_top,
            target_bot,
            tdia,
            ball_r,
            q_opt(op.fields.get("step_down")),
            explicit_step_over_mm,
            q_opt(op.fields.get("scallop")),
            crate::surf3d_opt::DEFAULT_STEEP_ANGLE_DEG,
        ))
    } else {
        None
    };

    let step_over_mm = if let Some(ref fp) = finish_plan {
        fp.shallow_step_over_mm
    } else {
        explicit_step_over_mm.unwrap_or_else(|| (tdia * 0.45).max(0.5))
    };

    let plunge_feed = (feed * 4.0).round() / 10.0;
    let safe_link_z = (z_top + clearance_z).max(clearance_z).min(retract_z);
    let entry_strategy = parse_entry_strategy(op, tdia);

    let bname = op
        .fields
        .get("boundary")
        .or_else(|| op.fields.get("contour"))
        .and_then(EvalVal::as_str);

    if let Some(cont) = bname.and_then(|n| prog.contours.get(n)) {
        let eff_inset = if contour_is_pre_offset(cont) { 0.0 } else { tr + leave_w };
        let mut island_contours: Vec<&EvaluatedContour> = Vec::new();
        if let Some(EvalVal::List(isl_list)) = op.fields.get("islands") {
            for iv in isl_list {
                if let Some(iname) = iv.as_str() {
                    if let Some(ic) = prog.contours.get(iname) {
                        island_contours.push(ic);
                    }
                }
            }
        }
        let island_zones: Vec<IslandZone> = island_contours
            .iter()
            .filter_map(|ic| {
                let exp = if contour_is_pre_offset(ic) { 0.0 } else { tr + leave_w };
                IslandZone::from_contour(ic, exp)
            })
            .collect();
        let island_keepouts: Vec<Option<IslandKeepout2D>> = island_contours
            .iter()
            .map(|ic| {
                let exp = if contour_is_pre_offset(ic) { 0.0 } else { tr + leave_w };
                build_island_keepout(ic, exp, &op.transform, cut_dir)
            })
            .collect();
        let all_island_keepouts: Vec<&IslandKeepout2D> = island_keepouts.iter().flatten().collect();

        let local_wall_poly = plain_polygon(cont);
        let raster_segs = build_island_clipped_raster(cont, eff_inset, step_over_mm, &island_zones);
        let wall_paths: Vec<ContourPath2D> =
            contour_paths(cont, -eff_inset, &op.transform, true, cut_dir)
                .into_iter()
                .flat_map(|wp| {
                    wall_loop_outside_island_refs(&wp, &all_island_keepouts)
                        .unwrap_or_else(|| vec![wp])
                })
                .collect();
        let island_wall_paths: Vec<ContourPath2D> = island_contours
            .iter()
            .flat_map(|ic| {
                let exp = if contour_is_pre_offset(ic) { 0.0 } else { tr + leave_w };
                contour_paths(ic, exp, &op.transform, false, cut_dir)
            })
            .collect();

        if raster_segs.is_empty() && wall_paths.is_empty() {
            return;
        }

        let cad_boundary = contour_to_cad_json(cont, &op.transform);
        let cad_islands: Vec<serde_json::Value> = island_contours
            .iter()
            .filter_map(|ic| contour_to_cad_json(ic, &op.transform))
            .collect();

        // ------------------------------------------------------------------
        // Steep-and-Shallow 3D Finishing (`surface_finish`)
        // ------------------------------------------------------------------
        if let Some(ref fp) = finish_plan {
            let mut steep_base = base.clone();
            steep_base.meta = json!({
                "surf3d_zone": "steep_contour",
                "steep_angle_deg": fp.steep_angle_deg,
            });
            let mut shallow_base = base.clone();
            shallow_base.meta = json!({
                "surf3d_zone": "shallow_raster",
                "steep_angle_deg": fp.steep_angle_deg,
                "shallow_step_over_mm": r2(fp.shallow_step_over_mm),
            });

            moves.push(Move { kind: "rapid".into(), z: Some(retract_z), ..base.clone() });

            let mut cur_world: Option<(f64, f64)> = None;
            let mut cur_z_level: Option<f64> = None;

            // Phase 1: Constant-Z contour-hugging passes on steep boundary & island walls
            // with smooth in-place Z transitions (zero mid-surface full retracts!).
            for wpath in wall_paths.iter().chain(island_wall_paths.iter()) {
                if fp.steep_z_levels.is_empty() {
                    break;
                }
                if cur_world.is_some() {
                    moves.push(Move { kind: "rapid".into(), z: Some(safe_link_z), ..steep_base.clone() });
                    cur_z_level = Some(safe_link_z);
                }
                let is_closed =
                    (wpath.start.0 - wpath.end().0).hypot(wpath.start.1 - wpath.end().1) < 1e-2;
                let mut active_wp = wpath.clone();
                let mut prev_z = z_top;

                for (z_idx, &z_next) in fp.steep_z_levels.iter().enumerate() {
                    if z_idx == 0 {
                        active_wp = match entry_strategy {
                            EntryStrategy::Ramp { angle_deg }
                            | EntryStrategy::Helix { ramp_deg: angle_deg, .. } => {
                                emit_path_ramp_entry(
                                    moves,
                                    &steep_base,
                                    wpath,
                                    prev_z,
                                    z_next,
                                    clearance_z,
                                    angle_deg,
                                    plunge_feed,
                                    feed,
                                )
                            }
                            EntryStrategy::Plunge => {
                                moves.push(Move {
                                    kind: "rapid".into(),
                                    x: Some(wpath.start.0),
                                    y: Some(wpath.start.1),
                                    ..steep_base.clone()
                                });
                                moves.push(Move {
                                    kind: "rapid".into(),
                                    z: Some((prev_z + clearance_z).min(retract_z)),
                                    ..steep_base.clone()
                                });
                                moves.push(Move {
                                    kind: "linear".into(),
                                    z: Some(z_next),
                                    feed: Some(plunge_feed),
                                    feed_mode: Some("mm_min".into()),
                                    ..steep_base.clone()
                                });
                                wpath.clone()
                            }
                        };
                    } else if is_closed {
                        // Stay engaged on closed steep contour: smooth linear Z step-down in-place
                        moves.push(Move {
                            kind: "linear".into(),
                            z: Some(z_next),
                            feed: Some(plunge_feed),
                            feed_mode: Some("mm_min".into()),
                            ..steep_base.clone()
                        });
                    } else {
                        // Open steep wall segment: bidirectional zigzag down the wall (zero retract!)
                        active_wp = active_wp.reversed();
                        moves.push(Move {
                            kind: "linear".into(),
                            z: Some(z_next),
                            feed: Some(plunge_feed),
                            feed_mode: Some("mm_min".into()),
                            ..steep_base.clone()
                        });
                    }
                    emit_contour_path_moves(moves, &active_wp, z_next, feed, &steep_base);
                    cur_world = Some(active_wp.end());
                    cur_z_level = Some(z_next);
                    prev_z = z_next;
                }
            }

            // Phase 2: Constant-scallop bidirectional zigzag passes on shallow floor zone
            // with smooth in-plane linking (zero mid-surface full retracts where safe!).
            let mut cur_local: Option<(f64, f64)> = None;
            let mut at_shallow_z = cur_z_level.is_some_and(|z| (z - target_bot).abs() <= 1e-4);

            for &(p0, p1) in &raster_segs {
                let (w0x, w0y) = op.transform.apply_xy(p0.0, p0.1);
                let (w1x, w1y) = op.transform.apply_xy(p1.0, p1.1);
                let can_link = at_shallow_z
                    && cur_local.is_some_and(|prev| {
                        let d = (p0.0 - prev.0).hypot(p0.1 - prev.1);
                        d <= fp.max_smooth_link_mm
                            && segment_clear_of_islands(prev, p0, &island_zones)
                            && local_wall_poly
                                .as_deref()
                                .is_none_or(|w| link_keeps_clear(prev, p0, w, eff_inset))
                    });

                if can_link {
                    moves.push(Move {
                        kind: "linear".into(),
                        x: Some(w0x),
                        y: Some(w0y),
                        z: Some(target_bot),
                        feed: Some(feed),
                        feed_mode: Some("mm_min".into()),
                        ..shallow_base.clone()
                    });
                } else {
                    if cur_world.is_some() && cur_z_level.is_none_or(|z| z < safe_link_z - 1e-4) {
                        moves.push(Move {
                            kind: "rapid".into(),
                            z: Some(safe_link_z),
                            ..shallow_base.clone()
                        });
                    }
                    match entry_strategy {
                        EntryStrategy::Ramp { angle_deg }
                        | EntryStrategy::Helix { ramp_deg: angle_deg, .. } => {
                            emit_zigzag_ramp(
                                moves,
                                &shallow_base,
                                (w0x, w0y),
                                (w1x, w1y),
                                z_top,
                                target_bot,
                                clearance_z,
                                angle_deg,
                                plunge_feed,
                                feed,
                            );
                        }
                        EntryStrategy::Plunge => {
                            moves.push(Move {
                                kind: "rapid".into(),
                                x: Some(w0x),
                                y: Some(w0y),
                                ..shallow_base.clone()
                            });
                            moves.push(Move {
                                kind: "rapid".into(),
                                z: Some(safe_link_z),
                                ..shallow_base.clone()
                            });
                            moves.push(Move {
                                kind: "linear".into(),
                                z: Some(target_bot),
                                feed: Some(plunge_feed),
                                feed_mode: Some("mm_min".into()),
                                ..shallow_base.clone()
                            });
                        }
                    }
                    at_shallow_z = true;
                }

                moves.push(Move {
                    kind: "linear".into(),
                    x: Some(w1x),
                    y: Some(w1y),
                    z: Some(target_bot),
                    feed: Some(feed),
                    feed_mode: Some("mm_min".into()),
                    ..shallow_base.clone()
                });
                cur_local = Some(p1);
                cur_world = Some((w1x, w1y));
                cur_z_level = Some(target_bot);
            }

            if let Some(ref cb) = cad_boundary {
                attach_cad_to_last_cut(
                    moves,
                    json!({
                        "kind": "pocket",
                        "boundary": cb,
                        "islands": cad_islands,
                        "z_top": r2(z_top),
                        "z_bottom": r2(target_bot),
                        "wall_alw": r2(leave_w),
                        "floor_alw": r2(leave_f),
                        "tool_rad": r2(tr),
                    }),
                );
            }

            moves.push(Move { kind: "rapid".into(), z: Some(retract_z), ..base.clone() });
            return;
        }

        // ------------------------------------------------------------------
        // Adaptive Z-Level Roughing (`level_rough`) with Step-Up Slices
        // ------------------------------------------------------------------
        let surf_model = if corner_rad > 0.1 {
            crate::surf3d_opt::SurfaceModel3D::FloorFillet {
                z_top,
                z_bottom: target_bot,
                corner_rad,
            }
        } else {
            crate::surf3d_opt::SurfaceModel3D::VerticalWall
        };
        let slices = crate::surf3d_opt::plan_adaptive_z_slices(
            z_top,
            target_bot,
            step_down,
            step_over_mm,
            &surf_model,
            crate::surf3d_opt::DEFAULT_ADAPTIVE_GAP_RATIO,
        );

        moves.push(Move { kind: "rapid".into(), z: Some(retract_z), ..base.clone() });
        for (slice_idx, slice) in slices.iter().enumerate() {
            let z_cur = slice.z_stock_top;
            let z_next = slice.z;
            // Ball/bull-nose cutters leave spherical corner/wall cusps above `z_cur` on prior Z slices;
            // pad vertical rapid entry height conservatively so Live-Z approach never grazes a ball cusp.
            let z_entry_stock = if corner_rad > 0.1 && z_cur < z_top - 1e-4 {
                (z_cur + (corner_rad * 0.5).max(clearance_z)).min(z_top)
            } else {
                z_cur
            };
            let mut slice_base = base.clone();
            if slice.is_adaptive_intermediate {
                slice_base.meta = json!({
                    "adaptive_step_up": true,
                    "surf3d_zone": "shallow_terrace",
                    "slope_deg": r2(slice.slope_deg),
                    "horizontal_gap_mm": r2(slice.horizontal_gap_mm),
                });
            }
            if slice_idx > 0 {
                moves.push(Move { kind: "rapid".into(), z: Some(safe_link_z), ..slice_base.clone() });
            }

            let mut cur_local: Option<(f64, f64)> = None;
            for &(p0, p1) in &raster_segs {
                let (w0x, w0y) = op.transform.apply_xy(p0.0, p0.1);
                let (w1x, w1y) = op.transform.apply_xy(p1.0, p1.1);
                let can_link = cur_local.is_some_and(|prev| {
                    let d = (p0.0 - prev.0).hypot(p0.1 - prev.1);
                    d <= step_over_mm * 2.5
                        && segment_clear_of_islands(prev, p0, &island_zones)
                        && local_wall_poly
                            .as_deref()
                            .is_none_or(|w| link_keeps_clear(prev, p0, w, eff_inset))
                });
                if can_link {
                    moves.push(Move {
                        kind: "linear".into(),
                        x: Some(w0x),
                        y: Some(w0y),
                        z: Some(z_next),
                        feed: Some(feed),
                        feed_mode: Some("mm_min".into()),
                        ..slice_base.clone()
                    });
                } else {
                    if cur_local.is_some() {
                        moves.push(Move { kind: "rapid".into(), z: Some(safe_link_z), ..slice_base.clone() });
                    }
                    match entry_strategy {
                        EntryStrategy::Ramp { angle_deg }
                        | EntryStrategy::Helix { ramp_deg: angle_deg, .. } => {
                            emit_zigzag_ramp(
                                moves,
                                &slice_base,
                                (w0x, w0y),
                                (w1x, w1y),
                                z_entry_stock,
                                z_next,
                                clearance_z,
                                angle_deg,
                                plunge_feed,
                                feed,
                            );
                        }
                        EntryStrategy::Plunge => {
                            let approach_z = crate::cycle_opt::live_z_approach(z_entry_stock, z_top, clearance_z, safe_link_z);
                            moves.push(Move { kind: "rapid".into(), x: Some(w0x), y: Some(w0y), ..slice_base.clone() });
                            moves.push(Move { kind: "rapid".into(), z: Some(approach_z), ..slice_base.clone() });
                            moves.push(Move {
                                kind: "linear".into(),
                                z: Some(z_next),
                                feed: Some(plunge_feed),
                                feed_mode: Some("mm_min".into()),
                                ..slice_base.clone()
                            });
                        }
                    }
                }
                moves.push(Move {
                    kind: "linear".into(),
                    x: Some(w1x),
                    y: Some(w1y),
                    z: Some(z_next),
                    feed: Some(feed),
                    feed_mode: Some("mm_min".into()),
                    ..slice_base.clone()
                });
                cur_local = Some(p1);
            }

            // Finish/clean perimeter wall at this Z level
            for wpath in &wall_paths {
                if cur_local.is_some() {
                    moves.push(Move { kind: "rapid".into(), z: Some(safe_link_z), ..slice_base.clone() });
                }
                let cut_wp = if cur_local.is_none() {
                    match entry_strategy {
                        EntryStrategy::Ramp { angle_deg }
                        | EntryStrategy::Helix { ramp_deg: angle_deg, .. } => emit_path_ramp_entry(
                            moves,
                            &slice_base,
                            wpath,
                            z_entry_stock,
                            z_next,
                            clearance_z,
                            angle_deg,
                            plunge_feed,
                            feed,
                        ),
                        EntryStrategy::Plunge => {
                            let approach_z = crate::cycle_opt::live_z_approach(z_entry_stock, z_top, clearance_z, safe_link_z);
                            moves.push(Move { kind: "rapid".into(), x: Some(wpath.start.0), y: Some(wpath.start.1), ..slice_base.clone() });
                            moves.push(Move { kind: "rapid".into(), z: Some(approach_z), ..slice_base.clone() });
                            moves.push(Move { kind: "linear".into(), z: Some(z_next), feed: Some(plunge_feed), feed_mode: Some("mm_min".into()), ..slice_base.clone() });
                            wpath.clone()
                        }
                    }
                } else {
                    let approach_z = crate::cycle_opt::live_z_approach(z_entry_stock, z_top, clearance_z, safe_link_z);
                    moves.push(Move { kind: "rapid".into(), x: Some(wpath.start.0), y: Some(wpath.start.1), ..slice_base.clone() });
                    moves.push(Move { kind: "rapid".into(), z: Some(approach_z), ..slice_base.clone() });
                    moves.push(Move { kind: "linear".into(), z: Some(z_next), feed: Some(plunge_feed), feed_mode: Some("mm_min".into()), ..slice_base.clone() });
                    wpath.clone()
                };
                emit_contour_path_moves(moves, &cut_wp, z_next, feed, &slice_base);
                cur_local = Some(cut_wp.end());
            }

            if let Some(ref cb) = cad_boundary {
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
        }
        moves.push(Move { kind: "rapid".into(), z: Some(retract_z), ..base.clone() });
        return;
    }

    // No explicit boundary: clear/finish stock footprint with multi-pass bidirectional raster passes.
    let hx = (sx * 0.5 - tr - leave_w).max(0.5);
    let hy = (sy * 0.5 - tr - leave_w).max(0.5);
    let span_y = 2.0 * hy;
    let n_rows = ((span_y / step_over_mm).ceil() as usize).max(1);
    let mut rows: Vec<((f64, f64), (f64, f64))> = Vec::with_capacity(n_rows + 1);
    for k in 0..=n_rows {
        let y = -hy + (k as f64) * (span_y / (n_rows as f64));
        let (p0, p1) = if k % 2 == 0 {
            ((-hx, y), (hx, y))
        } else {
            ((hx, y), (-hx, y))
        };
        rows.push((op.transform.apply_xy(p0.0, p0.1), op.transform.apply_xy(p1.0, p1.1)));
    }

    if let Some(ref fp) = finish_plan {
        let mut steep_base = base.clone();
        steep_base.meta = json!({
            "surf3d_zone": "steep_contour",
            "steep_angle_deg": fp.steep_angle_deg,
        });
        let mut shallow_base = base.clone();
        shallow_base.meta = json!({
            "surf3d_zone": "shallow_raster",
            "steep_angle_deg": fp.steep_angle_deg,
            "shallow_step_over_mm": r2(fp.shallow_step_over_mm),
        });
        let perim = [
            op.transform.apply_xy(-hx, -hy),
            op.transform.apply_xy(hx, -hy),
            op.transform.apply_xy(hx, hy),
            op.transform.apply_xy(-hx, hy),
            op.transform.apply_xy(-hx, -hy),
        ];

        moves.push(Move { kind: "rapid".into(), z: Some(retract_z), ..base.clone() });
        // Phase 1: Constant-Z perimeter steep passes with zero mid-surface retracts
        for (z_idx, &z_next) in fp.steep_z_levels.iter().enumerate() {
            if z_idx == 0 {
                moves.push(Move { kind: "rapid".into(), x: Some(perim[0].0), y: Some(perim[0].1), ..steep_base.clone() });
                moves.push(Move { kind: "rapid".into(), z: Some(safe_link_z), ..steep_base.clone() });
            }
            moves.push(Move {
                kind: "linear".into(),
                z: Some(z_next),
                feed: Some(plunge_feed),
                feed_mode: Some("mm_min".into()),
                ..steep_base.clone()
            });
            for pt in &perim[1..] {
                moves.push(Move {
                    kind: "linear".into(),
                    x: Some(pt.0),
                    y: Some(pt.1),
                    z: Some(z_next),
                    feed: Some(feed),
                    feed_mode: Some("mm_min".into()),
                    ..steep_base.clone()
                });
            }
        }
        // Phase 2: Shallow constant-scallop bidirectional zigzag raster at target_bot (already at (-hx, -hy, target_bot)!)
        for &(ai, bi) in &rows {
            moves.push(Move {
                kind: "linear".into(),
                x: Some(ai.0),
                y: Some(ai.1),
                z: Some(target_bot),
                feed: Some(feed),
                feed_mode: Some("mm_min".into()),
                ..shallow_base.clone()
            });
            moves.push(Move {
                kind: "linear".into(),
                x: Some(bi.0),
                y: Some(bi.1),
                z: Some(target_bot),
                feed: Some(feed),
                feed_mode: Some("mm_min".into()),
                ..shallow_base.clone()
            });
        }
        moves.push(Move { kind: "rapid".into(), z: Some(retract_z), ..base.clone() });
        return;
    }

    let surf_model = if corner_rad > 0.1 {
        crate::surf3d_opt::SurfaceModel3D::FloorFillet {
            z_top,
            z_bottom: target_bot,
            corner_rad,
        }
    } else {
        crate::surf3d_opt::SurfaceModel3D::VerticalWall
    };
    let slices = crate::surf3d_opt::plan_adaptive_z_slices(
        z_top,
        target_bot,
        step_down,
        step_over_mm,
        &surf_model,
        crate::surf3d_opt::DEFAULT_ADAPTIVE_GAP_RATIO,
    );

    moves.push(Move { kind: "rapid".into(), z: Some(retract_z), ..base.clone() });
    for (slice_idx, slice) in slices.iter().enumerate() {
        let z_cur = slice.z_stock_top;
        let z_next = slice.z;
        let z_entry_stock = if corner_rad > 0.1 && z_cur < z_top - 1e-4 {
            (z_cur + (corner_rad * 0.5).max(clearance_z)).min(z_top)
        } else {
            z_cur
        };
        let mut slice_base = base.clone();
        if slice.is_adaptive_intermediate {
            slice_base.meta = json!({
                "adaptive_step_up": true,
                "surf3d_zone": "shallow_terrace",
                "slope_deg": r2(slice.slope_deg),
                "horizontal_gap_mm": r2(slice.horizontal_gap_mm),
            });
        }
        if slice_idx > 0 {
            moves.push(Move { kind: "rapid".into(), z: Some(safe_link_z), ..slice_base.clone() });
        }
        let (a0, b0) = rows[0];
        match entry_strategy {
            EntryStrategy::Ramp { angle_deg }
            | EntryStrategy::Helix { ramp_deg: angle_deg, .. } => {
                emit_zigzag_ramp(
                    moves,
                    &slice_base,
                    a0,
                    b0,
                    z_entry_stock,
                    z_next,
                    clearance_z,
                    angle_deg,
                    plunge_feed,
                    feed,
                );
            }
            EntryStrategy::Plunge => {
                let approach_z = crate::cycle_opt::live_z_approach(z_entry_stock, z_top, clearance_z, retract_z);
                moves.push(Move { kind: "rapid".into(), x: Some(a0.0), y: Some(a0.1), ..slice_base.clone() });
                moves.push(Move { kind: "rapid".into(), z: Some(approach_z), ..slice_base.clone() });
                moves.push(Move {
                    kind: "linear".into(),
                    z: Some(z_next),
                    feed: Some(plunge_feed),
                    feed_mode: Some("mm_min".into()),
                    ..slice_base.clone()
                });
            }
        }
        moves.push(Move {
            kind: "linear".into(),
            x: Some(b0.0),
            y: Some(b0.1),
            z: Some(z_next),
            feed: Some(feed),
            feed_mode: Some("mm_min".into()),
            ..slice_base.clone()
        });
        for &(ai, bi) in &rows[1..] {
            moves.push(Move {
                kind: "linear".into(),
                x: Some(ai.0),
                y: Some(ai.1),
                z: Some(z_next),
                feed: Some(feed),
                feed_mode: Some("mm_min".into()),
                ..slice_base.clone()
            });
            moves.push(Move {
                kind: "linear".into(),
                x: Some(bi.0),
                y: Some(bi.1),
                z: Some(z_next),
                feed: Some(feed),
                feed_mode: Some("mm_min".into()),
                ..slice_base.clone()
            });
        }
    }
    moves.push(Move { kind: "rapid".into(), z: Some(retract_z), ..base.clone() });
}

fn emit_raw_toolpath_moves(
    moves: &mut Vec<Move>,
    base: &Move,
    op: &ExpandedOp,
    default_feed: f64,
    retract_z: f64,
) {
    let Some(EvalVal::List(raw_items)) = op.fields.get("moves") else {
        return;
    };
    if raw_items.is_empty() {
        return;
    }
    let reflected = op.transform.is_reflected();
    let mut cur_local_x = 0.0f64;
    let mut cur_local_y = 0.0f64;

    moves.push(Move { kind: "rapid".into(), z: Some(retract_z), ..base.clone() });

    for item in raw_items {
        let EvalVal::Call { name, args, kwargs } = item else {
            continue;
        };
        match name.as_str() {
            "dwell" => {
                let secs = kwargs
                    .get("seconds")
                    .or_else(|| kwargs.get("s"))
                    .or_else(|| args.first())
                    .and_then(EvalVal::as_qty)
                    .map(|q| q.value)
                    .unwrap_or(0.5);
                moves.push(Move {
                    kind: "dwell".into(),
                    meta: json!({ "seconds": secs }),
                    ..base.clone()
                });
            }
            "rapid" | "line" | "linear" | "cut" | "arc_cw" | "arc_ccw" => {
                let lx = kwargs
                    .get("x")
                    .or_else(|| args.first())
                    .and_then(EvalVal::as_qty)
                    .map(|q| q.value);
                let ly = kwargs
                    .get("y")
                    .or_else(|| args.get(1))
                    .and_then(EvalVal::as_qty)
                    .map(|q| q.value);
                let lz = kwargs
                    .get("z")
                    .or_else(|| args.get(2))
                    .and_then(EvalVal::as_qty)
                    .map(|q| q.value);
                let move_feed = kwargs
                    .get("feed")
                    .or_else(|| kwargs.get("f"))
                    .and_then(EvalVal::as_qty)
                    .map(|q| q.value);

                let (wx, wy) = match (lx, ly) {
                    (Some(x), Some(y)) => {
                        let (tx, ty) = op.transform.apply_xy(x, y);
                        (Some(tx), Some(ty))
                    }
                    (Some(x), None) => {
                        let (tx, _) = op.transform.apply_xy(x, cur_local_y);
                        (Some(tx), None)
                    }
                    (None, Some(y)) => {
                        let (_, ty) = op.transform.apply_xy(cur_local_x, y);
                        (None, Some(ty))
                    }
                    (None, None) => (None, None),
                };
                let wz = lz.map(|z| z + op.transform.dz);

                let kind = match name.as_str() {
                    "rapid" => "rapid",
                    "arc_cw" => if reflected { "arc_ccw" } else { "arc_cw" },
                    "arc_ccw" => if reflected { "arc_cw" } else { "arc_ccw" },
                    _ => "linear",
                };

                let (ti, tj) = if matches!(name.as_str(), "arc_cw" | "arc_ccw") {
                    let li = kwargs.get("i").and_then(EvalVal::as_qty).map(|q| q.value);
                    let lj = kwargs.get("j").and_then(EvalVal::as_qty).map(|q| q.value);
                    match (li, lj) {
                        (Some(iv), Some(jv)) => {
                            let (o0x, o0y) = op.transform.apply_xy(0.0, 0.0);
                            let (o1x, o1y) = op.transform.apply_xy(iv, jv);
                            (Some(o1x - o0x), Some(o1y - o0y))
                        }
                        (Some(iv), None) => (Some(op.transform.a * iv), None),
                        (None, Some(jv)) => (None, Some(op.transform.d * jv)),
                        (None, None) => (None, None),
                    }
                } else {
                    (None, None)
                };
                let tr = kwargs.get("r").and_then(EvalVal::as_qty).map(|q| q.value);

                let (f_opt, fm_opt) = if kind == "rapid" {
                    (None, None)
                } else {
                    (Some(move_feed.unwrap_or(default_feed)), Some("mm_min".into()))
                };

                moves.push(Move {
                    kind: kind.into(),
                    x: wx,
                    y: wy,
                    z: wz,
                    i: ti,
                    j: tj,
                    r: tr,
                    feed: f_opt,
                    feed_mode: fm_opt,
                    ..base.clone()
                });

                if let Some(x) = lx {
                    cur_local_x = x;
                }
                if let Some(y) = ly {
                    cur_local_y = y;
                }
            }
            _ => {}
        }
    }

    moves.push(Move { kind: "rapid".into(), z: Some(retract_z), ..base.clone() });
}

fn extract_soft_jaw_spec(
    prog: &ExpandedProgram,
    setup: &crate::expander::ExpandedSetup,
    retract_z: f64,
    clearance_z: f64,
) -> Option<SoftJawSpec> {
    let wh_type = setup.workholding.get("type").and_then(EvalVal::as_str)?;
    if wh_type != "soft_jaws" {
        return None;
    }
    let cname = setup
        .workholding
        .get("pocket_shape")
        .or_else(|| setup.workholding.get("soft_jaw_contour"))
        .and_then(EvalVal::as_str)?;
    let cont = prog.contours.get(cname)?;
    let pts = contour_to_polygon(cont)?;
    let depth = q_or(
        setup
            .workholding
            .get("pocket_depth")
            .or_else(|| setup.workholding.get("soft_jaw_depth")),
        8.0,
    )
    .abs()
    .max(0.5);
    let step_down = q_or(setup.workholding.get("soft_jaw_step_down"), 2.5).max(0.2);
    let tool_name = setup
        .workholding
        .get("soft_jaw_tool")
        .and_then(EvalVal::as_str)
        .map(str::to_string)
        .or_else(|| {
            prog.tools
                .iter()
                .find(|(_, tf)| tf.get("type").and_then(EvalVal::as_str) == Some("flat_end_mill"))
                .map(|(n, _)| n.clone())
        });
    let rpm = q_or(setup.workholding.get("soft_jaw_speed"), 6000.0);
    let feed = q_or(setup.workholding.get("soft_jaw_feed"), 1000.0);

    Some(SoftJawSpec {
        contour_name: cname.to_string(),
        pocket_points: pts,
        pocket_depth_mm: depth,
        step_down_mm: step_down,
        retract_z_mm: retract_z,
        clearance_z_mm: clearance_z,
        tool_name,
        spindle_rpm: rpm,
        feed_mm_min: feed,
    })
}

fn extract_xyz_tuple(v: Option<&EvalVal>) -> Option<[f64; 3]> {
    if let Some(EvalVal::Tuple(t)) = v {
        if t.len() == 3 {
            return Some([
                t[0].as_qty()?.value,
                t[1].as_qty()?.value,
                t[2].as_qty()?.value,
            ]);
        }
    }
    None
}

fn extract_string_list(v: Option<&EvalVal>) -> Vec<String> {
    match v {
        Some(EvalVal::List(items)) => items
            .iter()
            .filter_map(|it| it.as_str().map(str::to_string))
            .collect(),
        Some(v) => v.as_str().map(|s| vec![s.to_string()]).unwrap_or_default(),
        None => Vec::new(),
    }
}

#[derive(Debug, Clone, Copy)]
pub(crate) enum EntryStrategy {
    Plunge,
    Helix { req_r: f64, ramp_deg: f64 },
    Ramp { angle_deg: f64 },
}

pub(crate) fn parse_entry_strategy(op: &ExpandedOp, tdia: f64) -> EntryStrategy {
    match op.fields.get("entry") {
        Some(EvalVal::Call { name, kwargs, .. }) if name == "helix" => EntryStrategy::Helix {
            req_r: q_or(kwargs.get("dia"), tdia * 0.8) / 2.0,
            ramp_deg: q_or(kwargs.get("ramp"), 3.0).clamp(0.5, 45.0),
        },
        Some(EvalVal::Ident(name) | EvalVal::Str(name)) if name == "helix" => {
            EntryStrategy::Helix {
                req_r: (tdia * 0.8) / 2.0,
                ramp_deg: 3.0,
            }
        }
        Some(EvalVal::Call { name, kwargs, .. }) if name == "ramp" => EntryStrategy::Ramp {
            angle_deg: q_or(kwargs.get("angle"), 3.0).clamp(0.5, 45.0),
        },
        Some(EvalVal::Ident(name) | EvalVal::Str(name)) if name == "ramp" => EntryStrategy::Ramp {
            angle_deg: 3.0,
        },
        _ => EntryStrategy::Plunge,
    }
}

/// Emit a linear zigzag ramp along `a <-> b` from `z_cur + clearance_z.min(0.5)` down to
/// `z_next` at `<= angle_deg`, finishing flat back at `a` so the caller can cut straight from `a`.
#[allow(clippy::too_many_arguments)]
fn emit_zigzag_ramp(
    moves: &mut Vec<Move>,
    base: &Move,
    a: (f64, f64),
    b: (f64, f64),
    z_cur: f64,
    z_next: f64,
    clearance_z: f64,
    angle_deg: f64,
    plunge_feed: f64,
    feed: f64,
) {
    let seg_len = (b.0 - a.0).hypot(b.1 - a.1);
    let z_clear = crate::cycle_opt::live_z_approach(z_cur, 0.0, clearance_z, z_cur + clearance_z);
    let z_ramp_top = z_cur + clearance_z.min(0.5);
    let dz = (z_ramp_top - z_next).max(0.0);
    moves.push(Move { kind: "rapid".into(), x: Some(a.0), y: Some(a.1), ..base.clone() });
    moves.push(Move { kind: "rapid".into(), z: Some(z_clear), ..base.clone() });
    if seg_len < 0.5 || dz <= 1e-6 {
        moves.push(Move {
            kind: "linear".into(),
            z: Some(z_next),
            feed: Some(plunge_feed),
            feed_mode: Some("mm_min".into()),
            ..base.clone()
        });
        return;
    }
    if z_clear - z_ramp_top > 1e-6 {
        moves.push(Move {
            kind: "linear".into(),
            z: Some(z_ramp_top),
            feed: Some(plunge_feed),
            feed_mode: Some("mm_min".into()),
            ..base.clone()
        });
    }
    let slope = angle_deg.clamp(0.5, 45.0).to_radians().tan();
    let max_drop = (seg_len * slope).max(0.05);
    let n_legs = (dz / max_drop).ceil().clamp(1.0, 200.0) as usize;
    for leg in 1..=n_legs {
        let z_leg = if leg == n_legs {
            z_next
        } else {
            z_ramp_top - dz * (leg as f64) / (n_legs as f64)
        };
        let target = if leg % 2 == 1 { b } else { a };
        moves.push(Move {
            kind: "linear".into(),
            x: Some(target.0),
            y: Some(target.1),
            z: Some(z_leg),
            feed: Some(plunge_feed),
            feed_mode: Some("mm_min".into()),
            ..base.clone()
        });
    }
    // If we reached `z_next` at `b`, sweep flat back to `a` to clear the ramp wedge and align at `a`.
    if n_legs % 2 == 1 {
        moves.push(Move {
            kind: "linear".into(),
            x: Some(a.0),
            y: Some(a.1),
            z: Some(z_next),
            feed: Some(feed),
            feed_mode: Some("mm_min".into()),
            ..base.clone()
        });
    }
}

/// Enter `path` down to `z_next` by ramping smoothly at `<= angle_deg` without a vertical plunge.
/// Returns the (possibly rotated) path starting right where the ramp reached `z_next`.
#[allow(clippy::too_many_arguments)]
pub(crate) fn emit_path_ramp_entry(
    moves: &mut Vec<Move>,
    base: &Move,
    path: &ContourPath2D,
    z_cur: f64,
    z_next: f64,
    clearance_z: f64,
    angle_deg: f64,
    plunge_feed: f64,
    feed: f64,
) -> ContourPath2D {
    let z_clear = crate::cycle_opt::live_z_approach(z_cur, 0.0, clearance_z, z_cur + clearance_z);
    let z_ramp_top = z_cur + clearance_z.min(0.5);
    let elements = path.elements();
    let is_closed = !elements.is_empty()
        && (path.start.0 - path.end().0).hypot(path.start.1 - path.end().1) < 1e-3;

    // 1. Prefer zigzag ramping along a straight segment of `path` (>= 2mm for closed loops,
    //    or >= 0.5mm for open paths like slots).
    let best_line = elements
        .iter()
        .enumerate()
        .filter_map(|(k, (from, seg))| match *seg {
            PathSeg2D::Line { to } => Some((k, *from, to, (to.0 - from.0).hypot(to.1 - from.1))),
            _ => None,
        })
        .max_by(|a, b| a.3.total_cmp(&b.3));

    let min_line = if is_closed { 2.0 } else { 0.5 };
    if let Some((k, a, b, _len)) = best_line.filter(|x| x.3 >= min_line) {
        if is_closed {
            let mut segs = Vec::with_capacity(path.segs.len());
            segs.extend(path.segs[k..].iter().cloned());
            segs.extend(path.segs[..k].iter().cloned());
            emit_zigzag_ramp(moves, base, a, b, z_cur, z_next, clearance_z, angle_deg, plunge_feed, feed);
            return ContourPath2D { start: a, segs };
        } else if k == 0 {
            emit_zigzag_ramp(moves, base, a, b, z_cur, z_next, clearance_z, angle_deg, plunge_feed, feed);
            return path.clone();
        }
    }

    // 2. Closed all-arc / short-segment loop (e.g. circle or annular groove):
    //    helically ramp around `path`'s own segments at `<= angle_deg` until reaching `z_next`.
    let perim: f64 = elements.iter().map(|(from, seg)| seg.length(*from)).sum();
    let dz = (z_ramp_top - z_next).max(0.0);
    if is_closed && perim >= 1.0 && dz > 1e-6 {
        let slope = angle_deg.clamp(0.5, 45.0).to_radians().tan();
        let max_drop_per_lap = (perim * slope).max(0.05);
        let n_laps = (dz / max_drop_per_lap).ceil().clamp(1.0, 200.0) as usize;
        let dz_per_lap = dz / (n_laps as f64);
        moves.push(Move { kind: "rapid".into(), x: Some(path.start.0), y: Some(path.start.1), ..base.clone() });
        moves.push(Move { kind: "rapid".into(), z: Some(z_clear), ..base.clone() });
        if z_clear - z_ramp_top > 1e-6 {
            moves.push(Move {
                kind: "linear".into(),
                z: Some(z_ramp_top),
                feed: Some(plunge_feed),
                feed_mode: Some("mm_min".into()),
                ..base.clone()
            });
        }
        let mut cur_z = z_ramp_top;
        for lap in 0..n_laps {
            let lap_target_z = if lap + 1 == n_laps {
                z_next
            } else {
                z_ramp_top - dz_per_lap * ((lap + 1) as f64)
            };
            let lap_start_z = cur_z;
            let mut walked = 0.0;
            for (s_idx, (from, seg)) in elements.iter().enumerate() {
                walked += seg.length(*from);
                let z_seg = if s_idx + 1 == elements.len() {
                    lap_target_z
                } else {
                    lap_start_z - (lap_start_z - lap_target_z) * (walked / perim)
                };
                match *seg {
                    PathSeg2D::Line { to } => moves.push(Move {
                        kind: "linear".into(),
                        x: Some(to.0),
                        y: Some(to.1),
                        z: Some(z_seg),
                        feed: Some(plunge_feed),
                        feed_mode: Some("mm_min".into()),
                        ..base.clone()
                    }),
                    PathSeg2D::Arc { to, center, ccw } => moves.push(Move {
                        kind: if ccw { "arc_ccw" } else { "arc_cw" }.into(),
                        x: Some(to.0),
                        y: Some(to.1),
                        z: Some(z_seg),
                        i: Some(center.0 - from.0),
                        j: Some(center.1 - from.1),
                        feed: Some(plunge_feed),
                        feed_mode: Some("mm_min".into()),
                        ..base.clone()
                    }),
                }
                cur_z = z_seg;
            }
        }
        return path.clone();
    }

    // 3. Fallback when path is too short (< 0.5mm) to ramp.
    moves.push(Move { kind: "rapid".into(), x: Some(path.start.0), y: Some(path.start.1), ..base.clone() });
    moves.push(Move { kind: "rapid".into(), z: Some(z_clear), ..base.clone() });
    moves.push(Move {
        kind: "linear".into(),
        z: Some(z_next),
        feed: Some(plunge_feed),
        feed_mode: Some("mm_min".into()),
        ..base.clone()
    });
    path.clone()
}

#[allow(clippy::too_many_arguments)]
fn emit_closed_loop(
    moves: &mut Vec<Move>,
    base: &Move,
    pts: &[(f64, f64)],
    z_cur: f64,
    z_next: f64,
    retract_z: f64,
    clearance_z: f64,
    feed: f64,
    plunge_feed: f64,
) {
    if pts.is_empty() {
        return;
    }
    moves.push(Move { kind: "rapid".into(), z: Some(retract_z), ..base.clone() });
    moves.push(Move { kind: "rapid".into(), x: Some(pts[0].0), y: Some(pts[0].1), ..base.clone() });
    moves.push(Move { kind: "rapid".into(), z: Some(crate::cycle_opt::live_z_approach(z_cur, 0.0, clearance_z, retract_z)), ..base.clone() });
    moves.push(Move { kind: "linear".into(), z: Some(z_next), feed: Some(plunge_feed), feed_mode: Some("mm_min".into()), ..base.clone() });
    for &(px, py) in &pts[1..] {
        moves.push(Move { kind: "linear".into(), x: Some(px), y: Some(py), z: Some(z_next), feed: Some(feed), feed_mode: Some("mm_min".into()), ..base.clone() });
    }
    moves.push(Move { kind: "linear".into(), x: Some(pts[0].0), y: Some(pts[0].1), z: Some(z_next), feed: Some(feed), feed_mode: Some("mm_min".into()), ..base.clone() });
    moves.push(Move { kind: "rapid".into(), z: Some(retract_z), ..base.clone() });
}

/// Horizontal scanline interior X-intervals of `poly` at `y` (even-odd rule).
fn polygon_x_intervals_at_y(poly: &[(f64, f64)], y: f64) -> Vec<(f64, f64)> {
    let n = poly.len();
    if n < 3 {
        return Vec::new();
    }
    let mut xs = Vec::new();
    for k in 0..n {
        let (a, b) = (poly[k], poly[(k + 1) % n]);
        if (a.1 > y) != (b.1 > y) {
            let x = a.0 + (y - a.1) * (b.0 - a.0) / (b.1 - a.1);
            xs.push(x);
        }
    }
    xs.sort_by(f64::total_cmp);
    let mut out = Vec::with_capacity(xs.len() / 2);
    for &[a, b] in xs.as_chunks::<2>().0 {
        if b > a + 1e-9 {
            out.push((a, b));
        }
    }
    out
}

/// Exact X-interval where horizontal line `Y = y` stays within distance `r` of segment `a..b`.
fn segment_capsule_x_interval(a: (f64, f64), b: (f64, f64), r: f64, y: f64) -> Option<(f64, f64)> {
    if y < a.1.min(b.1) - r - 1e-12 || y > a.1.max(b.1) + r + 1e-12 {
        return None;
    }
    let mut x_lo = f64::INFINITY;
    let mut x_hi = f64::NEG_INFINITY;
    let mut include = |x: f64| {
        x_lo = x_lo.min(x);
        x_hi = x_hi.max(x);
    };
    for p in [a, b] {
        let dy = y - p.1;
        if dy.abs() <= r {
            let dx = (r * r - dy * dy).max(0.0).sqrt();
            include(p.0 - dx);
            include(p.0 + dx);
        }
    }
    let dx = b.0 - a.0;
    let dy = b.1 - a.1;
    let len = dx.hypot(dy);
    if len > 1e-12 {
        let nx = -dy / len * r;
        let ny = dx / len * r;
        let rect = [
            (a.0 + nx, a.1 + ny),
            (b.0 + nx, b.1 + ny),
            (b.0 - nx, b.1 - ny),
            (a.0 - nx, a.1 - ny),
        ];
        for k in 0..4 {
            let (u, v) = (rect[k], rect[(k + 1) % 4]);
            if (u.1 - y).abs() < 1e-12 && (v.1 - y).abs() < 1e-12 {
                include(u.0);
                include(v.0);
            } else if (u.1 <= y && v.1 >= y) || (v.1 <= y && u.1 >= y) {
                let denom = v.1 - u.1;
                if denom.abs() > 1e-12 {
                    let t = (y - u.1) / denom;
                    include(u.0 + t * (v.0 - u.0));
                }
            }
        }
    }
    (x_lo < x_hi).then_some((x_lo, x_hi))
}

fn subtract_interval(intervals: Vec<(f64, f64)>, cut: (f64, f64), min_len: f64) -> Vec<(f64, f64)> {
    let (ia, ib) = cut;
    let mut next = Vec::with_capacity(intervals.len() + 1);
    for (a, b) in intervals {
        if ib <= a || ia >= b {
            next.push((a, b));
        } else {
            if ia > a + min_len {
                next.push((a, ia));
            }
            if ib < b - min_len {
                next.push((ib, b));
            }
        }
    }
    next
}

#[derive(Debug, Clone)]
enum IslandZone {
    Circle { cx: f64, cy: f64, r_excl: f64 },
    Rect { cx: f64, cy: f64, hx_excl: f64, hy_excl: f64 },
    Slot { p1: (f64, f64), p2: (f64, f64), r_excl: f64 },
    Poly { raw: Vec<(f64, f64)>, expand: f64 },

}

impl IslandZone {
    fn from_contour(cont: &EvaluatedContour, expand: f64) -> Option<Self> {
        for it in &cont.items {
            if it.kind == "circle" {
                let (cx, cy) = tuple_xy(it.fields.get("center")).unwrap_or((0.0, 0.0));
                let r_base = q_opt(it.fields.get("dia"))
                    .map(|d| d * 0.5)
                    .or_else(|| q_opt(it.fields.get("rad")))
                    .unwrap_or(10.0);
                return Some(Self::Circle {
                    cx,
                    cy,
                    r_excl: r_base + expand,
                });
            } else if it.kind == "rect" {
                let (cx, cy) = tuple_xy(it.fields.get("center")).unwrap_or((0.0, 0.0));
                let (w, h) = tuple_xy(it.fields.get("size")).unwrap_or((20.0, 20.0));
                return Some(Self::Rect {
                    cx,
                    cy,
                    hx_excl: w / 2.0 + expand,
                    hy_excl: h / 2.0 + expand,
                });
            } else if it.kind == "polygon" {
                if let (Some(p1), Some(p2), Some(width)) = (
                    tuple_xy(it.fields.get("from")),
                    tuple_xy(it.fields.get("to")),
                    q_opt(it.fields.get("width")),
                ) {
                    return Some(Self::Slot {
                        p1,
                        p2,
                        r_excl: width * 0.5 + expand,
                    });
                }
            }
        }
        if let Some(raw) = plain_polygon(cont) {
            return Some(Self::Poly { raw, expand });
        }
        None

    }

    fn x_intervals_at_y(&self, y: f64) -> Vec<(f64, f64)> {
        match self {
            Self::Circle { cx, cy, r_excl } => {
                let dy = y - *cy;

                if dy.abs() < *r_excl {
                    let dx = (r_excl * r_excl - dy * dy).max(0.0).sqrt();
                    vec![(cx - dx, cx + dx)]
                } else {
                    Vec::new()
                }
            }
            Self::Rect { cx, cy, hx_excl, hy_excl } => {
                if (y - *cy).abs() < *hy_excl {

                    vec![(cx - hx_excl, cx + hx_excl)]
                } else {
                    Vec::new()
                }
            }
            Self::Slot { p1, p2, r_excl } => segment_capsule_x_interval(*p1, *p2, *r_excl, y)
                .into_iter()
                .collect(),
            Self::Poly { raw, expand } => {
                let mut blocked = polygon_x_intervals_at_y(raw, y);
                for k in 0..raw.len() {
                    if let Some(iv) =
                        segment_capsule_x_interval(raw[k], raw[(k + 1) % raw.len()], *expand, y)
                    {
                        blocked.push(iv);
                    }

                }
                blocked
            }
        }
    }

    fn signed_dist(&self, x: f64, y: f64) -> f64 {
        match self {
            Self::Circle { cx, cy, r_excl } => ((x - cx).powi(2) + (y - cy).powi(2)).sqrt() - r_excl,
            Self::Rect { cx, cy, hx_excl, hy_excl } => {
                let dx = (x - cx).abs() - hx_excl;
                let dy = (y - cy).abs() - hy_excl;
                if dx > 0.0 && dy > 0.0 {
                    (dx * dx + dy * dy).sqrt()
                } else {
                    dx.max(dy)
                }
            }
            Self::Slot { p1, p2, r_excl } => point_segment_distance((x, y), *p1, *p2) - r_excl,
            Self::Poly { raw, expand } => {
                let d = point_clearance((x, y), raw);
                if point_inside_polygon((x, y), raw) {
                    -d - expand
                } else {
                    d - expand
                }
            }
        }
    }
}

fn slot_contour_geom(cont: &EvaluatedContour) -> Option<((f64, f64), (f64, f64), f64)> {
    cont.items.iter().find_map(|it| {
        if it.kind == "polygon" {
            let p1 = tuple_xy(it.fields.get("from"))?;
            let p2 = tuple_xy(it.fields.get("to"))?;
            let width = q_opt(it.fields.get("width"))?;
            Some((p1, p2, width * 0.5))
        } else {
            None
        }
    })

}

fn pocket_local_x_spans_at_y(cont: &EvaluatedContour, inset: f64, y: f64) -> Vec<(f64, f64)> {
    for it in &cont.items {
        if it.kind == "rect" {
            let (cx, cy) = tuple_xy(it.fields.get("center")).unwrap_or((0.0, 0.0));
            let (w, h) = tuple_xy(it.fields.get("size")).unwrap_or((40.0, 40.0));
            let hx = (w / 2.0 - inset).max(0.5);
            let hy = (h / 2.0 - inset).max(0.5);
            let cr = (q_or(it.fields.get("corner_rad"), 0.0) - inset).clamp(0.0, hx.min(hy));
            let dy = (y - cy).abs();
            if dy > hy + 1e-6 {
                return Vec::new();
            }
            let x_half = if cr > 0.2 && dy > hy - cr {
                let cdy = dy - (hy - cr);
                (hx - cr) + (cr * cr - cdy * cdy).max(0.0).sqrt()
            } else {
                hx
            };
            return vec![(cx - x_half, cx + x_half)];
        } else if it.kind == "circle" {
            let (cx, cy) = tuple_xy(it.fields.get("center")).unwrap_or((0.0, 0.0));
            let r = (q_or(it.fields.get("dia"), 20.0) / 2.0 - inset).max(0.5);
            let dy = (y - cy).abs();
            if dy > r + 1e-6 {
                return Vec::new();
            }
            let dx = (r * r - dy * dy).max(0.0).sqrt();
            return vec![(cx - dx, cx + dx)];
        }
    }
    if let Some((p1, p2, r_half)) = slot_contour_geom(cont) {
        let r_in = r_half - inset;
        if r_in <= 0.1 {
            return Vec::new();
        }
        return segment_capsule_x_interval(p1, p2, r_in, y)
            .into_iter()
            .filter(|&(a, b)| b - a >= 0.2)
            .collect();
    }
    if let Some(raw) = plain_polygon(cont) {
        let mut spans = polygon_x_intervals_at_y(&raw, y);
        for k in 0..raw.len() {
            if let Some(cap) =
                segment_capsule_x_interval(raw[k], raw[(k + 1) % raw.len()], inset, y)
            {
                spans = subtract_interval(spans, cap, 1e-9);
                if spans.is_empty() {
                    break;
                }
            }
        }
        spans.retain(|&(a, b)| b - a >= 0.2);
        return spans;

    }
    Vec::new()
}

fn pocket_local_bounds(cont: &EvaluatedContour, inset: f64) -> Option<(f64, f64, f64, f64)> {
    for it in &cont.items {
        if it.kind == "rect" {
            let (cx, cy) = tuple_xy(it.fields.get("center")).unwrap_or((0.0, 0.0));
            let (w, h) = tuple_xy(it.fields.get("size")).unwrap_or((40.0, 40.0));
            let hx = (w / 2.0 - inset).max(0.5);
            let hy = (h / 2.0 - inset).max(0.5);
            return Some((cx - hx, cx + hx, cy - hy, cy + hy));
        } else if it.kind == "circle" {
            let (cx, cy) = tuple_xy(it.fields.get("center")).unwrap_or((0.0, 0.0));
            let r = (q_or(it.fields.get("dia"), 20.0) / 2.0 - inset).max(0.5);
            return Some((cx - r, cx + r, cy - r, cy + r));
        }
    }
    if let Some((p1, p2, r_half)) = slot_contour_geom(cont) {
        let r_in = r_half - inset;
        if r_in > 0.1 {
            return Some((
                p1.0.min(p2.0) - r_in,
                p1.0.max(p2.0) + r_in,
                p1.1.min(p2.1) - r_in,
                p1.1.max(p2.1) + r_in,
            ));
        }
    }
    if let Some(raw) = plain_polygon(cont) {
        let (mut x0, mut x1, mut y0, mut y1) = (
            f64::INFINITY,
            f64::NEG_INFINITY,
            f64::INFINITY,
            f64::NEG_INFINITY,
        );
        for (x, y) in raw {
            x0 = x0.min(x);
            x1 = x1.max(x);
            y0 = y0.min(y);
            y1 = y1.max(y);
        }
        if x1 - x0 > 2.0 * inset && y1 - y0 > 2.0 * inset {
            return Some((x0 + inset, x1 - inset, y0 + inset, y1 - inset));
        }
    }
    None

}

fn find_island_safe_entry(
    cont: &EvaluatedContour,
    inset: f64,
    islands: &[IslandZone],
    req_helix_r: f64,
) -> Option<(f64, f64, f64)> {
    let (_x0, _x1, y0, y1) = pocket_local_bounds(cont, inset)?;
    let raw_poly = plain_polygon(cont);
    let slot_geom = slot_contour_geom(cont);

    let mut best: Option<(f64, f64, f64)> = None;
    let nx = 13usize;
    let ny = 9usize;
    for iy in 0..ny {
        let fy = (iy as f64 + 0.5) / (ny as f64);
        let y = y0 + fy * (y1 - y0);
        for (sx0, sx1) in pocket_local_x_spans_at_y(cont, inset, y) {
            for ix in 0..nx {
                let fx = (ix as f64 + 0.5) / (nx as f64);
                let x = sx0 + fx * (sx1 - sx0);
                let wall_clr = if let Some(poly) = raw_poly.as_deref() {
                    point_clearance((x, y), poly) - inset
                } else if let Some((p1, p2, r_half)) = slot_geom {
                    r_half - inset - point_segment_distance((x, y), p1, p2)

                } else {
                    (x - sx0).min(sx1 - x).min(y - y0).min(y1 - y)
                };
                let isl_clr = islands
                    .iter()
                    .map(|z| z.signed_dist(x, y))
                    .fold(f64::INFINITY, f64::min);
                let clr = wall_clr.min(isl_clr);
                if clr > 0.25 && best.is_none_or(|b| clr > b.2) {

                    best = Some((x, y, clr));
                }
            }
        }
    }
    best.map(|(x, y, clr)| {
        let hr = if req_helix_r > 0.25 {
            req_helix_r.min((clr - 0.5).max(0.0))
        } else {
            0.0
        };
        (x, y, hr)
    })
}

fn build_island_clipped_raster(
    cont: &EvaluatedContour,
    inset: f64,
    step_over: f64,
    islands: &[IslandZone],
) -> Vec<((f64, f64), (f64, f64))> {
    let Some((_, _, y0, y1)) = pocket_local_bounds(cont, inset) else {
        return Vec::new();
    };
    let mut ys = Vec::new();
    let span_y = (y1 - y0).max(0.0);
    let n_lines = ((span_y / step_over).ceil() as usize).max(1);
    for k in 0..=n_lines {
        let y = y0 + (k as f64) * (span_y / (n_lines as f64));
        ys.push(y);
    }

    let mut out = Vec::new();
    for (row_idx, y) in ys.into_iter().enumerate() {
        let mut intervals = pocket_local_x_spans_at_y(cont, inset, y);
        intervals.retain(|&(a, b)| b - a >= 0.2);

        if intervals.is_empty() {
            continue;
        }
        for isl in islands {
            for cut in isl.x_intervals_at_y(y) {
                intervals = subtract_interval(intervals, cut, 0.2);
                if intervals.is_empty() {
                    break;

                }
            }
            if intervals.is_empty() {
                break;
            }
        }
        if row_idx % 2 == 1 {
            intervals.reverse();
            for (a, b) in intervals {
                out.push(((b, y), (a, y)));
            }
        } else {
            for (a, b) in intervals {
                out.push(((a, y), (b, y)));
            }
        }
    }
    out
}

fn segment_clear_of_islands(a: (f64, f64), b: (f64, f64), islands: &[IslandZone]) -> bool {
    let exact_sampling = islands
        .iter()
        .any(|z| matches!(z, IslandZone::Poly { .. } | IslandZone::Slot { .. }));
    let steps = if exact_sampling {
        (((b.0 - a.0).hypot(b.1 - a.1) / 0.5).ceil() as usize).clamp(8, 128)
    } else {
        8usize
    };
    let tol = if exact_sampling { 0.0 } else { -0.05 };
    for s in 0..=steps {
        let t = (s as f64) / (steps as f64);
        let x = a.0 + (b.0 - a.0) * t;
        let y = a.1 + (b.1 - a.1) * t;
        if islands.iter().any(|z| z.signed_dist(x, y) < tol) {
            return false;
        }
    }
    true
}

#[derive(Debug, Clone)]
pub(crate) enum PathSeg2D {
    Line { to: (f64, f64) },
    Arc { to: (f64, f64), center: (f64, f64), ccw: bool },
}

#[derive(Debug, Clone)]
pub(crate) struct ContourPath2D {
    pub(crate) start: (f64, f64),
    pub(crate) segs: Vec<PathSeg2D>,
}

impl ContourPath2D {
    pub(crate) fn centroid(&self) -> (f64, f64) {
        let mut pts = self.outline();
        if pts.len() >= 2 {
            let first = pts[0];
            let last = *pts.last().unwrap();
            if (last.0 - first.0).hypot(last.1 - first.1) <= 1e-4 {
                pts.pop();
            }
        }
        if pts.len() >= 3 {
            let mut area2 = 0.0;
            let mut cx = 0.0;
            let mut cy = 0.0;
            for k in 0..pts.len() {
                let (x0, y0) = pts[k];
                let (x1, y1) = pts[(k + 1) % pts.len()];
                let cross = x0 * y1 - x1 * y0;
                area2 += cross;
                cx += (x0 + x1) * cross;
                cy += (y0 + y1) * cross;
            }
            if area2.abs() > 1e-6 {
                return (cx / (3.0 * area2), cy / (3.0 * area2));
            }
        }
        if !pts.is_empty() {
            let n = pts.len() as f64;
            let sx: f64 = pts.iter().map(|p| p.0).sum();
            let sy: f64 = pts.iter().map(|p| p.1).sum();
            return (sx / n, sy / n);
        }
        self.start
    }

    pub(crate) fn reversed(&self) -> Self {
        let mut prev_pts = Vec::with_capacity(self.segs.len());
        let mut cur = self.start;
        for seg in &self.segs {
            prev_pts.push(cur);
            cur = match *seg {
                PathSeg2D::Line { to } | PathSeg2D::Arc { to, .. } => to,
            };
        }
        let new_start = cur;
        let mut new_segs = Vec::with_capacity(self.segs.len());
        for (seg, start_pt) in self.segs.iter().zip(prev_pts.into_iter()).rev() {
            match *seg {
                PathSeg2D::Line { .. } => new_segs.push(PathSeg2D::Line { to: start_pt }),
                PathSeg2D::Arc { center, ccw, .. } => new_segs.push(PathSeg2D::Arc {
                    to: start_pt,
                    center,
                    ccw: !ccw,
                }),
            }
        }
        Self {
            start: new_start,
            segs: new_segs,
        }
    }
}

/// Group clipped multi-stage contour sub-paths by spatial side/region (e.g. +Y back wall vs
/// -Y front wall in Stage 1A, or -X left end vs +X right end in Stage 1B) while preserving
/// exact radial outer-to-inner order inside each cluster so each side is completed cleanly
/// before retracting once to move to the next side.
fn cluster_split_contour_passes(
    clipped: Vec<(ContourPath2D, bool)>,
    tdia: f64,
) -> Vec<Vec<(ContourPath2D, bool)>> {
    let mut clusters: Vec<Vec<(ContourPath2D, bool)>> = Vec::new();
    let mut cluster_anchors: Vec<((f64, f64), Option<(f64, f64)>)> = Vec::new();
    let max_cluster_step = (tdia * 3.0).max(30.0);

    let path_anchor = |p: &ContourPath2D| -> (f64, f64) {
        let end = p
            .segs
            .last()
            .map(|s| match *s {
                PathSeg2D::Line { to } | PathSeg2D::Arc { to, .. } => to,
            })
            .unwrap_or(p.start);
        ((p.start.0 + end.0) * 0.5, (p.start.1 + end.1) * 0.5)
    };

    for item in clipped {
        let anchor = path_anchor(&item.0);
        let dir = path_start_tangent(&item.0).map(|(dx, dy)| {
            let len = dx.hypot(dy);
            (dx / len, dy / len)
        });
        let mut best: Option<(usize, f64)> = None;
        for (idx, (ca, cdir)) in cluster_anchors.iter().enumerate() {
            // Never merge opposite-direction sides (e.g. +Y back vs -Y front on a narrow part).
            if let (Some(d1), Some(d2)) = (dir, *cdir) {
                if d1.0 * d2.0 + d1.1 * d2.1 < 0.0 {
                    continue;
                }
            }
            let d = (anchor.0 - ca.0).hypot(anchor.1 - ca.1);
            if d <= max_cluster_step && best.is_none_or(|(_, bd)| d < bd) {
                best = Some((idx, d));
            }
        }
        if let Some((idx, _)) = best {
            clusters[idx].push(item);
            cluster_anchors[idx] = (anchor, dir);
        } else {
            clusters.push(vec![item]);
            cluster_anchors.push((anchor, dir));
        }
    }
    if clusters.len() >= 3 {
        // Group fine sub-clusters (e.g. corner peels + U-shaped radial passes on the same end)
        // by macroscopic side (Left -X vs Right +X, or Rear +Y vs Front -Y) while preserving
        // exact relative outer-to-inner order within each side so all corners + roughing on one
        // end finish before jumping once to the opposite end!
        let centroids: Vec<(f64, f64)> = clusters
            .iter()
            .map(|cl| cluster_passes_centroid(cl))
            .collect();
        let (mut min_x, mut max_x, mut min_y, mut max_y) = (
            f64::INFINITY,
            f64::NEG_INFINITY,
            f64::INFINITY,
            f64::NEG_INFINITY,
        );
        for &(cx, cy) in &centroids {
            min_x = min_x.min(cx);
            max_x = max_x.max(cx);
            min_y = min_y.min(cy);
            max_y = max_y.max(cy);
        }
        let span_x = max_x - min_x;
        let span_y = max_y - min_y;
        let mid_x = 0.5 * (min_x + max_x);
        let mid_y = 0.5 * (min_y + max_y);
        let split_by_x = span_x > 40.0 && span_x >= span_y * 1.2;
        let split_by_y = !split_by_x && span_y > 40.0 && span_y >= span_x * 1.2;
        if split_by_x || split_by_y {
            let first_sign = if split_by_x { centroids[0].0 >= mid_x } else { centroids[0].1 >= mid_y };
            let mut side_a: Vec<Vec<(ContourPath2D, bool)>> = Vec::new();
            let mut side_b: Vec<Vec<(ContourPath2D, bool)>> = Vec::new();
            for (cl, (cx, cy)) in clusters.into_iter().zip(centroids.into_iter()) {
                let s = if split_by_x { cx >= mid_x } else { cy >= mid_y };
                if s == first_sign {
                    side_a.push(cl);
                } else {
                    side_b.push(cl);
                }
            }
            side_a.extend(side_b);
            return side_a;
        }
    }
    clusters
}

fn path_start_tangent(path: &ContourPath2D) -> Option<(f64, f64)> {
    let seg = path.segs.first()?;
    let (dx, dy) = match *seg {
        PathSeg2D::Line { to } => (to.0 - path.start.0, to.1 - path.start.1),
        PathSeg2D::Arc { center, ccw, .. } => {
            let rx = path.start.0 - center.0;
            let ry = path.start.1 - center.1;
            if ccw { (-ry, rx) } else { (ry, -rx) }
        }
    };
    if dx.hypot(dy) > 1e-6 { Some((dx, dy)) } else { None }
}

fn path_end_pt_and_tangent(path: &ContourPath2D) -> Option<((f64, f64), (f64, f64))> {
    let mut prev = path.start;
    let last_idx = path.segs.len().checked_sub(1)?;
    for (idx, seg) in path.segs.iter().enumerate() {
        let end = match *seg {
            PathSeg2D::Line { to } | PathSeg2D::Arc { to, .. } => to,
        };
        if idx == last_idx {
            let (dx, dy) = match *seg {
                PathSeg2D::Line { to } => (to.0 - prev.0, to.1 - prev.1),
                PathSeg2D::Arc { to, center, ccw } => {
                    let rx = to.0 - center.0;
                    let ry = to.1 - center.1;
                    if ccw { (-ry, rx) } else { (ry, -rx) }
                }
            };
            return if dx.hypot(dy) > 1e-6 {
                Some((end, (dx, dy)))
            } else {
                None
            };
        }
        prev = end;
    }
    None
}

/// For an open split `profile_outside` segment whose start or end lies over raw stock, compute a
/// safe open-air plunge/exit point strictly outside the stock rectangle (`tool_dia + 2.0mm`
/// preferred, falling back to `tr + 2.5mm` if tight against a clamp) along the outward normal,
/// verified clear of active workholding stage clamps so the end mill never plunges axially into
/// solid material.
fn open_air_point_for_split_profile(
    pt: (f64, f64),
    tangent: (f64, f64),
    climb: bool,
    sx: f64,
    sy: f64,
    tdia: f64,
    stage_ctx: Option<(&crate::workholding_stages::WorkholdingStage, &HashMap<String, EvalVal>, f64, f64)>,
) -> Option<(f64, f64)> {
    let tr = tdia * 0.5;
    let half_x = sx * 0.5;
    let half_y = sy * 0.5;
    let min_air_edge = tr + 2.0;
    if pt.0.abs() >= half_x + min_air_edge - 1e-4 || pt.1.abs() >= half_y + min_air_edge - 1e-4 {
        return None;
    }
    let t_len = tangent.0.hypot(tangent.1);
    if t_len < 1e-6 {
        return None;
    }
    let (tx, ty) = (tangent.0 / t_len, tangent.1 / t_len);
    // For profile_outside: CW (climb) keeps material on RIGHT -> outward air is LEFT (-ty, +tx).
    let (nx, ny) = if climb { (-ty, tx) } else { (ty, -tx) };

    // Try generous `dia + 2.0mm` outside stock first, then fall back to `tr + 2.5mm` if a clamp blocks.
    for stock_air_margin in [tdia + 2.0, tr + 2.5] {
        let cands = [
            (pt.0, half_y + stock_air_margin),
            (pt.0, -(half_y + stock_air_margin)),
            (half_x + stock_air_margin, pt.1),
            (-(half_x + stock_air_margin), pt.1),
        ];
        let mut best: Option<((f64, f64), f64)> = None;
        for cand in cands {
            let dx = cand.0 - pt.0;
            let dy = cand.1 - pt.1;
            let dist = dx.hypot(dy);
            if dist < 1e-4 {
                continue;
            }
            let dot = (dx * nx + dy * ny) / dist;
            if dot < 0.25 {
                continue;
            }
            if let Some((stage, tool, z_bot, clamp_clr)) = stage_ctx {
                if !crate::workholding_stages::segment_clear_of_stage(
                    cand.0, cand.1, pt.0, pt.1, stage, tool, z_bot, clamp_clr,
                ) {
                    continue;
                }
            }
            if best.is_none_or(|(_, bd)| dist < bd) {
                best = Some((cand, dist));
            }
        }
        if let Some((p, _)) = best {
            return Some(p);
        }
    }
    None
}

fn emit_contour_path_moves(
    moves: &mut Vec<Move>,
    path: &ContourPath2D,
    z_next: f64,
    feed: f64,
    base: &Move,
) {
    emit_contour_path_moves_scaled(moves, path, z_next, feed, None, base);
}

/// Emit 2D contour path moves at `z_next`, optionally applying inverse-radius feedrate
/// compensation on concave internal arcs (`Some((tool_radius, concave_ccw))`) so the outer
/// cutting edge maintains the programmed chip load instead of accelerating by `(R + r) / R`.
pub(crate) fn emit_contour_path_moves_scaled(
    moves: &mut Vec<Move>,
    path: &ContourPath2D,
    z_next: f64,
    feed: f64,
    concave_arc: Option<(f64, bool)>,
    base: &Move,
) {
    let mut cur = path.start;
    for seg in &path.segs {
        match *seg {
            PathSeg2D::Line { to } => {
                if (to.0 - cur.0).hypot(to.1 - cur.1) > 1e-4 {
                    moves.push(Move {
                        kind: "linear".into(),
                        x: Some(to.0),
                        y: Some(to.1),
                        z: Some(z_next),
                        feed: Some(feed),
                        feed_mode: Some("mm_min".into()),
                        ..base.clone()
                    });
                    cur = to;
                }
            }
            PathSeg2D::Arc { to, center, ccw } => {
                let arc_feed = if let Some((tr, concave_ccw)) = concave_arc {
                    if ccw == concave_ccw && tr > 0.1 {
                        let r_path = (cur.0 - center.0).hypot(cur.1 - center.1);
                        let scale = if r_path > 1e-4 {
                            (r_path / (r_path + tr)).clamp(0.25, 1.0)
                        } else {
                            0.25
                        };
                        if scale < 0.92 {
                            ((feed * scale) * 10.0).round() / 10.0
                        } else {
                            feed
                        }
                    } else {
                        feed
                    }
                } else {
                    feed
                };
                moves.push(Move {
                    kind: if ccw { "arc_ccw".into() } else { "arc_cw".into() },
                    x: Some(to.0),
                    y: Some(to.1),
                    z: Some(z_next),
                    i: Some(center.0 - cur.0),
                    j: Some(center.1 - cur.1),
                    feed: Some(arc_feed),
                    feed_mode: Some("mm_min".into()),
                    ..base.clone()
                });
                cur = to;
            }
        }
    }
}

pub(crate) fn build_mill_tool_ref_meta(
    setup: &crate::expander::ExpandedSetup,
    tool_name: &str,
    tool: &HashMap<String, EvalVal>,
    cut_dir: &str,
) -> serde_json::Value {
    let tool_type = tool.get("type").and_then(EvalVal::as_str).unwrap_or("");
    let dia = q_or(tool.get("dia"), 0.0);
    let length_ref = resolve_length_ref(tool);
    let gauge_len = q_opt(tool.get("gauge_len"));
    let mut comp_mode = crate::validator::parse_mill_comp_mode(tool.get("comp_mode"))
        .ok()
        .flatten()
        .unwrap_or(MillCompMode::Cam);
    let mut depth_ref = crate::validator::parse_depth_ref(tool.get("depth_ref"))
        .ok()
        .flatten();
    for st in &setup.steps {
        for op in &st.ops {
            if op.fields.get("tool").and_then(EvalVal::as_str) != Some(tool_name) {
                continue;
            }
            if matches!(
                op.kind.as_str(),
                "profile_outside" | "profile_inside" | "pocket" | "thread_mill"
            ) {
                let op_cm = resolve_mill_comp_mode(op, tool);
                if op_cm != MillCompMode::Cam {
                    comp_mode = op_cm;
                }
            }
            if op.kind == "drill" {
                if let Some(dr) = resolve_explicit_depth_ref(op, tool) {
                    depth_ref = Some(dr);
                }
            }
        }
    }
    let crc = if cut_dir == "conventional" { "G42" } else { "G41" };
    let mut obj = serde_json::Map::new();
    obj.insert("ref_summary".into(), json!(true));
    obj.insert("tool".into(), json!(tool_name));
    obj.insert("tool_type".into(), json!(tool_type));
    obj.insert("dia_mm".into(), json!(dia));
    obj.insert("length_ref".into(), json!(length_ref.as_str()));
    obj.insert("length_ref_label".into(), json!(length_ref.header_label()));
    if let Some(gl) = gauge_len {
        obj.insert("gauge_len_mm".into(), json!(gl));
    }
    if let Some(dr) = depth_ref {
        obj.insert("depth_ref".into(), json!(dr.as_str()));
    }
    obj.insert("comp_mode".into(), json!(comp_mode.as_str()));
    obj.insert("crc".into(), json!(crc));
    serde_json::Value::Object(obj)
}

/// If `path` is a closed contour containing at least one straight segment, rotate it to start at
/// the midpoint of its longest straight segment so CRC `G41`/`G42` lead-in & lead-out occur cleanly
/// on a smooth straight wall away from any sharp corners.
fn split_path_at_mid_straight(path: &ContourPath2D) -> ContourPath2D {
    crate::profile_opt::rotate_to_longest_straight_midpoint(path)
}

pub(crate) fn seg_unit_tangent_at_start(from: (f64, f64), seg: &PathSeg2D) -> Option<(f64, f64)> {
    match *seg {
        PathSeg2D::Line { to } => {
            let dx = to.0 - from.0;
            let dy = to.1 - from.1;
            let len = dx.hypot(dy);
            (len > 1e-6).then_some((dx / len, dy / len))
        }
        PathSeg2D::Arc { center, ccw, .. } => {
            let rx = from.0 - center.0;
            let ry = from.1 - center.1;
            let r = rx.hypot(ry);
            if r <= 1e-6 {
                None
            } else if ccw {
                Some((-ry / r, rx / r))
            } else {
                Some((ry / r, -rx / r))
            }
        }
    }
}

pub(crate) fn seg_unit_tangent_at_end(from: (f64, f64), seg: &PathSeg2D) -> Option<(f64, f64)> {
    match *seg {
        PathSeg2D::Line { to } => {
            let dx = to.0 - from.0;
            let dy = to.1 - from.1;
            let len = dx.hypot(dy);
            (len > 1e-6).then_some((dx / len, dy / len))
        }
        PathSeg2D::Arc { to, center, ccw } => {
            let rx = to.0 - center.0;
            let ry = to.1 - center.1;
            let r = rx.hypot(ry);
            if r <= 1e-6 {
                None
            } else if ccw {
                Some((-ry / r, rx / r))
            } else {
                Some((ry / r, -rx / r))
            }
        }
    }
}

pub(crate) fn contour_path_lead_points(
    path: &ContourPath2D,
    crc_code: &str,
    lead_in_mm: f64,
    lead_out_mm: f64,
) -> ((f64, f64), (f64, f64)) {
    let elems = path.elements();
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
    (
        (path.start.0 + n_in.0 * lead_in_mm, path.start.1 + n_in.1 * lead_in_mm),
        (end_pt.0 + n_out.0 * lead_out_mm, end_pt.1 + n_out.1 * lead_out_mm),
    )
}

pub(crate) fn parse_lead_arc_rad(v: Option<&EvalVal>) -> Option<f64> {
    match v {
        Some(EvalVal::Call { name, kwargs, args }) if name == "arc" => {
            q_opt(kwargs.get("rad"))
                .or_else(|| q_opt(kwargs.get("r")))
                .or_else(|| q_opt(kwargs.get("radius")))
                .or_else(|| args.first().and_then(|a| q_opt(Some(a))))
                .filter(|&r| r > 0.05)
        }
        _ => None,
    }
}

/// Issue #45 #4 & PR #51 H2/H3: Recorded XY cutting centerline zone & cut depth of a
/// stage-split `pocket`/`rest_pocket`.
#[derive(Debug, Clone)]
struct StagePocketClearedZone {
    tool_r: f64,
    leave_w: f64,
    z_bottom: f64,
    bbox: (f64, f64, f64, f64),
    linear_bbox: Option<(f64, f64, f64, f64)>,
    segs: Vec<((f64, f64), (f64, f64))>,
    linear_segs: Vec<((f64, f64), (f64, f64))>,
}

impl StagePocketClearedZone {
    fn from_segs(
        tool_r: f64,
        leave_w: f64,
        z_bottom: f64,
        segs: Vec<((f64, f64), (f64, f64))>,
        linear_segs: Vec<((f64, f64), (f64, f64))>,
    ) -> Option<Self> {
        if segs.is_empty() || !z_bottom.is_finite() {
            return None;
        }
        let (mut x0, mut x1, mut y0, mut y1) = (
            f64::INFINITY,
            f64::NEG_INFINITY,
            f64::INFINITY,
            f64::NEG_INFINITY,
        );
        for &(a, b) in &segs {
            x0 = x0.min(a.0).min(b.0);
            x1 = x1.max(a.0).max(b.0);
            y0 = y0.min(a.1).min(b.1);
            y1 = y1.max(a.1).max(b.1);
        }
        let linear_bbox = if linear_segs.is_empty() {
            None
        } else {
            let (mut lx0, mut lx1, mut ly0, mut ly1) = (
                f64::INFINITY,
                f64::NEG_INFINITY,
                f64::INFINITY,
                f64::NEG_INFINITY,
            );
            for &(a, b) in &linear_segs {
                lx0 = lx0.min(a.0).min(b.0);
                lx1 = lx1.max(a.0).max(b.0);
                ly0 = ly0.min(a.1).min(b.1);
                ly1 = ly1.max(a.1).max(b.1);
            }
            Some((lx0, lx1, ly0, ly1))
        };
        Some(Self {
            tool_r,
            leave_w,
            z_bottom,
            bbox: (x0, x1, y0, y1),
            linear_bbox,
            segs,
            linear_segs,
        })
    }

    /// True if this roughed pocket stage actually cut at least as deep as `target_z`
    /// (preventing a shallower pocket from falsely certifying a deeper `profile_inside` plunge).
    fn covers_z(&self, target_z: f64) -> bool {
        self.z_bottom <= target_z + 0.05
    }

    /// True if a `profile_inside` finish point `pt` (with inward wall normal `inward_n`
    /// and tool radius `fin_tr`) lies within the wall-finish envelope backed by this roughed
    /// pocket stage. When `is_controller` is true (`comp_mode: controller`), `pt` lies on the
    /// nominal contour wall rather than tool center, so we shift inward by an additional `+ fin_tr`
    /// to map to tool-center space before matching the pocket cutting envelope.
    fn covers_wall_pt_with_normal(
        &self,
        pt: (f64, f64),
        inward_n: (f64, f64),
        fin_tr: f64,
        is_arc: bool,
        is_controller: bool,
    ) -> bool {
        let ctrl_shift = if is_controller { fin_tr } else { 0.0 };
        let shift = (ctrl_shift + self.leave_w + (self.tool_r - fin_tr).max(0.0)).max(0.0);
        let shifted = (pt.0 + inward_n.0 * shift, pt.1 + inward_n.1 * shift);
        let tol = 0.03;
        if shifted.0 < self.bbox.0 - tol
            || shifted.0 > self.bbox.1 + tol
            || shifted.1 < self.bbox.2 - tol
            || shifted.1 > self.bbox.3 + tol
        {
            return false;
        }
        let check_segs = if !is_arc && !self.linear_segs.is_empty() {
            &self.linear_segs
        } else {
            &self.segs
        };
        point_dist_to_segs(shifted, check_segs) <= tol
    }

    /// True if an interior open-air plunge / lead-in tool-center point `pt` lies strictly inside
    /// the already-roughed interior of this pocket stage (never past the roughed seam).
    fn covers_interior_pt(&self, pt: (f64, f64), fin_tr: f64) -> bool {
        let extra_r = (self.tool_r - fin_tr).max(0.0);
        let pad = extra_r + 0.05;
        let check_bbox = self.linear_bbox.unwrap_or(self.bbox);
        let in_lin_bbox = pt.0 >= check_bbox.0 - pad
            && pt.0 <= check_bbox.1 + pad
            && pt.1 >= check_bbox.2 - pad
            && pt.1 <= check_bbox.3 + pad;
        let in_full_bbox = pt.0 >= self.bbox.0 - pad
            && pt.0 <= self.bbox.1 + pad
            && pt.1 >= self.bbox.2 - pad
            && pt.1 <= self.bbox.3 + pad;
        if !in_full_bbox {
            return false;
        }
        let d = point_dist_to_segs(pt, &self.segs);
        // Strictly on/inside the swept pocket centerline (within `extra_r + 0.02mm`), OR
        // between adjacent pocket stepover lanes strictly inside the linear pocket bounds!
        d <= extra_r + 0.02
            || (in_lin_bbox && (d <= self.leave_w + extra_r + 0.05 || d <= (self.tool_r * 0.48 + extra_r)))
    }
}

fn extract_xy_cutting_segs(
    moves: &[Move],
    z_top: f64,
) -> Option<(Vec<((f64, f64), (f64, f64))>, Vec<((f64, f64), (f64, f64))>, f64)> {
    let mut segs = Vec::new();
    let mut linear_segs = Vec::new();
    let mut cur_x: Option<f64> = None;
    let mut cur_y: Option<f64> = None;
    let mut cur_z: Option<f64> = None;
    let mut min_cut_z = f64::INFINITY;
    for mv in moves {
        let nx = mv.x.or(cur_x);
        let ny = mv.y.or(cur_y);
        let nz = mv.z.or(cur_z);
        let at_cut_depth = nz.is_some_and(|z| z < z_top - 1e-4);
        if at_cut_depth {
            if let (Some(px), Some(py), Some(qx), Some(qy)) = (cur_x, cur_y, nx, ny) {
                if (qx - px).hypot(qy - py) > 1e-4 {
                    match mv.kind.as_str() {
                        "linear" => {
                            segs.push(((px, py), (qx, qy)));
                            linear_segs.push(((px, py), (qx, qy)));
                            if let Some(z) = nz {
                                min_cut_z = min_cut_z.min(z);
                            }
                        }
                        "arc_cw" | "arc_ccw" => {
                            if let Some(z) = nz {
                                min_cut_z = min_cut_z.min(z);
                            }
                            let cx = px + mv.i.unwrap_or(0.0);
                            let cy = py + mv.j.unwrap_or(0.0);
                            let r = (px - cx).hypot(py - cy);
                            if r > 1e-4 {
                                let a0 = (py - cy).atan2(px - cx);
                                let a1 = (qy - cy).atan2(qx - cx);
                                let ccw = mv.kind == "arc_ccw";
                                let mut sweep = if ccw {
                                    let mut s = a1 - a0;
                                    if s <= 1e-6 { s += std::f64::consts::TAU; }
                                    s
                                } else {
                                    let mut s = a0 - a1;
                                    if s <= 1e-6 { s += std::f64::consts::TAU; }
                                    -s
                                };
                                if (qx - px).hypot(qy - py) < 1e-3 {
                                    sweep = if ccw { std::f64::consts::TAU } else { -std::f64::consts::TAU };
                                }
                                let n = 8usize;
                                let mut prev = (px, py);
                                for k in 1..=n {
                                    let ang = a0 + sweep * (k as f64 / n as f64);
                                    let next = if k == n { (qx, qy) } else { (cx + r * ang.cos(), cy + r * ang.sin()) };
                                    segs.push((prev, next));
                                    prev = next;
                                }
                            } else {
                                segs.push(((px, py), (qx, qy)));
                            }
                        }
                        _ => {}
                    }
                }
            }
        }
        cur_x = nx;
        cur_y = ny;
        cur_z = nz;
    }
    if segs.is_empty() || !min_cut_z.is_finite() {
        None
    } else {
        Some((segs, linear_segs, min_cut_z))
    }
}

fn point_dist_to_seg(p: (f64, f64), a: (f64, f64), b: (f64, f64)) -> f64 {
    let dx = b.0 - a.0;
    let dy = b.1 - a.1;
    let l2 = dx * dx + dy * dy;
    if l2 <= 1e-12 {
        return (p.0 - a.0).hypot(p.1 - a.1);
    }
    let t = (((p.0 - a.0) * dx + (p.1 - a.1) * dy) / l2).clamp(0.0, 1.0);
    let qx = a.0 + dx * t;
    let qy = a.1 + dy * t;
    (p.0 - qx).hypot(p.1 - qy)
}

fn point_dist_to_segs(p: (f64, f64), segs: &[((f64, f64), (f64, f64))]) -> f64 {
    segs.iter()
        .map(|&(a, b)| point_dist_to_seg(p, a, b))
        .fold(f64::INFINITY, f64::min)
}

fn eval_seg_at_frac(from: (f64, f64), seg: &PathSeg2D, frac: f64) -> (f64, f64) {
    let t = frac.clamp(0.0, 1.0);
    match *seg {
        PathSeg2D::Line { to } => (from.0 + (to.0 - from.0) * t, from.1 + (to.1 - from.1) * t),
        PathSeg2D::Arc { to, center, ccw } => {
            let r = (from.0 - center.0).hypot(from.1 - center.1);
            if r <= 1e-6 {
                return to;
            }
            let a0 = (from.1 - center.1).atan2(from.0 - center.0);
            let a1 = (to.1 - center.1).atan2(to.0 - center.0);
            let sweep = if ccw {
                let mut s = a1 - a0;
                if s <= 1e-6 { s += std::f64::consts::TAU; }
                s
            } else {
                let mut s = a0 - a1;
                if s <= 1e-6 { s += std::f64::consts::TAU; }
                -s
            };
            let ang = a0 + sweep * t;
            (center.0 + r * ang.cos(), center.1 + r * ang.sin())
        }
    }
}

fn trim_open_path_from_start(path: &ContourPath2D, trim_len: f64) -> Option<ContourPath2D> {
    if trim_len <= 1e-6 {
        return Some(path.clone());
    }
    let mut rem = trim_len;
    let mut cur = path.start;
    for (idx, seg) in path.segs.iter().enumerate() {
        let slen = seg.length(cur);
        if slen > rem + 1e-4 {
            let frac = (rem / slen).clamp(0.0, 1.0);
            let new_start = eval_seg_at_frac(cur, seg, frac);
            let mut new_segs = Vec::with_capacity(path.segs.len() - idx);
            new_segs.push(seg.clone());
            new_segs.extend(path.segs[idx + 1..].iter().cloned());
            return Some(ContourPath2D {
                start: new_start,
                segs: new_segs,
            });
        }
        rem -= slen;
        cur = seg.end();
    }
    None
}

fn trim_open_path_from_end(path: &ContourPath2D, trim_len: f64) -> Option<ContourPath2D> {
    if trim_len <= 1e-6 {
        return Some(path.clone());
    }
    let rev = path.reversed();
    let trimmed = trim_open_path_from_start(&rev, trim_len)?;
    Some(trimmed.reversed())
}

fn eval_seg_pt_and_tan_at_frac(from: (f64, f64), seg: &PathSeg2D, frac: f64) -> ((f64, f64), (f64, f64)) {
    let t = frac.clamp(0.0, 1.0);
    match *seg {
        PathSeg2D::Line { to } => {
            let dx = to.0 - from.0;
            let dy = to.1 - from.1;
            let l = dx.hypot(dy).max(1e-9);
            ((from.0 + dx * t, from.1 + dy * t), (dx / l, dy / l))
        }
        PathSeg2D::Arc { to, center, ccw } => {
            let r = (from.0 - center.0).hypot(from.1 - center.1);
            if r <= 1e-6 {
                return (to, (1.0, 0.0));
            }
            let a0 = (from.1 - center.1).atan2(from.0 - center.0);
            let a1 = (to.1 - center.1).atan2(to.0 - center.0);
            let sweep = if ccw {
                let mut s = a1 - a0;
                if s <= 1e-6 { s += std::f64::consts::TAU; }
                s
            } else {
                let mut s = a0 - a1;
                if s <= 1e-6 { s += std::f64::consts::TAU; }
                -s
            };
            let ang = a0 + sweep * t;
            let pt = (center.0 + r * ang.cos(), center.1 + r * ang.sin());
            let tan = if ccw { (-ang.sin(), ang.cos()) } else { (ang.sin(), -ang.cos()) };
            (pt, tan)
        }
    }
}

/// PR #51 H1: Arc-length coverage metadata for a single emitted split `profile_inside` path.
#[derive(Debug, Clone)]
struct SplitInsidePassMeta {
    cov_key: (String, [i64; 7], i64, i64, i64, usize),
    total_len: f64,
    n_bins: usize,
    is_closed: bool,
    s_start: f64,
    s_span: f64,
}

fn mill3_point_face_ready(
    x: f64,
    y: f64,
    r: f64,
    stage_idx: usize,
    op_z_top: f64,
    face_plans: &[(f64, crate::workholding_stages::FaceMillStagePlan)],
) -> bool {
    for (face_to_z, plan) in face_plans {
        if !plan.stage_z_states.is_empty() {
            if plan.ready_stage_for_point_at_z(x, y, r, op_z_top) > stage_idx {
                return false;
            }
        } else if op_z_top <= *face_to_z + 0.05 && plan.ready_stage_for_point(x, y, r) > stage_idx {
            return false;
        }
    }
    true
}

fn eval_path_pt_tan_arc_at_s(
    path: &ContourPath2D,
    total_len: f64,
    is_closed: bool,
    s_raw: f64,
) -> ((f64, f64), (f64, f64), bool) {
    let s = if is_closed && total_len > 1e-6 {
        s_raw.rem_euclid(total_len)
    } else {
        s_raw.clamp(0.0, total_len)
    };
    let mut acc = 0.0;
    let mut cur = path.start;
    for seg in &path.segs {
        let sl = seg.length(cur);
        if acc + sl >= s - 1e-9 && sl > 1e-9 {
            let (pt, tan) = eval_seg_pt_and_tan_at_frac(cur, seg, ((s - acc) / sl).clamp(0.0, 1.0));
            return (pt, tan, matches!(*seg, PathSeg2D::Arc { .. }));
        }
        acc += sl;
        cur = seg.end();
    }
    let last_tan = path_end_pt_and_tangent(path)
        .map(|(_, t)| {
            let l = t.0.hypot(t.1).max(1e-9);
            (t.0 / l, t.1 / l)
        })
        .unwrap_or((1.0, 0.0));
    let last_is_arc = path.segs.last().is_some_and(|s| matches!(*s, PathSeg2D::Arc { .. }));
    (path.end(), last_tan, last_is_arc)
}

fn extract_ring_subpath(path: &ContourPath2D, s0: f64, s1: f64) -> Option<ContourPath2D> {
    if s1 - s0 <= 0.1 || path.segs.is_empty() {
        return None;
    }
    let mut acc = 0.0f64;
    let mut cur = path.start;
    let mut start_pt: Option<(f64, f64)> = None;
    let mut out_segs: Vec<PathSeg2D> = Vec::new();
    for seg in &path.segs {
        let sl = seg.length(cur);
        let seg_end = acc + sl;
        if sl > 1e-6 && seg_end > s0 + 1e-5 && acc < s1 - 1e-5 {
            let f0 = ((s0 - acc) / sl).clamp(0.0, 1.0);
            let f1 = ((s1 - acc) / sl).clamp(0.0, 1.0);
            if f1 - f0 > 1e-6 {
                let p0 = eval_seg_at_frac(cur, seg, f0);
                let p1 = eval_seg_at_frac(cur, seg, f1);
                // Guard against emitting a tiny zero-chord arc slice (which G02/G03 treats as a full 360° circle)
                if (f1 - f0) < 0.99 && (p1.0 - p0.0).hypot(p1.1 - p0.1) <= 1e-4 {
                    acc = seg_end;
                    cur = seg.end();
                    continue;
                }
                if start_pt.is_none() {
                    start_pt = Some(p0);
                }
                let sub_seg = match *seg {
                    PathSeg2D::Line { .. } => PathSeg2D::Line { to: p1 },
                    PathSeg2D::Arc { center, ccw, .. } => PathSeg2D::Arc { to: p1, center, ccw },
                };
                out_segs.push(sub_seg);
            }
        }
        acc = seg_end;
        cur = seg.end();
    }
    start_pt
        .filter(|_| !out_segs.is_empty())
        .map(|start| ContourPath2D { start, segs: out_segs })
}

/// PR #51 H1 + H2 + H3: Plan split `profile_inside` sub-paths for Stage `s_idx` using
/// actual finished wall coverage from stages `0..s_idx`, stage clamp clearance (accounting
/// for `MillCompMode::Controller` nominal-wall `+ tr` inward shift), top-face readiness,
/// and cumulative depth-certified roughed pocket coverage. Any wall clipped by an earlier
/// stage's pocket seam or trimmed by arc lead-in/out is automatically inherited by Stage `s_idx`
/// plus `blend_overlap_mm`, guaranteeing 100% continuous wall coverage with zero seam ridge.
#[allow(clippy::too_many_arguments)]
fn plan_split_profile_inside_for_stage(
    cfg: &crate::workholding_stages::StageConfig,
    s_idx: usize,
    min_stage: usize,
    ring: &ContourPath2D,
    tool: &HashMap<String, EvalVal>,
    fin_tr: f64,
    crc_code: &str,
    is_controller: bool,
    z_top: f64,
    z_bot: f64,
    face_plans: &[(f64, crate::workholding_stages::FaceMillStagePlan)],
    pocket_zones: &[StagePocketClearedZone],
    prev_covered_opt: Option<&[bool]>,
    req_lead_arc_r: Option<f64>,
    cov_key: &(String, [i64; 7], i64, i64, i64, usize),
) -> Vec<(ContourPath2D, bool, SplitInsidePassMeta)> {
    let total_len = crate::profile_opt::path_total_length(ring);
    let n_stages = cfg.stages.len();
    if total_len <= 1e-4 || s_idx < min_stage || s_idx >= n_stages {
        return Vec::new();
    }
    let is_closed = crate::profile_opt::is_closed_path(ring);
    let n_bins = ((total_len / 0.5).ceil() as usize).clamp(32, 4000);
    let ds = total_len / (n_bins as f64);
    let prev_covered: Vec<bool> = match prev_covered_opt {
        Some(v) if v.len() == n_bins => v.to_vec(),
        _ => vec![false; n_bins],
    };
    if prev_covered.iter().all(|&c| c) {
        return Vec::new();
    }
    let inward_normal = |t: (f64, f64)| -> (f64, f64) {
        if crc_code == "G42" { (t.1, -t.0) } else { (-t.1, t.0) }
    };
    let pt_to_tool_center = |pt: (f64, f64), tan: (f64, f64)| -> (f64, f64) {
        if is_controller {
            let n = inward_normal(tan);
            (pt.0 + n.0 * fin_tr, pt.1 + n.1 * fin_tr)
        } else {
            pt
        }
    };
    let in_wall = |pt: (f64, f64), tan: (f64, f64), is_arc: bool| -> bool {
        let n = inward_normal(tan);
        pocket_zones
            .iter()
            .any(|z| z.covers_wall_pt_with_normal(pt, n, fin_tr, is_arc, is_controller))
    };

    let bin_clamp_face_clear = |st_i: usize, bin_i: usize| -> bool {
        let stage = &cfg.stages[st_i];
        let s_a = (bin_i as f64) * ds;
        let s_m = (bin_i as f64 + 0.5) * ds;
        let s_b = ((bin_i + 1) as f64) * ds;
        let (pa, ta, _) = eval_path_pt_tan_arc_at_s(ring, total_len, is_closed, s_a);
        let (pm, tm, _) = eval_path_pt_tan_arc_at_s(ring, total_len, is_closed, s_m);
        let (pb, tb, _) = eval_path_pt_tan_arc_at_s(ring, total_len, is_closed, s_b);
        let tca = pt_to_tool_center(pa, ta);
        let tcm = pt_to_tool_center(pm, tm);
        let tcb = pt_to_tool_center(pb, tb);
        crate::workholding_stages::point_clear_of_stage(tca.0, tca.1, stage, tool, z_bot, cfg.clamp_clearance_mm)
            && crate::workholding_stages::point_clear_of_stage(tcm.0, tcm.1, stage, tool, z_bot, cfg.clamp_clearance_mm)
            && crate::workholding_stages::point_clear_of_stage(tcb.0, tcb.1, stage, tool, z_bot, cfg.clamp_clearance_mm)
            && mill3_point_face_ready(tcm.0, tcm.1, 0.5, st_i, z_top, face_plans)
    };

    let mut usable_bin = vec![false; n_bins];
    for i in 0..n_bins {
        if !bin_clamp_face_clear(s_idx, i) {
            continue;
        }
        let pocket_ok = if pocket_zones.is_empty() {
            true
        } else {
            let s_a = (i as f64) * ds;
            let s_m = (i as f64 + 0.5) * ds;
            let s_b = ((i + 1) as f64) * ds;
            let (pa, ta, aa) = eval_path_pt_tan_arc_at_s(ring, total_len, is_closed, s_a);
            let (pm, tm, am) = eval_path_pt_tan_arc_at_s(ring, total_len, is_closed, s_m);
            let (pb, tb, ab) = eval_path_pt_tan_arc_at_s(ring, total_len, is_closed, s_b);
            in_wall(pa, ta, aa) && in_wall(pm, tm, am) && in_wall(pb, tb, ab)
        };
        usable_bin[i] = pocket_ok;
    }

    // If the entire closed loop is usable in this stage and nothing was cut in prior stages, emit intact!
    if is_closed && prev_covered.iter().all(|&c| !c) && usable_bin.iter().all(|&b| b) {
        return vec![(
            ring.clone(),
            true,
            SplitInsidePassMeta {
                cov_key: cov_key.clone(),
                total_len,
                n_bins,
                is_closed,
                s_start: 0.0,
                s_span: total_len,
            },
        )];
    }

    let mut cut_bin = vec![false; n_bins];
    for i in 0..n_bins {
        if !prev_covered[i] && usable_bin[i] {
            cut_bin[i] = true;
        }
    }

    // Suppress tiny isolated fragments (< 4mm) in earlier stages whenever a later stage covers them cleanly
    let min_frag_bins = ((4.0 / ds).ceil() as usize).max(1);
    if s_idx + 1 < n_stages {
        let mut i = 0usize;
        while i < n_bins {
            if !cut_bin[i] {
                i += 1;
                continue;
            }
            let start = i;
            while i < n_bins && cut_bin[i] {
                i += 1;
            }
            let end = i;
            let wraps = is_closed && ((start == 0 && cut_bin[n_bins - 1]) || (end == n_bins && cut_bin[0]));
            if !wraps && (end - start) < min_frag_bins {
                let all_covered_later = (start..end).all(|k| {
                    ((s_idx + 1)..n_stages).any(|ns| bin_clamp_face_clear(ns, k))
                });
                if all_covered_later {
                    for k in start..end {
                        cut_bin[k] = false;
                    }
                }
            }
        }
    }

    if !cut_bin.iter().any(|&b| b) {
        return Vec::new();
    }

    // Expand blend overlap along usable bins adjacent to newly cut runs whenever earlier stages
    // already finished adjacent wall segments, guaranteeing continuous overlap past Stage 1A's
    // ACTUAL finished boundary (post pocket-clip & post arc-trimming!).
    let any_prev_covered = prev_covered.iter().any(|&c| c);
    let extra_arc_ov = if req_lead_arc_r.is_some() {
        (0.25 * fin_tr).clamp(0.5, 1.5)
    } else {
        0.0
    };
    let eff_overlap_mm = cfg.blend_overlap_mm.max(extra_arc_ov);
    let ov_bins = ((eff_overlap_mm / ds).ceil() as usize).min(n_bins / 4);
    if ov_bins > 0 && (s_idx > min_stage || any_prev_covered) {
        let orig_cut = cut_bin.clone();
        for i in 0..n_bins {
            if !orig_cut[i] {
                continue;
            }
            let prev_i = if i == 0 {
                if is_closed { Some(n_bins - 1) } else { None }
            } else {
                Some(i - 1)
            };
            if prev_i.is_some_and(|p| !orig_cut[p]) {
                for step in 1..=ov_bins {
                    let idx = if i >= step {
                        Some(i - step)
                    } else if is_closed {
                        Some(n_bins + i - step)
                    } else {
                        None
                    };
                    if let Some(k) = idx {
                        if usable_bin[k] {
                            cut_bin[k] = true;
                        } else {
                            break;
                        }
                    }
                }
            }
            let next_i = if i + 1 == n_bins {
                if is_closed { Some(0) } else { None }
            } else {
                Some(i + 1)
            };
            if next_i.is_some_and(|nx| !orig_cut[nx]) {
                for step in 1..=ov_bins {
                    let idx = if i + step < n_bins {
                        Some(i + step)
                    } else if is_closed {
                        Some((i + step) % n_bins)
                    } else {
                        None
                    };
                    if let Some(k) = idx {
                        if usable_bin[k] {
                            cut_bin[k] = true;
                        } else {
                            break;
                        }
                    }
                }
            }
        }
    }

    // Convert contiguous `cut_bin` runs into exact `ContourPath2D` sub-paths
    let mut runs: Vec<(usize, usize)> = Vec::new();
    let mut cur_start: Option<usize> = None;
    for i in 0..n_bins {
        if cut_bin[i] {
            if cur_start.is_none() {
                cur_start = Some(i);
            }
        } else if let Some(st) = cur_start.take() {
            runs.push((st, i));
        }
    }
    if let Some(st) = cur_start {
        runs.push((st, n_bins));
    }

    let mut raw_entries: Vec<(ContourPath2D, bool, f64, f64)> = Vec::new();
    if is_closed && runs.len() >= 2 && runs[0].0 == 0 && runs.last().unwrap().1 == n_bins {
        let last_run = runs.pop().unwrap();
        let first_run = runs.remove(0);
        let s_tail = (last_run.0 as f64) * ds;
        let s_head = (first_run.1 as f64) * ds;
        let p_tail = extract_ring_subpath(ring, s_tail, total_len);
        let p_head = extract_ring_subpath(ring, 0.0, s_head);
        if let (Some(mut tail), Some(head)) = (p_tail, p_head) {
            tail.segs.extend(head.segs);
            raw_entries.push((tail, false, s_tail, (total_len - s_tail) + s_head));
        } else if let Some(p) = extract_ring_subpath(ring, s_tail, total_len) {
            raw_entries.push((p, false, s_tail, total_len - s_tail));
        } else if let Some(p) = extract_ring_subpath(ring, 0.0, s_head) {
            raw_entries.push((p, false, 0.0, s_head));
        }
    }
    for (b0, b1) in runs {
        let s0 = (b0 as f64) * ds;
        let s1 = (b1 as f64) * ds;
        if let Some(sub) = extract_ring_subpath(ring, s0, s1) {
            let full_loop = is_closed && b0 == 0 && b1 == n_bins;
            raw_entries.push((sub, full_loop, s0, s1 - s0));
        }
    }

    let mut out = Vec::new();
    for (sub_p_raw, is_full_closed, mut s_start, mut s_span) in raw_entries {
        let sub_p_clipped = if !is_full_closed && !pocket_zones.is_empty() {
            match clip_open_path_to_pocket_clearance_with_trims(&sub_p_raw, &in_wall) {
                Some((cp, clip_lo, clip_hi)) => {
                    s_start = if is_closed {
                        (s_start + clip_lo).rem_euclid(total_len)
                    } else {
                        s_start + clip_lo
                    };
                    s_span = (s_span - clip_lo - clip_hi).max(0.0);
                    cp
                }
                None => continue,
            }
        } else {
            sub_p_raw
        };
        out.push((
            sub_p_clipped,
            is_full_closed,
            SplitInsidePassMeta {
                cov_key: cov_key.clone(),
                total_len,
                n_bins,
                is_closed,
                s_start,
                s_span,
            },
        ));
    }
    out
}

fn mark_split_inside_coverage(
    map: &mut HashMap<(String, [i64; 7], i64, i64, i64, usize), Vec<bool>>,
    meta: &SplitInsidePassMeta,
    trim_start_mm: f64,
    trim_end_mm: f64,
) {
    if meta.n_bins == 0 || meta.total_len <= 1e-6 {
        return;
    }
    let actual_span = (meta.s_span - trim_start_mm - trim_end_mm).max(0.0);
    if actual_span <= 1e-4 {
        return;
    }
    let actual_start = if meta.is_closed {
        (meta.s_start + trim_start_mm).rem_euclid(meta.total_len)
    } else {
        meta.s_start + trim_start_mm
    };
    let cov = map
        .entry(meta.cov_key.clone())
        .or_insert_with(|| vec![false; meta.n_bins]);
    if cov.len() != meta.n_bins {
        *cov = vec![false; meta.n_bins];
    }
    if actual_span >= meta.total_len - 1e-3 {
        cov.fill(true);
        return;
    }
    let ds = meta.total_len / (meta.n_bins as f64);
    for (i, slot) in cov.iter_mut().enumerate() {
        let bin_lo = (i as f64) * ds;
        let mut d_lo = if meta.is_closed {
            (bin_lo - actual_start).rem_euclid(meta.total_len)
        } else {
            bin_lo - actual_start
        };
        if meta.is_closed && meta.total_len - d_lo <= 1e-4 {
            d_lo = 0.0;
        }
        // Only mark a bin covered when the ENTIRE bin lies strictly inside the actually
        // emitted wall span — partially trimmed edge bins remain uncovered for the next stage!
        if d_lo >= -1e-4 && d_lo + ds <= actual_span + 1e-4 {
            *slot = true;
        }
    }
}

/// Clip an open split `profile_inside` path so neither endpoint overruns the preceding
/// stage-roughed `pocket` boundary, returning `(clipped_path, trim_start_mm, trim_end_mm)`.
fn clip_open_path_to_pocket_clearance_with_trims(
    path: &ContourPath2D,
    in_pocket: &impl Fn((f64, f64), (f64, f64), bool) -> bool,
) -> Option<(ContourPath2D, f64, f64)> {
    let total_len = crate::profile_opt::path_total_length(path);
    if total_len < 0.2 {
        return None;
    }
    let eval_at_s = |s: f64| -> ((f64, f64), (f64, f64), bool) {
        let mut acc = 0.0;
        let mut cur = path.start;
        for seg in &path.segs {
            let sl = seg.length(cur);
            if acc + sl >= s - 1e-9 && sl > 1e-9 {
                let (pt, tan) = eval_seg_pt_and_tan_at_frac(cur, seg, ((s - acc) / sl).clamp(0.0, 1.0));
                return (pt, tan, matches!(*seg, PathSeg2D::Arc { .. }));
            }
            acc += sl;
            cur = seg.end();
        }
        let last_tan = path_end_pt_and_tangent(path).map(|(_, t)| t).unwrap_or((1.0, 0.0));
        let last_is_arc = path.segs.last().is_some_and(|s| matches!(*s, PathSeg2D::Arc { .. }));
        (path.end(), last_tan, last_is_arc)
    };

    // Trim start inward if start overruns the roughed pocket
    let mut s_lo = 0.0f64;
    let (p0, t0, a0) = eval_at_s(0.0);
    if !in_pocket(p0, t0, a0) {
        let step = 0.1f64;
        let mut probe = step;
        let mut found = None;
        while probe < total_len - 0.1 {
            let (pp, tt, aa) = eval_at_s(probe);
            if in_pocket(pp, tt, aa) {
                found = Some(probe);
                break;
            }
            probe += step;
        }
        let hi_ok = found?;
        let mut lo = (hi_ok - step).max(0.0);
        let mut hi = hi_ok;
        for _ in 0..8 {
            let mid = 0.5 * (lo + hi);
            let (pp, tt, aa) = eval_at_s(mid);
            if in_pocket(pp, tt, aa) {
                hi = mid;
            } else {
                lo = mid;
            }
        }
        s_lo = hi;
    }

    // Trim end inward if end overruns the roughed pocket
    let mut s_hi = total_len;
    let (pe, te, ae) = eval_at_s(total_len);
    if !in_pocket(pe, te, ae) {
        let step = 0.1f64;
        let mut probe = total_len - step;
        let mut found = None;
        while probe > s_lo + 0.1 {
            let (pp, tt, aa) = eval_at_s(probe);
            if in_pocket(pp, tt, aa) {
                found = Some(probe);
                break;
            }
            probe -= step;
        }
        let lo_ok = found?;
        let mut lo = lo_ok;
        let mut hi = (lo_ok + step).min(total_len);
        for _ in 0..8 {
            let mid = 0.5 * (lo + hi);
            let (pp, tt, aa) = eval_at_s(mid);
            if in_pocket(pp, tt, aa) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        s_hi = lo;
    }

    if s_hi - s_lo < 0.25 {
        return None;
    }
    let trim_end = (total_len - s_hi).max(0.0);
    let after_start = trim_open_path_from_start(path, s_lo)?;
    let clipped = trim_open_path_from_end(&after_start, trim_end)?;
    Some((clipped, s_lo, trim_end))
}

/// Offset a nominal-wall path inward by `dist` along the CRC side normal (`G41` = left, `G42` = right)
/// as a gouge-free tool-center fallback if Controller CRC activation cannot fit safely.
fn offset_path_inward_for_cam_fallback(
    path: &ContourPath2D,
    dist: f64,
    crc_code: &str,
) -> ContourPath2D {
    if dist <= 1e-6 || path.segs.is_empty() {
        return path.clone();
    }
    let normal = |t: (f64, f64)| -> (f64, f64) {
        if crc_code == "G42" { (t.1, -t.0) } else { (-t.1, t.0) }
    };
    let mut cur = path.start;
    let mut out_start: Option<(f64, f64)> = None;
    let mut out_segs: Vec<PathSeg2D> = Vec::with_capacity(path.segs.len());
    for seg in &path.segs {
        match *seg {
            PathSeg2D::Line { to } => {
                let dx = to.0 - cur.0;
                let dy = to.1 - cur.1;
                let len = dx.hypot(dy);
                if len > 1e-6 {
                    let n = normal((dx / len, dy / len));
                    let p0 = (cur.0 + n.0 * dist, cur.1 + n.1 * dist);
                    let p1 = (to.0 + n.0 * dist, to.1 + n.1 * dist);
                    if out_start.is_none() {
                        out_start = Some(p0);
                    }
                    out_segs.push(PathSeg2D::Line { to: p1 });
                }
                cur = to;
            }
            PathSeg2D::Arc { to, center, ccw } => {
                let r = (cur.0 - center.0).hypot(cur.1 - center.1);
                if r > 1e-6 {
                    let a0 = (cur.1 - center.1).atan2(cur.0 - center.0);
                    let a1 = (to.1 - center.1).atan2(to.0 - center.0);
                    let t0 = if ccw { (-a0.sin(), a0.cos()) } else { (a0.sin(), -a0.cos()) };
                    let n0 = normal(t0);
                    let to_center = ((center.0 - cur.0) / r, (center.1 - cur.1) / r);
                    let inward_to_center = to_center.0 * n0.0 + to_center.1 * n0.1 > 0.0;
                    let new_r = if inward_to_center { (r - dist).max(0.01) } else { r + dist };
                    let p0 = (center.0 + new_r * a0.cos(), center.1 + new_r * a0.sin());
                    let p1 = (center.0 + new_r * a1.cos(), center.1 + new_r * a1.sin());
                    if out_start.is_none() {
                        out_start = Some(p0);
                    }
                    out_segs.push(PathSeg2D::Arc { to: p1, center, ccw });
                }
                cur = to;
            }
        }
    }
    out_start
        .filter(|_| !out_segs.is_empty())
        .map(|start| ContourPath2D { start, segs: out_segs })
        .unwrap_or_else(|| path.clone())
}

fn cluster_passes_centroid(cluster_passes: &[(ContourPath2D, bool)]) -> (f64, f64) {
    let mut sx = 0.0;
    let mut sy = 0.0;
    let mut n = 0usize;
    for (p, _) in cluster_passes {
        let ep = p.end();
        sx += p.start.0 + ep.0;
        sy += p.start.1 + ep.1;
        n += 2;
    }
    if n == 0 { (0.0, 0.0) } else { (sx / n as f64, sy / n as f64) }
}

/// Issue #46 Item #3: Cross-op region-first clustering run for consecutive compatible
/// split `profile_outside` ops (same tool, contour, stage, coolant, transform).
struct CrossOpProfileOpEntry {
    op_rpm: Option<f64>,
    spindle_base: Move,
    clusters: Vec<((f64, f64), usize, usize)>,
}

struct CrossOpProfileRun {
    key: (String, String, String, usize, Option<String>, [i64; 7]),
    initial_rpm: Option<f64>,
    ops: Vec<CrossOpProfileOpEntry>,
}

fn flush_cross_op_profile_run(
    run_opt: &mut Option<CrossOpProfileRun>,
    moves: &mut Vec<Move>,
    last_spindle_rpm: &mut Option<f64>,
) {
    let Some(run) = run_opt.take() else {
        return;
    };
    if run.ops.len() < 2 {
        return;
    }
    let Some(run_start) = run.ops.first().and_then(|o| o.clusters.first()).map(|c| c.1) else {
        return;
    };
    let Some(run_end) = run.ops.last().and_then(|o| o.clusters.last()).map(|c| c.2) else {
        return;
    };
    if run_end > moves.len() || run_start >= run_end {
        return;
    }

    // Verify all gap moves between consecutive ops in the run are strictly `spindle` updates
    // so reordering can never drop or scramble any other move.
    let mut cursor = run_start;
    for op_entry in &run.ops {
        for &(_, cs, ce) in &op_entry.clusters {
            if cs < cursor || ce < cs || ce > run_end {
                return;
            }
            if !moves[cursor..cs].iter().all(|m| m.kind == "spindle") {
                return;
            }
            cursor = ce;
        }
    }
    if !moves[cursor..run_end].iter().all(|m| m.kind == "spindle") {
        return;
    }

    // Group clusters across all ops in the run into macroscopic sides (Left -X vs Right +X
    // for Stage 1B ends, or Rear +Y vs Front -Y for Stage 1A walls) so corners + rough + finish
    // on one side complete together before making ONE jump to the opposite side!
    let all_centroids: Vec<(f64, f64)> = run
        .ops
        .iter()
        .flat_map(|o| o.clusters.iter().map(|c| c.0))
        .collect();
    let (mut min_x, mut max_x, mut min_y, mut max_y) = (
        f64::INFINITY,
        f64::NEG_INFINITY,
        f64::INFINITY,
        f64::NEG_INFINITY,
    );
    for &(cx, cy) in &all_centroids {
        min_x = min_x.min(cx);
        max_x = max_x.max(cx);
        min_y = min_y.min(cy);
        max_y = max_y.max(cy);
    }
    let span_x = max_x - min_x;
    let span_y = max_y - min_y;
    let mid_x = 0.5 * (min_x + max_x);
    let mid_y = 0.5 * (min_y + max_y);
    let split_by_x = span_x > 40.0 && span_x >= span_y * 1.2;
    let split_by_y = !split_by_x && span_y > 40.0 && span_y >= span_x * 1.2;

    let mut region_buckets: Vec<Vec<(usize, Option<f64>, Move, Vec<Move>)>> = if split_by_x || split_by_y {
        let first_c = all_centroids[0];
        let first_sign = if split_by_x { first_c.0 >= mid_x } else { first_c.1 >= mid_y };
        let mut buckets = vec![Vec::new(), Vec::new()];
        for (op_idx, op_entry) in run.ops.iter().enumerate() {
            for &(cxy, cs, ce) in &op_entry.clusters {
                let s = if split_by_x { cxy.0 >= mid_x } else { cxy.1 >= mid_y };
                let b_idx = if s == first_sign { 0 } else { 1 };
                buckets[b_idx].push((
                    op_idx,
                    op_entry.op_rpm,
                    op_entry.spindle_base.clone(),
                    moves[cs..ce].to_vec(),
                ));
            }
        }
        buckets
    } else {
        let mut region_centroids: Vec<(f64, f64)> = run.ops[0].clusters.iter().map(|c| c.0).collect();
        if region_centroids.len() < 2 {
            for op_entry in &run.ops[1..] {
                for &(cxy, _, _) in &op_entry.clusters {
                    let near = region_centroids
                        .iter()
                        .any(|&(rx, ry)| (cxy.0 - rx).hypot(cxy.1 - ry) < 40.0);
                    if !near {
                        region_centroids.push(cxy);
                    }
                }
            }
        }
        if region_centroids.len() < 2 {
            return;
        }
        let mut buckets: Vec<Vec<(usize, Option<f64>, Move, Vec<Move>)>> =
            vec![Vec::new(); region_centroids.len()];
        for (op_idx, op_entry) in run.ops.iter().enumerate() {
            for &(cxy, cs, ce) in &op_entry.clusters {
                let best_r = region_centroids
                    .iter()
                    .enumerate()
                    .min_by(|(_, a), (_, b)| {
                        let da = (cxy.0 - a.0).hypot(cxy.1 - a.1);
                        let db = (cxy.0 - b.0).hypot(cxy.1 - b.1);
                        da.partial_cmp(&db).unwrap_or(std::cmp::Ordering::Equal)
                    })
                    .map(|(i, _)| i)
                    .unwrap_or(0);
                buckets[best_r].push((
                    op_idx,
                    op_entry.op_rpm,
                    op_entry.spindle_base.clone(),
                    moves[cs..ce].to_vec(),
                ));
            }
        }
        buckets
    };
    region_buckets.retain(|b| !b.is_empty());
    if region_buckets.len() < 2 {
        return;
    }

    // Preserve monotonic `cad_event` ordering when ops reorder across buckets:
    // if an op's `cad_event` landed in an earlier bucket while that op also executes
    // in a later bucket, move its final `cad_event` to its last cutting move in the final bucket.
    let n_buckets = region_buckets.len();
    for op_idx in 0..run.ops.len() {
        let last_b_with_op = region_buckets
            .iter()
            .rposition(|b| b.iter().any(|(oi, _, _, _)| *oi == op_idx));
        let Some(target_b) = last_b_with_op else { continue };
        let mut carried_ev: Option<serde_json::Value> = None;
        for b_idx in 0..target_b {
            for (oi, _, _, chunk) in &mut region_buckets[b_idx] {
                if *oi != op_idx {
                    continue;
                }
                for mv in chunk.iter_mut() {
                    if let Some(obj) = mv.meta.as_object_mut() {
                        if let Some(ev) = obj.remove("cad_event") {
                            carried_ev = Some(ev);
                        }
                    }
                }
            }
        }
        if let Some(ev) = carried_ev {
            if let Some((_, _, _, chunk)) = region_buckets[target_b]
                .iter_mut()
                .rev()
                .find(|(oi, _, _, _)| *oi == op_idx)
            {
                if let Some(cut_mv) = chunk
                    .iter_mut()
                    .rev()
                    .find(|m| matches!(m.kind.as_str(), "linear" | "arc_cw" | "arc_ccw"))
                {
                    let mut obj = match std::mem::take(&mut cut_mv.meta) {
                        serde_json::Value::Object(m) => m,
                        _ => serde_json::Map::new(),
                    };
                    obj.entry("cad_event".to_string()).or_insert(ev);
                    cut_mv.meta = serde_json::Value::Object(obj);
                }
            }
        }
    }
    let _ = n_buckets;

    let mut reordered: Vec<Move> = Vec::with_capacity(run_end - run_start + 8);
    let mut cur_rpm = run.initial_rpm;
    for bucket in region_buckets {
        for (_op_idx, op_rpm, sp_base, chunk) in bucket {
            if let Some(rpm) = op_rpm {
                if cur_rpm.is_none_or(|prev| (prev - rpm).abs() > 0.5) {
                    reordered.push(Move {
                        kind: "spindle".into(),
                        spindle_rpm: Some(rpm),
                        spindle_dir: Some("cw".into()),
                        ..sp_base
                    });
                    cur_rpm = Some(rpm);
                }
            }
            reordered.extend(chunk);
        }
    }

    moves.splice(run_start..run_end, reordered);
    *last_spindle_rpm = cur_rpm;
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn emit_crc_contour_pass(
    moves: &mut Vec<Move>,
    raw_path: &ContourPath2D,
    z_cur: f64,
    z_next: f64,
    safe_link_z: f64,
    clearance_z: f64,
    plunge_feed: f64,
    feed: f64,
    crc_code: &str,
    comp_mode: MillCompMode,
    lead_in_mm: f64,
    lead_out_mm: f64,
    arc_rad_opt: Option<f64>,
    inside_contour: bool,
    tool_r: f64,
    lift_before_entry: bool,
    base: &Move,
) {
    let _ = emit_crc_contour_pass_with_outline(
        moves,
        raw_path,
        z_cur,
        z_next,
        safe_link_z,
        clearance_z,
        plunge_feed,
        feed,
        crc_code,
        comp_mode,
        lead_in_mm,
        lead_out_mm,
        arc_rad_opt,
        inside_contour,
        tool_r,
        lift_before_entry,
        None,
        None,
        None,
        0.0,
        base,
    );
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn emit_crc_contour_pass_with_outline(
    moves: &mut Vec<Move>,
    raw_path: &ContourPath2D,
    z_cur: f64,
    z_next: f64,
    safe_link_z: f64,
    clearance_z: f64,
    plunge_feed: f64,
    feed: f64,
    crc_code: &str,
    comp_mode: MillCompMode,
    lead_in_mm: f64,
    lead_out_mm: f64,
    arc_rad_opt: Option<f64>,
    inside_contour: bool,
    tool_r: f64,
    lift_before_entry: bool,
    parent_inside_outline: Option<&[(f64, f64)]>,
    lead_pt_ok: Option<&dyn Fn((f64, f64)) -> bool>,
    lead_seg_ok: Option<&dyn Fn((f64, f64), (f64, f64)) -> bool>,
    blend_overlap_mm: f64,
    base: &Move,
) -> (f64, f64) {
    let mut path = split_path_at_mid_straight(raw_path);
    let is_open_path = !crate::profile_opt::is_closed_path(&path);
    let mut trimmed_start_mm = 0.0f64;
    let mut trimmed_end_mm = 0.0f64;
    let normal = |t: (f64, f64)| -> (f64, f64) {
        if crc_code == "G42" {
            (t.1, -t.0)
        } else {
            (-t.1, t.0)
        }
    };

    // Measure available interior span when cutting inside a contour so neither
    // arc lead-ins nor linear lead-in fallbacks can ever cross into the opposite wall.
    // Issue #45 #4: For open split `profile_inside` segments, use the full closed parent
    // contour outline so `inside_min_half` and `point_inside_polygon` reflect the real
    // 2D slot/pocket cavity instead of collapsing on a degenerate 1D open segment!
    let inside_outline: Option<Vec<(f64, f64)>> = if inside_contour {
        match parent_inside_outline {
            Some(pts) if pts.len() >= 3 => Some(pts.to_vec()),
            _ => Some(path.outline()),
        }
    } else {
        None
    };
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
    let pt_ok_external = |pt: (f64, f64)| -> bool {
        lead_pt_ok.map_or(true, |f| f(pt))
    };
    let seg_ok_external = |a: (f64, f64), b: (f64, f64)| -> bool {
        lead_seg_ok.map_or(true, |f| f(a, b))
    };
    let pt_in_outline = |pt: (f64, f64), p_start: (f64, f64), p_end: (f64, f64)| -> bool {
        match inside_outline.as_deref() {
            Some(pts) if pts.len() >= 3 => {
                point_inside_polygon(pt, pts)
                    || (pt.0 - p_start.0).hypot(pt.1 - p_start.1) <= 1e-4
                    || (pt.0 - p_end.0).hypot(pt.1 - p_end.1) <= 1e-4
            }
            _ => true,
        }
    };

    let min_crc_lin = match comp_mode {
        MillCompMode::Controller => tool_r + 0.25,
        // Issue #53: Prefer >= 0.20mm XY G41/G40 startup/cancel in Wear mode whenever the
        // internal half-width allows it so real shop-floor wear offsets never trigger M80 P153.
        MillCompMode::Wear => {
            if inside_contour && inside_min_half.is_some_and(|mh| mh >= 0.45) {
                0.20
            } else {
                0.10
            }
        }
        MillCompMode::Cam => 0.0,
    };
    let min_arc_req = if comp_mode == MillCompMode::Controller {
        tool_r + 0.8
    } else {
        0.10
    };

    let compute_lin_d_for_arc = |arc_r: f64| -> Option<f64> {
        let mut lin_d = if comp_mode == MillCompMode::Controller {
            lead_in_mm.max(tool_r + 1.5)
        } else if inside_contour {
            (arc_r * 0.45).clamp(min_crc_lin.max(0.10), 1.0)
        } else {
            (arc_r * 0.35).clamp(0.5, 2.0)
        };
        if let Some(mh) = inside_min_half {
            // Issue #53: In Wear mode on internal slots/pockets, cap total inward reach
            // (`arc_r + lin_d`) at `mh` (slot centerline) so Z-plunge & G40 retract stay
            // strictly in open air equidistant from both walls instead of crossing toward
            // the opposite roughed wall.
            let max_inward = if comp_mode == MillCompMode::Controller {
                (2.0 * mh - tool_r - 0.2).max(0.0)
            } else {
                mh.max(0.0)
            };
            if comp_mode != MillCompMode::Cam && arc_r + lin_d > max_inward {
                lin_d = (max_inward - arc_r).max(min_crc_lin);
                if arc_r + lin_d > max_inward + 1e-4 {
                    return None;
                }
            }
        }
        if comp_mode != MillCompMode::Cam && lin_d < min_crc_lin {
            return None;
        }
        Some(lin_d)
    };

    // H2 + H3: Verify BOTH arc entry/exit endpoints, arc outer midpoints (`arc_in_mid`, `arc_out_mid`),
    // CRC linear approach/exit (`l_in`, `l_out`), AND every swept segment against active stage clamps
    // (`segment_clear_of_stage`) and the roughed pocket cavity — using exact tool-center coordinates
    // when `comp_mode == MillCompMode::Controller`.
    let arc_entry_clear_for_path = |p: &ContourPath2D, arc_r: f64, lin_d: f64| -> bool {
        if arc_r < min_arc_req || (comp_mode != MillCompMode::Cam && lin_d < min_crc_lin) {
            return false;
        }
        let Some(t_raw) = path_start_tangent(p) else {
            return false;
        };
        let t_len = t_raw.0.hypot(t_raw.1);
        if t_len <= 1e-6 {
            return false;
        }
        let t_s = (t_raw.0 / t_len, t_raw.1 / t_len);
        let n_s = normal(t_s);
        let ep = p.end();
        let c_in = (p.start.0 + n_s.0 * arc_r, p.start.1 + n_s.1 * arc_r);
        let a_in = (c_in.0 - t_s.0 * arc_r, c_in.1 - t_s.1 * arc_r);
        let l_in = (a_in.0 + n_s.0 * lin_d, a_in.1 + n_s.1 * lin_d);
        let arc_in_mid = (
            c_in.0 + (-t_s.0 - n_s.0) * arc_r * std::f64::consts::FRAC_1_SQRT_2,
            c_in.1 + (-t_s.1 - n_s.1) * arc_r * std::f64::consts::FRAC_1_SQRT_2,
        );
        let (a_in_tc, mid_in_tc, start_tc) = if comp_mode == MillCompMode::Controller {
            let eff_r = (arc_r - tool_r).max(0.0);
            (
                (c_in.0 - t_s.0 * eff_r, c_in.1 - t_s.1 * eff_r),
                (
                    c_in.0 + (-t_s.0 - n_s.0) * eff_r * std::f64::consts::FRAC_1_SQRT_2,
                    c_in.1 + (-t_s.1 - n_s.1) * eff_r * std::f64::consts::FRAC_1_SQRT_2,
                ),
                (p.start.0 + n_s.0 * tool_r, p.start.1 + n_s.1 * tool_r),
            )
        } else {
            (a_in, arc_in_mid, p.start)
        };
        let poly_ok = pt_in_outline(a_in, p.start, ep)
            && pt_in_outline(arc_in_mid, p.start, ep)
            && pt_in_outline(a_in_tc, p.start, ep)
            && pt_in_outline(mid_in_tc, p.start, ep)
            && (comp_mode == MillCompMode::Cam || pt_in_outline(l_in, p.start, ep));
        if !poly_ok {
            return false;
        }
        let ext_pt_ok = pt_ok_external(a_in_tc)
            && pt_ok_external(mid_in_tc)
            && (comp_mode == MillCompMode::Cam || pt_ok_external(l_in));
        if !ext_pt_ok {
            return false;
        }
        seg_ok_external(a_in_tc, mid_in_tc)
            && seg_ok_external(mid_in_tc, start_tc)
            && seg_ok_external(a_in_tc, start_tc)
            && (comp_mode == MillCompMode::Cam || seg_ok_external(l_in, a_in_tc))
    };

    let arc_exit_clear_for_path = |p: &ContourPath2D, arc_r: f64, lin_d: f64| -> bool {
        if arc_r < min_arc_req || (comp_mode != MillCompMode::Cam && lin_d < min_crc_lin) {
            return false;
        }
        let Some((ep, t_raw)) = path_end_pt_and_tangent(p) else {
            return false;
        };
        let t_len = t_raw.0.hypot(t_raw.1);
        if t_len <= 1e-6 {
            return false;
        }
        let t_e = (t_raw.0 / t_len, t_raw.1 / t_len);
        let n_e = normal(t_e);
        let c_out = (ep.0 + n_e.0 * arc_r, ep.1 + n_e.1 * arc_r);
        let a_out = (c_out.0 + t_e.0 * arc_r, c_out.1 + t_e.1 * arc_r);
        let l_out = (a_out.0 + n_e.0 * lin_d, a_out.1 + n_e.1 * lin_d);
        let arc_out_mid = (
            c_out.0 + (t_e.0 - n_e.0) * arc_r * std::f64::consts::FRAC_1_SQRT_2,
            c_out.1 + (t_e.1 - n_e.1) * arc_r * std::f64::consts::FRAC_1_SQRT_2,
        );
        let (a_out_tc, mid_out_tc, end_tc) = if comp_mode == MillCompMode::Controller {
            let eff_r = (arc_r - tool_r).max(0.0);
            (
                (c_out.0 + t_e.0 * eff_r, c_out.1 + t_e.1 * eff_r),
                (
                    c_out.0 + (t_e.0 - n_e.0) * eff_r * std::f64::consts::FRAC_1_SQRT_2,
                    c_out.1 + (t_e.1 - n_e.1) * eff_r * std::f64::consts::FRAC_1_SQRT_2,
                ),
                (ep.0 + n_e.0 * tool_r, ep.1 + n_e.1 * tool_r),
            )
        } else {
            (a_out, arc_out_mid, ep)
        };
        let poly_ok = pt_in_outline(a_out, p.start, ep)
            && pt_in_outline(arc_out_mid, p.start, ep)
            && pt_in_outline(a_out_tc, p.start, ep)
            && pt_in_outline(mid_out_tc, p.start, ep)
            && (comp_mode == MillCompMode::Cam || pt_in_outline(l_out, p.start, ep));
        if !poly_ok {
            return false;
        }
        let ext_pt_ok = pt_ok_external(a_out_tc)
            && pt_ok_external(mid_out_tc)
            && (comp_mode == MillCompMode::Cam || pt_ok_external(l_out));
        if !ext_pt_ok {
            return false;
        }
        seg_ok_external(end_tc, mid_out_tc)
            && seg_ok_external(mid_out_tc, a_out_tc)
            && seg_ok_external(end_tc, a_out_tc)
            && (comp_mode == MillCompMode::Cam || seg_ok_external(a_out_tc, l_out))
    };

    // PR #51 H1 + H3: On open split `profile_inside` segments with tangential `lead_in: arc(...)`,
    // the 90-degree arc entry/exit extends backward by `R` along `-t_start` / `+t_end`.
    // Prefer reducing `arc_r` down to a safe minimum (`1.0mm` or `0.25 * tool_r`) BEFORE trimming
    // wall endpoints past `blend_overlap_mm`, and verify full arc midpoints + `l_in`/`l_out` +
    // clamp segments during trimming. If even the safe minimum arc would require trimming past
    // `blend_overlap_mm`, keep the wall UNTRIMMED and fall back cleanly to perpendicular linear entry!
    let mut preselected_arc_spec: Option<(f64, f64)> = None;
    if inside_contour && is_open_path {
        if let Some(req_r) = arc_rad_opt {
            let max_r = inside_min_half.map_or(req_r, |mh| req_r.min((mh * 0.90).max(0.0)));
            let total_l = crate::profile_opt::path_total_length(&path);
            if max_r >= min_arc_req && total_l > 0.6 {
                let safe_min_r = if comp_mode == MillCompMode::Controller {
                    min_arc_req
                } else {
                    (0.25 * tool_r).clamp(0.25, 1.0).min(max_r).max(min_arc_req)
                };
                let max_trim_hard = if blend_overlap_mm > 0.1 {
                    blend_overlap_mm.min((total_l - 0.5) * 0.45)
                } else {
                    (total_l - 0.5) * 0.30
                };
                let soft_trim_pref = if blend_overlap_mm > 0.1 {
                    (blend_overlap_mm * 0.5).max(safe_min_r + 0.10).min(max_trim_hard)
                } else {
                    max_trim_hard
                };

                // Build candidate radii from `max_r` down to `eff_min_r` (never shrinking below
                // `safe_min_r` unless `blend_overlap_mm` itself is smaller than `safe_min_r`).
                let eff_min_r = if comp_mode == MillCompMode::Controller {
                    min_arc_req
                } else if blend_overlap_mm > 0.1 && blend_overlap_mm < safe_min_r + 0.10 {
                    (blend_overlap_mm - 0.10).max(min_arc_req).min(safe_min_r)
                } else {
                    safe_min_r
                };
                let mut cand_radii: Vec<f64> = Vec::new();
                let centerline_fit_r = inside_min_half
                    .filter(|_| comp_mode == MillCompMode::Wear)
                    .map(|mh| (mh - min_crc_lin).clamp(eff_min_r, max_r));
                for cand in [
                    max_r,
                    centerline_fit_r.unwrap_or(max_r),
                    max_r * 0.75,
                    max_r * 0.55,
                    (soft_trim_pref - 0.08).max(eff_min_r),
                    safe_min_r,
                    eff_min_r,
                ] {
                    if cand >= eff_min_r - 1e-6 && cand <= max_r + 1e-6 {
                        let c = cand.clamp(eff_min_r, max_r);
                        if !cand_radii.iter().any(|&prev| (prev - c).abs() < 0.03) {
                            cand_radii.push(c);
                        }
                    }
                }
                cand_radii.sort_by(|a, b| b.partial_cmp(a).unwrap_or(std::cmp::Ordering::Equal));

                // 1) First try ZERO-trim fit with largest possible radius down to `safe_min_r`!
                for &r in &cand_radii {
                    if let Some(ld) = compute_lin_d_for_arc(r) {
                        if arc_entry_clear_for_path(&path, r, ld) && arc_exit_clear_for_path(&path, r, ld) {
                            preselected_arc_spec = Some((r, ld));
                            break;
                        }
                    }
                }

                // 2) If zero-trim didn't fit, prefer reducing `arc_r` so trim stays within
                //    `soft_trim_pref` (and NEVER exceeds `max_trim_hard <= blend_overlap_mm`)!
                if preselected_arc_spec.is_none() && max_trim_hard > 0.15 {
                    let find_min_start_trim = |p: &ContourPath2D, r: f64, ld: f64, limit: f64| -> Option<f64> {
                        if arc_entry_clear_for_path(p, r, ld) {
                            return Some(0.0);
                        }
                        let tries = [r * 0.35, r * 0.65, r + 0.08, r + 0.25];
                        for &d in &tries {
                            if d > limit {
                                continue;
                            }
                            if let Some(tp) = trim_open_path_from_start(p, d) {
                                if arc_entry_clear_for_path(&tp, r, ld) {
                                    return Some(d);
                                }
                            }
                        }
                        if limit > r + 0.25 {
                            if let Some(tp) = trim_open_path_from_start(p, limit) {
                                if arc_entry_clear_for_path(&tp, r, ld) {
                                    return Some(limit);
                                }
                            }
                        }
                        None
                    };
                    let find_min_end_trim = |p: &ContourPath2D, r: f64, ld: f64, limit: f64| -> Option<f64> {
                        if arc_exit_clear_for_path(p, r, ld) {
                            return Some(0.0);
                        }
                        let tries = [r * 0.35, r * 0.65, r + 0.08, r + 0.25];
                        for &d in &tries {
                            if d > limit {
                                continue;
                            }
                            if let Some(tp) = trim_open_path_from_end(p, d) {
                                if arc_exit_clear_for_path(&tp, r, ld) {
                                    return Some(d);
                                }
                            }
                        }
                        if limit > r + 0.25 {
                            if let Some(tp) = trim_open_path_from_end(p, limit) {
                                if arc_exit_clear_for_path(&tp, r, ld) {
                                    return Some(limit);
                                }
                            }
                        }
                        None
                    };

                    // First pass: look for a candidate whose trim fits within `soft_trim_pref`;
                    // second pass: allow up to `max_trim_hard` (strictly `<= blend_overlap_mm`).
                    'trim_search: for trim_cap in [soft_trim_pref, max_trim_hard] {
                        for &r in &cand_radii {
                            let Some(ld) = compute_lin_d_for_arc(r) else {
                                continue;
                            };
                            let Some(ts) = find_min_start_trim(&path, r, ld, trim_cap) else {
                                continue;
                            };
                            let Some(p_after_s) = trim_open_path_from_start(&path, ts) else {
                                continue;
                            };
                            let rem_limit = trim_cap.min((total_l - ts - 0.5).max(0.0));
                            let Some(te) = find_min_end_trim(&p_after_s, r, ld, rem_limit) else {
                                continue;
                            };
                            let Some(p_final) = trim_open_path_from_end(&p_after_s, te) else {
                                continue;
                            };
                            if arc_entry_clear_for_path(&p_final, r, ld)
                                && arc_exit_clear_for_path(&p_final, r, ld)
                            {
                                path = p_final;
                                trimmed_start_mm = ts;
                                trimmed_end_mm = te;
                                preselected_arc_spec = Some((r, ld));
                                break 'trim_search;
                            }
                        }
                    }
                }
            }
        }
    }

    let elems = path.elements();
    let t_start = elems
        .iter()
        .find_map(|(f, s)| seg_unit_tangent_at_start(*f, s))
        .unwrap_or((1.0, 0.0));
    let t_end = elems
        .iter()
        .rev()
        .find_map(|(f, s)| seg_unit_tangent_at_end(*f, s))
        .unwrap_or(t_start);
    let n_in = normal(t_start);
    let n_out = normal(t_end);
    let end_pt = path.end();

    let point_stays_inside = |pt: (f64, f64)| -> bool {
        pt_in_outline(pt, path.start, end_pt) && pt_ok_external(pt)
    };

    // Check if tangential G02/G03 arc lead-in/lead-out fits cleanly (checking outer arc
    // midpoints AND swept clamp segments so an arc bulge can never clip a clamp or wall!).
    let eff_arc_spec: Option<(f64, f64)> = preselected_arc_spec.or_else(|| {
        arc_rad_opt.and_then(|req_r| {
            let mut arc_r = if let Some(mh) = inside_min_half {
                req_r.min((mh * 0.90).max(0.0))
            } else {
                req_r
            };
            let mut lin_d = compute_lin_d_for_arc(arc_r).unwrap_or_else(|| {
                if comp_mode == MillCompMode::Controller {
                    lead_in_mm.max(tool_r + 1.5)
                } else if inside_contour {
                    (arc_r * 0.45).clamp(0.10, 1.0)
                } else {
                    (arc_r * 0.35).clamp(0.5, 2.0)
                }
            });
            if let Some(mh) = inside_min_half {
                let max_inward = if comp_mode == MillCompMode::Controller {
                    (2.0 * mh - tool_r - 0.2).max(0.0)
                } else {
                    mh.max(0.0)
                };
                if comp_mode != MillCompMode::Cam && arc_r + lin_d > max_inward {
                    lin_d = (max_inward - arc_r).max(min_crc_lin);
                    if arc_r + lin_d > max_inward {
                        arc_r = (max_inward - min_crc_lin).max(0.0);
                        lin_d = (max_inward - arc_r).max(min_crc_lin);
                    }
                }
            }
            if arc_r < min_arc_req || (comp_mode != MillCompMode::Cam && lin_d < min_crc_lin) {
                return None;
            }
            // Verify candidate entry/exit points, arc midpoints, and clamp segments
            for _ in 0..3 {
                if arc_entry_clear_for_path(&path, arc_r, lin_d)
                    && arc_exit_clear_for_path(&path, arc_r, lin_d)
                {
                    return Some((arc_r, lin_d));
                }
                arc_r *= 0.65;
                lin_d = (lin_d * 0.65).max(min_crc_lin);
                if arc_r < min_arc_req {
                    break;
                }
            }
            None
        })
    });

    if let Some((arc_r, lin_d)) = eff_arc_spec {
        let arc_kind = if crc_code == "G42" { "arc_cw" } else { "arc_ccw" };
        let c_in = (path.start.0 + n_in.0 * arc_r, path.start.1 + n_in.1 * arc_r);
        let a_in = (c_in.0 - t_start.0 * arc_r, c_in.1 - t_start.1 * arc_r);
        let c_out = (end_pt.0 + n_out.0 * arc_r, end_pt.1 + n_out.1 * arc_r);
        let a_out = (c_out.0 + t_end.0 * arc_r, c_out.1 + t_end.1 * arc_r);
        let l_in = (a_in.0 + n_in.0 * lin_d, a_in.1 + n_in.1 * lin_d);
        let l_out = (a_out.0 + n_out.0 * lin_d, a_out.1 + n_out.1 * lin_d);

        if lift_before_entry {
            moves.push(Move { kind: "rapid".into(), z: Some(safe_link_z), ..base.clone() });
        }
        let plunge_pt = if comp_mode != MillCompMode::Cam { l_in } else { a_in };
        moves.push(Move {
            kind: "rapid".into(),
            x: Some(plunge_pt.0),
            y: Some(plunge_pt.1),
            ..base.clone()
        });
        moves.push(Move {
            kind: "rapid".into(),
            z: Some(crate::cycle_opt::live_z_approach(z_cur, 0.0, clearance_z, safe_link_z)),
            ..base.clone()
        });
        moves.push(Move {
            kind: "linear".into(),
            z: Some(z_next),
            feed: Some(plunge_feed),
            feed_mode: Some("mm_min".into()),
            ..base.clone()
        });
        if comp_mode != MillCompMode::Cam {
            // Short tangential linear approach activating G41/G42 cleanly before the arc
            moves.push(Move {
                kind: "linear".into(),
                x: Some(a_in.0),
                y: Some(a_in.1),
                z: Some(z_next),
                feed: Some(feed),
                feed_mode: Some("mm_min".into()),
                meta: json!({
                    "crc": crc_code,
                    "comp_mode": comp_mode.as_str(),
                    "crc_lead_in": true,
                }),
                ..base.clone()
            });
        }
        // Tangential 90-degree arc lead-in rolling smoothly onto the contour wall
        moves.push(Move {
            kind: arc_kind.into(),
            x: Some(path.start.0),
            y: Some(path.start.1),
            z: Some(z_next),
            i: Some(c_in.0 - a_in.0),
            j: Some(c_in.1 - a_in.1),
            feed: Some(feed),
            feed_mode: Some("mm_min".into()),
            meta: if comp_mode != MillCompMode::Cam {
                json!({ "comp_mode": comp_mode.as_str(), "crc_active": crc_code, "arc_lead_in": true })
            } else {
                json!({ "arc_lead_in": true })
            },
            ..base.clone()
        });
        // Contour cutting moves (scale concave internal arcs when programmed at tool centerline)
        let concave_arc = if inside_contour && comp_mode != MillCompMode::Controller && tool_r > 0.1 {
            Some((tool_r, crc_code != "G42"))
        } else {
            None
        };
        let cut_start = moves.len();
        emit_contour_path_moves_scaled(moves, &path, z_next, feed, concave_arc, base);
        if comp_mode != MillCompMode::Cam {
            for mv in &mut moves[cut_start..] {
                let mut obj = match std::mem::take(&mut mv.meta) {
                    serde_json::Value::Object(m) => m,
                    _ => serde_json::Map::new(),
                };
                obj.insert("comp_mode".into(), json!(comp_mode.as_str()));
                obj.insert("crc_active".into(), json!(crc_code));
                mv.meta = serde_json::Value::Object(obj);
            }
        }
        // Tangential 90-degree arc lead-out rolling smoothly off the contour wall
        moves.push(Move {
            kind: arc_kind.into(),
            x: Some(a_out.0),
            y: Some(a_out.1),
            z: Some(z_next),
            i: Some(c_out.0 - end_pt.0),
            j: Some(c_out.1 - end_pt.1),
            feed: Some(feed),
            feed_mode: Some("mm_min".into()),
            meta: if comp_mode != MillCompMode::Cam {
                json!({ "comp_mode": comp_mode.as_str(), "crc_active": crc_code, "arc_lead_out": true })
            } else {
                json!({ "arc_lead_out": true })
            },
            ..base.clone()
        });
        if comp_mode != MillCompMode::Cam {
            // Tangential linear exit cancelling G40
            moves.push(Move {
                kind: "linear".into(),
                x: Some(l_out.0),
                y: Some(l_out.1),
                z: Some(z_next),
                feed: Some(feed),
                feed_mode: Some("mm_min".into()),
                meta: json!({
                    "crc": "G40",
                    "comp_mode": comp_mode.as_str(),
                    "crc_lead_out": true,
                }),
                ..base.clone()
            });
        }
        return (trimmed_start_mm, trimmed_end_mm);
    }

    // Clamp linear lead-in/lead-out strictly inside narrow internal contours AND clear of
    // active stage clamps (`lead_seg_ok`), ensuring we NEVER emit a zero-length `G01 G41/G42`
    // or `G01 G40` activation/cancel block (`PS034` / overcut alarm).
    let start_tc = if comp_mode == MillCompMode::Controller {
        (path.start.0 + n_in.0 * tool_r, path.start.1 + n_in.1 * tool_r)
    } else {
        path.start
    };
    let end_tc = if comp_mode == MillCompMode::Controller {
        (end_pt.0 + n_out.0 * tool_r, end_pt.1 + n_out.1 * tool_r)
    } else {
        end_pt
    };
    let min_lin_valid = match comp_mode {
        MillCompMode::Controller => tool_r + 0.25,
        MillCompMode::Wear => 0.10,
        MillCompMode::Cam => 0.05,
    };

    let build_lin_candidates = |req_d: f64| -> Vec<f64> {
        let mut cands = Vec::new();
        if let Some(mh) = inside_min_half {
            let max_d = if comp_mode == MillCompMode::Controller {
                (2.0 * mh - tool_r - 0.10).max(mh)
            } else if comp_mode == MillCompMode::Cam {
                (mh * 0.95).max(0.0)
            } else {
                mh.max(0.0)
            };
            let start_d = req_d.min(max_d);
            cands.push(start_d);
            if comp_mode == MillCompMode::Controller {
                // Slot/pocket centerline `mh` is maximally clear of BOTH walls!
                cands.push(mh);
                cands.push(0.5 * (mh + tool_r + 0.25));
                cands.push(tool_r + 0.50);
                cands.push(tool_r + 0.25);
            } else {
                cands.push(mh * 0.95);
                let mut d = start_d * 0.5;
                for _ in 0..6 {
                    if d < min_lin_valid {
                        break;
                    }
                    cands.push(d);
                    d *= 0.5;
                }
                cands.push(min_lin_valid);
            }
        } else {
            cands.push(req_d);
            let mut d = req_d * 0.5;
            for _ in 0..6 {
                if d < min_lin_valid {
                    break;
                }
                cands.push(d);
                d *= 0.5;
            }
            cands.push(min_lin_valid);
        }
        cands.retain(|&d| d >= min_lin_valid - 1e-6);
        cands
    };

    let (mut lead_start, mut lead_end) =
        contour_path_lead_points(&path, crc_code, lead_in_mm, lead_out_mm);
    let mut lead_in_ok = false;
    let mut lead_out_ok = false;
    if inside_contour {
        // Search perpendicular inward first, then slightly angled inward toward the interior of an open segment
        let ang_in = {
            let ax = n_in.0 * 0.85 + t_start.0 * 0.52;
            let ay = n_in.1 * 0.85 + t_start.1 * 0.52;
            let l = ax.hypot(ay).max(1e-9);
            (ax / l, ay / l)
        };
        let ang_out = {
            let ax = n_out.0 * 0.85 - t_end.0 * 0.52;
            let ay = n_out.1 * 0.85 - t_end.1 * 0.52;
            let l = ax.hypot(ay).max(1e-9);
            (ax / l, ay / l)
        };
        let in_dirs: &[(f64, f64)] = if is_open_path { &[n_in, ang_in] } else { &[n_in] };
        let out_dirs: &[(f64, f64)] = if is_open_path { &[n_out, ang_out] } else { &[n_out] };

        let in_cands = build_lin_candidates(lead_in_mm);
        'find_in: for &dir in in_dirs {
            for &d in &in_cands {
                let cand = (path.start.0 + dir.0 * d, path.start.1 + dir.1 * d);
                if point_stays_inside(cand) && seg_ok_external(cand, start_tc) {
                    lead_start = cand;
                    lead_in_ok = true;
                    break 'find_in;
                }
            }
        }
        if !lead_in_ok {
            lead_start = path.start;
        }

        let out_cands = build_lin_candidates(lead_out_mm);
        'find_out: for &dir in out_dirs {
            for &d in &out_cands {
                let cand = (end_pt.0 + dir.0 * d, end_pt.1 + dir.1 * d);
                if point_stays_inside(cand) && seg_ok_external(end_tc, cand) {
                    lead_end = cand;
                    lead_out_ok = true;
                    break 'find_out;
                }
            }
        }
        if !lead_out_ok {
            lead_end = end_pt;
        }
    } else {
        lead_in_ok = seg_ok_external(lead_start, start_tc)
            && (lead_start.0 - path.start.0).hypot(lead_start.1 - path.start.1) >= min_lin_valid - 1e-4;
        lead_out_ok = seg_ok_external(end_tc, lead_end)
            && (lead_end.0 - end_pt.0).hypot(lead_end.1 - end_pt.1) >= min_lin_valid - 1e-4;
    }

    // H3: NEVER emit a zero-length (or sub-radius in Controller mode) `G01 G41/G42` or `G01 G40`
    // block! If linear CRC lead-in or lead-out cannot achieve >= `min_lin_valid` (>= 0.05mm),
    // degrade cleanly to CAM-compensated linear entry (shifting nominal path inward by `tool_r`
    // if originally in Controller mode so the toolpath stays 100% gouge-free!).
    let lead_in_len = (lead_start.0 - path.start.0).hypot(lead_start.1 - path.start.1);
    let lead_out_len = (lead_end.0 - end_pt.0).hypot(lead_end.1 - end_pt.1);
    let crc_lin_safe = comp_mode != MillCompMode::Cam
        && lead_in_ok
        && lead_out_ok
        && lead_in_len >= min_lin_valid - 1e-4
        && lead_out_len >= min_lin_valid - 1e-4
        && lead_in_len >= 0.05
        && lead_out_len >= 0.05;
    let eff_comp_mode = if comp_mode != MillCompMode::Cam && !crc_lin_safe {
        if comp_mode == MillCompMode::Controller {
            path = offset_path_inward_for_cam_fallback(&path, tool_r, crc_code);
            let new_end = path.end();
            lead_start = path.start;
            lead_end = new_end;
        }
        MillCompMode::Cam
    } else {
        comp_mode
    };
    let final_end_pt = path.end();

    if lift_before_entry {
        moves.push(Move { kind: "rapid".into(), z: Some(safe_link_z), ..base.clone() });
    }
    moves.push(Move {
        kind: "rapid".into(),
        x: Some(lead_start.0),
        y: Some(lead_start.1),
        ..base.clone()
    });
    moves.push(Move {
        kind: "rapid".into(),
        z: Some(crate::cycle_opt::live_z_approach(z_cur, 0.0, clearance_z, safe_link_z)),
        ..base.clone()
    });
    moves.push(Move {
        kind: "linear".into(),
        z: Some(z_next),
        feed: Some(plunge_feed),
        feed_mode: Some("mm_min".into()),
        ..base.clone()
    });
    let has_lead_in_move = (lead_start.0 - path.start.0).hypot(lead_start.1 - path.start.1) > 1e-4;
    if has_lead_in_move {
        // Linear lead-in (activating G41/G42 cutter radius compensation when not in CAM mode)
        moves.push(Move {
            kind: "linear".into(),
            x: Some(path.start.0),
            y: Some(path.start.1),
            z: Some(z_next),
            feed: Some(feed),
            feed_mode: Some("mm_min".into()),
            meta: if eff_comp_mode != MillCompMode::Cam {
                json!({
                    "crc": crc_code,
                    "comp_mode": eff_comp_mode.as_str(),
                    "crc_lead_in": true,
                })
            } else {
                serde_json::Value::Null
            },
            ..base.clone()
        });
    }
    // Contour cutting moves with active CRC metadata
    let concave_arc = if inside_contour && eff_comp_mode != MillCompMode::Controller && tool_r > 0.1 {
        Some((tool_r, crc_code != "G42"))
    } else {
        None
    };
    let cut_start = moves.len();
    emit_contour_path_moves_scaled(moves, &path, z_next, feed, concave_arc, base);
    if eff_comp_mode != MillCompMode::Cam {
        for mv in &mut moves[cut_start..] {
            let mut obj = match std::mem::take(&mut mv.meta) {
                serde_json::Value::Object(m) => m,
                _ => serde_json::Map::new(),
            };
            obj.insert("comp_mode".into(), json!(eff_comp_mode.as_str()));
            obj.insert("crc_active".into(), json!(crc_code));
            mv.meta = serde_json::Value::Object(obj);
        }
    }
    let has_lead_out_move = (lead_end.0 - final_end_pt.0).hypot(lead_end.1 - final_end_pt.1) > 1e-4;
    if has_lead_out_move {
        // Linear lead-out (cancelling G40 cutter radius compensation when not in CAM mode)
        moves.push(Move {
            kind: "linear".into(),
            x: Some(lead_end.0),
            y: Some(lead_end.1),
            z: Some(z_next),
            feed: Some(feed),
            feed_mode: Some("mm_min".into()),
            meta: if eff_comp_mode != MillCompMode::Cam {
                json!({
                    "crc": "G40",
                    "comp_mode": eff_comp_mode.as_str(),
                    "crc_lead_out": true,
                })
            } else {
                serde_json::Value::Null
            },
            ..base.clone()
        });
    }
    (trimmed_start_mm, trimmed_end_mm)
}

impl PathSeg2D {
    fn end(&self) -> (f64, f64) {
        match *self {
            PathSeg2D::Line { to } | PathSeg2D::Arc { to, .. } => to,
        }
    }

    /// An arc's radius, start angle and signed sweep, from the point it starts at.
    fn arc_angles(
        from: (f64, f64),
        center: (f64, f64),
        to: (f64, f64),
        ccw: bool,
    ) -> (f64, f64, f64) {
        let r = (from.0 - center.0).hypot(from.1 - center.1);
        let a0 = (from.1 - center.1).atan2(from.0 - center.0);
        let a1 = (to.1 - center.1).atan2(to.0 - center.0);
        let mut sweep = (if ccw { a1 - a0 } else { a0 - a1 }).rem_euclid(2.0 * PI);
        if sweep < 1e-9 {
            sweep = 2.0 * PI;
        }
        (r, a0, if ccw { sweep } else { -sweep })
    }

    /// The point a fraction `t` of the way along the segment, which starts at `from`.
    fn point_at(&self, from: (f64, f64), t: f64) -> (f64, f64) {
        if t <= 0.0 {
            return from;
        }
        if t >= 1.0 {
            return self.end();
        }
        match *self {
            PathSeg2D::Line { to } => (from.0 + (to.0 - from.0) * t, from.1 + (to.1 - from.1) * t),
            PathSeg2D::Arc { to, center, ccw } => {
                let (r, a0, sweep) = Self::arc_angles(from, center, to, ccw);
                let a = a0 + sweep * t;
                (center.0 + r * a.cos(), center.1 + r * a.sin())
            }
        }
    }

    pub(crate) fn length(&self, from: (f64, f64)) -> f64 {
        match *self {
            PathSeg2D::Line { to } => (to.0 - from.0).hypot(to.1 - from.1),
            PathSeg2D::Arc { to, center, ccw } => {
                let (r, _, sweep) = Self::arc_angles(from, center, to, ccw);
                r * sweep.abs()
            }
        }
    }

    /// Pushes the fractions along the segment, which starts at `from`, where it crosses the edge
    /// from `a` to `b`.
    fn crossings(&self, from: (f64, f64), a: (f64, f64), b: (f64, f64), ts: &mut Vec<f64>) {
        let e = (b.0 - a.0, b.1 - a.1);
        match *self {
            PathSeg2D::Line { to } => {
                let d = (to.0 - from.0, to.1 - from.1);
                let den = d.0 * e.1 - d.1 * e.0;
                if den.abs() < 1e-12 {
                    return;
                }
                let w = (a.0 - from.0, a.1 - from.1);
                let t = (w.0 * e.1 - w.1 * e.0) / den;
                let s = (w.0 * d.1 - w.1 * d.0) / den;
                if t > 0.0 && t < 1.0 && (0.0..=1.0).contains(&s) {
                    ts.push(t);
                }
            }
            PathSeg2D::Arc { to, center, ccw } => {
                let (r, a0, sweep) = Self::arc_angles(from, center, to, ccw);
                let f = (a.0 - center.0, a.1 - center.1);
                let qa = e.0 * e.0 + e.1 * e.1;
                let qb = 2.0 * (f.0 * e.0 + f.1 * e.1);
                let qc = f.0 * f.0 + f.1 * f.1 - r * r;
                let disc = qb * qb - 4.0 * qa * qc;
                if qa < 1e-18 || disc < 0.0 {
                    return;
                }
                let sq = disc.sqrt();
                for s in [(-qb - sq) / (2.0 * qa), (-qb + sq) / (2.0 * qa)] {
                    if (0.0..=1.0).contains(&s) {
                        let ang = (a.1 + s * e.1 - center.1).atan2(a.0 + s * e.0 - center.0);
                        let t = ((ang - a0) * sweep.signum()).rem_euclid(2.0 * PI) / sweep.abs();
                        if t > 0.0 && t < 1.0 {
                            ts.push(t);
                        }
                    }
                }
            }
        }
    }

    /// Pushes the fractions along the segment, which starts at `from`, where it crosses the circle
    /// of radius `r` about `c`.
    fn circle_crossings(&self, from: (f64, f64), c: (f64, f64), r: f64, ts: &mut Vec<f64>) {
        match *self {
            PathSeg2D::Line { to } => {
                let d = (to.0 - from.0, to.1 - from.1);
                let f = (from.0 - c.0, from.1 - c.1);
                let qa = d.0 * d.0 + d.1 * d.1;
                let qb = 2.0 * (f.0 * d.0 + f.1 * d.1);
                let qc = f.0 * f.0 + f.1 * f.1 - r * r;
                let disc = qb * qb - 4.0 * qa * qc;
                if qa < 1e-18 || disc < 0.0 {
                    return;
                }
                let sq = disc.sqrt();
                for t in [(-qb - sq) / (2.0 * qa), (-qb + sq) / (2.0 * qa)] {
                    if t > 0.0 && t < 1.0 {
                        ts.push(t);
                    }
                }
            }
            PathSeg2D::Arc { to, center, ccw } => {
                let (ra, a0, sweep) = Self::arc_angles(from, center, to, ccw);
                let (dx, dy) = (c.0 - center.0, c.1 - center.1);
                let dist = dx.hypot(dy);
                // Circles about one centre never cross: the arc's own circle is followed, not crossed.
                if dist < 1e-9 || dist > ra + r || dist < (ra - r).abs() {
                    return;
                }
                let along = (ra * ra - r * r + dist * dist) / (2.0 * dist);
                let off = (ra * ra - along * along).max(0.0).sqrt().atan2(along);
                let toward = dy.atan2(dx);
                for ang in [toward - off, toward + off] {
                    let t = ((ang - a0) * sweep.signum()).rem_euclid(2.0 * PI) / sweep.abs();
                    if t > 0.0 && t < 1.0 {
                        ts.push(t);
                    }
                }
            }
        }
    }

    /// The part of the segment, which starts at `from`, between the fractions `t0` and `t1`, and
    /// the point that part starts at.
    fn part(&self, from: (f64, f64), t0: f64, t1: f64) -> ((f64, f64), PathSeg2D) {
        let to = self.point_at(from, t1);
        let piece = match *self {
            PathSeg2D::Line { .. } => PathSeg2D::Line { to },
            PathSeg2D::Arc { center, ccw, .. } => PathSeg2D::Arc { to, center, ccw },
        };
        (self.point_at(from, t0), piece)
    }

    /// The fraction along the segment, which starts at `from`, of its point nearest `p`.
    fn nearest(&self, from: (f64, f64), p: (f64, f64)) -> f64 {
        match *self {
            PathSeg2D::Line { to } => {
                let d = (to.0 - from.0, to.1 - from.1);
                let len2 = d.0 * d.0 + d.1 * d.1;
                if len2 < 1e-18 {
                    return 0.0;
                }
                (((p.0 - from.0) * d.0 + (p.1 - from.1) * d.1) / len2).clamp(0.0, 1.0)
            }
            PathSeg2D::Arc { to, center, ccw } => {
                let (_, a0, sweep) = Self::arc_angles(from, center, to, ccw);
                let ang = (p.1 - center.1).atan2(p.0 - center.0);
                let t = ((ang - a0) * sweep.signum()).rem_euclid(2.0 * PI) / sweep.abs();
                if t <= 1.0 {
                    t
                } else if (p.0 - from.0).hypot(p.1 - from.1) <= (p.0 - to.0).hypot(p.1 - to.1) {
                    0.0
                } else {
                    1.0
                }
            }
        }
    }
}

impl ContourPath2D {
    pub(crate) fn end(&self) -> (f64, f64) {
        self.segs.last().map_or(self.start, PathSeg2D::end)
    }

    /// Each segment with the point it starts at.
    pub(crate) fn elements(&self) -> Vec<((f64, f64), PathSeg2D)> {
        let mut at = self.start;
        self.segs
            .iter()
            .map(|seg| {
                let from = at;
                at = seg.end();
                (from, seg.clone())
            })
            .collect()
    }

    /// The points along the path, its arcs every 5°, to test other points against as a polygon.
    pub(crate) fn outline(&self) -> Vec<(f64, f64)> {
        let mut pts = vec![self.start];
        for (from, seg) in self.elements() {
            if let PathSeg2D::Arc { to, center, ccw } = seg {
                let sweep = PathSeg2D::arc_angles(from, center, to, ccw).2.abs();
                let n = (sweep / 5f64.to_radians()).ceil().max(1.0) as usize;
                pts.extend((1..n).map(|k| seg.point_at(from, k as f64 / n as f64)));
            }
            pts.push(seg.end());
        }
        pts
    }

    /// The same closed loop, started at its point nearest `p`.
    pub(crate) fn starting_nearest(&self, p: (f64, f64)) -> Self {
        let elements = self.elements();
        let nearest = elements
            .iter()
            .enumerate()
            .map(|(k, (from, seg))| {
                let t = seg.nearest(*from, p);
                let q = seg.point_at(*from, t);
                (k, t, (q.0 - p.0).hypot(q.1 - p.1))
            })
            .min_by(|a, b| a.2.total_cmp(&b.2));
        let Some((k, t, _)) = nearest else {
            return self.clone();
        };
        let (from, seg) = &elements[k];
        let (start, tail) = seg.part(*from, t, 1.0);
        let mut segs = Vec::with_capacity(self.segs.len() + 1);
        if t < 1.0 - 1e-9 {
            segs.push(tail);
        }
        segs.extend(self.segs[k + 1..].iter().cloned());
        segs.extend(self.segs[..k].iter().cloned());
        if t > 1e-9 {
            segs.push(seg.part(*from, 0.0, t).1);
        }
        Self { start, segs }
    }
}

/// How far `p` is from the segment from `a` to `b`.
pub(crate) fn point_segment_distance(p: (f64, f64), a: (f64, f64), b: (f64, f64)) -> f64 {
    let e = (b.0 - a.0, b.1 - a.1);
    let len2 = e.0 * e.0 + e.1 * e.1;
    let s = if len2 < 1e-18 {
        0.0
    } else {
        (((p.0 - a.0) * e.0 + (p.1 - a.1) * e.1) / len2).clamp(0.0, 1.0)
    };
    (a.0 + s * e.0 - p.0).hypot(a.1 + s * e.1 - p.1)
}

/// How far `p` is from the polygon's nearest edge.
pub(crate) fn point_clearance(p: (f64, f64), poly: &[(f64, f64)]) -> f64 {
    (0..poly.len())
        .map(|k| point_segment_distance(p, poly[k], poly[(k + 1) % poly.len()]))
        .fold(f64::INFINITY, f64::min)
}

/// Whether the straight move from `a` to `b` keeps the cutter's centre inside the polygon and
/// `keep` from every edge.
pub(crate) fn link_keeps_clear(a: (f64, f64), b: (f64, f64), poly: &[(f64, f64)], keep: f64) -> bool {
    if !point_inside_polygon(a, poly) {
        return false;
    }
    let link = PathSeg2D::Line { to: b };
    let mut ts = Vec::new();
    (0..poly.len()).all(|k| {
        let (p, q) = (poly[k], poly[(k + 1) % poly.len()]);
        link.crossings(a, p, q, &mut ts);
        // Two segments that don't cross come nearest at an end of one of them.
        ts.is_empty()
            && point_segment_distance(a, p, q)
                .min(point_segment_distance(b, p, q))
                .min(point_segment_distance(p, a, b))
                .min(point_segment_distance(q, a, b))
                >= keep - 1e-6
    })
}

/// Splits each segment, given with the point it starts at, wherever the cutter's centre comes to
/// or leaves `d` from one of the polygon's edges: the two lines `d` either side of the edge, and
/// the circles of radius `d` about its ends. Between those points a piece is all on the `inside`
/// (or outside, when `!inside`) of the polygon and `d` from every edge, or not at all, and its
/// midpoint tells which: each piece comes with whether it is. Adjacent pieces of a segment that
/// are both clear, or both not, are one.
fn clearance_pieces(
    elements: &[((f64, f64), PathSeg2D)],
    poly: &[(f64, f64)],
    d: f64,
    inside: bool,
) -> Vec<((f64, f64), PathSeg2D, bool)> {
    let n = poly.len();
    let mut out = Vec::new();
    for (from, seg) in elements {
        let from = *from;
        let mut ts = vec![0.0, 1.0];
        for k in 0..n {
            let (a, b) = (poly[k], poly[(k + 1) % n]);
            let len = (b.0 - a.0).hypot(b.1 - a.1);
            if len > 1e-12 {
                let s = (-(b.1 - a.1) / len * d, (b.0 - a.0) / len * d);
                for side in [1.0, -1.0] {
                    let o = (side * s.0, side * s.1);
                    seg.crossings(
                        from,
                        (a.0 + o.0, a.1 + o.1),
                        (b.0 + o.0, b.1 + o.1),
                        &mut ts,
                    );
                }
            }
            seg.circle_crossings(from, a, d, &mut ts);
        }
        ts.sort_by(f64::total_cmp);
        ts.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
        let mut run: Option<(f64, bool)> = None;
        for w in ts.windows(2) {
            let mid = seg.point_at(from, (w[0] + w[1]) / 2.0);
            // Just past a nearly straight corner, an edge's offset is nearer the next edge than `d`
            // by only half `d` times the turn squared: the margin is small enough to catch that,
            // yet larger than rounding.
            let clear = (point_inside_polygon(mid, poly) == inside)
                && point_clearance(mid, poly) >= d - 1e-9;
            match run {
                Some((_, c)) if c == clear => {}
                Some((t0, c)) => {
                    let (p, piece) = seg.part(from, t0, w[0]);
                    out.push((p, piece, c));
                    run = Some((w[0], clear));
                }
                None => run = Some((w[0], clear)),
            }
        }
        if let Some((t0, c)) = run {
            let (p, piece) = seg.part(from, t0, 1.0);
            out.push((p, piece, c));
        }
    }
    out
}

/// Whether the cutter's centre, following `path`, stays on the `inside` (or outside, when
/// `!inside`) of the polygon and `d` from every edge.
fn keeps_clear(path: &ContourPath2D, poly: &[(f64, f64)], d: f64, inside: bool) -> bool {
    clearance_pieces(&path.elements(), poly, d, inside)
        .iter()
        .all(|piece| piece.2)
}

/// The exact offset of a polygon by `d`, inward when `inside` and outward otherwise: the loops
/// along which the cutter's centre stays on that side of the polygon and `d` from its nearest
/// edge, joined end to end with the polygon's interior on the left (so `place_path` turns every
/// loop into climb or conventional cutting). Each edge is moved `d` to that side and each corner
/// the offset moves away from is rounded by an arc about it; what of that stays `d` from every
/// edge is joined into closed loops.
fn polygon_offset_loops(raw: &[(f64, f64)], d: f64, inside: bool) -> Vec<ContourPath2D> {
    let dist = |a: (f64, f64), b: (f64, f64)| (a.0 - b.0).hypot(a.1 - b.1);
    let mut poly: Vec<(f64, f64)> = Vec::with_capacity(raw.len());
    for &p in raw {
        if poly.last().is_none_or(|&q| dist(p, q) > 1e-9) {
            poly.push(p);
        }
    }
    while poly.len() > 1 && dist(poly[0], poly[poly.len() - 1]) <= 1e-9 {
        poly.pop();
    }
    let n = poly.len();
    if n < 3 {
        return Vec::new();
    }
    let area2: f64 = (0..n)
        .map(|k| poly[k].0 * poly[(k + 1) % n].1 - poly[(k + 1) % n].0 * poly[k].1)
        .sum();
    if area2 < 0.0 {
        poly.reverse();
    }
    let side_sign = if inside { 1.0 } else { -1.0 };
    let shift = |k: usize| {
        let (a, b) = (poly[k], poly[(k + 1) % n]);
        let len = dist(a, b);
        (
            -(b.1 - a.1) / len * d * side_sign,
            (b.0 - a.0) / len * d * side_sign,
        )
    };
    let mut elements = Vec::with_capacity(2 * n);
    for k in 0..n {
        let (a, b, c) = (poly[k], poly[(k + 1) % n], poly[(k + 2) % n]);
        let (s, s_next) = (shift(k), shift((k + 1) % n));
        let end = (b.0 + s.0, b.1 + s.1);
        elements.push(((a.0 + s.0, a.1 + s.1), PathSeg2D::Line { to: end }));
        // Round every corner the offset moves away from: reflex corners when offsetting inward
        // (turning right, cross < 0), convex corners when offsetting outward (turning left,
        // cross > 0).
        let cross = (b.0 - a.0) * (c.1 - b.1) - (b.1 - a.1) * (c.0 - b.0);
        if cross * side_sign < 0.0 {
            let to = (b.0 + s_next.0, b.1 + s_next.1);
            if dist(end, to) > 1e-6 {
                elements.push((
                    end,
                    PathSeg2D::Arc {
                        to,
                        center: b,
                        ccw: !inside,
                    },
                ));
            }
        }
    }
    let pieces: Vec<((f64, f64), PathSeg2D)> = clearance_pieces(&elements, &poly, d, inside)
        .into_iter()
        .filter(|piece| piece.2)
        .map(|(from, seg, _)| (from, seg))
        .collect();

    // Each piece runs on from where another ends, round to where the first began: the nearest,
    // as two ways of finding one crossing can differ by more than rounding where they graze.
    let mut used = vec![false; pieces.len()];
    let mut loops = Vec::new();
    for first in 0..pieces.len() {
        if used[first] {
            continue;
        }
        used[first] = true;
        let start = pieces[first].0;
        let mut chain = vec![first];
        let mut at = pieces[first].1.end();
        let closed = loop {
            let next = (0..pieces.len())
                .filter(|&j| !used[j])
                .min_by(|&i, &j| dist(pieces[i].0, at).total_cmp(&dist(pieces[j].0, at)));
            let gap = next.map_or(f64::INFINITY, |j| dist(pieces[j].0, at));
            if dist(at, start) <= gap {
                break dist(at, start) < 1e-3;
            }
            let Some(j) = next.filter(|_| gap < 1e-3) else {
                break false;
            };
            used[j] = true;
            chain.push(j);
            at = pieces[j].1.end();
        };
        if !closed {
            continue;
        }
        // Leave out pieces too short for the G-code to show, cutting an arc too short to tell
        // from a full circle as a line, and close the loop exactly.
        let mut segs = Vec::with_capacity(chain.len());
        let mut length = 0.0;
        for j in chain {
            let (from, seg) = &pieces[j];
            let len = seg.length(*from);
            if len < 1e-4 {
                continue;
            }
            length += len;
            segs.push(match seg {
                PathSeg2D::Arc { to, .. } if dist(*from, *to) < 0.01 => PathSeg2D::Line { to: *to },
                s => s.clone(),
            });
        }
        if let Some(PathSeg2D::Line { to } | PathSeg2D::Arc { to, .. }) = segs.last_mut() {
            *to = start;
        }
        if length > 0.05 {
            loops.push(ContourPath2D { start, segs });
        }
    }
    if !inside && loops.len() > 1 {
        // Put the outer boundary (positive signed area) ahead of any enclosed cavity loops.
        let signed_area2 = |p: &ContourPath2D| -> f64 {
            let pts = p.outline();
            (0..pts.len())
                .map(|k| pts[k].0 * pts[(k + 1) % pts.len()].1 - pts[(k + 1) % pts.len()].0 * pts[k].1)
                .sum()
        };
        loops.sort_by(|a, b| signed_area2(b).total_cmp(&signed_area2(a)));
    }
    loops
}

/// Whether `p` lies inside the polygon, or on its edge.
pub(crate) fn point_inside_polygon(p: (f64, f64), poly: &[(f64, f64)]) -> bool {
    let mut inside = false;
    for k in 0..poly.len() {
        let (a, b) = (poly[k], poly[(k + 1) % poly.len()]);
        let e = (b.0 - a.0, b.1 - a.1);
        let len2 = (e.0 * e.0 + e.1 * e.1).max(1e-18);
        let s = (((p.0 - a.0) * e.0 + (p.1 - a.1) * e.1) / len2).clamp(0.0, 1.0);
        if (a.0 + s * e.0 - p.0).hypot(a.1 + s * e.1 - p.1) < 1e-4 {
            return true;
        }
        if (a.1 > p.1) != (b.1 > p.1) && p.0 < a.0 + (p.1 - a.1) * e.0 / e.1 {
            inside = !inside;
        }
    }
    inside
}

/// The stretches of a closed island loop along which the cutter stays inside the pocket's wall,
/// the polygon its wall pass follows, in cutting order; `None` when the whole loop is inside, so
/// it is cut whole. An island closer to the wall than the cutter's diameter puts part of its loop
/// past the wall, where it would cut into it: that part is left out, and the strip between island
/// and wall, too narrow for this cutter, is left for a smaller one.
fn island_loop_inside_wall(
    path: &ContourPath2D,
    wall: &[(f64, f64)],
) -> Option<Vec<ContourPath2D>> {
    if wall.len() < 3 {
        return None;
    }
    // Split each segment where it crosses the wall, and mark each piece inside or not.
    let mut pieces: Vec<((f64, f64), PathSeg2D, bool)> = Vec::new();
    let mut cur = path.start;
    for seg in &path.segs {
        let mut ts = vec![0.0, 1.0];
        for k in 0..wall.len() {
            seg.crossings(cur, wall[k], wall[(k + 1) % wall.len()], &mut ts);
        }
        ts.sort_by(f64::total_cmp);
        ts.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
        for t in ts.windows(2) {
            let to = seg.point_at(cur, t[1]);
            let piece = match *seg {
                PathSeg2D::Line { .. } => PathSeg2D::Line { to },
                PathSeg2D::Arc { center, ccw, .. } => PathSeg2D::Arc { to, center, ccw },
            };
            let inside = point_inside_polygon(seg.point_at(cur, (t[0] + t[1]) / 2.0), wall);
            pieces.push((seg.point_at(cur, t[0]), piece, inside));
        }
        cur = seg.end();
    }
    // Start at a piece outside, so that no stretch inside runs across the loop's start.
    let first_out = pieces.iter().position(|p| !p.2)?;
    let is_closed = (path.start.0 - path.end().0).hypot(path.start.1 - path.end().1) < 1e-3;
    if is_closed {
        pieces.rotate_left(first_out);
    }
    let mut runs = Vec::new();
    let mut run: Option<ContourPath2D> = None;
    for (from, piece, inside) in pieces {
        if inside {
            match run.as_mut() {
                Some(r) => r.segs.push(piece),
                None => {
                    run = Some(ContourPath2D {
                        start: from,
                        segs: vec![piece],
                    })
                }
            }
        } else if let Some(r) = run.take() {
            runs.push(r);
        }
    }
    runs.extend(run);
    runs.retain(|r| {
        let mut at = r.start;
        let mut len = 0.0;
        for seg in &r.segs {
            len += seg.length(at);
            at = seg.end();
        }
        len > 0.05
    });
    Some(runs)
}

/// Mirror of `island_loop_inside_wall` for a plain polygon pocket: splits `path` analytically
/// wherever it comes nearer than `keep` to any edge or corner of `wall_poly`, keeping only the
/// runs that stay inside `wall_poly` and at least `keep` from every edge. Returns `None` when the
/// entire loop stays clear.
fn path_inside_polygon_clearance(
    path: &ContourPath2D,
    wall_poly: &[(f64, f64)],
    keep: f64,
) -> Option<Vec<ContourPath2D>> {
    if wall_poly.len() < 3 {
        return None;
    }
    let mut pieces = clearance_pieces(&path.elements(), wall_poly, keep, true);
    let first_out = pieces.iter().position(|p| !p.2)?;
    let is_closed = (path.start.0 - path.end().0).hypot(path.start.1 - path.end().1) < 1e-3;
    if is_closed {
        pieces.rotate_left(first_out);
    }
    let mut runs = Vec::new();
    let mut run: Option<ContourPath2D> = None;
    for (from, piece, inside) in pieces {
        if inside {
            match run.as_mut() {
                Some(r) => r.segs.push(piece),
                None => {
                    run = Some(ContourPath2D {
                        start: from,
                        segs: vec![piece],
                    })
                }
            }
        } else if let Some(r) = run.take() {
            runs.push(r);
        }
    }
    runs.extend(run);
    runs.retain(|r| {
        let mut at = r.start;
        let mut len = 0.0;
        for seg in &r.segs {
            len += seg.length(at);
            at = seg.end();
        }
        len > 0.05
    });
    Some(runs)
}

pub(crate) enum IslandKeepout2D {
    Circle { cx: f64, cy: f64, r: f64 },
    Slot { p1: (f64, f64), p2: (f64, f64), r: f64 },
    Poly(Vec<(f64, f64)>),
    ExactPoly { raw: Vec<(f64, f64)>, offset: f64 },
}

pub(crate) fn build_island_keepout(
    ic: &EvaluatedContour,
    offset: f64,
    tf: &Transform2D,
    cut_dir: &str,
) -> Option<IslandKeepout2D> {
    if ic.items.len() == 1 && ic.items[0].kind == "circle" {
        let it = &ic.items[0];
        let (lx, ly) = tuple_xy(it.fields.get("center")).unwrap_or((0.0, 0.0));
        let r_base = q_opt(it.fields.get("dia"))
            .map(|d| d * 0.5)
            .or_else(|| q_opt(it.fields.get("rad")))
            .unwrap_or(0.0);
        if r_base > 1e-6 {
            let (cx, cy) = tf.apply_xy(lx, ly);
            return Some(IslandKeepout2D::Circle { cx, cy, r: r_base + offset });
        }
    }
    if let Some((p1, p2, r_half)) = slot_contour_geom(ic) {
        let r = r_half + offset;
        if r > 1e-6 {
            return Some(IslandKeepout2D::Slot {
                p1: tf.apply_xy(p1.0, p1.1),
                p2: tf.apply_xy(p2.0, p2.1),
                r,
            });
        }
    }
    if let Some(raw) = plain_polygon(ic) {
        let world_raw: Vec<(f64, f64)> = raw.iter().map(|&(x, y)| tf.apply_xy(x, y)).collect();
        return Some(IslandKeepout2D::ExactPoly {
            raw: world_raw,
            offset,
        });
    }
    let poly = contour_polyline(ic, offset, tf, false, cut_dir);
    (poly.len() >= 3).then_some(IslandKeepout2D::Poly(poly))
}

impl IslandKeepout2D {
    fn contains(&self, p: (f64, f64)) -> bool {
        match self {
            Self::Circle { cx, cy, r } => (p.0 - cx).hypot(p.1 - cy) < *r - 1e-4,
            Self::Slot { p1, p2, r } => point_segment_distance(p, *p1, *p2) < *r - 1e-4,
            Self::Poly(poly) => point_inside_polygon(p, poly),
            Self::ExactPoly { raw, offset } => {
                point_inside_polygon(p, raw) || point_clearance(p, raw) < *offset - 1e-4
            }
        }
    }

    fn crossings(&self, seg: &PathSeg2D, from: (f64, f64), ts: &mut Vec<f64>) {
        match self {
            Self::Poly(poly) => {
                for k in 0..poly.len() {
                    seg.crossings(from, poly[k], poly[(k + 1) % poly.len()], ts);
                }
            }
            Self::Slot { p1, p2, r } => {
                let len = (p2.0 - p1.0).hypot(p2.1 - p1.1);
                if len > 1e-12 {
                    let s = (-(p2.1 - p1.1) / len * r, (p2.0 - p1.0) / len * r);
                    for side in [1.0, -1.0] {
                        let o = (side * s.0, side * s.1);
                        seg.crossings(
                            from,
                            (p1.0 + o.0, p1.1 + o.1),
                            (p2.0 + o.0, p2.1 + o.1),
                            ts,
                        );
                    }
                }
                seg.circle_crossings(from, *p1, *r, ts);
                seg.circle_crossings(from, *p2, *r, ts);
            }
            Self::ExactPoly { raw, offset } => {
                let n = raw.len();
                let d = *offset;
                for k in 0..n {
                    let (a, b) = (raw[k], raw[(k + 1) % n]);
                    let len = (b.0 - a.0).hypot(b.1 - a.1);
                    if len > 1e-12 {
                        let s = (-(b.1 - a.1) / len * d, (b.0 - a.0) / len * d);
                        for side in [1.0, -1.0] {
                            let o = (side * s.0, side * s.1);
                            seg.crossings(
                                from,
                                (a.0 + o.0, a.1 + o.1),
                                (b.0 + o.0, b.1 + o.1),
                                ts,
                            );
                        }
                    }
                    seg.circle_crossings(from, a, d, ts);
                }
            }
            Self::Circle { cx, cy, r } => match *seg {
                PathSeg2D::Line { to } => {
                    let dx = to.0 - from.0;
                    let dy = to.1 - from.1;
                    let fx = from.0 - cx;
                    let fy = from.1 - cy;
                    let qa = dx * dx + dy * dy;
                    let qb = 2.0 * (fx * dx + fy * dy);
                    let qc = fx * fx + fy * fy - r * r;
                    let disc = qb * qb - 4.0 * qa * qc;
                    if qa > 1e-18 && disc >= 0.0 {
                        let sq = disc.sqrt();
                        for t in [(-qb - sq) / (2.0 * qa), (-qb + sq) / (2.0 * qa)] {
                            if t > 0.0 && t < 1.0 {
                                ts.push(t);
                            }
                        }
                    }
                }
                PathSeg2D::Arc { to, center, ccw } => {
                    let (ra, a0, sweep) = PathSeg2D::arc_angles(from, center, to, ccw);
                    let d = (cx - center.0).hypot(cy - center.1);
                    if d > 1e-9 && d < ra + r && d > (ra - r).abs() {
                        let a_dist = (ra * ra - r * r + d * d) / (2.0 * d);
                        let h = (ra * ra - a_dist * a_dist).max(0.0).sqrt();
                        let mx = center.0 + a_dist * (cx - center.0) / d;
                        let my = center.1 + a_dist * (cy - center.1) / d;
                        let rx = -(cy - center.1) * (h / d);
                        let ry = (cx - center.0) * (h / d);
                        for (ix, iy) in [(mx + rx, my + ry), (mx - rx, my - ry)] {
                            let ang = (iy - center.1).atan2(ix - center.0);
                            let t = ((ang - a0) * sweep.signum()).rem_euclid(2.0 * PI) / sweep.abs();
                            if t > 0.0 && t < 1.0 {
                                ts.push(t);
                            }
                        }
                    }
                }
            },
        }
    }
}

/// Mirror of `island_loop_inside_wall`: clips the pocket's outer wall cleanup loop so it never
/// slices through any island whose offset zone overlaps the pocket wall. Returns `None` when the
/// entire wall loop stays outside all islands (preserving byte-identical paths on open pockets).
#[allow(dead_code)]
fn wall_loop_outside_islands(
    path: &ContourPath2D,
    islands: &[IslandKeepout2D],
) -> Option<Vec<ContourPath2D>> {
    let refs: Vec<&IslandKeepout2D> = islands.iter().collect();
    wall_loop_outside_island_refs(path, &refs)
}

pub(crate) fn wall_loop_outside_island_refs(
    path: &ContourPath2D,
    islands: &[&IslandKeepout2D],
) -> Option<Vec<ContourPath2D>> {
    if islands.is_empty() {
        return None;
    }
    let mut pieces: Vec<((f64, f64), PathSeg2D, bool)> = Vec::new();
    let mut cur = path.start;
    for seg in &path.segs {
        let mut ts = vec![0.0, 1.0];
        for isl in islands {
            isl.crossings(seg, cur, &mut ts);
        }
        ts.sort_by(f64::total_cmp);
        ts.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
        for t in ts.windows(2) {
            let to = seg.point_at(cur, t[1]);
            let piece = match *seg {
                PathSeg2D::Line { .. } => PathSeg2D::Line { to },
                PathSeg2D::Arc { center, ccw, .. } => PathSeg2D::Arc { to, center, ccw },
            };
            let mid = seg.point_at(cur, (t[0] + t[1]) * 0.5);
            let inside_any_island = islands.iter().any(|isl| isl.contains(mid));
            pieces.push((seg.point_at(cur, t[0]), piece, !inside_any_island));
        }
        cur = seg.end();
    }
    let first_blocked = pieces.iter().position(|p| !p.2)?;
    let is_closed = (path.start.0 - path.end().0).hypot(path.start.1 - path.end().1) < 1e-3;
    if is_closed {
        pieces.rotate_left(first_blocked);
    }
    let mut runs = Vec::new();
    let mut run: Option<ContourPath2D> = None;
    for (from, piece, outside_all) in pieces {
        if outside_all {
            match run.as_mut() {
                Some(r) => r.segs.push(piece),
                None => {
                    run = Some(ContourPath2D {
                        start: from,
                        segs: vec![piece],
                    })
                }
            }
        } else if let Some(r) = run.take() {
            runs.push(r);
        }
    }
    runs.extend(run);
    runs.retain(|r| {
        let mut at = r.start;
        let mut len = 0.0;
        for seg in &r.segs {
            len += seg.length(at);
            at = seg.end();
        }
        len > 0.05
    });
    Some(runs)
}

fn contour_path(
    cont: &EvaluatedContour,
    offset: f64,
    transform: &Transform2D,
    inside: bool,
    cut_dir: &str,
) -> Option<ContourPath2D> {
    let mut local_path: Option<ContourPath2D> = None;
    for it in &cont.items {
        if it.kind == "rect" {
            let (cx, cy) = tuple_xy(it.fields.get("center")).unwrap_or((0.0, 0.0));
            let (w, h) = tuple_xy(it.fields.get("size")).unwrap_or((40.0, 40.0));
            let raw_hx = w / 2.0 + offset;
            let raw_hy = h / 2.0 + offset;
            if inside && (raw_hx <= 1e-4 || raw_hy <= 1e-4) {
                continue;
            }
            let hx = raw_hx.max(0.02);
            let hy = raw_hy.max(0.02);
            let cr_raw = q_or(it.fields.get("corner_rad"), 0.0);
            let cr = if cr_raw > 0.01 {
                (cr_raw + offset).clamp(0.0, hx.min(hy))
            } else {
                0.0
            };
            if cr > 0.02 {
                // Exact 8-segment CCW rounded rectangle (4 straight edges + 4 true 90° arcs)
                let start = (cx - hx + cr, cy - hy);
                let mut segs = Vec::with_capacity(8);
                let push_line = |s: &mut Vec<PathSeg2D>, from: (f64, f64), to: (f64, f64)| {
                    if (to.0 - from.0).hypot(to.1 - from.1) > 1e-4 {
                        s.push(PathSeg2D::Line { to });
                    }
                };
                let p1 = (cx + hx - cr, cy - hy);
                let p2 = (cx + hx, cy - hy + cr);
                let p3 = (cx + hx, cy + hy - cr);
                let p4 = (cx + hx - cr, cy + hy);
                let p5 = (cx - hx + cr, cy + hy);
                let p6 = (cx - hx, cy + hy - cr);
                let p7 = (cx - hx, cy - hy + cr);
                push_line(&mut segs, start, p1);
                segs.push(PathSeg2D::Arc { to: p2, center: (cx + hx - cr, cy - hy + cr), ccw: true });
                push_line(&mut segs, p2, p3);
                segs.push(PathSeg2D::Arc { to: p4, center: (cx + hx - cr, cy + hy - cr), ccw: true });
                push_line(&mut segs, p4, p5);
                segs.push(PathSeg2D::Arc { to: p6, center: (cx - hx + cr, cy + hy - cr), ccw: true });
                push_line(&mut segs, p6, p7);
                segs.push(PathSeg2D::Arc { to: start, center: (cx - hx + cr, cy - hy + cr), ccw: true });
                local_path = Some(ContourPath2D { start, segs });
            } else {
                let p0 = (cx - hx, cy - hy);
                let p1 = (cx + hx, cy - hy);
                let p2 = (cx + hx, cy + hy);
                let p3 = (cx - hx, cy + hy);
                local_path = Some(ContourPath2D {
                    start: p0,
                    segs: vec![
                        PathSeg2D::Line { to: p1 },
                        PathSeg2D::Line { to: p2 },
                        PathSeg2D::Line { to: p3 },
                        PathSeg2D::Line { to: p0 },
                    ],
                });
            }
        } else if it.kind == "circle" {
            let (cx, cy) = tuple_xy(it.fields.get("center")).unwrap_or((0.0, 0.0));
            let raw_rad = q_or(it.fields.get("dia"), 20.0) / 2.0 + offset;
            if inside && raw_rad <= 1e-4 {
                continue;
            }
            let rad = raw_rad.max(0.02);
            let p_pos = (cx + rad, cy);
            let p_neg = (cx - rad, cy);
            local_path = Some(ContourPath2D {
                start: p_pos,
                segs: vec![
                    PathSeg2D::Arc { to: p_neg, center: (cx, cy), ccw: true },
                    PathSeg2D::Arc { to: p_pos, center: (cx, cy), ccw: true },
                ],
            });
        } else if it.kind == "polygon" {
            // Obround slot (preserves `from`, `to`, `width` from expander) -> 2 lines + 2 exact 180° end arcs!
            if let (Some(p1), Some(p2), Some(width)) = (
                tuple_xy(it.fields.get("from")),
                tuple_xy(it.fields.get("to")),
                q_opt(it.fields.get("width")),
            ) {
                let raw_rad = width / 2.0 + offset;
                if inside && raw_rad <= 1e-4 {
                    continue;
                }
                let rad = raw_rad.max(0.02);
                let dx = p2.0 - p1.0;
                let dy = p2.1 - p1.1;
                let len = dx.hypot(dy);
                if len < 1e-4 {
                    let p_pos = (p1.0 + rad, p1.1);
                    let p_neg = (p1.0 - rad, p1.1);
                    local_path = Some(ContourPath2D {
                        start: p_pos,
                        segs: vec![
                            PathSeg2D::Arc { to: p_neg, center: p1, ccw: true },
                            PathSeg2D::Arc { to: p_pos, center: p1, ccw: true },
                        ],
                    });
                } else {
                    let nx = dy / len;
                    let ny = -dx / len;
                    let a1 = (p1.0 + rad * nx, p1.1 + rad * ny);
                    let a2 = (p2.0 + rad * nx, p2.1 + rad * ny);
                    let b2 = (p2.0 - rad * nx, p2.1 - rad * ny);
                    let b1 = (p1.0 - rad * nx, p1.1 - rad * ny);
                    local_path = Some(ContourPath2D {
                        start: a1,
                        segs: vec![
                            PathSeg2D::Line { to: a2 },
                            PathSeg2D::Arc { to: b2, center: p2, ccw: true },
                            PathSeg2D::Line { to: b1 },
                            PathSeg2D::Arc { to: a1, center: p1, ccw: true },
                        ],
                    });
                }
            } else if let Some(bulged) = extract_polygon_bulged(it.fields.get("points")) {
                let tess = tessellate_bulged_polygon(&bulged);
                if let Some(path) = bulged_polygon_offset_path(&bulged, offset)
                    .filter(|p| bulged_offset_stays_clear(p, &tess, offset))
                {
                    local_path = Some(path);
                } else if tess.len() >= 3 {
                    if let Some(path) = polygon_offset_path(&tess, offset) {
                        local_path = Some(path);
                    }
                }
            } else {
                let raw = if it.fields.contains_key("bulges") {
                    contour_to_polygon(cont).unwrap_or_default()
                } else {
                    extract_polygon_xy(it.fields.get("points"))
                };
                if raw.len() >= 3 {
                    if let Some(path) = polygon_offset_path(&raw, offset) {
                        local_path = Some(path);
                    }
                }
            }
        }
    }
    if local_path.is_none() {
        if let Some(raw) = contour_to_polygon(cont) {
            if raw.len() >= 3 {
                local_path = polygon_offset_path(&raw, offset);
            }
        }
    }

    Some(place_path(local_path?, transform, inside, cut_dir))
}

/// The polygon offset by `offset`, positive outward, corner by corner, counter-clockwise.
fn polygon_offset_path(raw: &[(f64, f64)], offset: f64) -> Option<ContourPath2D> {
    let corners = offset_polygon_corners(raw, offset);
    if corners.len() < 3 {
        return None;
    }
    // Reach each corner in a line, then cut a rounded one as its true arc.
    let reach = |c: &OffsetCorner| match *c {
        OffsetCorner::Point(p) => p,
        OffsetCorner::Round { from, .. } => from,
    };
    let start = reach(&corners[0]);
    let mut segs: Vec<PathSeg2D> = Vec::with_capacity(corners.len() + 1);
    for (k, corner) in corners.iter().enumerate() {
        if k > 0 {
            segs.push(PathSeg2D::Line { to: reach(corner) });
        }
        if let OffsetCorner::Round {
            to, center, ccw, ..
        } = *corner
        {
            segs.push(PathSeg2D::Arc { to, center, ccw });
        }
    }
    segs.push(PathSeg2D::Line { to: start });
    Some(ContourPath2D { start, segs })
}

/// A path built counter-clockwise in the contour's own frame, moved into place by `transform`
/// and turned to cut in `cut_dir` on the `inside` or outside of the contour.
fn place_path(
    path: ContourPath2D,
    transform: &Transform2D,
    inside: bool,
    cut_dir: &str,
) -> ContourPath2D {
    let reflected = transform.is_reflected();
    let t_start = transform.apply_xy(path.start.0, path.start.1);
    let t_segs: Vec<PathSeg2D> = path
        .segs
        .into_iter()
        .map(|s| match s {
            PathSeg2D::Line { to } => PathSeg2D::Line {
                to: transform.apply_xy(to.0, to.1),
            },
            PathSeg2D::Arc { to, center, ccw } => PathSeg2D::Arc {
                to: transform.apply_xy(to.0, to.1),
                center: transform.apply_xy(center.0, center.1),
                ccw: if reflected { !ccw } else { ccw },
            },
        })
        .collect();
    let transformed = ContourPath2D {
        start: t_start,
        segs: t_segs,
    };

    // Local paths are constructed CCW; reflection flips orientation to CW
    let is_ccw = !reflected;
    let want_ccw = if cut_dir == "climb" { inside } else { !inside };
    if is_ccw != want_ccw {
        transformed.reversed()
    } else {
        transformed
    }
}

/// The contour's points when it is a plain polygon/polyline/path: not a rect, a circle or a slot.
pub(crate) fn plain_polygon(cont: &EvaluatedContour) -> Option<Vec<(f64, f64)>> {
    if let Some(it) = cont
        .items
        .iter()
        .rev()
        .find(|it| matches!(it.kind.as_str(), "rect" | "circle" | "polygon"))
    {
        let slot = tuple_xy(it.fields.get("from")).is_some()
            && tuple_xy(it.fields.get("to")).is_some()
            && q_opt(it.fields.get("width")).is_some();
        if it.kind != "polygon" || slot {
            return None;
        }
        if it.fields.contains_key("bulges") {
            return contour_to_polygon(cont);
        }
        let raw = extract_polygon_xy(it.fields.get("points"));
        return (raw.len() >= 3).then_some(raw);
    }
    contour_to_polygon(cont).filter(|p| p.len() >= 3)
}

/// Whether every edge's corner-to-corner offset segment still runs forward along its original
/// edge (fails when adjacent miters cross past each other into a self-intersecting bow-tie).
fn offset_edges_keep_direction(raw: &[(f64, f64)], offset: f64) -> bool {
    if raw.len() < 3 || offset.abs() < 1e-6 {
        return true;
    }
    let mut poly = raw.to_vec();
    let area2: f64 = (0..poly.len())
        .map(|i| {
            let j = (i + 1) % poly.len();
            poly[i].0 * poly[j].1 - poly[j].0 * poly[i].1
        })
        .sum();
    if area2 < 0.0 {
        poly.reverse();
    }
    let corners = offset_polygon_corners(&poly, offset);
    if corners.len() != poly.len() {
        return false;
    }
    let leave = |c: &OffsetCorner| match *c {
        OffsetCorner::Point(p) => p,
        OffsetCorner::Round { to, .. } => to,
    };
    let reach = |c: &OffsetCorner| match *c {
        OffsetCorner::Point(p) => p,
        OffsetCorner::Round { from, .. } => from,
    };
    let n = poly.len();
    (0..n).all(|i| {
        let j = (i + 1) % n;
        let e = (poly[j].0 - poly[i].0, poly[j].1 - poly[i].1);
        let a = leave(&corners[i]);
        let b = reach(&corners[j]);
        (b.0 - a.0) * e.0 + (b.1 - a.1) * e.1 >= -1e-6
    })
}

fn contour_bulged_polygon(cont: &EvaluatedContour) -> Option<Vec<(f64, f64, f64)>> {
    let it = cont
        .items
        .iter()
        .rev()
        .find(|it| matches!(it.kind.as_str(), "rect" | "circle" | "polygon"))?;
    let slot = tuple_xy(it.fields.get("from")).is_some()
        && tuple_xy(it.fields.get("to")).is_some()
        && q_opt(it.fields.get("width")).is_some();
    if it.kind != "polygon" || slot {
        return None;
    }
    extract_polygon_bulged(it.fields.get("points"))
}

/// The closed paths `offset` from the contour, as `contour_path` places them. Offset inward past
/// a polygon's narrow parts, or outward past a narrow notch or gap, its corners' path turns back
/// across the walls it should keep clear of (or reverses an edge into a bow-tie): the exact offset
/// is cut instead, a loop for each piece it separates into.
pub(crate) fn contour_paths(
    cont: &EvaluatedContour,
    offset: f64,
    transform: &Transform2D,
    inside: bool,
    cut_dir: &str,
) -> Vec<ContourPath2D> {
    if let Some(bulged) = contour_bulged_polygon(cont) {
        let tess = tessellate_bulged_polygon(&bulged);
        if let Some(path) = bulged_polygon_offset_path(&bulged, offset)
            .filter(|p| bulged_offset_stays_clear(p, &tess, offset))
        {
            return vec![place_path(path, transform, inside, cut_dir)];
        }
    }
    if offset.abs() > 1e-6 {
        if let Some(raw) = plain_polygon(cont) {
            let inward = offset < 0.0;
            let d = offset.abs();
            if let Some(path) = polygon_offset_path(&raw, offset) {
                if !keeps_clear(&path, &raw, d, inward)
                    || !offset_edges_keep_direction(&raw, offset)
                {
                    return polygon_offset_loops(&raw, d, inward)
                        .into_iter()
                        .map(|p| place_path(p, transform, inside, cut_dir))
                        .collect();
                }
            }
        }
    }
    contour_path(cont, offset, transform, inside, cut_dir)
        .into_iter()
        .collect()
}

/// A pocket's rings, from `levels`, the rings at each inset deepest first, in the order to cut
/// them: each after the rings inside it and before the ring around it, so that each part of a
/// pocket the deeper insets split it into is cleared before the next.
fn nested_cutting_order(levels: Vec<Vec<ContourPath2D>>) -> Vec<ContourPath2D> {
    let mut rings = Vec::new();
    let mut level = Vec::new();
    for (k, ls) in levels.into_iter().enumerate() {
        for ring in ls {
            rings.push(ring);
            level.push(k);
        }
    }
    let outlines: Vec<Vec<(f64, f64)>> = rings.iter().map(ContourPath2D::outline).collect();
    let mut within: Vec<Vec<usize>> = vec![Vec::new(); rings.len()];
    let mut outermost = Vec::new();
    for i in 0..rings.len() {
        // The ring around it: the nearest one further out that has it inside.
        let around = (0..rings.len())
            .filter(|&j| level[j] > level[i] && point_inside_polygon(rings[i].start, &outlines[j]))
            .min_by_key(|&j| level[j]);
        match around {
            Some(j) => within[j].push(i),
            None => outermost.push(i),
        }
    }
    fn after_those_within(i: usize, within: &[Vec<usize>], order: &mut Vec<usize>) {
        for &j in &within[i] {
            after_those_within(j, within, order);
        }
        order.push(i);
    }
    let mut order = Vec::with_capacity(rings.len());
    for i in outermost {
        after_those_within(i, &within, &mut order);
    }
    let mut rings: Vec<Option<ContourPath2D>> = rings.into_iter().map(Some).collect();
    order.into_iter().filter_map(|i| rings[i].take()).collect()
}

/// Where inside `ring`, a pocket's ring, a helix entry has the most room from the pocket's
/// `wall`: the best of the ring's centroid, its start and a grid over it, with that room.
pub(crate) fn helix_spot(ring: &ContourPath2D, wall: &[(f64, f64)]) -> ((f64, f64), f64) {
    let outline = ring.outline();
    let (mut x0, mut x1, mut y0, mut y1) = (
        f64::INFINITY,
        f64::NEG_INFINITY,
        f64::INFINITY,
        f64::NEG_INFINITY,
    );
    for p in &outline {
        x0 = x0.min(p.0);
        x1 = x1.max(p.0);
        y0 = y0.min(p.1);
        y1 = y1.max(p.1);
    }
    let grid = (0..9).flat_map(|iy| {
        (0..13).map(move |ix| {
            (
                x0 + (ix as f64 + 0.5) / 13.0 * (x1 - x0),
                y0 + (iy as f64 + 0.5) / 9.0 * (y1 - y0),
            )
        })
    });
    let mut best = (ring.start, point_clearance(ring.start, wall));
    for p in std::iter::once(ring.centroid()).chain(grid) {
        if point_inside_polygon(p, &outline) && point_inside_polygon(p, wall) {
            let room = point_clearance(p, wall);
            if room > best.1 {
                best = (p, room);
            }
        }
    }
    best
}

pub(crate) fn build_concentric_pocket_paths(
    cont: &EvaluatedContour,
    base_inset: f64,
    step_over: f64,
    transform: &Transform2D,
    cut_dir: &str,
) -> Vec<ContourPath2D> {
    let mut max_half = 0.0f64;
    for it in &cont.items {
        if it.kind == "rect" {
            let (w, h) = tuple_xy(it.fields.get("size")).unwrap_or((40.0, 40.0));
            max_half = (w.min(h) / 2.0 - base_inset).max(0.0);
        } else if it.kind == "circle" {
            let dia = q_or(it.fields.get("dia"), 20.0);
            max_half = (dia / 2.0 - base_inset).max(0.0);
        } else if it.kind == "polygon" {
            if let Some(width) = q_opt(it.fields.get("width")) {
                max_half = (width / 2.0 - base_inset).max(0.0);
            } else {
                let raw = if it.fields.contains_key("bulges") {
                    contour_to_polygon(cont).unwrap_or_default()
                } else {
                    extract_polygon_xy(it.fields.get("points"))
                };
                if raw.len() >= 3 {
                    let (mut x0, mut x1, mut y0, mut y1) = (f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY);
                    for (x, y) in &raw {
                        x0 = x0.min(*x);
                        x1 = x1.max(*x);
                        y0 = y0.min(*y);
                        y1 = y1.max(*y);
                    }
                    let span = (x1 - x0).min(y1 - y0);
                    max_half = (span / 2.0 - base_inset).max(0.0);
                }
            }
        }
    }
    if max_half <= 0.0 {
        if let Some(raw) = contour_to_polygon(cont) {
            if let Some((x0, x1, y0, y1)) = polygon_bounds(&raw) {
                let span = (x1 - x0).min(y1 - y0);
                max_half = (span / 2.0 - base_inset).max(0.0);
            }
        }
    }
    let mut offsets = vec![base_inset];
    let inner_margin = (step_over * 0.25).min(0.5);
    let mut cur = base_inset + step_over;
    while cur < base_inset + max_half - inner_margin && offsets.len() < 80 {
        offsets.push(cur);
        cur += step_over;
    }
    offsets.reverse();
    let levels: Vec<Vec<ContourPath2D>> = offsets
        .into_iter()
        .map(|ins| contour_paths(cont, -ins, transform, true, cut_dir))
        .collect();
    let mut ordered = if levels.iter().all(|ls| ls.len() <= 1) {
        levels.into_iter().flatten().collect::<Vec<_>>()
    } else {
        nested_cutting_order(levels)
    };
    // Collapse degenerate 0-width hairpin inner offset rings (e.g. narrow slot centerlines)
    // into a single one-way centerline pass so the cutter does not backtrack 100% through air.
    let n_rings = ordered.len();
    for (idx, ring) in ordered.iter_mut().enumerate() {
        let is_inner_or_degenerate_only = idx + 1 < n_rings || max_half < 0.08;
        if is_inner_or_degenerate_only {
            if let Some(collapsed) = collapse_degenerate_centerline_ring(ring) {
                *ring = collapsed;
            }
        }
    }
    ordered
}

/// If a closed pocket offset ring has collapsed to a 0-width hairpin (all outline vertices
/// lie within `<= 0.08 mm` of the axis between its two farthest endpoints), collapse it to a
/// single one-way straight pass so we never re-cut 100% air on the return leg.
fn collapse_degenerate_centerline_ring(ring: &ContourPath2D) -> Option<ContourPath2D> {
    if ring.segs.len() < 2 {
        return None;
    }
    let pts = ring.outline();
    if pts.len() < 3 {
        return None;
    }
    let mut best_a = pts[0];
    let mut best_b = pts[0];
    let mut best_d2 = 0.0f64;
    for i in 0..pts.len() {
        for j in (i + 1)..pts.len() {
            let dx = pts[j].0 - pts[i].0;
            let dy = pts[j].1 - pts[i].1;
            let d2 = dx * dx + dy * dy;
            if d2 > best_d2 {
                best_d2 = d2;
                best_a = pts[i];
                best_b = pts[j];
            }
        }
    }
    let span = best_d2.sqrt();
    if span < 0.5 {
        return None;
    }
    let ux = (best_b.0 - best_a.0) / span;
    let uy = (best_b.1 - best_a.1) / span;
    let max_perp = pts
        .iter()
        .map(|&(px, py)| ((px - best_a.0) * (-uy) + (py - best_a.1) * ux).abs())
        .fold(0.0f64, f64::max);
    if max_perp <= 0.08 {
        Some(ContourPath2D {
            start: best_a,
            segs: vec![PathSeg2D::Line { to: best_b }],
        })
    } else {
        None
    }
}

#[allow(dead_code)]
fn build_concentric_pocket_rings(
    cont: &EvaluatedContour,
    base_inset: f64,
    step_over: f64,
    transform: &Transform2D,
    cut_dir: &str,
) -> Vec<Vec<(f64, f64)>> {
    let mut max_half = 0.0f64;
    for it in &cont.items {
        if it.kind == "rect" {
            let (w, h) = tuple_xy(it.fields.get("size")).unwrap_or((40.0, 40.0));
            max_half = (w.min(h) / 2.0 - base_inset).max(0.0);
        } else if it.kind == "circle" {
            let dia = q_or(it.fields.get("dia"), 20.0);
            max_half = (dia / 2.0 - base_inset).max(0.0);
        } else if it.kind == "polygon" {
            let raw = extract_polygon_xy(it.fields.get("points"));
            if raw.len() >= 3 {
                let (mut x0, mut x1, mut y0, mut y1) = (f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY);
                for (x, y) in &raw {
                    x0 = x0.min(*x);
                    x1 = x1.max(*x);
                    y0 = y0.min(*y);
                    y1 = y1.max(*y);
                }
                let span = (x1 - x0).min(y1 - y0);
                max_half = (span / 2.0 - base_inset).max(0.0);
            }
        }
    }
    let mut offsets = vec![base_inset];
    let inner_margin = (step_over * 0.25).min(0.5);
    let mut cur = base_inset + step_over;
    while cur < base_inset + max_half - inner_margin && offsets.len() < 80 {
        offsets.push(cur);
        cur += step_over;
    }
    // Cut from inner-most ring outward to pocket wall (all rings climb-milled!)
    offsets.reverse();
    offsets
        .into_iter()
        .map(|ins| contour_polyline(cont, -ins, transform, true, cut_dir))
        .filter(|r| !r.is_empty())
        .collect()
}

/// Multi-turn helical ramp entry respecting the programmed `ramp_deg` angle.
/// Starts cleanly just above `z_cur` (`(z_cur + 0.5).min(z_cur + clearance_z)`) and steps down
/// at `pitch <= 2 * pi * hr * tan(ramp_deg)`, ending with a flat cleanup circle at `z_next`.
#[allow(clippy::too_many_arguments)]
pub(crate) fn emit_helix_entry(
    moves: &mut Vec<Move>,
    base: &Move,
    start_pt: (f64, f64),
    center: (f64, f64),
    z_cur: f64,
    z_next: f64,
    clearance_z: f64,
    ramp_deg: f64,
    plunge_feed: f64,
) {
    let (hx, hy) = start_pt;
    let (cx, cy) = center;
    let hr = (hx - cx).hypot(hy - cy).max(0.2);
    let z_clear = (z_cur + clearance_z).max(z_cur + 0.5);
    let z_ramp_start = (z_cur + 0.5).min(z_clear);
    moves.push(Move { kind: "rapid".into(), x: Some(hx), y: Some(hy), ..base.clone() });
    moves.push(Move { kind: "rapid".into(), z: Some(z_clear), ..base.clone() });
    if z_clear - z_ramp_start > 0.05 {
        moves.push(Move { kind: "rapid".into(), z: Some(z_ramp_start), ..base.clone() });
    }
    let total_dz = (z_ramp_start - z_next).max(0.0);
    let circ = 2.0 * std::f64::consts::PI * hr;
    let max_pitch = (circ * ramp_deg.clamp(0.5, 15.0).to_radians().tan()).max(0.01);
    let turns = ((total_dz / max_pitch).ceil() as usize).clamp(1, 500);
    let step_z = total_dz / (turns as f64);
    for t in 1..=turns {
        let z_t = if t == turns {
            z_next
        } else {
            ((z_ramp_start - step_z * (t as f64)) * 1000.0).round() / 1000.0
        };
        moves.push(Move {
            kind: "arc_ccw".into(),
            x: Some(hx),
            y: Some(hy),
            z: Some(z_t),
            i: Some(cx - hx),
            j: Some(cy - hy),
            feed: Some(plunge_feed),
            feed_mode: Some("mm_min".into()),
            ..base.clone()
        });
    }
    // Flat floor cleanup circle at z_next
    moves.push(Move {
        kind: "arc_ccw".into(),
        x: Some(hx),
        y: Some(hy),
        z: Some(z_next),
        i: Some(cx - hx),
        j: Some(cy - hy),
        feed: Some(plunge_feed),
        feed_mode: Some("mm_min".into()),
        ..base.clone()
    });
}

/// Setup-wide rapid-plunge safety guard matching Lean 4 `SafetyGate.lean` (`RAPID_PLUNGE_INTO_UNCUT_STOCK`).
///
/// Tracks `deepest_cut_z` (initialized to `0.0mm` stock top per setup) across emitted moves.
/// Any downward rapid (`G00 Z..`) targeting below `deepest_cut_z + 0.500mm` is clamped to stop
/// at the safe rapid floor (`deepest_cut_z + 0.500mm`) and transitions the remaining depth at
/// controlled linear feed (`G01`). Valid rapids above `deepest_cut_z + 0.500mm` are untouched.
fn enforce_setup_rapid_plunge_safety(
    moves: &mut Vec<Move>,
    retract_z: f64,
    clearance_z: f64,
    initial_deepest_cut_z: f64,
) {
    let mut deepest_cut_z = initial_deepest_cut_z;
    let mut cur_z = retract_z;
    let safe_lat_z = clearance_z.min(retract_z);
    let mut needs_fix = false;

    // Fast path: scan first to avoid allocating when all rapids are already safe.
    for mv in moves.iter() {
        match mv.kind.as_str() {
            "tool_change" | "home" | "end" => {
                cur_z = retract_z;
            }
            "cycle_drill" | "cycle_peck" | "cycle_bore" | "cycle_ream" | "cycle_tap"
            | "cycle_helix_thread" => {
                if let Some(z) = mv.z {
                    deepest_cut_z = deepest_cut_z.min(z);
                }
            }
            "linear" | "arc_cw" | "arc_ccw" => {
                if let Some(z) = mv.z {
                    cur_z = z;
                    deepest_cut_z = deepest_cut_z.min(z);
                }
            }
            "probe" => {
                if let Some(z) = mv.z {
                    cur_z = z;
                }
            }
            "rapid" => {
                let is_lateral = mv.x.is_some() || mv.y.is_some();
                if is_lateral
                    && (cur_z < safe_lat_z - 1e-6 || mv.z.is_some_and(|nz| nz < safe_lat_z - 1e-6))
                {
                    needs_fix = true;
                    break;
                }
                if let Some(nz) = mv.z {
                    let min_safe_z = ((deepest_cut_z * 1000.0).ceil() / 1000.0) + 0.5;
                    if nz < cur_z - 1e-6 && nz < min_safe_z - 1e-6 {
                        needs_fix = true;
                        break;
                    }
                    cur_z = nz;
                }
            }
            _ => {}
        }
    }
    if !needs_fix {
        return;
    }

    let orig = std::mem::take(moves);
    moves.reserve(orig.len() + 8);
    deepest_cut_z = initial_deepest_cut_z;
    cur_z = retract_z;

    for (idx, mv) in orig.iter().enumerate() {
        match mv.kind.as_str() {
            "tool_change" | "home" | "end" => {
                cur_z = retract_z;
                moves.push(mv.clone());
            }
            "cycle_drill" | "cycle_peck" | "cycle_bore" | "cycle_ream" | "cycle_tap"
            | "cycle_helix_thread" => {
                if let Some(z) = mv.z {
                    deepest_cut_z = deepest_cut_z.min(z);
                }
                moves.push(mv.clone());
            }
            "linear" | "arc_cw" | "arc_ccw" => {
                if let Some(z) = mv.z {
                    cur_z = z;
                    deepest_cut_z = deepest_cut_z.min(z);
                }
                moves.push(mv.clone());
            }
            "probe" => {
                if let Some(z) = mv.z {
                    cur_z = z;
                }
                moves.push(mv.clone());
            }
            "rapid" => {
                let is_lateral = mv.x.is_some() || mv.y.is_some();
                // Bug #4: Never execute a lateral XY rapid below `clearance_z` (even when z_top < 0).
                if is_lateral && cur_z < safe_lat_z - 1e-6 {
                    let mut lift_mv = mv.clone();
                    lift_mv.x = None;
                    lift_mv.y = None;
                    lift_mv.z = Some(safe_lat_z);
                    moves.push(lift_mv);
                    cur_z = safe_lat_z;
                }
                if let Some(nz) = mv.z {
                    let min_safe_z = ((deepest_cut_z * 1000.0).ceil() / 1000.0) + 0.5;
                    if is_lateral && nz < safe_lat_z - 1e-6 {
                        let mut xy_mv = mv.clone();
                        xy_mv.z = None;
                        moves.push(xy_mv);
                        if nz < min_safe_z - 1e-6 {
                            let safe_feed = orig[idx + 1..]
                                .iter()
                                .take(6)
                                .find_map(|m| {
                                    if matches!(m.kind.as_str(), "linear" | "arc_cw" | "arc_ccw") {
                                        m.feed
                                    } else {
                                        None
                                    }
                                })
                                .unwrap_or(150.0)
                                .clamp(50.0, 300.0);
                            if min_safe_z < cur_z - 0.05 {
                                let mut stop_mv = mv.clone();
                                stop_mv.x = None;
                                stop_mv.y = None;
                                stop_mv.z = Some(min_safe_z);
                                moves.push(stop_mv);
                            }
                            let mut feed_mv = mv.clone();
                            feed_mv.kind = "linear".into();
                            feed_mv.x = None;
                            feed_mv.y = None;
                            feed_mv.z = Some(nz);
                            feed_mv.feed = Some(safe_feed);
                            feed_mv.feed_mode = Some("mm_min".into());
                            moves.push(feed_mv);
                            cur_z = nz;
                            deepest_cut_z = deepest_cut_z.min(nz);
                        } else {
                            let mut z_mv = mv.clone();
                            z_mv.x = None;
                            z_mv.y = None;
                            z_mv.z = Some(nz);
                            moves.push(z_mv);
                            cur_z = nz;
                        }
                    } else if nz < cur_z - 1e-6 && nz < min_safe_z - 1e-6 {
                        let safe_feed = orig[idx + 1..]
                            .iter()
                            .take(6)
                            .find_map(|m| {
                                if matches!(m.kind.as_str(), "linear" | "arc_cw" | "arc_ccw") {
                                    m.feed
                                } else {
                                    None
                                }
                            })
                            .unwrap_or(150.0)
                            .clamp(50.0, 300.0);

                        if mv.x.is_some() || mv.y.is_some() {
                            let mut xy_mv = mv.clone();
                            xy_mv.z = None;
                            moves.push(xy_mv);
                        }
                        if min_safe_z < cur_z - 0.05 {
                            let mut stop_mv = mv.clone();
                            stop_mv.x = None;
                            stop_mv.y = None;
                            stop_mv.z = Some(min_safe_z);
                            moves.push(stop_mv);
                        }
                        let mut feed_mv = mv.clone();
                        feed_mv.kind = "linear".into();
                        feed_mv.x = None;
                        feed_mv.y = None;
                        feed_mv.z = Some(nz);
                        feed_mv.feed = Some(safe_feed);
                        feed_mv.feed_mode = Some("mm_min".into());
                        moves.push(feed_mv);
                        cur_z = nz;
                        deepest_cut_z = deepest_cut_z.min(nz);
                    } else {
                        cur_z = nz;
                        moves.push(mv.clone());
                    }
                } else {
                    moves.push(mv.clone());
                }
            }
            _ => {
                moves.push(mv.clone());
            }
        }
    }
}

fn r3(v: f64) -> f64 {
    let x = (v * 1000.0).round() / 1000.0;
    if x == 0.0 { 0.0 } else { x }
}

/// Emit multi-pass orbital countersinking G02/G03 moves directly on `at: points`.
#[allow(clippy::too_many_arguments)]
fn emit_orbital_countersink_op(
    moves: &mut Vec<Move>,
    base: &Move,
    op: &ExpandedOp,
    prog: &ExpandedProgram,
    tool: &HashMap<String, EvalVal>,
    pts: &[(f64, f64)],
    drilled_pilots: &[(f64, f64, f64, f64, f64)],
    hole_ctx: &crate::hole_opt::HoleClearanceContext,
    setup_has_clamps: bool,
    retract_z: f64,
    clearance_z: f64,
    cut_dir: &str,
    feed: f64,
) {
    let Some(first_g) = crate::validator::resolve_orbital_countersink_geom(op, tool, None, &prog.material) else {
        return;
    };
    let z_approach_default = r3((first_g.z_top + clearance_z).max(clearance_z).min(retract_z));
    let hop_plans = crate::hole_opt::plan_hole_hops(
        pts,
        false,
        hole_ctx,
        z_approach_default,
        retract_z,
        clearance_z,
        first_g.csk_dia * 0.5,
        Some(tool),
    );
    let is_ccw = (cut_dir != "conventional") ^ op.transform.is_reflected();
    let arc_kind = if is_ccw { "arc_ccw" } else { "arc_cw" };
    let plunge_feed = r2((feed * 0.5).clamp(40.0, 400.0));
    let lead_feed = r2((feed * 0.85).max(10.0));

    moves.push(Move {
        kind: "rapid".into(),
        z: Some(retract_z),
        ..base.clone()
    });
    let mut at_retract_z = true;

    for (hole_idx, &(px, py)) in pts.iter().enumerate() {
        let inferred_pilot = drilled_pilots
            .iter()
            .filter(|&&(hx, hy, _, _, _)| (hx - px).hypot(hy - py) < 0.15)
            .map(|&(_, _, d, _, _)| d)
            .reduce(f64::max);
        let Some(g) = crate::validator::resolve_orbital_countersink_geom(
            op,
            tool,
            inferred_pilot,
            &prog.material,
        ) else {
            continue;
        };

        let cx = r3(px);
        let cy = r3(py);
        let z_approach = r3((g.z_top + clearance_z).max(clearance_z).min(retract_z));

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
        }

        let r_orbit = r3(g.orbit_r);
        let r_half = r3(r_orbit * 0.5);
        let acx = r3(cx + r_half);
        let p_engage = (r3(cx + r_orbit), cy);

        for pass_i in 1..=g.passes {
            let frac = (pass_i as f64) / (g.passes as f64);
            let sz_pass = g.chamfer_axial * frac;
            let z_pass = r3(g.z_top - (sz_pass + g.tip_offset));
            let is_final_pass = pass_i == g.passes;

            let cad_ev = if is_final_pass {
                let cad_hole_dia = if g.hole_dia > 0.1 {
                    g.hole_dia
                } else {
                    (g.csk_dia - 2.0 * g.chamfer_radial).max(0.5)
                };
                Some(json!({
                    "kind": "edge_break",
                    "contour": {
                        "shape": "circle",
                        "cx": r2(cx),
                        "cy": r2(cy),
                        "dia": r2(cad_hole_dia),
                    },
                    "side": "inside",
                    "z_face": r2(g.z_top),
                    "size": r2(g.chamfer_radial.max(0.15)),
                }))
            } else {
                None
            };

            // Feed safely down the pilot center to pass Z depth (never G00 below z_approach)
            let mut plunge_meta = json!({
                "orbital_countersink": {
                    "csk_dia_mm": r3(g.csk_dia),
                    "hole_dia_mm": r3(g.hole_dia),
                    "pass": pass_i,
                    "passes": g.passes,
                    "orbit_r_mm": r_orbit,
                }
            });
            if r_orbit <= 0.02 {
                if let Some(ev) = cad_ev {
                    plunge_meta["cad_event"] = ev;
                }
                moves.push(Move {
                    kind: "linear".into(),
                    x: Some(cx),
                    y: Some(cy),
                    z: Some(z_pass),
                    feed: Some(plunge_feed),
                    feed_mode: Some("mm_min".into()),
                    meta: plunge_meta,
                    ..base.clone()
                });
                continue;
            }

            moves.push(Move {
                kind: "linear".into(),
                x: Some(cx),
                y: Some(cy),
                z: Some(z_pass),
                feed: Some(plunge_feed),
                feed_mode: Some("mm_min".into()),
                meta: plunge_meta,
                ..base.clone()
            });

            // Smooth semicircular tangential lead-in from hole center to orbital radius
            moves.push(Move {
                kind: arc_kind.into(),
                x: Some(p_engage.0),
                y: Some(p_engage.1),
                z: Some(z_pass),
                i: Some(r3(acx - cx)),
                j: Some(0.0),
                feed: Some(lead_feed),
                feed_mode: Some("mm_min".into()),
                meta: json!({ "arc_lead_in": true }),
                ..base.clone()
            });

            // Full 360-deg orbital countersink pass
            let mut orbit_meta = json!({
                "force_xy": true,
                "orbital_countersink_pass": pass_i,
                "passes": g.passes,
            });
            if let Some(ev) = cad_ev {
                orbit_meta["cad_event"] = ev;
            }
            moves.push(Move {
                kind: arc_kind.into(),
                x: Some(p_engage.0),
                y: Some(p_engage.1),
                z: Some(z_pass),
                i: Some(r3(cx - p_engage.0)),
                j: Some(0.0),
                feed: Some(feed),
                feed_mode: Some("mm_min".into()),
                meta: orbit_meta,
                ..base.clone()
            });

            // Smooth semicircular tangential lead-out back to hole center
            moves.push(Move {
                kind: arc_kind.into(),
                x: Some(cx),
                y: Some(cy),
                z: Some(z_pass),
                i: Some(r3(acx - p_engage.0)),
                j: Some(0.0),
                feed: Some(lead_feed),
                feed_mode: Some("mm_min".into()),
                meta: json!({ "arc_lead_out": true }),
                ..base.clone()
            });
        }

        let hop = hop_plans[hole_idx];
        let is_last = hole_idx + 1 == pts.len();
        if setup_has_clamps || hop.emit_retract_after || is_last {
            moves.push(Move {
                kind: "rapid".into(),
                z: Some(retract_z),
                ..base.clone()
            });
            at_retract_z = true;
        } else {
            moves.push(Move {
                kind: "rapid".into(),
                z: Some(z_approach),
                ..base.clone()
            });
            at_retract_z = false;
        }
    }

    if !at_retract_z {
        moves.push(Move {
            kind: "rapid".into(),
            z: Some(retract_z),
            ..base.clone()
        });
    }
}

/// Emit helical circular interpolation `bore` / `circle_mill` moves directly on `at: points`,
/// supporting pre-drilled `pilot_dia`, optional radial roughing rings, `leave_wall`,
/// combined rough + `finish_pass`, tangential arc lead-in/out, and `wear` / `controller` CRC.
#[allow(clippy::too_many_arguments)]
fn emit_helical_bore_op(
    moves: &mut Vec<Move>,
    base: &Move,
    op: &ExpandedOp,
    tool: &HashMap<String, EvalVal>,
    pts: &[(f64, f64)],
    drilled_pilots: &mut Vec<(f64, f64, f64, f64, f64)>,
    hole_ctx: &crate::hole_opt::HoleClearanceContext,
    setup_has_clamps: bool,
    retract_z: f64,
    clearance_z: f64,
    cut_dir: &str,
    rough_feed: f64,
    resolved_rpm: Option<f64>,
    last_spindle_rpm: &mut Option<f64>,
) {
    let Some(bg) = crate::validator::resolve_helical_bore_geom(op, tool) else {
        return;
    };
    if bg.bore_dia <= bg.tool_dia + 1e-4 {
        return;
    }

    let z_clear_top = r3((0.0_f64.max(bg.z_top) + clearance_z).min(retract_z));
    let hop_plans = crate::hole_opt::plan_hole_hops(
        pts,
        false,
        hole_ctx,
        z_clear_top,
        retract_z,
        clearance_z,
        bg.bore_dia * 0.5,
        Some(tool),
    );

    let is_ccw = (cut_dir != "conventional") ^ op.transform.is_reflected();
    let s_ccw = if is_ccw { 1.0_f64 } else { -1.0_f64 };
    let arc_kind = if is_ccw { "arc_ccw" } else { "arc_cw" };
    let crc_code = if is_ccw { "G41" } else { "G42" };
    let comp_mode = resolve_mill_comp_mode(op, tool);
    let lead_arc_rad = parse_lead_arc_rad(op.fields.get("lead_in"));
    let spring_pass = op
        .fields
        .get("spring_pass")
        .and_then(EvalVal::as_bool)
        .unwrap_or(false);

    let flutes = q_or(tool.get("flutes"), 4.0).max(1.0);
    let finish_rpm = op
        .fields
        .get("finish_speed")
        .and_then(EvalVal::as_qty)
        .map(|q| {
            if q.dimension == Dimension::SurfaceSpeed {
                ((1000.0 * q.value) / (PI * bg.tool_dia.max(0.5))).round()
            } else {
                q.value
            }
        })
        .or(resolved_rpm);
    let finish_feed = op
        .fields
        .get("finish_feed")
        .and_then(EvalVal::as_qty)
        .map(|q| match q.dimension {
            Dimension::FeedPerMin => q.value,
            Dimension::FeedPerTooth => {
                (q.value * flutes * finish_rpm.unwrap_or(4000.0) * 10.0).round() / 10.0
            }
            Dimension::FeedPerRev => (q.value * finish_rpm.unwrap_or(4000.0) * 10.0).round() / 10.0,
            _ => rough_feed,
        })
        .unwrap_or(rough_feed);

    let step_over_mm = op
        .fields
        .get("step_over")
        .and_then(EvalVal::as_qty)
        .map(|q| {
            if q.dimension == Dimension::Percent {
                (bg.tool_dia * (q.value / 100.0)).max(0.25)
            } else {
                q.value.max(0.25)
            }
        })
        .unwrap_or_else(|| (bg.tool_dia * 0.35).max(0.25));

    let r_tool = bg.tool_dia * 0.5;
    let z_start = r3(bg.z_top);
    let z_end = r3(bg.z_bottom);
    let dz_total = (z_start - z_end).max(0.0);

    moves.push(Move {
        kind: "rapid".into(),
        z: Some(retract_z),
        ..base.clone()
    });
    let mut at_retract_z = true;

    for (hole_idx, &(px, py)) in pts.iter().enumerate() {
        let cx = r3(px);
        let cy = r3(py);

        let inferred_pilot = drilled_pilots
            .iter()
            .filter(|&&(hx, hy, _, _, zb)| {
                (hx - px).hypot(hy - py) < 0.15 && (zb <= bg.z_bottom + 3.0 || bg.z_top < 0.0)
            })
            .map(|&(_, _, d, _, _)| d)
            .reduce(f64::max);
        let r_pilot = bg.pilot_dia.or(inferred_pilot).unwrap_or(0.0) * 0.5;

        // Build ordered radial helical passes for this bore:
        // (orbit_r, step_down, feed, rpm_opt, comp_mode, do_spring, is_final)
        let mut radial_passes: Vec<(f64, f64, f64, Option<f64>, MillCompMode, bool, bool)> =
            Vec::new();

        let do_separate_finish = bg.finish_pass && bg.leave_wall > 1e-4;
        let r_rough_target = if do_separate_finish {
            bg.orbit_r_rough
        } else {
            bg.orbit_r_finish
        };

        let mut rough_radii: Vec<f64> = Vec::new();
        if r_rough_target > 1e-4 {
            let needs_inner_rings = (r_rough_target > r_tool + 0.05
                && r_pilot < r_rough_target - r_tool + 0.05)
                || ((r_rough_target + r_tool) - r_pilot > step_over_mm * 1.35
                    && r_rough_target > step_over_mm + 0.05);
            if needs_inner_rings {
                let r_pilot_orbit = (r_pilot - r_tool).max(0.0);
                let mut r_cur = if r_pilot > r_tool + 0.1 {
                    (r_pilot_orbit + step_over_mm).min(r_rough_target)
                } else {
                    (r_tool * 0.45).min(r_rough_target)
                };
                while r_cur < r_rough_target - 0.05 && rough_radii.len() < 24 {
                    rough_radii.push(r_cur);
                    r_cur += step_over_mm;
                }
            }
            rough_radii.push(r_rough_target);
        }

        if do_separate_finish {
            for r_orb in rough_radii {
                radial_passes.push((
                    r_orb,
                    bg.step_down,
                    rough_feed,
                    resolved_rpm,
                    MillCompMode::Cam,
                    false,
                    false,
                ));
            }
            radial_passes.push((
                bg.orbit_r_finish,
                bg.finish_step_down,
                finish_feed,
                finish_rpm,
                comp_mode,
                spring_pass,
                true,
            ));
        } else {
            let n_r = rough_radii.len();
            for (idx, r_orb) in rough_radii.into_iter().enumerate() {
                let is_last_r = idx + 1 == n_r;
                radial_passes.push((
                    r_orb,
                    bg.step_down,
                    rough_feed,
                    resolved_rpm,
                    if is_last_r { comp_mode } else { MillCompMode::Cam },
                    is_last_r && spring_pass,
                    is_last_r,
                ));
            }
        }

        // Rapid XY to hole center
        moves.push(Move {
            kind: "rapid".into(),
            x: Some(cx),
            y: Some(cy),
            ..base.clone()
        });
        if at_retract_z {
            moves.push(Move {
                kind: "rapid".into(),
                z: Some(z_clear_top),
                ..base.clone()
            });
        }

        for (pass_idx, &(raw_r_orb, pass_sd, pass_feed, pass_rpm, pass_cm, do_spring, is_final)) in
            radial_passes.iter().enumerate()
        {
            if let Some(rpm) = pass_rpm {
                if last_spindle_rpm.is_none_or(|prev| (prev - rpm).abs() > 0.5) {
                    moves.push(Move {
                        kind: "spindle".into(),
                        spindle_rpm: Some(rpm),
                        ..base.clone()
                    });
                    *last_spindle_rpm = Some(rpm);
                }
            }

            let r_orb_q = r3(raw_r_orb).max(0.05);
            let r_half = r3(lead_arc_rad
                .map(|r| r.clamp(0.05, r_orb_q * 0.5))
                .unwrap_or(r_orb_q * 0.5))
            .max(0.025);
            let d_comp = if pass_cm == MillCompMode::Controller {
                r_tool
            } else {
                0.0
            };
            let r_lead_prog = r3(r_half + d_comp);
            let acx = r3(cx + r_orb_q - r_half);
            let p_arc_start = (r3(acx - r_lead_prog), cy);
            let p_engage = (r3(acx + r_lead_prog), cy);
            let main_i = r3(cx - p_engage.0);

            let approach_feed = r2((pass_feed * 2.0).clamp(200.0, 900.0));
            let plunge_feed = r2((pass_feed * 0.6).clamp(40.0, 500.0));
            let lead_feed = r2((pass_feed * 0.85).max(10.0));
            let descend_feed = if bg.z_top < 0.0 {
                approach_feed
            } else {
                plunge_feed
            };

            if pass_idx > 0 {
                // Return to z_clear_top at bore center before starting next radial/finish pass
                moves.push(Move {
                    kind: "rapid".into(),
                    z: Some(z_clear_top),
                    ..base.clone()
                });
            }

            // 1. Descend to z_start and activate CRC tangentially when applicable
            if pass_cm == MillCompMode::Controller {
                let d_lin = r3(r_tool + 0.5);
                let pre_y = r3(cy + s_ccw * d_lin);
                moves.push(Move {
                    kind: "linear".into(),
                    x: Some(p_arc_start.0),
                    y: Some(pre_y),
                    z: Some(z_clear_top),
                    feed: Some(approach_feed),
                    feed_mode: Some("mm_min".into()),
                    ..base.clone()
                });
                moves.push(Move {
                    kind: "linear".into(),
                    x: Some(p_arc_start.0),
                    y: Some(p_arc_start.1),
                    z: Some(z_clear_top),
                    feed: Some(lead_feed),
                    feed_mode: Some("mm_min".into()),
                    meta: json!({
                        "crc": crc_code,
                        "comp_mode": "controller",
                        "crc_lead_in": true,
                    }),
                    ..base.clone()
                });
                moves.push(Move {
                    kind: "linear".into(),
                    x: Some(p_arc_start.0),
                    y: Some(p_arc_start.1),
                    z: Some(z_start),
                    feed: Some(descend_feed),
                    feed_mode: Some("mm_min".into()),
                    meta: json!({
                        "comp_mode": "controller",
                        "crc_active": crc_code,
                    }),
                    ..base.clone()
                });
            } else {
                moves.push(Move {
                    kind: "linear".into(),
                    x: Some(cx),
                    y: Some(cy),
                    z: Some(z_start),
                    feed: Some(descend_feed),
                    feed_mode: Some("mm_min".into()),
                    ..base.clone()
                });
                if pass_cm == MillCompMode::Wear {
                    let d_lin = r3((r_orb_q * 0.40).clamp(0.05, 0.35));
                    let pre_y = r3(cy + s_ccw * d_lin);
                    moves.push(Move {
                        kind: "linear".into(),
                        x: Some(p_arc_start.0),
                        y: Some(pre_y),
                        z: Some(z_start),
                        feed: Some(approach_feed),
                        feed_mode: Some("mm_min".into()),
                        ..base.clone()
                    });
                    moves.push(Move {
                        kind: "linear".into(),
                        x: Some(p_arc_start.0),
                        y: Some(p_arc_start.1),
                        z: Some(z_start),
                        feed: Some(lead_feed),
                        feed_mode: Some("mm_min".into()),
                        meta: json!({
                            "crc": crc_code,
                            "comp_mode": "wear",
                            "crc_lead_in": true,
                        }),
                        ..base.clone()
                    });
                } else if (p_arc_start.0 - cx).abs() > 1e-4 {
                    moves.push(Move {
                        kind: "linear".into(),
                        x: Some(p_arc_start.0),
                        y: Some(p_arc_start.1),
                        z: Some(z_start),
                        feed: Some(lead_feed),
                        feed_mode: Some("mm_min".into()),
                        ..base.clone()
                    });
                }
            }

            // 2. Smooth tangential semicircular lead-in arc to orbit engagement point
            let lead_in_meta = if pass_cm != MillCompMode::Cam {
                json!({
                    "comp_mode": pass_cm.as_str(),
                    "crc_active": crc_code,
                    "arc_lead_in": true,
                })
            } else {
                json!({ "arc_lead_in": true })
            };
            moves.push(Move {
                kind: arc_kind.into(),
                x: Some(p_engage.0),
                y: Some(p_engage.1),
                z: Some(z_start),
                i: Some(r3(acx - p_arc_start.0)),
                j: Some(0.0),
                feed: Some(lead_feed),
                feed_mode: Some("mm_min".into()),
                meta: lead_in_meta,
                ..base.clone()
            });

            // 3. Helical turns from z_start down to z_end
            let n_turns = ((dz_total / pass_sd.max(0.05)).ceil() as usize).max(1);
            for t in 1..=n_turns {
                let z_t = if t == n_turns {
                    z_end
                } else {
                    r3(z_start - dz_total * (t as f64 / n_turns as f64))
                };
                let mut hmeta = json!({
                    "force_xy": true,
                    "helical_bore": true,
                    "bore_dia_mm": r3(bg.bore_dia),
                    "turn": t,
                    "turns": n_turns,
                    "pass": pass_idx + 1,
                });
                if pass_cm != MillCompMode::Cam {
                    hmeta["comp_mode"] = json!(pass_cm.as_str());
                    hmeta["crc_active"] = json!(crc_code);
                }
                moves.push(Move {
                    kind: arc_kind.into(),
                    x: Some(p_engage.0),
                    y: Some(p_engage.1),
                    z: Some(z_t),
                    i: Some(main_i),
                    j: Some(0.0),
                    feed: Some(pass_feed),
                    feed_mode: Some("mm_min".into()),
                    meta: hmeta,
                    ..base.clone()
                });
            }

            // 4. Flat bottom cleanup 360-deg circle at z_end (carries CAD solid hole event on final pass)
            let mut flat_meta = json!({
                "force_xy": true,
                "helical_bore_floor_cleanup": true,
                "bore_dia_mm": r3(bg.bore_dia),
            });
            if pass_cm != MillCompMode::Cam {
                flat_meta["comp_mode"] = json!(pass_cm.as_str());
                flat_meta["crc_active"] = json!(crc_code);
            }
            if is_final {
                flat_meta["cad_event"] = json!({
                    "kind": "hole",
                    "x": r2(cx),
                    "y": r2(cy),
                    "z_top": r2(bg.z_top),
                    "depth": r2(bg.depth),
                    "dia": r2(bg.bore_dia),
                    "hole_kind": "bore",
                    "tip_angle_deg": 180.0,
                });
            }
            moves.push(Move {
                kind: arc_kind.into(),
                x: Some(p_engage.0),
                y: Some(p_engage.1),
                z: Some(z_end),
                i: Some(main_i),
                j: Some(0.0),
                feed: Some(pass_feed),
                feed_mode: Some("mm_min".into()),
                meta: flat_meta,
                ..base.clone()
            });

            if do_spring {
                let mut sp_meta = json!({
                    "force_xy": true,
                    "helical_bore_spring_pass": true,
                });
                if pass_cm != MillCompMode::Cam {
                    sp_meta["comp_mode"] = json!(pass_cm.as_str());
                    sp_meta["crc_active"] = json!(crc_code);
                }
                moves.push(Move {
                    kind: arc_kind.into(),
                    x: Some(p_engage.0),
                    y: Some(p_engage.1),
                    z: Some(z_end),
                    i: Some(main_i),
                    j: Some(0.0),
                    feed: Some(pass_feed),
                    feed_mode: Some("mm_min".into()),
                    meta: sp_meta,
                    ..base.clone()
                });
            }

            // 5. Smooth tangential semicircular lead-out arc back toward bore center
            let lead_out_meta = if pass_cm != MillCompMode::Cam {
                json!({
                    "comp_mode": pass_cm.as_str(),
                    "crc_active": crc_code,
                    "arc_lead_out": true,
                })
            } else {
                json!({ "arc_lead_out": true })
            };
            moves.push(Move {
                kind: arc_kind.into(),
                x: Some(p_arc_start.0),
                y: Some(p_arc_start.1),
                z: Some(z_end),
                i: Some(r3(acx - p_engage.0)),
                j: Some(0.0),
                feed: Some(lead_feed),
                feed_mode: Some("mm_min".into()),
                meta: lead_out_meta,
                ..base.clone()
            });

            // 6. Cancel CRC tangentially and return to bore center (cx, cy)
            if pass_cm == MillCompMode::Wear {
                let d_lin = r3((r_orb_q * 0.40).clamp(0.05, 0.35));
                let post_y = r3(cy - s_ccw * d_lin);
                moves.push(Move {
                    kind: "linear".into(),
                    x: Some(p_arc_start.0),
                    y: Some(post_y),
                    z: Some(z_end),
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
                    z: Some(z_end),
                    feed: Some(approach_feed),
                    feed_mode: Some("mm_min".into()),
                    ..base.clone()
                });
            } else if pass_cm == MillCompMode::Controller {
                let d_lin = r3(r_tool + 0.5);
                let post_y = r3(cy - s_ccw * d_lin);
                moves.push(Move {
                    kind: "linear".into(),
                    x: Some(p_arc_start.0),
                    y: Some(p_arc_start.1),
                    z: Some(z_clear_top),
                    feed: Some(approach_feed),
                    feed_mode: Some("mm_min".into()),
                    meta: json!({
                        "comp_mode": "controller",
                        "crc_active": crc_code,
                    }),
                    ..base.clone()
                });
                moves.push(Move {
                    kind: "linear".into(),
                    x: Some(p_arc_start.0),
                    y: Some(post_y),
                    z: Some(z_clear_top),
                    feed: Some(lead_feed),
                    feed_mode: Some("mm_min".into()),
                    meta: json!({
                        "crc": "G40",
                        "comp_mode": "controller",
                        "crc_lead_out": true,
                    }),
                    ..base.clone()
                });
                moves.push(Move {
                    kind: "linear".into(),
                    x: Some(cx),
                    y: Some(cy),
                    z: Some(z_clear_top),
                    feed: Some(approach_feed),
                    feed_mode: Some("mm_min".into()),
                    ..base.clone()
                });
            } else if (p_arc_start.0 - cx).abs() > 1e-4 {
                moves.push(Move {
                    kind: "linear".into(),
                    x: Some(cx),
                    y: Some(cy),
                    z: Some(z_end),
                    feed: Some(approach_feed),
                    feed_mode: Some("mm_min".into()),
                    ..base.clone()
                });
            }
        }

        drilled_pilots.push((px, py, bg.bore_dia, bg.z_top, bg.z_bottom));

        let hop = hop_plans[hole_idx];
        let is_last = hole_idx + 1 == pts.len();
        if setup_has_clamps || hop.emit_retract_after || is_last {
            moves.push(Move {
                kind: "rapid".into(),
                z: Some(retract_z),
                ..base.clone()
            });
            at_retract_z = true;
        } else {
            moves.push(Move {
                kind: "rapid".into(),
                z: Some(z_clear_top),
                ..base.clone()
            });
            at_retract_z = false;
        }
    }

    if !at_retract_z {
        moves.push(Move {
            kind: "rapid".into(),
            z: Some(retract_z),
            ..base.clone()
        });
    }
}

/// Compute Z-step target depths for `face_mill` from `z_top` down to `z_bot` (Issue #58).
/// Strictly honors `step_down` as a maximum depth-of-cut ceiling (`ap <= step_down`):
/// - When `force_equal` (`equal_z_steps: true`) OR when naive stepping would leave a tiny
///   rubbing final sliver (`n_floor >= 1 && rem > 1e-4 && rem <= sd * 0.18`, e.g.
///   `2.50mm / 0.35mm` leaving a `0.05mm` sliver), balances across
///   `n = ceil((total - 1e-6) / sd)` equal passes (`eq = total / n <= sd`, e.g. `8 × 0.3125mm`)
///   instead of absorbing upward into `n_floor` passes that silently exceed `step_down`.
/// - Otherwise (e.g. `2.50mm / 1.50mm` -> `[1.0, 0.0]` or `5.0mm / 1.7mm` -> `[3.3, 1.6, 0.0]`),
///   steps down by `sd` so intentional rough+finish depth splits stay intact.
fn compute_face_mill_z_levels(z_top: f64, z_bot: f64, step_down: f64, force_equal: bool) -> Vec<f64> {
    let total = z_top - z_bot;
    if total <= 1e-6 {
        return Vec::new();
    }
    let sd = step_down.max(0.05);
    let n_floor = ((total + 1e-6) / sd).floor() as usize;
    let rem = (total - (n_floor as f64) * sd).max(0.0);
    let has_tiny_sliver = n_floor >= 1 && rem > 1e-4 && rem <= sd * 0.18;
    if force_equal || has_tiny_sliver {
        let n = ((total - 1e-6) / sd).ceil().max(1.0) as usize;
        let eq = total / (n as f64);
        return (1..=n)
            .map(|k| {
                if k == n {
                    z_bot
                } else {
                    ((z_top - eq * (k as f64)) * 10000.0).round() / 10000.0
                }
            })
            .collect();
    }
    let mut levels = Vec::new();
    let mut z_cur = z_top;
    while z_cur > z_bot + 1e-6 {
        let z_next = (z_cur - sd).max(z_bot);
        levels.push(z_next);
        z_cur = z_next;
    }
    levels
}

/// Compute Z-step target depths from `z_top` down to `z_bot` (Issue #46 Item #1).
/// Automatically absorbs tiny final slivers (`remainder <= 18%` of `step_down` when `n_full >= 2`,
/// e.g. `25.0mm` with `step_down: 8.0mm` -> `3 × 8.333mm` instead of wasting a full pass on a 1mm sliver).
fn compute_balanced_z_levels(z_top: f64, z_bot: f64, step_down: f64, force_equal: bool) -> Vec<f64> {
    let total = z_top - z_bot;
    if total <= 1e-6 {
        return Vec::new();
    }
    let sd = step_down.max(0.05);
    if force_equal {
        let n = ((total - 1e-6) / sd).ceil().max(1.0) as usize;
        let eq = total / (n as f64);
        return (1..=n)
            .map(|k| {
                if k == n {
                    z_bot
                } else {
                    ((z_top - eq * (k as f64)) * 1000.0).round() / 1000.0
                }
            })
            .collect();
    }
    let n_floor = (total / sd).floor() as usize;
    let rem = total - (n_floor as f64) * sd;
    if n_floor >= 2 && rem > 1e-4 && rem <= sd * 0.18 {
        let eq = total / (n_floor as f64);
        return (1..=n_floor)
            .map(|k| {
                if k == n_floor {
                    z_bot
                } else {
                    ((z_top - eq * (k as f64)) * 1000.0).round() / 1000.0
                }
            })
            .collect();
    }
    let mut levels = Vec::new();
    let mut z_cur = z_top;
    while z_cur > z_bot + 1e-6 {
        let z_next = (z_cur - sd).max(z_bot);
        levels.push(z_next);
        z_cur = z_next;
    }
    levels
}

#[allow(clippy::too_many_arguments)]
fn outer_stock_rough_passes(
    cont: &EvaluatedContour,
    sx: f64,
    sy: f64,
    is_cyl_stock: bool,
    visual_margin_mm: f64,
    tr: f64,
    leave_w: f64,
    prev_cleared_lw: Option<f64>,
    op_step_over_mm: Option<f64>,
    transform: &Transform2D,
    cut_dir: &str,
    material: &str,
    tool: &HashMap<String, EvalVal>,
) -> Vec<ContourPath2D> {
    let tdia = tr * 2.0;
    let mech = crate::turning_geom::material_mechanics(material);
    let mat_lower = mech.name.to_ascii_lowercase();
    let default_ae_frac = if mat_lower.contains("stainless") || mat_lower.contains("titanium") {
        0.25
    } else if mat_lower.contains("steel") || mat_lower.contains("iron") {
        0.35
    } else {
        0.45
    };
    let tool_ae_frac = tool
        .get("max_step_over")
        .and_then(EvalVal::as_qty)
        .map(|q| {
            if q.dimension == Dimension::Percent {
                (q.value / 100.0).clamp(0.10, 0.80)
            } else {
                (q.value / tdia.max(0.5)).clamp(0.10, 0.80)
            }
        });
    let max_ae = if let Some(ae) = op_step_over_mm {
        ae.max(0.25)
    } else {
        (tdia * tool_ae_frac.map_or(default_ae_frac, |tf| tf.min(default_ae_frac))).max(0.5)
    };
    let final_off = tr + leave_w;

    // Case 1: A prior `profile_outside` already cleared this contour down to `prev_lw` at this
    // (or deeper) Z. Never jump back outside `prev_lw` — only emit intermediate radial step-ins
    // strictly between `prev_lw` and `leave_w` if the gap exceeds `max_ae`.
    if let Some(prev_lw) = prev_cleared_lw {
        let rem_over = (prev_lw - leave_w).max(0.0);
        if rem_over <= max_ae * 1.10 {
            return Vec::new();
        }
        let mut offs = Vec::new();
        let mut off = final_off + max_ae;
        let max_off = tr + prev_lw - 1e-3;
        while off < max_off && offs.len() < 200 {
            offs.push(off);
            off += max_ae;
        }
        offs.reverse();
        let mut out = Vec::new();
        for off in offs {
            out.extend(contour_paths(cont, off, transform, false, cut_dir));
        }
        return out;
    }

    // Case 2: First `profile_outside` at this depth — step inward from the raw stock perimeter
    // (expanded by `visual_margin_mm` per side when `pickup: rough_visual` is active so an unexpected
    // billet offset never takes a double-heavy first cut).
    let eff_sx = sx + 2.0 * visual_margin_mm.max(0.0);
    let eff_sy = sy + 2.0 * visual_margin_mm.max(0.0);
    let hx_raw = eff_sx * 0.5;
    let hy_raw = eff_sy * 0.5;
    let axis_aligned = transform.b.abs() < 1e-6 && transform.c.abs() < 1e-6;
    for it in &cont.items {
        if it.kind == "rect" && axis_aligned {
            let (cx, cy) = tuple_xy(it.fields.get("center")).unwrap_or((0.0, 0.0));
            let (w, h) = tuple_xy(it.fields.get("size")).unwrap_or((40.0, 40.0));
            let (wcx, wcy) = transform.apply_xy(cx, cy);
            let w_world = w * transform.a.abs();
            let h_world = h * transform.d.abs();
            // Only add stock-clearing passes if contour is an outer part profile (not a small internal boss)
            if w_world < sx * 0.5 && h_world < sy * 0.5 {
                return Vec::new();
            }
            let cr = q_or(it.fields.get("corner_rad"), 0.0).max(0.0);
            let over_x_pos = (hx_raw - (wcx + w_world * 0.5)).max(0.0);
            let over_x_neg = (hx_raw + (wcx - w_world * 0.5)).max(0.0);
            let over_y_pos = (hy_raw - (wcy + h_world * 0.5)).max(0.0);
            let over_y_neg = (hy_raw + (wcy - h_world * 0.5)).max(0.0);
            let wall_over_x = over_x_pos.max(over_x_neg);
            let wall_over_y = over_y_pos.max(over_y_neg);
            let over_x = (wall_over_x - leave_w).max(0.0);
            let over_y = (wall_over_y - leave_w).max(0.0);
            let corner_over = if cr > 0.0 {
                let hx_in = (w_world * 0.5 - cr).max(0.0);
                let hy_in = (h_world * 0.5 - cr).max(0.0);
                let corner_checks = [
                    ((hx_raw - (wcx + hx_in)).max(0.0), (hy_raw - (wcy + hy_in)).max(0.0)),
                    ((hx_raw - (wcx + hx_in)).max(0.0), ((wcy - hy_in) + hy_raw).max(0.0)),
                    (((wcx - hx_in) + hx_raw).max(0.0), ((wcy - hy_in) + hy_raw).max(0.0)),
                    (((wcx - hx_in) + hx_raw).max(0.0), (hy_raw - (wcy + hy_in)).max(0.0)),
                ];
                corner_checks
                    .into_iter()
                    .map(|(dx_c, dy_c)| (dx_c.hypot(dy_c) - (cr + leave_w)).max(0.0))
                    .fold(0.0f64, f64::max)
            } else {
                0.0
            };
            let max_over = over_x.max(over_y).max(corner_over);
            if max_over <= max_ae * 1.10 && visual_margin_mm <= 0.0 {
                return Vec::new();
            }
            let mut offs = Vec::new();
            let mut off = final_off + max_ae;
            while off < final_off + max_over && offs.len() < 200 {
                offs.push(off);
                off += max_ae;
            }
            if visual_margin_mm > 0.0 {
                // Guarantee the outermost roughing approach starts at least `visual_margin_mm`
                // outside the nominal raw stock perimeter (cutting edge outside nominal + margin).
                let visual_outer_off = tr + wall_over_x.max(wall_over_y);
                if offs.last().copied().unwrap_or(final_off) < visual_outer_off - 0.05 && offs.len() < 200 {
                    offs.push(visual_outer_off);
                }
            }
            offs.reverse();

            let mut out = Vec::new();
            // Group corner-only peeling arcs by corner (NE, SE, SW, NW) so all radial corner
            // passes finish consecutively at one corner instead of rapiding 650mm across the
            // plate between every 5mm corner arc.
            let mut corner_groups: [Vec<ContourPath2D>; 4] = Default::default();
            let mut full_rings: Vec<ContourPath2D> = Vec::new();
            for off in offs {
                let extra_lw = off - tr;
                // When ALL FOUR asymmetric straight walls of this offset ring sit strictly outside
                // the raw stock block (only raw corner triangles protrude), emit short corner-only
                // peeling arcs instead of full-perimeter empty-air laps!
                let straight_walls_in_air = cr > 0.5
                    && visual_margin_mm <= 0.0
                    && wcx.abs() < 1e-3
                    && wcy.abs() < 1e-3
                    && extra_lw >= over_x_pos - 0.05
                    && extra_lw >= over_x_neg - 0.05
                    && extra_lw >= over_y_pos - 0.05
                    && extra_lw >= over_y_neg - 0.05;
                if straight_walls_in_air {
                    let clips = rect_corner_clip_paths(
                        cx,
                        cy,
                        w,
                        h,
                        cr,
                        off,
                        tr,
                        eff_sx,
                        eff_sy,
                        transform,
                        cut_dir,
                    );
                    for (ci, path) in clips {
                        corner_groups[ci].push(path);
                    }
                } else {
                    full_rings.extend(contour_paths(cont, off, transform, false, cut_dir));
                }
            }
            for grp in corner_groups {
                out.extend(grp);
            }
            out.extend(full_rings);
            return out;
        } else if it.kind == "circle" {
            let (cx, cy) = tuple_xy(it.fields.get("center")).unwrap_or((0.0, 0.0));
            let dia = q_or(it.fields.get("dia"), 20.0);
            let (wcx, wcy) = transform.apply_xy(cx, cy);
            let scale = transform.a.hypot(transform.c);
            let r = (dia * 0.5 * scale).max(0.5);
            if 2.0 * r < sx * 0.5 && 2.0 * r < sy * 0.5 {
                return Vec::new();
            }
            let raw_over = if is_cyl_stock {
                (wcx.hypot(wcy) + hx_raw.max(hy_raw) - r).max(0.0)
            } else {
                let raw_corners = [
                    (hx_raw, hy_raw),
                    (hx_raw, -hy_raw),
                    (-hx_raw, -hy_raw),
                    (-hx_raw, hy_raw),
                ];
                let max_corner_dist = raw_corners
                    .into_iter()
                    .map(|(rx, ry)| (rx - wcx).hypot(ry - wcy))
                    .fold(0.0f64, f64::max);
                (max_corner_dist - r).max(0.0)
            };
            let max_over = (raw_over - leave_w).max(0.0);
            if max_over <= max_ae * 1.10 && visual_margin_mm <= 0.0 {
                return Vec::new();
            }
            let mut offs = Vec::new();
            let mut off = final_off + max_ae;
            while off < final_off + max_over && offs.len() < 200 {
                offs.push(off);
                off += max_ae;
            }
            if visual_margin_mm > 0.0 {
                let visual_outer_off = tr + raw_over;
                if offs.last().copied().unwrap_or(final_off) < visual_outer_off - 0.05 && offs.len() < 200 {
                    offs.push(visual_outer_off);
                }
            }
            offs.reverse();
            let mut out = Vec::new();
            for off in offs {
                out.extend(contour_paths(cont, off, transform, false, cut_dir));
            }
            return out;
        }
    }

    // Polygon, bulged contour, or rotated rectangle outer roughing:
    // Compute exact exterior overhang of the raw stock box `[-hx_raw..+hx_raw] x [-hy_raw..+hy_raw]`
    // outside the transformed contour polygon so concave/L-bracket/chamfered outer profiles step
    // radially inward cleanly down to `leave_w` instead of cutting only a single tool-width moat.
    if let Some(poly) = crate::geom2d::contour_to_polygon(cont) {
        let poly_world: Vec<(f64, f64)> = poly
            .into_iter()
            .map(|(x, y)| transform.apply_xy(x, y))
            .collect();
        if let Some((x0, x1, y0, y1)) = crate::geom2d::polygon_bounds(&poly_world) {
            let w = x1 - x0;
            let h = y1 - y0;
            // Only emit automatic full-billet radial roughing passes when the polygon actually
            // represents an outer part perimeter spanning the stock footprint (not a smaller
            // interior boss, sub-feature, or isolated profile sitting well inside oversized stock).
            // Under `pickup: rough_visual` (`visual_margin_mm > 0`), preserve the wider 50%-axis
            // safety envelope so shifted rough billets are always peeled from outside.
            let stock_area = (sx * sy).max(1.0);
            let is_outer_footprint = if visual_margin_mm > 0.0 {
                w >= sx * 0.5 || h >= sy * 0.5
            } else {
                (w >= sx * 0.65 && h >= sy * 0.65) || (w * h >= stock_area * 0.50)
            };
            if is_outer_footprint {
                let raw_over = raw_stock_max_dist_outside_polygon(
                    &poly_world,
                    hx_raw,
                    hy_raw,
                    is_cyl_stock,
                );
                let max_over = (raw_over - leave_w).max(0.0);
                if max_over <= max_ae * 1.10 && visual_margin_mm <= 0.0 {
                    return Vec::new();
                }
                let mut offs = Vec::new();
                let mut off = final_off + max_ae;
                while off < final_off + max_over && offs.len() < 200 {
                    offs.push(off);
                    off += max_ae;
                }
                if visual_margin_mm > 0.0 {
                    let visual_outer_off = tr + raw_over;
                    if offs.last().copied().unwrap_or(final_off) < visual_outer_off - 0.05
                        && offs.len() < 200
                    {
                        offs.push(visual_outer_off);
                    }
                }
                offs.reverse();
                let mut out = Vec::new();
                for off in offs {
                    out.extend(contour_paths(cont, off, transform, false, cut_dir));
                }
                return out;
            }
        }
    }
    Vec::new()
}

/// Compute the maximum Euclidean distance from any point in the raw stock box
/// `[-hx_raw..+hx_raw] x [-hy_raw..+hy_raw]` (or cylindrical stock disk if `is_cyl_stock`)
/// lying outside closed polygon `poly` to the nearest boundary edge of `poly`.
fn raw_stock_max_dist_outside_polygon(
    poly: &[(f64, f64)],
    hx_raw: f64,
    hy_raw: f64,
    is_cyl_stock: bool,
) -> f64 {
    if poly.len() < 3 {
        return 0.0;
    }
    let cyl_r = hx_raw.max(hy_raw);
    let dist_to_poly_boundary = |px: f64, py: f64| -> f64 {
        let mut best_sq = f64::INFINITY;
        let n = poly.len();
        for i in 0..n {
            let (ax, ay) = poly[i];
            let (bx, by) = poly[(i + 1) % n];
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

    let mut max_d = 0.0f64;
    let steps = 12usize;
    for iy in 0..=steps {
        let fy = (iy as f64) / (steps as f64);
        let py = -hy_raw + 2.0 * hy_raw * fy;
        for ix in 0..=steps {
            let fx = (ix as f64) / (steps as f64);
            let px = -hx_raw + 2.0 * hx_raw * fx;
            if is_cyl_stock && px.hypot(py) > cyl_r + 1e-6 {
                continue;
            }
            if !point_inside_polygon((px, py), poly) {
                let d = dist_to_poly_boundary(px, py);
                if d > max_d {
                    max_d = d;
                }
            }
        }
    }
    max_d
}

/// Build a clipped-stock `outer_profile` CAD contour JSON for partial-side
/// `profile_outside { sides: ... }`, trimming ONLY the specified machined side(s)
/// (`mask = [front, left, rear, right]`) while preserving full raw stock extent on unmachined sides.
fn partial_side_outer_cad_json(
    cont: &EvaluatedContour,
    op: &ExpandedOp,
    tr: &Transform2D,
    mask: [bool; 4],
    sx: f64,
    sy: f64,
    cut_dir: &str,
) -> Option<serde_json::Value> {
    let poly = contour_polyline(cont, 0.0, tr, false, cut_dir);
    if poly.is_empty() {
        return None;
    }
    let mut c_x0 = f64::INFINITY;
    let mut c_x1 = f64::NEG_INFINITY;
    let mut c_y0 = f64::INFINITY;
    let mut c_y1 = f64::NEG_INFINITY;
    for &(px, py) in &poly {
        c_x0 = c_x0.min(px);
        c_x1 = c_x1.max(px);
        c_y0 = c_y0.min(py);
        c_y1 = c_y1.max(py);
    }
    let stock_x0 = -sx * 0.5;
    let stock_x1 = sx * 0.5;
    let stock_y0 = -sy * 0.5;
    let stock_y1 = sy * 0.5;

    let x_lo = if mask[1] {
        c_x0.clamp(stock_x0, stock_x1 - 0.5)
    } else {
        stock_x0
    };
    let x_hi = if mask[3] {
        c_x1.clamp(x_lo + 0.5, stock_x1)
    } else {
        stock_x1
    };
    let y_lo = if mask[0] {
        c_y0.clamp(stock_y0, stock_y1 - 0.5)
    } else {
        stock_y0
    };
    let y_hi = if mask[2] {
        c_y1.clamp(y_lo + 0.5, stock_y1)
    } else {
        stock_y1
    };
    let w = (x_hi - x_lo).max(0.5);
    let h = (y_hi - y_lo).max(0.5);

    let cr_raw = cont
        .items
        .iter()
        .find_map(|it| {
            if it.kind == "rect" {
                Some(
                    q_opt(op.fields.get("corner_rad"))
                        .unwrap_or_else(|| q_or(it.fields.get("corner_rad"), 0.0)),
                )
            } else {
                None
            }
        })
        .unwrap_or(0.0)
        .max(0.0)
        .min((w * 0.5).min(h * 0.5));

    // Only round corners where BOTH adjacent walls are machined.
    let r_sw = if cr_raw > 0.01 && mask[0] && mask[1] { cr_raw } else { 0.0 };
    let r_se = if cr_raw > 0.01 && mask[0] && mask[3] { cr_raw } else { 0.0 };
    let r_ne = if cr_raw > 0.01 && mask[2] && mask[3] { cr_raw } else { 0.0 };
    let r_nw = if cr_raw > 0.01 && mask[2] && mask[1] { cr_raw } else { 0.0 };

    if r_sw <= 0.01 && r_se <= 0.01 && r_ne <= 0.01 && r_nw <= 0.01 {
        return Some(json!({
            "shape": "rect",
            "cx": r2(0.5 * (x_lo + x_hi)),
            "cy": r2(0.5 * (y_lo + y_hi)),
            "w": r2(w),
            "h": r2(h),
            "corner_rad": 0.0,
        }));
    }

    // Build CCW clipped-stock polygon with arcs only on machined corners.
    let mut pts: Vec<[f64; 2]> = Vec::new();
    let push_corner = |pts: &mut Vec<[f64; 2]>, x: f64, y: f64, r: f64, cx: f64, cy: f64, a0: f64, a1: f64| {
        if r > 0.01 {
            for s in 0..=CORNER_ARC_SEGS {
                let a = a0 + (a1 - a0) * (s as f64) / (CORNER_ARC_SEGS as f64);
                pts.push([r2(cx + r * a.cos()), r2(cy + r * a.sin())]);
            }
        } else {
            pts.push([r2(x), r2(y)]);
        }
    };
    push_corner(&mut pts, x_hi, y_lo, r_se, x_hi - r_se, y_lo + r_se, -PI * 0.5, 0.0);
    push_corner(&mut pts, x_hi, y_hi, r_ne, x_hi - r_ne, y_hi - r_ne, 0.0, PI * 0.5);
    push_corner(&mut pts, x_lo, y_hi, r_nw, x_lo + r_nw, y_hi - r_nw, PI * 0.5, PI);
    push_corner(&mut pts, x_lo, y_lo, r_sw, x_lo + r_sw, y_lo + r_sw, PI, 1.5 * PI);
    Some(json!({ "shape": "polygon", "pts": pts }))
}

/// Resolve the setup-local Z coordinate of the raw billet's up-face (`setup_raw_z_top`) for the
/// compiler's unified 3D IPW `SetupFrame3D`, matching `datum_frame.rs` (`CanonicalMachinedPlanes`)
/// and `simulate.rs` (`vol_frame`) across all prior `face_mill` + `profile_outside` ops,
/// `stage_z`, `op.z_top`, and `z_zero: stock_top` vs `finished_top_face`.
fn resolve_setup_raw_z_top(
    prog: &ExpandedProgram,
    setup: &crate::expander::ExpandedSetup,
    cur_rot: crate::motion::Mat3i,
    setup_orientations: &[crate::motion::ResolvedSetupOrientation],
) -> f64 {
    let rot_axes = |rot: crate::motion::Mat3i| -> ([usize; 3], [i8; 3]) {
        let mut ax = [0usize; 3];
        let mut sgn = [1i8; 3];
        for k in 0..3 {
            for r in 0..3 {
                if rot[r][k] != 0 {
                    ax[k] = r;
                    sgn[k] = rot[r][k];
                    break;
                }
            }
        }
        (ax, sgn)
    };

    // 1. Current setup entering Z top (honoring `_ms_max_initial_stock_z`, `face_mill.from_z`,
    //    non-skipped `stage_z`, and fallback `op.z_top`).
    let mut face_top: Option<f64> =
        q_opt(setup.workholding.get("_ms_max_initial_stock_z")).filter(|&z| z > 0.0);
    let mut op_z_top: Option<f64> = None;
    for st in &setup.steps {
        for op in &st.ops {
            if op.kind == "face_mill" {
                if let Some(fz) = q_opt(op.fields.get("from_z")) {
                    face_top = Some(face_top.map_or(fz, |p| p.max(fz)));
                }
                if let Some(EvalVal::List(items)) = op.fields.get("stage_z") {
                    for it in items {
                        if let EvalVal::Call { kwargs, .. } = it {
                            if !kwargs.get("skip").and_then(EvalVal::as_bool).unwrap_or(false) {
                                if let Some(fz) = q_opt(kwargs.get("from_z")) {
                                    face_top = Some(face_top.map_or(fz, |p| p.max(fz)));
                                }
                            }
                        }
                    }
                }
            }
            if let Some(zt) = q_opt(op.fields.get("z_top")) {
                op_z_top = Some(op_z_top.map_or(zt, |p| p.max(zt)));
            }
        }
    }
    let setup_z_top = face_top.or(op_z_top).unwrap_or(0.0).max(0.0);

    // 2. Build canonical Op-1 raw bounds `(raw_min, raw_max)`.
    let (raw_min, raw_max) = if let Some(EvalVal::Tuple(t)) = prog.stock.get("size") {
        if t.len() >= 2 {
            let sx = q_opt(t.first()).unwrap_or(100.0).abs().max(1.0);
            let sy = q_opt(t.get(1)).unwrap_or(100.0).abs().max(1.0);
            let sz = q_opt(t.get(2)).unwrap_or(20.0).abs().max(1.0);
            ([-sx * 0.5, -sy * 0.5, -sz * 0.5], [sx * 0.5, sy * 0.5, sz * 0.5])
        } else {
            return setup_z_top;
        }
    } else if let Some(poly_raw) = prog.stock.get("points").or_else(|| prog.stock.get("vertices")) {
        let verts = crate::geom2d::parse_eval_vertices(Some(poly_raw), prog.stock.get("bulges"));
        let pts = crate::geom2d::tessellate_loop(&verts, crate::geom2d::DEFAULT_ARC_SEGS);
        let Some((x0, x1, y0, y1)) = polygon_bounds(&pts) else {
            return setup_z_top;
        };
        let sz = q_opt(
            prog.stock
                .get("thickness")
                .or_else(|| prog.stock.get("height")),
        )
        .unwrap_or(25.0)
        .abs()
        .max(1.0);
        ([x0, y0, -sz * 0.5], [x1, y1, sz * 0.5])
    } else {
        return setup_z_top;
    };

    let mut cur_min = raw_min;
    let mut cur_max = raw_max;
    let mut min_machined = [false; 3];
    let mut max_machined = [false; 3];
    let mut min_face_milled = [false; 3];
    let mut max_face_milled = [false; 3];

    // 3. Apply all prior setups (`prev.index < setup.index`) in index order, mirroring
    //    `datum_frame::CanonicalMachinedPlanes::apply_prior_setup`.
    let mut prior_setups: Vec<&crate::expander::ExpandedSetup> = prog
        .setups
        .iter()
        .filter(|s| s.index < setup.index)
        .collect();
    prior_setups.sort_by_key(|s| s.index);

    for prev_setup in prior_setups {
        let prev_rot = setup_orientations
            .iter()
            .find(|o| o.setup_index == prev_setup.index)
            .map(|o| o.rot)
            .unwrap_or_else(|| crate::motion::default_rotation_for_axis(&prev_setup.orientation));
        let (ax, sgn) = rot_axes(prev_rot);

        let proj_xy = |mn: [f64; 3], mx: [f64; 3]| -> [f64; 4] {
            let p = |k: usize| -> (f64, f64) {
                let a = ax[k];
                if sgn[k] > 0 {
                    (mn[a], mx[a])
                } else {
                    (-mx[a], -mn[a])
                }
            };
            let (x0, x1) = p(0);
            let (y0, y1) = p(1);
            [x0, x1, y0, y1]
        };
        let raw_xy = proj_xy(raw_min, raw_max);
        let cur_xy = proj_xy(cur_min, cur_max);

        // Collect island contour names in `prev_setup`
        let mut prev_islands: std::collections::HashSet<String> = std::collections::HashSet::new();
        for st in &prev_setup.steps {
            for op in &st.ops {
                if matches!(op.kind.as_str(), "pocket" | "rest_pocket") {
                    if let Some(EvalVal::List(isls)) = op.fields.get("islands") {
                        for it in isls {
                            if let Some(s) = it.as_str() {
                                prev_islands.insert(s.to_string());
                            }
                        }
                    }
                }
            }
        }

        // Scan `profile_outside` ops in `prev_setup`
        let mut by_contour: HashMap<String, (f64, [Option<(f64, f64)>; 4])> = HashMap::new();
        for st in &prev_setup.steps {
            for op in &st.ops {
                if op.kind != "profile_outside" {
                    continue;
                }
                let Some(cname) = op.fields.get("contour").and_then(EvalVal::as_str) else {
                    continue;
                };
                if prev_islands.contains(cname) {
                    continue;
                }
                let Some(cont) = prog.contours.get(cname) else {
                    continue;
                };
                let Some(poly) = contour_to_polygon(cont) else {
                    continue;
                };
                let pts: Vec<(f64, f64)> = poly
                    .into_iter()
                    .map(|(x, y)| op.transform.apply_xy(x, y))
                    .collect();
                let Some((x0, x1, y0, y1)) = polygon_bounds(&pts) else {
                    continue;
                };
                let area = (x1 - x0).max(0.0) * (y1 - y0).max(0.0);
                if area <= 1e-6 {
                    continue;
                }
                let leave_w = q_opt(op.fields.get("leave_wall")).unwrap_or(0.0).max(0.0);
                let (cut_l, cut_r, cut_f, cut_b) = match op.fields.get("sides") {
                    None => (true, true, true, true),
                    Some(v) if v.as_str().is_some() => match v.as_str().unwrap().trim().to_ascii_lowercase().as_str() {
                        "x_ends" => (true, true, false, false),
                        "left" => (true, false, false, false),
                        "right" => (false, true, false, false),
                        "y_ends" => (false, false, true, true),
                        "front" => (false, false, true, false),
                        "rear" => (false, false, false, true),
                        _ => (true, true, true, true),
                    },
                    Some(EvalVal::List(items)) => {
                        let mut m = [false; 4]; // [l, r, f, b]
                        for it in items {
                            if let Some(s) = it.as_str() {
                                match s.trim().to_ascii_lowercase().as_str() {
                                    "all" => m = [true; 4],
                                    "x_ends" => { m[0] = true; m[1] = true; }
                                    "y_ends" => { m[2] = true; m[3] = true; }
                                    "left" => m[0] = true,
                                    "right" => m[1] = true,
                                    "front" => m[2] = true,
                                    "rear" => m[3] = true,
                                    _ => {}
                                }
                            }
                        }
                        if m.iter().all(|&b| !b) {
                            (true, true, true, true)
                        } else {
                            (m[0], m[1], m[2], m[3])
                        }
                    }
                    Some(_) => (true, true, true, true),
                };
                let entry = by_contour
                    .entry(cname.to_string())
                    .or_insert((area, [None; 4]));
                if area > entry.0 {
                    entry.0 = area;
                }
                let side_updates = [
                    (cut_l, 0usize, x0 - leave_w),
                    (cut_r, 1usize, x1 + leave_w),
                    (cut_f, 2usize, y0 - leave_w),
                    (cut_b, 3usize, y1 + leave_w),
                ];
                for (enabled, idx, coord) in side_updates {
                    if !enabled {
                        continue;
                    }
                    let replace = match entry.1[idx] {
                        None => true,
                        Some((prev_lw, _)) => leave_w < prev_lw - 1e-9,
                    };
                    if replace {
                        entry.1[idx] = Some((leave_w, coord));
                    }
                }
            }
        }
        let best_profile_sides: Option<[Option<(f64, f64)>; 4]> = by_contour
            .into_values()
            .max_by(|a, b| a.0.total_cmp(&b.0))
            .map(|(_, sides)| sides);

        let mut eff_face_xy = cur_xy;
        if let Some(sides) = best_profile_sides {
            if let Some((_, lx)) = sides[0] { eff_face_xy[0] = eff_face_xy[0].max(lx); }
            if let Some((_, rx)) = sides[1] { eff_face_xy[1] = eff_face_xy[1].min(rx); }
            if let Some((_, fy)) = sides[2] { eff_face_xy[2] = eff_face_xy[2].max(fy); }
            if let Some((_, ry)) = sides[3] { eff_face_xy[3] = eff_face_xy[3].min(ry); }
        }

        // Scan full-face `face_mill` ops in `prev_setup`
        let mut fm_max_from_z: Option<f64> =
            q_opt(prev_setup.workholding.get("_ms_max_initial_stock_z")).filter(|&z| z > 0.0);
        let mut fm_min_to_z: Option<f64> = None;
        let mut has_full_face_mill = false;
        for st in &prev_setup.steps {
            for op in &st.ops {
                if op.kind != "face_mill" {
                    continue;
                }
                if op.fields.contains_key("boundary") || op.fields.contains_key("contour") {
                    let Some((bx0, bx1, by0, by1)) =
                        crate::workholding_stages::face_mill_boundary_bounds(prog, op, "climb")
                    else {
                        continue;
                    };
                    let covers_full = bx0 <= eff_face_xy[0] + 0.5
                        && bx1 >= eff_face_xy[1] - 0.5
                        && by0 <= eff_face_xy[2] + 0.5
                        && by1 >= eff_face_xy[3] - 0.5;
                    if !covers_full {
                        continue;
                    }
                }
                let op_fz = q_opt(op.fields.get("from_z")).unwrap_or(0.0);
                let op_tz = q_opt(op.fields.get("to_z")).unwrap_or(0.0);
                if let Some(EvalVal::List(stage_items)) = op.fields.get("stage_z") {
                    for it in stage_items {
                        if let EvalVal::Call { kwargs, .. } = it {
                            if kwargs.get("skip").and_then(EvalVal::as_bool).unwrap_or(false) {
                                if let Some(az) = q_opt(kwargs.get("already_at_z")) {
                                    fm_min_to_z = Some(fm_min_to_z.map_or(az, |m| m.min(az)));
                                    has_full_face_mill = true;
                                }
                            } else {
                                let sfz = q_opt(kwargs.get("from_z")).unwrap_or(op_fz);
                                let stz = q_opt(kwargs.get("to_z")).unwrap_or(op_tz);
                                if sfz >= stz - 1e-6 {
                                    fm_max_from_z = Some(fm_max_from_z.map_or(sfz, |m| m.max(sfz)));
                                    fm_min_to_z = Some(fm_min_to_z.map_or(stz, |m| m.min(stz)));
                                    has_full_face_mill = true;
                                }
                            }
                        }
                    }
                } else if op_fz >= op_tz - 1e-6 {
                    fm_max_from_z = Some(fm_max_from_z.map_or(op_fz, |m| m.max(op_fz)));
                    fm_min_to_z = Some(fm_min_to_z.map_or(op_tz, |m| m.min(op_tz)));
                    has_full_face_mill = true;
                }
            }
        }

        if has_full_face_mill {
            if let Some(tz) = fm_min_to_z {
                let initial_top_z = fm_max_from_z.unwrap_or(0.0).max(0.0);
                let removed = (initial_top_z - tz).max(0.0);
                let up_axis = ax[2];
                if sgn[2] > 0 {
                    let base = if max_face_milled[up_axis] {
                        cur_max[up_axis]
                    } else {
                        raw_max[up_axis]
                    };
                    cur_max[up_axis] = (base - removed).min(cur_max[up_axis]).max(cur_min[up_axis]);
                    max_machined[up_axis] = true;
                    max_face_milled[up_axis] = true;
                } else {
                    let base = if min_face_milled[up_axis] {
                        cur_min[up_axis]
                    } else {
                        raw_min[up_axis]
                    };
                    cur_min[up_axis] = (base + removed).max(cur_min[up_axis]).min(cur_max[up_axis]);
                    min_machined[up_axis] = true;
                    min_face_milled[up_axis] = true;
                }
            }
        }

        // Project `prev_setup`'s outer `profile_outside` walls into canonical planes
        if let Some(sides) = best_profile_sides {
            if let Some((_, lx)) = sides[0] {
                if lx >= raw_xy[0] - 0.5 && lx < raw_xy[1] {
                    let a = ax[0];
                    if sgn[0] > 0 {
                        cur_min[a] = cur_min[a].max(lx).min(cur_max[a]);
                        min_machined[a] = true;
                    } else {
                        cur_max[a] = cur_max[a].min(-lx).max(cur_min[a]);
                        max_machined[a] = true;
                    }
                }
            }
            if let Some((_, rx)) = sides[1] {
                if rx <= raw_xy[1] + 0.5 && rx > raw_xy[0] {
                    let a = ax[0];
                    if sgn[0] > 0 {
                        cur_max[a] = cur_max[a].min(rx).max(cur_min[a]);
                        max_machined[a] = true;
                    } else {
                        cur_min[a] = cur_min[a].max(-rx).min(cur_max[a]);
                        min_machined[a] = true;
                    }
                }
            }
            if let Some((_, fy)) = sides[2] {
                if fy >= raw_xy[2] - 0.5 && fy < raw_xy[3] {
                    let a = ax[1];
                    if sgn[1] > 0 {
                        cur_min[a] = cur_min[a].max(fy).min(cur_max[a]);
                        min_machined[a] = true;
                    } else {
                        cur_max[a] = cur_max[a].min(-fy).max(cur_min[a]);
                        max_machined[a] = true;
                    }
                }
            }
            if let Some((_, ry)) = sides[3] {
                if ry <= raw_xy[3] + 0.5 && ry > raw_xy[2] {
                    let a = ax[1];
                    if sgn[1] > 0 {
                        cur_max[a] = cur_max[a].min(ry).max(cur_min[a]);
                        max_machined[a] = true;
                    } else {
                        cur_min[a] = cur_min[a].max(-ry).min(cur_max[a]);
                        min_machined[a] = true;
                    }
                }
            }
        }
    }

    // 4. Project canonical planes onto current setup's local `+Z` axis.
    let (cur_ax, cur_sgn) = rot_axes(cur_rot);
    let up_axis = cur_ax[2];
    let (prior_up_removed, prior_up_machined, prior_up_face_milled) = if cur_sgn[2] > 0 {
        (
            (raw_max[up_axis] - cur_max[up_axis]).max(0.0),
            max_machined[up_axis],
            max_face_milled[up_axis],
        )
    } else {
        (
            (cur_min[up_axis] - raw_min[up_axis]).max(0.0),
            min_machined[up_axis],
            min_face_milled[up_axis],
        )
    };

    let z_zero_raw = setup
        .datum
        .get("z_zero")
        .or_else(|| setup.datum.get("z0"))
        .and_then(EvalVal::as_str)
        .unwrap_or("")
        .trim()
        .to_ascii_lowercase();
    let is_stock_top_z0 = matches!(
        z_zero_raw.as_str(),
        "stock_top" | "top_of_stock" | "raw_top" | "raw_stock_top"
    );

    if prior_up_face_milled {
        if is_stock_top_z0
            && face_top
                .or(op_z_top)
                .is_some_and(|zt| zt <= -prior_up_removed + 0.05)
        {
            0.0
        } else {
            setup_z_top + prior_up_removed
        }
    } else if prior_up_machined && !is_stock_top_z0 {
        setup_z_top.max(prior_up_removed)
    } else {
        setup_z_top
    }
}

/// Emit short open circular corner-clipping arcs for a rounded-rectangle outer roughing offset
/// whose straight walls lie completely outside the raw stock block `[-sx/2, +sx/2] x [-sy/2, +sy/2]`.
/// Each corner arc starts and ends strictly in open air (`>= 1.5mm` outside the raw stock edge)
/// and cuts only the protruding raw corner triangle.
#[allow(clippy::too_many_arguments)]
fn rect_corner_clip_paths(
    cx: f64,
    cy: f64,
    w: f64,
    h: f64,
    cr: f64,
    off: f64,
    tr: f64,
    sx: f64,
    sy: f64,
    transform: &Transform2D,
    cut_dir: &str,
) -> Vec<(usize, ContourPath2D)> {
    let r_path = cr + off;
    if r_path <= 0.5 {
        return Vec::new();
    }
    let hx_in = w * 0.5 - cr;
    let hy_in = h * 0.5 - cr;
    let stock_hx = sx * 0.5;
    let stock_hy = sy * 0.5;
    let air_pad = 1.5;

    // For outside contour: climb is CW (decreasing angle in local CCW corner frame);
    // conventional is CCW (increasing angle). `place_path` flips on reflection.
    let want_ccw = (cut_dir == "conventional") ^ transform.is_reflected();

    // 4 corners in CW traversal order (NE, SE, SW, NW) matching standard outside climb order
    let corners = [
        (cx + hx_in, cy + hy_in, 0.0_f64, 0.5 * PI),
        (cx + hx_in, cy - hy_in, 1.5 * PI, 2.0 * PI),
        (cx - hx_in, cy - hy_in, PI, 1.5 * PI),
        (cx - hx_in, cy + hy_in, 0.5 * PI, PI),
    ];

    let dist_to_stock = |px: f64, py: f64| -> f64 {
        let dx = (px.abs() - stock_hx).max(0.0);
        let dy = (py.abs() - stock_hy).max(0.0);
        dx.hypot(dy)
    };

    let mut out = Vec::new();
    let samples = 180usize;
    for (ci, (acx, acy, a_lo, a_hi)) in corners.into_iter().enumerate() {
        // Check whether this corner arc has meaningful radial engagement (>= 0.30 mm) into stock
        let mut max_engage = 0.0f64;
        let mut first_in: Option<usize> = None;
        let mut last_in: Option<usize> = None;
        for s in 0..=samples {
            let a = a_lo + (a_hi - a_lo) * (s as f64) / (samples as f64);
            let px = acx + r_path * a.cos();
            let py = acy + r_path * a.sin();
            let d = dist_to_stock(px, py);
            let eng = (tr - d).max(0.0);
            if eng > max_engage {
                max_engage = eng;
            }
            if d <= tr + air_pad {
                if first_in.is_none() {
                    first_in = Some(s);
                }
                last_in = Some(s);
            }
        }
        if max_engage < 0.30 {
            continue;
        }
        let (Some(s0), Some(s1)) = (first_in, last_in) else {
            continue;
        };
        // Extend slightly in air past the stock engagement band (clamped within quadrant + 10 deg)
        let pad_ang = (2.0 / r_path).clamp(0.03, 0.25);
        let ang_lo = (a_lo + (a_hi - a_lo) * (s0 as f64) / (samples as f64) - pad_ang)
            .max(a_lo - 0.20);
        let ang_hi = (a_lo + (a_hi - a_lo) * (s1 as f64) / (samples as f64) + pad_ang)
            .min(a_hi + 0.20);
        if (ang_hi - ang_lo).abs() < 0.02 {
            continue;
        }
        let (a_start, a_end, ccw) = if want_ccw {
            (ang_lo, ang_hi, true)
        } else {
            (ang_hi, ang_lo, false)
        };
        let p_start = transform.apply_xy(acx + r_path * a_start.cos(), acy + r_path * a_start.sin());
        let p_end = transform.apply_xy(acx + r_path * a_end.cos(), acy + r_path * a_end.sin());
        let p_ctr = transform.apply_xy(acx, acy);
        out.push((
            ci,
            ContourPath2D {
                start: p_start,
                segs: vec![PathSeg2D::Arc {
                    to: p_end,
                    center: p_ctr,
                    ccw,
                }],
            },
        ));
    }
    out
}

fn contour_polyline(
    cont: &EvaluatedContour,
    offset: f64,
    transform: &Transform2D,
    inside: bool,
    cut_dir: &str,
) -> Vec<(f64, f64)> {
    let mut pts = Vec::new();
    for it in &cont.items {
        if it.kind == "rect" {
            let (cx, cy) = tuple_xy(it.fields.get("center")).unwrap_or((0.0, 0.0));
            let (w, h) = tuple_xy(it.fields.get("size")).unwrap_or((40.0, 40.0));
            let raw_hx = w / 2.0 + offset;
            let raw_hy = h / 2.0 + offset;
            if inside && (raw_hx <= 1e-4 || raw_hy <= 1e-4) {
                continue;
            }
            let hx = raw_hx.max(0.02);
            let hy = raw_hy.max(0.02);
            let cr_raw = q_or(it.fields.get("corner_rad"), 0.0);
            let cr = if cr_raw > 0.01 {
                (cr_raw + offset).clamp(0.0, hx.min(hy))
            } else {
                0.0
            };
            if cr > 0.02 {
                // Smooth CCW rounded-rectangle polyline (4 quarter-arcs)
                let corners = [
                    (cx + hx - cr, cy - hy + cr, -PI / 2.0, 0.0),
                    (cx + hx - cr, cy + hy - cr, 0.0, PI / 2.0),
                    (cx - hx + cr, cy + hy - cr, PI / 2.0, PI),
                    (cx - hx + cr, cy - hy + cr, PI, 1.5 * PI),
                ];
                pts = Vec::with_capacity(4 * (CORNER_ARC_SEGS + 1));
                for (acx, acy, a0, a1) in corners {
                    for s in 0..=CORNER_ARC_SEGS {
                        let a = a0 + (a1 - a0) * (s as f64) / (CORNER_ARC_SEGS as f64);
                        pts.push((acx + cr * a.cos(), acy + cr * a.sin()));
                    }
                }
            } else {
                pts = vec![
                    (cx - hx, cy - hy),
                    (cx + hx, cy - hy),
                    (cx + hx, cy + hy),
                    (cx - hx, cy + hy),
                ];
            }
        } else if it.kind == "circle" {
            let (cx, cy) = tuple_xy(it.fields.get("center")).unwrap_or((0.0, 0.0));
            let raw_rad = q_or(it.fields.get("dia"), 20.0) / 2.0 + offset;
            if inside && raw_rad <= 1e-4 {
                continue;
            }
            let rad = raw_rad.max(0.02);
            pts = (0..CIRCLE_SEGS)
                .map(|k| {
                    let a = 2.0 * PI * (k as f64) / (CIRCLE_SEGS as f64);
                    (cx + rad * a.cos(), cy + rad * a.sin())
                })
                .collect();
        } else if it.kind == "polygon" {
            let raw = if it.fields.contains_key("bulges") {
                contour_to_polygon(cont).unwrap_or_default()
            } else {
                extract_polygon_xy(it.fields.get("points"))
            };
            if raw.len() >= 3 {
                pts = offset_polygon_ccw(&raw, offset);
            }
        }
    }
    if pts.is_empty() {
        if let Some(raw) = contour_to_polygon(cont) {
            pts = offset_polygon(&raw, offset);
        }
    }
    if pts.is_empty() {
        return pts;
    }
    let mut tpts: Vec<(f64, f64)> = pts.into_iter().map(|(x, y)| transform.apply_xy(x, y)).collect();
    let area2: f64 = (0..tpts.len())
        .map(|i| {
            let j = (i + 1) % tpts.len();
            tpts[i].0 * tpts[j].1 - tpts[j].0 * tpts[i].1
        })
        .sum();
    let is_ccw = area2 > 0.0;
    let want_ccw = if cut_dir == "climb" { inside } else { !inside };
    if is_ccw != want_ccw {
        tpts.reverse();
    }
    tpts
}

fn resolve_mill3_rpm(op: &ExpandedOp, tool: &HashMap<String, EvalVal>) -> Option<f64> {
    let sp = op.fields.get("speed").and_then(EvalVal::as_qty)?;
    if sp.dimension == Dimension::SurfaceSpeed {
        let dia = q_opt(tool.get("dia"))
            .or_else(|| {
                tool.get("spec")
                    .and_then(EvalVal::as_str)
                    .and_then(parse_iso_metric)
                    .map(|(d, _)| d)
            })
            .unwrap_or(10.0)
            .max(0.5);
        Some(((1000.0 * sp.value) / (PI * dia)).round())
    } else {
        Some(sp.value)
    }
}

fn mill_feed(op: &ExpandedOp, tool: &HashMap<String, EvalVal>) -> f64 {
    if let Some(q) = op.fields.get("feed").and_then(EvalVal::as_qty) {
        if q.dimension == Dimension::FeedPerMin {
            return q.value;
        }
        if q.dimension == Dimension::FeedPerTooth {
            let flutes = q_or(tool.get("flutes"), 4.0);
            let rpm = resolve_mill3_rpm(op, tool).unwrap_or(4000.0);
            return (q.value * flutes * rpm * 10.0).round() / 10.0;
        }
    }
    600.0
}

fn stock_xyz(stock: &HashMap<String, EvalVal>) -> (f64, f64, f64) {
    if let Some(EvalVal::Tuple(t)) = stock.get("size") {
        if t.len() == 3 {
            return (
                t[0].as_qty().map(|q| q.value).unwrap_or(100.0),
                t[1].as_qty().map(|q| q.value).unwrap_or(100.0),
                t[2].as_qty().map(|q| q.value).unwrap_or(25.0),
            );
        }
    }
    if let Some(EvalVal::List(_)) = stock.get("points").or_else(|| stock.get("vertices")) {
        let verts = crate::geom2d::parse_eval_vertices(
            stock.get("points").or_else(|| stock.get("vertices")),
            stock.get("bulges"),
        );
        let poly = crate::geom2d::tessellate_loop(&verts, crate::geom2d::DEFAULT_ARC_SEGS);
        if let Some((x0, x1, y0, y1)) = polygon_bounds(&poly) {
            let sz = q_or(stock.get("thickness").or_else(|| stock.get("height")), 25.0);
            return ((x1 - x0).max(1.0), (y1 - y0).max(1.0), sz);
        }
    }
    (100.0, 100.0, 25.0)
}

pub(crate) fn tuple_xy(v: Option<&EvalVal>) -> Option<(f64, f64)> {
    if let Some(EvalVal::Tuple(t)) = v {
        if t.len() >= 2 {
            return Some((t[0].as_qty()?.value, t[1].as_qty()?.value));
        }
    }
    None
}

fn contour_center_xy(cont: &EvaluatedContour, tr: &Transform2D) -> Option<(f64, f64)> {
    for it in &cont.items {
        if it.kind == "rect" || it.kind == "circle" {
            let (cx, cy) = tuple_xy(it.fields.get("center")).unwrap_or((0.0, 0.0));
            return Some(tr.apply_xy(cx, cy));
        } else if it.kind == "polygon" {
            let raw = extract_polygon_xy(it.fields.get("points"));
            if !raw.is_empty() {
                let n = raw.len() as f64;
                let cx = raw.iter().map(|p| p.0).sum::<f64>() / n;
                let cy = raw.iter().map(|p| p.1).sum::<f64>() / n;
                return Some(tr.apply_xy(cx, cy));
            }
        }
    }
    None
}

fn contour_bounds_xy(cont: &EvaluatedContour, tr: &Transform2D) -> Option<(f64, f64, f64, f64)> {
    for it in &cont.items {
        if it.kind == "rect" {
            let (cx, cy) = tuple_xy(it.fields.get("center")).unwrap_or((0.0, 0.0));
            if let Some((w, h)) = tuple_xy(it.fields.get("size")) {
                let hw = w.abs() * 0.5;
                let hh = h.abs() * 0.5;
                let pts = [
                    tr.apply_xy(cx - hw, cy - hh),
                    tr.apply_xy(cx + hw, cy - hh),
                    tr.apply_xy(cx + hw, cy + hh),
                    tr.apply_xy(cx - hw, cy + hh),
                ];
                let min_x = pts.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
                let max_x = pts.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
                let min_y = pts.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
                let max_y = pts.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max);
                return Some((min_x, max_x, min_y, max_y));
            }
        } else if it.kind == "circle" {
            let (cx, cy) = tuple_xy(it.fields.get("center")).unwrap_or((0.0, 0.0));
            if let Some(r) = q_opt(it.fields.get("dia"))
                .map(|d| d.abs() * 0.5)
                .or_else(|| q_opt(it.fields.get("rad")).map(f64::abs))
            {
                let (tx, ty) = tr.apply_xy(cx, cy);
                return Some((tx - r, tx + r, ty - r, ty + r));
            }
        }
    }
    let poly: Vec<(f64, f64)> = contour_to_polygon(cont)?
        .into_iter()
        .map(|(x, y)| tr.apply_xy(x, y))
        .collect();
    polygon_bounds(&poly)
}

/// Parse polygon vertices when any vertex carries a non-zero bulge `(x, y, bulge)`.
/// Returns `None` for ordinary unbulged polygons so existing paths stay untouched.
fn extract_polygon_bulged(v: Option<&EvalVal>) -> Option<Vec<(f64, f64, f64)>> {
    let EvalVal::List(items) = v? else {
        return None;
    };
    let mut raw = Vec::with_capacity(items.len());
    let mut has_bulge = false;
    for item in items {
        if let EvalVal::Tuple(t) = item {
            if t.len() >= 2 {
                if let (Some(x), Some(y)) = (t[0].as_qty(), t[1].as_qty()) {
                    let b = t.get(2).and_then(EvalVal::as_qty).map(|q| q.value).unwrap_or(0.0);
                    if b.abs() > 1e-9 {
                        has_bulge = true;
                    }
                    raw.push((x.value, y.value, b));
                }
            }
        }
    }
    (has_bulge && raw.len() >= 2).then_some(raw)
}

/// Center, radius, signed sweep (rad), and `ccw` for a bulged arc from `p0` to `p1`.
/// Uses `cot(sweep / 2) = (1 - b^2) / (2b)`, exact for minor and major arcs alike.
fn bulge_arc_geom(p0: (f64, f64), p1: (f64, f64), bulge: f64) -> Option<((f64, f64), f64, f64, bool)> {
    if bulge.abs() <= 1e-9 {
        return None;
    }
    let dx = p1.0 - p0.0;
    let dy = p1.1 - p0.1;
    if dx.hypot(dy) <= 1e-9 {
        return None;
    }
    let k = (1.0 - bulge * bulge) / (4.0 * bulge);
    let cx = 0.5 * (p0.0 + p1.0) - dy * k;
    let cy = 0.5 * (p0.1 + p1.1) + dx * k;
    let r = (p0.0 - cx).hypot(p0.1 - cy);
    let sweep = 4.0 * bulge.atan();
    Some(((cx, cy), r, sweep, bulge > 0.0))
}

/// Tessellate a bulged polygon every ~3° along curved edges for clearance/inset/CAD queries.
fn tessellate_bulged_polygon(raw: &[(f64, f64, f64)]) -> Vec<(f64, f64)> {
    let n = raw.len();
    if n < 2 {
        return Vec::new();
    }
    let mut pts = Vec::with_capacity(n * 4);
    for i in 0..n {
        let (x0, y0, b) = raw[i];
        let (x1, y1, _) = raw[(i + 1) % n];
        pts.push((x0, y0));
        if let Some(((cx, cy), r, sweep, _)) = bulge_arc_geom((x0, y0), (x1, y1), b) {
            let a0 = (y0 - cy).atan2(x0 - cx);
            let steps = ((sweep.abs().to_degrees() / 3.0).ceil() as usize).max(4);
            for k in 1..steps {
                let ang = a0 + sweep * (k as f64) / (steps as f64);
                pts.push((cx + r * ang.cos(), cy + r * ang.sin()));
            }
        }
    }
    pts
}

fn extract_polygon_xy(v: Option<&EvalVal>) -> Vec<(f64, f64)> {
    if let Some(bulged) = extract_polygon_bulged(v) {
        return tessellate_bulged_polygon(&bulged);
    }
    let mut out = Vec::new();
    if let Some(EvalVal::List(items)) = v {
        for item in items {
            if let Some(pt) = tuple_xy(Some(item)) {
                out.push(pt);
            }
        }
    }
    out
}

#[derive(Clone, Copy)]
enum BulgeOffsetPrim {
    Line {
        start: (f64, f64),
        end: (f64, f64),
        tan: (f64, f64),
    },
    Arc {
        start: (f64, f64),
        end: (f64, f64),
        center: (f64, f64),
        r: f64,
        a0: f64,
        sweep: f64,
        ccw: bool,
    },
}

impl BulgeOffsetPrim {
    fn start(self) -> (f64, f64) {
        match self {
            Self::Line { start, .. } | Self::Arc { start, .. } => start,
        }
    }

    fn end(self) -> (f64, f64) {
        match self {
            Self::Line { end, .. } | Self::Arc { end, .. } => end,
        }
    }

    fn start_tan(self) -> (f64, f64) {
        match self {
            Self::Line { tan, .. } => tan,
            Self::Arc { start, center, r, ccw, .. } => {
                let (ux, uy) = ((start.0 - center.0) / r, (start.1 - center.1) / r);
                if ccw { (-uy, ux) } else { (uy, -ux) }
            }
        }
    }

    fn end_tan(self) -> (f64, f64) {
        match self {
            Self::Line { tan, .. } => tan,
            Self::Arc { end, center, r, ccw, .. } => {
                let (ux, uy) = ((end.0 - center.0) / r, (end.1 - center.1) / r);
                if ccw { (-uy, ux) } else { (uy, -ux) }
            }
        }
    }

    fn point_at(self, t: f64) -> (f64, f64) {
        match self {
            Self::Line { start, end, .. } => (
                start.0 + (end.0 - start.0) * t,
                start.1 + (end.1 - start.1) * t,
            ),
            Self::Arc { center, r, a0, sweep, .. } => {
                let ang = a0 + sweep * t;
                (center.0 + r * ang.cos(), center.1 + r * ang.sin())
            }
        }
    }

    fn param_of(self, p: (f64, f64)) -> Option<f64> {
        match self {
            Self::Line { start, end, .. } => {
                let (dx, dy) = (end.0 - start.0, end.1 - start.1);
                let len2 = dx * dx + dy * dy;
                if len2 < 1e-18 {
                    return None;
                }
                Some(((p.0 - start.0) * dx + (p.1 - start.1) * dy) / len2)
            }
            Self::Arc { center, a0, sweep, ccw, .. } => {
                let ang = (p.1 - center.1).atan2(p.0 - center.0);
                let delta = if ccw {
                    (ang - a0).rem_euclid(2.0 * PI)
                } else {
                    (a0 - ang).rem_euclid(2.0 * PI)
                };
                Some(delta / sweep.abs().max(1e-12))
            }
        }
    }
}

/// Find the intersection point between two offset primitives nearest `hint` that lies within
/// both primitives' `[0, 1]` parameter spans.
fn intersect_bulge_prims(
    prev: BulgeOffsetPrim,
    cur: BulgeOffsetPrim,
    hint: (f64, f64),
) -> Option<(f64, f64, f64, f64)> {
    let mut candidates: Vec<(f64, f64)> = Vec::new();
    match (prev, cur) {
        (
            BulgeOffsetPrim::Line { start: a0, end: a1, .. },
            BulgeOffsetPrim::Line { start: b0, end: b1, .. },
        ) => {
            let (dax, day) = (a1.0 - a0.0, a1.1 - a0.1);
            let (dbx, dby) = (b1.0 - b0.0, b1.1 - b0.1);
            let det = dax * dby - day * dbx;
            if det.abs() > 1e-12 {
                let t = ((b0.0 - a0.0) * dby - (b0.1 - a0.1) * dbx) / det;
                candidates.push((a0.0 + t * dax, a0.1 + t * day));
            }
        }
        (
            BulgeOffsetPrim::Line { start: l0, end: l1, .. },
            BulgeOffsetPrim::Arc { center: c, r, .. },
        )
        | (
            BulgeOffsetPrim::Arc { center: c, r, .. },
            BulgeOffsetPrim::Line { start: l0, end: l1, .. },
        ) => {
            let (dx, dy) = (l1.0 - l0.0, l1.1 - l0.1);
            let (fx, fy) = (l0.0 - c.0, l0.1 - c.1);
            let qa = dx * dx + dy * dy;
            let qb = 2.0 * (fx * dx + fy * dy);
            let qc = fx * fx + fy * fy - r * r;
            let disc = qb * qb - 4.0 * qa * qc;
            if qa > 1e-18 && disc >= -1e-7 {
                let sq = disc.max(0.0).sqrt();
                for t in [(-qb - sq) / (2.0 * qa), (-qb + sq) / (2.0 * qa)] {
                    candidates.push((l0.0 + t * dx, l0.1 + t * dy));
                }
            }
        }
        (
            BulgeOffsetPrim::Arc { center: c1, r: r1, .. },
            BulgeOffsetPrim::Arc { center: c2, r: r2, .. },
        ) => {
            let dx = c2.0 - c1.0;
            let dy = c2.1 - c1.1;
            let d = dx.hypot(dy);
            if d > 1e-9 && d <= r1 + r2 + 1e-6 && d >= (r1 - r2).abs() - 1e-6 {
                let a = (r1 * r1 - r2 * r2 + d * d) / (2.0 * d);
                let h = (r1 * r1 - a * a).max(0.0).sqrt();
                let mx = c1.0 + a * dx / d;
                let my = c1.1 + a * dy / d;
                let rx = -dy * (h / d);
                let ry = dx * (h / d);
                candidates.push((mx + rx, my + ry));
                candidates.push((mx - rx, my - ry));
            }
        }
    }

    let mut best: Option<(f64, (f64, f64, f64, f64))> = None;
    for p in candidates {
        let Some(tp) = prev.param_of(p) else { continue };
        let Some(tc) = cur.param_of(p) else { continue };
        if (-1e-4..=1.0 + 1e-4).contains(&tp) && (-1e-4..=1.0 + 1e-4).contains(&tc) {
            let d = (p.0 - hint.0).hypot(p.1 - hint.1);
            if best.is_none_or(|(bd, _)| d < bd) {
                best = Some((d, (p.0, p.1, tp.clamp(0.0, 1.0), tc.clamp(0.0, 1.0))));
            }
        }
    }
    best.map(|(_, res)| res)
}

/// Exact parallel-line & concentric-arc offset of a bulged polygon `(x, y, bulge)`, oriented CCW
/// (positive `offset` = outward, negative = inward). Returns `None` if any arc collapses or a
/// trimmed edge inverts, allowing fallback to exact tessellated polygon offsetting.
fn bulged_polygon_offset_path(raw: &[(f64, f64, f64)], offset: f64) -> Option<ContourPath2D> {
    if raw.len() < 2 {
        return None;
    }
    let tess = tessellate_bulged_polygon(raw);
    if tess.len() < 3 {
        return None;
    }
    let area2: f64 = (0..tess.len())
        .map(|i| {
            let j = (i + 1) % tess.len();
            tess[i].0 * tess[j].1 - tess[j].0 * tess[i].1
        })
        .sum();
    let ccw_raw: Vec<(f64, f64, f64)> = if area2 < 0.0 {
        let n = raw.len();
        (0..n)
            .map(|k| {
                let src = (n - 1 - k) % n;
                let prev = (src + n - 1) % n;
                (raw[src].0, raw[src].1, -raw[prev].2)
            })
            .collect()
    } else {
        raw.to_vec()
    };

    let n = ccw_raw.len();
    let mut prims: Vec<BulgeOffsetPrim> = Vec::with_capacity(n);
    for k in 0..n {
        let p0 = (ccw_raw[k].0, ccw_raw[k].1);
        let p1 = (ccw_raw[(k + 1) % n].0, ccw_raw[(k + 1) % n].1);
        let bulge = ccw_raw[k].2;
        if let Some((center, r, sweep, ccw)) = bulge_arc_geom(p0, p1, bulge) {
            let r_off = if ccw { r + offset } else { r - offset };
            if r_off <= 0.05 {
                return None;
            }
            let scale = r_off / r;
            let start = (center.0 + (p0.0 - center.0) * scale, center.1 + (p0.1 - center.1) * scale);
            let end = (center.0 + (p1.0 - center.0) * scale, center.1 + (p1.1 - center.1) * scale);
            let a0 = (start.1 - center.1).atan2(start.0 - center.0);
            prims.push(BulgeOffsetPrim::Arc {
                start,
                end,
                center,
                r: r_off,
                a0,
                sweep,
                ccw,
            });
        } else {
            let (dx, dy) = (p1.0 - p0.0, p1.1 - p0.1);
            let len = dx.hypot(dy);
            if len <= 1e-9 {
                return None;
            }
            let tan = (dx / len, dy / len);
            let nrm = (dy / len, -dx / len); // outward right normal for CCW polygon
            let start = (p0.0 + offset * nrm.0, p0.1 + offset * nrm.1);
            let end = (p1.0 + offset * nrm.0, p1.1 + offset * nrm.1);
            prims.push(BulgeOffsetPrim::Line { start, end, tan });
        }
    }

    #[derive(Clone, Copy)]
    struct BulgeCornerArc {
        from: (f64, f64),
        to: (f64, f64),
        center: (f64, f64),
        ccw: bool,
    }
    let mut t_start = vec![0.0f64; n];
    let mut t_end = vec![1.0f64; n];
    // Optional corner rounding arc emitted BEFORE primitive `k` (connecting `prev` to `k`).
    let mut corner_arc: Vec<Option<BulgeCornerArc>> = vec![None; n];

    if offset.abs() > 1e-9 {
        for k in 0..n {
            let prev_idx = (k + n - 1) % n;
            let prev = prims[prev_idx];
            let cur = prims[k];
            let ep = prev.end();
            let sc = cur.start();
            let tp = prev.end_tan();
            let tc = cur.start_tan();
            let turn = tp.0 * tc.1 - tp.1 * tc.0;
            // Tangent join: the offsets already meet. Judge it by direction as well as distance:
            // filleted vertices are stored to 4 decimals, and offsetting a small fillet arc
            // scales that rounding by (r + offset) / r, so a true tangent join can land just
            // over 1e-4 mm apart. A corner arc there has no sweep and posts as a full circle.
            let tangent = turn.abs() < 1e-3 && tp.0 * tc.0 + tp.1 * tc.1 > 0.0;
            if tangent || (ep.0 - sc.0).hypot(ep.1 - sc.1) < 1e-4 {
                continue;
            }
            let v = (ccw_raw[k].0, ccw_raw[k].1);
            if (offset > 0.0 && turn > 1e-6) || (offset < 0.0 && turn < -1e-6) {
                // Offset diverges around vertex `v`: connect with exact tangent corner arc about `v`.
                corner_arc[k] = Some(BulgeCornerArc {
                    from: ep,
                    to: sc,
                    center: v,
                    ccw: offset > 0.0,
                });
            } else {
                // Offset converges into corner: trim both primitives to their exact intersection.
                let hint = (0.5 * (ep.0 + sc.0), 0.5 * (ep.1 + sc.1));
                let (_ix, _iy, t_p, t_c) = intersect_bulge_prims(prev, cur, hint)?;
                t_end[prev_idx] = t_p;
                t_start[k] = t_c;
            }
        }
    }

    for k in 0..n {
        if t_start[k] >= t_end[k] - 1e-5 {
            return None; // Edge/arc inverted or collapsed
        }
    }

    let start = if let Some(ref ca) = corner_arc[0] {
        ca.from
    } else {
        prims[0].point_at(t_start[0])
    };
    let mut segs: Vec<PathSeg2D> = Vec::with_capacity(n * 2);
    for k in 0..n {
        if let Some(ref ca) = corner_arc[k] {
            segs.push(PathSeg2D::Arc {
                to: ca.to,
                center: ca.center,
                ccw: ca.ccw,
            });
        }
        let to = prims[k].point_at(t_end[k]);
        match prims[k] {
            BulgeOffsetPrim::Line { .. } => segs.push(PathSeg2D::Line { to }),
            BulgeOffsetPrim::Arc { center, ccw, .. } => segs.push(PathSeg2D::Arc { to, center, ccw }),
        }
    }
    if let Some(PathSeg2D::Line { to } | PathSeg2D::Arc { to, .. }) = segs.last_mut() {
        *to = start;
    }
    Some(ContourPath2D { start, segs })
}

/// Verify that a bulged offset path stays on the intended side of the tessellated boundary and
/// maintains `|offset|` clearance (within 3°-tessellation sagitta tolerance).
fn bulged_offset_stays_clear(path: &ContourPath2D, tess: &[(f64, f64)], offset: f64) -> bool {
    let d = offset.abs();
    if d < 1e-6 || tess.len() < 3 {
        return true;
    }
    let want_inside = offset < 0.0;
    let tol = 0.025;
    for (from, seg) in path.elements() {
        let n = match seg {
            PathSeg2D::Line { to } => (((to.0 - from.0).hypot(to.1 - from.1) / 0.5).ceil() as usize).max(2),
            PathSeg2D::Arc { to, center, ccw } => {
                let sweep = PathSeg2D::arc_angles(from, center, to, ccw).2.abs();
                ((sweep.to_degrees() / 3.0).ceil() as usize).max(4)
            }
        };
        for k in 0..=n {
            let p = seg.point_at(from, k as f64 / n as f64);
            if point_inside_polygon(p, tess) != want_inside {
                return false;
            }
            if point_clearance(p, tess) < d - tol {
                return false;
            }
        }
    }
    true
}

/// A corner of an offset polygon: where its offset edges meet, or, about a corner they are offset
/// away from and too sharp for the miter limit, the arc that joins them.
#[derive(Debug, Clone, Copy)]
enum OffsetCorner {
    Point((f64, f64)),
    Round {
        from: (f64, f64),
        to: (f64, f64),
        center: (f64, f64),
        ccw: bool,
    },
}

/// How many times the offset a miter may reach from its corner before the corner is rounded.
const MITER_LIMIT: f64 = 2.2;

/// The polygon offset outward by `offset` (inward when negative), counter-clockwise, corner by
/// corner. Offset into a corner, its edges meet at the miter however far in that is: stopping short
/// of it would cut into both. Offset away from a corner sharper than the miter limit, they are
/// joined by an arc about it, so the cutter rolls around the corner instead of running out to a
/// distant miter.
fn offset_polygon_corners(raw: &[(f64, f64)], offset: f64) -> Vec<OffsetCorner> {
    let mut poly = raw.to_vec();
    if poly.len() < 3 {
        return poly.into_iter().map(OffsetCorner::Point).collect();
    }
    // Ensure CCW orientation before offsetting outward by +offset (inward by -offset)
    let area2: f64 = (0..poly.len())
        .map(|i| {
            let j = (i + 1) % poly.len();
            poly[i].0 * poly[j].1 - poly[j].0 * poly[i].1
        })
        .sum();
    if area2 < 0.0 {
        poly.reverse();
    }
    if offset.abs() < 1e-6 {
        return poly.into_iter().map(OffsetCorner::Point).collect();
    }
    let n = poly.len();
    let cx = poly.iter().map(|p| p.0).sum::<f64>() / (n as f64);
    let cy = poly.iter().map(|p| p.1).sum::<f64>() / (n as f64);
    let mut out = Vec::with_capacity(n);
    for i in 0..n {
        let prev = poly[(i + n - 1) % n];
        let curr = poly[i];
        let next = poly[(i + 1) % n];
        let e1 = (curr.0 - prev.0, curr.1 - prev.1);
        let e2 = (next.0 - curr.0, next.1 - curr.1);
        let l1 = e1.0.hypot(e1.1).max(1e-9);
        let l2 = e2.0.hypot(e2.1).max(1e-9);
        // Outward normals for CCW polygon: (dy, -dx)
        let n1 = (e1.1 / l1, -e1.0 / l1);
        let n2 = (e2.1 / l2, -e2.0 / l2);
        let bx = n1.0 + n2.0;
        let by = n1.1 + n2.1;
        let bl = bx.hypot(by);
        // Positive at a convex corner, where the polygon turns left; negative at an inside corner.
        let turn = e1.0 * e2.1 - e1.1 * e2.0;
        let (dx, dy) = if bl > 1e-6 {
            let ux = bx / bl;
            let uy = by / bl;
            let cos_half = ux * n1.0 + uy * n1.1;
            let away = turn * offset > 0.0;
            if away && cos_half * MITER_LIMIT < 1.0 {
                out.push(OffsetCorner::Round {
                    from: (curr.0 + n1.0 * offset, curr.1 + n1.1 * offset),
                    to: (curr.0 + n2.0 * offset, curr.1 + n2.1 * offset),
                    center: curr,
                    ccw: offset > 0.0,
                });
                continue;
            }
            let scale = offset / cos_half;
            (ux * scale, uy * scale)
        } else {
            (n1.0 * offset, n1.1 * offset)
        };
        let cand = (curr.0 + dx, curr.1 + dy);
        // Clamp inward offsets so polygon never inverts past its centroid. Only a convex corner
        // moves toward it: an inside corner, turning right, moves away from the walls that meet
        // there and is left alone, however near the centroid it is.
        if offset < 0.0 && turn >= 0.0 {
            let orig_r = (curr.0 - cx).hypot(curr.1 - cy);
            let new_r = (cand.0 - cx).hypot(cand.1 - cy);
            if new_r < 0.4 || (cand.0 - cx) * (curr.0 - cx) + (cand.1 - cy) * (curr.1 - cy) <= 0.0 {
                let s = (0.4 / orig_r.max(1e-6)).min(0.2);
                out.push(OffsetCorner::Point((
                    cx + (curr.0 - cx) * s,
                    cy + (curr.1 - cy) * s,
                )));
                continue;
            }
        }
        out.push(OffsetCorner::Point(cand));
    }
    out
}

/// The offset polygon as points. A rounded corner's arc becomes chords tangent to it, so no point
/// on them comes nearer the corner than the arc does.
fn offset_polygon_ccw(raw: &[(f64, f64)], offset: f64) -> Vec<(f64, f64)> {
    let mut out = Vec::new();
    for corner in offset_polygon_corners(raw, offset) {
        match corner {
            OffsetCorner::Point(p) => out.push(p),
            OffsetCorner::Round {
                from,
                to,
                center,
                ccw,
            } => {
                let r = (from.0 - center.0).hypot(from.1 - center.1);
                let a0 = (from.1 - center.1).atan2(from.0 - center.0);
                let a1 = (to.1 - center.1).atan2(to.0 - center.0);
                let sweep = if ccw {
                    (a1 - a0).rem_euclid(2.0 * PI)
                } else {
                    -(a0 - a1).rem_euclid(2.0 * PI)
                };
                // The tangents at each step of the arc, met where they cross.
                let step = sweep / CORNER_ARC_SEGS as f64;
                let r_cross = r / (step / 2.0).cos();
                out.push(from);
                for k in 0..CORNER_ARC_SEGS {
                    let a = a0 + step * (k as f64 + 0.5);
                    out.push((center.0 + r_cross * a.cos(), center.1 + r_cross * a.sin()));
                }
                out.push(to);
            }
        }
    }
    out
}

fn contour_circle_params(cont: &EvaluatedContour) -> Option<(f64, f64, f64)> {
    for it in &cont.items {
        if it.kind == "circle" {
            let (cx, cy) = tuple_xy(it.fields.get("center")).unwrap_or((0.0, 0.0));
            let dia = q_opt(it.fields.get("dia"))?;
            return Some((cx, cy, dia / 2.0));
        }
        return None;
    }
    None
}

fn concentric_annulus_params(
    boundary: &EvaluatedContour,
    islands: &[&EvaluatedContour],
) -> Option<(f64, f64, f64, f64)> {
    if islands.len() != 1 {
        return None;
    }
    let (cx, cy, r_out) = contour_circle_params(boundary)?;
    let (ix, iy, r_in) = contour_circle_params(islands[0])?;
    if (cx - ix).hypot(cy - iy) < 0.05 && r_out > r_in {
        Some((cx, cy, r_in, r_out))
    } else {
        None
    }
}

pub(crate) fn q_or(v: Option<&EvalVal>, default: f64) -> f64 {
    v.and_then(EvalVal::as_qty).map(|q| q.value).unwrap_or(default)
}

pub(crate) fn q_opt(v: Option<&EvalVal>) -> Option<f64> {
    v.and_then(EvalVal::as_qty).map(|q| q.value)
}

pub(crate) fn r2(v: f64) -> f64 {
    let x = (v * 100.0).round() / 100.0;
    if x == 0.0 { 0.0 } else { x }
}

pub(crate) fn attach_cad_to_last_cut(moves: &mut [Move], cad_ev: serde_json::Value) {
    if let Some(mv) = moves
        .iter_mut()
        .rev()
        .find(|m| matches!(m.kind.as_str(), "linear" | "arc_cw" | "arc_ccw"))
    {
        if let serde_json::Value::Object(ref mut obj) = mv.meta {
            obj.insert("cad_event".into(), cad_ev);
        } else {
            mv.meta = json!({ "cad_event": cad_ev });
        }
    }
}

fn obround_capsule_cad_json(p1: (f64, f64), p2: (f64, f64), width: f64) -> serde_json::Value {
    let r = (width * 0.5).max(0.25);
    let dx = p2.0 - p1.0;
    let dy = p2.1 - p1.1;
    let len = dx.hypot(dy);
    if len < 1e-4 {
        return json!({
            "shape": "circle",
            "cx": r2(p1.0),
            "cy": r2(p1.1),
            "dia": r2(r * 2.0),
        });
    }
    let ang = dy.atan2(dx);
    const HALF_SEGS: usize = 12;
    let mut pts: Vec<[f64; 2]> = Vec::with_capacity(2 * (HALF_SEGS + 1));
    let mut push_pt = |x: f64, y: f64| {
        let pt = [r2(x), r2(y)];
        if pts.last().copied() != Some(pt) {
            pts.push(pt);
        }
    };
    // CCW semicircular end-cap at p2: from ang - PI/2 to ang + PI/2
    for k in 0..=HALF_SEGS {
        let a = (ang - PI * 0.5) + PI * (k as f64) / (HALF_SEGS as f64);
        push_pt(p2.0 + r * a.cos(), p2.1 + r * a.sin());
    }
    // CCW semicircular end-cap at p1: from ang + PI/2 to ang + 3*PI/2
    for k in 0..=HALF_SEGS {
        let a = (ang + PI * 0.5) + PI * (k as f64) / (HALF_SEGS as f64);
        push_pt(p1.0 + r * a.cos(), p1.1 + r * a.sin());
    }
    if pts.len() > 1 && pts.first() == pts.last() {
        pts.pop();
    }
    json!({ "shape": "polygon", "pts": pts })
}

pub(crate) fn contour_to_cad_json(cont: &EvaluatedContour, tr: &Transform2D) -> Option<serde_json::Value> {
    if let Some((p1, p2, r_half)) = slot_contour_geom(cont) {
        let wp1 = tr.apply_xy(p1.0, p1.1);
        let wp2 = tr.apply_xy(p2.0, p2.1);
        let scale = tr.a.hypot(tr.c);
        return Some(obround_capsule_cad_json(wp1, wp2, r_half * 2.0 * scale));
    }
    let axis_aligned = tr.b.abs() < 1e-6 && tr.c.abs() < 1e-6;
    for it in &cont.items {
        if it.kind == "rect" {
            let (cx, cy) = tuple_xy(it.fields.get("center")).unwrap_or((0.0, 0.0));
            let (w, h) = tuple_xy(it.fields.get("size")).unwrap_or((40.0, 40.0));
            let cr = q_or(it.fields.get("corner_rad"), 0.0);
            if axis_aligned {
                let (wcx, wcy) = tr.apply_xy(cx, cy);
                return Some(json!({
                    "shape": "rect",
                    "cx": r2(wcx),
                    "cy": r2(wcy),
                    "w": r2(w * tr.a.abs()),
                    "h": r2(h * tr.d.abs()),
                    "corner_rad": r2(cr),
                }));
            }
            let pts: Vec<[f64; 2]> = contour_polyline(cont, 0.0, tr, true, "climb")
                .into_iter()
                .map(|(x, y)| [r2(x), r2(y)])
                .collect();
            return Some(json!({ "shape": "polygon", "pts": pts }));
        } else if it.kind == "circle" {
            let (cx, cy) = tuple_xy(it.fields.get("center")).unwrap_or((0.0, 0.0));
            let dia = q_or(it.fields.get("dia"), 20.0);
            let (wcx, wcy) = tr.apply_xy(cx, cy);
            let scale = tr.a.hypot(tr.c);
            return Some(json!({
                "shape": "circle",
                "cx": r2(wcx),
                "cy": r2(wcy),
                "dia": r2(dia * scale),
            }));
        }
    }
    let pts: Vec<[f64; 2]> = contour_polyline(cont, 0.0, tr, true, "climb")
        .into_iter()
        .map(|(x, y)| [r2(x), r2(y)])
        .collect();
    if pts.is_empty() {
        None
    } else {
        Some(json!({ "shape": "polygon", "pts": pts }))
    }
}

/// Compute cross-axis pass centerlines for `face_mill` covering `[-cross_len/2, +cross_len/2]`.
///
/// - Default (`zigzag`):
///   - Single centered pass at `0.0` whenever `cross_len` fits cleanly inside `tdia - 2*min_single_overhang`.
///   - Multi-pass symmetric layout with tight outer edge overhang (`~3–5mm` on typical face mills),
///     maximizing Pass 1 engagement while guaranteeing `ae <= max_ae` on all subsequent overlapping
///     passes and `overlap >= min_overlap` between adjacent passes (zero uncut strips).
/// - Explicit `one_way` (`pattern: one_way`):
///   - Unidirectional climb layout where every pass (including Pass 1) strictly obeys `ae <= max_ae`.
fn compute_face_mill_cross_positions(
    cross_len: f64,
    tdia: f64,
    tdia_eff: f64,
    max_ae: f64,
    is_one_way: bool,
    along_y: bool,
    cut_dir: &str,
    cap_pass1_to_max_ae: bool,
) -> Vec<f64> {
    let tr = tdia * 0.5;
    let tr_eff = tdia_eff * 0.5;
    let chamfer = (tr - tr_eff).max(0.0);
    let min_single_overhang = (tdia_eff * 0.05).clamp(1.0, 3.0).min(tdia_eff * 0.15);
    let min_overlap = (tdia_eff * 0.08).clamp(1.5, 5.0).min(tdia_eff * 0.25);
    let max_pitch_no_gap = (tdia_eff - min_overlap).max(1.0);
    // For CW spindle (M03):
    // - Moving +X with uncut stock on -Y (stepping +Y -> -Y) is true climb.
    // - Moving +Y with uncut stock on +X (stepping -X -> +X) is true climb.
    let step_descending = (!along_y && cut_dir != "conventional")
        || (along_y && cut_dir == "conventional");

    if is_one_way {
        let cover = cross_len + 0.5;
        let eff_max_ae = (max_ae - chamfer).max(1.0).min(max_pitch_no_gap).max(1.0);
        let n_passes = (cover / eff_max_ae).ceil().max(1.0) as usize;
        if n_passes == 1 && cross_len <= tdia_eff - 2.0 * min_single_overhang + 1e-6 && cross_len <= max_ae + 1e-6 {
            return vec![0.0];
        }
        let ae_each = cover / (n_passes as f64);
        return if step_descending {
            (0..n_passes)
                .map(|k| (cross_len * 0.5 + tr_eff) - ((k + 1) as f64) * ae_each)
                .collect()
        } else {
            (0..n_passes)
                .map(|k| (-cross_len * 0.5 - tr_eff) + ((k + 1) as f64) * ae_each)
                .collect()
        };
    }

    // Smart single-pass facing when stock width fits cleanly within one cutter pass
    // (on heavy roughing cuts in tough alloys, require stock width <= max_ae so Pass 1 never
    // exceeds rated step-over / spindle torque).
    if cross_len <= tdia_eff - 2.0 * min_single_overhang + 1e-6
        && (!cap_pass1_to_max_ae || cross_len <= max_ae + 1e-6)
    {
        return vec![0.0];
    }

    // Smart multi-pass symmetric facing with tight outer edge overhang (~3–5mm on Ø50–80mm cutters).
    // On heavy roughing cuts in steels/stainless/titanium (`cap_pass1_to_max_ae == true`), keep
    // Pass 1 radial engagement <= `max_ae` so insert rating & spindle power are never overloaded.
    let mut edge_overhang = (tdia * 0.08)
        .clamp(2.0, 5.0)
        .min(tdia * 0.15)
        .max(min_single_overhang + chamfer);
    if cap_pass1_to_max_ae {
        let min_oh_for_ae = (tdia - max_ae).max(edge_overhang).min(tr * 0.95);
        edge_overhang = edge_overhang.max(min_oh_for_ae);
    }
    let c_outer = (cross_len * 0.5 + edge_overhang - tr).max(0.5);
    let span = 2.0 * c_outer;
    let pass1_ae = (tdia - edge_overhang).max(1.0);
    let two_pass_ae2 = (cross_len - pass1_ae).max(0.0);

    let n_passes = if span <= max_pitch_no_gap + 1e-6 && two_pass_ae2 <= max_ae + 1e-6 {
        2usize
    } else {
        let max_pitch = max_ae.min(max_pitch_no_gap).max(1.0);
        let n_intervals = (span / max_pitch).ceil().max(2.0) as usize;
        n_intervals + 1
    };

    let pitch = span / ((n_passes - 1) as f64);
    if step_descending {
        (0..n_passes)
            .map(|k| c_outer - (k as f64) * pitch)
            .collect()
    } else {
        (0..n_passes)
            .map(|k| -c_outer + (k as f64) * pitch)
            .collect()
    }
}

/// Mode for Issue #41 profile-aware `face_mill` scrap-margin trimming.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum FaceTrimMode {
    Auto,
    ForceTrue,
    ForceFalse,
}

fn parse_face_trim_mode(op: &ExpandedOp) -> FaceTrimMode {
    match op.fields.get("trim_to_profile") {
        None => FaceTrimMode::Auto,
        Some(v) => {
            if let Some(b) = v.as_bool() {
                if b { FaceTrimMode::ForceTrue } else { FaceTrimMode::ForceFalse }
            } else if let Some(s) = v.as_str() {
                match s.to_ascii_lowercase().as_str() {
                    "true" | "on" => FaceTrimMode::ForceTrue,
                    "false" | "off" => FaceTrimMode::ForceFalse,
                    _ => FaceTrimMode::Auto,
                }
            } else {
                FaceTrimMode::Auto
            }
        }
    }
}

struct DownstreamProfileOpSpec {
    z_top: f64,
    z_bot: f64,
    step_down: f64,
    feed: f64,
    perim: f64,
    radial_step: f64,
}

struct DownstreamProfileEnvelope {
    bounds: (f64, f64, f64, f64),
    profile_ops: Vec<DownstreamProfileOpSpec>,
}

/// Inspect downstream operations in the same setup after a `face_mill` op to extract the
/// outer envelope of closed `profile_outside` contours (plus any downstream features) for
/// Issue #41 profile-aware facing optimization.
fn collect_downstream_profile_envelope(
    prog: &ExpandedProgram,
    setup: &crate::expander::ExpandedSetup,
    cur_step_idx: usize,
    cur_op_idx: usize,
    face_to_z: f64,
) -> Option<DownstreamProfileEnvelope> {
    let mut x0 = f64::INFINITY;
    let mut x1 = f64::NEG_INFINITY;
    let mut y0 = f64::INFINITY;
    let mut y1 = f64::NEG_INFINITY;
    let mut has_outer_profile = false;
    let mut profile_ops: Vec<DownstreamProfileOpSpec> = Vec::new();
    let mut seen_profile_ops: std::collections::HashSet<(usize, usize, String, i64, i64, i64)> =
        std::collections::HashSet::new();

    // First pass: find closed downstream `profile_outside` ops cutting below `face_to_z`.
    // Deduplicate split multi-stage clones by `(span.line, span.col, contour, lw, z_top, z_bot)`
    // so Stage 1A does not double-count `dt_profile` relative to Stage 1B!
    for (s_idx, st) in setup.steps.iter().enumerate() {
        if s_idx < cur_step_idx {
            continue;
        }
        for (o_idx, dop) in st.ops.iter().enumerate() {
            if s_idx == cur_step_idx && o_idx <= cur_op_idx {
                continue;
            }
            if dop.kind != "profile_outside" {
                continue;
            }
            // Partial `sides:` trims do not remove all four outer scrap margins.
            let is_all_sides = match dop.fields.get("sides") {
                None => true,
                Some(v) => v.as_str() == Some("all"),
            };
            if !is_all_sides {
                continue;
            }
            let Some(cname) = dop.fields.get("contour").and_then(EvalVal::as_str) else {
                continue;
            };
            let Some(cont) = prog.contours.get(cname) else {
                continue;
            };
            let p_zt = q_or(dop.fields.get("z_top"), 0.0);
            let p_zb = q_opt(dop.fields.get("z_bottom"))
                .or_else(|| q_opt(dop.fields.get("depth")).map(|d| p_zt - d.abs()))
                .unwrap_or(-10.0);
            if p_zb >= face_to_z - 0.1 {
                continue;
            }
            let lw = q_or(dop.fields.get("leave_wall"), 0.0).max(0.0);
            let poly = contour_polyline(cont, lw, &dop.transform, false, "climb");
            if poly.len() < 3 {
                continue;
            }
            let mut perim = 0.0f64;
            for i in 0..poly.len() {
                let a = poly[i];
                let b = poly[(i + 1) % poly.len()];
                x0 = x0.min(a.0);
                x1 = x1.max(a.0);
                y0 = y0.min(a.1);
                y1 = y1.max(a.1);
                perim += (b.0 - a.0).hypot(b.1 - a.1);
            }
            has_outer_profile = true;

            let dedup_key = (
                dop.span.line,
                dop.span.column,
                cname.to_string(),
                (lw * 1000.0).round() as i64,
                (p_zt * 1000.0).round() as i64,
                (p_zb * 1000.0).round() as i64,
            );
            if !seen_profile_ops.insert(dedup_key) {
                continue;
            }

            let p_sd = q_or(dop.fields.get("step_down"), 5.0).max(0.1);
            let p_tool = dop
                .fields
                .get("tool")
                .and_then(EvalVal::as_str)
                .and_then(|tn| prog.tools.get(tn));
            let p_tdia = p_tool.map_or(10.0, |t| q_or(t.get("dia"), 10.0)).max(1.0);
            let p_feed = q_opt(dop.fields.get("feed")).unwrap_or(500.0).max(50.0);
            let p_so = match dop.fields.get("step_over").and_then(EvalVal::as_qty) {
                Some(q) if q.dimension == Dimension::Percent => (p_tdia * q.value / 100.0).max(0.5),
                Some(q) => q.value.max(0.5),
                None => (p_tdia * 0.25).max(1.0),
            };
            profile_ops.push(DownstreamProfileOpSpec {
                z_top: p_zt,
                z_bot: p_zb,
                step_down: p_sd,
                feed: p_feed,
                perim: perim.max(10.0),
                radial_step: p_so,
            });
        }
    }

    if !has_outer_profile || !x0.is_finite() || !x1.is_finite() || !y0.is_finite() || !y1.is_finite() {
        return None;
    }

    // Second pass: expand envelope if any other downstream feature (hole, pocket, slot, etc.)
    // lies outside the `profile_outside` contour so we never leave an unfaced boss over it.
    for (s_idx, st) in setup.steps.iter().enumerate() {
        if s_idx < cur_step_idx {
            continue;
        }
        for (o_idx, dop) in st.ops.iter().enumerate() {
            if s_idx == cur_step_idx && o_idx <= cur_op_idx {
                continue;
            }
            if matches!(dop.kind.as_str(), "face_mill" | "profile_outside" | "clamp_swap" | "reclamp" | "pause" | "operator_stop" | "dwell") {
                continue;
            }
            let p_tool = dop
                .fields
                .get("tool")
                .and_then(EvalVal::as_str)
                .and_then(|tn| prog.tools.get(tn));
            let tr = p_tool.map_or(5.0, |t| q_or(t.get("dia"), 10.0) * 0.5).max(1.0);
            if let Some(EvalVal::List(pts)) = dop.fields.get("at") {
                for pv in pts {
                    if let Some((px, py)) = tuple_xy(Some(pv)) {
                        let (tx, ty) = dop.transform.apply_xy(px, py);
                        x0 = x0.min(tx - tr);
                        x1 = x1.max(tx + tr);
                        y0 = y0.min(ty - tr);
                        y1 = y1.max(ty + tr);
                    }
                }
            }
            for ck in ["contour", "boundary", "path"] {
                if let Some(cn) = dop.fields.get(ck).and_then(EvalVal::as_str) {
                    if let Some(c) = prog.contours.get(cn) {
                        let poly = contour_polyline(c, 0.0, &dop.transform, false, "climb");
                        for (px, py) in poly {
                            x0 = x0.min(px);
                            x1 = x1.max(px);
                            y0 = y0.min(py);
                            y1 = y1.max(py);
                        }
                    }
                }
            }
        }
    }

    Some(DownstreamProfileEnvelope {
        bounds: (x0, x1, y0, y1),
        profile_ops,
    })
}

/// Optimized profile-aware `face_mill` plan (Issue #41).
#[derive(Clone)]
struct ProfileAwareFacePlan {
    along_y: bool,
    long_lo: f64,
    long_hi: f64,
    pass_cross: Vec<f64>,
    ae_each: f64,
    trimmed_bounds: (f64, f64, f64, f64),
    neg_long_trimmed: bool,
    pos_long_trimmed: bool,
    pass1_slotted_first: bool,
    pass1_slotted_last: bool,
    slot_feed: f64,
    /// When BOTH feed ends are trimmed inside raw stock, this `(air_long, air_cross)` point
    /// lies strictly in open air (`tr + 2.5mm` outside the nearest raw stock edge) so the
    /// non-center-cutting face mill drops to `z_next` in open air and feeds linearly along a
    /// single entry lane into the trimmed zone.
    entry_air_lc: Option<(f64, f64)>,
    start_at_hi: bool,
}

#[allow(clippy::too_many_arguments)]
fn plan_profile_aware_face_mill(
    op: &ExpandedOp,
    tool: &HashMap<String, EvalVal>,
    material: &str,
    sx: f64,
    sy: f64,
    cut_dir: &str,
    from_z: f64,
    to_z: f64,
    step_down: f64,
    feed: f64,
    env: &DownstreamProfileEnvelope,
) -> Option<ProfileAwareFacePlan> {
    let mode = parse_face_trim_mode(op);
    if mode == FaceTrimMode::ForceFalse {
        return None;
    }
    let tdia = q_or(tool.get("dia"), 50.0);
    let tdia_eff = crate::workholding_stages::face_mill_effective_flat_dia(tool);
    let tr = tdia * 0.5;
    let tr_eff = tdia_eff * 0.5;
    let chamfer = (tr - tr_eff).max(0.0);
    let default_so_pct = tool
        .get("max_step_over")
        .and_then(EvalVal::as_qty)
        .map(|q| {
            if q.dimension == Dimension::Percent {
                q.value
            } else if q.dimension == Dimension::Length && tdia > 0.5 {
                (q.value / tdia) * 100.0
            } else {
                75.0
            }
        })
        .map(|m| m.clamp(10.0, 90.0).min(75.0))
        .unwrap_or(75.0);
    let max_ae = match op.fields.get("step_over").and_then(EvalVal::as_qty) {
        Some(q) if q.dimension == Dimension::Percent => tdia * (q.value.clamp(10.0, 95.0) / 100.0),
        Some(q) if q.dimension == Dimension::Length => q.value.clamp(1.0, tdia * 0.95),
        _ => tdia * (default_so_pct / 100.0),
    }
    .max(1.0);
    let is_one_way = op
        .fields
        .get("pattern")
        .and_then(EvalVal::as_str)
        .is_some_and(|p| p.eq_ignore_ascii_case("one_way"));

    let mat_env = crate::turning_geom::material_cutting_envelope(material);
    let actual_max_ap = step_down.min((from_z - to_z).abs());
    let cap_pass1_to_max_ae = actual_max_ap > 1.25 + 1e-6
        && (mat_env.work_hardening || mat_env.specific_cutting_force_n_mm2 >= 1600.0);
    let heavy_wh_slot = mat_env.work_hardening && actual_max_ap > 1.25 + 1e-6;

    // Baseline full-stock layout
    let passes_x = compute_face_mill_cross_positions(
        sy,
        tdia,
        tdia_eff,
        max_ae,
        is_one_way,
        false,
        cut_dir,
        cap_pass1_to_max_ae,
    );
    let (along_y, full_long_len, full_cross_len, full_passes) = if sy > sx + 1e-6 {
        let passes_y = compute_face_mill_cross_positions(
            sx,
            tdia,
            tdia_eff,
            max_ae,
            is_one_way,
            true,
            cut_dir,
            cap_pass1_to_max_ae,
        );
        if passes_y.len() < passes_x.len() {
            (true, sy, sx, passes_y)
        } else {
            (false, sx, sy, passes_x)
        }
    } else {
        (false, sx, sy, passes_x)
    };
    let end_overhang = tr + 2.5;
    let full_long_lo = -full_long_len * 0.5 - end_overhang;
    let full_long_hi = full_long_len * 0.5 + end_overhang;

    // Target faced envelope clamped to stock
    let trim_margin = q_or(op.fields.get("trim_margin"), 2.0).max(0.5);
    let (px0, px1, py0, py1) = env.bounds;
    let tx0 = (px0 - trim_margin).max(-sx * 0.5);
    let tx1 = (px1 + trim_margin).min(sx * 0.5);
    let ty0 = (py0 - trim_margin).max(-sy * 0.5);
    let ty1 = (py1 + trim_margin).min(sy * 0.5);
    if tx1 <= tx0 + 1.0 || ty1 <= ty0 + 1.0 {
        return None;
    }

    let (t_l0, t_l1, t_c0, t_c1) = if along_y {
        (ty0, ty1, tx0, tx1)
    } else {
        (tx0, tx1, ty0, ty1)
    };
    let l_stock_min = -full_long_len * 0.5;
    let l_stock_max = full_long_len * 0.5;
    let c_stock_min = -full_cross_len * 0.5;
    let c_stock_max = full_cross_len * 0.5;

    // 1. Cross-axis (width) check: trim only when pass count strictly decreases.
    let min_overlap = (tdia_eff * 0.08).clamp(1.5, 5.0).min(tdia_eff * 0.25);
    let max_pitch_no_gap = (tdia_eff - min_overlap).max(1.0);
    let max_pitch = max_ae.min(max_pitch_no_gap).max(1.0);
    let flat_pad = 1.0f64;
    let min_single_oh = (tdia_eff * 0.05).clamp(1.0, 3.0).min(tdia_eff * 0.15);
    let default_oh = (tdia * 0.08)
        .clamp(2.0, 5.0)
        .min(tdia * 0.15)
        .max(min_single_oh + chamfer);
    let c_hi_full = c_stock_max + default_oh - tr;
    let c_lo_full = c_stock_min - default_oh + tr;

    let (pass_cross, cross_trimmed, ae_each) = if heavy_wh_slot && mode == FaceTrimMode::Auto {
        let full_ae = if full_passes.len() >= 2 {
            (full_passes[0] - full_passes[1]).abs()
        } else {
            full_cross_len
        };
        (full_passes.clone(), false, full_ae)
    } else {
        // Keep full-stock overhang on a cross side if scrap on that side is small (< 6mm).
        let scrap_c_pos = (c_stock_max - t_c1).max(0.0);
        let scrap_c_neg = (t_c0 - c_stock_min).max(0.0);
        let c_hi_need = if scrap_c_pos >= 6.0 {
            (t_c1 - tr_eff + flat_pad).min(c_hi_full)
        } else {
            c_hi_full
        };
        let c_lo_need = if scrap_c_neg >= 6.0 {
            (t_c0 + tr_eff - flat_pad).max(c_lo_full)
        } else {
            c_lo_full
        };
        let (cand_cross, cand_ae) = if c_hi_need <= c_lo_need + 1e-3 {
            (vec![0.5 * (t_c0 + t_c1)], (t_c1 - t_c0).max(1.0))
        } else {
            let span = c_hi_need - c_lo_need;
            let n_int = (span / max_pitch).ceil().max(1.0) as usize;
            let pitch = span / (n_int as f64);
            let n_p = n_int + 1;
            let start_pos = if along_y {
                cut_dir == "conventional"
            } else {
                cut_dir != "conventional"
            };
            let ys: Vec<f64> = if start_pos {
                (0..n_p).map(|k| c_hi_need - (k as f64) * pitch).collect()
            } else {
                (0..n_p).map(|k| c_lo_need + (k as f64) * pitch).collect()
            };
            (ys, pitch)
        };
        if cand_cross.len() < full_passes.len() {
            (cand_cross, true, cand_ae)
        } else {
            let full_ae = if full_passes.len() >= 2 {
                (full_passes[0] - full_passes[1]).abs()
            } else {
                full_cross_len
            };
            (full_passes.clone(), false, full_ae)
        }
    };

    // 2. Feed-axis (length) check: trim each end only when longitudinal scrap is substantial.
    let full_stroke = (full_long_hi - full_long_lo).max(1.0);
    let scrap_l_neg = (t_l0 - l_stock_min).max(0.0);
    let scrap_l_pos = (l_stock_max - t_l1).max(0.0);
    // Stopping center at `t_l0 - 1.0` / `t_l1 + 1.0` ensures full flat diameter crosses the
    // boundary with zero circular end scallops across the entire pass width.
    let cand_l_lo = (t_l0 - 1.0).max(full_long_lo);
    let cand_l_hi = (t_l1 + 1.0).min(full_long_hi);
    let min_stroke_save = if mode == FaceTrimMode::ForceTrue {
        12.0
    } else {
        (full_stroke * 0.08).max(20.0)
    };
    let min_scrap_end = if mode == FaceTrimMode::ForceTrue { 10.0 } else { 20.0 };
    let mut neg_long_trimmed = scrap_l_neg >= min_scrap_end
        && (cand_l_lo - full_long_lo) >= min_stroke_save
        && cand_l_lo < t_l1 - 1.0;
    let mut pos_long_trimmed = scrap_l_pos >= min_scrap_end
        && (full_long_hi - cand_l_hi) >= min_stroke_save
        && cand_l_hi > t_l0 + 1.0;

    // In heavy-ap work-hardening alloys under Auto mode, keep the nearer longitudinal end open-air
    // so no full-width slot entry lane is needed.
    if heavy_wh_slot && mode == FaceTrimMode::Auto && neg_long_trimmed && pos_long_trimmed {
        if scrap_l_neg <= scrap_l_pos {
            neg_long_trimmed = false;
        } else {
            pos_long_trimmed = false;
        }
    }

    if !cross_trimmed && !neg_long_trimmed && !pos_long_trimmed {
        return None;
    }

    let long_lo = if neg_long_trimmed { cand_l_lo } else { full_long_lo };
    let long_hi = if pos_long_trimmed { cand_l_hi } else { full_long_hi };
    if long_hi <= long_lo + 1.0 {
        return None;
    }

    // 3. Safe open-air starting point (NEVER vertical-plunge a face mill into solid stock).
    let c_first = pass_cross[0];
    let c_last = *pass_cross.last().unwrap_or(&c_first);
    let (entry_air_lc, start_at_hi, entry_lane_len) = if !neg_long_trimmed {
        (None, false, 0.0)
    } else if !pos_long_trimmed {
        (None, true, 0.0)
    } else {
        // Both feed ends trimmed inside stock: pick shortest open-air entry lane from the
        // nearest raw stock perimeter (`tr + 2.5mm` outside raw stock) into `(start_l, c_first)`.
        let air_l_neg = l_stock_min - tr - 2.5;
        let air_l_pos = l_stock_max + tr + 2.5;
        let air_c_pos = c_stock_max + tr + 2.5;
        let air_c_neg = c_stock_min - tr - 2.5;
        let candidates = [
            ((air_l_neg, c_first), false, (long_lo - air_l_neg).abs()),
            ((air_l_pos, c_first), true, (air_l_pos - long_hi).abs()),
            ((long_lo, air_c_pos), false, (air_c_pos - c_first).abs()),
            ((long_lo, air_c_neg), false, (c_first - air_c_neg).abs()),
        ];
        let best = candidates
            .iter()
            .min_by(|a, b| a.2.partial_cmp(&b.2).unwrap_or(std::cmp::Ordering::Equal))
            .copied()
            .unwrap();
        (Some(best.0), best.1, best.2)
    };

    // 4. Pass 1 full-width (100% ae) slot detection & feed derating.
    let pass1_slotted_first =
        (c_first + tr < c_stock_max - 0.5) && (c_first - tr > c_stock_min + 0.5);
    let pass1_slotted_last =
        (c_last + tr < c_stock_max - 0.5) && (c_last - tr > c_stock_min + 0.5);
    let slot_scale = if mat_env.work_hardening { 0.70 } else { 0.75 };
    let slot_feed = ((feed * slot_scale) * 10.0).round() / 10.0;

    // 5. Net setup cycle-time gate (`DeltaT_total < 0`):
    //    Compare facing time saved vs any extra `profile_outside` Z-level cost from the uncut rim.
    let n_z = (((from_z - to_z).max(0.01)) / step_down).ceil().max(1.0);
    let feed_mm_s = (feed / 60.0).max(0.5);
    let slot_feed_mm_s = (slot_feed / 60.0).max(0.5);
    let full_n = full_passes.len() as f64;
    let full_pitch = if full_passes.len() >= 2 {
        (full_passes[0] - full_passes[1]).abs()
    } else {
        0.0
    };
    let full_dist_per_z = full_n * full_stroke + (full_n - 1.0).max(0.0) * full_pitch;
    let full_time_s = n_z * (full_dist_per_z / feed_mm_s);

    let trim_n = pass_cross.len() as f64;
    let trim_stroke = (long_hi - long_lo).max(1.0);
    let trim_pitch = if pass_cross.len() >= 2 {
        (pass_cross[0] - pass_cross[1]).abs()
    } else {
        0.0
    };
    let pass1_time_s = if pass1_slotted_first {
        trim_stroke / slot_feed_mm_s
    } else {
        trim_stroke / feed_mm_s
    };
    let rest_time_s = ((trim_n - 1.0).max(0.0) * (trim_stroke + trim_pitch)) / feed_mm_s;
    let entry_retract_s = if entry_air_lc.is_some() || ((neg_long_trimmed ^ pos_long_trimmed) && pass_cross.len() % 2 == 1) {
        1.5
    } else {
        0.0
    };
    let entry_time_s = entry_lane_len / slot_feed_mm_s + entry_retract_s;
    let trim_time_s = n_z * (entry_time_s + pass1_time_s + rest_time_s);
    let dt_face = trim_time_s - full_time_s;

    let mut dt_profile = 0.0f64;
    let max_scrap = (tx0 - (-sx * 0.5))
        .max((sx * 0.5) - tx1)
        .max(ty0 - (-sy * 0.5))
        .max((sy * 0.5) - ty1)
        .max(0.0);
    for pop in &env.profile_ops {
        if pop.z_top < from_z - 1e-3 && pop.z_bot < pop.z_top {
            let n_base = ((pop.z_top - pop.z_bot) / pop.step_down).ceil().max(1.0);
            let n_raised = ((from_z - pop.z_bot) / pop.step_down).ceil().max(1.0);
            let extra_z = (n_raised - n_base).max(0.0);
            if extra_z > 0.0 {
                let est_rings = ((max_scrap / pop.radial_step).ceil()).clamp(1.0, 24.0);
                let p_feed_s = (pop.feed / 60.0).max(0.5);
                // Raising `profile_outside` z_top from `pop.z_top` to `from_z` adds `extra_z`
                // full Z-levels across the outer roughing rings + wall pass.
                dt_profile += extra_z * (pop.perim * (est_rings + 1.0)) / p_feed_s;
            }
        }
    }

    if mode == FaceTrimMode::Auto {
        let face_save_frac = if full_time_s > 1e-6 {
            (full_time_s - trim_time_s) / full_time_s
        } else {
            0.0
        };
        if dt_face >= 0.0 || face_save_frac < 0.10 || (dt_face + dt_profile) >= 0.0 {
            return None;
        }
    }

    let eff_bounds = (
        if !along_y && neg_long_trimmed { tx0 } else if along_y && cross_trimmed { tx0 } else { -sx * 0.5 },
        if !along_y && pos_long_trimmed { tx1 } else if along_y && cross_trimmed { tx1 } else { sx * 0.5 },
        if along_y && neg_long_trimmed { ty0 } else if !along_y && cross_trimmed { ty0 } else { -sy * 0.5 },
        if along_y && pos_long_trimmed { ty1 } else if !along_y && cross_trimmed { ty1 } else { sy * 0.5 },
    );

    Some(ProfileAwareFacePlan {
        along_y,
        long_lo,
        long_hi,
        pass_cross,
        ae_each,
        trimmed_bounds: eff_bounds,
        neg_long_trimmed,
        pos_long_trimmed,
        pass1_slotted_first,
        pass1_slotted_last,
        slot_feed,
        entry_air_lc,
        start_at_hi,
    })
}

#[allow(clippy::too_many_arguments)]
fn compile_face_mill_op(
    op: &ExpandedOp,
    tool: &HashMap<String, EvalVal>,
    material: &str,
    sx: f64,
    sy: f64,
    boundary_bounds: Option<(f64, f64, f64, f64)>,
    trim_plan: Option<&ProfileAwareFacePlan>,
    retract_z: f64,
    clearance_z: f64,
    cut_dir: &str,
    feed: f64,
    op2_clip: Option<&crate::op2_stock_clip::Mill3Op2StockClip>,
    base: &Move,
    moves: &mut Vec<Move>,
) {
    let tdia = q_or(tool.get("dia"), 50.0);
    let tdia_eff = crate::workholding_stages::face_mill_effective_flat_dia(tool);
    let tr = tdia * 0.5;
    let raw_from_z = q_or(op.fields.get("from_z"), 1.0);
    let to_z = q_or(op.fields.get("to_z"), 0.0);
    let from_z = op2_clip.map_or(raw_from_z, |c| c.clip_face_mill_from_z(raw_from_z, to_z));
    let step_down = q_or(op.fields.get("step_down"), 1.0).max(0.1);
    let default_so_pct = tool
        .get("max_step_over")
        .and_then(EvalVal::as_qty)
        .map(|q| {
            if q.dimension == Dimension::Percent {
                q.value
            } else if q.dimension == Dimension::Length && tdia > 0.5 {
                (q.value / tdia) * 100.0
            } else {
                75.0
            }
        })
        .map(|m| m.clamp(10.0, 90.0).min(75.0))
        .unwrap_or(75.0);
    let max_ae = match op.fields.get("step_over").and_then(EvalVal::as_qty) {
        Some(q) if q.dimension == Dimension::Percent => tdia * (q.value.clamp(10.0, 95.0) / 100.0),
        Some(q) if q.dimension == Dimension::Length => q.value.clamp(1.0, tdia * 0.95),
        _ => tdia * (default_so_pct / 100.0),
    }
    .max(1.0);

    let pattern = op
        .fields
        .get("pattern")
        .and_then(EvalVal::as_str)
        .unwrap_or("zigzag");
    let is_one_way = pattern.eq_ignore_ascii_case("one_way");

    // Heavy-cut power guardrail: on deep face-roughing cuts (`step_down > 1.25mm`) in high-force
    // steels/stainless/titanium/superalloys, cap Pass 1 radial engagement to `max_ae` so spindle
    // torque and rated insert step-over are never exceeded. Light/skin cuts (<= 1.25mm) and
    // aluminum/brass/plastics use the tight ~5mm outer overhang for minimum pass count.
    let mat_env = crate::turning_geom::material_cutting_envelope(material);
    let actual_max_ap = step_down.min((from_z - to_z).abs());
    let cap_pass1_to_max_ae = actual_max_ap > 1.25 + 1e-6
        && (mat_env.work_hardening || mat_env.specific_cutting_force_n_mm2 >= 1600.0);

    let (along_y, long_lo, long_hi, pass_cross) = if let Some(tp) = trim_plan {
        (tp.along_y, tp.long_lo, tp.long_hi, tp.pass_cross.clone())
    } else if let Some(bb) = boundary_bounds {
        let layout = crate::workholding_stages::compute_face_mill_pass_layout_in_bounds(
            op, tool, sx, sy, cut_dir, Some(bb),
        );
        (false, layout.x_left, layout.x_right, layout.pass_ys)
    } else {
        // Orient passes along Y only when stock is taller in Y than X AND doing so strictly
        // reduces pass count & reversals.
        let passes_x = compute_face_mill_cross_positions(
            sy,
            tdia,
            tdia_eff,
            max_ae,
            is_one_way,
            false,
            cut_dir,
            cap_pass1_to_max_ae,
        );
        let (along_y, long_len, pass_cross) = if sy > sx + 1e-6 {
            let passes_y = compute_face_mill_cross_positions(
                sx,
                tdia,
                tdia_eff,
                max_ae,
                is_one_way,
                true,
                cut_dir,
                cap_pass1_to_max_ae,
            );
            if passes_y.len() < passes_x.len() {
                (true, sy, passes_y)
            } else {
                (false, sx, passes_x)
            }
        } else {
            (false, sx, passes_x)
        };

        // Tight entry/exit overhang: cutter radius + 2.5mm air clearance outside stock edge.
        let end_overhang = tr + 2.5;
        (along_y, -long_len * 0.5 - end_overhang, long_len * 0.5 + end_overhang, pass_cross)
    };
    let make_xy = |long_v: f64, cross_v: f64| -> (f64, f64) {
        if along_y {
            (cross_v, long_v)
        } else {
            (long_v, cross_v)
        }
    };

    let force_eq_z = op
        .fields
        .get("equal_z_steps")
        .and_then(EvalVal::as_bool)
        .unwrap_or(false);
    let z_levels = compute_face_mill_z_levels(from_z, to_z, step_down, force_eq_z);
    if z_levels.is_empty() {
        return;
    }

    let plunge_feed = (feed * 4.0).round() / 10.0;
    let slot_feed = trim_plan.map_or(feed, |tp| tp.slot_feed);
    let pass1_slotted_first = trim_plan.is_some_and(|tp| tp.pass1_slotted_first);
    let pass1_slotted_last = trim_plan.is_some_and(|tp| tp.pass1_slotted_last);
    let has_trimmed_rim = trim_plan.is_some();
    let neg_long_trimmed = trim_plan.is_some_and(|tp| tp.neg_long_trimmed);
    let pos_long_trimmed = trim_plan.is_some_and(|tp| tp.pos_long_trimmed);
    let entry_air_lc = trim_plan.and_then(|tp| tp.entry_air_lc).or_else(|| {
        // Selective `face_mill` with `boundary:` whose X pass ends sit over uncut stock:
        // if the boundary reaches an open front/back stock edge in Y, drop to Z in 100% open air
        // outside that stock edge (keeping X strictly inside the boundary) so non-center-cutting
        // face mills never plunge vertically into solid material (`CNC-SIM04`).
        let (_bx0, _bx1, by0, by1) = boundary_bounds?;
        let first_cross = *pass_cross.first()?;
        let start_long = if trim_plan.is_some_and(|tp| tp.start_at_hi) { long_hi } else { long_lo };
        let (sx0, sy0) = make_xy(start_long, first_cross);
        let over_stock = sx0.abs() < sx * 0.5 + tr - 0.5 && sy0.abs() < sy * 0.5 + tr - 0.5;
        if !over_stock || along_y {
            return None;
        }
        let open_pos_y = by1 >= sy * 0.5 - 0.5;
        let open_neg_y = by0 <= -sy * 0.5 + 0.5;
        if open_pos_y && (first_cross >= 0.0 || !open_neg_y) {
            Some((start_long, sy * 0.5 + tr + 2.5))
        } else if open_neg_y {
            Some((start_long, -sy * 0.5 - tr - 2.5))
        } else {
            None
        }
    });
    let start_at_hi_init = trim_plan.is_some_and(|tp| tp.start_at_hi);

    moves.push(Move {
        kind: "rapid".into(),
        z: Some(retract_z),
        ..base.clone()
    });

    if is_one_way {
        let mut prev_z_top = from_z;
        for (lvl_idx, &z_next) in z_levels.iter().enumerate() {
            let safe_hop_z = if has_trimmed_rim {
                (from_z + clearance_z).max(clearance_z).min(retract_z)
            } else {
                (prev_z_top + clearance_z).max(clearance_z).min(retract_z)
            };
            let approach_z = (prev_z_top + clearance_z).max(clearance_z).min(retract_z);
            let (s_long, e_long) = if start_at_hi_init {
                (long_hi, long_lo)
            } else {
                (long_lo, long_hi)
            };
            for (idx, &cross) in pass_cross.iter().enumerate() {
                if lvl_idx > 0 || idx > 0 {
                    moves.push(Move {
                        kind: "rapid".into(),
                        z: Some(safe_hop_z),
                        ..base.clone()
                    });
                }
                let (sx_pos, sy_pos) = make_xy(s_long, cross);
                let (ex_pos, ey_pos) = make_xy(e_long, cross);
                let pass_feed = if idx == 0 && pass1_slotted_first { slot_feed } else { feed };
                if let Some((air_l, air_c)) = entry_air_lc {
                    // Drop in 100% open air outside stock edge, feed linearly into pass start.
                    let (ax, ay) = make_xy(air_l, air_c);
                    moves.push(Move {
                        kind: "rapid".into(),
                        x: Some(ax),
                        y: Some(ay),
                        ..base.clone()
                    });
                    if (lvl_idx == 0 && idx == 0) || approach_z < safe_hop_z - 1e-4 {
                        moves.push(Move {
                            kind: "rapid".into(),
                            z: Some(approach_z),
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
                    moves.push(Move {
                        kind: "linear".into(),
                        x: Some(sx_pos),
                        y: Some(sy_pos),
                        z: Some(z_next),
                        feed: Some(slot_feed),
                        feed_mode: Some("mm_min".into()),
                        ..base.clone()
                    });
                } else {
                    moves.push(Move {
                        kind: "rapid".into(),
                        x: Some(sx_pos),
                        y: Some(sy_pos),
                        ..base.clone()
                    });
                    if (lvl_idx == 0 && idx == 0) || approach_z < safe_hop_z - 1e-4 {
                        moves.push(Move {
                            kind: "rapid".into(),
                            z: Some(approach_z),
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
                moves.push(Move {
                    kind: "linear".into(),
                    x: Some(ex_pos),
                    y: Some(ey_pos),
                    z: Some(z_next),
                    feed: Some(pass_feed),
                    feed_mode: Some("mm_min".into()),
                    ..base.clone()
                });
            }
            if let Some(last_mv) = moves.last_mut() {
                last_mv.meta = json!({
                    "cad_event": {
                        "kind": "face",
                        "z_new": r2(z_next)
                    }
                });
            }
            prev_z_top = z_next;
        }
    } else if let Some((air_l, air_c)) = entry_air_lc {
        // Case C (Issue #41): Both feed ends trimmed inside stock.
        // On every Z-level, rapid to the nearest open-air perimeter point `(air_l, air_c)`,
        // drop to `z_next` in 100% open air, feed linearly along ONE short entry lane at
        // `slot_feed`, and zig-zag strictly inside the trimmed zone.
        let safe_hop_z = (from_z + clearance_z).max(clearance_z).min(retract_z);
        let (air_x, air_y) = make_xy(air_l, air_c);
        let start_long = if start_at_hi_init { long_hi } else { long_lo };
        let (entry_tx, entry_ty) = make_xy(start_long, pass_cross[0]);
        let mut prev_z_top = from_z;

        for (lvl_idx, &z_next) in z_levels.iter().enumerate() {
            if lvl_idx > 0 {
                moves.push(Move {
                    kind: "rapid".into(),
                    z: Some(safe_hop_z),
                    ..base.clone()
                });
            }
            moves.push(Move {
                kind: "rapid".into(),
                x: Some(air_x),
                y: Some(air_y),
                ..base.clone()
            });
            let approach_z = (prev_z_top + clearance_z).max(clearance_z).min(safe_hop_z);
            moves.push(Move {
                kind: "rapid".into(),
                z: Some(approach_z),
                ..base.clone()
            });
            moves.push(Move {
                kind: "linear".into(),
                z: Some(z_next),
                feed: Some(plunge_feed),
                feed_mode: Some("mm_min".into()),
                ..base.clone()
            });
            // Single linear entry lane from open air into the trimmed zone start corner
            moves.push(Move {
                kind: "linear".into(),
                x: Some(entry_tx),
                y: Some(entry_ty),
                z: Some(z_next),
                feed: Some(slot_feed),
                feed_mode: Some("mm_min".into()),
                ..base.clone()
            });

            let mut at_hi = start_at_hi_init;
            for (idx, &cross) in pass_cross.iter().enumerate() {
                if idx > 0 {
                    let cur_long = if at_hi { long_hi } else { long_lo };
                    let (step_x, step_y) = make_xy(cur_long, cross);
                    moves.push(Move {
                        kind: "linear".into(),
                        x: Some(step_x),
                        y: Some(step_y),
                        z: Some(z_next),
                        feed: Some(slot_feed),
                        feed_mode: Some("mm_min".into()),
                        ..base.clone()
                    });
                }
                at_hi = !at_hi;
                let target_long = if at_hi { long_hi } else { long_lo };
                let (cut_x, cut_y) = make_xy(target_long, cross);
                let pass_feed = if idx == 0 && pass1_slotted_first { slot_feed } else { feed };
                moves.push(Move {
                    kind: "linear".into(),
                    x: Some(cut_x),
                    y: Some(cut_y),
                    z: Some(z_next),
                    feed: Some(pass_feed),
                    feed_mode: Some("mm_min".into()),
                    ..base.clone()
                });
            }

            if let Some(last_mv) = moves.last_mut() {
                last_mv.meta = json!({
                    "cad_event": {
                        "kind": "face",
                        "z_new": r2(z_next)
                    }
                });
            }
            prev_z_top = z_next;
        }
    } else {
        // Default bidirectional zigzag with open-air Z-chaining (also handles Case A width-only
        // trim and Case B single-end length trim with open-air entry at the untrimmed end).
        let approach_z = (from_z + clearance_z).max(clearance_z).min(retract_z);
        let safe_hop_z = (from_z + clearance_z).max(clearance_z).min(retract_z);
        let mut at_hi = start_at_hi_init;
        let mut reverse_cross = false;
        let n_passes = pass_cross.len();
        let one_end_trimmed = neg_long_trimmed ^ pos_long_trimmed;
        let open_end_is_hi = neg_long_trimmed;

        for (lvl_idx, &z_next) in z_levels.iter().enumerate() {
            let first_cross = if reverse_cross {
                pass_cross[n_passes - 1]
            } else {
                pass_cross[0]
            };
            if lvl_idx == 0 {
                let start_long = if at_hi { long_hi } else { long_lo };
                let (sx_pos, sy_pos) = make_xy(start_long, first_cross);
                moves.push(Move {
                    kind: "rapid".into(),
                    x: Some(sx_pos),
                    y: Some(sy_pos),
                    ..base.clone()
                });
                moves.push(Move {
                    kind: "rapid".into(),
                    z: Some(approach_z),
                    ..base.clone()
                });
            } else if one_end_trimmed && at_hi != open_end_is_hi {
                // Ended on the trimmed interior end (odd pass count): retract above unfaced rim
                // and rapid back to the untrimmed open-air end before dropping to `z_next`!
                moves.push(Move {
                    kind: "rapid".into(),
                    z: Some(safe_hop_z),
                    ..base.clone()
                });
                at_hi = open_end_is_hi;
                let open_long = if at_hi { long_hi } else { long_lo };
                let (sx_pos, sy_pos) = make_xy(open_long, first_cross);
                moves.push(Move {
                    kind: "rapid".into(),
                    x: Some(sx_pos),
                    y: Some(sy_pos),
                    ..base.clone()
                });
                moves.push(Move {
                    kind: "rapid".into(),
                    z: Some(approach_z),
                    ..base.clone()
                });
            }
            // Feed directly down to z_next in 100% open air outside the stock edge
            moves.push(Move {
                kind: "linear".into(),
                z: Some(z_next),
                feed: Some(plunge_feed),
                feed_mode: Some("mm_min".into()),
                ..base.clone()
            });

            let pass0_slotted = if reverse_cross {
                pass1_slotted_last
            } else {
                pass1_slotted_first
            };
            for idx in 0..n_passes {
                let cross = if reverse_cross {
                    pass_cross[n_passes - 1 - idx]
                } else {
                    pass_cross[idx]
                };
                if idx > 0 {
                    let cur_long = if at_hi { long_hi } else { long_lo };
                    let (step_x, step_y) = make_xy(cur_long, cross);
                    let step_at_trimmed = (at_hi && pos_long_trimmed) || (!at_hi && neg_long_trimmed);
                    moves.push(Move {
                        kind: "linear".into(),
                        x: Some(step_x),
                        y: Some(step_y),
                        z: Some(z_next),
                        feed: Some(if step_at_trimmed { slot_feed } else { feed }),
                        feed_mode: Some("mm_min".into()),
                        ..base.clone()
                    });
                }
                at_hi = !at_hi;
                let target_long = if at_hi { long_hi } else { long_lo };
                let (cut_x, cut_y) = make_xy(target_long, cross);
                let pass_feed = if idx == 0 && pass0_slotted { slot_feed } else { feed };
                moves.push(Move {
                    kind: "linear".into(),
                    x: Some(cut_x),
                    y: Some(cut_y),
                    z: Some(z_next),
                    feed: Some(pass_feed),
                    feed_mode: Some("mm_min".into()),
                    ..base.clone()
                });
            }

            if let Some(last_mv) = moves.last_mut() {
                last_mv.meta = json!({
                    "cad_event": {
                        "kind": "face",
                        "z_new": r2(z_next)
                    }
                });
            }
            reverse_cross = !reverse_cross;
        }
    }

    moves.push(Move {
        kind: "rapid".into(),
        z: Some(retract_z),
        ..base.clone()
    });
}

/// Compiles a multi-stage split `pocket` or `rest_pocket` (`_ms_stage_mode == "split"`) for its
/// assigned stage `_ms_stage_index`, honoring active clamp + stepped tool-holder clearance,
/// blend overlap across stages, safe open/helical/ramp entries, and wall/island gouge safety.
#[allow(clippy::too_many_arguments)]
fn try_compile_multistage_split_pocket(
    prog: &ExpandedProgram,
    setup: &crate::expander::ExpandedSetup,
    op: &ExpandedOp,
    tool: &HashMap<String, EvalVal>,
    cont: &EvaluatedContour,
    island_contours: &[&EvaluatedContour],
    drilled_pilots: &[(f64, f64, f64, f64, f64)],
    tdia: f64,
    tr: f64,
    eff_inset: f64,
    z_top: f64,
    z_bottom: f64,
    target_bot: f64,
    step_down: f64,
    step_over_mm: f64,
    leave_w: f64,
    leave_f: f64,
    feed: f64,
    plunge_feed: f64,
    retract_z: f64,
    clearance_z: f64,
    cut_dir: &str,
    resolved_rpm: Option<f64>,
    entry_strategy: &EntryStrategy,
    use_helix: bool,
    req_helix_r: f64,
    helix_ramp_deg: f64,
    cad_boundary: Option<&serde_json::Value>,
    cad_islands: &[serde_json::Value],
    deepest_emitted_cut_z: &mut f64,
    base: &Move,
    moves: &mut Vec<Move>,
) -> bool {
    if op.fields.get("_ms_stage_mode").and_then(EvalVal::as_str) != Some("split") {
        return false;
    }
    let Some(s_idx) = op
        .fields
        .get("_ms_stage_index")
        .and_then(EvalVal::as_qty)
        .map(|q| q.value.round() as usize)
    else {
        return false;
    };
    let Some(cfg) = crate::workholding_stages::extract_stage_config_for_setup(setup) else {
        return false;
    };
    if s_idx >= cfg.stages.len() {
        return false;
    }
    let min_stage = op
        .fields
        .get("_ms_min_stage")
        .and_then(EvalVal::as_qty)
        .map(|q| q.value.round() as usize)
        .unwrap_or(0);
    let ms_emit_cad = op
        .fields
        .get("_ms_emit_cad")
        .and_then(EvalVal::as_bool)
        .unwrap_or(true);
    let face_plans = crate::workholding_stages::face_mill_plans_for_setup(prog, setup, &cfg);
    let plan = crate::workholding_stages::plan_pocket_stages(
        prog,
        op,
        &cfg,
        tool,
        cut_dir,
        min_stage,
        &face_plans,
    );

    let climb = cut_dir != "conventional";
    let det = op.transform.a * op.transform.d - op.transform.b * op.transform.c;
    let climb_ccw = climb ^ (det < 0.0);
    let concave_arc = if tr > 0.1 { Some((tr, climb_ccw)) } else { None };
    let mat_env = crate::turning_geom::material_cutting_envelope(&prog.material);

    match plan.kind {
        crate::workholding_stages::PocketSplitKind::Atomic(_) => false,

        crate::workholding_stages::PocketSplitKind::NarrowSlot { axis, stage_segs } => {
            let Some(segs) = stage_segs.get(s_idx) else {
                return true;
            };
            if segs.is_empty() {
                return true;
            }
            let moves_start = moves.len();
            let adaptive_cfg = if op.kind == "pocket" {
                crate::adaptive_mill::resolve_adaptive_config(
                    prog,
                    op,
                    tool,
                    tdia,
                    feed,
                    plunge_feed,
                    resolved_rpm,
                    mat_env.work_hardening,
                    false,
                    axis.r_peel >= 0.4,
                )
            } else {
                None
            };
            let cut_feed = adaptive_cfg.as_ref().map_or(feed, |c| c.linear_cut_feed);
            let step_s = adaptive_cfg
                .as_ref()
                .map_or(step_over_mm, |c| c.effective_ae_mm)
                .min(tdia * 0.25)
                .max(0.4);
            let peel_scale = (axis.r_peel / (axis.r_peel + tr)).clamp(0.25, 1.0);
            let peel_arc_feed = if peel_scale < 0.92 {
                let raw = (cut_feed * peel_scale) * 10.0;
                let capped = adaptive_cfg
                    .as_ref()
                    .map_or(raw.round() / 10.0, |c| (raw / 10.0).min(c.max_feed_mm_min));
                (capped * 10.0).round() / 10.0
            } else {
                cut_feed
            };
            let arc_kind = if climb_ccw { "arc_ccw" } else { "arc_cw" };
            let t_sign = if climb { 1.0 } else { -1.0 };
            let vx = -axis.uy;
            let vy = axis.ux;
            let to_world = |s: f64, t: f64| -> (f64, f64) {
                op.transform
                    .apply_xy(axis.cx + s * axis.ux + t * vx, axis.cy + s * axis.uy + t * vy)
            };
            let inv_tf = |p: (f64, f64)| -> (f64, f64) {
                let rx = p.0 - op.transform.tx;
                let ry = p.1 - op.transform.ty;
                if det.abs() < 1e-12 {
                    (rx, ry)
                } else {
                    (
                        (op.transform.d * rx - op.transform.b * ry) / det,
                        (-op.transform.c * rx + op.transform.a * ry) / det,
                    )
                }
            };
            let emit_return = |ms: &mut Vec<Move>,
                               from: (f64, f64),
                               to: (f64, f64),
                               z_next: f64,
                               z_cap: f64| {
                if (to.0 - from.0).hypot(to.1 - from.1) <= 1e-3 {
                    return;
                }
                if let Some(ref acfg) = adaptive_cfg {
                    crate::adaptive_mill::emit_micro_lift_return(
                        ms, base, from, to, z_next, z_cap, acfg,
                    );
                } else {
                    ms.push(Move {
                        kind: "linear".into(),
                        x: Some(to.0),
                        y: Some(to.1),
                        z: Some(z_next),
                        feed: Some(cut_feed),
                        feed_mode: Some("mm_min".into()),
                        ..base.clone()
                    });
                }
            };

            let build_clipped_wall_paths =
                |seg: &crate::workholding_stages::NarrowSlotStageSeg| -> Vec<ContourPath2D> {
                    let r = axis.r_peel;
                    if r <= 1e-3 {
                        return Vec::new();
                    }
                    let p_bl = to_world(seg.s_start, -r);
                    let p_br = to_world(seg.s_end, -r);
                    let p_tr = to_world(seg.s_end, r);
                    let p_tl = to_world(seg.s_start, r);
                    let c_neg = to_world(seg.s_start, 0.0);
                    let c_pos = to_world(seg.s_end, 0.0);

                    let raw = match (seg.has_neg_cap, seg.has_pos_cap) {
                        (true, true) => vec![ContourPath2D {
                            start: p_bl,
                            segs: vec![
                                PathSeg2D::Line { to: p_br },
                                PathSeg2D::Arc {
                                    to: p_tr,
                                    center: c_pos,
                                    ccw: climb_ccw,
                                },
                                PathSeg2D::Line { to: p_tl },
                                PathSeg2D::Arc {
                                    to: p_bl,
                                    center: c_neg,
                                    ccw: climb_ccw,
                                },
                            ],
                        }],
                        (true, false) => vec![ContourPath2D {
                            start: p_tr,
                            segs: vec![
                                PathSeg2D::Line { to: p_tl },
                                PathSeg2D::Arc {
                                    to: p_bl,
                                    center: c_neg,
                                    ccw: climb_ccw,
                                },
                                PathSeg2D::Line { to: p_br },
                            ],
                        }],
                        (false, true) => vec![ContourPath2D {
                            start: p_bl,
                            segs: vec![
                                PathSeg2D::Line { to: p_br },
                                PathSeg2D::Arc {
                                    to: p_tr,
                                    center: c_pos,
                                    ccw: climb_ccw,
                                },
                                PathSeg2D::Line { to: p_tl },
                            ],
                        }],
                        (false, false) => vec![
                            ContourPath2D {
                                start: p_bl,
                                segs: vec![PathSeg2D::Line { to: p_br }],
                            },
                            ContourPath2D {
                                start: p_tr,
                                segs: vec![PathSeg2D::Line { to: p_tl }],
                            },
                        ],
                    };
                    if climb {
                        raw
                    } else {
                        raw.into_iter().map(|p| p.reversed()).collect()
                    }
                };

            let safe_slot_link_z = (z_top + clearance_z).max(clearance_z).min(retract_z);
            let mut z_cur = z_top;
            let mut first_slot_z = true;
            while z_cur > target_bot + 1e-6 {
                let z_next = (z_cur - step_down).max(target_bot);
                let entry_z_top = z_cur.max(*deepest_emitted_cut_z);
                let z_cap = (entry_z_top + clearance_z).min(retract_z);

                for (seg_idx, seg) in segs.iter().enumerate() {
                    let ret_z = if first_slot_z || segs.len() > 1 || seg_idx > 0 {
                        retract_z
                    } else {
                        safe_slot_link_z
                    };
                    first_slot_z = false;
                    moves.push(Move {
                        kind: "rapid".into(),
                        z: Some(ret_z),
                        ..base.clone()
                    });

                    if axis.r_peel >= 0.4 {
                        // Pick entry position along centerline inside [seg.s_start, seg.s_end]
                        let mut s_entry = seg.entry_s.clamp(seg.s_start, seg.s_end);
                        let mut pilot_dia: Option<f64> = None;
                        if !seg.entry_in_cleared {
                            for &(px, py, pdia, pz_top, pz_bot) in drilled_pilots {
                                if pz_top < z_cur - 0.1 || pz_bot > z_next + 0.1 || pdia < tdia * 0.5
                                {
                                    continue;
                                }
                                let (lx, ly) = inv_tf((px, py));
                                let s_p = (lx - axis.cx) * axis.ux + (ly - axis.cy) * axis.uy;
                                let t_p = (lx - axis.cx) * vx + (ly - axis.cy) * vy;
                                if t_p.abs() <= 0.35
                                    && s_p >= seg.s_start - 0.1
                                    && s_p <= seg.s_end + 0.1
                                    && pilot_dia.is_none_or(|d| pdia > d)
                                {
                                    s_entry = s_p.clamp(seg.s_start, seg.s_end);
                                    pilot_dia = Some(pdia);
                                }
                            }
                        }

                        // 1. Clean helical or open-cavity entry at (s_entry, 0)
                        let entry_c = to_world(s_entry, 0.0);
                        let mut opened_r = 0.0f64;
                        let direct_open_entry = seg.entry_in_cleared
                            || pilot_dia.is_some_and(|d| d >= tdia + 0.1);
                        if !direct_open_entry && use_helix && req_helix_r > 0.2 {
                            let hr = if let Some(pdia) = pilot_dia.filter(|&d| d >= tdia + 0.5) {
                                let inside_p = ((pdia - tdia) * 0.5 - 0.05).max(0.0);
                                if inside_p > 0.2 {
                                    req_helix_r.min(inside_p).min(axis.r_peel - 0.05)
                                } else {
                                    req_helix_r.min(axis.r_peel - 0.05)
                                }
                            } else {
                                req_helix_r.min(axis.r_peel - 0.05)
                            };
                            let eff_ramp_deg = if pilot_dia.is_some_and(|d| d >= tdia * 0.65) {
                                helix_ramp_deg.max(8.0).min(12.0)
                            } else {
                                helix_ramp_deg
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
                                    eff_ramp_deg,
                                    plunge_feed,
                                );
                                opened_r = hr;
                            } else {
                                moves.push(Move {
                                    kind: "rapid".into(),
                                    x: Some(entry_c.0),
                                    y: Some(entry_c.1),
                                    ..base.clone()
                                });
                                moves.push(Move {
                                    kind: "rapid".into(),
                                    z: Some(crate::cycle_opt::live_z_approach(
                                        entry_z_top,
                                        z_top.max(*deepest_emitted_cut_z),
                                        clearance_z,
                                        retract_z,
                                    )),
                                    ..base.clone()
                                });
                                moves.push(Move {
                                    kind: "linear".into(),
                                    z: Some(z_next),
                                    feed: Some(plunge_feed),
                                    feed_mode: Some("mm_min".into()),
                                    ..base.clone()
                                });
                            }
                        } else {
                            moves.push(Move {
                                kind: "rapid".into(),
                                x: Some(entry_c.0),
                                y: Some(entry_c.1),
                                ..base.clone()
                            });
                            moves.push(Move {
                                kind: "rapid".into(),
                                z: Some(crate::cycle_opt::live_z_approach(
                                    entry_z_top,
                                    z_top.max(*deepest_emitted_cut_z),
                                    clearance_z,
                                    retract_z,
                                )),
                                ..base.clone()
                            });
                            moves.push(Move {
                                kind: "linear".into(),
                                z: Some(z_next),
                                feed: Some(plunge_feed),
                                feed_mode: Some("mm_min".into()),
                                ..base.clone()
                            });
                        }

                        // 2. Concentrically open entry circle up to r_peel
                        let mut cur_r = (opened_r + step_s).min(axis.r_peel);
                        loop {
                            let r_scale = (cur_r / (cur_r + tr)).clamp(0.25, 1.0);
                            let r_feed = if r_scale < 0.92 {
                                let raw = cut_feed * r_scale;
                                let capped = adaptive_cfg
                                    .as_ref()
                                    .map_or(raw, |c| raw.min(c.max_feed_mm_min));
                                (capped * 10.0).round() / 10.0
                            } else {
                                cut_feed
                            };
                            let p_neg = to_world(s_entry, -cur_r * t_sign);
                            let p_pos = to_world(s_entry, cur_r * t_sign);
                            moves.push(Move {
                                kind: "linear".into(),
                                x: Some(p_neg.0),
                                y: Some(p_neg.1),
                                z: Some(z_next),
                                feed: Some(r_feed),
                                feed_mode: Some("mm_min".into()),
                                ..base.clone()
                            });
                            moves.push(Move {
                                kind: arc_kind.into(),
                                x: Some(p_pos.0),
                                y: Some(p_pos.1),
                                z: Some(z_next),
                                i: Some(entry_c.0 - p_neg.0),
                                j: Some(entry_c.1 - p_neg.1),
                                feed: Some(r_feed),
                                feed_mode: Some("mm_min".into()),
                                ..base.clone()
                            });
                            moves.push(Move {
                                kind: arc_kind.into(),
                                x: Some(p_neg.0),
                                y: Some(p_neg.1),
                                z: Some(z_next),
                                i: Some(entry_c.0 - p_pos.0),
                                j: Some(entry_c.1 - p_pos.1),
                                feed: Some(r_feed),
                                feed_mode: Some("mm_min".into()),
                                ..base.clone()
                            });
                            if cur_r >= axis.r_peel - 1e-4 {
                                break;
                            }
                            cur_r = (cur_r + step_s).min(axis.r_peel);
                        }
                        let mut cur_pos = to_world(s_entry, -axis.r_peel * t_sign);

                        // 3. Peel +u side (s_entry -> seg.s_end)
                        let mut s_prev = s_entry;
                        while s_prev < seg.s_end - 1e-4 {
                            let s_next = (s_prev + step_s).min(seg.s_end);
                            let p_back = to_world(s_prev, -axis.r_peel * t_sign);
                            emit_return(moves, cur_pos, p_back, z_next, z_cap);
                            let p_start = to_world(s_next, -axis.r_peel * t_sign);
                            let p_end = to_world(s_next, axis.r_peel * t_sign);
                            let p_ctr = to_world(s_next, 0.0);
                            moves.push(Move {
                                kind: "linear".into(),
                                x: Some(p_start.0),
                                y: Some(p_start.1),
                                z: Some(z_next),
                                feed: Some(peel_arc_feed),
                                feed_mode: Some("mm_min".into()),
                                ..base.clone()
                            });
                            moves.push(Move {
                                kind: arc_kind.into(),
                                x: Some(p_end.0),
                                y: Some(p_end.1),
                                z: Some(z_next),
                                i: Some(p_ctr.0 - p_start.0),
                                j: Some(p_ctr.1 - p_start.1),
                                feed: Some(peel_arc_feed),
                                feed_mode: Some("mm_min".into()),
                                ..base.clone()
                            });
                            cur_pos = p_end;
                            s_prev = s_next;
                        }

                        // 4. Peel -u side (s_entry -> seg.s_start)
                        if s_entry > seg.s_start + 1e-4 {
                            let p_mid = to_world(s_prev, 0.0);
                            emit_return(moves, cur_pos, p_mid, z_next, z_cap);
                            emit_return(moves, p_mid, entry_c, z_next, z_cap);
                            cur_pos = entry_c;
                            let mut s_prev_n = s_entry;
                            while s_prev_n > seg.s_start + 1e-4 {
                                let s_next_n = (s_prev_n - step_s).max(seg.s_start);
                                let p_back = to_world(s_prev_n, axis.r_peel * t_sign);
                                emit_return(moves, cur_pos, p_back, z_next, z_cap);
                                let p_start = to_world(s_next_n, axis.r_peel * t_sign);
                                let p_end = to_world(s_next_n, -axis.r_peel * t_sign);
                                let p_ctr = to_world(s_next_n, 0.0);
                                moves.push(Move {
                                    kind: "linear".into(),
                                    x: Some(p_start.0),
                                    y: Some(p_start.1),
                                    z: Some(z_next),
                                    feed: Some(peel_arc_feed),
                                    feed_mode: Some("mm_min".into()),
                                    ..base.clone()
                                });
                                moves.push(Move {
                                    kind: arc_kind.into(),
                                    x: Some(p_end.0),
                                    y: Some(p_end.1),
                                    z: Some(z_next),
                                    i: Some(p_ctr.0 - p_start.0),
                                    j: Some(p_ctr.1 - p_start.1),
                                    feed: Some(peel_arc_feed),
                                    feed_mode: Some("mm_min".into()),
                                    ..base.clone()
                                });
                                cur_pos = p_end;
                                s_prev_n = s_next_n;
                            }
                        }

                        // 5. Clipped perimeter wall cleanup pass for [seg.s_start, seg.s_end]
                        for wp in build_clipped_wall_paths(seg) {
                            emit_return(moves, cur_pos, wp.start, z_next, z_cap);
                            emit_contour_path_moves_scaled(
                                moves,
                                &wp,
                                z_next,
                                cut_feed,
                                concave_arc,
                                base,
                            );
                            cur_pos = wp.end();
                        }
                    } else {
                        // Ultra-narrow slot (tool diameter ≈ slot width): one-way centerline cut + clipped wall pass
                        let p0 = to_world(seg.s_start, 0.0);
                        let p1 = to_world(seg.s_end, 0.0);
                        let wall_paths = build_clipped_wall_paths(seg);
                        let prefer_end_at_p1 = wall_paths.first().is_none_or(|wp| {
                            let wp_p0 = (wp.start.0 - p0.0).hypot(wp.start.1 - p0.1);
                            let wp_p1 = (wp.start.0 - p1.0).hypot(wp.start.1 - p1.1);
                            wp_p1 <= wp_p0
                        });
                        let entry_pos = if !seg.entry_in_cleared {
                            let (p_enter, p_far) = if prefer_end_at_p1 { (p0, p1) } else { (p1, p0) };
                            if let EntryStrategy::Ramp { angle_deg } = *entry_strategy {
                                emit_zigzag_ramp(
                                    moves,
                                    base,
                                    p_enter,
                                    p_far,
                                    entry_z_top,
                                    z_next,
                                    clearance_z,
                                    angle_deg,
                                    plunge_feed,
                                    cut_feed,
                                );
                            } else {
                                moves.push(Move {
                                    kind: "rapid".into(),
                                    x: Some(p_enter.0),
                                    y: Some(p_enter.1),
                                    ..base.clone()
                                });
                                moves.push(Move {
                                    kind: "rapid".into(),
                                    z: Some(crate::cycle_opt::live_z_approach(
                                        entry_z_top,
                                        z_top.max(*deepest_emitted_cut_z),
                                        clearance_z,
                                        retract_z,
                                    )),
                                    ..base.clone()
                                });
                                moves.push(Move {
                                    kind: "linear".into(),
                                    z: Some(z_next),
                                    feed: Some(plunge_feed),
                                    feed_mode: Some("mm_min".into()),
                                    ..base.clone()
                                });
                            }
                            p_enter
                        } else {
                            let pe = to_world(seg.entry_s, 0.0);
                            moves.push(Move {
                                kind: "rapid".into(),
                                x: Some(pe.0),
                                y: Some(pe.1),
                                ..base.clone()
                            });
                            moves.push(Move {
                                kind: "rapid".into(),
                                z: Some(crate::cycle_opt::live_z_approach(
                                    entry_z_top,
                                    z_top.max(*deepest_emitted_cut_z),
                                    clearance_z,
                                    retract_z,
                                )),
                                ..base.clone()
                            });
                            moves.push(Move {
                                kind: "linear".into(),
                                z: Some(z_next),
                                feed: Some(plunge_feed),
                                feed_mode: Some("mm_min".into()),
                                ..base.clone()
                            });
                            pe
                        };
                        let mut cur_pos = entry_pos;
                        let d_to_p0 = (p0.0 - cur_pos.0).hypot(p0.1 - cur_pos.1);
                        let d_to_p1 = (p1.0 - cur_pos.0).hypot(p1.1 - cur_pos.1);
                        let mut emit_cl_to = |target: (f64, f64), cur: &mut (f64, f64)| {
                            if (target.0 - cur.0).hypot(target.1 - cur.1) > 1e-3 {
                                moves.push(Move {
                                    kind: "linear".into(),
                                    x: Some(target.0),
                                    y: Some(target.1),
                                    z: Some(z_next),
                                    feed: Some(cut_feed),
                                    feed_mode: Some("mm_min".into()),
                                    ..base.clone()
                                });
                                *cur = target;
                            }
                        };
                        if d_to_p0 <= 1e-3 {
                            // Entered at s_start: single one-way centerline pass p0 -> p1 (no air backtrack)
                            emit_cl_to(p1, &mut cur_pos);
                        } else if d_to_p1 <= 1e-3 {
                            // Entered at s_end: single one-way centerline pass p1 -> p0 (no air backtrack)
                            emit_cl_to(p0, &mut cur_pos);
                        } else if prefer_end_at_p1 {
                            emit_cl_to(p0, &mut cur_pos);
                            emit_cl_to(p1, &mut cur_pos);
                        } else {
                            emit_cl_to(p1, &mut cur_pos);
                            emit_cl_to(p0, &mut cur_pos);
                        }
                        for wp in wall_paths {
                            let wp_aligned = if seg.has_neg_cap && seg.has_pos_cap {
                                wp.starting_nearest(cur_pos)
                            } else {
                                wp
                            };
                            emit_return(moves, cur_pos, wp_aligned.start, z_next, z_cap);
                            emit_contour_path_moves_scaled(
                                moves,
                                &wp_aligned,
                                z_next,
                                cut_feed,
                                concave_arc,
                                base,
                            );
                            cur_pos = wp_aligned.end();
                        }
                    }

                    let end_slot_z = if segs.len() == 1 && z_next > target_bot + 1e-6 {
                        safe_slot_link_z
                    } else {
                        retract_z
                    };
                    moves.push(Move {
                        kind: "rapid".into(),
                        z: Some(end_slot_z),
                        ..base.clone()
                    });
                }

                if ms_emit_cad {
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
                }
                *deepest_emitted_cut_z = deepest_emitted_cut_z.min(z_next);
                z_cur = z_next;
            }

            if adaptive_cfg.is_some() {
                for mv in &mut moves[moves_start..] {
                    if matches!(mv.kind.as_str(), "linear" | "arc_cw" | "arc_ccw") {
                        let mut obj = match std::mem::take(&mut mv.meta) {
                            serde_json::Value::Object(m) => m,
                            _ => serde_json::Map::new(),
                        };
                        obj.insert("adaptive_rough".into(), json!(true));
                        mv.meta = serde_json::Value::Object(obj);
                    }
                }
            }
            true
        }

        crate::workholding_stages::PocketSplitKind::General2D { stage_regions } => {
            let Some(reg) = stage_regions.get(s_idx) else {
                return true;
            };
            if reg.raster_segs.is_empty()
                && reg.wall_paths.is_empty()
                && reg.island_paths.is_empty()
            {
                return true;
            }
            let stage = &cfg.stages[s_idx];
            let island_insets: Vec<(&EvaluatedContour, f64)> = island_contours
                .iter()
                .map(|ic| {
                    let exp = if contour_is_pre_offset(ic) {
                        0.0
                    } else {
                        tr + leave_w
                    };
                    (*ic, exp)
                })
                .collect();
            let link_inside_pocket = |a: (f64, f64), b: (f64, f64)| -> bool {
                let d = (b.0 - a.0).hypot(b.1 - a.1);
                let steps = ((d / 1.5).ceil() as usize).clamp(2, 40);
                for k in 0..=steps {
                    let t = (k as f64) / (steps as f64);
                    let px = a.0 + (b.0 - a.0) * t;
                    let py = a.1 + (b.1 - a.1) * t;
                    let Some(sd) = crate::gouge_verify::signed_dist_contour((px, py), cont, &op.transform)
                    else {
                        return false;
                    };
                    if sd < eff_inset - 1e-3 {
                        return false;
                    }
                    for &(ic, exp) in &island_insets {
                        if let Some(sdi) =
                            crate::gouge_verify::signed_dist_contour((px, py), ic, &op.transform)
                        {
                            if (-sdi) < exp - 1e-3 {
                                return false;
                            }
                        }
                    }
                }
                true
            };

            let mut z_cur = z_top;
            while z_cur > target_bot + 1e-6 {
                let z_next = (z_cur - step_down).max(target_bot);
                let entry_z_top = z_cur.max(*deepest_emitted_cut_z);
                moves.push(Move {
                    kind: "rapid".into(),
                    z: Some(retract_z),
                    ..base.clone()
                });

                let mut cur_world: Option<(f64, f64)> = None;
                if op.kind != "rest_pocket" {
                    if let Some(((ex, ey), avail_r, in_clr)) = reg.entry_spot {
                        if !in_clr && use_helix && req_helix_r > 0.2 {
                            let hr = req_helix_r.min(avail_r - 0.05);
                            if hr > 0.2 {
                                emit_helix_entry(
                                    moves,
                                    base,
                                    (ex + hr, ey),
                                    (ex, ey),
                                    entry_z_top,
                                    z_next,
                                    clearance_z,
                                    helix_ramp_deg,
                                    plunge_feed,
                                );
                                cur_world = Some((ex + hr, ey));
                            }
                        }
                    }
                }

                for &(w0, w1, starts_in_cleared) in &reg.raster_segs {
                    let can_link = cur_world.is_some_and(|prev| {
                        let d = (w0.0 - prev.0).hypot(w0.1 - prev.1);
                        d <= step_over_mm * 2.5
                            && crate::workholding_stages::segment_clear_of_stage(
                                prev.0,
                                prev.1,
                                w0.0,
                                w0.1,
                                stage,
                                tool,
                                z_bottom,
                                cfg.clamp_clearance_mm,
                            )
                            && link_inside_pocket(prev, w0)
                    });
                    if can_link {
                        moves.push(Move {
                            kind: "linear".into(),
                            x: Some(w0.0),
                            y: Some(w0.1),
                            z: Some(z_next),
                            feed: Some(feed),
                            feed_mode: Some("mm_min".into()),
                            ..base.clone()
                        });
                    } else {
                        if cur_world.is_some() {
                            moves.push(Move {
                                kind: "rapid".into(),
                                z: Some(retract_z),
                                ..base.clone()
                            });
                        }
                        if !starts_in_cleared {
                            if let EntryStrategy::Ramp { angle_deg } = *entry_strategy {
                                emit_zigzag_ramp(
                                    moves,
                                    base,
                                    w0,
                                    w1,
                                    entry_z_top,
                                    z_next,
                                    clearance_z,
                                    angle_deg,
                                    plunge_feed,
                                    feed,
                                );
                            } else {
                                moves.push(Move {
                                    kind: "rapid".into(),
                                    x: Some(w0.0),
                                    y: Some(w0.1),
                                    ..base.clone()
                                });
                                moves.push(Move {
                                    kind: "rapid".into(),
                                    z: Some(crate::cycle_opt::live_z_approach(
                                        entry_z_top,
                                        z_top.max(*deepest_emitted_cut_z),
                                        clearance_z,
                                        retract_z,
                                    )),
                                    ..base.clone()
                                });
                                moves.push(Move {
                                    kind: "linear".into(),
                                    z: Some(z_next),
                                    feed: Some(plunge_feed),
                                    feed_mode: Some("mm_min".into()),
                                    ..base.clone()
                                });
                            }
                        } else {
                            moves.push(Move {
                                kind: "rapid".into(),
                                x: Some(w0.0),
                                y: Some(w0.1),
                                ..base.clone()
                            });
                            moves.push(Move {
                                kind: "rapid".into(),
                                z: Some(crate::cycle_opt::live_z_approach(
                                    entry_z_top,
                                    z_top.max(*deepest_emitted_cut_z),
                                    clearance_z,
                                    retract_z,
                                )),
                                ..base.clone()
                            });
                            moves.push(Move {
                                kind: "linear".into(),
                                z: Some(z_next),
                                feed: Some(plunge_feed),
                                feed_mode: Some("mm_min".into()),
                                ..base.clone()
                            });
                        }
                    }
                    moves.push(Move {
                        kind: "linear".into(),
                        x: Some(w1.0),
                        y: Some(w1.1),
                        z: Some(z_next),
                        feed: Some(feed),
                        feed_mode: Some("mm_min".into()),
                        ..base.clone()
                    });
                    cur_world = Some(w1);
                }

                for (wp, _) in &reg.wall_paths {
                    moves.push(Move {
                        kind: "rapid".into(),
                        z: Some(retract_z),
                        ..base.clone()
                    });
                    moves.push(Move {
                        kind: "rapid".into(),
                        x: Some(wp.start.0),
                        y: Some(wp.start.1),
                        ..base.clone()
                    });
                    moves.push(Move {
                        kind: "rapid".into(),
                        z: Some(crate::cycle_opt::live_z_approach(
                            entry_z_top,
                            z_top.max(*deepest_emitted_cut_z),
                            clearance_z,
                            retract_z,
                        )),
                        ..base.clone()
                    });
                    moves.push(Move {
                        kind: "linear".into(),
                        z: Some(z_next),
                        feed: Some(plunge_feed),
                        feed_mode: Some("mm_min".into()),
                        ..base.clone()
                    });
                    emit_contour_path_moves_scaled(moves, wp, z_next, feed, concave_arc, base);
                }

                for (ipath, _) in &reg.island_paths {
                    moves.push(Move {
                        kind: "rapid".into(),
                        z: Some(retract_z),
                        ..base.clone()
                    });
                    moves.push(Move {
                        kind: "rapid".into(),
                        x: Some(ipath.start.0),
                        y: Some(ipath.start.1),
                        ..base.clone()
                    });
                    moves.push(Move {
                        kind: "rapid".into(),
                        z: Some(crate::cycle_opt::live_z_approach(
                            entry_z_top,
                            z_top.max(*deepest_emitted_cut_z),
                            clearance_z,
                            retract_z,
                        )),
                        ..base.clone()
                    });
                    moves.push(Move {
                        kind: "linear".into(),
                        z: Some(z_next),
                        feed: Some(plunge_feed),
                        feed_mode: Some("mm_min".into()),
                        ..base.clone()
                    });
                    emit_contour_path_moves(moves, ipath, z_next, feed, base);
                }

                if ms_emit_cad {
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
                }

                moves.push(Move {
                    kind: "rapid".into(),
                    z: Some(retract_z),
                    ..base.clone()
                });
                *deepest_emitted_cut_z = deepest_emitted_cut_z.min(z_next);
                z_cur = z_next;
            }
            true
        }
    }
}

#[cfg(test)]
mod issue18_mill3_tests {
    use crate::diagnostics::ValidationReport;
    use crate::expander::expand_program;
    use crate::parser::parse;
    use crate::{compile_program_full, CompiledGcode};

    fn gcode_text(gc: &CompiledGcode) -> String {
        match gc {
            CompiledGcode::Single(s) => s.clone(),
            CompiledGcode::Setups(m) => m.values().cloned().collect::<Vec<_>>().join("\n"),
        }
    }

    fn mill3_wrap(body: &str) -> String {
        format!(
            r#"clearnc v1
program "Issue18_Mill3" {{
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
}}
stock {{ form: block, size: (100mm, 80mm, 25mm) }}
tools {{
  tool em12  {{ type: flat_end_mill, dia: 12mm, flutes: 3, flute_len: 26mm, reach: 42mm, center_cutting: true }}
  tool ball6 {{ type: ball_end_mill, dia: 6mm, flutes: 2, flute_len: 18mm, reach: 35mm, center_cutting: true }}
  tool d68   {{ type: twist_drill, dia: 6.8mm, max_depth: 40mm }}
  tool tapm8 {{ type: rigid_tap, spec: "M8x1.25", lead_threads: 2.5, max_depth: 25mm }}
}}
contour pk {{ rect center: (0mm, 0mm), size: (50mm, 36mm), corner_rad: 8mm }}
contour big {{ circle center: (0mm, 0mm), dia: 90mm }}
setup "Op1" (axis: +Z) {{
  workholding {{ type: vise, grip_z: 5mm, jaw_top_z: -20mm }}
  datum {{ x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }}
  safety {{ retract_z: 35mm, clearance_z: 2mm, cut_direction: climb }}
  step "s1" {{
    {body}
  }}
}}
"#
        )
    }

    #[test]
    fn bug3_level_rough_and_surface_finish_emit_real_multipass_toolpaths() {
        let lr_src = mill3_wrap(
            "level_rough { tool: em12, boundary: pk, z_top: 0mm, z_bottom: -8mm, step_down: 2mm, speed: 6000 rpm, feed: 600 mm/min }",
        );
        let lr = compile_program_full(&lr_src, Some("fanuc_mill"), None, None, Some(false), Some("standard"));
        assert!(lr.ok, "level_rough failed:\n{}", lr.validation.format_human());
        let gv = lr.gcode_verification.as_ref().expect("gv");
        assert!(gv.ok && gv.sim_collisions_total == 0 && gv.part_gouges_total == 0, "level_rough gv: {:?}", gv.issues);
        let moves = &lr.motion_plan.as_ref().unwrap().setups[0].moves;
        let cut_moves: Vec<_> = moves.iter().filter(|m| m.op_kind == "level_rough" && matches!(m.kind.as_str(), "linear" | "arc_cw" | "arc_ccw")).collect();
        assert!(cut_moves.len() >= 20, "level_rough must emit multi-pass clearing, got {} cut moves", cut_moves.len());
        // Must hit all 4 Z levels: -2, -4, -6, -8
        for z_exp in [-2.0f64, -4.0, -6.0, -8.0] {
            assert!(
                cut_moves.iter().any(|m| m.z.is_some_and(|z| (z - z_exp).abs() < 1e-3)),
                "level_rough missing Z level {z_exp}"
            );
        }

        let sf_src = mill3_wrap(
            "surface_finish { tool: ball6, boundary: pk, z_top: 0mm, z_bottom: -8mm, scallop: 0.05mm, speed: 9000 rpm, feed: 900 mm/min }",
        );
        let sf = compile_program_full(&sf_src, Some("fanuc_mill"), None, None, Some(false), Some("standard"));
        assert!(sf.ok, "surface_finish failed:\n{}", sf.validation.format_human());
        let sf_gv = sf.gcode_verification.as_ref().expect("gv");
        assert!(sf_gv.ok && sf_gv.sim_collisions_total == 0 && sf_gv.part_gouges_total == 0, "surface_finish gv: {:?}", sf_gv.issues);
        let sf_moves = &sf.motion_plan.as_ref().unwrap().setups[0].moves;
        let sf_cuts = sf_moves.iter().filter(|m| m.op_kind == "surface_finish" && matches!(m.kind.as_str(), "linear" | "arc_cw" | "arc_ccw")).count();
        assert!(sf_cuts >= 15, "surface_finish must emit fine raster passes, got {sf_cuts} cut moves");
    }

    #[test]
    fn bug4_tap_surface_speed_m_per_min_uses_resolved_rpm_across_dialects() {
        let src = mill3_wrap(
            r#"drill { tool: d68, at: [(20mm, 10mm)], z_top: 0mm, depth: 20mm, peck: 5mm, speed: 3000 rpm, feed: 300 mm/min }
            tap { tool: tapm8, at: [(20mm, 10mm)], z_top: 0mm, depth: 12mm, speed: 10 m/min }"#,
        );
        // M8x1.25 at 10 m/min => 1000 * 10 / (PI * 8) = 398 rpm; F = 398 * 1.25 = 497.5 mm/min
        for (ctrl, expect_snippets, forbid_snippets) in [
            ("fanuc_mill", vec!["S398 M03", "M29 S398", "F497.5"], vec!["M29 S10", "F12.5"]),
            ("siemens_828d_mill", vec!["S398 M03", "CYCLE84(", "1.25, 0., 398., 398.)"], vec!["10., 10.)"]),
            ("brother_speedio_s700xd1", vec!["S398 M03", "G99 G77 Z-12. R2. I1.25 S398"], vec!["M29 ", "F497.5", "S10"]),
            ("okuma_genos_m560v", vec!["S398 M03", "G284 Z-12. R2. F497.5 M53"], vec!["F12.5", "S10"]),
            ("mitsubishi_m80", vec!["S398 M03", ",R1 S398 ,S398"], vec!["S10"]),
            ("makino_a51nx", vec!["S398 M03", "M29 S398", "F497.5"], vec!["M29 S10", "F12.5"]),
        ] {
            let res = compile_program_full(&src, Some(ctrl), None, None, Some(false), Some("standard"));
            assert!(res.ok, "{ctrl} compile failed:\n{}", res.validation.format_human());
            let nc = gcode_text(res.gcode.as_ref().unwrap());
            for s in expect_snippets {
                assert!(nc.contains(s), "{ctrl}: expected `{s}` in G-code:\n{nc}");
            }
            for f in forbid_snippets {
                assert!(!nc.contains(f), "{ctrl}: forbidden `{f}` appeared in G-code:\n{nc}");
            }
        }
    }

    #[test]
    fn bug5_unitless_speed_never_explodes_into_surface_speed_in_compiler() {
        let src = mill3_wrap(
            "drill { tool: d68, at: [(20mm, 10mm)], z_top: 0mm, depth: 10mm, speed: 8000, feed: 300 mm/min }",
        );
        let ast = parse(&src).expect("parse");
        let mut rep = ValidationReport::default();
        let prog = expand_program(&ast, &mut rep);
        let plan = super::compile_mill3(&prog);
        let sp = plan.setups[0]
            .moves
            .iter()
            .find(|m| m.kind == "spindle" && m.spindle_rpm.is_some())
            .and_then(|m| m.spindle_rpm)
            .expect("spindle move");
        assert!((sp - 8000.0).abs() < 1e-6, "unitless speed 8000 must stay 8000 RPM, got {sp}");
    }

    #[test]
    fn bug20_compiler_guards_swallowed_pocket_and_slot_contour_fit() {
        // Slot referencing a contour by `path: pk` with fitting cutter (em12) emits valid inside slot cut.
        let good_slot = mill3_wrap(
            "slot { tool: em12, path: pk, z_top: 0mm, z_bottom: -2mm, step_down: 1mm, entry: plunge, speed: 6000 rpm, feed: 600 mm/min }",
        );
        let ast = parse(&good_slot).expect("parse");
        let mut rep = ValidationReport::default();
        let prog = expand_program(&ast, &mut rep);
        let plan = super::compile_mill3(&prog);
        let cuts = plan.setups[0].moves.iter().filter(|m| m.op_kind == "slot" && matches!(m.kind.as_str(), "linear" | "arc_cw" | "arc_ccw")).count();
        assert!(cuts >= 4, "valid slot with contour path should emit cuts, got {cuts}");

        // Island larger than pocket emits zero bogus island-gouging cuts even if compiler called directly.
        let swallowed = mill3_wrap(
            "pocket { tool: em12, boundary: pk, islands: [big], z_top: 0mm, z_bottom: -8mm, step_down: 4mm, step_over: 45%, speed: 6000 rpm, feed: 600 mm/min }",
        );
        let ast2 = parse(&swallowed).expect("parse");
        let mut rep2 = ValidationReport::default();
        let prog2 = expand_program(&ast2, &mut rep2);
        let plan2 = super::compile_mill3(&prog2);
        let bad_cuts = plan2.setups[0].moves.iter().filter(|m| m.op_kind == "pocket" && matches!(m.kind.as_str(), "linear" | "arc_cw" | "arc_ccw")).count();
        assert_eq!(bad_cuts, 0, "island larger than pocket must emit 0 cuts");
    }

    #[test]
    fn issue19_block_stock_slots_emit_progressive_cad_pocket_events() {
        let src = r#"clearnc v1
program "Slot_CAD_Repro" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
}
stock { form: block, size: (120mm, 100mm, 20mm) }
tools {
  tool em8 { type: flat_end_mill, dia: 8mm, flutes: 3, flute_len: 24mm, reach: 35mm, center_cutting: true }
}
contour slot_cont { slot from: (10mm, -28mm), to: (38mm, -28mm), width: 10mm }
contour poly_cont { polygon points: [(10mm, 2mm), (40mm, 2mm), (40mm, 18mm), (10mm, 18mm)] }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 5mm, jaw_top_z: -15mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "X slot" {
    slot { tool: em8, path: line from (-40mm, 30mm) to (0mm, 30mm), width: 8mm, z_top: 0mm, z_bottom: -6mm, step_down: 2mm, speed: 3000 rpm, feed: 200 mm/min, coolant: flood }
  }
  step "Y slot" {
    slot { tool: em8, path: line from (-40mm, -30mm) to (-40mm, 10mm), width: 8mm, z_top: 0mm, z_bottom: -6mm, step_down: 2mm, speed: 3000 rpm, feed: 200 mm/min, coolant: flood }
  }
  step "Diagonal slot" {
    slot { tool: em8, path: line from (-20mm, -25mm) to (0mm, -5mm), width: 10mm, z_top: 0mm, z_bottom: -4mm, step_down: 2mm, speed: 3000 rpm, feed: 200 mm/min, coolant: flood }
  }
  step "Contour slot" {
    slot { tool: em8, path: slot_cont, z_top: 0mm, z_bottom: -4mm, step_down: 2mm, speed: 3000 rpm, feed: 200 mm/min, coolant: flood }
  }
  step "Polygon contour slot" {
    slot { tool: em8, boundary: poly_cont, z_top: 0mm, z_bottom: -4mm, step_down: 2mm, speed: 3000 rpm, feed: 200 mm/min, coolant: flood }
  }
}
"#;
        let res = compile_program_full(src, Some("mitsubishi_m80"), None, None, Some(false), Some("standard"));
        assert!(res.ok, "Slot_CAD_Repro failed:\n{}", res.validation.format_human());
        let gv = res.gcode_verification.as_ref().expect("gv");
        assert!(gv.ok && gv.sim_collisions_total == 0 && gv.part_gouges_total == 0, "gv issues: {:?}", gv.issues);

        let moves = &res.motion_plan.as_ref().unwrap().setups[0].moves;
        let cad_for_step = |idx: usize| -> Vec<&serde_json::Value> {
            moves
                .iter()
                .filter(|m| m.step_index == idx)
                .filter_map(|m| m.meta.get("cad_event"))
                .collect()
        };

        // Step 1 (X slot): 3 progressive pocket CAD events at z_bottom = -2, -4, -6 (NO flat_cut!)
        let x_evs = cad_for_step(1);
        assert_eq!(x_evs.len(), 3, "X slot expected 3 progressive CAD events");
        assert_eq!(x_evs[0]["kind"], "pocket");
        assert_eq!(x_evs[0]["z_bottom"], -2.0);
        assert_eq!(x_evs[2]["z_bottom"], -6.0);
        let x_pts = x_evs[0]["boundary"]["pts"].as_array().expect("X slot obround pts");
        assert!(x_pts.len() >= 20, "X slot should have smooth semicircular end caps");
        let x_min = x_pts.iter().map(|p| p[0].as_f64().unwrap()).fold(f64::INFINITY, f64::min);
        let x_max = x_pts.iter().map(|p| p[0].as_f64().unwrap()).fold(f64::NEG_INFINITY, f64::max);
        let y_min = x_pts.iter().map(|p| p[1].as_f64().unwrap()).fold(f64::INFINITY, f64::min);
        let y_max = x_pts.iter().map(|p| p[1].as_f64().unwrap()).fold(f64::NEG_INFINITY, f64::max);
        assert!((x_min - (-44.0)).abs() < 0.05 && (x_max - 4.0).abs() < 0.05, "X slot X bounds: [{x_min}, {x_max}]");
        assert!((y_min - 26.0).abs() < 0.05 && (y_max - 34.0).abs() < 0.05, "X slot Y bounds: [{y_min}, {y_max}]");

        // Step 2 (Y slot): 3 progressive pocket CAD events at z_bottom = -2, -4, -6
        let y_evs = cad_for_step(2);
        assert_eq!(y_evs.len(), 3, "Y slot expected 3 progressive CAD events");
        assert_eq!(y_evs[0]["kind"], "pocket");
        let y_pts = y_evs[0]["boundary"]["pts"].as_array().expect("Y slot obround pts");
        assert_ne!(x_pts, y_pts, "X and Y slots must have distinct boundary vertices");
        let yx_min = y_pts.iter().map(|p| p[0].as_f64().unwrap()).fold(f64::INFINITY, f64::min);
        let yy_max = y_pts.iter().map(|p| p[1].as_f64().unwrap()).fold(f64::NEG_INFINITY, f64::max);
        assert!((yx_min - (-44.0)).abs() < 0.05 && (yy_max - 14.0).abs() < 0.05, "Y slot bounds: x_min={yx_min}, y_max={yy_max}");

        // Step 3 (Diagonal slot, width 10mm): 2 progressive pocket CAD events
        let d_evs = cad_for_step(3);
        assert_eq!(d_evs.len(), 2, "Diagonal slot expected 2 progressive CAD events");
        assert_eq!(d_evs[0]["kind"], "pocket");
        assert_eq!(d_evs[1]["z_bottom"], -4.0);
        let d_pts = d_evs[0]["boundary"]["pts"].as_array().expect("Diagonal slot obround pts");
        let dx_min = d_pts.iter().map(|p| p[0].as_f64().unwrap()).fold(f64::INFINITY, f64::min);
        let dx_max = d_pts.iter().map(|p| p[0].as_f64().unwrap()).fold(f64::NEG_INFINITY, f64::max);
        assert!((dx_min - (-25.0)).abs() < 0.1 && (dx_max - 5.0).abs() < 0.1, "Diagonal slot X bounds: [{dx_min}, {dx_max}]");

        // Step 4 (Contour slot): 2 progressive pocket CAD events with obround capsule
        let cs_evs = cad_for_step(4);
        assert_eq!(cs_evs.len(), 2, "Contour slot expected 2 progressive CAD events");
        assert_eq!(cs_evs[0]["kind"], "pocket");
        assert!(cs_evs[0]["boundary"]["pts"].as_array().is_some_and(|p| p.len() >= 20));

        // Step 5 (Polygon contour slot): 2 progressive pocket CAD events
        let ps_evs = cad_for_step(5);
        assert_eq!(ps_evs.len(), 2, "Polygon contour slot expected 2 progressive CAD events");
        assert_eq!(ps_evs[0]["kind"], "pocket");

        // Cylinder stock (`drive_shaft_op2_flats.cnc`) MUST keep `flat_cut` unchanged!
        let flats_src = include_str!("../examples/drive_shaft_op2_flats.cnc");
        let flats_res = compile_program_full(flats_src, Some("mitsubishi_m80"), None, None, Some(false), Some("standard"));
        assert!(flats_res.ok, "drive_shaft_op2_flats failed:\n{}", flats_res.validation.format_human());
        let flats_moves = &flats_res.motion_plan.as_ref().unwrap().setups[0].moves;
        assert!(
            flats_moves.iter().any(|m| m.meta.get("cad_event").and_then(|e| e.get("kind")).and_then(|k| k.as_str()) == Some("flat_cut")),
            "cylinder stock must keep flat_cut CAD events"
        );
    }

    #[test]
    fn setup2_two_slots_edge_finder_checklist_precut_pause_and_no_post_m00_rapid_down() {
        let src = r#"clearnc v1
program "TwoSlots_Op2_Referencing" {
  flavor: mill_3axis
  units: metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (125mm, 104mm, 16mm) }
tools {
  tool face_63 { pocket: 1, type: face_mill, dia: 63mm, flutes: 5, reach: 40mm, max_step_over: 75% }
  tool em_12   { pocket: 2, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 26mm, reach: 28mm, center_cutting: true }
  tool em_6    { pocket: 6, type: flat_end_mill, dia: 6mm, flutes: 4, flute_len: 16mm, reach: 20mm, center_cutting: true }
}
contour outer_profile { rect center: (0mm, 0mm), size: (114mm, 100mm), corner_rad: 10mm }
contour left_slot     { rect center: (-45mm, 0mm), size: (9.05mm, 80mm), corner_rad: 4.525mm }
contour right_slot    { rect center: (45mm, 0mm), size: (9.05mm, 80mm), corner_rad: 4.525mm }

setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 8mm, jaw_top_z: -8mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }
  step "Face and slots" {
    face_mill { tool: face_63, from_z: 0mm, to_z: -0.5mm, step_down: 0.5mm, step_over: 60%, speed: 480 rpm, feed: 320 mm/min, coolant: flood }
    profile_outside { tool: em_12, contour: outer_profile, datum_tags: ["D_REAR_WALL"], z_top: -0.5mm, z_bottom: -7.0mm, step_down: 3.25mm, speed: 1850 rpm, feed: 440 mm/min, coolant: flood }
    pocket { tool: em_6, boundary: left_slot, z_top: -0.5mm, z_bottom: -13.0mm, step_down: 2.5mm, step_over: 40%, entry: helix(dia: 2.4mm, ramp: 2deg), speed: 3600 rpm, feed: 360 mm/min, coolant: flood }
    profile_inside { tool: em_6, contour: left_slot, datum_tag: "D_SLOT_L", z_top: -0.5mm, z_bottom: -13.0mm, step_down: 6.25mm, speed: 3600 rpm, feed: 420 mm/min, coolant: flood }
    pocket { tool: em_6, boundary: right_slot, z_top: -0.5mm, z_bottom: -13.0mm, step_down: 2.5mm, step_over: 40%, entry: helix(dia: 2.4mm, ramp: 2deg), speed: 3600 rpm, feed: 360 mm/min, coolant: flood }
    profile_inside { tool: em_6, contour: right_slot, datum_tag: "D_SLOT_R", z_top: -0.5mm, z_bottom: -13.0mm, step_down: 6.25mm, speed: 3600 rpm, feed: 420 mm/min, coolant: flood }
  }
}

setup "Op 2" (axis: -Z) {
  workholding { type: vise, from_setup: 1, flip: "180deg_about_x", parallels_top_z: -12mm, jaw_top_z: -7mm }
  datum { work_offset: "G55", xy_from_datum: "D_SLOT_L", part_thickness: 12mm, x_zero: center, y_zero: center, z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }
  step "Deck 3.5mm carrier tab" {
    face_mill { tool: face_63, from_z: 3.5mm, to_z: 0mm, step_down: 1.75mm, step_over: 60%, speed: 480 rpm, feed: 320 mm/min, coolant: flood }
  }
  step "Locate G55 via two thru-slots" {
    locate_datum {
      work_offset: "G55"
      xy: two_slots(datum_a: "D_SLOT_L", datum_b: "D_SLOT_R", origin: midpoint, tol: 0.02mm)
      rotation: fixed_jaw(datum: "D_REAR_WALL")
      z: parallels(height: 12mm)
      manual_method: edge_finder
      manual_note: "Use small 4mm tip edge finder inside both slots."
    }
  }
  step "Finish lower outer profile" {
    profile_outside { tool: em_12, contour: outer_profile, z_top: 0mm, z_bottom: -6.0mm, step_down: 3.0mm, speed: 1850 rpm, feed: 440 mm/min, coolant: flood }
  }
}
"#;
        let res = compile_program_full(src, Some("mitsubishi_m80"), None, None, Some(true), Some("standard"));
        assert!(res.ok, "compilation failed:\n{}", res.validation.format_human());
        let sim = res.simulation.as_ref().expect("sim");
        assert_eq!(sim.collision_count, 0, "unexpected collisions: {:?}", sim.collisions);

        let op2_moves = &res.motion_plan.as_ref().expect("plan").setups[1].moves;

        // 1. Automatic pre-cut Setup 2 confirmation pause at top of setup before Step 1
        let first_mv = &op2_moves[0];
        assert_eq!(first_mv.kind, "pause");
        assert_eq!(first_mv.step_index, 0);
        assert_eq!(first_mv.op_kind, "setup_pre_cut_pause");
        assert_eq!(first_mv.meta["setup_pre_cut_pause"].as_bool(), Some(true));
        let pre_cl: Vec<&str> = first_mv.meta["checklist"]
            .as_array()
            .expect("pre-cut checklist")
            .iter()
            .filter_map(|v| v.as_str())
            .collect();
        assert_eq!(pre_cl.len(), 4, "expected 4 pre-cut checklist items: {pre_cl:?}");
        assert!(pre_cl[0].contains("FLIP 180DEG ABOUT X") && pre_cl[0].contains("fixed jaw"), "pre_cl[0]={}", pre_cl[0]);
        assert!(pre_cl[1].contains("parallels + 12.000mm") && pre_cl[1].contains("G55 Z0"), "pre_cl[1]={}", pre_cl[1]);
        assert!(pre_cl[2].contains("Rough-center G55 X0/Y0"), "pre_cl[2]={}", pre_cl[2]);
        assert!(pre_cl[3].contains("Cycle Start"), "pre_cl[3]={}", pre_cl[3]);

        // 2. locate_datum manual checklist does NOT short-circuit on manual_method: edge_finder or manual_note,
        //    computes exact two_slots outer X span (99.05mm) and slot Y length (80.00mm), and keeps sequential numbering.
        let loc_idx = op2_moves
            .iter()
            .position(|m| m.kind == "pause" && m.op_kind == "locate_datum")
            .expect("locate_datum pause");
        let loc_mv = &op2_moves[loc_idx];
        assert!((loc_mv.meta["rect_w"].as_f64().unwrap() - 99.05).abs() < 1e-3, "rect_w={}", loc_mv.meta["rect_w"]);
        assert!((loc_mv.meta["rect_h"].as_f64().unwrap() - 80.00).abs() < 1e-3, "rect_h={}", loc_mv.meta["rect_h"]);
        let loc_cl: Vec<&str> = loc_mv.meta["checklist"]
            .as_array()
            .expect("locate_datum checklist")
            .iter()
            .filter_map(|v| v.as_str())
            .collect();
        assert_eq!(loc_cl.len(), 5, "expected X0 + Y0 + Rot + Z0 + NOTE checklist: {loc_cl:?}");
        assert!(loc_cl[0].starts_with("1. X0:") && loc_cl[0].contains("D_SLOT_L") && loc_cl[0].contains("D_SLOT_R") && loc_cl[0].contains("99.05mm"), "loc_cl[0]={}", loc_cl[0]);
        assert!(loc_cl[1].starts_with("2. Y0:") && loc_cl[1].contains("D_SLOT_L") && loc_cl[1].contains("80.00mm"), "loc_cl[1]={}", loc_cl[1]);
        assert!(loc_cl[2].starts_with("3.") && loc_cl[2].contains("D_REAR_WALL") && loc_cl[2].contains("fixed vise jaw"), "loc_cl[2]={}", loc_cl[2]);
        assert!(loc_cl[3].starts_with("4. Z0:") && loc_cl[3].contains("12.000mm"), "loc_cl[3]={}", loc_cl[3]);
        assert!(loc_cl[4].starts_with("5. NOTE:") && loc_cl[4].contains("Use small 4mm tip edge finder"), "loc_cl[4]={}", loc_cl[4]);

        // 3. ZERO stray rapid-down move between locate_datum pause and Step 3 tool_change
        let next_tc_idx = op2_moves[loc_idx + 1..]
            .iter()
            .position(|m| m.kind == "tool_change")
            .map(|off| loc_idx + 1 + off)
            .expect("Step 3 tool_change after locate_datum");
        let between = &op2_moves[loc_idx + 1..next_tc_idx];
        assert!(
            between.is_empty(),
            "Expected NO moves (especially no stray rapid Z30.) between locate_datum pause and next tool_change, got: {:?}",
            between.iter().map(|m| (&m.kind, m.z)).collect::<Vec<_>>()
        );

        let CompiledGcode::Setups(ref nc_map) = res.gcode.as_ref().unwrap() else {
            panic!("expected setup map");
        };
        let op2_nc = &nc_map["setup_2"];
        let after_loc_m00 = op2_nc
            .split("M00 (CONFIRM G55 DATUM LOCATED BEFORE CUTTING OP 2)")
            .nth(1)
            .expect("locate_datum M00 line");
        let before_t02 = after_loc_m00
            .split("T02 M06")
            .next()
            .expect("T02 M06 after locate_datum M00");
        assert!(
            !before_t02.contains("G00 Z30."),
            "Stray G00 Z30. rapid-down found between M00 and T02 M06:\n{before_t02}"
        );
    }

    #[test]
    fn setup2_no_precut_pause_when_locate_datum_is_first_and_x_web_edge_finder_structured() {
        let src = r#"clearnc v1
program "XWeb_FirstStep_Check" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (130mm, 80mm, 14mm) }
tools {
  tool em10 { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 24mm, reach: 35mm, center_cutting: true }
}
contour outer_rect { rect center: (0mm, 0mm), size: (130mm, 80mm) }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -8mm }
  datum { work_offset: "G54", x_zero: center, y_zero: center, z_zero: top }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Outer" {
    profile_outside { tool: em10, contour: outer_rect, z_top: 0mm, z_bottom: -7mm, step_down: 3.5mm, speed: 6000 rpm, feed: 900 mm/min, coolant: flood }
    profile_outside { tool: em10, contour: outer_rect, sides: x_ends, datum_tag: "D_X_ENDS", z_top: -7mm, z_bottom: -14mm, step_down: 3.5mm, speed: 6000 rpm, feed: 900 mm/min, coolant: flood }
  }
}
setup "Op 2" (axis: -Z) {
  workholding { type: vise, from_setup: 1, flip: "180deg_about_x", parallels_top_z: -14mm, jaw_top_z: -8mm }
  datum { work_offset: "G55", part_thickness: 14mm, x_zero: center, y_zero: center, z_zero: finished_top_face }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Locate First" {
    locate_datum {
      work_offset: "G55"
      xy: x_web(datum: "D_X_ENDS", w: 130mm, y_wall: fixed_jaw, tol: 0.05mm)
      rotation: fixed_jaw()
      z: parallels(height: 14mm)
      manual_method: edge_finder
    }
  }
  step "Cut" {
    profile_outside { tool: em10, contour: outer_rect, z_top: 0mm, z_bottom: -5mm, step_down: 5mm, speed: 6000 rpm, feed: 900 mm/min, coolant: flood }
  }
}
"#;
        let res = compile_program_full(src, Some("mitsubishi_m80"), None, None, Some(false), Some("standard"));
        assert!(res.ok, "compilation failed:\n{}", res.validation.format_human());
        let op2_moves = &res.motion_plan.as_ref().unwrap().setups[1].moves;

        // No auto pre-cut pause when locate_datum is already Step 1
        assert!(
            !op2_moves.iter().any(|m| m.op_kind == "setup_pre_cut_pause"),
            "Should not emit setup_pre_cut_pause when locate_datum precedes all cuts"
        );
        // No spurious coolant/rapid/spindle emitted BEFORE Step 1 locate_datum pause
        assert_eq!(op2_moves[0].kind, "pause");
        assert_eq!(op2_moves[0].op_kind, "locate_datum");

        // Structured x_web X0 + Y0 checklist preserved even with manual_method: edge_finder
        let cl: Vec<&str> = op2_moves[0].meta["checklist"]
            .as_array()
            .unwrap()
            .iter()
            .filter_map(|v| v.as_str())
            .collect();
        assert_eq!(cl.len(), 4, "expected X0 + Y0 + Rot + Z0 checklist: {cl:?}");
        assert!(cl[0].starts_with("1. X0:") && cl[0].contains("130.00mm"), "cl[0]={}", cl[0]);
        assert!(cl[1].starts_with("2. Y0:") && cl[1].contains("fixed vise jaw"), "cl[1]={}", cl[1]);
        assert!(cl[2].starts_with("3."), "cl[2]={}", cl[2]);
        assert!(cl[3].starts_with("4. Z0:") && cl[3].contains("14.000mm"), "cl[3]={}", cl[3]);
    }

    #[test]
    fn smart_face_mill_pass_geometry_guarantees_zero_uncut_strips_across_all_widths() {
        for &tdia in &[12.0, 25.0, 40.0, 50.0, 63.0, 80.0, 100.0] {
            let tr = tdia * 0.5;
            for &so_pct in &[50.0, 60.0, 65.0, 70.0, 75.0, 80.0] {
                let max_ae = tdia * (so_pct / 100.0);
                for w_mm in 10..=300 {
                    let w = w_mm as f64;
                    let half_w = w * 0.5;
                    for &is_one_way in &[false, true] {
                        let ys = super::compute_face_mill_cross_positions(
                            w, tdia, tdia, max_ae, is_one_way, false, "climb", false,
                        );
                        // Also verify heavy-cut Pass-1 max_ae guardrail covers 100% with zero uncut strips.
                        let ys_heavy = super::compute_face_mill_cross_positions(
                            w, tdia, tdia, max_ae, is_one_way, false, "climb", true,
                        );
                        let top_h = ys_heavy.iter().map(|&y| y + tr).fold(f64::NEG_INFINITY, f64::max);
                        let bot_h = ys_heavy.iter().map(|&y| y - tr).fold(f64::INFINITY, f64::min);
                        assert!(
                            top_h >= half_w - 1e-6 && bot_h <= -half_w + 1e-6,
                            "Heavy-cut incomplete coverage for D={tdia}, W={w}, so={so_pct}%"
                        );
                        for pair in ys_heavy.windows(2) {
                            assert!((pair[0] - pair[1]).abs() <= tdia - 1.0 + 1e-6);
                        }
                        assert!(!ys.is_empty());
                        // Coverage check: outer edges must strictly exceed [-half_w, +half_w]
                        let top_cov = ys.iter().map(|&y| y + tr).fold(f64::NEG_INFINITY, f64::max);
                        let bot_cov = ys.iter().map(|&y| y - tr).fold(f64::INFINITY, f64::min);
                        assert!(
                            top_cov >= half_w - 1e-6 && bot_cov <= -half_w + 1e-6,
                            "Incomplete coverage for D={tdia}, W={w}, so={so_pct}%, one_way={is_one_way}: [{bot_cov:.2}, {top_cov:.2}] vs [{:.2}, {:.2}]",
                            -half_w, half_w
                        );
                        // Overlap check: no uncut strip between any consecutive passes
                        for pair in ys.windows(2) {
                            let step = (pair[0] - pair[1]).abs();
                            assert!(
                                step <= tdia - 1.0 + 1e-6,
                                "Uncut strip risk for D={tdia}, W={w}, so={so_pct}%, one_way={is_one_way}: step={step:.2}mm >= D={tdia}"
                            );
                        }
                        if !is_one_way {
                            // Symmetry check
                            let first = ys[0];
                            let last = *ys.last().unwrap();
                            assert!(
                                (first + last).abs() < 1e-6,
                                "Zigzag passes must be symmetric for D={tdia}, W={w}: {ys:?}"
                            );
                            // Subsequent overlapping pass physical radial engagement <= max_ae
                            if ys.len() >= 2 {
                                let outer_overhang = (first + tr) - half_w;
                                assert!(
                                    outer_overhang >= 0.9 && outer_overhang <= 5.0 + 1e-6,
                                    "Outer overhang out of tight band for D={tdia}, W={w}: {outer_overhang:.2}mm"
                                );
                                let mut uncovered_top = (first - tr).max(-half_w);
                                for &y in &ys[1..] {
                                    let new_bot = (y - tr).max(-half_w);
                                    let ae_k = (uncovered_top - new_bot).max(0.0);
                                    assert!(
                                        ae_k <= max_ae + 1e-5,
                                        "Pass ae={ae_k:.3}mm exceeded max_ae={max_ae:.3}mm for D={tdia}, W={w}, so={so_pct}%: {ys:?}"
                                    );
                                    uncovered_top = new_bot;
                                }
                                assert!(
                                    uncovered_top <= -half_w + 1e-6,
                                    "Residual uncut width at bottom for D={tdia}, W={w}: {uncovered_top}"
                                );
                            }
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn resolve_setup_raw_z_top_unifies_profile_outside_face_mill_and_z_zero_modes() {
        let expand = |src: &str| {
            let ast = crate::parser::parse(src).expect("parse");
            let mut rep = crate::diagnostics::ValidationReport::default();
            crate::expander::expand_program(&ast, &mut rep)
        };

        // Case 1: Op 1 trims +Y by 4.0mm via `profile_outside` (no Op 2 `face_mill`),
        // Op 2 stands +Y up with `z_zero: finished_top_face` -> raw_top_z MUST be +4.0mm!
        // Op 3 stands +Y up with `z_zero: stock_top` -> raw_top_z MUST be 0.0mm!
        let src_profile_no_face = r#"
clearnc v1
program "RawZTop_ProfileOnly" { flavor: mill_3axis, units: metric, material: "6061-T6" }
stock { form: block, size: (120mm, 100mm, 80mm) }
tools {
  tool em12 { pocket: 1, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 40mm, reach: 50mm, center_cutting: true }
}
contour outer_box { rect center: (0mm, -2mm), size: (116mm, 92mm) }
setup "Op 1 (+Z)" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -60mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Profile" {
    profile_outside { tool: em12, contour: outer_box, z_top: 0mm, z_bottom: -35mm, step_down: 5mm, speed: 5000 rpm, feed: 900 mm/min }
  }
}
setup "Op 2 (+Y finished_top_face no face_mill)" (axis: +Y) {
  workholding { type: vise, from_setup: 1, flip: "stand_back_up", jaw_top_z: -70mm }
  datum { work_offset: "G55", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Pocket" {
    pocket { tool: em12, boundary: outer_box, z_top: 0mm, z_bottom: -10mm, step_down: 5mm, step_over: 45%, speed: 5000 rpm, feed: 900 mm/min }
  }
}
setup "Op 3 (+Y stock_top no face_mill)" (axis: +Y) {
  workholding { type: vise, from_setup: 1, flip: "stand_back_up", jaw_top_z: -70mm }
  datum { work_offset: "G56", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Pocket" {
    pocket { tool: em12, boundary: outer_box, z_top: 0mm, z_bottom: -10mm, step_down: 5mm, step_over: 45%, speed: 5000 rpm, feed: 900 mm/min }
  }
}
"#;
        let prog1 = expand(src_profile_no_face);
        let oris1 = crate::motion::resolve_setup_orientations(&prog1.setups);
        let z1 = super::resolve_setup_raw_z_top(&prog1, &prog1.setups[0], oris1[0].rot, &oris1);
        let z2 = super::resolve_setup_raw_z_top(&prog1, &prog1.setups[1], oris1[1].rot, &oris1);
        let z3 = super::resolve_setup_raw_z_top(&prog1, &prog1.setups[2], oris1[2].rot, &oris1);
        // outer_box center (0, -2), size (116, 92) -> y_max = -2 + 46 = +44 vs raw +50 -> 6.0mm removed on +Y!
        assert!((z1 - 0.0).abs() < 1e-6, "Op 1 raw_top_z={z1}");
        assert!((z2 - 6.0).abs() < 1e-6, "Op 2 finished_top_face raw_top_z={z2}, expected 6.0");
        assert!((z3 - 0.0).abs() < 1e-6, "Op 3 stock_top raw_top_z={z3}, expected 0.0");

        // Case 2 (Issue #61 guard): Op 1 trims +Y by 2.0mm via `profile_outside`,
        // AND Op 2 ALSO runs `face_mill { from_z: 2.0mm, to_z: 0mm }` -> raw_top_z MUST be 2.0mm (NOT 4.0mm!).
        // And Op 3 same-side `+Y` after Op 2 full-faced `+Y` by 2.0mm:
        //   - Op 3 with `z_zero: finished_top_face` (no face_mill) -> raw_top_z = 2.0mm!
        //   - Op 4 with `z_zero: stock_top` and `z_top: -2.0mm` (kept raw Z0) -> raw_top_z = 0.0mm!
        let src_issue61 = r#"
clearnc v1
program "RawZTop_Issue61" { flavor: mill_3axis, units: metric, material: "6061-T6" }
stock { form: block, size: (120mm, 114mm, 80mm) }
tools {
  tool fm50 { pocket: 1, type: face_mill, dia: 50mm, flutes: 5, reach: 40mm }
  tool em12 { pocket: 2, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 40mm, reach: 50mm, center_cutting: true }
}
contour base_outer { rect center: (0mm, 0mm), size: (116mm, 110mm) }
setup "Op 1 (+Z)" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -60mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Profile" {
    profile_outside { tool: em12, contour: base_outer, z_top: 0mm, z_bottom: -35mm, step_down: 5mm, speed: 5000 rpm, feed: 900 mm/min }
  }
}
setup "Op 2 (+Y face_mill 2->0)" (axis: +Y) {
  workholding { type: vise, from_setup: 1, flip: "stand_back_up", jaw_top_z: -70mm }
  datum { work_offset: "G55", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Face" {
    face_mill { tool: fm50, from_z: 2.0mm, to_z: 0mm, step_down: 1.0mm, step_over: 65%, speed: 3000 rpm, feed: 900 mm/min }
  }
}
setup "Op 3 (+Y reclamp finished_top_face)" (axis: +Y) {
  workholding { type: vise, from_setup: 2, flip: "none", jaw_top_z: -70mm }
  datum { work_offset: "G56", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Pocket" {
    pocket { tool: em12, boundary: base_outer, z_top: 0mm, z_bottom: -10mm, step_down: 5mm, step_over: 45%, speed: 5000 rpm, feed: 900 mm/min }
  }
}
setup "Op 4 (+Y reclamp stock_top kept raw Z0)" (axis: +Y) {
  workholding { type: vise, from_setup: 2, flip: "none", jaw_top_z: -70mm }
  datum { work_offset: "G57", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Pocket" {
    pocket { tool: em12, boundary: base_outer, z_top: -2.0mm, z_bottom: -10mm, step_down: 5mm, step_over: 45%, speed: 5000 rpm, feed: 900 mm/min }
  }
}
"#;
        let prog2 = expand(src_issue61);
        let oris2 = crate::motion::resolve_setup_orientations(&prog2.setups);
        let r2 = super::resolve_setup_raw_z_top(&prog2, &prog2.setups[1], oris2[1].rot, &oris2);
        let r3 = super::resolve_setup_raw_z_top(&prog2, &prog2.setups[2], oris2[2].rot, &oris2);
        let r4 = super::resolve_setup_raw_z_top(&prog2, &prog2.setups[3], oris2[3].rot, &oris2);
        assert!((r2 - 2.0).abs() < 1e-6, "Op 2 Issue #61 raw_top_z={r2}, expected 2.0 (no double subtract)");
        assert!((r3 - 2.0).abs() < 1e-6, "Op 3 same-side finished_top_face raw_top_z={r3}, expected 2.0");
        assert!((r4 - 0.0).abs() < 1e-6, "Op 4 same-side stock_top raw Z0 raw_top_z={r4}, expected 0.0");
    }
}
