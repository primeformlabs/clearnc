//! Comprehensive regression suite for ClearNC v0.27.0:
//! Multi-Tool Intent Material Removal (`tools: [...]` & `tools: auto`, `optimize`, `finish`).

use clearnc::exact_geom2d::{
    contour_from_mm, diff_shapes, rect_region, region_area_mm2, region_from_contour,
    swept_arc_capsule_tol, swept_capsule_tol, swept_disk_tol, union_many_shapes, IntRegion,
};
use clearnc::exact_session::{
    parse_exact_frame_binary, ExactSessionOptions, ExactSimSession, FLAG_WATERTIGHT,
};
use clearnc::{build_schema, compile_program_full, validate_source, CompileResult};

fn compile_and_verify_clean(src: &str, controller: &str) -> CompileResult {
    let res = compile_program_full(
        src,
        Some(controller),
        None,
        Some(2701),
        Some(true),
        Some("standard"),
    );
    assert!(
        res.ok,
        "compilation failed on {controller}:\n{}",
        res.validation.format_human()
    );
    let sim = res.simulation.as_ref().expect("simulation missing");
    assert_eq!(
        sim.collision_count, 0,
        "simulation collisions on {controller}: {:?}",
        sim.collisions
    );
    let gv = res
        .gcode_verification
        .as_ref()
        .expect("gcode_verification missing");
    assert!(
        gv.ok && gv.sim_collisions_total == 0 && gv.part_gouges_total == 0,
        "gcode_verify failed on {controller} (crashes={}, gouges={}): {:?}",
        gv.sim_collisions_total,
        gv.part_gouges_total,
        gv.issues
    );

    #[cfg(feature = "wasm")]
    {
        let cert_req = serde_json::to_vec(&serde_json::json!({
            "source": src,
            "controller": controller,
            "optimize_tool_changes": true
        }))
        .unwrap();
        let cert_bytes = clearnc::wasm::certify_json(&cert_req).expect("wasm::certify_json error");
        let cert: serde_json::Value = serde_json::from_slice(&cert_bytes).unwrap();
        assert_eq!(
            cert["ok"], true,
            "wasm::certify_json rejected program on {controller}: {cert}"
        );
        assert_eq!(cert["status"], "certified");
    }

    res
}

/// Compute the exact 2D union of all cutting moves reaching `z <= target_z + 0.05` across setup 0.
fn exact_swept_cleared_at_z(res: &CompileResult, target_z: f64) -> IntRegion {
    let mp = res.motion_plan.as_ref().expect("motion_plan missing");
    let setup = &mp.setups[0];
    let mut swept_regions: Vec<IntRegion> = Vec::new();
    let mut cur_x = 0.0_f64;
    let mut cur_y = 0.0_f64;
    let mut cur_z = 100.0_f64;
    let mut cur_r = 0.0_f64;
    let tool_r_by_name = |name: &str| -> Option<f64> {
        match name {
            "face_63" => Some(31.5),
            "rough_12" => Some(6.0),
            "finish_6" => Some(3.0),
            _ => None,
        }
    };

    for mv in &setup.moves {
        if mv.kind == "tool_change" {
            if let Some(d) = mv.meta.get("tool_dia_mm").and_then(|v| v.as_f64()) {
                cur_r = d * 0.5;
            } else if let Some(r_lookup) = mv.tool_name.as_deref().and_then(tool_r_by_name) {
                cur_r = r_lookup;
            }
        }
        let nx = mv.x.unwrap_or(cur_x);
        let ny = mv.y.unwrap_or(cur_y);
        let nz = mv.z.unwrap_or(cur_z);
        let r = mv
            .meta
            .get("tool_dia_mm")
            .and_then(|v| v.as_f64())
            .map(|d| d * 0.5)
            .or_else(|| mv.tool_name.as_deref().and_then(tool_r_by_name))
            .unwrap_or(cur_r);
        let at_depth = cur_z.min(nz) <= target_z + 0.05;
        if at_depth && r > 0.1 {
            match mv.kind.as_str() {
                "linear" => {
                    let cap = swept_capsule_tol(cur_x, cur_y, nx, ny, r, 0.02);
                    if !cap.is_empty() {
                        swept_regions.push(region_from_contour(cap));
                    }
                }
                "arc_cw" | "arc_ccw" => {
                    let cx = cur_x + mv.i.unwrap_or(0.0);
                    let cy = cur_y + mv.j.unwrap_or(0.0);
                    let cw = mv.kind == "arc_cw";
                    let reg = swept_arc_capsule_tol(cur_x, cur_y, nx, ny, cx, cy, cw, r, 0.02);
                    if !reg.is_empty() {
                        swept_regions.push(reg);
                    }
                }
                _ => {}
            }
        } else if mv.kind == "linear" && nz <= target_z + 0.05 && r > 0.1 {
            let d = swept_disk_tol(nx, ny, r, 0.02);
            if !d.is_empty() {
                swept_regions.push(region_from_contour(d));
            }
        }
        cur_x = nx;
        cur_y = ny;
        cur_z = nz;
        if r > 0.1 {
            cur_r = r;
        }
    }
    union_many_shapes(&swept_regions)
}

#[test]
fn test1_wide_open_step_r4_corners_dispatches_all_three_and_exact3d_cleared() {
    // Wide open step in 4140 Steel: stock 160x100x30 (X: -80..+80, Y: -50..+50)
    // Cavity: X: -60..+80, Y: -50..+30 (140x80mm open on +X and -Y, closed walls X=-60, Y=+30, tight R4 corner!)
    // Depth: 20mm (z_top: 0mm, z_bottom: -20mm, leave_wall: 0.25mm, leave_floor: 0.15mm)
    let src = r#"clearnc v1
program "MultiTool_WideOpenStep_R4" {
  flavor:   mill_3axis
  units:    metric
  material: "4140" (220 HB)
}
stock { form: block, size: (160mm, 100mm, 30mm) }
tools {
  tool face_63  { pocket: 1, type: face_mill,     dia: 63mm, flutes: 5, flute_len: 6mm,  reach: 45mm, holder_dia: 50mm, center_cutting: false, material: coated_carbide }
  tool rough_12 { pocket: 2, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 28mm, reach: 36mm, shank_dia: 12mm, holder_dia: 40mm, center_cutting: true, material: coated_carbide }
  tool finish_6 { pocket: 3, type: flat_end_mill, dia: 6mm,  flutes: 4, flute_len: 24mm, reach: 30mm, shank_dia: 6mm,  holder_dia: 32mm, center_cutting: true, material: coated_carbide }
}
contour main_cavity {
  rect center: (10mm, -10mm), size: (140mm, 80mm), corner_rad: 4mm
}
setup "Op 1 - Wide Open Step" (axis: +Z) {
  workholding { type: vise, grip_z: 6mm, jaw_top_z: -24mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }
  step "1.1 Multi-Tool Open Step" {
    pocket {
      tools: [face_63, rough_12, finish_6]
      boundary: main_cavity
      z_top: 0mm
      z_bottom: -20mm
      leave_wall: 0.25mm
      leave_floor: 0.15mm
    }
  }
}
"#;

    let res = compile_and_verify_clean(src, "mitsubishi_m80");
    assert_eq!(
        res.multi_tool_plans.len(),
        1,
        "Expected 1 MultiToolPlanSummary, got {:?}",
        res.multi_tool_plans
    );
    let plan = &res.multi_tool_plans[0];
    assert_eq!(plan.boundary, "main_cavity");
    assert_eq!(plan.policy, "balanced");
    assert!((plan.depth_mm - 20.0).abs() < 0.05);
    assert!(plan.total_volume_cm3 > 200.0);

    // Must dispatch all 3 tools in exact bulk -> remainder -> rest-corner order!
    let dispatched_tools: Vec<(&str, &str)> = plan
        .dispatched
        .iter()
        .map(|d| (d.tool.as_str(), d.role.as_str()))
        .collect();
    assert_eq!(
        dispatched_tools,
        vec![
            ("face_63", "bulk_face"),
            ("rough_12", "hem_rough"),
            ("finish_6", "rest_rough"),
        ],
        "Expected face_63 -> rough_12 -> finish_6 dispatch, got {:?}",
        plan.dispatched
    );
    assert!(
        plan.skipped.is_empty(),
        "Expected 0 skipped tools on wide open step with R4 corner, got {:?}",
        plan.skipped
    );
    assert!(
        plan.time_saved_s > 0.0 && plan.est_single_tool_time_s > plan.est_total_time_s,
        "Expected positive time savings vs single tool, got total={}s single={}s saved={}s",
        plan.est_total_time_s,
        plan.est_single_tool_time_s,
        plan.time_saved_s
    );

    // Verify 100% of roughing target region (X: [-59.75..+80], Y: [-50..+29.75] minus R3.75 corner at (-60,+30))
    // is cleanly removed at floor Z = -19.85mm with ZERO leftover ribs/cusps!
    let cleared = exact_swept_cleared_at_z(&res, -19.85);
    let cleared_area = region_area_mm2(&cleared);
    assert!(
        cleared_area > 10_000.0,
        "Expected > 10,000 mm² cleared at floor Z=-19.85, got {cleared_area:.1} mm²"
    );
    // Build interior check box strictly inside roughing allowance (inset 0.5mm from closed walls,
    // and checking right into the R4 corner up to 0.5mm from the corner arc!)
    let target_check = rect_region(-59.5, -50.0, 80.0, 29.5);
    let corner_cutout = rect_region(-59.5, 25.5, -55.5, 29.5);
    let straight_target = diff_shapes(&target_check, &corner_cutout);
    let missed = diff_shapes(&straight_target, &cleared);
    let missed_area = region_area_mm2(&missed);
    assert!(
        missed_area < 1.5,
        "Expected 100% coverage with zero leftover ribs/slivers across wide open step, missed {missed_area:.2} mm²"
    );
    // Specifically verify the R4 closed corner region at (-56.5, +26.5) IS cleared by finish_6!
    let r4_probe = region_from_contour(contour_from_mm(&[
        (-57.5, 26.0),
        (-56.0, 26.0),
        (-56.0, 27.5),
        (-57.5, 27.5),
    ]));
    let r4_missed = region_area_mm2(&diff_shapes(&r4_probe, &cleared));
    assert!(
        r4_missed < 0.2,
        "Expected finish_6 to cleanly clear the R4 closed corner at (-60, +30), missed {r4_missed:.2} mm²"
    );

    // Verify watertight Exact 3D session evaluates cleanly through final segment!
    let mut sess = ExactSimSession::from_source(
        src,
        &ExactSessionOptions {
            controller: Some("mitsubishi_m80".into()),
            optimize_tool_changes: Some(true),
            ..Default::default()
        },
    )
    .expect("ExactSimSession::from_source failed");
    let frame = sess.eval_frame(0, usize::MAX, 1.0, false);
    let parsed = parse_exact_frame_binary(&frame).expect("parse_exact_frame_binary");
    assert!(
        (parsed.flags & FLAG_WATERTIGHT) != 0,
        "Exact 3D final solid must be watertight"
    );
    assert!(parsed.tri_count > 12, "Exact 3D mesh must have carved cavity triangles");

    // Verify WASM compile_json and simulate_json both export `multi_tool_plans` matching contract!
    #[cfg(feature = "wasm")]
    {
        let comp_req = serde_json::to_vec(&serde_json::json!({
            "source": src,
            "controller": "mitsubishi_m80"
        }))
        .unwrap();
        let comp_bytes = clearnc::wasm::compile_json(&comp_req).expect("wasm compile_json");
        let comp_val: serde_json::Value = serde_json::from_slice(&comp_bytes).unwrap();
        assert_eq!(comp_val["ok"], true);
        let mtp = comp_val["multi_tool_plans"]
            .as_array()
            .expect("multi_tool_plans array missing in compile_json");
        assert_eq!(mtp.len(), 1);
        assert_eq!(mtp[0]["boundary"], "main_cavity");
        assert_eq!(mtp[0]["policy"], "balanced");
        assert_eq!(mtp[0]["dispatched"].as_array().unwrap().len(), 3);

        let sim_req = serde_json::to_vec(&serde_json::json!({
            "source": src
        }))
        .unwrap();
        let sim_bytes = clearnc::wasm::simulate_json(&sim_req).expect("wasm simulate_json");
        let sim_val: serde_json::Value = serde_json::from_slice(&sim_bytes).unwrap();
        assert_eq!(sim_val["ok"], true);
        let smtp = sim_val["multi_tool_plans"]
            .as_array()
            .expect("multi_tool_plans array missing in simulate_json");
        assert_eq!(smtp.len(), 1);
        assert_eq!(smtp[0]["dispatched"].as_array().unwrap().len(), 3);
    }
}

#[test]
fn test2_blind_enclosed_pocket_skips_face_mill_dispatches_rough_and_rest() {
    let src = r#"clearnc v1
program "MultiTool_BlindEnclosed_R4" {
  flavor:   mill_3axis
  units:    metric
  material: "6061" (95 HB)
}
stock { form: block, size: (160mm, 100mm, 30mm) }
tools {
  tool face_63  { pocket: 1, type: face_mill,     dia: 63mm, flutes: 5, flute_len: 6mm,  reach: 45mm, holder_dia: 50mm, center_cutting: false, material: coated_carbide }
  tool rough_12 { pocket: 2, type: flat_end_mill, dia: 12mm, flutes: 3, flute_len: 28mm, reach: 36mm, shank_dia: 12mm, holder_dia: 40mm, center_cutting: true, material: carbide }
  tool finish_6 { pocket: 3, type: flat_end_mill, dia: 6mm,  flutes: 3, flute_len: 20mm, reach: 28mm, shank_dia: 6mm,  holder_dia: 32mm, center_cutting: true, material: carbide }
}
contour blind_pocket {
  rect center: (0mm, 0mm), size: (80mm, 50mm), corner_rad: 4mm
}
setup "Op 1 - Blind Pocket" (axis: +Z) {
  workholding { type: vise, grip_z: 8mm, jaw_top_z: -22mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }
  step "1.1 Blind Pocket" {
    pocket {
      tools: [face_63, rough_12, finish_6]
      boundary: blind_pocket
      z_top: 0mm
      z_bottom: -15mm
      leave_wall: 0.25mm
      leave_floor: 0.15mm
    }
  }
}
"#;

    let res = compile_and_verify_clean(src, "mitsubishi_m80");
    assert_eq!(res.multi_tool_plans.len(), 1);
    let plan = &res.multi_tool_plans[0];

    let dispatched_tools: Vec<&str> = plan.dispatched.iter().map(|d| d.tool.as_str()).collect();
    assert_eq!(
        dispatched_tools,
        vec!["rough_12", "finish_6"],
        "Blind enclosed pocket MUST skip face_63 and dispatch rough_12 + finish_6, got {:?}",
        plan.dispatched
    );
    let fm_skip = plan
        .skipped
        .iter()
        .find(|s| s.tool == "face_63")
        .expect("face_63 must appear in skipped list");
    assert!(
        fm_skip.reason.to_ascii_lowercase().contains("enclosed")
            || fm_skip.reason.to_ascii_lowercase().contains("open"),
        "Expected clear enclosed-pocket skip reason, got: {}",
        fm_skip.reason
    );
    assert!(plan.time_saved_s > 0.0);
}

#[test]
fn test3_large_r12_corners_skips_redundant_smaller_endmills() {
    let src = r#"clearnc v1
program "MultiTool_LargeR12_SkipRedundant" {
  flavor:   mill_3axis
  units:    metric
  material: "6061" (95 HB)
}
stock { form: block, size: (160mm, 120mm, 30mm) }
tools {
  tool rough_12 { pocket: 1, type: flat_end_mill, dia: 12mm, flutes: 3, flute_len: 28mm, reach: 36mm, shank_dia: 12mm, holder_dia: 40mm, center_cutting: true, material: carbide }
  tool slot_8   { pocket: 2, type: flat_end_mill, dia: 8mm,  flutes: 3, flute_len: 22mm, reach: 30mm, shank_dia: 8mm,  holder_dia: 32mm, center_cutting: true, material: carbide }
  tool finish_6 { pocket: 3, type: flat_end_mill, dia: 6mm,  flutes: 3, flute_len: 20mm, reach: 28mm, shank_dia: 6mm,  holder_dia: 32mm, center_cutting: true, material: carbide }
}
contour generous_cavity {
  rect center: (0mm, 0mm), size: (100mm, 70mm), corner_rad: 12mm
}
setup "Op 1 - Generous R12" (axis: +Z) {
  workholding { type: vise, grip_z: 8mm, jaw_top_z: -22mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }
  step "1.1 Large Corner Cavity" {
    pocket {
      tools: [rough_12, slot_8, finish_6]
      boundary: generous_cavity
      z_top: 0mm
      z_bottom: -12mm
      leave_wall: 0.25mm
    }
  }
}
"#;

    let res = compile_and_verify_clean(src, "mitsubishi_m80");
    assert_eq!(res.multi_tool_plans.len(), 1);
    let plan = &res.multi_tool_plans[0];

    let dispatched_tools: Vec<&str> = plan.dispatched.iter().map(|d| d.tool.as_str()).collect();
    assert_eq!(
        dispatched_tools,
        vec!["rough_12"],
        "rough_12 reaches 100% of R12 corners — slot_8 & finish_6 MUST be skipped, got {:?}",
        plan.dispatched
    );
    let skipped_names: Vec<&str> = plan.skipped.iter().map(|s| s.tool.as_str()).collect();
    assert!(
        skipped_names.contains(&"slot_8") && skipped_names.contains(&"finish_6"),
        "Expected both slot_8 and finish_6 in skipped list, got {:?}",
        plan.skipped
    );
    assert_eq!(plan.time_saved_s, 0.0);
}

#[test]
fn test4_tools_auto_and_finish_true_ignores_non_mill_tools_and_finishes_walls() {
    let src = r#"clearnc v1
program "MultiTool_Auto_And_Finish" {
  flavor:   mill_3axis
  units:    metric
  material: "6061" (95 HB)
}
stock { form: block, size: (140mm, 100mm, 30mm) }
tools {
  tool probe_1    { pocket: 1, type: touch_probe,   dia: 6mm,  stylus_dia: 6mm, stylus_len: 40mm, reach: 50mm }
  tool drill_8    { pocket: 2, type: twist_drill,   dia: 8mm,  flutes: 2, flute_len: 45mm, reach: 55mm, angle: 118deg, material: carbide }
  tool tap_m8     { pocket: 3, type: rigid_tap,     dia: 8mm,  spec: "M8x1.25", flute_len: 20mm, reach: 40mm, material: hss }
  tool chamfer_10 { pocket: 4, type: chamfer_mill,  dia: 10mm, flutes: 4, angle: 90deg, reach: 30mm, material: carbide }
  tool rough_12   { pocket: 5, type: roughing_end_mill, dia: 12mm, flutes: 4, flute_len: 28mm, reach: 36mm, shank_dia: 12mm, holder_dia: 40mm, center_cutting: true, material: carbide }
  tool finish_6   { pocket: 6, type: flat_end_mill, dia: 6mm,  flutes: 4, flute_len: 22mm, reach: 30mm, shank_dia: 6mm,  holder_dia: 32mm, center_cutting: true, material: carbide }
}
contour precision_pocket {
  rect center: (0mm, 0mm), size: (76mm, 52mm), corner_rad: 4mm
}
setup "Op 1 - Auto Finish" (axis: +Z) {
  workholding { type: vise, grip_z: 8mm, jaw_top_z: -22mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }
  step "1.1 Auto Rough + Rest + Finish" {
    pocket {
      tools: auto
      finish: true
      boundary: precision_pocket
      z_top: 0mm
      z_bottom: -12mm
      leave_wall: 0mm
    }
  }
}
"#;

    let res = compile_and_verify_clean(src, "mitsubishi_m80");
    assert_eq!(res.multi_tool_plans.len(), 1);
    let plan = &res.multi_tool_plans[0];

    let roles: Vec<(&str, &str)> = plan
        .dispatched
        .iter()
        .map(|d| (d.tool.as_str(), d.role.as_str()))
        .collect();
    assert_eq!(
        roles,
        vec![
            ("rough_12", "hem_rough"),
            ("finish_6", "rest_rough"),
            ("finish_6", "finish_wall"),
        ],
        "Expected rough_12 -> finish_6 rest -> finish_6 finish_wall, got {:?}",
        plan.dispatched
    );

    // Ensure non-mill tools (probe, drill, tap, chamfer) were never dispatched or errored
    for d in &plan.dispatched {
        assert!(!matches!(
            d.tool.as_str(),
            "probe_1" | "drill_8" | "tap_m8" | "chamfer_10"
        ));
    }

    // Confirm motion plan contains a profile_inside op executed with finish_6!
    let mp = res.motion_plan.as_ref().expect("motion_plan missing");
    let mut active_tool = String::new();
    let mut has_finish_profile = false;
    for m in &mp.setups[0].moves {
        if m.kind == "tool_change" {
            if let Some(ref tn) = m.tool_name {
                active_tool = tn.clone();
            }
        }
        if m.op_kind == "profile_inside" && active_tool == "finish_6" {
            has_finish_profile = true;
            break;
        }
    }
    assert!(
        has_finish_profile,
        "finish: true must emit a profile_inside pass with finish_6"
    );

    // Also verify `level_rough` with `tools: auto` works cleanly!
    let lr_src = src.replace("\n    pocket {", "\n    level_rough {");
    let lr_res = compile_and_verify_clean(&lr_src, "mitsubishi_m80");
    assert_eq!(lr_res.multi_tool_plans.len(), 1);
    assert!(lr_res.multi_tool_plans[0]
        .dispatched
        .iter()
        .any(|d| d.role == "finish_wall"));
}

#[test]
fn test5_policies_short_reach_validation_and_schema() {
    // 5a. Policies: narrow-ish open plateau where face_63 clears ~18-22% of area (>=15% tool_life, <25% balanced)
    let policy_prog = |opt: &str, depth_mm: f64, width_mm: f64, height_mm: f64| -> String {
        let cx = 80.0 - width_mm * 0.5;
        let cy = -50.0 + height_mm * 0.5;
        format!(
            r#"clearnc v1
program "MultiTool_Policy_{opt}" {{
  flavor:   mill_3axis
  units:    metric
  material: "6061" (95 HB)
}}
stock {{ form: block, size: (160mm, 100mm, 30mm) }}
tools {{
  tool face_63  {{ pocket: 1, type: face_mill,     dia: 63mm, flutes: 5, flute_len: 6mm,  reach: 45mm, holder_dia: 50mm, center_cutting: false, material: coated_carbide }}
  tool rough_12 {{ pocket: 2, type: flat_end_mill, dia: 12mm, flutes: 3, flute_len: 28mm, reach: 36mm, shank_dia: 12mm, holder_dia: 40mm, center_cutting: true, material: carbide }}
}}
contour step_zone {{
  rect center: ({cx:.2}mm, {cy:.2}mm), size: ({width_mm:.2}mm, {height_mm:.2}mm), corner_rad: 8mm
}}
setup "Op 1 - Policy Test" (axis: +Z) {{
  workholding {{ type: vise, grip_z: 6mm, jaw_top_z: -24mm }}
  datum {{ work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }}
  safety {{ retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }}
  step "1.1 Step" {{
    pocket {{
      tools: [face_63, rough_12]
      optimize: {opt}
      boundary: step_zone
      z_top: 0mm
      z_bottom: -{depth_mm:.2}mm
      leave_wall: 0.25mm
    }}
  }}
}}
"#
        )
    };

    // Case A: Concave L-shaped open pocket where face_63 reaches ~18-22% of total area
    // (wide open corner shelf at +X,-Y connected to a 34mm narrow closed channel where Ø63 cannot fit):
    // >= 15% & >= 400mm² (tool_life DISPATCHES face_63), < 25% (balanced SKIPS face_63)!
    let l_policy_prog = |opt: &str| -> String {
        format!(
            r#"clearnc v1
program "MultiTool_LShape_Policy_{opt}" {{
  flavor:   mill_3axis
  units:    metric
  material: "6061" (95 HB)
}}
stock {{ form: block, size: (160mm, 100mm, 30mm) }}
tools {{
  tool face_63  {{ pocket: 1, type: face_mill,     dia: 63mm, flutes: 5, flute_len: 6mm,  reach: 45mm, holder_dia: 50mm, center_cutting: false, material: coated_carbide }}
  tool rough_12 {{ pocket: 2, type: flat_end_mill, dia: 12mm, flutes: 3, flute_len: 28mm, reach: 36mm, shank_dia: 12mm, holder_dia: 40mm, center_cutting: true, material: carbide }}
}}
contour l_step_zone {{
  polygon points: [
    (48mm, -50mm),
    (80mm, -50mm),
    (80mm, -8mm),
    (-68mm, -8mm),
    (-68mm, -42mm),
    (48mm, -42mm)
  ]
}}
setup "Op 1 - L-Shape Policy Test" (axis: +Z) {{
  workholding {{ type: vise, grip_z: 6mm, jaw_top_z: -24mm }}
  datum {{ work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }}
  safety {{ retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }}
  step "1.1 L-Step" {{
    pocket {{
      tools: [face_63, rough_12]
      optimize: {opt}
      boundary: l_step_zone
      z_top: 0mm
      z_bottom: -12mm
      leave_wall: 0.25mm
    }}
  }}
}}
"#
        )
    };
    let res_tl = compile_and_verify_clean(&l_policy_prog("tool_life"), "mitsubishi_m80");
    let res_bal_narrow = compile_and_verify_clean(&l_policy_prog("balanced"), "mitsubishi_m80");
    assert!(
        res_tl.multi_tool_plans[0]
            .dispatched
            .iter()
            .any(|d| d.tool == "face_63"),
        "tool_life should dispatch face_63 on medium-narrow open zone (~20% area), got {:?}",
        res_tl.multi_tool_plans[0]
    );
    assert!(
        res_bal_narrow.multi_tool_plans[0]
            .skipped
            .iter()
            .any(|s| s.tool == "face_63"),
        "balanced should skip face_63 on narrow open zone (<25% area), got {:?}",
        res_bal_narrow.multi_tool_plans[0]
    );

    // Case B: Medium open step in 6061 Al (50x40x12mm -> face_63 clears >70% & >1200mm²,
    // deep-flute HEM rough_12 in 1 tool is slightly faster than Plan A with 15s tool change,
    // yet Plan A is within 15% of Plan B: `fastest` SKIPS face_63 while `balanced` & `tool_life` DISPATCH face_63!)
    let res_fast = compile_and_verify_clean(&policy_prog("fastest", 12.0, 50.0, 40.0), "mitsubishi_m80");
    let res_bal_med = compile_and_verify_clean(&policy_prog("balanced", 12.0, 50.0, 40.0), "mitsubishi_m80");
    let res_tl_med =
        compile_and_verify_clean(&policy_prog("tool_life", 12.0, 50.0, 40.0), "mitsubishi_m80");
    assert!(
        res_fast.multi_tool_plans[0]
            .skipped
            .iter()
            .any(|s| s.tool == "face_63"),
        "fastest should skip face_63 when 1-tool HEM rough_12 is strictly faster including 15s tool change, got {:?}",
        res_fast.multi_tool_plans[0]
    );
    assert!(
        res_bal_med.multi_tool_plans[0]
            .dispatched
            .iter()
            .any(|d| d.tool == "face_63"),
        "balanced should dispatch face_63 when Plan A is within 15% of Plan B on >=25% open slab, got {:?}",
        res_bal_med.multi_tool_plans[0]
    );
    assert!(
        res_tl_med.multi_tool_plans[0]
            .dispatched
            .iter()
            .any(|d| d.tool == "face_63"),
        "tool_life should dispatch face_63 on open slab"
    );

    // 5b. Short-reach tool skipping
    let short_reach_src = r#"clearnc v1
program "MultiTool_ShortReach" {
  flavor:   mill_3axis
  units:    metric
  material: "6061" (95 HB)
}
stock { form: block, size: (140mm, 100mm, 35mm) }
tools {
  tool short_12 { pocket: 1, type: flat_end_mill, dia: 12mm, flutes: 3, flute_len: 12mm, reach: 15mm, shank_dia: 12mm, holder_dia: 40mm, center_cutting: true, material: carbide }
  tool long_10  { pocket: 2, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 28mm, reach: 35mm, shank_dia: 10mm, holder_dia: 36mm, center_cutting: true, material: carbide }
}
contour deep_pocket {
  rect center: (0mm, 0mm), size: (70mm, 50mm), corner_rad: 8mm
}
setup "Op 1 - Deep Reach" (axis: +Z) {
  workholding { type: vise, grip_z: 8mm, jaw_top_z: -27mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }
  step "1.1 Deep Pocket" {
    pocket {
      tools: [short_12, long_10]
      boundary: deep_pocket
      z_top: 0mm
      z_bottom: -24mm
      leave_wall: 0.25mm
    }
  }
}
"#;
    let sr_res = compile_and_verify_clean(short_reach_src, "mitsubishi_m80");
    let sr_plan = &sr_res.multi_tool_plans[0];
    assert_eq!(sr_plan.dispatched.len(), 1);
    assert_eq!(sr_plan.dispatched[0].tool, "long_10");
    let sr_skip = sr_plan
        .skipped
        .iter()
        .find(|s| s.tool == "short_12")
        .expect("short_12 must be skipped");
    assert!(
        sr_skip.reason.contains("reach") && sr_skip.reason.contains("15.0mm"),
        "Expected crisp reach skip reason, got: {}",
        sr_skip.reason
    );

    // 5c. Validation errors: incompatible cutter (drill/tap) and ambiguous `tool` + `tools`
    let bad_cutter_src = r#"clearnc v1
program "BadCutter" {
  flavor: mill_3axis
  units: metric
  material: "6061"
}
stock { form: block, size: (100mm, 80mm, 25mm) }
tools {
  tool rough_12 { pocket: 1, type: flat_end_mill, dia: 12mm, flutes: 3, flute_len: 24mm, reach: 30mm, center_cutting: true }
  tool drill_8  { pocket: 2, type: twist_drill,   dia: 8mm,  flutes: 2, flute_len: 40mm, reach: 50mm, angle: 118deg }
}
contour c1 { rect center: (0mm, 0mm), size: (50mm, 40mm), corner_rad: 5mm }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 6mm, jaw_top_z: -19mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "1" {
    pocket { tools: [rough_12, drill_8], boundary: c1, z_top: 0mm, z_bottom: -10mm }
  }
}
"#;
    let (rep_bad, _) = validate_source(bad_cutter_src);
    assert!(
        !rep_bad.ok()
            && rep_bad
                .diagnostics
                .iter()
                .any(|d| d.rule == "multi_tool_incompatible_cutter"),
        "Expected multi_tool_incompatible_cutter error, got:\n{}",
        rep_bad.format_human()
    );

    let ambig_src = bad_cutter_src.replace(
        "tools: [rough_12, drill_8]",
        "tool: rough_12, tools: [rough_12]",
    );
    let (rep_ambig, _) = validate_source(&ambig_src);
    assert!(
        !rep_ambig.ok()
            && rep_ambig
                .diagnostics
                .iter()
                .any(|d| d.rule == "multi_tool_ambiguous_tool_field"),
        "Expected multi_tool_ambiguous_tool_field error, got:\n{}",
        rep_ambig.format_human()
    );

    // 5d. Schema exposes `tools`, `optimize`, `finish` on both `pocket` and `level_rough`
    let schema = build_schema();
    for op_name in ["pocket", "level_rough"] {
        let op_s = schema
            .operations
            .iter()
            .find(|o| o.name == op_name)
            .unwrap_or_else(|| panic!("schema missing op {op_name}"));
        let tool_p = op_s.params.iter().find(|p| p.name == "tool").unwrap();
        assert!(!tool_p.required, "tool must be optional on {op_name}");
        assert!(op_s.params.iter().any(|p| p.name == "tools"));
        assert!(op_s.params.iter().any(|p| p.name == "optimize"));
        assert!(op_s.params.iter().any(|p| p.name == "finish"));
    }

    // 5e. Normal single-tool program omits `multi_tool_plans` completely from serialized JSON
    let single_src = bad_cutter_src.replace("tools: [rough_12, drill_8]", "tool: rough_12");
    let single_res = compile_and_verify_clean(&single_src, "mitsubishi_m80");
    assert!(single_res.multi_tool_plans.is_empty());
    let single_json = serde_json::to_string(&single_res).unwrap();
    assert!(
        !single_json.contains("multi_tool_plans"),
        "Single-tool program must omit empty multi_tool_plans from JSON"
    );
}

#[test]
fn test6_three_tool_open_step_with_finish_true_zero_sim05_and_safety_certified() {
    // Live browser preview regression: 3-tool open step in 4140 steel with `finish: true`
    // expands 4 sub-ops (face_63 pocket, rough_12 rest_pocket, finish_6 rest_pocket, finish_6 profile_inside)
    // all sharing the same source_line.
    // Must produce:
    //  - 0 CNC-SIM05 unplanned engagement spike warnings (no cross-tool planned-engagement collision AND
    //    face_63 enters from open air along the open pass-start edge instead of plunging nose-first 99% D)
    //  - 0 High-Risk diagnostics
    //  - 0 collisions, 0 part gouges (even when `leave_floor: 0.15mm` is paired with `finish: true`)
    //  - Clean Safety Certified status!
    let make_src = |leave_floor_line: &str| {
        format!(
            r#"clearnc v1
program "MultiTool_OpenStep_Finish" {{
  flavor:   mill_3axis
  units:    metric
  material: "4140" (220 HB)
}}
stock {{ form: block, size: (160mm, 100mm, 30mm) }}
tools {{
  tool face_63  {{ pocket: 1, type: face_mill,     dia: 63mm, flutes: 5, flute_len: 6mm,  reach: 45mm, holder_dia: 50mm, center_cutting: false, material: coated_carbide }}
  tool rough_12 {{ pocket: 2, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 28mm, reach: 36mm, shank_dia: 12mm, holder_dia: 40mm, center_cutting: true, material: coated_carbide }}
  tool finish_6 {{ pocket: 3, type: flat_end_mill, dia: 6mm,  flutes: 4, flute_len: 24mm, reach: 30mm, shank_dia: 6mm,  holder_dia: 32mm, center_cutting: true, material: coated_carbide }}
}}
contour main_cavity {{
  rect center: (10mm, -10mm), size: (140mm, 80mm), corner_rad: 4mm
}}
setup "Op 1 - Wide Open Step" (axis: +Z) {{
  workholding {{ type: vise, grip_z: 6mm, jaw_top_z: -24mm }}
  datum {{ work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }}
  safety {{ retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }}
  step "1.1 Multi-Tool Open Step" {{
    pocket {{
      tools: [face_63, rough_12, finish_6]
      optimize: balanced
      finish: true
      boundary: main_cavity
      z_top: 0mm
      z_bottom: -20mm
      leave_wall: 0.25mm
      {leave_floor_line}
    }}
  }}
}}
"#
        )
    };

    for leave_floor_line in ["leave_floor: 0.15mm", "leave_floor: 0mm"] {
        let src = make_src(leave_floor_line);
        let res = compile_and_verify_clean(&src, "mitsubishi_m80");
        assert_eq!(res.multi_tool_plans.len(), 1);
        let plan = &res.multi_tool_plans[0];
        let roles: Vec<(&str, &str)> = plan
            .dispatched
            .iter()
            .map(|d| (d.tool.as_str(), d.role.as_str()))
            .collect();
        assert_eq!(
            roles,
            vec![
                ("face_63", "bulk_face"),
                ("rough_12", "hem_rough"),
                ("finish_6", "rest_rough"),
                ("finish_6", "finish_wall"),
            ],
            "Expected all 4 roles dispatched for {leave_floor_line}, got {:?}",
            plan.dispatched
        );

        let sim = res.simulation.as_ref().expect("simulation missing");
        let sim05_warnings: Vec<_> = sim
            .all_warnings()
            .into_iter()
            .filter(|w| w.code == "CNC-SIM05")
            .collect();
        assert!(
            sim05_warnings.is_empty(),
            "Expected 0 CNC-SIM05 warnings for {leave_floor_line}, got {:?}",
            sim05_warnings
        );

        let diag_sim05: Vec<_> = res
            .validation
            .diagnostics
            .iter()
            .filter(|d| d.code == "CNC-SIM05")
            .collect();
        assert!(
            diag_sim05.is_empty(),
            "Expected 0 CNC-SIM05 validation diagnostics for {leave_floor_line}, got {:?}",
            diag_sim05
        );

        let high_risk: Vec<_> = res
            .validation
            .diagnostics
            .iter()
            .filter(|d| d.risk_tier.as_deref() == Some("high"))
            .collect();
        assert!(
            high_risk.is_empty(),
            "Expected 0 High-Risk diagnostics (clean Safety Certified) for {leave_floor_line}, got {:?}",
            high_risk
        );
    }
}
