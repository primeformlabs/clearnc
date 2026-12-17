//! Integration & physics-safety regression suite for:
//! - ClearNC #83: Automatic drill-then-enlarge (`bore` / `circle_mill` with `tools: auto` / `tools: [...]`)
//! - ClearNC #84: Automatic open-air entry pilot drills for narrow closed `slot` ops (`entry: auto` / `tools: auto`)

use clearnc::exact_session::{
    parse_exact_frame_binary, ExactSessionOptions, ExactSimSession, FLAG_WATERTIGHT,
};
use clearnc::{build_schema, compile_program_full, validate_source, CompileResult};

fn compile_and_verify_clean(src: &str, controller: &str) -> CompileResult {
    let res = compile_program_full(
        src,
        Some(controller),
        None,
        Some(2705),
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
    res
}

// ============================================================================
// ClearNC #83 — Automatic Drill-then-Enlarge (`bore` / `circle_mill`)
// ============================================================================

#[test]
fn test83_1_blind_bore_twist_drill_spot_flat_bottom_guard_and_finish() {
    let src = r#"clearnc v1
program "Issue83_BlindBore_DrillThenEnlarge" {
  flavor:   mill_3axis
  units:    metric
  material: "4140" (220 HB)
}
stock { form: block, size: (120mm, 80mm, 30mm) }
tools {
  tool spot_10  { pocket: 1, type: spot_drill,    dia: 10mm, angle: 120deg, flute_len: 16mm, reach: 35mm, material: coated_carbide }
  tool drill_8  { pocket: 2, type: twist_drill,   dia: 8mm,  angle: 118deg, flute_len: 40mm, reach: 50mm, material: coated_carbide }
  tool drill_16 { pocket: 3, type: twist_drill,   dia: 16mm, angle: 118deg, flute_len: 50mm, reach: 60mm, material: coated_carbide }
  tool drill_24 { pocket: 4, type: twist_drill,   dia: 24mm, angle: 118deg, flute_len: 60mm, reach: 70mm, material: coated_carbide }
  tool em_10    { pocket: 5, type: flat_end_mill, dia: 10mm, flutes: 4, flute_len: 26mm, reach: 34mm, material: coated_carbide }
  tool em_12    { pocket: 6, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 28mm, reach: 36mm, material: coated_carbide }
}
setup "Op 1 - Blind Precision Bores" (axis: +Z) {
  workholding { type: vise, grip_z: 6mm, jaw_top_z: -24mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }
  step "1.1 Multi-Tool Blind Bores" {
    bore {
      tools: auto
      finish: true
      at: [(-25mm, 0mm), (25mm, 0mm)]
      dia: 24mm
      z_top: 0mm
      z_bottom: -18mm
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
            ("spot_10", "spot_drill"),
            ("drill_16", "pilot_drill"),
            ("em_12", "helical_bore"),
        ],
        "Expected spot_10 -> drill_16 -> em_12 dispatch, got {:?}",
        plan.dispatched
    );
    // drill_24 must be skipped (exceeds bore_dia - 0.5mm), drill_8 skipped (smaller than drill_16)
    assert!(
        plan.skipped.iter().any(|s| s.tool == "drill_24"),
        "Expected drill_24 in skipped list: {:?}",
        plan.skipped
    );

    // Blind flat-bottom guard: verify programmed drill tip Z stops strictly >= -18.0 + 0.20 = -17.80mm!
    let mp = res.motion_plan.as_ref().expect("motion_plan missing");
    let drill_moves: Vec<_> = mp.setups[0]
        .moves
        .iter()
        .filter(|m| m.op_kind == "drill" && matches!(m.kind.as_str(), "cycle_drill" | "cycle_peck"))
        .collect();
    assert_eq!(drill_moves.len(), 2, "Expected 2 pilot drill cycles");
    for dm in &drill_moves {
        let z_tip = dm.z.expect("drill cycle missing Z");
        assert!(
            z_tip >= -17.80 - 1e-6,
            "Blind flat-bottom guard violated! Drill tip Z={z_tip:.3}mm must stay >= -17.80mm (0.20mm above -18.0mm)"
        );
        assert_eq!(
            dm.meta.get("depth_ref").and_then(|v| v.as_str()),
            Some("tip"),
            "Pilot drill must use depth_ref: tip"
        );
    }

    // Verify helical bore reaches exact z_bottom = -18.0mm and includes finish pass with wear comp
    let bore_arcs: Vec<_> = mp.setups[0]
        .moves
        .iter()
        .filter(|m| m.op_kind == "bore" && matches!(m.kind.as_str(), "arc_cw" | "arc_ccw"))
        .collect();
    assert!(!bore_arcs.is_empty(), "Expected helical bore arc moves");
    let min_bore_z = bore_arcs
        .iter()
        .filter_map(|m| m.z)
        .fold(f64::INFINITY, f64::min);
    assert!(
        (min_bore_z - (-18.0)).abs() < 0.01,
        "Expected helical bore to reach exact floor Z=-18.0mm, got {min_bore_z:.3}"
    );
    assert!(
        bore_arcs
            .iter()
            .any(|m| m.meta.get("comp_mode").and_then(|v| v.as_str()) == Some("wear")),
        "Expected finish: true to emit wear-compensated finish helical pass"
    );

    // Zero drill-safety warnings in validation & process_health
    let bad_warnings: Vec<_> = res
        .validation
        .diagnostics
        .iter()
        .filter(|w| {
            matches!(
                w.rule.as_str(),
                "spot_dia_exceeds_drill_dia"
                    | "spot_angle_sharper_than_drill"
                    | "mill_stainless_drill_missing_spot"
                    | "udrill_prior_spot_or_pilot"
                    | "drill_stock_bottom_breakthrough"
            )
        })
        .collect();
    assert!(
        bad_warnings.is_empty(),
        "Unexpected drilling safety warnings: {:?}",
        bad_warnings
    );

    // Watertight Exact 3D verification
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
    assert!((parsed.flags & FLAG_WATERTIGHT) != 0);
}

#[test]
fn test83_2_blind_large_bore_center_cone_cleanup_covers_center() {
    // Ø36mm × 18mm blind bore with Ø20mm twist pilot (cone = 6.01mm) + Ø10mm endmill:
    // outer rough ring starts at r_orb = (10 - 5) + 3.5 = 8.5mm > r_tool (5mm), so inner blind
    // floor-cleanup pass MUST sweep the center from full_dia_z down to -18mm!
    let src = r#"clearnc v1
program "Issue83_LargeBlindBore_CenterClean" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6"
}
stock { form: block, size: (100mm, 100mm, 30mm) }
tools {
  tool spot_12  { pocket: 1, type: spot_drill,    dia: 12mm, angle: 120deg, flute_len: 18mm, reach: 35mm, material: coated_carbide }
  tool drill_20 { pocket: 2, type: twist_drill,   dia: 20mm, angle: 118deg, flute_len: 60mm, reach: 70mm, material: coated_carbide }
  tool em_10    { pocket: 3, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 26mm, reach: 34mm, material: coated_carbide }
}
setup "Op 1 - Large Blind Bore" (axis: +Z) {
  workholding { type: vise, grip_z: 6mm, jaw_top_z: -24mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }
  step "1.1 Large Blind Circle Mill" {
    circle_mill {
      tools: [spot_12, drill_20, em_10]
      at: [(0mm, 0mm)]
      dia: 36mm
      z_top: 0mm
      z_bottom: -18mm
    }
  }
}
"#;

    let res = compile_and_verify_clean(src, "fanuc_mill");
    assert_eq!(res.multi_tool_plans.len(), 1);
    let plan = &res.multi_tool_plans[0];
    assert!(
        plan.dispatched.iter().any(|d| d.tool == "drill_20" && d.role == "pilot_drill"),
        "Expected drill_20 pilot dispatch: {:?}",
        plan.dispatched
    );

    // Check that at least one helical arc at Z=-18.0mm has orbit radius <= r_tool (5.0mm) so center (0,0) is milled flat!
    let mp = res.motion_plan.as_ref().expect("motion_plan");
    let has_center_covering_floor_arc = mp.setups[0].moves.iter().any(|m| {
        if m.op_kind != "circle_mill" || !matches!(m.kind.as_str(), "arc_cw" | "arc_ccw") {
            return false;
        }
        let z_ok = m.z.is_some_and(|z| (z - (-18.0)).abs() < 0.05);
        let r_orb = m.i.unwrap_or(0.0).hypot(m.j.unwrap_or(0.0));
        z_ok && r_orb > 0.1 && r_orb <= 5.05
    });
    assert!(
        has_center_covering_floor_arc,
        "Expected inner blind-floor cleanup helical pass (orbit_r <= r_tool=5mm) at Z=-18.0mm to eliminate drill cone nub!"
    );
}

#[test]
fn test83_3_udrill_pilot_never_spot_drilled_and_through_hole_clearance_guards() {
    // Part A: Through-hole Ø30mm × 22mm with U-drill + spot_drill in crib + `max_drill_tip_z: -21.0mm`
    let src_max_tip = r#"clearnc v1
program "Issue83_UDrill_ThroughGuard_MaxTip" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6"
}
stock { form: block, size: (120mm, 80mm, 22mm) }
tools {
  tool spot_10  { pocket: 1, type: spot_drill,    dia: 10mm, angle: 90deg,  flute_len: 16mm, reach: 35mm, material: coated_carbide }
  tool udrill_20 { pocket: 2, type: u_drill,      dia: 20mm, flutes: 2,     flute_len: 60mm, reach: 70mm, coolant_type: tsc, material: coated_carbide }
  tool em_12    { pocket: 3, type: flat_end_mill, dia: 12mm, flutes: 3,     flute_len: 30mm, reach: 40mm, material: coated_carbide }
}
setup "Op 1 - Through Bore U-Drill" (axis: +Z) {
  workholding { type: vise, grip_z: 6mm, jaw_top_z: -16mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb, max_drill_tip_z: -21.0mm }
  step "1.1 Through Bore" {
    bore {
      tools: auto
      at: [(-20mm, 0mm), (20mm, 0mm)]
      dia: 30mm
      z_top: 0mm
      z_bottom: -22mm
    }
  }
}
"#;

    let res = compile_and_verify_clean(src_max_tip, "haas_vf2ss");
    assert_eq!(res.multi_tool_plans.len(), 1);
    let plan = &res.multi_tool_plans[0];
    let roles: Vec<(&str, &str)> = plan
        .dispatched
        .iter()
        .map(|d| (d.tool.as_str(), d.role.as_str()))
        .collect();
    assert_eq!(
        roles,
        vec![("udrill_20", "pilot_drill"), ("em_12", "helical_bore")],
        "U-drill MUST NEVER be preceded by spot_drill! Got {:?}",
        plan.dispatched
    );

    let mp = res.motion_plan.as_ref().expect("motion_plan");
    for dm in mp.setups[0]
        .moves
        .iter()
        .filter(|m| m.op_kind == "drill" && matches!(m.kind.as_str(), "cycle_drill" | "cycle_peck"))
    {
        let z_tip = dm.z.expect("drill cycle Z");
        assert!(
            z_tip >= -21.0 - 1e-6,
            "Through-hole max_drill_tip_z violated! Got Z={z_tip:.3}mm < -21.0mm"
        );
    }

    // Part B: Modeled under-support parallel right below the bore (`z_top: -22mm`, XY overlapping hole)
    let src_under_support = r#"clearnc v1
program "Issue83_ThroughGuard_UnderSupport" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6"
}
stock { form: block, size: (120mm, 80mm, 22mm) }
tools {
  tool drill_16 { pocket: 1, type: twist_drill,   dia: 16mm, angle: 118deg, flute_len: 50mm, reach: 60mm, material: coated_carbide }
  tool em_12    { pocket: 2, type: flat_end_mill, dia: 12mm, flutes: 3,     flute_len: 30mm, reach: 40mm, material: coated_carbide }
}
setup "Op 1 - Support Guard" (axis: +Z) {
  workholding {
    type: vise, grip_z: 6mm, jaw_top_z: -16mm, parallels_top_z: -22mm,
    parallels: [parallel(name: "center_riser", center: (0mm, 0mm), size: (30mm, 60mm), z_top: -22mm)]
  }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }
  step "1.1 Bore Over Riser" {
    bore {
      tools: auto
      at: [(0mm, 0mm)]
      dia: 26mm
      z_top: 0mm
      z_bottom: -22mm
    }
  }
}
"#;
    let res_sup = compile_and_verify_clean(src_under_support, "haas_vf2ss");
    let mp_sup = res_sup.motion_plan.as_ref().expect("motion_plan");
    for dm in mp_sup.setups[0]
        .moves
        .iter()
        .filter(|m| m.op_kind == "drill" && matches!(m.kind.as_str(), "cycle_drill" | "cycle_peck"))
    {
        let z_tip = dm.z.expect("drill cycle Z");
        assert!(
            z_tip >= -21.80,
            "Under-support clearance violated! Drill tip Z={z_tip:.3}mm collided with riser z_top=-22mm"
        );
    }
}

#[test]
fn test83_4_shallow_bore_prior_pilot_and_explicit_single_tool_preservation() {
    // 1. Shallow bore (depth 4mm < 5mm) skips pilot drilling cleanly
    let src_shallow = r#"clearnc v1
program "Issue83_ShallowBore" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6"
}
stock { form: block, size: (100mm, 80mm, 20mm) }
tools {
  tool drill_12 { pocket: 1, type: twist_drill,   dia: 12mm, angle: 118deg, flute_len: 40mm, reach: 50mm, material: coated_carbide }
  tool em_10    { pocket: 2, type: flat_end_mill, dia: 10mm, flutes: 3,     flute_len: 25mm, reach: 35mm, material: coated_carbide }
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 6mm, jaw_top_z: -14mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }
  step "1.1 Shallow Bore" {
    bore { tools: auto, at: [(0mm, 0mm)], dia: 20mm, z_top: 0mm, z_bottom: -4mm }
  }
}
"#;
    let res_sh = compile_and_verify_clean(src_shallow, "mitsubishi_m80");
    assert_eq!(res_sh.multi_tool_plans.len(), 1);
    assert!(
        res_sh.multi_tool_plans[0]
            .dispatched
            .iter()
            .all(|d| d.role != "pilot_drill"),
        "Shallow 4mm bore should skip pilot drilling: {:?}",
        res_sh.multi_tool_plans[0].dispatched
    );
    assert!(
        res_sh.multi_tool_plans[0]
            .skipped
            .iter()
            .any(|s| s.tool == "drill_12"),
        "drill_12 should appear in skipped list with depth rationale"
    );

    // 2. Prior coaxial pilot drill earlier in setup prevents duplicate pilot drill
    let src_prior = r#"clearnc v1
program "Issue83_PriorCoaxialPilot" {
  flavor:   mill_3axis
  units:    metric
  material: "4140" (220 HB)
}
stock { form: block, size: (100mm, 80mm, 30mm) }
tools {
  tool drill_12 { pocket: 1, type: twist_drill,   dia: 12mm, angle: 118deg, flute_len: 45mm, reach: 55mm, material: coated_carbide }
  tool drill_14 { pocket: 2, type: twist_drill,   dia: 14mm, angle: 118deg, flute_len: 45mm, reach: 55mm, material: coated_carbide }
  tool em_10    { pocket: 3, type: flat_end_mill, dia: 10mm, flutes: 4,     flute_len: 26mm, reach: 36mm, material: coated_carbide }
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 6mm, jaw_top_z: -24mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }
  step "1.1 Existing Pilot" {
    drill { tool: drill_12, at: [(0mm, 0mm)], z_top: 0mm, depth: 17mm, depth_ref: tip }
  }
  step "1.2 Enlarge Bore" {
    bore { tools: auto, at: [(0mm, 0mm)], dia: 22mm, z_top: 0mm, z_bottom: -18mm }
  }
}
"#;
    let res_pr = compile_and_verify_clean(src_prior, "mitsubishi_m80");
    assert_eq!(res_pr.multi_tool_plans.len(), 1);
    assert!(
        res_pr.multi_tool_plans[0]
            .dispatched
            .iter()
            .all(|d| d.role != "pilot_drill"),
        "Prior coaxial pilot should prevent injecting another pilot drill: {:?}",
        res_pr.multi_tool_plans[0].dispatched
    );

    // 3. Explicit single-tool `bore` (no `tools:`) keeps exact single-tool behavior (zero breaking changes)
    let src_explicit = r#"clearnc v1
program "Issue83_ExplicitSingleTool" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6"
}
stock { form: block, size: (100mm, 80mm, 30mm) }
tools {
  tool drill_14 { pocket: 1, type: twist_drill,   dia: 14mm, angle: 118deg, flute_len: 45mm, reach: 55mm, material: coated_carbide }
  tool em_10    { pocket: 2, type: flat_end_mill, dia: 10mm, flutes: 3,     flute_len: 26mm, reach: 36mm, material: coated_carbide }
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 6mm, jaw_top_z: -24mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }
  step "1.1 Single Tool Bore" {
    bore { tool: em_10, at: [(0mm, 0mm)], dia: 20mm, z_top: 0mm, z_bottom: -18mm }
  }
}
"#;
    let res_ex = compile_and_verify_clean(src_explicit, "mitsubishi_m80");
    assert!(
        res_ex.multi_tool_plans.is_empty(),
        "Explicit single-tool bore must not produce multi_tool_plans"
    );
    let mp_ex = res_ex.motion_plan.as_ref().expect("motion_plan");
    assert!(
        mp_ex.setups[0].moves.iter().all(|m| m.op_kind != "drill"),
        "Explicit single-tool bore must never inject a pilot drill"
    );
}

// ============================================================================
// ClearNC #84 — Automatic Open-Air Entry Pilot Drills for Narrow Closed Slots
// ============================================================================

#[test]
fn test84_1_narrow_closed_slot_entry_auto_injects_guarded_pilot_and_flat_floor() {
    let src = r#"clearnc v1
program "Issue84_NarrowClosedSlot_EntryAuto" {
  flavor:   mill_3axis
  units:    metric
  material: "304SS"
}
stock { form: block, size: (120mm, 80mm, 25mm) }
tools {
  tool spot_10  { pocket: 1, type: spot_drill,    dia: 10mm, angle: 140deg, flute_len: 16mm, reach: 35mm, material: coated_carbide }
  tool drill_5  { pocket: 2, type: twist_drill,   dia: 5mm,  angle: 135deg, flute_len: 35mm, reach: 45mm, material: coated_carbide }
  tool drill_9  { pocket: 3, type: twist_drill,   dia: 9mm,  angle: 135deg, flute_len: 45mm, reach: 55mm, material: coated_carbide }
  tool drill_98 { pocket: 4, type: twist_drill,   dia: 9.8mm, angle: 135deg, flute_len: 45mm, reach: 55mm, material: coated_carbide }
  tool em_8     { pocket: 5, type: flat_end_mill, dia: 8mm,  flutes: 4,     flute_len: 22mm, reach: 30mm, material: coated_carbide }
}
contour key_slot {
  slot from: (-20mm, 0mm), to: (20mm, 0mm), width: 10mm
}
setup "Op 1 - Narrow Closed Slot" (axis: +Z) {
  workholding { type: vise, grip_z: 6mm, jaw_top_z: -19mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }
  step "1.1 Narrow Closed Slot" {
    slot {
      tool: em_8
      contour: key_slot
      z_top: 0mm
      z_bottom: -14mm
      entry: auto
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
            ("spot_10", "spot_drill"),
            ("drill_9", "entry_pilot"),
            ("em_8", "slot_mill"),
        ],
        "Expected spot_10 -> drill_9 -> em_8 dispatch, got {:?}",
        plan.dispatched
    );
    // drill_98 must be skipped because 9.8mm > 10.0 - 0.5mm (fails >= 0.25mm wall clearance per side!)
    assert!(
        plan.skipped.iter().any(|s| s.tool == "drill_98"),
        "Expected drill_98 skipped for wall clearance violation: {:?}",
        plan.skipped
    );

    // Verify blind flat-bottom guard on entry pilot: tip Z >= -14.0 + 0.20 = -13.80mm!
    let mp = res.motion_plan.as_ref().expect("motion_plan");
    let drill_idx = mp.setups[0]
        .moves
        .iter()
        .position(|m| m.op_kind == "drill" && matches!(m.kind.as_str(), "cycle_drill" | "cycle_peck"))
        .expect("Expected entry pilot drill cycle move");
    let spot_idx = mp.setups[0]
        .moves
        .iter()
        .position(|m| m.op_kind == "spot_drill" && m.kind == "cycle_drill")
        .expect("Expected spot_drill cycle move");
    let slot_idx = mp.setups[0]
        .moves
        .iter()
        .position(|m| m.op_kind == "slot" && m.meta.get("pilot_entry_plunge").and_then(|v| v.as_bool()) == Some(true))
        .expect("Expected slot plunge into cleared entry pilot hole");

    // Verify strict precedence `spot_drill -> drill -> slot` even with optimize_tool_changes: true!
    assert!(
        spot_idx < drill_idx && drill_idx < slot_idx,
        "Expected strict order spot({spot_idx}) < drill({drill_idx}) < slot({slot_idx})"
    );
    let drill_z = mp.setups[0].moves[drill_idx].z.expect("drill Z");
    assert!(
        drill_z >= -13.80 - 1e-6,
        "Blind slot flat-bottom guard violated! Pilot tip Z={drill_z:.3}mm must stay >= -13.80mm"
    );

    // Verify entry pilot is also surfaced in `CompileResult::auto_derived_ops`!
    let has_auto_entry = res.auto_derived_ops.iter().any(|ao| {
        ao.op_kind == "slot"
            && ao
                .fields
                .iter()
                .any(|f| f.field == "entry" && f.value.contains("pilot_drill(drill_9"))
    });
    assert!(
        has_auto_entry,
        "Expected slot entry pilot recorded in auto_derived_ops: {:?}",
        res.auto_derived_ops
    );
}

#[test]
fn test84_2_narrow_closed_slot_tools_auto_and_through_slot_support_avoidance() {
    // Through-slot (`z_bottom: -16mm` on 16mm plate) using `tools: auto`, where an under-support
    // parallel sits directly under the slot start point (-20, 0) while the midpoint (0, 0) is open!
    let src = r#"clearnc v1
program "Issue84_ThroughSlot_ToolsAuto_SupportGuard" {
  flavor:   mill_3axis
  units:    metric
  material: "4140" (220 HB)
}
stock { form: block, size: (120mm, 80mm, 16mm) }
tools {
  tool udrill_9 { pocket: 1, type: u_drill,       dia: 9mm,  flutes: 2, flute_len: 32mm, reach: 42mm, coolant_type: tsc, material: coated_carbide }
  tool em_8     { pocket: 2, type: flat_end_mill, dia: 8mm,  flutes: 4, flute_len: 22mm, reach: 30mm, material: coated_carbide }
  tool em_12    { pocket: 3, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 24mm, reach: 34mm, material: coated_carbide }
}
setup "Op 1 - Through Slot" (axis: +Z) {
  workholding {
    type: vise, grip_z: 5mm, jaw_top_z: -11mm, parallels_top_z: -16mm,
    parallels: [parallel(name: "left_support", center: (-25mm, 0mm), size: (30mm, 60mm), z_top: -16mm)]
  }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb, max_drill_tip_z: -16.5mm }
  step "1.1 Through Closed Slot" {
    slot {
      tools: auto
      path: line from (-20mm, 0mm) to (20mm, 0mm)
      width: 10mm
      z_top: 0mm
      z_bottom: -16mm
    }
  }
}
"#;

    let res = compile_and_verify_clean(src, "haas_vf2ss");
    assert_eq!(res.multi_tool_plans.len(), 1);
    let plan = &res.multi_tool_plans[0];
    let roles: Vec<(&str, &str)> = plan
        .dispatched
        .iter()
        .map(|d| (d.tool.as_str(), d.role.as_str()))
        .collect();
    assert_eq!(
        roles,
        vec![("udrill_9", "entry_pilot"), ("em_8", "slot_mill")],
        "Expected udrill_9 -> em_8 (no spot drill, em_12 skipped as > 10mm width): {:?}",
        plan.dispatched
    );

    // Entry pilot should prefer the unobstructed midpoint (0, 0) or right end (20, 0) instead of
    // (-20, 0) which sits directly above `left_support`!
    let mp = res.motion_plan.as_ref().expect("motion_plan");
    let dm = mp.setups[0]
        .moves
        .iter()
        .find(|m| m.op_kind == "drill" && matches!(m.kind.as_str(), "cycle_drill" | "cycle_peck"))
        .expect("Expected entry pilot drill move");
    let px = dm.x.unwrap_or(-999.0);
    assert!(
        px > -5.0,
        "Expected entry pilot to avoid under-support at X=-20mm and pick clear centerline point, got X={px:.2}mm"
    );
}

#[test]
fn test84_3_slot_never_injects_on_explicit_entry_open_edge_or_wide_slot() {
    // 1. Explicit `entry: ramp(angle: 3deg)` / `entry: helix(...)` / `entry: plunge` -> NEVER inject pilot!
    for entry_expr in ["ramp(angle: 3deg)", "helix(dia: 4mm, ramp: 3deg)", "plunge"] {
        let src = format!(
            r#"clearnc v1
program "Issue84_ExplicitEntry" {{
  flavor:   mill_3axis
  units:    metric
  material: "4140" (220 HB)
}}
stock {{ form: block, size: (120mm, 80mm, 25mm) }}
tools {{
  tool drill_9 {{ pocket: 1, type: twist_drill,   dia: 9mm, angle: 118deg, flute_len: 45mm, reach: 55mm, material: coated_carbide }}
  tool em_8    {{ pocket: 2, type: flat_end_mill, dia: 8mm, flutes: 4,     flute_len: 22mm, reach: 30mm, material: coated_carbide }}
}}
contour key_slot {{ slot from: (-20mm, 0mm), to: (20mm, 0mm), width: 10mm }}
setup "Op 1" (axis: +Z) {{
  workholding {{ type: vise, grip_z: 6mm, jaw_top_z: -19mm }}
  datum {{ work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }}
  safety {{ retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }}
  step "1.1 Explicit Entry" {{
    slot {{ tools: auto, contour: key_slot, z_top: 0mm, z_bottom: -14mm, entry: {entry_expr} }}
  }}
}}
"#
        );
        let res = compile_and_verify_clean(&src, "mitsubishi_m80");
        let mp = res.motion_plan.as_ref().expect("motion_plan");
        assert!(
            mp.setups[0].moves.iter().all(|m| m.op_kind != "drill"),
            "Explicit `entry: {entry_expr}` must NEVER inject a pilot drill!"
        );
    }

    // 2. Open-edge slot (reaches stock +X boundary at +60mm) -> NEVER inject pilot!
    let src_open = r#"clearnc v1
program "Issue84_OpenEdgeSlot" {
  flavor:   mill_3axis
  units:    metric
  material: "4140" (220 HB)
}
stock { form: block, size: (120mm, 80mm, 25mm) }
tools {
  tool drill_9 { pocket: 1, type: twist_drill,   dia: 9mm, angle: 118deg, flute_len: 45mm, reach: 55mm, material: coated_carbide }
  tool em_8    { pocket: 2, type: flat_end_mill, dia: 8mm, flutes: 4,     flute_len: 22mm, reach: 30mm, material: coated_carbide }
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 6mm, jaw_top_z: -19mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }
  step "1.1 Open Edge Slot" {
    slot {
      tool: em_8
      path: line from (10mm, 0mm) to (60mm, 0mm)
      width: 10mm
      z_top: 0mm
      z_bottom: -14mm
      entry: auto
    }
  }
}
"#;
    let res_open = compile_and_verify_clean(src_open, "mitsubishi_m80");
    assert!(
        res_open
            .motion_plan
            .as_ref()
            .unwrap()
            .setups[0]
            .moves
            .iter()
            .all(|m| m.op_kind != "drill"),
        "Open-edge slot must NEVER inject a pilot drill"
    );

    // 3. Wide closed slot (em_6 in 12mm wide slot -> 6/12 = 0.50 <= 0.70) -> NEVER inject pilot!
    let src_wide = r#"clearnc v1
program "Issue84_WideSlot" {
  flavor:   mill_3axis
  units:    metric
  material: "4140" (220 HB)
}
stock { form: block, size: (120mm, 80mm, 25mm) }
tools {
  tool drill_10 { pocket: 1, type: twist_drill,   dia: 10mm, angle: 118deg, flute_len: 45mm, reach: 55mm, material: coated_carbide }
  tool em_6     { pocket: 2, type: flat_end_mill, dia: 6mm,  flutes: 4,     flute_len: 20mm, reach: 28mm, material: coated_carbide }
}
contour wide_slot { slot from: (-20mm, 0mm), to: (20mm, 0mm), width: 12mm }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 6mm, jaw_top_z: -19mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }
  step "1.1 Wide Slot" {
    slot { tool: em_6, contour: wide_slot, z_top: 0mm, z_bottom: -14mm, entry: auto }
  }
}
"#;
    let res_wide = compile_and_verify_clean(src_wide, "mitsubishi_m80");
    assert!(
        res_wide
            .motion_plan
            .as_ref()
            .unwrap()
            .setups[0]
            .moves
            .iter()
            .all(|m| m.op_kind != "drill"),
        "Wide slot (tool_dia <= 0.70 * slot_width) must NOT inject a pilot drill"
    );

    // 4. Schema exposes `tools`, `optimize`, `finish`, `max_drill_tip_z` on `bore`/`circle_mill` and `tools`/`entry: auto` on `slot`
    let schema = build_schema();
    for kind in ["bore", "circle_mill"] {
        let spec = schema
            .operations
            .iter()
            .find(|o| o.name == kind && o.flavor == "mill_3axis")
            .unwrap_or_else(|| panic!("missing schema op {kind}"));
        for field in ["tools", "optimize", "finish", "max_drill_tip_z"] {
            assert!(
                spec.params.iter().any(|p| p.name == field),
                "schema op '{kind}' missing param '{field}'"
            );
        }
    }
    let slot_spec = schema
        .operations
        .iter()
        .find(|o| o.name == "slot" && o.flavor == "mill_3axis")
        .expect("missing schema op slot");
    assert!(slot_spec.params.iter().any(|p| p.name == "tools"));
    assert!(slot_spec.params.iter().any(|p| p.name == "max_drill_tip_z"));
    let entry_param = slot_spec
        .params
        .iter()
        .find(|p| p.name == "entry")
        .expect("missing slot entry param");
    assert!(
        entry_param.choices.iter().any(|v| v == "auto"),
        "slot entry schema should advertise 'auto'"
    );

    // 5. Validation rejects ambiguous `tool` + `tools` on bore and slot
    let bad_bore = r#"clearnc v1
program "BadAmbiguous" { flavor: mill_3axis, units: metric, material: "6061-T6" }
stock { form: block, size: (80mm, 80mm, 20mm) }
tools { tool em_8 { pocket: 1, type: flat_end_mill, dia: 8mm, flutes: 3, flute_len: 20mm, reach: 30mm } }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 6mm, jaw_top_z: -14mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "1" { bore { tool: em_8, tools: auto, at: [(0mm, 0mm)], dia: 16mm, z_top: 0mm, z_bottom: -10mm } }
}
"#;
    let (rep, _) = validate_source(bad_bore);
    assert!(
        rep.diagnostics
            .iter()
            .any(|e| e.code == "CNC-M15" && e.rule == "multi_tool_ambiguous_tool_field"),
        "Expected CNC-M15 ambiguous tool error, got {:?}",
        rep.diagnostics
    );
}

#[test]
fn test83_5_and_test84_4_economics_and_non_center_cutting_slot_pilot() {
    // 1. #83 Economics: Single shallow-ish 6mm bore in 6061 Aluminum under `optimize: fastest`
    //    where 15s tool-change penalty exceeds helical time savings -> skips pilot drill!
    let src_skip_tc = r#"clearnc v1
program "Issue83_SkipPilot_ToolChangePenalty" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6"
}
stock { form: block, size: (100mm, 80mm, 20mm) }
tools {
  tool spot_10  { pocket: 1, type: spot_drill,    dia: 10mm, angle: 120deg, flute_len: 16mm, reach: 35mm, material: coated_carbide }
  tool drill_10 { pocket: 2, type: twist_drill,   dia: 10mm, angle: 118deg, flute_len: 40mm, reach: 50mm, material: coated_carbide }
  tool em_10    { pocket: 3, type: flat_end_mill, dia: 10mm, flutes: 3,     flute_len: 25mm, reach: 35mm, material: coated_carbide }
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 6mm, jaw_top_z: -14mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }
  step "1.1 Single Moderate Bore" {
    bore {
      tools: auto
      optimize: fastest
      at: [(0mm, 0mm)]
      dia: 14mm
      z_top: 0mm
      z_bottom: -6mm
    }
  }
}
"#;
    let res_tc = compile_and_verify_clean(src_skip_tc, "mitsubishi_m80");
    assert_eq!(res_tc.multi_tool_plans.len(), 1);
    assert!(
        res_tc.multi_tool_plans[0]
            .dispatched
            .iter()
            .all(|d| d.role != "pilot_drill"),
        "Expected single 6mm Al bore to skip pilot due to tool-change penalty: {:?}",
        res_tc.multi_tool_plans[0].dispatched
    );
    assert!(
        res_tc.multi_tool_plans[0]
            .skipped
            .iter()
            .any(|s| s.tool == "drill_10" && s.reason.contains("tool-change")),
        "Expected drill_10 skipped with tool-change rationale: {:?}",
        res_tc.multi_tool_plans[0].skipped
    );

    // 2. #84 Non-center-cutting endmill (`center_cutting: false`) on narrow closed slot with
    //    `entry: auto` + full-diameter-clearing pilot drill -> zero CNC-M01 and zero CNC-SIM04!
    let src_ncc = r#"clearnc v1
program "Issue84_NonCenterCuttingSlot_Pilot" {
  flavor:   mill_3axis
  units:    metric
  material: "4140" (220 HB)
}
stock { form: block, size: (120mm, 80mm, 25mm) }
tools {
  tool spot_10 { pocket: 1, type: spot_drill,    dia: 10mm, angle: 120deg, flute_len: 16mm, reach: 35mm, material: coated_carbide }
  tool drill_9 { pocket: 2, type: twist_drill,   dia: 9mm,  angle: 118deg, flute_len: 45mm, reach: 55mm, material: coated_carbide }
  tool em_8    { pocket: 3, type: flat_end_mill, dia: 8mm,  flutes: 4,     flute_len: 22mm, reach: 30mm, center_cutting: false, material: coated_carbide }
}
contour narrow_slot { slot from: (-18mm, 0mm), to: (18mm, 0mm), width: 10mm }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 6mm, jaw_top_z: -19mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }
  step "1.1 Non-Center-Cutting Slot" {
    slot {
      tool: em_8
      contour: narrow_slot
      z_top: 0mm
      z_bottom: -12mm
      entry: auto
    }
  }
}
"#;
    let res_ncc = compile_and_verify_clean(src_ncc, "mitsubishi_m80");
    assert_eq!(res_ncc.multi_tool_plans.len(), 1);
    assert!(
        res_ncc.multi_tool_plans[0]
            .dispatched
            .iter()
            .any(|d| d.tool == "drill_9" && d.role == "entry_pilot"),
        "Expected drill_9 entry pilot for non-center-cutting slot endmill"
    );
}
