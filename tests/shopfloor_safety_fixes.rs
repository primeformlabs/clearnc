//! Regression tests for shop-floor safety fixes:
//! 1. Pocket wall backoff before rapid Z retract (`retract_backoff`, default 1.0mm).
//! 2. Safer auto `step_down` cap for small end mills (<= 8mm) in SUS304 `profile_inside`.

use clearnc::compile_program_full;

#[test]
fn pocket_backs_off_wall_before_rapid_z_retract() {
    let src = r#"clearnc v1
program "Wall_Backoff_Test" {
  flavor: mill_3axis
  units: metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (120mm, 90mm, 30mm) }
tools {
  tool em12 { pocket: 1, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 36mm, reach: 42mm, shank_dia: 12mm, holder_dia: 38mm, center_cutting: true, comp_mode: wear, material: coated_carbide }
}
contour open_bay {
  rect center: (-25mm, 0mm), size: (80mm, 50mm), corner_rad: 6mm
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -22mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }
  defaults { coolant: flood }
  step "HEM open bay" {
    pocket { tool: em12, boundary: open_bay, z_top: 0mm, z_bottom: -8.8mm, step_down: 4.4mm, step_over: 15%, leave_wall: 0.25mm, speed: 2050 rpm, feed: 430 mm/min }
  }
}
"#;

    let res = compile_program_full(src, Some("mitsubishi_m80"), None, None, None, Some("standard"));
    assert!(res.ok, "compile failed:\n{}", res.validation.format_human());
    let plan = res.motion_plan.as_ref().expect("motion_plan");
    let moves = &plan.setups[0].moves;

    let backoff_moves: Vec<_> = moves
        .iter()
        .filter(|m| m.op_kind == "pocket" && m.meta.get("wall_backoff").and_then(|v| v.as_bool()) == Some(true))
        .collect();
    assert!(
        !backoff_moves.is_empty(),
        "Expected at least one `wall_backoff` linear move before rapid Z retract!"
    );

    // Every wall_backoff move must be immediately followed by a rapid Z retract.
    for (idx, mv) in moves.iter().enumerate() {
        if mv.op_kind == "pocket" && mv.meta.get("wall_backoff").and_then(|v| v.as_bool()) == Some(true) {
            let next = moves.get(idx + 1).expect("move after wall_backoff");
            assert_eq!(next.kind, "rapid", "wall_backoff at idx {idx} should precede rapid Z retract");
            assert!(next.z.is_some(), "rapid move after wall_backoff should retract Z");
        }
    }

    let sim = res.simulation.as_ref().expect("simulation");
    assert_eq!(sim.collision_count, 0, "unexpected collisions: {:?}", sim.collisions);
}

#[test]
fn sus304_small_endmill_profile_inside_caps_auto_step_down() {
    let src = r#"clearnc v1
program "SUS304_Small_EM_Stepdown" {
  flavor: mill_3axis
  units: metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (100mm, 80mm, 25mm) }
tools {
  tool em12 { pocket: 1, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 36mm, reach: 42mm, shank_dia: 12mm, holder_dia: 38mm, center_cutting: true, comp_mode: wear, material: coated_carbide }
  tool em_6 { pocket: 2, type: flat_end_mill, dia: 6mm, flutes: 4, flute_len: 18mm, reach: 24mm, shank_dia: 6mm, holder_dia: 25mm, center_cutting: true, comp_mode: wear, material: coated_carbide }
}
contour slot_15 {
  slot from: (-20mm, 0mm), to: (20mm, 0mm), width: 15mm
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -20mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }
  defaults { coolant: flood }
  step "Rough pocket then finish 15mm slot with Ø6" {
    pocket         { tool: em12, boundary: slot_15, z_top: 0mm, z_bottom: -15mm, step_over: 15%, leave_wall: 0.25mm }
    profile_inside { tool: em_6, contour:  slot_15, z_top: 0mm, z_bottom: -15mm, comp_mode: wear, lead_in: arc(rad: 2mm) }
  }
}
"#;

    let res = compile_program_full(src, Some("mitsubishi_m80"), None, None, None, Some("standard"));
    assert!(res.ok, "compile failed:\n{}", res.validation.format_human());

    let plan = res.motion_plan.as_ref().expect("motion_plan");
    let mut z_levels: Vec<f64> = plan.setups[0]
        .moves
        .iter()
        .filter(|m| m.op_kind == "profile_inside" && matches!(m.kind.as_str(), "linear" | "arc_cw" | "arc_ccw"))
        .filter_map(|m| m.z)
        .filter(|&z| z < -0.1)
        .collect();
    z_levels.sort_by(|a, b| b.total_cmp(a)); // 0 down to -15
    z_levels.dedup_by(|a, b| (*a - *b).abs() < 1e-3);

    assert!(
        z_levels.len() >= 4,
        "Expected >= 4 Z-passes (step_down <= 3.9mm) for Ø6 in SUS304 15mm slot, got Z levels: {:?}",
        z_levels
    );
    let first_ap = -z_levels[0];
    assert!(
        first_ap <= 4.0 + 1e-3,
        "Expected Ø6 SUS304 profile_inside step_down <= 4.0mm, got {first_ap:.3}mm (levels: {:?})",
        z_levels
    );
}
