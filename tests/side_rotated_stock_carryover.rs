use clearnc::compile_program_full;

fn assert_close(actual: f64, expected: f64, tol: f64, label: &str) {
    assert!(
        (actual - expected).abs() <= tol,
        "{label}: expected {expected:.3} +/- {tol:.3}, got {actual:.3}"
    );
}

#[test]
fn four_setup_side_rotated_l_bracket_carries_over_faced_stock_to_jaws_and_compiler() {
    let src = r#"
clearnc v1

program "SideRotated_Carryover_4Setup" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
  author:   engineer
}

params {
  stock_x   = 114.5mm
  stock_y   = 114.2mm
  stock_h   = 152.0mm

  left_alw  = 0.15mm
  back_alw  = 2.00mm
  base_alw  = 10.00mm
  face_fin  = 0.80mm

  part_x    = 114.0mm
  part_y    = 90.0mm
  part_h    = 140.0mm

  right_alw = stock_x - part_x - left_alw
  front_alw = stock_y - part_y - back_alw
  top_alw   = stock_h - part_h - base_alw

  part_left_x  = -stock_x / 2 + left_alw
  part_right_x = part_left_x + part_x
  face_a_z     = stock_h / 2 - base_alw
  face_b_y     = stock_y / 2 - back_alw
  front_y      = face_b_y - part_y
  top_z        = face_a_z - part_h
}

stock {
  form: block
  size: (stock_x, stock_y, stock_h)
}

tools {
  tool face_63  { pocket: 1, type: face_mill,     dia: 63mm, flutes: 5, reach: 45mm, holder_dia: 63mm, max_step_over: 60% }
  tool rough_12 { pocket: 2, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 45mm, reach: 45mm, shank_dia: 12mm, holder_dia: 40mm, center_cutting: true }
}

safety {
  retract_z:     50mm
  clearance_z:   2.0mm
  cut_direction: climb
}

contour base_a_outer {
  rect center: ((part_left_x + part_right_x) / 2, (front_y + face_b_y) / 2), size: (part_x, part_y), corner_rad: 5mm
}

contour face_b_outer {
  rect center: ((part_left_x + part_right_x) / 2, (-face_a_z - top_z) / 2), size: (part_x, part_h), corner_rad: 5mm
}

contour left_pocket {
  rect center: ((top_z + face_a_z - 15mm) / 2, (front_y + face_b_y - 15mm) / 2), size: (80mm, 50mm), corner_rad: 8mm
}

contour right_pocket {
  rect center: ((-top_z - (face_a_z - 15mm)) / 2, (front_y + face_b_y - 15mm) / 2), size: (80mm, 50mm), corner_rad: 8mm
}

setup "Op 1 - Base Face A (+Z)" (axis: +Z) {
  workholding {
    type: vise
    jaw_top_z: -110.0mm
  }
  datum {
    work_offset: "G54"
    x_zero: stock_left
    y_zero: stock_rear
    z_zero: finished_top_face
  }
  defaults { coolant: flood }

  step "Rough bulk top (+10 -> +0.8mm) and profile Base A" {
    face_mill       { tool: rough_12, from_z: base_alw, to_z: face_fin, step_down: 2.3mm, step_over: 60%, speed: 2050 rpm, feed: 500 mm/min }
    profile_outside { tool: rough_12, contour: base_a_outer, z_top: face_fin, z_bottom: -20mm, step_down: 5mm, datum_tag: "D_BASE_PERIM", speed: 2050 rpm, feed: 400 mm/min }
  }

  step "Finish Datum A (+0.8 -> 0mm)" {
    face_mill { tool: face_63, from_z: face_fin, to_z: 0mm, step_down: face_fin, step_over: 60%, speed: 430 rpm, feed: 180 mm/min }
  }
}

setup "Op 2 - Back Face B (+Y)" (axis: +Y) {
  workholding {
    type:       vise
    from_setup: 1
    flip:       "stand_back_up"
    jaw_top_z:  -85.0mm
  }
  datum {
    work_offset:    "G55"
    xy_from_datum:  "D_BASE_PERIM"
    part_thickness: stock_y - back_alw
    x_zero:         part_left
    y_zero:         part_front
    z_zero:         finished_top_face
  }
  defaults { coolant: flood }

  step "Face Datum B (+2.0 -> 0mm)" {
    defaults { tool: face_63, step_over: 60%, speed: 430 rpm }
    face_mill { from_z: back_alw, to_z: face_fin, step_down: 0.8mm, feed: 220 mm/min }
    face_mill { from_z: face_fin, to_z: 0mm,      step_down: face_fin, feed: 180 mm/min }
  }

  step "Profile Face B" {
    profile_outside { tool: rough_12, contour: face_b_outer, z_top: 0mm, z_bottom: -20mm, step_down: 5mm, datum_tag: "D_FACE_B_PERIM", speed: 2050 rpm, feed: 400 mm/min }
  }
}

setup "Op 3 - Left Side (-X)" (axis: -X) {
  workholding {
    type:       vise
    from_setup: 1
    flip:       "stand_left_up"
    jaw_top_z:  -80.0mm
  }
  datum {
    work_offset:    "G56"
    xy_from_datum:  "D_FACE_B_PERIM"
    part_thickness: stock_x - left_alw
    x_zero:         part_right
    y_zero:         part_rear
    z_zero:         finished_top_face
  }
  defaults { coolant: flood }

  step "Skim Left side" {
    face_mill { tool: rough_12, from_z: left_alw, to_z: 0mm, step_down: 0.75mm, step_over: 60%, speed: 2200 rpm, feed: 600 mm/min }
  }

  step "Left pocket" {
    pocket { tool: rough_12, boundary: left_pocket, z_top: 0mm, z_bottom: -10mm, step_down: 5mm, step_over: 30%, entry: ramp(angle: 3deg), speed: 2050 rpm, feed: 400 mm/min }
  }
}

setup "Op 4 - Right Side (+X)" (axis: +X) {
  workholding {
    type:            vise
    from_setup:      1
    flip:            "stand_right_up"
    parallels_top_z: -part_x
    jaw_top_z:       -80.0mm
  }
  datum {
    work_offset:    "G57"
    xy_from_datum:  "D_FACE_B_PERIM"
    part_thickness: part_x
    x_zero:         part_left
    y_zero:         part_rear
    z_zero:         finished_top_face
  }
  defaults { coolant: flood }

  step "Skim Right side" {
    face_mill { tool: rough_12, from_z: right_alw, to_z: 0mm, step_down: 0.75mm, step_over: 60%, speed: 2200 rpm, feed: 600 mm/min }
  }

  step "Right pocket" {
    pocket { tool: rough_12, boundary: right_pocket, z_top: 0mm, z_bottom: -10mm, step_down: 5mm, step_over: 30%, entry: ramp(angle: 3deg), speed: 2050 rpm, feed: 400 mm/min }
  }
}
"#;

    let compiled = compile_program_full(
        src,
        Some("mitsubishi_m80"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    assert!(
        compiled.ok,
        "4-setup side-rotated L-bracket should compile cleanly: {:?}",
        compiled.validation.diagnostics
    );

    let sim = compiled
        .simulation
        .as_ref()
        .expect("simulation result should be present");
    assert!(
        sim.ok && sim.collision_count == 0,
        "simulation should have 0 collisions, got {}: {:?}",
        sim.collision_count,
        sim.collisions
    );
    assert_eq!(sim.setups.len(), 4);

    // Op 1 (+Z): full raw height 152mm -> Z in [-142.0, +10.0]
    let m1 = sim.setups[0].mill.as_ref().expect("Op 1 mill sim");
    assert_close(m1.stock_max[2], 10.0, 0.05, "Op 1 stock_max Z");
    assert_close(m1.stock_min[2], -142.0, 0.05, "Op 1 stock_min Z");

    // Op 2 (+Y, stand_back_up, G55 y_zero: part_front):
    // Local -Y is Op 1's +Z (Datum A), which lost 10.0mm across the two Op 1 face_mill ops!
    // Front vise jaw must sit flush at Y = 0.00 (NOT -10.00), and stock Y span must be 142.0mm!
    let m2 = sim.setups[1].mill.as_ref().expect("Op 2 mill sim");
    assert_close(m2.stock_min[1], 0.0, 0.05, "Op 2 stock_min Y (Datum A jaw face)");
    assert_close(m2.stock_max[1], 142.0, 0.05, "Op 2 stock_max Y (raw Top jaw face)");
    assert_close(
        m2.stock_max[1] - m2.stock_min[1],
        142.0,
        0.05,
        "Op 2 carried-over Y length",
    );
    if let Some(cad2) = m2.cad.as_ref() {
        assert_close(cad2.stock_min[1], 0.0, 0.05, "Op 2 CAD stock_min Y");
        assert_close(cad2.stock_max[1], 142.0, 0.05, "Op 2 CAD stock_max Y");
    }

    // Op 2 face_mill compiler check: because carried_sy (142mm) > carried_sx (114.5mm),
    // the Ø63 face mill (R=31.5mm + 2.5mm clearance = 34mm overhang) sweeps along Y over
    // the exact carried-over [0, 142] span -> Y in [-34.0, +176.0], centered at Y=71.0mm
    // (NOT [-44.0, +176.0] centered at Y=66.0mm over the 10mm Datum A air already faced in Op 1!).
    let op2_face_ys: Vec<f64> = sim.setups[1]
        .segments
        .iter()
        .filter(|seg| seg.op_kind == "face_mill" && seg.kind == "cut")
        .flat_map(|seg| [seg.from[1], seg.to[1]])
        .collect();
    assert!(!op2_face_ys.is_empty(), "Op 2 should emit face_mill cut segments");
    let min_face_y = op2_face_ys.iter().copied().fold(f64::INFINITY, f64::min);
    let max_face_y = op2_face_ys.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    assert!(
        min_face_y >= -36.0,
        "Op 2 face_mill should stop at Datum A (0 - 34mm overhang = -34mm, not -44mm), got min_y={min_face_y:.3} (max_y={max_face_y:.3})"
    );
    assert_close(
        0.5 * (min_face_y + max_face_y),
        71.0,
        0.5,
        "Op 2 face_mill Y sweep midpoint centered on carried-over [0, 142]",
    );

    // Op 3 (-X, stand_left_up, G56 x_zero: part_right, y_zero: part_rear):
    // Local +X is Op 1's +Z (Datum A, -10mm -> stock_max[0] = 0.0),
    // Local +Y is Op 2's +Y (Datum B, -2mm  -> stock_max[1] = 0.0, rear vise jaw flush on Datum B!).
    let m3 = sim.setups[2].mill.as_ref().expect("Op 3 mill sim");
    assert_close(m3.stock_max[0], 0.0, 0.05, "Op 3 stock_max X (Datum A)");
    assert_close(m3.stock_min[0], -142.0, 0.05, "Op 3 stock_min X (raw Top)");
    assert_close(m3.stock_max[1], 0.0, 0.05, "Op 3 stock_max Y (Datum B rear jaw)");
    assert_close(m3.stock_min[1], -112.2, 0.05, "Op 3 stock_min Y (raw Front)");

    // Op 4 (+X, stand_right_up, G57 x_zero: part_left, y_zero: part_rear):
    // Local -X is Op 1's +Z (Datum A, -10mm -> stock_min[0] = 0.0),
    // Local +Y is Op 2's +Y (Datum B, -2mm  -> stock_max[1] = 0.0),
    // Local -Z is Op 3's -X (Left face, -0.15mm -> stock_min[2] = -114.0mm, flush on parallels!).
    let m4 = sim.setups[3].mill.as_ref().expect("Op 4 mill sim");
    assert_close(m4.stock_min[0], 0.0, 0.05, "Op 4 stock_min X (Datum A)");
    assert_close(m4.stock_max[0], 142.0, 0.05, "Op 4 stock_max X (raw Top)");
    assert_close(m4.stock_max[1], 0.0, 0.05, "Op 4 stock_max Y (Datum B rear jaw)");
    assert_close(m4.stock_min[1], -112.2, 0.05, "Op 4 stock_min Y (raw Front)");
    assert_close(m4.stock_max[2], 0.35, 0.05, "Op 4 stock_max Z (right_alw)");
    assert_close(m4.stock_min[2], -114.0, 0.05, "Op 4 stock_min Z (Op 3 Left face on parallels)");
}

#[test]
fn partial_boundary_face_mill_does_not_shrink_full_vise_jaw_face_in_next_setup() {
    let src = r#"
clearnc v1

program "PartialFaceMill_NoFullJawShrink" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
  author:   engineer
}

stock {
  form: block
  size: (100mm, 80mm, 60mm)
}

tools {
  tool em12 { pocket: 1, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 30mm, reach: 45mm, center_cutting: true }
}

safety {
  retract_z: 30mm
  clearance_z: 2mm
  cut_direction: climb
}

contour partial_step {
  rect center: (-25mm, 0mm), size: (40mm, 70mm)
}

setup "Op 1 - Partial Top Face" (axis: +Z) {
  workholding {
    type: vise
    jaw_top_z: -45mm
  }
  datum {
    work_offset: "G54"
    x_zero: stock_center
    y_zero: stock_center
    z_zero: stock_top
  }
  step "Face partial step only" {
    face_mill {
      tool: em12
      boundary: partial_step
      from_z: 0mm
      to_z: -8mm
      step_down: 4mm
      step_over: 60%
      speed: 4000 rpm
      feed: 800 mm/min
    }
  }
}

setup "Op 2 - Side (+Y)" (axis: +Y) {
  workholding {
    type: vise
    from_setup: 1
    flip: "stand_back_up"
    jaw_top_z: -60mm
  }
  datum {
    work_offset: "G55"
    x_zero: stock_center
    y_zero: stock_center
    z_zero: stock_top
  }
  step "Skim Back" {
    face_mill {
      tool: em12
      from_z: 0mm
      to_z: -1mm
      step_down: 1mm
      step_over: 60%
      speed: 4000 rpm
      feed: 800 mm/min
    }
  }
}
"#;

    let compiled = compile_program_full(src, Some("fanuc_mill"), None, None, None, Some("standard"));
    assert!(
        compiled.ok,
        "partial face_mill program should compile: {:?}",
        compiled.validation.diagnostics
    );
    let sim = compiled.simulation.as_ref().expect("simulation result");
    assert!(sim.ok, "simulation should succeed");
    let m2 = sim.setups[1].mill.as_ref().expect("Op 2 mill sim");
    // Because Op 1 only faced a partial boundary, the full +Z face still has raw stock at Z=0,
    // so Op 2's Y extent must remain the full 60mm [-30, +30].
    assert_close(m2.stock_min[1], -30.0, 0.05, "Op 2 stock_min Y preserved");
    assert_close(m2.stock_max[1], 30.0, 0.05, "Op 2 stock_max Y preserved");
}

#[test]
fn two_pass_op1_face_mill_carries_full_total_depth_to_180deg_op2() {
    let src = r#"
clearnc v1

program "TwoPassFaceMill_180DegCarryover" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
  author:   engineer
}

stock {
  form: block
  size: (100mm, 80mm, 40mm)
}

tools {
  tool fm50 { pocket: 1, type: face_mill, dia: 50mm, flutes: 5, reach: 45mm }
}

safety {
  retract_z: 30mm
  clearance_z: 2mm
  cut_direction: climb
}

setup "Op 1 - Top (+Z)" (axis: +Z) {
  workholding {
    type: vise
    jaw_top_z: -30mm
  }
  datum {
    work_offset: "G54"
    x_zero: stock_center
    y_zero: stock_center
    z_zero: finished_top_face
  }
  step "Rough and finish top (-6.0mm total)" {
    face_mill { tool: fm50, from_z: 6.0mm, to_z: 0.8mm, step_down: 2.6mm, step_over: 60%, speed: 2500 rpm, feed: 800 mm/min }
    face_mill { tool: fm50, from_z: 0.8mm, to_z: 0.0mm, step_down: 0.8mm, step_over: 60%, speed: 2500 rpm, feed: 600 mm/min }
  }
}

setup "Op 2 - Bottom (-Z)" (axis: -Z) {
  workholding {
    type: vise
    from_setup: 1
    flip: "flip_front_to_back"
    jaw_top_z: -28mm
  }
  datum {
    work_offset: "G55"
    x_zero: stock_center
    y_zero: stock_center
    z_zero: finished_top_face
  }
  step "Face bottom (-2.0mm)" {
    face_mill { tool: fm50, from_z: 2.0mm, to_z: 0.0mm, step_down: 1.0mm, step_over: 60%, speed: 2500 rpm, feed: 800 mm/min }
  }
}
"#;

    let compiled = compile_program_full(src, Some("fanuc_mill"), None, None, None, Some("standard"));
    assert!(
        compiled.ok,
        "two-pass 180deg flip program should compile: {:?}",
        compiled.validation.diagnostics
    );
    let sim = compiled.simulation.as_ref().expect("simulation result");
    assert!(sim.ok && sim.collision_count == 0, "expected 0 collisions");

    // Raw height 40mm, Op 1 removed full 6.0mm (NOT 5.2mm!) -> remaining height entering Op 2 is 34.0mm.
    // Op 2 has raw top at Z=+2.0mm -> stock_min[2] = 2.0 - 34.0 = -32.0mm.
    let m2 = sim.setups[1].mill.as_ref().expect("Op 2 mill sim");
    assert_close(m2.stock_max[2], 2.0, 0.05, "Op 2 stock_max Z");
    assert_close(m2.stock_min[2], -32.0, 0.05, "Op 2 stock_min Z (full 6.0mm Op 1 carryover)");
}
