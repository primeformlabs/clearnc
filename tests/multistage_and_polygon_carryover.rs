use clearnc::compile_program_full;

fn assert_close(actual: f64, expected: f64, tol: f64, label: &str) {
    assert!(
        (actual - expected).abs() <= tol,
        "{label}: expected {expected:.3} +/- {tol:.3}, got {actual:.3}"
    );
}

#[test]
fn polygon_stock_carries_over_rotated_6face_facing_into_side_setup() {
    let src = r#"
clearnc v1

program "PolygonStock_SideCarryover" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
  author:   engineer
}

stock {
  form: polygon
  points: [
    (-60mm, -40mm),
    ( 60mm, -40mm),
    ( 60mm,  40mm),
    (-60mm,  40mm)
  ]
  thickness: 50mm
}

tools {
  tool fm50 { pocket: 1, type: face_mill, dia: 50mm, flutes: 5, reach: 45mm }
}

safety {
  retract_z: 30mm
  clearance_z: 2mm
  cut_direction: climb
}

setup "Op 1 - Top (+Z) face 8mm" (axis: +Z) {
  workholding {
    type: vise
    jaw_top_z: -35mm
  }
  datum {
    work_offset: "G54"
    x_zero: stock_center
    y_zero: stock_center
    z_zero: finished_top_face
  }
  step "Face top (-8.0mm)" {
    face_mill { tool: fm50, from_z: 8.0mm, to_z: 0.0mm, step_down: 2.0mm, step_over: 60%, speed: 2500 rpm, feed: 900 mm/min }
  }
}

setup "Op 2 - Back (+Y) side rotation" (axis: +Y) {
  workholding {
    type: vise
    from_setup: 1
    flip: "stand_back_up"
    jaw_top_z: -55mm
  }
  datum {
    work_offset: "G55"
    x_zero: stock_center
    y_zero: stock_center
    z_zero: finished_top_face
  }
  step "Skim back face (-2.0mm)" {
    face_mill { tool: fm50, from_z: 2.0mm, to_z: 0.0mm, step_down: 1.0mm, step_over: 60%, speed: 2500 rpm, feed: 900 mm/min }
  }
}
"#;

    let compiled = compile_program_full(src, Some("fanuc_mill"), None, None, None, Some("standard"));
    assert!(
        compiled.ok,
        "polygon stock 2-setup program should compile cleanly: {:?}",
        compiled.validation.diagnostics
    );
    let sim = compiled.simulation.as_ref().expect("simulation present");
    assert!(sim.ok && sim.collision_count == 0, "expected 0 collisions: {:?}", sim.collisions);

    // Op 1 (+Z): 120 x 80 x 50 -> Z in [-42, +8]
    let m1 = sim.setups[0].mill.as_ref().expect("Op 1 mill");
    assert_close(m1.stock_min[0], -60.0, 0.05, "Op 1 stock_min X");
    assert_close(m1.stock_max[0], 60.0, 0.05, "Op 1 stock_max X");
    assert_close(m1.stock_max[2], 8.0, 0.05, "Op 1 stock_max Z");
    assert_close(m1.stock_min[2], -42.0, 0.05, "Op 1 stock_min Z");

    // Op 2 (+Y, stand_back_up):
    // Local X = Op 1 X [-60, +60]
    // Local Y = Op 1 -Z (raw [-25, +25], minus 8.0mm faced off +Z = local -Y -> [-17.0, +25.0], span 42.0mm!)
    // Local Z = Op 1 +Y (80mm thick -> Z in [-78.0, +2.0])
    let m2 = sim.setups[1].mill.as_ref().expect("Op 2 mill");
    assert_close(m2.stock_min[0], -60.0, 0.05, "Op 2 stock_min X");
    assert_close(m2.stock_max[0], 60.0, 0.05, "Op 2 stock_max X");
    assert_close(m2.stock_min[1], -17.0, 0.05, "Op 2 stock_min Y (carried 8mm Op 1 facing)");
    assert_close(m2.stock_max[1], 25.0, 0.05, "Op 2 stock_max Y");
    assert_close(m2.stock_max[1] - m2.stock_min[1], 42.0, 0.05, "Op 2 carried Y span");
    assert_close(m2.stock_max[2], 2.0, 0.05, "Op 2 stock_max Z");
    assert_close(m2.stock_min[2], -78.0, 0.05, "Op 2 stock_min Z");
}

#[test]
fn multistage_face_mill_tracks_stage_z_and_respects_carried_stock_bounds_in_op2() {
    let src = r#"
clearnc v1

program "MultiStage_SideCarryover" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
  author:   engineer
}

stock {
  form: block
  size: (180mm, 100mm, 120mm)
}

tools {
  tool fm50 { pocket: 1, type: face_mill, dia: 50mm, flutes: 5, reach: 45mm }
}

safety {
  retract_z: 40mm
  clearance_z: 2mm
  cut_direction: climb
}

setup "Op 1 - Multi-Stage Top (+Z) face 10mm" (axis: +Z) {
  workholding {
    type: strap_clamps
    stages: [
      stage(name: "1A", keep_out: [
        clamp(name: "L_END", x: -95mm..-75mm, y: -25mm..25mm, z_top: 22mm),
        clamp(name: "R_END", x:  75mm.. 95mm, y: -25mm..25mm, z_top: 22mm)
      ]),
      stage(name: "1B", keep_out: [
        clamp(name: "MID_F", x: -15mm..15mm, y: -55mm..-35mm, z_top: 12mm),
        clamp(name: "MID_B", x: -15mm..15mm, y:  35mm.. 55mm, z_top: 12mm)
      ])
    ]
  }
  datum {
    work_offset: "G54"
    x_zero: stock_center
    y_zero: stock_center
    z_zero: finished_top_face
  }
  step "Face top across stages (-10mm)" {
    face_mill {
      tool: fm50
      from_z: 10.0mm
      to_z: 0.0mm
      step_down: 2.5mm
      step_over: 60%
      speed: 2600 rpm
      feed: 1000 mm/min
      stage_z: [
        stage(name: "1A", from_z: 10.0mm, to_z: 0.0mm),
        stage(name: "1B", from_z: 10.0mm, to_z: 0.0mm)
      ]
    }
  }
}

setup "Op 2 - Multi-Stage Back (+Y) side face" (axis: +Y) {
  workholding {
    type: strap_clamps
    from_setup: 1
    flip: "stand_back_up"
    stages: [
      stage(name: "2A", keep_out: [
        clamp(name: "L_END2", x: -95mm..-75mm, y: -20mm..20mm, z_top: 16mm),
        clamp(name: "R_END2", x:  75mm.. 95mm, y: -20mm..20mm, z_top: 16mm)
      ]),
      stage(name: "2B", keep_out: [
        clamp(name: "MID_F2", x: -15mm..15mm, y: -52mm..-35mm, z_top: 16mm),
        clamp(name: "MID_B2", x: -15mm..15mm, y:  45mm.. 62mm, z_top: 16mm)
      ])
    ]
  }
  datum {
    work_offset: "G55"
    x_zero: stock_center
    y_zero: stock_center
    z_zero: finished_top_face
  }
  step "Face back across stages (-2mm)" {
    face_mill {
      tool: fm50
      from_z: 2.0mm
      to_z: 0.0mm
      step_down: 1.0mm
      step_over: 60%
      speed: 2600 rpm
      feed: 1000 mm/min
    }
  }
}
"#;

    let compiled = compile_program_full(src, Some("fanuc_mill"), None, None, Some(false), Some("standard"));
    assert!(
        compiled.ok,
        "multi-stage side-rotated program should compile cleanly: {:?}",
        compiled.validation.diagnostics
    );
    let sim = compiled.simulation.as_ref().expect("simulation present");
    assert!(sim.ok && sim.collision_count == 0, "expected 0 collisions: {:?}", sim.collisions);

    // Op 2 (+Y, stand_back_up): raw Y was [-60, +60] (120mm).
    // Op 1 faced 10.0mm off +Z (= Op 2 local -Y) via stage_z -> Op 2 stock_min[1] = -50.0, stock_max[1] = +60.0 (110mm)!
    let m2 = sim.setups[1].mill.as_ref().expect("Op 2 mill");
    assert_close(m2.stock_min[1], -50.0, 0.05, "Op 2 stock_min Y after Op 1 stage_z 10mm");
    assert_close(m2.stock_max[1], 60.0, 0.05, "Op 2 stock_max Y");

    // Verify Op 2 multi-stage face_mill cutting Y centerlines sit symmetrically inside [-50, +60]
    // (centered near Y=+5.0mm, NOT centered at raw Y=0.0mm)!
    let op2_fm_ys: Vec<f64> = sim.setups[1]
        .segments
        .iter()
        .filter(|s| s.op_kind == "face_mill" && s.kind == "cut")
        .flat_map(|s| [s.from[1], s.to[1]])
        .collect();
    assert!(!op2_fm_ys.is_empty(), "Op 2 should emit multi-stage face_mill cut segments");
    let min_y = op2_fm_ys.iter().copied().fold(f64::INFINITY, f64::min);
    let max_y = op2_fm_ys.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    let mid_y = 0.5 * (min_y + max_y);
    assert!(
        (mid_y - 5.0).abs() <= 1.5,
        "Op 2 multi-stage face_mill Y center should shift to +5.0mm (carried [-50, +60]), got mid_y={mid_y:.2} ([{min_y:.2}, {max_y:.2}])"
    );
}
