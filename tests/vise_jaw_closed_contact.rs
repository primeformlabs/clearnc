use clearnc::compile_program_full;

fn assert_close(actual: f64, expected: f64, tol: f64, label: &str) {
    assert!(
        (actual - expected).abs() <= tol,
        "{label}: expected {expected:.3} +/- {tol:.3}, got {actual:.3}"
    );
}

/// 3-setup L-bracket where:
/// - Op 1 (+Z) faces Datum A (10mm) and trims 22.2mm off the front (-Y) wall via pocket + profile_outside
/// - Op 2 (+Y, stand_back_up) faces Datum B (2mm)
/// - Op 3 (-X, stand_left_up, corner datum G56 part_right/part_rear) clamps in a flat vise:
///   * raw `stock_min[1]` remains `-112.2mm` (pocket/profile trim does not shrink `faced_by_face`),
///   * `front_jaw_y_mm` must close ~22.2mm inward onto the real solid front wall at `Y = -90.0mm`,
///   * `rear_jaw_y_mm` must sit flush on faced Datum B at `Y = 0.0mm`.
fn three_setup_l_bracket_source(op3_extra_step: &str) -> String {
    format!(
        r#"
clearnc v1

program "ViseJawClosedContact_3Setup_LBracket" {{
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
  author:   engineer
}}

params {{
  stock_x   = 50.5mm
  stock_y   = 114.2mm
  stock_h   = 44.0mm

  left_alw  = 0.15mm
  back_alw  = 2.00mm
  base_alw  = 10.00mm
  face_fin  = 0.80mm

  part_x    = 50.0mm
  part_y    = 90.0mm
  part_h    = 34.0mm

  front_alw = stock_y - part_y - back_alw
  part_left_x  = -stock_x / 2 + left_alw
  part_right_x = part_left_x + part_x
  face_a_z     = stock_h / 2 - base_alw
  face_b_y     = stock_y / 2 - back_alw
  front_y      = face_b_y - part_y
  top_z        = face_a_z - part_h
}}

stock {{
  form: block
  size: (stock_x, stock_y, stock_h)
}}

tools {{
  tool face_63  {{ pocket: 1, type: face_mill,     dia: 63mm, flutes: 5, reach: 45mm, holder_dia: 63mm, max_step_over: 60% }}
  tool rough_12 {{ pocket: 2, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 36mm, reach: 45mm, shank_dia: 12mm, holder_dia: 40mm, center_cutting: true }}
}}

safety {{
  retract_z:     50mm
  clearance_z:   2.0mm
  cut_direction: climb
}}

contour base_a_front_trim {{
  rect center: (0mm, front_y - front_alw / 2 - 4mm), size: (stock_x + 8mm, front_alw + 8mm)
}}

contour base_a_outer {{
  rect center: ((part_left_x + part_right_x) / 2, (front_y + face_b_y) / 2), size: (part_x, part_y), corner_rad: 4mm
}}

contour face_b_outer {{
  rect center: ((part_left_x + part_right_x) / 2, (-face_a_z - top_z) / 2), size: (part_x, part_h), corner_rad: 4mm
}}

contour op3_safe_cavity {{
  rect center: ((top_z + face_a_z) / 2, (front_y + face_b_y) / 2), size: (20mm, 40mm), corner_rad: 6mm
}}

contour op3_jaw_intrude_pocket {{
  rect center: ((top_z + face_a_z) / 2, front_y - 2mm), size: (20mm, 24mm), corner_rad: 6mm
}}

setup "Op 1 - Base Face A (+Z)" (axis: +Z) {{
  workholding {{
    type: strap_clamps
    keep_out: [
      clamp(name: "rear_left",  x: (-22mm, -10mm), y: (35mm, 57mm), z_top: 16mm),
      clamp(name: "rear_right", x: (10mm, 22mm),   y: (35mm, 57mm), z_top: 16mm)
    ]
  }}
  datum {{
    work_offset: "G54"
    x_zero: stock_left
    y_zero: stock_rear
    z_zero: finished_top_face
  }}
  defaults {{ coolant: flood }}

  step "Face Datum A and trim 22.2mm off front (-Y) full depth" {{
    face_mill       {{ tool: rough_12, from_z: base_alw, to_z: face_fin, step_down: 2.3mm, step_over: 60%, speed: 3500 rpm, feed: 900 mm/min }}
    pocket          {{ tool: rough_12, boundary: base_a_front_trim, z_top: face_fin, z_bottom: -part_h, step_down: 6.0mm, step_over: 45%, entry: ramp(angle: 3deg), speed: 4500 rpm, feed: 1100 mm/min }}
    profile_outside {{ tool: rough_12, contour: base_a_outer, z_top: face_fin, z_bottom: -18mm, step_down: 6.0mm, datum_tag: "D_BASE_PERIM", speed: 4500 rpm, feed: 900 mm/min }}
    face_mill       {{ tool: face_63, from_z: face_fin, to_z: 0.0mm, step_down: face_fin, step_over: 60%, speed: 1200 rpm, feed: 450 mm/min }}
  }}
}}

setup "Op 2 - Back Face B (+Y)" (axis: +Y) {{
  workholding {{
    type:       vise
    from_setup: 1
    flip:       "stand_back_up"
    jaw_top_z:  -65.0mm
  }}
  datum {{
    work_offset:    "G55"
    xy_from_datum:  "D_BASE_PERIM"
    part_thickness: stock_y - back_alw
    x_zero:         part_left
    y_zero:         part_front
    z_zero:         finished_top_face
  }}
  defaults {{ coolant: flood }}

  step "Face Datum B (+2.0 -> 0mm)" {{
    face_mill       {{ tool: face_63, from_z: back_alw, to_z: 0.0mm, step_down: 1.0mm, step_over: 60%, speed: 1200 rpm, feed: 450 mm/min }}
    profile_outside {{ tool: rough_12, contour: face_b_outer, z_top: 0.0mm, z_bottom: -15.0mm, step_down: 5.0mm, datum_tag: "D_FACE_B_PERIM", speed: 4500 rpm, feed: 900 mm/min }}
  }}
}}

setup "Op 3 - Left Side (-X)" (axis: -X) {{
  workholding {{
    type:       vise
    from_setup: 1
    flip:       "stand_left_up"
    jaw_top_z:  -24.0mm
  }}
  datum {{
    work_offset:    "G56"
    xy_from_datum:  "D_FACE_B_PERIM"
    part_thickness: stock_x - left_alw
    x_zero:         part_right
    y_zero:         part_rear
    z_zero:         finished_top_face
  }}
  defaults {{ coolant: flood }}

  step "Skim Left side" {{
    face_mill {{ tool: rough_12, from_z: left_alw, to_z: 0.0mm, step_down: 0.5mm, step_over: 60%, speed: 4500 rpm, feed: 900 mm/min }}
  }}

  {op3_extra_step}
}}
"#
    )
}

#[test]
fn op3_l_bracket_vise_jaws_close_flush_onto_trimmed_front_wall_and_faced_datum_b() {
    // Safe cavity well inside the solid workpiece and cutting below jaw_top_z (-24mm) to -30mm
    // while staying completely clear of both closed vise jaws (-90mm and 0mm).
    let safe_step = r#"
  step "Deep internal cavity clear of closed jaws" {
    pocket {
      tool: rough_12,
      boundary: op3_safe_cavity,
      z_top: 0.0mm,
      z_bottom: -30.0mm,
      step_down: 6.0mm,
      step_over: 40%,
      entry: ramp(angle: 3deg),
      speed: 4500 rpm,
      feed: 1000 mm/min
    }
  }
"#;
    let src = three_setup_l_bracket_source(safe_step);
    let compiled = compile_program_full(
        &src,
        Some("mitsubishi_m80"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    assert!(
        compiled.ok,
        "3-setup L-bracket should compile cleanly: {:?}",
        compiled.validation.diagnostics
    );

    let sim = compiled.simulation.as_ref().expect("simulation present");
    assert_eq!(
        sim.collision_count, 0,
        "safe internal cavity clear of closed vise jaws must have 0 collisions, got: {:?}",
        sim.collisions
    );

    let m3 = sim.setups[2].mill.as_ref().expect("Op 3 mill sim");
    // Raw stock_min[1] stays at -112.2mm because Op 1 trimmed front via pocket/profile_outside,
    // while stock_max[1] is 0.0mm (faced Datum B from Op 2).
    assert_close(m3.stock_min[1], -112.2, 0.05, "Op 3 raw stock_min[1]");
    assert_close(m3.stock_max[1], 0.0, 0.05, "Op 3 faced stock_max[1]");

    let front_jaw = m3
        .front_jaw_y_mm
        .expect("Op 3 flat vise must export closed front_jaw_y_mm");
    let rear_jaw = m3
        .rear_jaw_y_mm
        .expect("Op 3 flat vise must export closed rear_jaw_y_mm");

    // Front movable jaw must advance ~22.2mm inward from -112.2mm onto the real solid wall at -90.0mm
    // (within 1 voxel cell tolerance ~1.2mm).
    assert_close(front_jaw, -90.0, 1.2, "Op 3 closed front_jaw_y_mm");
    assert!(
        front_jaw > m3.stock_min[1] + 20.0,
        "front_jaw_y_mm ({front_jaw:.2}) must shift >20mm inward from raw stock_min[1] ({:.2})",
        m3.stock_min[1]
    );
    // Rear fixed jaw must sit flush on faced Datum B at Y = 0.0mm.
    assert_close(rear_jaw, 0.0, 0.05, "Op 3 closed rear_jaw_y_mm");
    assert!(front_jaw >= m3.stock_min[1] && rear_jaw <= m3.stock_max[1]);
    assert!(front_jaw < rear_jaw - 1.0);
    assert!(
        !m3.warnings.iter().any(|w| w.code == "CNC-SIM06"),
        "full solid contact on closed jaws should emit 0 CNC-SIM06 warnings, got: {:?}",
        m3.warnings
    );

    // Strap-clamp Op 1 must NOT emit vise jaw planes.
    let m1 = sim.setups[0].mill.as_ref().expect("Op 1 mill sim");
    assert!(m1.front_jaw_y_mm.is_none());
    assert!(m1.rear_jaw_y_mm.is_none());
}

#[test]
fn op3_pocket_intruding_below_jaw_top_z_into_closed_movable_jaw_triggers_cnc_sim02() {
    // Pocket extends past the closed front movable vise jaw at Y = -90.0mm (while still inside raw
    // stock_min[1] = -112.2mm!) and cuts down to Z = -30mm (below jaw_top_z = -24mm).
    let bad_pocket_step = r#"
  step "Pocket intruding into closed front vise jaw below jaw_top_z" {
    pocket {
      tool: rough_12,
      boundary: op3_jaw_intrude_pocket,
      z_top: 0.0mm,
      z_bottom: -30.0mm,
      step_down: 6.0mm,
      step_over: 40%,
      entry: ramp(angle: 3deg),
      speed: 4500 rpm,
      feed: 1000 mm/min
    }
  }
"#;
    let bad_src = three_setup_l_bracket_source(bad_pocket_step);
    let bad = compile_program_full(
        &bad_src,
        Some("mitsubishi_m80"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    let bad_sim = bad.simulation.as_ref().expect("simulation present");
    let sim02: Vec<_> = bad_sim
        .collisions
        .iter()
        .filter(|c| c.code == "CNC-SIM02" && c.setup_index == 3)
        .collect();
    assert!(
        !sim02.is_empty(),
        "pocket cutting below jaw_top_z into closed movable jaw must emit CNC-SIM02, got collisions: {:?}",
        bad_sim.collisions
    );
    assert!(
        sim02[0].message.contains("front (-Y) vise jaw"),
        "CNC-SIM02 message should identify front (-Y) vise jaw: {}",
        sim02[0].message
    );

    // Same XY pocket boundary stopping SAFELY ABOVE jaw_top_z (-18mm > -24mm) must pass cleanly!
    let safe_above_step = r#"
  step "Same pocket stopping safely above jaw_top_z" {
    pocket {
      tool: rough_12,
      boundary: op3_jaw_intrude_pocket,
      z_top: 0.0mm,
      z_bottom: -18.0mm,
      step_down: 6.0mm,
      step_over: 40%,
      entry: ramp(angle: 3deg),
      speed: 4500 rpm,
      feed: 1000 mm/min
    }
  }
"#;
    let safe_src = three_setup_l_bracket_source(safe_above_step);
    let safe = compile_program_full(
        &safe_src,
        Some("mitsubishi_m80"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    assert!(
        safe.ok,
        "pocket stopping above jaw_top_z should compile cleanly: {:?}",
        safe.validation.diagnostics
    );
    let safe_sim = safe.simulation.as_ref().expect("simulation present");
    assert_eq!(
        safe_sim.collision_count, 0,
        "pocket stopping above jaw_top_z must have 0 collisions, got: {:?}",
        safe_sim.collisions
    );
}

#[test]
fn op3_slot_intruding_below_jaw_top_z_into_closed_movable_jaw_triggers_cnc_sim02() {
    // Linear slot running across the closed movable jaw plane (Y = -90mm) down to Z = -30mm (< -24mm).
    let bad_slot_step = r#"
  step "Slot cutting into closed front movable jaw" {
    slot {
      tool: rough_12,
      path: line from ((top_z + face_a_z) / 2, front_y + 15mm) to ((top_z + face_a_z) / 2, front_y - 10mm),
      z_top: 0.0mm,
      z_bottom: -30.0mm,
      step_down: 6.0mm,
      speed: 4500 rpm,
      feed: 900 mm/min
    }
  }
"#;
    let bad_src = three_setup_l_bracket_source(bad_slot_step);
    let bad = compile_program_full(
        &bad_src,
        Some("mitsubishi_m80"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    let bad_sim = bad.simulation.as_ref().expect("simulation present");
    assert!(
        bad_sim
            .collisions
            .iter()
            .any(|c| c.code == "CNC-SIM02" && c.setup_index == 3 && c.message.contains("slot")),
        "slot cutting below jaw_top_z into closed movable jaw must emit CNC-SIM02, got: {:?}",
        bad_sim.collisions
    );

    // Same slot stopping above jaw_top_z (-18mm > -24mm) passes with 0 collisions.
    let safe_slot_step = r#"
  step "Slot safely above jaw_top_z" {
    slot {
      tool: rough_12,
      path: line from ((top_z + face_a_z) / 2, front_y + 15mm) to ((top_z + face_a_z) / 2, front_y - 10mm),
      z_top: 0.0mm,
      z_bottom: -18.0mm,
      step_down: 6.0mm,
      speed: 4500 rpm,
      feed: 900 mm/min
    }
  }
"#;
    let safe_src = three_setup_l_bracket_source(safe_slot_step);
    let safe = compile_program_full(
        &safe_src,
        Some("mitsubishi_m80"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    assert!(
        safe.ok,
        "slot stopping above jaw_top_z should compile cleanly: {:?}",
        safe.validation.diagnostics
    );
    let safe_sim = safe.simulation.as_ref().expect("simulation present");
    assert_eq!(
        safe_sim.collision_count, 0,
        "slot stopping above jaw_top_z must have 0 collisions, got: {:?}",
        safe_sim.collisions
    );
}

#[test]
fn flip_180deg_under_hat_jaws_close_symmetrically_and_catch_rear_jaw_profile_inside_collision() {
    let make_src = |op2_extra_step: &str| -> String {
        format!(
            r#"
clearnc v1

program "ClosedJaws_180Deg_UnderHat" {{
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
  author:   engineer
}}

stock {{
  form: block
  size: (120mm, 100mm, 40mm)
}}

tools {{
  tool fm50 {{ pocket: 1, type: face_mill, dia: 50mm, flutes: 5, reach: 45mm }}
  tool em12 {{ pocket: 2, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 35mm, reach: 45mm, center_cutting: true }}
}}

safety {{
  retract_z: 30mm
  clearance_z: 2mm
  cut_direction: climb
}}

contour inner_part {{
  rect center: (0mm, 0mm), size: (80mm, 60mm), corner_rad: 5mm
}}

contour rear_jaw_cutout {{
  rect center: (0mm, 24mm), size: (24mm, 22mm), corner_rad: 6mm
}}

setup "Op 1 - Top (+Z)" (axis: +Z) {{
  workholding {{
    type: vise
    jaw_top_z: -32mm
  }}
  datum {{
    work_offset: "G54"
    x_zero: stock_center
    y_zero: stock_center
    z_zero: stock_top
  }}
  step "Cut perimeter down to -22mm leaving 18mm bottom carrier hat" {{
    profile_outside {{ tool: em12, contour: inner_part, z_top: 0mm, z_bottom: -22mm, step_down: 5.5mm, speed: 5000 rpm, feed: 1000 mm/min }}
  }}
}}

setup "Op 2 - Bottom (-Z)" (axis: -Z) {{
  workholding {{
    type: vise
    from_setup: 1
    flip: "flip_front_to_back"
    jaw_top_z: -22mm
  }}
  datum {{
    work_offset: "G55"
    x_zero: stock_center
    y_zero: stock_center
    z_zero: stock_top
  }}
  step "Face back" {{
    face_mill {{ tool: fm50, from_z: 0mm, to_z: -1mm, step_down: 1mm, step_over: 60%, speed: 3000 rpm, feed: 900 mm/min }}
  }}
  {op2_extra_step}
}}
"#
        )
    };

    // Clean under-hat setup: jaws close 20mm inward on BOTH sides onto Y = +/-30mm (inside +/-50mm raw stock).
    let clean = compile_program_full(&make_src(""), Some("fanuc_mill"), None, None, None, Some("standard"));
    assert!(clean.ok);
    let m2 = clean
        .simulation
        .as_ref()
        .expect("simulation present")
        .setups[1]
        .mill
        .as_ref()
        .expect("Op 2 mill sim");
    assert_close(m2.stock_min[1], -50.0, 0.05, "Op 2 raw stock_min[1]");
    assert_close(m2.stock_max[1], 50.0, 0.05, "Op 2 raw stock_max[1]");
    let fy = m2.front_jaw_y_mm.expect("Op 2 front_jaw_y_mm");
    let ry = m2.rear_jaw_y_mm.expect("Op 2 rear_jaw_y_mm");
    assert_close(fy, -30.0, 1.2, "Op 2 closed front_jaw_y_mm under carrier hat");
    assert_close(ry, 30.0, 1.2, "Op 2 closed rear_jaw_y_mm under carrier hat");

    // profile_inside cutting out to Y = +35mm (beyond closed rear jaw at +30mm, still inside +50mm raw stock)
    // and dropping to Z = -28mm (below jaw_top_z = -22mm) must trigger CNC-SIM02 on rear (+Y) vise jaw!
    let bad_inside = r#"
  step "Profile inside intruding into closed rear jaw" {
    profile_inside {
      tool: em12,
      contour: rear_jaw_cutout,
      z_top: -1mm,
      z_bottom: -28mm,
      step_down: 6mm,
      speed: 5000 rpm,
      feed: 900 mm/min
    }
  }
"#;
    let bad = compile_program_full(&make_src(bad_inside), Some("fanuc_mill"), None, None, None, Some("standard"));
    let bad_sim = bad.simulation.as_ref().expect("simulation present");
    assert!(
        bad_sim.collisions.iter().any(|c| {
            c.code == "CNC-SIM02"
                && c.setup_index == 2
                && c.message.contains("profile_inside")
                && c.message.contains("rear (+Y) vise jaw")
        }),
        "profile_inside cutting below jaw_top_z into closed rear jaw must emit CNC-SIM02, got: {:?}",
        bad_sim.collisions
    );
}
