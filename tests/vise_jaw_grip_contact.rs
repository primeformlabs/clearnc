use clearnc::compile_program_full;

fn l_bracket_source(op2_jaw_top_z_mm: f64) -> String {
    format!(
        r#"
clearnc v1

program "JawGripContact_LBracket" {{
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
  author:   engineer
}}

params {{
  stock_x   = 114.5mm
  stock_y   = 114.2mm
  stock_h   = 152.0mm
  left_alw  = 0.15mm
  back_alw  = 2.00mm
  base_alw  = 10.00mm
  part_x    = 114.0mm
  part_y    = 90.0mm
  part_h    = 140.0mm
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
  tool rough_12 {{ pocket: 2, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 45mm, reach: 45mm, shank_dia: 12mm, holder_dia: 40mm, center_cutting: true }}
}}

safety {{
  retract_z: 50mm
  clearance_z: 2.0mm
  cut_direction: climb
}}

contour base_a_front_trim {{
  rect center: (0mm, front_y - front_alw / 2 - 2mm), size: (stock_x + 4mm, front_alw + 4mm)
}}

contour base_a_outer {{
  rect center: ((part_left_x + part_right_x) / 2, (front_y + face_b_y) / 2), size: (part_x, part_y), corner_rad: 5mm
}}

contour face_b_outer {{
  rect center: ((part_left_x + part_right_x) / 2, (-face_a_z - top_z) / 2), size: (part_x, part_h), corner_rad: 5mm
}}

setup "Op 1 - Base Face A (+Z)" (axis: +Z) {{
  workholding {{
    type: vise
    jaw_top_z: -110.0mm
  }}
  datum {{
    work_offset: "G54"
    x_zero: stock_left
    y_zero: stock_rear
    z_zero: finished_top_face
  }}
  defaults {{ coolant: flood }}

  step "Face Base A and trim front 22.2mm notch down to Z-42.2mm" {{
    face_mill       {{ tool: rough_12, from_z: base_alw, to_z: 0.8mm, step_down: 2.3mm, step_over: 60%, speed: 2050 rpm, feed: 500 mm/min }}
    pocket          {{ tool: rough_12, boundary: base_a_front_trim, z_top: 0.8mm, z_bottom: -42.2mm, step_down: 4.3mm, step_over: 25%, entry: ramp(angle: 3deg), speed: 2050 rpm, feed: 430 mm/min }}
    profile_outside {{ tool: rough_12, contour: base_a_outer, z_top: 0.8mm, z_bottom: -42.2mm, step_down: 5.0mm, datum_tag: "D_BASE_PERIM", speed: 2050 rpm, feed: 400 mm/min }}
    face_mill       {{ tool: face_63, from_z: 0.8mm, to_z: 0.0mm, step_down: 0.8mm, step_over: 60%, speed: 430 rpm, feed: 180 mm/min }}
  }}
}}

setup "Op 2 - Back Face B (+Y)" (axis: +Y) {{
  workholding {{
    type: vise
    from_setup: 1
    flip: "stand_back_up"
    jaw_top_z: {op2_jaw_top_z_mm:.1}mm
  }}
  datum {{
    work_offset: "G55"
    xy_from_datum: "D_BASE_PERIM"
    part_thickness: stock_y - back_alw
    x_zero: part_left
    y_zero: part_front
    z_zero: finished_top_face
  }}
  defaults {{ coolant: flood }}

  step "Face Datum B" {{
    face_mill {{ tool: face_63, from_z: back_alw, to_z: 0.0mm, step_down: 1.0mm, step_over: 60%, speed: 430 rpm, feed: 200 mm/min }}
  }}
}}
"#
    )
}

#[test]
fn shallow_jaw_over_op1_stepped_notch_emits_cnc_sim06_and_raising_jaw_clears_it() {
    // 1. jaw_top_z = -85mm leaves only ~5mm of solid grip above the 22.2mm Op 1 front-trim notch
    //    (Z=-112.2..-90.0 is air on Front -Y jaw) -> must emit CNC-SIM06 warning!
    let shallow_src = l_bracket_source(-85.0);
    let shallow = compile_program_full(
        &shallow_src,
        Some("mitsubishi_m80"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    assert!(
        shallow.ok,
        "program should still compile with warning: {:?}",
        shallow.validation.diagnostics
    );
    let sim_shallow = shallow.simulation.as_ref().expect("simulation present");
    assert_eq!(sim_shallow.collision_count, 0);

    let op2_sim = sim_shallow.setups[1].mill.as_ref().expect("Op 2 mill sim");
    let sim06: Vec<_> = op2_sim
        .warnings
        .iter()
        .filter(|w| w.code == "CNC-SIM06")
        .collect();
    assert_eq!(
        sim06.len(),
        1,
        "expected exactly 1 CNC-SIM06 warning on Front (-Y) jaw, got: {:?}",
        op2_sim.warnings
    );
    assert!(
        sim06[0].message.contains("Front (-Y)") && sim06[0].message.contains("notch/step"),
        "unexpected CNC-SIM06 message: {}",
        sim06[0].message
    );
    assert!(
        shallow
            .validation
            .diagnostics
            .iter()
            .any(|d| d.code == "CNC-SIM06" && d.rule == "sim_insufficient_vise_grip"),
        "CNC-SIM06 must propagate into ValidationReport diagnostics"
    );

    // 2. Raising jaw_top_z to -68mm gives ~22mm upper lip above a 22.2mm (50%) bottom air void ->
    //    must still emit CNC-SIM06 deep-bottom-void overhanging-lip warning!
    let mid_src = l_bracket_source(-68.0);
    let mid = compile_program_full(
        &mid_src,
        Some("mitsubishi_m80"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    assert!(mid.ok);
    let op2_mid = mid
        .simulation
        .as_ref()
        .expect("simulation present")
        .setups[1]
        .mill
        .as_ref()
        .expect("Op 2 mill sim");
    assert!(
        op2_mid
            .warnings
            .iter()
            .any(|w| w.code == "CNC-SIM06" && w.message.contains("bottom air void")),
        "jaw_top_z=-68mm (~22mm lip above 22.2mm bottom void) must emit CNC-SIM06 overhanging-lip warning, got: {:?}",
        op2_mid.warnings
    );

    // 3. Raising jaw_top_z to -45mm gives ~45mm solid grip (~67% of 67.2mm jaw height) -> clears CNC-SIM06!
    let deep_src = l_bracket_source(-45.0);
    let deep = compile_program_full(
        &deep_src,
        Some("mitsubishi_m80"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    assert!(deep.ok);
    let op2_deep = deep
        .simulation
        .as_ref()
        .expect("simulation present")
        .setups[1]
        .mill
        .as_ref()
        .expect("Op 2 mill sim");
    assert!(
        !op2_deep.warnings.iter().any(|w| w.code == "CNC-SIM06"),
        "raising jaw_top_z to -45mm (~45mm solid grip, 67% jaw height) should clear CNC-SIM06, got: {:?}",
        op2_deep.warnings
    );
}

#[test]
fn flip_180deg_hat_pinch_emits_cnc_sim06_while_clean_under_hat_grip_passes() {
    let make_src = |op2_jaw_top_z: f64| -> String {
        format!(
            r#"
clearnc v1

program "JawGrip_180Deg_CarrierHat" {{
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
  step "Cut deep perimeter down to -22mm leaving 18mm bottom carrier hat" {{
    profile_outside {{ tool: em12, contour: inner_part, z_top: 0mm, z_bottom: -22mm, step_down: 5.5mm, speed: 5000 rpm, feed: 1000 mm/min }}
  }}
}}

setup "Op 2 - Bottom (-Z)" (axis: -Z) {{
  workholding {{
    type: vise
    from_setup: 1
    flip: "flip_front_to_back"
    jaw_top_z: {op2_jaw_top_z:.1}mm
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
}}
"#
        )
    };

    // 1. Dangerous hat pinch: jaw_top_z = -15mm reaches 3mm into the wider overhanging carrier hat
    //    (Z in [-18, 0]), blocking the jaws from closing onto the 22mm tall inner walls below (-40..-18)!
    let pinch_src = make_src(-15.0);
    let pinch = compile_program_full(&pinch_src, Some("fanuc_mill"), None, None, None, Some("standard"));
    assert!(pinch.ok);
    let op2_pinch = pinch
        .simulation
        .as_ref()
        .expect("simulation present")
        .setups[1]
        .mill
        .as_ref()
        .expect("Op 2 mill sim");
    assert!(
        op2_pinch.warnings.iter().any(|w| w.code == "CNC-SIM06"),
        "Op 2 jaws pinching only 3mm of the overhanging carrier hat above a 22mm air gap must emit CNC-SIM06, got: {:?}",
        op2_pinch.warnings
    );

    // 2. Clean textbook under-hat clamp: jaw_top_z = -22mm stays safely below the -18mm carrier hat,
    //    so jaws close cleanly onto the 18mm tall finished inner walls (-40..-22) with 100% solid contact!
    let clean_src = make_src(-22.0);
    let clean = compile_program_full(&clean_src, Some("fanuc_mill"), None, None, None, Some("standard"));
    assert!(clean.ok);
    let op2_clean = clean
        .simulation
        .as_ref()
        .expect("simulation present")
        .setups[1]
        .mill
        .as_ref()
        .expect("Op 2 mill sim");
    assert!(
        !op2_clean.warnings.iter().any(|w| w.code == "CNC-SIM06"),
        "Op 2 jaws clamping cleanly underneath the carrier hat on finished walls should emit 0 CNC-SIM06 warnings, got: {:?}",
        op2_clean.warnings
    );
}
