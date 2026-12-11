use clearnc::simulate::{AxisReference, SetupReferencingPlan};
use clearnc::{simulate_source, simulate_source_with_pickup_mode};

fn axis<'a>(plan: &'a SetupReferencingPlan, name: &str) -> &'a AxisReference {
    plan.axes
        .iter()
        .find(|a| a.axis == name)
        .unwrap_or_else(|| panic!("missing axis '{name}' in referencing plan: {plan:#?}"))
}

const PART1_SANDWICH_PLATE_CNC: &str = r#"clearnc v1

program "MOCHA-02_Sandwich_Plate_12mm" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
  author:   engineer
}

params {
  part_x      = 114mm
  part_y      = 100mm
  part_h      = 12mm
  corner_r    = 10mm
  edge_chf    = 1.0mm
  hole_pcd    = 70mm
  slot_x      = 45mm
  slot_len    = 80mm
  slot_w      = 9.05mm
  side_x_alw  = 5.5mm
  side_y_alw  = 2.0mm
  top_alw     = 0.5mm
  carrier_tab = 3.5mm
  wall_alw    = 0.25mm
}

stock {
  form: block
  size: (part_x + 2 * side_x_alw, part_y + 2 * side_y_alw, top_alw + part_h + carrier_tab)
}

tools {
  referenced: false
  tool face_63  { pocket: 1, type: face_mill,     dia: 63mm,  flutes: 5, reach: 40mm, material: indexable_carbide, coolant_type: external, max_step_over: 75% }
  tool em_12    { pocket: 2, type: flat_end_mill, dia: 12mm,  flutes: 4, flute_len: 26mm, reach: 28mm, material: coated_carbide, coolant_type: external, center_cutting: true, comp_mode: wear }
  tool drill_60 { pocket: 3, type: twist_drill,   dia: 6.0mm, angle: 118deg, material: hss_co, coolant_type: external, max_depth: 40mm, depth_ref: full_dia }
  tool em_6     { pocket: 6, type: flat_end_mill, dia: 6mm,   flutes: 4, flute_len: 16mm, reach: 20mm, material: coated_carbide, coolant_type: external, center_cutting: true, comp_mode: wear }
  tool probe_1  { pocket: 8, type: touch_probe,   dia: 4mm,   reach: 40mm }
}

contour outer_profile {
  rect center: (0mm, 0mm), size: (part_x, part_y), corner_rad: corner_r
}

contour left_slot {
  rect center: (-slot_x, 0mm), size: (slot_w, slot_len), corner_rad: slot_w / 2
}

contour right_slot {
  rect center: (slot_x, 0mm), size: (slot_w, slot_len), corner_rad: slot_w / 2
}

setup "Op 1 - Non-CSK Side (+Z), G54 = Raw Stock Center" (axis: +Z) {
  workholding {
    type:      vise
    grip_z:    8.0mm
    jaw_top_z: -(top_alw + 7.5mm)
  }

  datum {
    work_offset: "G54"
    x_zero:      stock_center
    y_zero:      stock_center
    z_zero:      stock_top
  }

  safety {
    retract_z:     30mm
    clearance_z:   3mm
    cut_direction: climb
  }

  step "Face raw top (Z0 to -0.5mm)" {
    face_mill { tool: face_63, from_z: 0mm, to_z: -top_alw, step_down: 0.5mm, step_over: 60%, speed: 480 rpm, feed: 320 mm/min, coolant: flood }
  }

  step "Finish top half of outer profile" {
    profile_outside { tool: em_12, contour: outer_profile, datum_tag: "D_OUTER_WALL", datum_tags: ["D_REAR_WALL", "D_LEFT_WALL"], z_top: -top_alw, z_bottom: -(top_alw + 6.5mm), step_down: 6.5mm, comp_mode: wear, lead_in: arc(rad: 6mm), speed: 1850 rpm, feed: 440 mm/min, coolant: flood }
  }

  step "Drill slot pilots & finish 2x 9.05x80mm full-depth through-slots" {
    drill          { tool: drill_60, at: [(-slot_x, 0mm), (slot_x, 0mm)], z_top: -top_alw, depth: part_h + 0.5mm, depth_ref: full_dia, peck: 1.5mm, speed: 800 rpm, feed: 75 mm/min, coolant: flood }
    pocket         { tool: em_6, boundary: left_slot,  z_top: -top_alw, z_bottom: -(top_alw + part_h + 0.5mm), step_down: 1.5mm, step_over: 35%, entry: helix(dia: 2.4mm, ramp: 2deg), leave_wall: wall_alw, comp_mode: cam, speed: 3600 rpm, feed: 360 mm/min, coolant: flood }
    profile_inside { tool: em_6, contour:  left_slot,  datum_tag: "D_SLOT_L", z_top: -top_alw, z_bottom: -(top_alw + part_h + 0.5mm), step_down: 3.0mm, comp_mode: wear, lead_in: arc(rad: 1.5mm), speed: 3600 rpm, feed: 420 mm/min, coolant: flood }
    pocket         { tool: em_6, boundary: right_slot, z_top: -top_alw, z_bottom: -(top_alw + part_h + 0.5mm), step_down: 1.5mm, step_over: 35%, entry: helix(dia: 2.4mm, ramp: 2deg), leave_wall: wall_alw, comp_mode: cam, speed: 3600 rpm, feed: 360 mm/min, coolant: flood }
    profile_inside { tool: em_6, contour:  right_slot, datum_tag: "D_SLOT_R", z_top: -top_alw, z_bottom: -(top_alw + part_h + 0.5mm), step_down: 3.0mm, comp_mode: wear, lead_in: arc(rad: 1.5mm), speed: 3600 rpm, feed: 420 mm/min, coolant: flood }
  }
}

setup "Op 2 - Flipped 180 deg about X (Datum A UP), G55 = Two-Slot Midpoint & Parallels Z0" (axis: -Z) {
  workholding {
    type:            vise
    from_setup:      1
    flip:            "180deg_about_x"
    parallels_top_z: -part_h
    jaw_top_z:       -7.0mm
  }

  datum {
    work_offset:    "G55"
    xy_from_datum:  "D_SLOT_L"
    part_thickness: part_h
    x_zero:         center
    y_zero:         center
    z_zero:         finished_top_face
  }

  safety {
    retract_z:     30mm
    clearance_z:   3mm
    cut_direction: climb
  }

  step "Deck off 3.5mm carrier tab to exact 12.0mm finished thickness (Z+3.5 -> Z0 Datum A)" {
    face_mill { tool: face_63, from_z: carrier_tab, to_z: 0.45mm, step_down: 1.05mm, step_over: 60%, speed: 480 rpm, feed: 320 mm/min, coolant: flood }
    face_mill { tool: face_63, from_z: 0.45mm,      to_z: 0mm,    step_down: 0.45mm, step_over: 60%, speed: 480 rpm, feed: 300 mm/min, coolant: flood }
  }

  step "Locate G55 XY via two full-depth thru-slots midpoint & verify Z0 from vise parallels" {
    locate_datum {
      work_offset:   "G55"
      probe_tool:    probe_1
      xy:            two_slots(datum_a: "D_SLOT_L", datum_b: "D_SLOT_R", origin: midpoint, tol: 0.02mm)
      rotation:      fixed_jaw(datum: "D_REAR_WALL")
      z:             parallels(height: part_h)
      manual_method: edge_finder
    }
  }

  step "Finish remaining outer profile" {
    profile_outside { tool: em_12, contour: outer_profile, z_top: 0mm, z_bottom: -6.0mm, step_down: 6.0mm, comp_mode: wear, lead_in: arc(rad: 3mm), speed: 1850 rpm, feed: 440 mm/min, coolant: flood }
  }
}
"#;

#[test]
fn sandwich_plate_op1_and_op2_two_phase_referencing_plan() {
    let (report, sim_opt, _, _) = simulate_source_with_pickup_mode(
        PART1_SANDWICH_PLATE_CNC,
        Some(false),
        None,
        None,
        Some("manual"),
    );
    assert!(report.ok(), "unexpected errors: {:?}", report.diagnostics);
    let sim = sim_opt.expect("simulation result");
    assert_eq!(sim.setups.len(), 2);

    // ---- Setup 1 (Op 1, G54 setup_datum) ----
    let ref1 = sim.setups[0]
        .referencing
        .as_ref()
        .expect("Op 1 referencing plan");
    assert_eq!(ref1.work_offset, "G54");
    assert_eq!(ref1.pickup_mode, "setup_datum");
    assert!(!ref1.has_preliminary_cut);
    assert_eq!(ref1.locate_at_segment, None);
    assert_eq!(ref1.axes.len(), 4);

    let r1_rot = axis(ref1, "rot");
    assert_eq!(r1_rot.method, "fixed_jaw");
    assert_eq!(r1_rot.owner, "fixture");
    assert_eq!(r1_rot.phase, "pre_cut");
    assert_eq!(
        r1_rot.highlight_edge,
        Some([[-62.5, 52.0, 0.0], [62.5, 52.0, 0.0]])
    );

    let r1_z = axis(ref1, "z");
    assert_eq!(r1_z.method, "stock_top");
    assert_eq!(r1_z.highlight_plane_z, Some(0.0));

    let r1_x = axis(ref1, "x");
    assert_eq!(r1_x.method, "stock_center");
    assert_eq!(r1_x.check_span_mm, Some(125.0));
    assert_eq!(r1_x.touch_points.len(), 2);
    assert_eq!(r1_x.touch_points[0].index, 1);
    assert_eq!(r1_x.touch_points[0].xyz, [-62.5, 0.0, 0.0]);
    assert_eq!(r1_x.touch_points[1].index, 2);
    assert_eq!(r1_x.touch_points[1].xyz, [62.5, 0.0, 0.0]);
    assert_eq!(r1_x.midpoint, Some([0.0, 0.0, 0.0]));

    let r1_y = axis(ref1, "y");
    assert_eq!(r1_y.method, "stock_center");
    assert_eq!(r1_y.check_span_mm, Some(104.0));
    assert_eq!(r1_y.touch_points.len(), 2);
    assert_eq!(r1_y.touch_points[0].index, 3);
    assert_eq!(r1_y.touch_points[0].xyz, [0.0, 52.0, 0.0]);
    assert_eq!(r1_y.touch_points[1].index, 4);
    assert_eq!(r1_y.touch_points[1].xyz, [0.0, -52.0, 0.0]);

    // ---- Setup 2 (Op 2, G55 two-phase locate_datum) ----
    let ref2 = sim.setups[1]
        .referencing
        .as_ref()
        .expect("Op 2 referencing plan");
    assert_eq!(ref2.work_offset, "G55");
    assert_eq!(ref2.pickup_mode, "manual");
    assert!(ref2.has_preliminary_cut);
    let loc_seg = ref2.locate_at_segment.expect("locate_at_segment");
    assert!(loc_seg > 0, "locate_at_segment must be after preliminary face cut");
    assert!(
        ref2.preliminary_cut_label
            .as_deref()
            .unwrap_or("")
            .contains("3.5mm carrier tab"),
        "preliminary_cut_label={:?}",
        ref2.preliminary_cut_label
    );
    assert!(ref2.pre_cut_xy_note.is_some());
    assert_eq!(ref2.axes.len(), 4);

    let r2_rot = axis(ref2, "rot");
    assert_eq!(r2_rot.method, "fixed_jaw");
    assert_eq!(r2_rot.owner, "fixture");
    assert_eq!(r2_rot.phase, "both");
    assert_eq!(r2_rot.active_from_segment, 0);
    assert_eq!(r2_rot.datum_tags, vec!["D_REAR_WALL"]);
    assert_eq!(
        r2_rot.highlight_edge,
        Some([[-57.0, 50.0, -7.0], [57.0, 50.0, -7.0]])
    );

    let r2_z = axis(ref2, "z");
    assert_eq!(r2_z.method, "parallels");
    assert_eq!(r2_z.owner, "operator");
    assert_eq!(r2_z.chip, "Parallels +12");
    assert_eq!(r2_z.phase, "both");
    assert_eq!(r2_z.active_from_segment, 0);
    assert_eq!(r2_z.highlight_plane_z, Some(-12.0));
    assert_eq!(r2_z.check_span_mm, Some(12.0));
    assert_eq!(
        r2_z.formula.as_deref(),
        Some("Parallels (-12.000) + 12.000mm = G55 Z0")
    );
    let z_span = r2_z.span_line.expect("parallels vertical span_line");
    assert_eq!(z_span[0][2], -12.0);
    assert_eq!(z_span[1][2], 0.0);
    assert!(z_span[0][0] > 62.5, "dimension arrow sits outside part X extent");

    let r2_x = axis(ref2, "x");
    assert_eq!(r2_x.method, "two_slots");
    assert_eq!(r2_x.owner, "operator");
    assert_eq!(r2_x.chip, "Two Slots");
    assert_eq!(r2_x.phase, "post_cut");
    assert_eq!(r2_x.active_from_segment, loc_seg);
    assert_eq!(r2_x.datum_tags, vec!["D_SLOT_L", "D_SLOT_R"]);
    assert_eq!(r2_x.check_span_mm, Some(99.05));
    assert_eq!(r2_x.check_tol_mm, Some(0.02));
    assert_eq!(
        r2_x.formula.as_deref(),
        Some("(-49.525 + +49.525) / 2 = 0.000")
    );
    assert_eq!(
        r2_x.check_note.as_deref(),
        Some("Span + tip dia = 99.050 mm (tip radius cancels)")
    );
    assert_eq!(r2_x.touch_points.len(), 2);
    assert_eq!(r2_x.touch_points[0].index, 1);
    assert_eq!(r2_x.touch_points[0].xyz, [-49.525, 0.0, 0.0]);
    assert_eq!(r2_x.touch_points[0].normal, [1.0, 0.0, 0.0]);
    assert_eq!(r2_x.touch_points[1].index, 2);
    assert_eq!(r2_x.touch_points[1].xyz, [49.525, 0.0, 0.0]);
    assert_eq!(r2_x.touch_points[1].normal, [-1.0, 0.0, 0.0]);
    assert_eq!(
        r2_x.span_line,
        Some([[-49.525, 0.0, 0.0], [49.525, 0.0, 0.0]])
    );
    assert_eq!(r2_x.midpoint, Some([0.0, 0.0, 0.0]));

    let r2_y = axis(ref2, "y");
    assert_eq!(r2_y.method, "slot_center");
    assert_eq!(r2_y.owner, "operator");
    assert_eq!(r2_y.chip, "Slot-L");
    assert_eq!(r2_y.phase, "post_cut");
    assert_eq!(r2_y.active_from_segment, loc_seg);
    assert_eq!(r2_y.datum_tags, vec!["D_SLOT_L"]);
    assert_eq!(r2_y.check_span_mm, Some(80.0));
    assert_eq!(r2_y.check_tol_mm, Some(0.02));
    assert_eq!(
        r2_y.formula.as_deref(),
        Some("(+40.000 + -40.000) / 2 = 0.000")
    );
    assert_eq!(
        r2_y.check_note.as_deref(),
        Some("At X=-45.000: span + tip dia = 80.000 mm (tip radius cancels)")
    );
    assert_eq!(r2_y.touch_points.len(), 2);
    assert_eq!(r2_y.touch_points[0].index, 3);
    assert_eq!(r2_y.touch_points[0].xyz, [-45.0, 40.0, 0.0]);
    assert_eq!(r2_y.touch_points[0].normal, [0.0, -1.0, 0.0]);
    assert_eq!(r2_y.touch_points[1].index, 4);
    assert_eq!(r2_y.touch_points[1].xyz, [-45.0, -40.0, 0.0]);
    assert_eq!(r2_y.touch_points[1].normal, [0.0, 1.0, 0.0]);
    assert_eq!(
        r2_y.span_line,
        Some([[-45.0, 40.0, 0.0], [-45.0, -40.0, 0.0]])
    );
    assert_eq!(r2_y.midpoint, Some([-45.0, 0.0, 0.0]));

    // Verify JSON contract serialization round-trip
    let json_val = serde_json::to_value(ref2).expect("serialize referencing");
    assert_eq!(json_val["work_offset"], "G55");
    assert_eq!(json_val["has_preliminary_cut"], true);
    assert_eq!(json_val["axes"].as_array().unwrap().len(), 4);

    // Also verify guided_macro and probe owner mappings on the exact same program!
    let (_, sim_guided, _, _) = simulate_source_with_pickup_mode(
        PART1_SANDWICH_PLATE_CNC,
        Some(false),
        None,
        None,
        Some("guided_macro"),
    );
    let ref2_g = sim_guided.unwrap().setups[1].referencing.clone().unwrap();
    assert_eq!(ref2_g.pickup_mode, "guided_macro");
    assert_eq!(axis(&ref2_g, "rot").owner, "fixture");
    assert_eq!(axis(&ref2_g, "x").owner, "guided_macro");
    assert_eq!(axis(&ref2_g, "y").owner, "guided_macro");
    assert_eq!(axis(&ref2_g, "z").owner, "guided_macro");

    let (_, sim_probe, _, _) = simulate_source_with_pickup_mode(
        PART1_SANDWICH_PLATE_CNC,
        Some(false),
        None,
        Some(true),
        Some("probe"),
    );
    let ref2_p = sim_probe.unwrap().setups[1].referencing.clone().unwrap();
    assert_eq!(ref2_p.pickup_mode, "probe");
    assert_eq!(axis(&ref2_p, "rot").owner, "fixture");
    assert_eq!(axis(&ref2_p, "x").owner, "machine_probe");
    assert_eq!(axis(&ref2_p, "y").owner, "machine_probe");
    assert_eq!(axis(&ref2_p, "z").owner, "machine_probe");
}

#[test]
fn soft_jaw_and_dowel_subplate_referencing_plans() {
    let soft_jaw_src = r#"clearnc v1
program "SoftJawTest" { flavor: mill_3axis, units: metric, material: "6061-T6" }
stock { form: block, size: (100mm, 80mm, 20mm) }
tools {
  tool em10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 35mm, center_cutting: true }
}
contour outer { rect center: (0mm, 0mm), size: (90mm, 70mm), corner_rad: 5mm }

setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 8mm, jaw_top_z: -12mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 25mm, clearance_z: 3mm, cut_direction: climb }
  step "Outer" {
    profile_outside { tool: em10, contour: outer, z_top: 0mm, z_bottom: -10mm, step_down: 5mm, speed: 6000 rpm, feed: 900 mm/min, coolant: flood }
  }
}

setup "Op 2 - Soft Jaws" (axis: -Z) {
  workholding { type: soft_jaws, from_setup: 1, flip: "180deg_about_x", pocket_shape: outer, pocket_depth: 8mm }
  datum { work_offset: "G55", part_thickness: 18mm, x_zero: center, y_zero: center, z_zero: finished_top_face }
  safety { retract_z: 25mm, clearance_z: 3mm, cut_direction: climb }
  step "Face" {
    face_mill { tool: em10, from_z: 2mm, to_z: 0mm, step_down: 1mm, step_over: 60%, speed: 6000 rpm, feed: 900 mm/min, coolant: flood }
  }
}
"#;
    let (rep, sim_opt, _) = simulate_source(soft_jaw_src);
    assert!(rep.ok(), "soft jaw errors: {:?}", rep.diagnostics);
    let sim = sim_opt.expect("sim");
    let ref_sj = sim.setups[1].referencing.as_ref().expect("soft jaw ref");
    assert_eq!(ref_sj.work_offset, "G55");
    assert_eq!(ref_sj.pickup_mode, "fixture");
    assert_eq!(axis(ref_sj, "rot").method, "soft_jaw_pocket");
    assert_eq!(axis(ref_sj, "rot").owner, "fixture");
    assert_eq!(axis(ref_sj, "x").method, "soft_jaw_pocket");
    assert_eq!(axis(ref_sj, "x").owner, "fixture");
    assert_eq!(axis(ref_sj, "y").method, "soft_jaw_pocket");
    assert_eq!(axis(ref_sj, "z").owner, "fixture");

    let dowel_src = r#"clearnc v1
program "DowelSubplateTest" { flavor: mill_3axis, units: metric, material: "6061-T6" }
stock { form: block, size: (120mm, 80mm, 15mm) }
tools {
  tool em10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 35mm, center_cutting: true }
}
contour pocket_a { rect center: (0mm, 0mm), size: (40mm, 30mm), corner_rad: 6mm }

setup "Op 1 - Dowel Subplate" (axis: +Z) {
  workholding {
    type: dowel_subplate
    pins: [
      pin(name: "PIN_A", at: (-40mm, 0mm), dia: 8mm, height: 12mm),
      pin(name: "PIN_B", at: (40mm, 0mm), dia: 8mm, height: 12mm)
    ]
  }
  datum { work_offset: "G54", x_zero: center, y_zero: center, z_zero: stock_top }
  safety { retract_z: 25mm, clearance_z: 3mm, cut_direction: climb }
  step "Pocket" {
    pocket { tool: em10, boundary: pocket_a, z_top: 0mm, z_bottom: -5mm, step_down: 2.5mm, step_over: 45%, speed: 6000 rpm, feed: 900 mm/min, coolant: flood }
  }
}
"#;
    let (rep2, sim_opt2, _) = simulate_source(dowel_src);
    assert!(rep2.ok(), "dowel errors: {:?}", rep2.diagnostics);
    let sim2 = sim_opt2.expect("sim2");
    let ref_dp = sim2.setups[0].referencing.as_ref().expect("dowel ref");
    assert_eq!(ref_dp.pickup_mode, "fixture");
    let dp_rot = axis(ref_dp, "rot");
    assert_eq!(dp_rot.method, "dowel_pins");
    assert_eq!(dp_rot.owner, "fixture");
    assert_eq!(dp_rot.check_span_mm, Some(80.0));
    assert_eq!(dp_rot.touch_points.len(), 2);
    assert_eq!(axis(ref_dp, "x").method, "dowel_pins");
    assert_eq!(axis(ref_dp, "y").method, "dowel_pins");
}

#[test]
fn x_web_locate_datum_referencing_plan() {
    let src = r#"clearnc v1
program "XWebTest" { flavor: mill_3axis, units: metric, material: "6061-T6" }
stock { form: block, size: (110mm, 70mm, 20mm) }
tools {
  tool em10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 35mm, center_cutting: true }
}
contour outer_rect { rect center: (0mm, 0mm), size: (100mm, 60mm), corner_rad: 4mm }

setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 6mm, jaw_top_z: -14mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 25mm, clearance_z: 3mm, cut_direction: climb }
  step "Outer & Full-Depth X Ends" {
    profile_outside { tool: em10, contour: outer_rect, datum_tag: "D_REAR_WALL", z_top: 0mm, z_bottom: -12mm, step_down: 4mm, speed: 6000 rpm, feed: 900 mm/min, coolant: flood }
    profile_outside { tool: em10, contour: outer_rect, sides: x_ends, datum_tag: "D_X_ENDS", z_top: -12mm, z_bottom: -16.5mm, step_down: 4.5mm, speed: 6000 rpm, feed: 900 mm/min, coolant: flood }
  }
}

setup "Op 2" (axis: -Z) {
  workholding { type: vise, from_setup: 1, flip: "180deg_about_x", parallels_top_z: -16mm, jaw_top_z: -8mm }
  datum { work_offset: "G55", part_thickness: 16mm, x_zero: center, y_zero: center, z_zero: finished_top_face }
  safety { retract_z: 25mm, clearance_z: 3mm, cut_direction: climb }
  step "Deck Carrier Tab" {
    face_mill { tool: em10, from_z: 4mm, to_z: 0mm, step_down: 2mm, step_over: 60%, speed: 6000 rpm, feed: 900 mm/min, coolant: flood }
  }
  step "Locate X-Web" {
    locate_datum {
      work_offset: "G55"
      xy:          x_web(datum: "D_X_ENDS", y_datum: "D_REAR_WALL", tol: 0.03mm)
      rotation:    fixed_jaw(datum: "D_REAR_WALL")
      z:           parallels(height: 16mm)
      manual_method: edge_finder
    }
  }
  step "Finish Remainder" {
    profile_outside { tool: em10, contour: outer_rect, z_top: 0mm, z_bottom: -4.5mm, step_down: 4.5mm, speed: 6000 rpm, feed: 900 mm/min, coolant: flood }
  }
}
"#;
    let (rep, sim_opt, _) = simulate_source(src);
    assert!(rep.ok(), "x_web errors: {:?}", rep.diagnostics);
    let sim = sim_opt.expect("sim");
    let ref2 = sim.setups[1].referencing.as_ref().expect("op2 ref");
    assert!(ref2.has_preliminary_cut);
    assert!(ref2.locate_at_segment.unwrap_or(0) > 0);
    let x_ax = axis(ref2, "x");
    assert_eq!(x_ax.method, "x_web");
    assert_eq!(x_ax.chip, "X-Web");
    assert_eq!(x_ax.check_span_mm, Some(100.0));
    assert_eq!(x_ax.touch_points.len(), 2);
    assert_eq!(x_ax.touch_points[0].xyz, [-50.0, 0.0, 0.0]);
    assert_eq!(x_ax.touch_points[1].xyz, [50.0, 0.0, 0.0]);
    let y_ax = axis(ref2, "y");
    assert_eq!(y_ax.method, "fixed_jaw");
    assert_eq!(y_ax.touch_points.len(), 1);
    assert_eq!(y_ax.touch_points[0].index, 3);
    assert_eq!(y_ax.touch_points[0].xyz, [0.0, 30.0, 0.0]);
}

#[test]
fn lathe_referencing_plan_front_face_and_jaw_stop() {
    let src = r#"clearnc v1
program "LatheRefTest" { flavor: lathe, units: metric, material: "6061-T6" }
stock { form: round_bar, dia: 48mm, stick_out: 60mm }
tools {
  tool od_r   { type: od_turn, insert: "CNMG120408", hand: right, nose_rad: 0.8mm }
  tool cutoff { type: part_off, width: 3mm, max_dia: 55mm }
}
profile od_op1 (side: od) {
  start dia 0mm, z 0mm
  line  dia 26mm, z 0mm
  line  dia 26mm, z -15mm
  line  dia 40mm, z -15mm
  line  dia 40mm, z -32mm
}

setup "Op 1 - Front Face Z0" {
  workholding { chuck: hard_3jaw, grip_len: 20mm, jaw_face_z: -42mm }
  datum { work_offset: "G54", z_zero: finished_front_face }
  safety { safe_index: (dia 150mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2800 rpm }
  step "Face & Turn Op 1" {
    face { tool: od_r, from_z: 1.5mm, to_z: 0mm, doc: 0.75mm, speed: 240 m/min, feed: 0.20 mm/rev, coolant: flood }
    turn_rough { tool: od_r, profile: od_op1, doc: 2mm, leave_dia: 0.0mm, leave_z: 0.0mm, speed: 240 m/min, feed: 0.20 mm/rev, coolant: flood }
  }
  step "Part Off at -32mm" {
    part_off { tool: cutoff, at_z: -32mm, to_dia: dia 0mm, speed: 120 m/min, feed: 0.08 mm/rev, coolant: flood }
  }
}

setup "Op 2 - Flipped onto Jaw Stop Z0" {
  workholding { chuck: soft_jaws, grip_len: 14mm, jaw_face_z: 14mm, flipped: true, part_length: 31mm }
  datum { work_offset: "G55", z_zero: jaw_stop }
  safety { safe_index: (dia 150mm, z 70mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2800 rpm }
  step "Face Back Allowance 32->31mm" {
    face { tool: od_r, from_z: 32mm, to_z: 31mm, doc: 1mm, speed: 240 m/min, feed: 0.18 mm/rev, coolant: flood }
  }
}
"#;
    let (rep, sim_opt, _) = simulate_source(src);
    assert!(rep.ok(), "lathe errors: {:?}", rep.diagnostics);
    let sim = sim_opt.expect("sim");
    assert_eq!(sim.setups.len(), 2);

    // Setup 1: Front Face
    let r1 = sim.setups[0].referencing.as_ref().expect("lathe op1 ref");
    assert_eq!(r1.work_offset, "G54");
    assert_eq!(r1.axes.len(), 2);
    let r1_x = axis(r1, "x");
    assert_eq!(r1_x.method, "spindle_centerline");
    assert_eq!(r1_x.owner, "machine");
    assert_eq!(r1_x.chip, "Spindle CL");
    let r1_z = axis(r1, "z");
    assert_eq!(r1_z.method, "front_face");
    assert_eq!(r1_z.highlight_plane_z, Some(0.0));
    assert!(r1_z.span_line.is_some());
    assert!(r1_z.formula.as_deref().unwrap_or("").contains("1.500"));

    // Setup 2: Jaw Stop back datum
    let r2 = sim.setups[1].referencing.as_ref().expect("lathe op2 ref");
    assert_eq!(r2.work_offset, "G55");
    assert_eq!(r2.axes.len(), 2);
    let r2_z = axis(r2, "z");
    assert_eq!(r2_z.method, "jaw_stop");
    assert_eq!(r2_z.chip, "Jaw Stop");
    assert_eq!(r2_z.owner, "fixture");
    assert_eq!(r2_z.highlight_plane_z, Some(0.0));
    assert!(r2_z.span_line.is_some());
}

#[test]
fn real_part1_downloads_file_referencing_plan_if_present() {
    let p = std::path::Path::new(r"C:\Users\Rajesh\Downloads\part1 (1).cnc");
    if !p.exists() {
        return;
    }
    let src = std::fs::read_to_string(p).expect("read part1 (1).cnc");
    let (rep, sim_opt, _, _) =
        simulate_source_with_pickup_mode(&src, Some(false), None, None, Some("manual"));
    assert!(rep.ok(), "part1 (1).cnc errors: {:?}", rep.diagnostics);
    // Allow CNC-M14 stainless HSS-Co speed advisories introduced in v0.24.1 (Issue #42) on this legacy external file
    let non_sf_warnings: Vec<_> = rep
        .diagnostics
        .iter()
        .filter(|d| d.severity == clearnc::Severity::Warning && d.code != "CNC-M14")
        .collect();
    assert!(non_sf_warnings.is_empty(), "part1 (1).cnc unexpected warnings: {:?}", non_sf_warnings);
    let sim = sim_opt.expect("part1 sim");
    assert_eq!(sim.collision_count, 0, "part1 collisions: {:?}", sim.collisions);
    assert_eq!(sim.setups.len(), 2);

    let r1 = sim.setups[0].referencing.as_ref().expect("op1 ref");
    assert_eq!(r1.work_offset, "G54");
    assert_eq!(r1.axes.len(), 4);
    assert_eq!(axis(r1, "x").check_span_mm, Some(125.0));
    assert_eq!(axis(r1, "y").check_span_mm, Some(104.0));

    let r2 = sim.setups[1].referencing.as_ref().expect("op2 ref");
    assert_eq!(r2.work_offset, "G55");
    assert!(r2.has_preliminary_cut);
    assert!(r2.locate_at_segment.unwrap_or(0) > 0);
    assert_eq!(axis(r2, "z").check_span_mm, Some(12.0));
    assert_eq!(axis(r2, "x").check_span_mm, Some(99.05));
    assert_eq!(axis(r2, "y").check_span_mm, Some(80.0));
    assert_eq!(axis(r2, "x").touch_points.len(), 2);
    assert_eq!(axis(r2, "y").touch_points.len(), 2);
}
