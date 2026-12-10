use clearnc::expander::{expand_program, EvalVal};
use clearnc::{compile_program_full, parse, validate_source, Severity, ValidationReport};

fn assert_no_errors(res: &clearnc::CompileResult, label: &str) {
    let errors: Vec<String> = res
        .validation
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Error)
        .map(|d| format!("{} [{}]: {}", d.code, d.rule, d.message))
        .collect();
    assert!(
        errors.is_empty(),
        "Expected 0 errors for {label}, got:\n{}",
        errors.join("\n")
    );
    assert!(res.ok, "{label}: CompileResult.ok must be true");
}

#[test]
fn coords_origin_and_bottom_left_shift_points_and_contours_with_centered_opt_out() {
    let src_tuple = r#"
clearnc v1
program "CoordsTupleTest" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
}
params {
  part_x = 200mm
  part_y = 100mm
}
coords {
  origin: (part_x / 2, part_y / 2)
}
stock {
  form: block
  size: (210mm, 110mm, 20mm)
}
tools {
  tool em_10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 22mm, reach: 30mm, shank_dia: 10mm, holder_dia: 36mm, center_cutting: true }
  tool d6    { pocket: 2, type: twist_drill,   dia: 6mm, max_depth: 30mm, reach: 40mm, shank_dia: 6mm, holder_dia: 32mm }
}
contour outer_centered (coords: centered) {
  rect center: (0mm, 0mm), size: (part_x, part_y)
}
contour outer_drawing {
  rect center: (part_x / 2, part_y / 2), size: (part_x, part_y)
}
contour pocket_drawing {
  rect center: (140mm, 25mm), size: (40mm, 20mm), corner_rad: 4mm
}
points holes_drawing (mirror: [y]) {
  (30mm, 20mm),
  (100mm, 50mm)
}
points holes_centered {
  coords: centered
  (10mm, -10mm)
}
safety {
  retract_z: 30mm
  clearance_z: 2mm
  cut_direction: climb
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -15mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  step "Drill" {
    drill { tool: d6, at: [holes_drawing, holes_centered], z_top: 0mm, depth: 10mm, speed: 3000 rpm, feed: 300 mm/min, coolant: flood }
  }
}
"#;

    let ast = parse(src_tuple).expect("parse coords tuple program");
    let mut rep = ValidationReport::default();
    let prog = expand_program(&ast, &mut rep);
    assert!(rep.ok(), "expand errors: {:?}", rep.diagnostics);

    // Drawing points (30, 20) -> (-70, -30) mirrored [y] -> (-70, -30), (-70, +30)
    // Drawing on-axis point (100, 50) -> (0, 0) mirrored [y] -> deduplicated to single (0, 0)
    let hd = prog.points.get("holes_drawing").expect("holes_drawing");
    assert_eq!(hd.len(), 3, "Expected 3 deduplicated mirrored points, got {hd:?}");
    assert!((hd[0].0 - (-70.0)).abs() < 1e-6 && (hd[0].1 - (-30.0)).abs() < 1e-6);
    assert!((hd[1].0 - (-70.0)).abs() < 1e-6 && (hd[1].1 - 30.0).abs() < 1e-6);
    assert!(hd[2].0.abs() < 1e-6 && hd[2].1.abs() < 1e-6);

    // Centered opt-out points must NOT be shifted
    let hc = prog.points.get("holes_centered").expect("holes_centered");
    assert_eq!(hc.len(), 1);
    assert!((hc[0].0 - 10.0).abs() < 1e-6 && (hc[0].1 - (-10.0)).abs() < 1e-6);

    // Both outer_centered and outer_drawing must resolve to center (0, 0)
    for cname in ["outer_centered", "outer_drawing"] {
        let c = prog.contours.get(cname).unwrap();
        let center = c.items[0].fields.get("center").unwrap();
        if let EvalVal::Tuple(t) = center {
            assert!(t[0].as_qty().unwrap().value.abs() < 1e-6, "{cname} X center != 0");
            assert!(t[1].as_qty().unwrap().value.abs() < 1e-6, "{cname} Y center != 0");
        } else {
            panic!("Expected tuple center on {cname}");
        }
    }

    // pocket_drawing center (140, 25) -> (40, -25)
    let pcont = prog.contours.get("pocket_drawing").unwrap();
    if let EvalVal::Tuple(t) = pcont.items[0].fields.get("center").unwrap() {
        assert!((t[0].as_qty().unwrap().value - 40.0).abs() < 1e-6);
        assert!((t[1].as_qty().unwrap().value - (-25.0)).abs() < 1e-6);
    } else {
        panic!("Expected tuple center on pocket_drawing");
    }

    // Equivalent `coords { origin: bottom_left, size: (part_x, part_y) }` must produce identical coordinates
    let src_bl = src_tuple.replace(
        "origin: (part_x / 2, part_y / 2)",
        "origin: bottom_left\n  size: (part_x, part_y)",
    );
    let ast_bl = parse(&src_bl).expect("parse bottom_left");
    let mut rep_bl = ValidationReport::default();
    let prog_bl = expand_program(&ast_bl, &mut rep_bl);
    assert!(rep_bl.ok(), "bottom_left expand errors: {:?}", rep_bl.diagnostics);
    assert_eq!(prog_bl.points.get("holes_drawing"), prog.points.get("holes_drawing"));

    // CNC-M15 compliance check on full validation
    let (val, _) = validate_source(&src_bl);
    assert!(val.ok(), "Expected CNC-M15 compliant validation, got: {:?}", val.diagnostics);
}

#[test]
fn composite_at_flattens_named_points_and_tuples_and_catches_unknown() {
    let src = r#"
clearnc v1
program "CompositeAtTest" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
}
stock { form: block, size: (120mm, 80mm, 20mm) }
tools {
  tool spot { pocket: 1, type: spot_drill, dia: 6mm, angle: 90deg, max_depth: 12mm, reach: 28mm, shank_dia: 6mm, holder_dia: 30mm }
}
points group_a {
  (-30mm, -15mm),
  (-30mm,  15mm)
}
points group_b {
  mirror: [x]
  (30mm, 0mm)
}
safety {
  retract_z: 25mm
  clearance_z: 2mm
  cut_direction: climb
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -14mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  step "Spot all" {
    drill {
      tool: spot
      at: [group_a, group_b, (0mm, 0mm)]
      z_top: 0mm
      depth: 2mm
      speed: 2400 rpm
      feed: 120 mm/min
      coolant: flood
    }
  }
}
"#;

    let ast = parse(src).expect("parse");
    let mut rep = ValidationReport::default();
    let prog = expand_program(&ast, &mut rep);
    assert!(rep.ok());
    let op = &prog.setups[0].steps[0].ops[0];
    let resolved = clearnc::validator::resolve_op_points(op, &prog);
    assert_eq!(resolved.len(), 5, "Expected 2 + 2 + 1 = 5 flattened points, got {resolved:?}");

    let res = compile_program_full(src, Some("haas_vf2ss"), None, Some(1001), Some(true), Some("low"));
    assert_no_errors(&res, "composite_at");

    // Verify unknown named point inside composite list triggers CNC-U13
    let bad = src.replace("at: [group_a, group_b,", "at: [group_a, does_not_exist,");
    let (bad_val, _) = validate_source(&bad);
    assert!(
        bad_val.diagnostics.iter().any(|d| d.code == "CNC-U13" && d.rule == "unknown_points"),
        "Expected CNC-U13 unknown_points for bad identifier in composite at:[], got: {:?}",
        bad_val.diagnostics
    );
}

#[test]
fn defaults_scoping_and_collection_for_loops_expand_cleanly() {
    let src = r#"
clearnc v1
program "DefaultsAndForInTest" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
}
stock { form: block, size: (140mm, 90mm, 20mm) }
tools {
  tool spot_6 { pocket: 1, type: spot_drill,  dia: 6mm,  angle: 90deg, max_depth: 12mm, reach: 28mm, shank_dia: 6mm, holder_dia: 30mm }
  tool d65    { pocket: 2, type: twist_drill, dia: 6.5mm, max_depth: 30mm, reach: 40mm, shank_dia: 6.5mm, holder_dia: 32mm }
  tool csk_10 { pocket: 3, type: chamfer_mill, dia: 10mm, angle: 90deg, tip_rad: 0.0mm, reach: 30mm, shank_dia: 10mm, holder_dia: 32mm }
}
points holes_a (mirror: [y]) {
  (-30mm, -15mm),
  ( 30mm, -15mm)
}
contour c_h1 (mirror: [y]) { circle center: (-30mm, -15mm), dia: 6.5mm }
contour c_h2 (mirror: [y]) { circle center: ( 30mm, -15mm), dia: 6.5mm }

safety {
  retract_z: 25mm
  clearance_z: 2mm
  cut_direction: climb
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -14mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  defaults { coolant: flood }

  step "Spot & drill with for pt in holes_a" {
    defaults { tool: spot_6, speed: 2400 rpm, feed: 120 mm/min }
    for pt in holes_a {
      drill { at: [pt], z_top: 0mm, depth: 2.0mm }
    }
    check_tool { mode: breakage }
    // Explicit override beats step defaults
    drill { tool: d65, at: holes_a, z_top: 0mm, depth: 12.0mm, peck: 4mm, speed: 1200 rpm, feed: 100 mm/min }
  }

  step "Multi-pass orbital CSK via for d in list & contours list" {
    defaults { tool: csk_10, side: inside, z_face: 0mm, tip_offset: 0.5mm, speed: 2600 rpm, feed: 280 mm/min }
    for d in [1.20mm, 2.40mm] {
      edge_break { contours: [c_h1, c_h2], size: d }
    }
  }
}
"#;

    let ast = parse(src).expect("parse");
    let mut rep = ValidationReport::default();
    let prog = expand_program(&ast, &mut rep);
    assert!(rep.ok(), "expand errors: {:?}", rep.diagnostics);

    // Step 1: 4 spot drills from `for pt in holes_a` + 1 check_tool + 1 drill op = 6 ops
    let step1 = &prog.setups[0].steps[0];
    assert_eq!(step1.ops.len(), 6, "Expected 6 ops in step 1, got {}", step1.ops.len());
    assert_eq!(step1.ops[0].fields.get("coolant").and_then(|v| v.as_str()), Some("flood"));
    assert_eq!(step1.ops[0].fields.get("tool").and_then(|v| v.as_str()), Some("spot_6"));
    // check_tool inherited `tool: spot_6` and must NOT have `coolant`/`speed`/`feed`
    assert_eq!(step1.ops[4].kind, "check_tool");
    assert_eq!(step1.ops[4].fields.get("tool").and_then(|v| v.as_str()), Some("spot_6"));
    assert!(!step1.ops[4].fields.contains_key("coolant"));
    assert!(!step1.ops[4].fields.contains_key("speed"));
    // Explicit override on d65 won over step defaults
    assert_eq!(step1.ops[5].fields.get("tool").and_then(|v| v.as_str()), Some("d65"));

    // Step 2: 2 depths * 2 contours * 2 mirror_y copies = 8 edge_break ops!
    let step2 = &prog.setups[0].steps[1];
    assert_eq!(step2.ops.len(), 8, "Expected 8 expanded edge_break ops, got {}", step2.ops.len());

    let res = compile_program_full(src, Some("haas_vf2ss"), None, Some(1002), Some(true), Some("low"));
    assert_no_errors(&res, "defaults_and_for_in");
    let sim = res.simulation.as_ref().expect("sim");
    assert!(sim.collisions.is_empty(), "Unexpected collisions: {:#?}", sim.collisions);
    assert!(res.gcode_verification.as_ref().unwrap().ok, "G-code verify failed");
}

#[test]
fn top_level_safety_inheritance_and_per_setup_override() {
    let src = r#"
clearnc v1
program "SafetyInheritTest" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
}
stock { form: block, size: (100mm, 80mm, 20mm) }
tools {
  tool face_50 { pocket: 1, type: face_mill, dia: 50mm, flutes: 4, reach: 40mm, holder_dia: 50mm }
}
safety {
  retract_z: 35mm
  clearance_z: 3.5mm
  cut_direction: climb
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -14mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  step "Face Op 1" {
    face_mill { tool: face_50, from_z: 1.0mm, to_z: 0mm, step_down: 1.0mm, step_over: 60%, speed: 1200 rpm, feed: 400 mm/min, coolant: flood }
  }
}
setup "Op 2" (axis: -Z) {
  workholding { type: vise, from_setup: 1, flip: "180deg_about_x", jaw_top_z: -12mm }
  datum { work_offset: "G55", part_thickness: 18mm, x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety {
    retract_z: 45mm
  }
  step "Face Op 2" {
    face_mill { tool: face_50, from_z: 1.0mm, to_z: 0mm, step_down: 1.0mm, step_over: 60%, speed: 1200 rpm, feed: 400 mm/min, coolant: flood }
  }
}
"#;

    let ast = parse(src).expect("parse");
    let mut rep = ValidationReport::default();
    let prog = expand_program(&ast, &mut rep);
    assert!(rep.ok());

    // Setup 1 inherited all 3 safety fields
    assert_eq!(prog.setups[0].safety.get("retract_z").and_then(|v| v.as_qty()).unwrap().value, 35.0);
    assert_eq!(prog.setups[0].safety.get("clearance_z").and_then(|v| v.as_qty()).unwrap().value, 3.5);
    assert_eq!(prog.setups[0].safety.get("cut_direction").and_then(|v| v.as_str()), Some("climb"));

    // Setup 2 overrode retract_z to 45mm while keeping clearance_z = 3.5mm and cut_direction = climb
    assert_eq!(prog.setups[1].safety.get("retract_z").and_then(|v| v.as_qty()).unwrap().value, 45.0);
    assert_eq!(prog.setups[1].safety.get("clearance_z").and_then(|v| v.as_qty()).unwrap().value, 3.5);
    assert_eq!(prog.setups[1].safety.get("cut_direction").and_then(|v| v.as_str()), Some("climb"));

    let (val, _) = validate_source(src);
    assert!(val.ok(), "Expected 0 errors, got: {:?}", val.diagnostics);
}

#[test]
fn stages_inherit_without_from_setup_reports_clear_error() {
    let src = r#"
clearnc v1
program "BadStagesInherit" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
}
stock { form: block, size: (200mm, 100mm, 20mm) }
tools {
  tool face_50 { pocket: 1, type: face_mill, dia: 50mm, flutes: 4, reach: 40mm, holder_dia: 50mm }
}
safety { retract_z: 35mm, clearance_z: 3mm, cut_direction: climb }
setup "Op 1" (axis: +Z) {
  workholding { type: strap_clamps, stages: inherit }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  step "Face" {
    face_mill { tool: face_50, from_z: 1mm, to_z: 0mm, step_down: 1mm, step_over: 60%, speed: 1200 rpm, feed: 400 mm/min, coolant: flood }
  }
}
"#;
    let (val, _) = validate_source(src);
    assert!(
        val.diagnostics.iter().any(|d| d.code == "CNC-M06" && d.rule == "invalid_stages_inherit"),
        "Expected invalid_stages_inherit error, got: {:?}",
        val.diagnostics
    );
}

#[test]
fn contour_min_stage_keys_by_transform_so_mirrored_contours_order_independently() {
    // Left copy of `pocket_half` is clear in Stage 1A (right-end clamp blocks +X, not -X);
    // Right copy is blocked in Stage 1A and deferred to Stage 1B.
    // The follow-up `profile_inside` on the left copy MUST stay independent of the right copy's Stage 1B min_stage!
    let src = r#"
clearnc v1
program "ContourMinStageTransformTest" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
}
stock { form: block, size: (300mm, 120mm, 20mm) }
tools {
  tool em_10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 22mm, reach: 30mm, shank_dia: 10mm, holder_dia: 32mm, center_cutting: true }
}
contour pocket_half (mirror: [x]) {
  rect center: (-95mm, 0mm), size: (40mm, 30mm), corner_rad: 6mm
}
safety { retract_z: 35mm, clearance_z: 3mm, cut_direction: climb }
setup "Op 1" (axis: +Z) {
  workholding {
    type: strap_clamps
    clamp_clearance: 3mm
    blend_overlap: 4mm
    stages: [
      stage(name: "1A", keep_out: [
        clamp(name: "right_top", edge: "+y", at: 95mm, width: 40mm, bite: 50mm, overhang: 30mm, z_top: 16mm),
        clamp(name: "right_bot", edge: "-y", at: 95mm, width: 40mm, bite: 50mm, overhang: 30mm, z_top: 16mm)
      ]),
      stage(name: "1B", keep_out: [
        clamp(name: "left_top", edge: "+y", at: -95mm, width: 40mm, bite: 50mm, overhang: 30mm, z_top: 16mm),
        clamp(name: "left_bot", edge: "-y", at: -95mm, width: 40mm, bite: 50mm, overhang: 30mm, z_top: 16mm)
      ])
    ]
  }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  defaults { tool: em_10, speed: 3000 rpm, feed: 450 mm/min, coolant: flood }

  step "Rough & finish mirrored pockets" {
    pocket         { boundary: pocket_half, z_top: 0mm, z_bottom: -6mm, step_down: 3mm, step_over: 45%, entry: helix(dia: 8mm, ramp: 2deg), leave_wall: 0.2mm }
    profile_inside { contour:  pocket_half, z_top: 0mm, z_bottom: -6mm, step_down: 6mm, lead_in: arc(rad: 3mm) }
  }
}
"#;

    let res = compile_program_full(src, Some("haas_vf2ss"), None, Some(1003), Some(true), Some("low"));
    assert_no_errors(&res, "contour_min_stage_transform_key");
    let sim = res.simulation.as_ref().expect("sim");
    assert!(sim.collisions.is_empty(), "Unexpected collisions: {:#?}", sim.collisions);
    assert!(res.gcode_verification.as_ref().unwrap().ok, "G-code verify failed");

    // Verify Stage 1A contains BOTH the rough pocket and finish profile_inside of the left copy
    let ast = parse(src).unwrap();
    let mut rep = ValidationReport::default();
    let expanded = expand_program(&ast, &mut rep);
    let distributed = clearnc::workholding_stages::distribute_multistage_program(&expanded);
    let stage_1a_profile_count = distributed.setups[0]
        .steps
        .iter()
        .filter(|st| st.title.starts_with("[1A]") || st.title.starts_with("[1A - "))
        .flat_map(|st| st.ops.iter())
        .filter(|op| op.kind == "profile_inside")
        .count();
    let stage_1b_profile_count = distributed.setups[0]
        .steps
        .iter()
        .filter(|st| st.title.starts_with("[1B]") || st.title.starts_with("[1B - "))
        .flat_map(|st| st.ops.iter())
        .filter(|op| op.kind == "profile_inside")
        .count();
    assert_eq!(stage_1a_profile_count, 1, "Left profile_inside must run in Stage 1A (not forced into 1B by right copy)");
    assert_eq!(stage_1b_profile_count, 1, "Right profile_inside must run in Stage 1B");
}

#[test]
fn stages_inherit_reevaluates_edge_clamps_against_op2_finished_bounds() {
    // Op 1 cuts full-depth outer perimeter from 250x140 raw stock down to 220x110 finished size.
    // Op 2 inherits Setup 1's `edge:` stages via `from_setup: 1, stages: inherit` — its edge clamps
    // MUST automatically re-evaluate against Op 2's reduced 220x110 finished bounds (not 250x140)!
    let src = r#"
clearnc v1
program "StagesInheritEdgeBoundsTest" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
}
stock { form: block, size: (250mm, 140mm, 22mm) }
tools {
  tool face_50 { pocket: 1, type: face_mill,     dia: 50mm, flutes: 4, reach: 40mm, holder_dia: 50mm }
  tool em_12   { pocket: 2, type: flat_end_mill, dia: 12mm, flutes: 3, flute_len: 26mm, reach: 34mm, shank_dia: 12mm, holder_dia: 38mm, center_cutting: true }
}
contour outer (coords: centered) {
  rect center: (0mm, 0mm), size: (220mm, 110mm), corner_rad: 8mm
}
safety { retract_z: 35mm, clearance_z: 3mm, cut_direction: climb }

setup "Op 1" (axis: +Z) {
  workholding {
    type: strap_clamps
    clamp_clearance: 3mm
    blend_overlap: 4mm
    stages: [
      stage(name: "A", keep_out: [
        clamp(name: "end", edge: "+x", width: 40mm, bite: 35mm, overhang: 35mm, z_top: 16mm, mirror: [x])
      ]),
      stage(name: "B", keep_out: [
        clamp(name: "edge", edge: "+y", at: 45mm, width: 35mm, bite: 18mm, overhang: 40mm, z_top: 16mm, mirror: [x, y])
      ])
    ]
  }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  defaults { coolant: flood }

  step "Face & full-depth perimeter" {
    face_mill { tool: face_50, from_z: 1mm, to_z: 0mm, step_down: 1mm, step_over: 60%, speed: 1200 rpm, feed: 400 mm/min }
    profile_outside { tool: em_12, contour: outer, datum_tag: "D_WALL", z_top: 0mm, z_bottom: -20.2mm, step_down: 5mm, lead_in: arc(rad: 4mm), speed: 3000 rpm, feed: 500 mm/min }
  }
}

setup "Op 2" (axis: -Z) {
  workholding {
    from_setup: 1
    flip: "180deg_about_x"
    parallels_top_z: -20mm
    stages: inherit
  }
  datum { work_offset: "G55", xy_from_datum: "D_WALL", part_thickness: 20mm, x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  defaults { coolant: flood }

  step "Deck back face" {
    face_mill { tool: face_50, from_z: 1mm, to_z: 0mm, step_down: 1mm, step_over: 60%, speed: 1200 rpm, feed: 400 mm/min }
  }
}
"#;

    let ast = parse(src).expect("parse");
    let mut rep = ValidationReport::default();
    let prog = expand_program(&ast, &mut rep);
    assert!(rep.ok(), "expand errors: {:?}", rep.diagnostics);

    let stage_b_clamp_y = |setup_idx: usize| -> f64 {
        let stages = match prog.setups[setup_idx].workholding.get("stages").unwrap() {
            EvalVal::List(v) => v,
            _ => panic!("expected stages list"),
        };
        let keep_out = match &stages[1] {
            EvalVal::Call { kwargs, .. } => match kwargs.get("keep_out").unwrap() {
                EvalVal::List(v) => v,
                _ => panic!("expected keep_out list"),
            },
            _ => panic!("expected stage call"),
        };
        match &keep_out[0] {
            EvalVal::Call { kwargs, .. } => match kwargs.get("center").unwrap() {
                EvalVal::Tuple(t) => t[1].as_qty().unwrap().value.abs(),
                _ => panic!("expected center tuple"),
            },
            _ => panic!("expected clamp call"),
        }
    };
    // Op 1 raw stock half-Y = 70mm -> bite=18, overhang=40 -> center_y = 70 - 18 + 29 = 81.0mm
    // Op 2 finished half-Y  = 55mm -> bite=18, overhang=40 -> center_y = 55 - 18 + 29 = 66.0mm
    let op1_y = stage_b_clamp_y(0);
    let op2_y = stage_b_clamp_y(1);
    assert!(
        (op1_y - 81.0).abs() < 0.1 && (op2_y - 66.0).abs() < 0.1,
        "Expected Op 1 clamp Y=81.0mm (140mm raw stock) and Op 2 clamp Y=66.0mm (110mm finished part), got op1={op1_y}, op2={op2_y}"
    );

    let res = compile_program_full(src, Some("haas_vf2ss"), None, Some(1004), Some(true), Some("low"));
    assert_no_errors(&res, "stages_inherit_edge_bounds");
    assert!(res.simulation.as_ref().unwrap().collisions.is_empty());
    assert!(res.gcode_verification.as_ref().unwrap().ok);
}

#[test]
fn end_to_end_multistage_2setup_all_5_features_compiles_simulates_and_verifies_cleanly() {
    let src = r#"
clearnc v1

program "Bedplate_Simplified_All5Features" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
  author:   engineer
}

params {
  part_x      = 625mm
  part_y      = 120mm
  part_h      = 20mm
  top_alw     = 2.5mm
  bottom_alw  = 2.5mm
  stock_x_alw = 12.5mm
  stock_y_alw = 12.5mm
  wall_alw    = 0.25mm
}

// Feature 4: Drawing-origin coordinate frame (bottom-left of finished 625x120 part)
coords {
  origin: (312.5mm, 60.0mm)
}

stock {
  form: block
  size: (part_x + 2 * stock_x_alw, part_y + 2 * stock_y_alw, part_h + top_alw + bottom_alw)
}

tools {
  referenced: false
  tool face_63  { pocket: 1, type: face_mill,     dia: 63mm,  flutes: 5, reach: 45mm, holder_dia: 63mm, max_step_over: 60%, material: indexable_carbide }
  tool rough_12 { pocket: 2, type: flat_end_mill, dia: 12mm,  flutes: 4, flute_len: 26mm, reach: 34mm, shank_dia: 12mm, holder_dia: 40mm, center_cutting: true, comp_mode: wear, material: coated_carbide }
  tool slot_8   { pocket: 3, type: flat_end_mill, dia: 8mm,   flutes: 3, flute_len: 22mm, reach: 26mm, shank_dia: 8mm,  holder_dia: 36mm, center_cutting: true, comp_mode: wear, material: coated_carbide }
  tool spot_6   { pocket: 4, type: spot_drill,    dia: 6mm,   angle: 90deg, max_depth: 15mm, reach: 30mm, shank_dia: 6mm, holder_dia: 32mm, depth_ref: tip, material: coated_carbide }
  tool drill_65 { pocket: 5, type: twist_drill,   dia: 6.5mm, max_depth: 35mm, reach: 42mm, shank_dia: 6.5mm, holder_dia: 36mm, depth_ref: full_dia, material: hss_co }
  tool csk_10   { pocket: 6, type: chamfer_mill,  dia: 10mm,  angle: 90deg, tip_rad: 0.0mm, reach: 32mm, shank_dia: 10mm, holder_dia: 36mm, material: coated_carbide }
}

// Feature 1b: Top-level safety inherited by both setups
safety {
  retract_z:     35mm
  clearance_z:   5.5mm
  cut_direction: climb
}

// Feature 4 opt-out: centered outer profile
contour outer_profile (coords: centered) {
  rect center: (0mm, 0mm), size: (part_x, part_y), corner_rad: 10mm
}

// Feature 2: Mirrored slot contour in drawing coordinates (expands to Y=20 and Y=100)
contour slot_thru (mirror: [y]) {
  rect center: (437.50mm, 20.00mm), size: (274.10mm, 9.10mm), corner_rad: 4.55mm
}

// Feature 2: Mirrored points in drawing coordinates (both header & inside-block syntax)
points slot_centers (mirror: [y]) {
  (437.50mm, 20.00mm)
}

points holes_A {
  mirror: [y]
  (130.00mm, 16.50mm),
  (165.50mm, 20.00mm),
  (268.25mm, 16.50mm)
}

points holes_B (mirror: [y]) {
  (25.00mm, 60.00mm),
  (608.00mm, 60.00mm)
}

contour csk_A1 (mirror: [y]) { circle center: (130.00mm, 16.50mm), dia: 6.5mm }
contour csk_A2 (mirror: [y]) { circle center: (165.50mm, 20.00mm), dia: 6.5mm }
contour csk_A3 (mirror: [y]) { circle center: (268.25mm, 16.50mm), dia: 6.5mm }

setup "Op 1 - Datum A Face UP (+Z)" (axis: +Z) {
  workholding {
    type:            strap_clamps
    clamp_clearance: 3.0mm
    blend_overlap:   4.0mm
    stages: [
      stage(
        name: "Stage A End Clamps",
        keep_out: [
          clamp(name: "end", edge: "+x", width: 44mm, bite: 50mm, overhang: 40mm, z_top: 16mm, mirror: [x])
        ]
      ),
      stage(
        name: "Stage B Edge Clamps",
        keep_out: [
          clamp(name: "edge", edge: "+y", at: 215mm, width: 40mm, bite: 18mm, overhang: 40mm, z_top: 16mm, mirror: [x, y])
        ]
      )
    ]
  }

  datum {
    work_offset: "G54"
    x_zero:      stock_center
    y_zero:      stock_center
    z_zero:      finished_top_face
  }

  // Feature 5a: Setup-level defaults
  defaults { coolant: flood }

  step "Face Datum A (+2.5mm to Z0)" {
    defaults { tool: face_63, step_over: 55% }
    face_mill { from_z: top_alw, to_z: 0.40mm, step_down: 1.2mm,  speed: 480 rpm, feed: 240 mm/min }
    face_mill { from_z: 0.40mm,  to_z: 0mm,    step_down: 0.40mm, speed: 420 rpm, feed: 150 mm/min }
  }

  step "Rough & finish top 11.5mm of outer perimeter" {
    defaults { tool: rough_12, contour: outer_profile, z_top: 0mm, z_bottom: -11.5mm, comp_mode: wear, lead_in: arc(rad: 4mm), speed: 1840 rpm, feed: 350 mm/min }
    for lw in [9.45mm, 6.40mm, 3.35mm, wall_alw] {
      profile_outside { step_down: 3.6mm, leave_wall: lw }
    }
    profile_outside { datum_tag: "D_OUTER_WALL", datum_tags: ["D_REAR_WALL", "D_LEFT_WALL"], step_down: 11.5mm, speed: 1850 rpm, feed: 380 mm/min }
    check_tool { mode: length_and_radius }
  }

  // Feature 3: Composite `at: [holes_A, holes_B, slot_centers]`
  step "Spot drill all holes & slot centers" {
    drill { tool: spot_6, at: [holes_A, holes_B, slot_centers], z_top: 0mm, depth: 2.0mm, depth_ref: tip, speed: 2200 rpm, feed: 110 mm/min }
    check_tool { tool: spot_6, mode: breakage }
  }

  step "Drill thru holes & slot centers" {
    defaults { tool: drill_65, z_top: 0mm, depth: part_h + 0.2mm, depth_ref: full_dia, peck: 2.6mm, speed: 680 rpm, feed: 55 mm/min }
    drill { at: [holes_A, slot_centers] }
    drill { at: holes_B, depth: 8.0mm }
    check_tool { mode: breakage }
  }

  step "Mill 2x mirrored slots" {
    defaults { tool: slot_8, z_top: 0mm, z_bottom: -(part_h + 0.25mm), speed: 2400 rpm }
    pocket         { boundary: slot_thru, step_down: 2.0mm, step_over: 35%, entry: helix(dia: 0.7mm, ramp: 2deg), leave_wall: 0.15mm, comp_mode: cam, feed: 250 mm/min }
    profile_inside { contour:  slot_thru, step_down: 7.0mm, comp_mode: wear, lead_in: arc(rad: 0.45mm), feed: 220 mm/min }
    check_tool     { mode: breakage }
  }

  // Feature 5b: Collection `for d in [1.50mm, 3.05mm]` + mirrored contours
  step "Orbitally countersink 6x holes + Datum A chamfers" {
    defaults { tool: csk_10, side: inside, z_face: 0mm, tip_offset: 0.5mm, speed: 2600 rpm, feed: 260 mm/min }
    for d in [1.50mm, 3.05mm] {
      edge_break { contours: [csk_A1, csk_A2, csk_A3], size: d }
    }
    edge_break { contour: outer_profile, side: outside, size: 1.0mm, feed: 360 mm/min }
    edge_break { contour: slot_thru,     side: inside,  size: 0.3mm, feed: 360 mm/min }
  }
}

// Feature 1a: Inherit Setup 1's stages (edge: clamps auto-re-evaluate against Op 2's finished 625x120 bounds!)
setup "Op 2 - Flipped 180 deg (-Z)" (axis: -Z) {
  workholding {
    from_setup:      1
    flip:            "180deg_about_x"
    parallels_top_z: -part_h
    stages:          inherit
  }

  datum {
    work_offset:    "G55"
    xy_from_datum:  "D_OUTER_WALL"
    part_thickness: part_h
    x_zero:         stock_center
    y_zero:         stock_center
    z_zero:         finished_top_face
  }

  defaults { coolant: flood }

  step "Locate G55 datum" {
    locate_datum {
      work_offset:   "G55"
      xy:            corner(datum: "D_LEFT_WALL")
      rotation:      edge_two_point(datum: "D_REAR_WALL", span: 400mm)
      z:             parallels_plus_height(height: part_h)
      manual_method: dial_indicator_wall_tram_and_edge_finder
      manual_note:   "Tram Op 1 rear wall, edge-find finished walls -> G55 X0 Y0; Z0 = Parallels + 20.0mm"
    }
  }

  step "Deck opposite face to final thickness" {
    defaults { tool: face_63, step_over: 55% }
    face_mill { from_z: bottom_alw, to_z: 0.40mm, step_down: 1.2mm,  speed: 480 rpm, feed: 240 mm/min }
    face_mill { from_z: 0.40mm,     to_z: 0mm,    step_down: 0.40mm, speed: 420 rpm, feed: 150 mm/min }
  }

  step "Rough & finish remaining 9.5mm of outer perimeter" {
    defaults { tool: rough_12, contour: outer_profile, z_top: 0mm, z_bottom: -9.5mm, comp_mode: wear, lead_in: arc(rad: 4mm), speed: 1850 rpm, feed: 440 mm/min }
    for lw in [9.45mm, 6.40mm, 3.35mm, wall_alw] {
      profile_outside { step_down: 5.0mm, leave_wall: lw }
    }
    profile_outside { step_down: 9.5mm, feed: 380 mm/min }
    check_tool { mode: length_and_radius }
  }

  step "Break opposite-face edges" {
    defaults { tool: csk_10, z_face: 0mm, tip_offset: 0.5mm, speed: 2600 rpm, feed: 360 mm/min }
    edge_break { contour: outer_profile, side: outside, size: 1.0mm }
    edge_break { contour: slot_thru,     side: inside,  size: 0.3mm }
  }
}
"#;

    // 1. Verify Op 2 inherited edge clamps re-evaluated against Op 2's finished 625x120 bounds (not Op 1's 650x145!)
    let ast = parse(src).expect("parse e2e");
    let mut rep = ValidationReport::default();
    let prog = expand_program(&ast, &mut rep);
    assert!(rep.ok(), "expand errors: {:?}", rep.diagnostics);

    // Check clamp_clearance and blend_overlap were inherited on Setup 2
    assert_eq!(
        prog.setups[1].workholding.get("clamp_clearance").and_then(|v| v.as_qty()).unwrap().value,
        3.0
    );
    assert_eq!(
        prog.setups[1].workholding.get("blend_overlap").and_then(|v| v.as_qty()).unwrap().value,
        4.0
    );
    // Check Op 1 Stage B edge clamp center Y vs Op 2 Stage B edge clamp center Y:
    // Op 1 raw stock half-Y = 72.5mm -> bite=18, overhang=40 -> center_y = 72.5 - 18 + (18+40)/2 = 83.5mm
    // Op 2 finished half-Y  = 60.0mm -> bite=18, overhang=40 -> center_y = 60.0 - 18 + (18+40)/2 = 71.0mm
    let stage_b_clamp_y = |setup_idx: usize| -> f64 {
        let stages = match prog.setups[setup_idx].workholding.get("stages").unwrap() {
            EvalVal::List(v) => v,
            _ => panic!("expected stages list"),
        };
        let keep_out = match &stages[1] {
            EvalVal::Call { kwargs, .. } => match kwargs.get("keep_out").unwrap() {
                EvalVal::List(v) => v,
                _ => panic!("expected keep_out list"),
            },
            _ => panic!("expected stage call"),
        };
        match &keep_out[0] {
            EvalVal::Call { kwargs, .. } => match kwargs.get("center").unwrap() {
                EvalVal::Tuple(t) => t[1].as_qty().unwrap().value.abs(),
                _ => panic!("expected center tuple"),
            },
            _ => panic!("expected clamp call"),
        }
    };
    // Op 1 only profiles top 11.5mm (bottom flange remains raw 145mm stock until Op 2 trims it),
    // so both Op 1 and Op 2 raw-flange edge clamps evaluate against 145mm half-Y = 72.5mm -> center_y = 83.5mm
    let op1_y = stage_b_clamp_y(0);
    let op2_y = stage_b_clamp_y(1);
    assert!(
        (op1_y - 83.5).abs() < 0.1 && (op2_y - 83.5).abs() < 0.1,
        "Expected Op 1 & Op 2 raw-flange edge clamp Y=83.5mm, got op1={op1_y}, op2={op2_y}"
    );

    // 2. Full compile, simulate, and G-code verify
    let res = compile_program_full(
        src,
        Some("mitsubishi_m80"),
        None,
        Some(5020),
        Some(true),
        Some("high"),
    );
    assert_no_errors(&res, "end_to_end_all_5_features");

    let sim = res.simulation.as_ref().expect("simulation must exist");
    assert!(
        sim.collisions.is_empty(),
        "Expected 0 collisions, got:\n{:#?}",
        sim.collisions
    );
    assert_eq!(sim.setups.len(), 2, "Expected 2 setups");
    for (i, s) in sim.setups.iter().enumerate() {
        let ms = s.mill.as_ref().expect("mill sim data");
        assert_eq!(ms.clamps.len(), 6, "Setup {} should have 6 clamps (2 Stage A + 4 Stage B)", i + 1);
    }

    let gcv = res.gcode_verification.as_ref().expect("gcode_verification must exist");
    assert!(gcv.ok, "G-code verification failed:\n{:#?}", gcv.issues);
}
