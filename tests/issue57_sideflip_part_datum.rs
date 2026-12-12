//! Regression tests for GitHub Issue #57:
//! `part_left` / `part_right` / `part_front` / `part_rear` must project prior setups'
//! machined 3D planes (both `face_mill` finished Z surfaces and `profile_outside` X/Y walls)
//! through exact `Mat3i` rotations across 90-degree side flips (`stand_back_up`, `stand_left_up`,
//! `stand_right_up`, `stand_front_up`, etc.), and MUST reject unmachined `part_*` edges with a
//! hard `CNC-M15` validation error instead of silently falling back to `raw_stock_bounds`.

use clearnc::datum_frame::{resolve_mill3_xy_datum, unresolved_part_datum_edges};
use clearnc::diagnostics::{Severity, ValidationReport};
use clearnc::expander::expand_program;
use clearnc::parser::parse;
use clearnc::{compile_program_full, CompiledGcode};

fn nc_for<'a>(gcode: &'a CompiledGcode, key: &str) -> &'a str {
    match gcode {
        CompiledGcode::Setups(map) => map
            .get(key)
            .map(String::as_str)
            .unwrap_or_else(|| panic!("missing G-code key '{key}'; keys: {:?}", map.keys().collect::<Vec<_>>())),
        CompiledGcode::Single(s) => s.as_str(),
    }
}

#[test]
fn issue57_l_bracket_90deg_sideflips_reflect_exact_2mm_datum_shift() {
    // Stock: 120(X) x 100(Y) x 80(Z) -> canonical [-60, +60] x [-50, +50] x [-40, +40].
    // Op 1 (+Z): face Datum A by -2.0mm -> canonical +Z = +38.0 (raw +40.0).
    // Op 2 (+Y, stand_back_up): touches Datum A as `y_zero: part_front` (-38.0 -> shift_y = +38.0),
    //   then faces Datum B by -2.0mm -> canonical +Y = +48.0 (raw +50.0).
    // Op 3 (-X, stand_left_up): touches Datum A (`x_zero: part_right` = +38.0 -> shift_x = -38.0)
    //   and Datum B (`y_zero: part_rear` = +48.0 -> shift_y = -48.0).
    // Op 4 (+X, stand_right_up): touches Datum A (`x_zero: part_left` = -38.0 -> shift_x = +38.0)
    //   and Datum B (`y_zero: part_rear` = +48.0 -> shift_y = -48.0).
    let src = r#"
clearnc v1
program "Issue57_LBracket_SideFlips" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
  author: engineer
}
stock { form: block, size: (120mm, 100mm, 80mm) }
tools {
  tool fm50 { pocket: 1, type: face_mill, dia: 50mm, flutes: 5, flute_len: 10mm, reach: 40mm }
  tool em12 { pocket: 2, type: flat_end_mill, dia: 12mm, flutes: 3, flute_len: 30mm, reach: 45mm, center_cutting: true }
  tool dr8  { pocket: 3, type: twist_drill, dia: 8mm, max_depth: 50mm, reach: 65mm }
}

contour left_l_cavity  { rect center: (-10mm, -15mm), size: (36mm, 40mm) }
contour right_l_cavity { rect center: (10mm,  -15mm), size: (36mm, 40mm) }

setup "Op 1 - Datum A (+Z)" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -50mm }
  datum {
    work_offset: "G54"
    x_zero: stock_center
    y_zero: stock_center
    z_zero: finished_top_face
  }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }

  step "Face Datum A (-2.0mm)" {
    face_mill {
      tool: fm50, from_z: 2.0mm, to_z: 0mm, step_down: 1.0mm, step_over: 65%,
      speed: 3200 rpm, feed: 1100 mm/min, coolant: flood
    }
  }
  step "Datum A Mounting Holes" {
    drill {
      tool: dr8, at: [(-30mm, 0mm), (30mm, 0mm)], z_top: 0mm, depth: 12mm, peck: 4mm,
      speed: 3500 rpm, feed: 350 mm/min, coolant: flood
    }
  }
}

setup "Op 2 - Datum B (+Y)" (axis: +Y) {
  workholding { type: vise, from_setup: 1, flip: "stand_back_up", jaw_top_z: -70mm }
  datum {
    work_offset: "G55"
    x_zero: stock_center
    y_zero: part_front
    z_zero: finished_top_face
  }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }

  step "Face Datum B (-2.0mm)" {
    face_mill {
      tool: fm50, from_z: 2.0mm, to_z: 0mm, step_down: 1.0mm, step_over: 65%,
      speed: 3200 rpm, feed: 1100 mm/min, coolant: flood
    }
  }
  step "Datum B Reference Hole" {
    drill {
      tool: dr8, at: (0mm, 0mm), z_top: 0mm, depth: 10mm, peck: 4mm,
      speed: 3500 rpm, feed: 350 mm/min, coolant: flood
    }
  }
}

setup "Op 3 - Left Side (-X)" (axis: -X) {
  workholding { type: vise, from_setup: 1, flip: "stand_left_up", jaw_top_z: -90mm }
  datum {
    work_offset: "G56"
    x_zero: part_right
    y_zero: part_rear
    z_zero: finished_top_face
  }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }

  step "Left L-Cavity" {
    pocket {
      tool: em12, boundary: left_l_cavity, z_top: 0mm, z_bottom: -15mm,
      step_down: 5mm, step_over: 45%, entry: helix(dia: 8mm, ramp: 2deg),
      speed: 5500 rpm, feed: 900 mm/min, coolant: flood
    }
  }
  step "Left Ref Hole" {
    drill {
      tool: dr8, at: (0mm, 0mm), z_top: 0mm, depth: 10mm, peck: 4mm,
      speed: 3500 rpm, feed: 350 mm/min, coolant: flood
    }
  }
}

setup "Op 4 - Right Side (+X)" (axis: +X) {
  workholding { type: vise, from_setup: 1, flip: "stand_right_up", jaw_top_z: -90mm }
  datum {
    work_offset: "G57"
    x_zero: part_left
    y_zero: part_rear
    z_zero: finished_top_face
  }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }

  step "Right L-Cavity" {
    pocket {
      tool: em12, boundary: right_l_cavity, z_top: 0mm, z_bottom: -15mm,
      step_down: 5mm, step_over: 45%, entry: helix(dia: 8mm, ramp: 2deg),
      speed: 5500 rpm, feed: 900 mm/min, coolant: flood
    }
  }
  step "Right Ref Hole" {
    drill {
      tool: dr8, at: (0mm, 0mm), z_top: 0mm, depth: 10mm, peck: 4mm,
      speed: 3500 rpm, feed: 350 mm/min, coolant: flood
    }
  }
}
"#;

    // 1. Direct datum_frame verification on expanded setups
    let ast = parse(src).expect("parse failed");
    let mut rep = ValidationReport::default();
    let prog = expand_program(&ast, &mut rep);

    // Op 2 (+Y, stand_back_up): Datum A (+Z faced -2mm) -> part_front = -38.0 (raw -40.0)
    let f2 = resolve_mill3_xy_datum(&prog, &prog.setups[1]);
    assert!(unresolved_part_datum_edges(&prog, &prog.setups[1]).is_empty());
    assert!((f2.raw_stock_bounds[2] - (-40.0)).abs() < 1e-6);
    assert!((f2.resolved_part_edges.y_min.unwrap() - (-38.0)).abs() < 1e-6);
    assert!((f2.shift_x - 0.0).abs() < 1e-6);
    assert!((f2.shift_y - 38.0).abs() < 1e-6);

    // Op 3 (-X, stand_left_up): Datum A -> part_right = +38.0 (raw +40.0), Datum B -> part_rear = +48.0 (raw +50.0)
    let f3 = resolve_mill3_xy_datum(&prog, &prog.setups[2]);
    assert!(unresolved_part_datum_edges(&prog, &prog.setups[2]).is_empty());
    assert!((f3.raw_stock_bounds[1] - 40.0).abs() < 1e-6);
    assert!((f3.raw_stock_bounds[3] - 50.0).abs() < 1e-6);
    assert!((f3.resolved_part_edges.x_max.unwrap() - 38.0).abs() < 1e-6);
    assert!((f3.resolved_part_edges.y_max.unwrap() - 48.0).abs() < 1e-6);
    assert!(
        (f3.shift_x - (-38.0)).abs() < 1e-6 && (f3.shift_y - (-48.0)).abs() < 1e-6,
        "Op 3 must shift by exact (-38.0, -48.0) reflecting 2.0mm Datum A & B facing, got ({}, {})",
        f3.shift_x,
        f3.shift_y
    );

    // Op 4 (+X, stand_right_up): Datum A -> part_left = -38.0 (raw -40.0), Datum B -> part_rear = +48.0 (raw +50.0)
    let f4 = resolve_mill3_xy_datum(&prog, &prog.setups[3]);
    assert!(unresolved_part_datum_edges(&prog, &prog.setups[3]).is_empty());
    assert!((f4.raw_stock_bounds[0] - (-40.0)).abs() < 1e-6);
    assert!((f4.raw_stock_bounds[3] - 50.0).abs() < 1e-6);
    assert!((f4.resolved_part_edges.x_min.unwrap() - (-38.0)).abs() < 1e-6);
    assert!((f4.resolved_part_edges.y_max.unwrap() - 48.0).abs() < 1e-6);
    assert!(
        (f4.shift_x - 38.0).abs() < 1e-6 && (f4.shift_y - (-48.0)).abs() < 1e-6,
        "Op 4 must shift by exact (+38.0, -48.0) reflecting 2.0mm Datum A & B facing, got ({}, {})",
        f4.shift_x,
        f4.shift_y
    );

    // 2. Full compile, simulate, and G-code verification
    let res = compile_program_full(
        src,
        Some("mitsubishi_m80"),
        None,
        Some(5700),
        Some(true),
        Some("standard"),
    );

    let errors: Vec<_> = res
        .validation
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Error)
        .map(|d| format!("{} [{}]: {}", d.code, d.rule, d.message))
        .collect();
    assert!(
        errors.is_empty(),
        "Expected 0 validation errors, got:\n{}",
        errors.join("\n")
    );
    assert!(res.ok, "CompileResult.ok must be true");

    // 3. Verify emitted G-code coordinates reflect the EXACT 2.0mm shift (NOT raw stock bounds!)
    let gcode = res.gcode.as_ref().expect("compiled gcode");
    let nc2 = nc_for(gcode, "setup_2");
    assert!(
        nc2.contains("G55") && nc2.contains("X0. Y38."),
        "Op 2 ref hole at internal (0,0) must sit at X0. Y38. (not Y40.) in G55:\n{nc2}"
    );
    assert!(
        !nc2.contains("X0. Y40."),
        "Op 2 must NOT fall back to raw stock Y40.:\n{nc2}"
    );

    let nc3 = nc_for(gcode, "setup_3");
    assert!(
        nc3.contains("G56") && nc3.contains("X-38. Y-48."),
        "Op 3 ref hole at internal (0,0) must sit at X-38. Y-48. (not X-40. Y-50.) in G56:\n{nc3}"
    );
    assert!(
        !nc3.contains("X-40. Y-50."),
        "Op 3 must NOT silently fall back to raw stock X-40. Y-50.:\n{nc3}"
    );

    let nc4 = nc_for(gcode, "setup_4");
    assert!(
        nc4.contains("G57") && nc4.contains("X38. Y-48."),
        "Op 4 ref hole at internal (0,0) must sit at X38. Y-48. (not X40. Y-50.) in G57:\n{nc4}"
    );
    assert!(
        !nc4.contains("X40. Y-50."),
        "Op 4 must NOT silently fall back to raw stock X40. Y-50.:\n{nc4}"
    );

    // 4. Verify 0 simulation collisions across all 4 setups
    let sim = res.simulation.as_ref().expect("simulation");
    assert_eq!(sim.setups.len(), 4);
    assert!(
        sim.collisions.is_empty(),
        "Expected 0 collisions across 4-setup L-bracket, got:\n{:#?}",
        sim.collisions
    );

    // 5. Verify G-code verification & Plan vs G-Code Compare
    let gcv = res.gcode_verification.as_ref().expect("gcode_verification");
    assert!(gcv.ok, "G-code verification failed:\n{:#?}", gcv.issues);
    assert!(
        gcv.gouges.is_empty(),
        "Expected 0 gouges, got:\n{:#?}",
        gcv.gouges
    );
    let cmp = gcv.compare.as_ref().expect("compare summary");
    assert!(cmp.matched, "Plan vs G-Code Compare must match:\n{cmp:#?}");
    assert!(cmp.max_deviation_mm <= 0.001);
}

#[test]
fn issue57_unmachined_part_datum_edge_emits_hard_validation_error() {
    // Op 1 (+Z) faces Datum A (-2mm), so `part_right` IS resolved in Op 2 (-X, stand_left_up).
    // However, NO setup faced Datum B (+Y) or profiled outer walls, so `y_zero: part_rear`
    // MUST emit a hard CNC-M15 `unresolved_part_datum_edge` error instead of silently falling back!
    let src = r#"
clearnc v1
program "Issue57_Unmachined_PartRear" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
  author: engineer
}
stock { form: block, size: (120mm, 100mm, 80mm) }
tools {
  tool fm50 { pocket: 1, type: face_mill, dia: 50mm, flutes: 5, flute_len: 10mm, reach: 40mm }
  tool dr8  { pocket: 2, type: twist_drill, dia: 8mm, max_depth: 50mm, reach: 65mm }
}

setup "Op 1 - Face Datum A Only" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -50mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Face +Z" {
    face_mill { tool: fm50, from_z: 2.0mm, to_z: 0mm, step_down: 1.0mm, step_over: 65%, speed: 3200 rpm, feed: 1100 mm/min, coolant: flood }
  }
}

setup "Op 2 - Left Side Missing Datum B" (axis: -X) {
  workholding { type: vise, from_setup: 1, flip: "stand_left_up", jaw_top_z: -90mm }
  datum {
    work_offset: "G55"
    x_zero: part_right
    y_zero: part_rear
    z_zero: stock_top
  }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Hole" {
    drill { tool: dr8, at: (0mm, 0mm), z_top: 0mm, depth: 10mm, peck: 4mm, speed: 3500 rpm, feed: 350 mm/min, coolant: flood }
  }
}
"#;

    let res = compile_program_full(src, Some("mitsubishi_m80"), None, None, Some(false), None);
    assert!(
        !res.ok,
        "Program with unmachined `y_zero: part_rear` must FAIL compilation, not silently fall back"
    );

    let unres_errors: Vec<_> = res
        .validation
        .diagnostics
        .iter()
        .filter(|d| {
            d.severity == Severity::Error
                && d.code == "CNC-M15"
                && d.rule == "unresolved_part_datum_edge"
        })
        .collect();
    assert_eq!(
        unres_errors.len(),
        1,
        "Expected exactly 1 unresolved_part_datum_edge error (for y_zero: part_rear only; x_zero: part_right IS resolved), got:\n{:#?}",
        res.validation.diagnostics
    );
    assert!(
        unres_errors[0].message.contains("y_zero: part_rear")
            && unres_errors[0].message.contains("+Y (REAR)"),
        "Error message should identify y_zero: part_rear and canonical +Y (REAR), got: {}",
        unres_errors[0].message
    );
}

#[test]
fn issue57_op1_unmachined_part_left_and_partial_face_mill_rejected() {
    // Case A: Op 1 requests `x_zero: part_left` with no prior setup -> hard CNC-M15 error.
    let src_op1 = r#"
clearnc v1
program "Issue57_Op1_PartLeft_Invalid" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
  author: engineer
}
stock { form: block, size: (100mm, 80mm, 30mm) }
tools {
  tool dr8 { pocket: 1, type: twist_drill, dia: 8mm, max_depth: 40mm, reach: 55mm }
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -20mm }
  datum { work_offset: "G54", x_zero: part_left, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Hole" {
    drill { tool: dr8, at: (0mm, 0mm), z_top: 0mm, depth: 10mm, peck: 4mm, speed: 3500 rpm, feed: 350 mm/min, coolant: flood }
  }
}
"#;
    let res1 = compile_program_full(src_op1, Some("fanuc_mill"), None, None, Some(false), None);
    assert!(!res1.ok, "Op 1 with unmachined x_zero: part_left must fail validation");
    assert!(
        res1.validation.diagnostics.iter().any(|d| {
            d.severity == Severity::Error
                && d.code == "CNC-M15"
                && d.rule == "unresolved_part_datum_edge"
                && d.message.contains("x_zero: part_left")
        }),
        "Expected CNC-M15 unresolved_part_datum_edge for Op 1 x_zero: part_left, got:\n{:#?}",
        res1.validation.diagnostics
    );

    // Case B: Op 1 faces ONLY a small local pad (partial/selective boundary), NOT full stock.
    // Op 2 (-X, stand_left_up) requesting `x_zero: part_right` must be rejected!
    let src_partial = r#"
clearnc v1
program "Issue57_PartialFaceMill_Rejected" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
  author: engineer
}
stock { form: block, size: (120mm, 100mm, 80mm) }
tools {
  tool fm50 { pocket: 1, type: face_mill, dia: 50mm, flutes: 5, flute_len: 10mm, reach: 40mm }
  tool dr8  { pocket: 2, type: twist_drill, dia: 8mm, max_depth: 50mm, reach: 65mm }
}
contour local_pad { rect center: (0mm, 0mm), size: (30mm, 30mm) }
setup "Op 1 - Partial Pad" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -50mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Face Local Pad Only" {
    face_mill { tool: fm50, boundary: local_pad, from_z: 2.0mm, to_z: 0mm, step_down: 1.0mm, step_over: 65%, speed: 3200 rpm, feed: 1100 mm/min, coolant: flood }
  }
}
setup "Op 2 - Left Side" (axis: -X) {
  workholding { type: vise, from_setup: 1, flip: "stand_left_up", jaw_top_z: -90mm }
  datum { work_offset: "G55", x_zero: part_right, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Hole" {
    drill { tool: dr8, at: (0mm, 0mm), z_top: 0mm, depth: 10mm, peck: 4mm, speed: 3500 rpm, feed: 350 mm/min, coolant: flood }
  }
}
"#;
    let res2 = compile_program_full(src_partial, Some("fanuc_mill"), None, None, Some(false), None);
    assert!(
        !res2.ok,
        "Partial/selective face_mill pad must NOT satisfy full-wall part_right datum"
    );
    assert!(
        res2.validation.diagnostics.iter().any(|d| {
            d.severity == Severity::Error
                && d.code == "CNC-M15"
                && d.rule == "unresolved_part_datum_edge"
                && d.message.contains("x_zero: part_right")
        }),
        "Expected CNC-M15 unresolved_part_datum_edge for partial face_mill, got:\n{:#?}",
        res2.validation.diagnostics
    );
}

#[test]
fn issue57_prior_profile_outside_projects_across_90deg_sideflip() {
    // Op 1 (+Z) faces +Z by -2.0mm AND cuts profile_outside 100x80mm on 120x100x60mm stock.
    // Op 2 (+Y, stand_back_up) requests `x_zero: part_left` (from Op 1 profile_outside -> -50.0, raw -60.0)
    // AND `y_zero: part_front` (from Op 1 face_mill -> -28.0, raw -30.0)!
    let src = r#"
clearnc v1
program "Issue57_ProfileOutside_Plus_FaceMill_SideFlip" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
  author: engineer
}
stock { form: block, size: (120mm, 100mm, 60mm) }
tools {
  tool fm50 { pocket: 1, type: face_mill, dia: 50mm, flutes: 5, flute_len: 10mm, reach: 40mm }
  tool em12 { pocket: 2, type: flat_end_mill, dia: 12mm, flutes: 3, flute_len: 30mm, reach: 45mm, center_cutting: true }
  tool dr8  { pocket: 3, type: twist_drill, dia: 8mm, max_depth: 50mm, reach: 65mm }
}
contour outer_rect { rect center: (0mm, 0mm), size: (100mm, 80mm) }

setup "Op 1 - Face + Outer Profile" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -40mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Face +Z" {
    face_mill { tool: fm50, from_z: 2.0mm, to_z: 0mm, step_down: 1.0mm, step_over: 65%, speed: 3200 rpm, feed: 1100 mm/min, coolant: flood }
  }
  step "Profile Outside" {
    profile_outside { tool: em12, contour: outer_rect, z_top: 0mm, z_bottom: -20mm, step_down: 5mm, speed: 5500 rpm, feed: 900 mm/min, coolant: flood }
  }
}

setup "Op 2 - Rear (+Y) Side Flip" (axis: +Y) {
  workholding { type: vise, from_setup: 1, flip: "stand_back_up", jaw_top_z: -75mm }
  datum { work_offset: "G55", x_zero: part_left, y_zero: part_front, z_zero: stock_top }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Ref Hole" {
    drill { tool: dr8, at: (0mm, 0mm), z_top: 0mm, depth: 10mm, peck: 4mm, speed: 3500 rpm, feed: 350 mm/min, coolant: flood }
  }
}
"#;

    let res = compile_program_full(
        src,
        Some("mitsubishi_m80"),
        None,
        Some(5701),
        Some(true),
        Some("standard"),
    );
    assert!(
        res.ok,
        "Expected compilation to succeed:\n{}",
        res.validation.format_human()
    );

    let gcode = res.gcode.as_ref().expect("gcode");
    let nc2 = nc_for(gcode, "setup_2");
    // Op 2 internal (0, 0) shifted by (+50.0 from profile_outside left, +28.0 from face_mill +Z) -> X50. Y28.!
    assert!(
        nc2.contains("G55") && nc2.contains("X50. Y28."),
        "Op 2 ref hole must sit at X50. Y28. (profile_outside -50 + face_mill -28):\n{nc2}"
    );
    let sim = res.simulation.as_ref().expect("simulation");
    assert!(
        sim.collisions.is_empty(),
        "Expected 0 collisions, got:\n{:#?}",
        sim.collisions
    );
}
