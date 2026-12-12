//! Regression tests for GitHub Issue #61:
//! `CanonicalMachinedPlanes::apply_prior_setup` must NOT double-subtract `face_mill` allowance
//! when a prior setup already profiled the same canonical side via `profile_outside`.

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
            .unwrap_or_else(|| {
                panic!(
                    "missing G-code key '{key}'; keys: {:?}",
                    map.keys().collect::<Vec<_>>()
                )
            }),
        CompiledGcode::Single(s) => s.as_str(),
    }
}

/// Parse all cutting-feed (G01/G02/G03) X/Y endpoint coordinates emitted in a G-code program
/// while Z is below `z_cut_threshold` (tracking modal G00/G01/G02/G03 and modal X/Y/Z).
fn cutting_xy_extents(nc: &str, z_cut_threshold: f64) -> (f64, f64, f64, f64) {
    let mut motion_mode = 0u8;
    let mut cur_x: Option<f64> = None;
    let mut cur_y: Option<f64> = None;
    let mut cur_z: f64 = 100.0;
    let mut min_x = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_y = f64::NEG_INFINITY;

    for raw_line in nc.lines() {
        let line = raw_line.split('(').next().unwrap_or("").trim();
        if line.is_empty() || line.starts_with('%') || line.starts_with('O') {
            continue;
        }
        let mut saw_xy = false;
        let mut is_non_motion = false;
        for tok in line.split_whitespace() {
            if tok.starts_with("G28") || tok.starts_with("G53") || tok.starts_with("G43") {
                is_non_motion = true;
                break;
            }
            match tok {
                "G0" | "G00" => motion_mode = 0,
                "G1" | "G01" => motion_mode = 1,
                "G2" | "G02" => motion_mode = 2,
                "G3" | "G03" => motion_mode = 3,
                _ => {}
            }
            if let Some(rest) = tok.strip_prefix('X') {
                if let Ok(v) = rest.parse::<f64>() {
                    cur_x = Some(v);
                    saw_xy = true;
                }
            } else if let Some(rest) = tok.strip_prefix('Y') {
                if let Ok(v) = rest.parse::<f64>() {
                    cur_y = Some(v);
                    saw_xy = true;
                }
            } else if let Some(rest) = tok.strip_prefix('Z') {
                if let Ok(v) = rest.parse::<f64>() {
                    cur_z = v;
                }
            }
        }
        if !is_non_motion && saw_xy && motion_mode >= 1 && cur_z < z_cut_threshold {
            if let (Some(x), Some(y)) = (cur_x, cur_y) {
                min_x = min_x.min(x);
                max_x = max_x.max(x);
                min_y = min_y.min(y);
                max_y = max_y.max(y);
            }
        }
    }
    (min_x, max_x, min_y, max_y)
}

#[test]
fn issue61_mocha03_l_bracket_profile_then_face_no_double_subtract() {
    // Exact MOCHA-03 4-setup L-bracket scenario:
    // - Stock: 120(X) x 114(Y) x 80(Z) -> raw canonical X[-60,+60], Y[-57,+57], Z[-40,+40].
    // - Op 1 (+Z): faces Datum A (-2.0mm -> canonical +Z = +38.0) AND runs `profile_outside`
    //   cutting a 43mm deep band on outer perimeter including +Y Face B at y_max = +55.0
    //   (2.0mm inside raw +57.0, while max_face_milled[1] == false).
    // - Op 2 (+Y, stand_back_up): runs `face_mill { from_z: 2.0mm, to_z: 0mm }` relative to
    //   raw stock (+57.0) to finish the rest of Face B at +55.0.
    //   BUG (v0.24.4) subtracted 2.0mm from cur_max[1]=+55.0 -> +53.0!
    //   FIX must keep canonical +Y at EXACT +55.000mm!
    // - Op 3 (-X, stand_left_up, G56, x_zero: part_right, y_zero: part_rear):
    //   `left_cavity` has nominal 15.0mm walls from Datum A (x_max = +23.0 -> X_max = -15.000mm)
    //   and Datum B (y_max = +40.0 -> Y_max = -15.000mm, NOT -13.000mm!).
    // - Op 4 (+X, stand_right_up, G57, x_zero: part_left, y_zero: part_rear):
    //   `right_cavity` has nominal 15.0mm walls from Datum A (x_min = -23.0 -> X_min = +15.000mm)
    //   and Datum B (y_max = +40.0 -> Y_max = -15.000mm, NOT -13.000mm!).
    let src = r#"
clearnc v1
program "Issue61_MOCHA03_LBracket" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
  author: engineer
}
stock { form: block, size: (120mm, 114mm, 80mm) }
tools {
  tool fm50 { pocket: 1, type: face_mill, dia: 50mm, flutes: 5, flute_len: 10mm, reach: 40mm }
  tool em12 { pocket: 2, type: flat_end_mill, dia: 12mm, flutes: 3, flute_len: 48mm, reach: 55mm, center_cutting: true }
}

contour base_a_outer { rect center: (0mm, 0mm), size: (116mm, 110mm) }
contour left_cavity  { rect center: (3mm, 20mm), size: (40mm, 40mm) }
contour right_cavity { rect center: (-3mm, 20mm), size: (40mm, 40mm) }

setup "Op 1 - Datum A + Outer Band (+Z)" (axis: +Z) {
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
  step "Profile Base A Outer Band (y_max = +55mm)" {
    profile_outside {
      tool: em12, contour: base_a_outer, z_top: 0mm, z_bottom: -43mm,
      step_down: 11mm, speed: 5500 rpm, feed: 900 mm/min, coolant: flood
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

  step "Face Datum B (-2.0mm relative to raw +57mm)" {
    face_mill {
      tool: fm50, from_z: 2.0mm, to_z: 0mm, step_down: 1.0mm, step_over: 65%,
      speed: 3200 rpm, feed: 1100 mm/min, coolant: flood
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

  step "Left Cavity (15mm nominal walls from Datum A & Datum B)" {
    pocket {
      tool: em12, boundary: left_cavity, z_top: 0mm, z_bottom: -15mm,
      step_down: 5mm, step_over: 45%, entry: helix(dia: 8mm, ramp: 2deg),
      speed: 5500 rpm, feed: 900 mm/min, coolant: flood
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

  step "Right Cavity (15mm nominal walls from Datum A & Datum B)" {
    pocket {
      tool: em12, boundary: right_cavity, z_top: 0mm, z_bottom: -15mm,
      step_down: 5mm, step_over: 45%, entry: helix(dia: 8mm, ramp: 2deg),
      speed: 5500 rpm, feed: 900 mm/min, coolant: flood
    }
  }
}
"#;

    // 1. Direct datum_frame verification
    let ast = parse(src).expect("parse failed");
    let mut rep = ValidationReport::default();
    let prog = expand_program(&ast, &mut rep);

    // Op 3 (-X, stand_left_up): Datum A -> part_right = +38.0, Datum B -> part_rear = +55.0 (NOT +53.0!)
    let f3 = resolve_mill3_xy_datum(&prog, &prog.setups[2]);
    assert!(unresolved_part_datum_edges(&prog, &prog.setups[2]).is_empty());
    assert!(
        (f3.resolved_part_edges.x_max.unwrap() - 38.0).abs() < 1e-6,
        "Op 3 Datum A (part_right) expected +38.0, got {:?}",
        f3.resolved_part_edges.x_max
    );
    assert!(
        (f3.resolved_part_edges.y_max.unwrap() - 55.0).abs() < 1e-6,
        "Op 3 Datum B (part_rear) expected +55.0 (no double subtraction!), got {:?}",
        f3.resolved_part_edges.y_max
    );
    assert!(
        (f3.shift_x - (-38.0)).abs() < 1e-6 && (f3.shift_y - (-55.0)).abs() < 1e-6,
        "Op 3 shift expected (-38.0, -55.0), got ({}, {})",
        f3.shift_x,
        f3.shift_y
    );

    // Op 4 (+X, stand_right_up): Datum A -> part_left = -38.0, Datum B -> part_rear = +55.0 (NOT +53.0!)
    let f4 = resolve_mill3_xy_datum(&prog, &prog.setups[3]);
    assert!(unresolved_part_datum_edges(&prog, &prog.setups[3]).is_empty());
    assert!(
        (f4.resolved_part_edges.x_min.unwrap() - (-38.0)).abs() < 1e-6,
        "Op 4 Datum A (part_left) expected -38.0, got {:?}",
        f4.resolved_part_edges.x_min
    );
    assert!(
        (f4.resolved_part_edges.y_max.unwrap() - 55.0).abs() < 1e-6,
        "Op 4 Datum B (part_rear) expected +55.0 (no double subtraction!), got {:?}",
        f4.resolved_part_edges.y_max
    );
    assert!(
        (f4.shift_x - 38.0).abs() < 1e-6 && (f4.shift_y - (-55.0)).abs() < 1e-6,
        "Op 4 shift expected (+38.0, -55.0), got ({}, {})",
        f4.shift_x,
        f4.shift_y
    );

    // 2. Full compile, simulate, and G-code verification
    let res = compile_program_full(
        src,
        Some("mitsubishi_m80"),
        None,
        Some(6100),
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

    // 3. Verify emitted G-code pocket wall coordinates (tool radius = 6.0mm)
    let tool_r = 6.0;
    let gcode = res.gcode.as_ref().expect("compiled gcode");

    let nc3 = nc_for(gcode, "setup_3");
    assert!(nc3.contains("G56"), "Op 3 must use G56:\n{nc3}");
    let (_, max_x3, _, max_y3) = cutting_xy_extents(nc3, -1.0);
    let wall_x_max_3 = max_x3 + tool_r;
    let wall_y_max_3 = max_y3 + tool_r;
    assert!(
        (wall_x_max_3 - (-15.0)).abs() < 0.005,
        "Op 3 wall X_max must be -15.000mm (exact 15mm wall from Datum A), got {wall_x_max_3:.3}mm"
    );
    assert!(
        (wall_y_max_3 - (-15.0)).abs() < 0.005,
        "Op 3 wall Y_max must be -15.000mm (NOT -13.000mm!), got {wall_y_max_3:.3}mm"
    );

    let nc4 = nc_for(gcode, "setup_4");
    assert!(nc4.contains("G57"), "Op 4 must use G57:\n{nc4}");
    let (min_x4, _, _, max_y4) = cutting_xy_extents(nc4, -1.0);
    let wall_x_min_4 = min_x4 - tool_r;
    let wall_y_max_4 = max_y4 + tool_r;
    assert!(
        (wall_x_min_4 - 15.0).abs() < 0.005,
        "Op 4 wall X_min must be +15.000mm (exact 15mm wall from Datum A), got {wall_x_min_4:.3}mm"
    );
    assert!(
        (wall_y_max_4 - (-15.0)).abs() < 0.005,
        "Op 4 wall Y_max must be -15.000mm (NOT -13.000mm!), got {wall_y_max_4:.3}mm"
    );

    // 4. Verify 0 simulation collisions across all 4 setups
    let sim = res.simulation.as_ref().expect("simulation");
    assert_eq!(sim.setups.len(), 4);
    assert!(
        sim.collisions.is_empty(),
        "Expected 0 collisions across MOCHA-03 L-bracket, got:\n{:#?}",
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
fn issue61_negative_canonical_face_profile_then_face_no_double_subtract() {
    // Symmetric negative-face test (`sgn[2] < 0`):
    // - Stock: 120(X) x 114(Y) x 80(Z) -> raw canonical Y[-57,+57], X[-60,+60], Z[-40,+40].
    // - Op 1 (+Z): profiles outer contour `y_min = -55.0` (2.0mm inside raw -57.0) and
    //   `x_min = -58.0` (2.0mm inside raw -60.0), plus faces +Z by -2.0mm.
    // - Op 2 (-Y, stand_front_up): runs `face_mill { from_z: 2.0mm, to_z: 0mm }` on canonical -Y.
    //   MUST resolve canonical -Y to -55.0 (NOT -53.0!).
    // - Op 3 (-X, stand_left_up): runs `face_mill { from_z: 0mm, to_z: -2.0mm }` (stock_top convention)
    //   on canonical -X. MUST resolve canonical -X to -58.0 (NOT -56.0!).
    // - Op 4 (-Z, flip_front_to_back): local X = +canon X (part_left = -58.0), local Y = -canon Y
    //   (canonical -Y = -55.0 projects to local +Y = +55.0 -> part_rear = +55.0!).
    let src = r#"
clearnc v1
program "Issue61_NegativeFace_Symmetric" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
  author: engineer
}
stock { form: block, size: (120mm, 114mm, 80mm) }
tools {
  tool fm50 { pocket: 1, type: face_mill, dia: 50mm, flutes: 5, flute_len: 10mm, reach: 40mm }
  tool em12 { pocket: 2, type: flat_end_mill, dia: 12mm, flutes: 3, flute_len: 35mm, reach: 45mm, center_cutting: true }
}
contour outer_box { rect center: (0mm, 0mm), size: (116mm, 110mm) }

setup "Op 1 (+Z)" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -50mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Face +Z and Profile Outer" {
    face_mill { tool: fm50, from_z: 2.0mm, to_z: 0mm, step_down: 1.0mm, step_over: 65%, speed: 3200 rpm, feed: 1100 mm/min, coolant: flood }
    profile_outside { tool: em12, contour: outer_box, z_top: 0mm, z_bottom: -20mm, step_down: 10mm, speed: 5500 rpm, feed: 900 mm/min, coolant: flood }
  }
}

setup "Op 2 (-Y)" (axis: -Y) {
  workholding { type: vise, from_setup: 1, flip: "stand_front_up", jaw_top_z: -70mm }
  datum { work_offset: "G55", x_zero: stock_center, y_zero: part_rear, z_zero: finished_top_face }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Face -Y (-2.0mm)" {
    face_mill { tool: fm50, from_z: 2.0mm, to_z: 0mm, step_down: 1.0mm, step_over: 65%, speed: 3200 rpm, feed: 1100 mm/min, coolant: flood }
  }
}

setup "Op 3 (-X)" (axis: -X) {
  workholding { type: vise, from_setup: 1, flip: "stand_left_up", jaw_top_z: -90mm }
  datum { work_offset: "G56", x_zero: part_right, y_zero: part_front, z_zero: stock_top }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Face -X (0 to -2.0mm convention)" {
    face_mill { tool: fm50, from_z: 0mm, to_z: -2.0mm, step_down: 1.0mm, step_over: 65%, speed: 3200 rpm, feed: 1100 mm/min, coolant: flood }
  }
}

setup "Op 4 (-Z)" (axis: -Z) {
  workholding { type: vise, from_setup: 1, flip: "flip_front_to_back", jaw_top_z: -50mm }
  datum { work_offset: "G57", x_zero: part_left, y_zero: part_rear, z_zero: finished_top_face }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Face -Z" {
    face_mill { tool: fm50, from_z: 1.0mm, to_z: 0mm, step_down: 1.0mm, step_over: 65%, speed: 3200 rpm, feed: 1100 mm/min, coolant: flood }
  }
}
"#;

    let ast = parse(src).expect("parse failed");
    let mut rep = ValidationReport::default();
    let prog = expand_program(&ast, &mut rep);

    // Op 3 (-X, stand_left_up): local Y = +canon Y -> part_front = -55.0 (NOT -53.0!)
    let f3 = resolve_mill3_xy_datum(&prog, &prog.setups[2]);
    assert!(unresolved_part_datum_edges(&prog, &prog.setups[2]).is_empty());
    assert!(
        (f3.resolved_part_edges.y_min.unwrap() - (-55.0)).abs() < 1e-6,
        "Op 3 part_front (canonical -Y) expected -55.0, got {:?}",
        f3.resolved_part_edges.y_min
    );
    assert!((f3.shift_y - 55.0).abs() < 1e-6);

    // Op 4 (-Z, flip_front_to_back):
    // - local X = +canon X -> part_left = -58.0 (NOT -56.0!)
    // - local Y = -canon Y -> part_rear = -(-55.0) = +55.0 (NOT +53.0!)
    let f4 = resolve_mill3_xy_datum(&prog, &prog.setups[3]);
    assert!(unresolved_part_datum_edges(&prog, &prog.setups[3]).is_empty());
    assert!(
        (f4.resolved_part_edges.x_min.unwrap() - (-58.0)).abs() < 1e-6,
        "Op 4 part_left (canonical -X) expected -58.0, got {:?}",
        f4.resolved_part_edges.x_min
    );
    assert!(
        (f4.resolved_part_edges.y_max.unwrap() - 55.0).abs() < 1e-6,
        "Op 4 part_rear (-canonical -Y) expected +55.0, got {:?}",
        f4.resolved_part_edges.y_max
    );
    assert!((f4.shift_x - 58.0).abs() < 1e-6);
    assert!((f4.shift_y - (-55.0)).abs() < 1e-6);
}

#[test]
fn issue61_two_consecutive_face_mill_setups_on_same_face_both_subtract() {
    // When two SEPARATE setups face-mill the SAME canonical face:
    // - Op 1 (+Z) faces -2.0mm -> canonical +Z = 40.0 - 2.0 = +38.0 (`max_face_milled[2] = true`).
    // - Op 2 (+Z) re-skims -0.5mm -> `max_face_milled[2]` IS true, so base = cur_max[2] = +38.0 -> +37.5!
    // - Op 3 (-Y) faces -2.0mm -> canonical -Y = -50.0 + 2.0 = -48.0 (`min_face_milled[1] = true`).
    // - Op 4 (-Y) re-skims -0.5mm -> `min_face_milled[1]` IS true, so base = cur_min[1] = -48.0 -> -47.5!
    // - Op 5 (-X, stand_left_up): local X = +canon Z (part_right = +37.5), local Y = +canon Y (part_front = -47.5).
    let src = r#"
clearnc v1
program "Issue61_TwoConsecutiveFaceMills" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
  author: engineer
}
stock { form: block, size: (120mm, 100mm, 80mm) }
tools {
  tool fm50 { pocket: 1, type: face_mill, dia: 50mm, flutes: 5, flute_len: 10mm, reach: 40mm }
}

setup "Op 1 (+Z rough face)" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -50mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Face +Z -2.0mm" {
    face_mill { tool: fm50, from_z: 2.0mm, to_z: 0mm, step_down: 1.0mm, step_over: 65%, speed: 3200 rpm, feed: 1100 mm/min, coolant: flood }
  }
}

setup "Op 2 (+Z finish skim)" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -50mm }
  datum { work_offset: "G55", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Skim +Z -0.5mm" {
    face_mill { tool: fm50, from_z: 0.5mm, to_z: 0mm, step_down: 0.5mm, step_over: 65%, speed: 3200 rpm, feed: 900 mm/min, coolant: flood }
  }
}

setup "Op 3 (-Y rough face)" (axis: -Y) {
  workholding { type: vise, from_setup: 1, flip: "stand_front_up", jaw_top_z: -70mm }
  datum { work_offset: "G56", x_zero: stock_center, y_zero: part_rear, z_zero: finished_top_face }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Face -Y -2.0mm" {
    face_mill { tool: fm50, from_z: 2.0mm, to_z: 0mm, step_down: 1.0mm, step_over: 65%, speed: 3200 rpm, feed: 1100 mm/min, coolant: flood }
  }
}

setup "Op 4 (-Y finish skim)" (axis: -Y) {
  workholding { type: vise, from_setup: 1, flip: "stand_front_up", jaw_top_z: -70mm }
  datum { work_offset: "G57", x_zero: stock_center, y_zero: part_rear, z_zero: finished_top_face }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Skim -Y -0.5mm" {
    face_mill { tool: fm50, from_z: 0.5mm, to_z: 0mm, step_down: 0.5mm, step_over: 65%, speed: 3200 rpm, feed: 900 mm/min, coolant: flood }
  }
}

setup "Op 5 (-X check)" (axis: -X) {
  workholding { type: vise, from_setup: 1, flip: "stand_left_up", jaw_top_z: -90mm }
  datum { work_offset: "G58", x_zero: part_right, y_zero: part_front, z_zero: stock_top }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Face -X" {
    face_mill { tool: fm50, from_z: 1.0mm, to_z: 0mm, step_down: 1.0mm, step_over: 65%, speed: 3200 rpm, feed: 1100 mm/min, coolant: flood }
  }
}
"#;

    let ast = parse(src).expect("parse failed");
    let mut rep = ValidationReport::default();
    let prog = expand_program(&ast, &mut rep);

    let f5 = resolve_mill3_xy_datum(&prog, &prog.setups[4]);
    assert!(unresolved_part_datum_edges(&prog, &prog.setups[4]).is_empty());
    assert!(
        (f5.resolved_part_edges.x_max.unwrap() - 37.5).abs() < 1e-6,
        "Cumulative +Z face_mill (2.0 + 0.5mm) expected +37.5, got {:?}",
        f5.resolved_part_edges.x_max
    );
    assert!(
        (f5.resolved_part_edges.y_min.unwrap() - (-47.5)).abs() < 1e-6,
        "Cumulative -Y face_mill (2.0 + 0.5mm) expected -47.5, got {:?}",
        f5.resolved_part_edges.y_min
    );
    assert!((f5.shift_x - (-37.5)).abs() < 1e-6);
    assert!((f5.shift_y - 47.5).abs() < 1e-6);
}

#[test]
fn issue61_deeper_profile_outside_preserved_over_shallower_face_mill() {
    // Stock: 120(X) x 114(Y) x 80(Z) -> raw canonical Y[-57,+57].
    // - Op 1 (+Z): `profile_outside` removes 3.0mm off +Y (`y_max = +54.0`) and 3.0mm off -Y (`y_min = -54.0`).
    // - Op 2 (+Y): `face_mill` removes only 2.0mm from raw +57.0 -> +55.0.
    //   `.min(cur_max[1])` MUST preserve the tighter finished wall at +54.0!
    // - Op 3 (-Y): `face_mill` removes only 2.0mm from raw -57.0 -> -55.0.
    //   `.max(cur_min[1])` MUST preserve the tighter finished wall at -54.0!
    // - Op 4 (-X, stand_left_up): local Y = +canon Y -> part_front = -54.0, part_rear = +54.0!
    let src = r#"
clearnc v1
program "Issue61_DeeperProfilePreserved" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
  author: engineer
}
stock { form: block, size: (120mm, 114mm, 80mm) }
tools {
  tool fm50 { pocket: 1, type: face_mill, dia: 50mm, flutes: 5, flute_len: 10mm, reach: 40mm }
  tool em12 { pocket: 2, type: flat_end_mill, dia: 12mm, flutes: 3, flute_len: 35mm, reach: 45mm, center_cutting: true }
}
contour tighter_outer { rect center: (0mm, 0mm), size: (114mm, 108mm) }

setup "Op 1 (+Z)" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -50mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Face +Z and Tighter Profile (-3mm per Y side)" {
    face_mill { tool: fm50, from_z: 2.0mm, to_z: 0mm, step_down: 1.0mm, step_over: 65%, speed: 3200 rpm, feed: 1100 mm/min, coolant: flood }
    profile_outside { tool: em12, contour: tighter_outer, z_top: 0mm, z_bottom: -20mm, step_down: 10mm, speed: 5500 rpm, feed: 900 mm/min, coolant: flood }
  }
}

setup "Op 2 (+Y shallower face -2mm)" (axis: +Y) {
  workholding { type: vise, from_setup: 1, flip: "stand_back_up", jaw_top_z: -70mm }
  datum { work_offset: "G55", x_zero: stock_center, y_zero: part_front, z_zero: finished_top_face }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Face +Y (-2.0mm)" {
    face_mill { tool: fm50, from_z: 2.0mm, to_z: 0mm, step_down: 1.0mm, step_over: 65%, speed: 3200 rpm, feed: 1100 mm/min, coolant: flood }
  }
}

setup "Op 3 (-Y shallower face -2mm)" (axis: -Y) {
  workholding { type: vise, from_setup: 1, flip: "stand_front_up", jaw_top_z: -70mm }
  datum { work_offset: "G56", x_zero: stock_center, y_zero: part_rear, z_zero: finished_top_face }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Face -Y (-2.0mm)" {
    face_mill { tool: fm50, from_z: 2.0mm, to_z: 0mm, step_down: 1.0mm, step_over: 65%, speed: 3200 rpm, feed: 1100 mm/min, coolant: flood }
  }
}

setup "Op 4 (-X check)" (axis: -X) {
  workholding { type: vise, from_setup: 1, flip: "stand_left_up", jaw_top_z: -90mm }
  datum { work_offset: "G57", x_zero: part_right, y_zero: part_rear, z_zero: stock_top }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Face -X" {
    face_mill { tool: fm50, from_z: 1.0mm, to_z: 0mm, step_down: 1.0mm, step_over: 65%, speed: 3200 rpm, feed: 1100 mm/min, coolant: flood }
  }
}
"#;

    let ast = parse(src).expect("parse failed");
    let mut rep = ValidationReport::default();
    let prog = expand_program(&ast, &mut rep);

    let f4 = resolve_mill3_xy_datum(&prog, &prog.setups[3]);
    assert!(unresolved_part_datum_edges(&prog, &prog.setups[3]).is_empty());
    assert!(
        (f4.resolved_part_edges.y_max.unwrap() - 54.0).abs() < 1e-6,
        "Tighter +Y profile (+54.0) must be preserved over shallower 2mm face_mill, got {:?}",
        f4.resolved_part_edges.y_max
    );
    assert!(
        (f4.resolved_part_edges.y_min.unwrap() - (-54.0)).abs() < 1e-6,
        "Tighter -Y profile (-54.0) must be preserved over shallower 2mm face_mill, got {:?}",
        f4.resolved_part_edges.y_min
    );
    assert!((f4.shift_y - (-54.0)).abs() < 1e-6);
}

#[test]
fn issue61_face_mill_deeper_than_profile_and_profile_after_face_mill() {
    // Stock: 120(X) x 114(Y) x 80(Z) -> raw canonical Y[-57,+57], Z[-40,+40].
    // Case A: Op 1 (+Z) profiles only 1.0mm off +Y (`y_max = +56.0`) and faces +Z -2.0mm (+38.0).
    //         Op 2 (+Y) faces 2.0mm off +Y from raw +57.0 -> +55.0 (`(57-2).min(56) = +55.0`).
    // Case B: Op 3 (+Z, after Op 2 already faced +Y to +55.0) profiles +Y at +55.0 and -Y at -56.0.
    //         Canonical +Y stays +55.0 (no double-subtract!), canonical -Y moves to -56.0.
    //         Then Op 4 (-Y) faces 2.0mm off -Y from raw -57.0 -> -55.0 (`(-57+2).max(-56) = -55.0`).
    let src = r#"
clearnc v1
program "Issue61_FaceDeeperAndProfileAfterFace" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
  author: engineer
}
stock { form: block, size: (120mm, 114mm, 80mm) }
tools {
  tool fm50 { pocket: 1, type: face_mill, dia: 50mm, flutes: 5, flute_len: 10mm, reach: 40mm }
  tool em12 { pocket: 2, type: flat_end_mill, dia: 12mm, flutes: 3, flute_len: 35mm, reach: 45mm, center_cutting: true }
}
contour shallow_outer { rect center: (0mm, 0mm), size: (118mm, 112mm) }
contour post_face_outer { rect center: (0mm, -0.5mm), size: (118mm, 111mm) }

setup "Op 1 (+Z shallow profile -1mm on +Y)" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -50mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Face +Z and Shallow Profile" {
    face_mill { tool: fm50, from_z: 2.0mm, to_z: 0mm, step_down: 1.0mm, step_over: 65%, speed: 3200 rpm, feed: 1100 mm/min, coolant: flood }
    profile_outside { tool: em12, contour: shallow_outer, sides: rear, z_top: 0mm, z_bottom: -15mm, step_down: 5mm, speed: 5500 rpm, feed: 900 mm/min, coolant: flood }
  }
}

setup "Op 2 (+Y deeper face -2mm)" (axis: +Y) {
  workholding { type: vise, from_setup: 1, flip: "stand_back_up", jaw_top_z: -70mm }
  datum { work_offset: "G55", x_zero: stock_center, y_zero: part_front, z_zero: finished_top_face }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Face +Y (-2.0mm)" {
    face_mill { tool: fm50, from_z: 2.0mm, to_z: 0mm, step_down: 1.0mm, step_over: 65%, speed: 3200 rpm, feed: 1100 mm/min, coolant: flood }
  }
}

setup "Op 3 (+Z profile after +Y face)" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -50mm }
  datum { work_offset: "G56", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Profile Y ends (rear=+55, front=-56)" {
    profile_outside { tool: em12, contour: post_face_outer, sides: y_ends, z_top: 0mm, z_bottom: -15mm, step_down: 5mm, speed: 5500 rpm, feed: 900 mm/min, coolant: flood }
  }
}

setup "Op 4 (-Y deeper face -2mm)" (axis: -Y) {
  workholding { type: vise, from_setup: 1, flip: "stand_front_up", jaw_top_z: -70mm }
  datum { work_offset: "G57", x_zero: stock_center, y_zero: part_rear, z_zero: finished_top_face }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Face -Y (-2.0mm)" {
    face_mill { tool: fm50, from_z: 2.0mm, to_z: 0mm, step_down: 1.0mm, step_over: 65%, speed: 3200 rpm, feed: 1100 mm/min, coolant: flood }
  }
}

setup "Op 5 (-X check)" (axis: -X) {
  workholding { type: vise, from_setup: 1, flip: "stand_left_up", jaw_top_z: -90mm }
  datum { work_offset: "G58", x_zero: part_right, y_zero: part_rear, z_zero: stock_top }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Face -X" {
    face_mill { tool: fm50, from_z: 1.0mm, to_z: 0mm, step_down: 1.0mm, step_over: 65%, speed: 3200 rpm, feed: 1100 mm/min, coolant: flood }
  }
}
"#;

    let ast = parse(src).expect("parse failed");
    let mut rep = ValidationReport::default();
    let prog = expand_program(&ast, &mut rep);

    let f5 = resolve_mill3_xy_datum(&prog, &prog.setups[4]);
    assert!(unresolved_part_datum_edges(&prog, &prog.setups[4]).is_empty());
    assert!(
        (f5.resolved_part_edges.x_max.unwrap() - 38.0).abs() < 1e-6,
        "Datum A (+Z) expected +38.0, got {:?}",
        f5.resolved_part_edges.x_max
    );
    assert!(
        (f5.resolved_part_edges.y_max.unwrap() - 55.0).abs() < 1e-6,
        "Deeper +Y face (-2mm over -1mm profile) + subsequent +55mm profile expected +55.0, got {:?}",
        f5.resolved_part_edges.y_max
    );
    assert!(
        (f5.resolved_part_edges.y_min.unwrap() - (-55.0)).abs() < 1e-6,
        "Deeper -Y face (-2mm over -1mm profile) expected -55.0, got {:?}",
        f5.resolved_part_edges.y_min
    );
}
