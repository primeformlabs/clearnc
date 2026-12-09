use clearnc::{
    certify_program, compile_program_full, CertifyExecOptions, CertifyRequest, CompiledGcode,
    Severity,
};

/// Simplified MOCHA-01 Bedplate (Op 1 + Op 2, 4 workholding stages) using ALL THREE new features:
/// 1. Single `profile_outside` roughing with `step_over: 25%` across Stage 1A & 1B (and 2A & 2B)
/// 2. Helical `bore` / `circle_mill` directly on `holes_B`, `holes_C`, `holes_D` (0 circle contours!)
/// 3. Orbital `countersink` directly on `holes_A` (12x Ø12.6, 2 passes) & `holes_B` (6x Ø16.5, 3 passes)
const SIMPLIFIED_MOCHA01: &str = r#"clearnc v1

program "MOCHA-01_Bedplate_Simplified" {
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
  cx          = 312.5mm
  cy          = 60.0mm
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
  tool em_6     { pocket: 4, type: flat_end_mill, dia: 6mm,   flutes: 3, flute_len: 14mm, reach: 22mm, shank_dia: 6mm,  holder_dia: 32mm, center_cutting: true, comp_mode: wear, material: coated_carbide }
  tool spot_6   { pocket: 5, type: spot_drill,    dia: 6mm,   angle: 90deg, max_depth: 15mm, reach: 30mm, shank_dia: 6mm, holder_dia: 32mm, depth_ref: tip, material: coated_carbide }
  tool drill_65 { pocket: 6, type: twist_drill,   dia: 6.5mm, max_depth: 35mm, reach: 42mm, shank_dia: 6.5mm, holder_dia: 36mm, depth_ref: full_dia, material: hss_co }
  tool drill_90 { pocket: 7, type: twist_drill,   dia: 9.0mm, max_depth: 35mm, reach: 45mm, shank_dia: 9.0mm, holder_dia: 36mm, depth_ref: full_dia, material: hss_co }
  tool csk_10   { pocket: 8, type: chamfer_mill,  dia: 10mm,  angle: 90deg, tip_rad: 0.0mm, reach: 32mm, shank_dia: 10mm, holder_dia: 36mm, material: coated_carbide }
}

contour outer_profile {
  rect center: (0mm, 0mm), size: (part_x, part_y), corner_rad: 10mm
}

contour slot_bottom {
  rect center: (437.50mm - cx, 20.00mm - cy), size: (274.10mm, 9.10mm), corner_rad: 4.55mm
}

contour slot_top {
  rect center: (437.50mm - cx, 100.00mm - cy), size: (274.10mm, 9.10mm), corner_rad: 4.55mm
}

points slot_centers {
  (437.50mm - cx,  20.00mm - cy),
  (437.50mm - cx, 100.00mm - cy)
}

points holes_A {
  (130.00mm - cx,  16.50mm - cy),
  (130.00mm - cx, 103.50mm - cy),
  (150.00mm - cx,  20.80mm - cy),
  (150.00mm - cx,  99.20mm - cy),
  (165.50mm - cx,  20.00mm - cy),
  (165.50mm - cx, 100.00mm - cy),
  (216.00mm - cx,  20.80mm - cy),
  (216.00mm - cx,  99.20mm - cy),
  (231.50mm - cx,  20.00mm - cy),
  (231.50mm - cx, 100.00mm - cy),
  (268.25mm - cx,  16.50mm - cy),
  (268.25mm - cx, 103.50mm - cy)
}

points holes_B {
  (183.00mm - cx, 20.80mm - cy),
  (183.00mm - cx, 99.20mm - cy),
  (249.00mm - cx, 20.80mm - cy),
  (249.00mm - cx, 99.20mm - cy),
  (287.50mm - cx, 20.80mm - cy),
  (287.50mm - cx, 99.20mm - cy)
}

points holes_C {
  ( 15.00mm - cx,  20.00mm - cy),
  ( 15.00mm - cx, 100.00mm - cy),
  (598.00mm - cx,  20.00mm - cy),
  (598.00mm - cx, 100.00mm - cy)
}

points holes_D {
  ( 25.00mm - cx, 60.00mm - cy),
  (608.00mm - cx, 60.00mm - cy)
}

setup "Op 1 - Datum A Face UP (+Z, 2-Stage Strap Clamps)" (axis: +Z) {
  workholding {
    type:            strap_clamps
    clamp_clearance: 3.0mm
    blend_overlap:   4.0mm
    stages: [
      stage(
        name: "1A End Clamps 50mm",
        keep_out: [
          clamp(name: "op1_end", center: (325mm, 0mm), size: (100mm, 44mm), z_top: 16mm, mirror: [x])
        ]
      ),
      stage(
        name: "1B Edge Clamps Inset",
        keep_out: [
          clamp(name: "op1_edge", center: (215mm, 82mm), size: (40mm, 68mm), z_top: 16mm, mirror: [x, y])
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

  safety {
    retract_z:     35mm
    clearance_z:   5.5mm
    cut_direction: climb
  }

  step "Face Datum A surface equally (+2.5mm to Z0)" {
    face_mill { tool: face_63, from_z: top_alw, to_z: 0.40mm, step_down: 1.2mm, step_over: 55%, speed: 480 rpm, feed: 240 mm/min, coolant: flood }
    face_mill { tool: face_63, from_z: 0.40mm,  to_z: 0mm,    step_down: 0.40mm, step_over: 55%, speed: 420 rpm, feed: 150 mm/min, coolant: flood }
  }

  step "Rough & finish top 11.5mm of R10 outer perimeter" {
    profile_outside { tool: rough_12, contour: outer_profile, z_top: 0mm, z_bottom: -11.5mm, step_down: 3.6mm, step_over: 25%, leave_wall: wall_alw, comp_mode: wear, lead_in: arc(rad: 4mm), speed: 1840 rpm, feed: 350 mm/min, coolant: flood }
    profile_outside { tool: rough_12, contour: outer_profile, datum_tag: "D_OUTER_WALL", datum_tags: ["D_REAR_WALL", "D_LEFT_WALL"], z_top: 0mm, z_bottom: -11.5mm, step_down: 11.5mm, comp_mode: wear, lead_in: arc(rad: 4mm), speed: 1850 rpm, feed: 380 mm/min, coolant: flood }
    check_tool { tool: rough_12, mode: length_and_radius }
  }

  step "Spot drill all 26 holes & slot centers" {
    drill { tool: spot_6, at: holes_A,      z_top: 0mm, depth: 2.0mm, depth_ref: tip, speed: 2200 rpm, feed: 110 mm/min, coolant: flood }
    drill { tool: spot_6, at: holes_B,      z_top: 0mm, depth: 2.0mm, depth_ref: tip, speed: 2200 rpm, feed: 110 mm/min, coolant: flood }
    drill { tool: spot_6, at: holes_C,      z_top: 0mm, depth: 2.0mm, depth_ref: tip, speed: 2200 rpm, feed: 110 mm/min, coolant: flood }
    drill { tool: spot_6, at: holes_D,      z_top: 0mm, depth: 2.0mm, depth_ref: tip, speed: 2200 rpm, feed: 110 mm/min, coolant: flood }
    drill { tool: spot_6, at: slot_centers, z_top: 0mm, depth: 2.0mm, depth_ref: tip, speed: 2200 rpm, feed: 110 mm/min, coolant: flood }
    check_tool { tool: spot_6, mode: breakage }
  }

  step "Drill Group A + slot centers + pilot Group D" {
    drill { tool: drill_65, at: holes_A,      z_top: 0mm, depth: part_h + 0.2mm, depth_ref: full_dia, peck: 2.6mm, speed: 680 rpm, feed: 55 mm/min, coolant: flood }
    drill { tool: drill_65, at: slot_centers, z_top: 0mm, depth: part_h + 0.2mm, depth_ref: full_dia, peck: 2.6mm, speed: 680 rpm, feed: 55 mm/min, coolant: flood }
    drill { tool: drill_65, at: holes_D,      z_top: 0mm, depth: 7.8mm,          depth_ref: full_dia, peck: 2.6mm, speed: 680 rpm, feed: 55 mm/min, coolant: flood }
    check_tool { tool: drill_65, mode: breakage }
  }

  step "Drill Group B and Group C (Ø9.0)" {
    drill { tool: drill_90, at: holes_B, z_top: 0mm, depth: 19.5mm, depth_ref: full_dia, peck: 3.6mm, speed: 490 rpm, feed: 55 mm/min, coolant: flood }
    drill { tool: drill_90, at: holes_C, z_top: 0mm, depth: 19.5mm, depth_ref: full_dia, peck: 3.6mm, speed: 490 rpm, feed: 55 mm/min, coolant: flood }
    check_tool { tool: drill_90, mode: breakage }
  }

  step "Mill 2x 9.10mm slots & clean bottom cones of Group B & C Ø9.0mm holes" {
    pocket         { tool: slot_8, boundary: slot_bottom, z_top: 0mm, z_bottom: -(part_h + 0.25mm), step_down: 2.0mm, step_over: 35%, entry: helix(dia: 0.7mm, ramp: 2deg), leave_wall: 0.15mm, comp_mode: cam,  speed: 2400 rpm, feed: 250 mm/min, coolant: flood }
    profile_inside { tool: slot_8, contour:  slot_bottom, z_top: 0mm, z_bottom: -(part_h + 0.25mm), step_down: 7.0mm,                                                         comp_mode: wear, lead_in: arc(rad: 0.45mm), speed: 2400 rpm, feed: 220 mm/min, coolant: flood }
    pocket         { tool: slot_8, boundary: slot_top,    z_top: 0mm, z_bottom: -(part_h + 0.25mm), step_down: 2.0mm, step_over: 35%, entry: helix(dia: 0.7mm, ramp: 2deg), leave_wall: 0.15mm, comp_mode: cam,  speed: 2400 rpm, feed: 250 mm/min, coolant: flood }
    profile_inside { tool: slot_8, contour:  slot_top,    z_top: 0mm, z_bottom: -(part_h + 0.25mm), step_down: 7.0mm,                                                         comp_mode: wear, lead_in: arc(rad: 0.45mm), speed: 2400 rpm, feed: 220 mm/min, coolant: flood }

    bore        { tool: slot_8, at: holes_B, dia: 9.0mm, pilot_dia: 9.0mm, z_top: -19.0mm, z_bottom: -(part_h + 0.25mm), step_down: 1.25mm, comp_mode: wear, lead_in: arc(rad: 0.25mm), speed: 2400 rpm, feed: 220 mm/min, coolant: flood }
    circle_mill { tool: slot_8, at: holes_C, dia: 9.0mm, pilot_dia: 9.0mm, z_top: -19.0mm, z_bottom: -(part_h + 0.25mm), step_down: 1.25mm, comp_mode: wear, lead_in: arc(rad: 0.25mm), speed: 2400 rpm, feed: 220 mm/min, coolant: flood }
    check_tool  { tool: slot_8, mode: breakage }
  }

  step "Rough & finish bore 2x Group D (Ø8 H7 blind 10mm) in ONE op" {
    bore { tool: em_6, at: holes_D, dia: 8.0mm, pilot_dia: 6.5mm, z_top: 0mm, z_bottom: -10.0mm, step_down: 1.0mm, leave_wall: 0.15mm, finish_pass: true, finish_step_down: 5.0mm, finish_feed: 200 mm/min, comp_mode: wear, lead_in: arc(rad: 0.5mm), speed: 3100 rpm, feed: 230 mm/min, coolant: flood }
    check_tool { tool: em_6, mode: breakage }
  }

  step "Orbital countersink 12x Group A (Ø12.6, 2 passes) + 6x Group B (Ø16.5, 3 passes) + Datum A chamfers" {
    countersink { tool: csk_10, at: holes_A, z_top: 0mm, hole_dia: 6.5mm, dia: 12.6mm, tip_offset: 0.5mm, passes: 2, speed: 2600 rpm, feed: 280 mm/min, coolant: flood }
    countersink { tool: csk_10, at: holes_B, z_top: 0mm, hole_dia: 9.0mm, dia: 16.5mm, tip_offset: 0.5mm, passes: 3, speed: 2200 rpm, feed: 240 mm/min, coolant: flood }

    edge_break { tool: csk_10, contour: outer_profile, side: outside, z_face: 0mm, size: 1.0mm, tip_offset: 0.5mm, speed: 2600 rpm, feed: 360 mm/min, coolant: flood }
    edge_break { tool: csk_10, contour: slot_bottom,   side: inside,  z_face: 0mm, size: 0.3mm, tip_offset: 0.5mm, speed: 2600 rpm, feed: 360 mm/min, coolant: flood }
    edge_break { tool: csk_10, contour: slot_top,      side: inside,  z_face: 0mm, size: 0.3mm, tip_offset: 0.5mm, speed: 2600 rpm, feed: 360 mm/min, coolant: flood }
  }
}

setup "Op 2 - Flipped 180 deg (Opposite Face UP, -Z, 2-Stage Strap Clamps)" (axis: -Z) {
  workholding {
    type:            strap_clamps
    from_setup:      1
    flip:            "180deg_about_x"
    parallels_top_z: -part_h
    clamp_clearance: 3.0mm
    blend_overlap:   4.0mm
    stages: [
      stage(
        name: "2A End Clamps 50mm",
        keep_out: [
          clamp(name: "op2_end", center: (325mm, 0mm), size: (100mm, 44mm), z_top: 16mm, mirror: [x])
        ]
      ),
      stage(
        name: "2B Edge Clamps Inset",
        keep_out: [
          clamp(name: "op2_edge", center: (215mm, 82mm), size: (40mm, 68mm), z_top: 16mm, mirror: [x, y])
        ]
      )
    ]
  }

  datum {
    work_offset:    "G55"
    xy_from_datum:  "D_OUTER_WALL"
    part_thickness: part_h
    x_zero:         stock_center
    y_zero:         stock_center
    z_zero:         finished_top_face
  }

  safety {
    retract_z:     35mm
    clearance_z:   5.5mm
    cut_direction: climb
  }

  step "Locate G55 datum" {
    locate_datum {
      work_offset:   "G55"
      xy:            corner(datum: "D_LEFT_WALL")
      rotation:      edge_two_point(datum: "D_REAR_WALL", span: 400mm)
      z:             parallels_plus_height(height: part_h)
      manual_method: dial_indicator_wall_tram_and_edge_finder
      manual_note:   "Tram Op 1 rear wall parallel to X, edge-find walls -> G55 X0 Y0; verify Z0 = Parallels + 20.0mm"
    }
  }

  step "Deck off 2.5mm opposite face equally" {
    face_mill { tool: face_63, from_z: bottom_alw, to_z: 0.40mm, step_down: 1.2mm, step_over: 55%, speed: 480 rpm, feed: 240 mm/min, coolant: flood }
    face_mill { tool: face_63, from_z: 0.40mm,     to_z: 0mm,    step_down: 0.40mm, step_over: 55%, speed: 420 rpm, feed: 150 mm/min, coolant: flood }
  }

  step "Rough & finish remaining 9.5mm of outer perimeter" {
    profile_outside { tool: rough_12, contour: outer_profile, z_top: 0mm, z_bottom: -9.5mm, step_down: 5.0mm, step_over: 25%, leave_wall: wall_alw, comp_mode: wear, lead_in: arc(rad: 4mm), speed: 1850 rpm, feed: 440 mm/min, coolant: flood }
    profile_outside { tool: rough_12, contour: outer_profile, z_top: 0mm, z_bottom: -9.5mm, step_down: 9.5mm, comp_mode: wear, lead_in: arc(rad: 4mm), speed: 1850 rpm, feed: 380 mm/min, coolant: flood }
    check_tool { tool: rough_12, mode: length_and_radius }
  }

  step "Break opposite-face outer edge & slot edges" {
    edge_break { tool: csk_10, contour: outer_profile, side: outside, z_face: 0mm, size: 1.0mm, tip_offset: 0.5mm, speed: 2600 rpm, feed: 360 mm/min, coolant: flood }
    edge_break { tool: csk_10, contour: slot_bottom,   side: inside,  z_face: 0mm, size: 0.3mm, tip_offset: 0.5mm, speed: 2600 rpm, feed: 360 mm/min, coolant: flood }
    edge_break { tool: csk_10, contour: slot_top,      side: inside,  z_face: 0mm, size: 0.3mm, tip_offset: 0.5mm, speed: 2600 rpm, feed: 360 mm/min, coolant: flood }
  }
}
"#;

fn setup1_gcode(res: &clearnc::CompileResult) -> &str {
    match res.gcode.as_ref().expect("compiled gcode") {
        CompiledGcode::Setups(map) => map.get("setup_1").expect("setup_1 gcode"),
        CompiledGcode::Single(s) => s,
    }
}

#[test]
fn mocha01_simplified_all_three_features_compile_simulate_verify_and_certify() {
    let res = compile_program_full(
        SIMPLIFIED_MOCHA01,
        Some("mitsubishi_m80"),
        None,
        Some(5020),
        Some(true),
        Some("high"),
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
        "Expected 0 errors on simplified MOCHA-01, got:\n{}",
        errors.join("\n")
    );
    assert!(res.ok, "CompileResult.ok must be true");

    let sim = res.simulation.as_ref().expect("simulation must exist");
    assert!(
        sim.collisions.is_empty(),
        "Expected 0 collisions on simplified MOCHA-01, got:\n{:#?}",
        sim.collisions
    );

    let gcv = res
        .gcode_verification
        .as_ref()
        .expect("gcode_verification must exist");
    assert!(gcv.ok, "G-code verification failed:\n{:#?}", gcv.issues);
    assert!(
        gcv.gouges.is_empty(),
        "Gouge verification found part gouges:\n{:#?}",
        gcv.gouges
    );

    // Check CAD events in Setup 1: 18 orbital countersinks (EdgeBreak inside circles) + 3 contour edge_breaks = 21!
    let cad1 = sim.setups[0]
        .mill
        .as_ref()
        .expect("setup 1 mill sim")
        .cad
        .as_ref()
        .expect("setup 1 CAD solid events");
    let csk_edge_breaks = cad1
        .events
        .iter()
        .filter(|e| {
            matches!(
                e,
                clearnc::simulate::CadMillEvent::EdgeBreak {
                    side,
                    contour: clearnc::simulate::CadContour2D::Circle { .. },
                    ..
                } if side == "inside"
            )
        })
        .count();
    assert_eq!(
        csk_edge_breaks, 18,
        "Expected 18 circular EdgeBreak CAD events (12 holes_A + 6 holes_B), got {csk_edge_breaks}"
    );

    // Verify helical bores emitted CAD Hole events for Group B (6), Group C (4), and Group D (2) = 12 bore events
    let bore_cad_events = cad1
        .events
        .iter()
        .filter(|e| {
            matches!(
                e,
                clearnc::simulate::CadMillEvent::Hole { hole_kind, .. } if hole_kind == "bore"
            )
        })
        .count();
    assert_eq!(
        bore_cad_events, 12,
        "Expected 12 bore CAD events (6 holes_B + 4 holes_C + 2 holes_D), got {bore_cad_events}"
    );

    // Verify multi-stage routing in Setup 1 G-code:
    // - holes_D (-287.5, 0) and (295.5, 0) MUST run AFTER Stage 1B clamp swap (M00)
    // - holes_C (-297.5, ±40) and (285.5, ±40) MUST run AFTER Stage 1B clamp swap (M00)
    // - Stage 1B outer profile roughing MUST emit multiple radial passes (>1 distinct X outer offset beyond 318.75mm)!
    let nc1 = setup1_gcode(&res);
    let swap_pos = nc1
        .find("M00 (CLAMP SWAP")
        .expect("missing Stage 1A->1B M00 clamp swap");
    let stage1a_nc = &nc1[..swap_pos];
    let stage1b_nc = &nc1[swap_pos..];

    assert!(
        stage1b_nc.contains("X-287.5") && stage1b_nc.contains("X295.5"),
        "Dowel holes D1/D2 must run in Stage 1B after clamp swap & end facing"
    );
    assert!(
        !stage1a_nc.contains("X-287.5 Y0.") && !stage1a_nc.contains("X295.5 Y0."),
        "Dowel holes D1/D2 must NOT run in Stage 1A under end clamps"
    );
    assert!(
        stage1b_nc.contains("X-297.5") && stage1b_nc.contains("X285.5"),
        "Group C holes must run in Stage 1B after clamp swap"
    );
    // Verify Stage 1B has multi-pass outer roughing radial step-ins (not skipped by Stage 1A!)
    // Final roughing wall offset on +X is 312.5 + 6.0 (tr) + 0.25 (wall_alw) = 318.75mm.
    // With step_over: 25% (3.0mm), Stage 1B must cut outer rings at X > 321.5mm (e.g. 321.75, 324.75, 327.75)!
    assert!(
        stage1b_nc.contains("X324.75") || stage1b_nc.contains("X-324.75"),
        "Stage 1B MUST emit outer radial roughing passes (e.g. X±324.75mm) — not skip them due to Stage 1A!"
    );
    assert!(
        stage1b_nc.contains("X321.75") || stage1b_nc.contains("X-321.75"),
        "Stage 1B MUST emit intermediate radial roughing pass at X±321.75mm!"
    );

    // Formal certification gate
    let cert = certify_program(
        &CertifyRequest {
            source: SIMPLIFIED_MOCHA01.into(),
            controller: Some("mitsubishi_m80".into()),
            tooling_map: None,
            tool_offsets: None,
            program_number: Some(5020),
            optimize_tool_changes: Some(true),
            resolution: Some("high".into()),
            mill3_post: None,
            lathe_post: None,
            has_probe: Some(false),
            pickup_mode: Some("manual".into()),
            gcode_override: None,
        },
        &CertifyExecOptions::default(),
    );
    assert!(
        cert.ok,
        "Simplified MOCHA-01 must pass full certify_program gate! Failures:\n{:#?}",
        cert.failures
    );
}

#[test]
fn orbital_countersink_preserves_legacy_plunge_g81_and_supports_max_step() {
    // 1. Legacy plunge-only G81 countersink (no dia, or dia <= tool.dia without hole_dia)
    let legacy_src = r#"clearnc v1
program "Legacy_Plunge_CSK" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6"
}
stock { form: block, size: (100mm, 80mm, 20mm) }
tools {
  tool d6     { pocket: 1, type: twist_drill,  dia: 6mm,  max_depth: 25mm, reach: 30mm }
  tool csk_10 { pocket: 2, type: chamfer_mill, dia: 10mm, angle: 90deg, tip_rad: 0mm, reach: 30mm }
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -12mm, parallels_top_z: -20mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 5mm, cut_direction: climb }
  step "Drill & Plunge CSK" {
    drill       { tool: d6,     at: [(-20mm, 0mm), (20mm, 0mm)], z_top: 0mm, depth: 12mm, peck: 4mm, speed: 3000 rpm, feed: 240 mm/min, coolant: flood }
    countersink { tool: csk_10, at: [(-20mm, 0mm), (20mm, 0mm)], z_top: 0mm, depth: 4.0mm, speed: 2500 rpm, feed: 200 mm/min, coolant: flood }
  }
}
"#;
    let res = compile_program_full(legacy_src, Some("fanuc_mill"), None, Some(1001), Some(true), Some("medium"));
    assert!(res.ok, "Legacy plunge countersink must compile cleanly: {:?}", res.validation.diagnostics);
    let nc = setup1_gcode(&res);
    assert!(nc.contains("G81"), "Legacy plunge countersink must still emit G81 canned cycle!\n{nc}");
    assert!(res.gcode_verification.as_ref().unwrap().ok);

    // 2. Orbital countersink with `max_step:` (auto-computes multi-pass count) and `csk_dia:` alias
    let orbital_src = r#"clearnc v1
program "Orbital_CSK_MaxStep" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (100mm, 80mm, 20mm) }
tools {
  tool d9     { pocket: 1, type: twist_drill,  dia: 9.0mm, max_depth: 25mm, reach: 35mm, material: hss_co }
  tool csk_10 { pocket: 2, type: chamfer_mill, dia: 10mm,  angle: 90deg, tip_rad: 0mm, reach: 32mm, material: coated_carbide }
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -12mm, parallels_top_z: -20mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 5mm, cut_direction: climb }
  step "Drill & Orbital CSK" {
    drill       { tool: d9,     at: [(-20mm, 0mm), (20mm, 0mm)], z_top: 0mm, depth: 15mm, peck: 3.5mm, speed: 490 rpm, feed: 55 mm/min, coolant: flood }
    countersink { tool: csk_10, at: [(-20mm, 0mm), (20mm, 0mm)], z_top: 0mm, hole_dia: 9.0mm, csk_dia: 16.5mm, tip_offset: 0.5mm, max_step: 1.3mm, speed: 2200 rpm, feed: 240 mm/min, coolant: flood }
  }
}
"#;
    let res2 = compile_program_full(orbital_src, Some("fanuc_mill"), None, Some(1002), Some(true), Some("high"));
    let errs2: Vec<_> = res2.validation.diagnostics.iter().filter(|d| d.severity == Severity::Error).collect();
    assert!(errs2.is_empty(), "Orbital csk_dia + max_step errors: {errs2:#?}");
    let nc2 = setup1_gcode(&res2);
    assert!(nc2.contains("G03"), "Climb orbital countersink must emit G03 circular interpolation!\n{nc2}");
    // 3.75mm bevel / 1.3mm max_step = 3 passes: Z-1.75, Z-3., Z-4.25
    assert!(nc2.contains("Z-1.75") && nc2.contains("Z-3.") && nc2.contains("Z-4.25"), "Expected 3 axial passes Z-1.75, Z-3., Z-4.25:\n{nc2}");
    assert!(res2.simulation.as_ref().unwrap().collisions.is_empty());
    let gcv2 = res2.gcode_verification.as_ref().unwrap();
    assert!(gcv2.ok, "G-code verify failed: {:#?}", gcv2.issues);
    assert!(gcv2.gouges.is_empty(), "Part gouges: {:#?}", gcv2.gouges);
}

#[test]
fn helical_bore_and_circle_mill_rough_plus_finish_and_solid_stock_work_cleanly() {
    // Test helical `circle_mill` into solid stock (multi-ring rough + finish pass with wear comp)
    // AND legacy single-point `bore_head` canned cycle compatibility.
    let src = r#"clearnc v1
program "Helical_Bore_And_CircleMill" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6"
}
stock { form: block, size: (140mm, 80mm, 25mm) }
tools {
  tool em_6   { pocket: 1, type: flat_end_mill, dia: 6mm,  flutes: 3, flute_len: 18mm, reach: 24mm, center_cutting: true, comp_mode: wear, material: coated_carbide }
  tool d95    { pocket: 2, type: twist_drill,   dia: 9.5mm, max_depth: 30mm, reach: 35mm }
  tool bh_10  { pocket: 3, type: bore_head,     dia: 10mm, reach: 35mm }
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -16mm, parallels_top_z: -25mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 35mm, clearance_z: 5mm, cut_direction: climb }
  step "Helical circle_mill into solid stock (Ø16mm with Ø6mm EM -> multi-ring rough + finish)" {
    circle_mill { tool: em_6, at: [(-35mm, 0mm)], dia: 16.0mm, z_top: 0mm, z_bottom: -10.0mm, step_down: 1.5mm, step_over: 40%, leave_wall: 0.2mm, finish_pass: true, finish_step_down: 5.0mm, finish_feed: 600 mm/min, comp_mode: wear, speed: 8000 rpm, feed: 900 mm/min, coolant: flood }
  }
  step "Legacy bore_head single-point bore" {
    drill { tool: d95,   at: [(35mm, 0mm)], z_top: 0mm, depth: 15mm, peck: 5mm, speed: 3000 rpm, feed: 300 mm/min, coolant: flood }
    bore  { tool: bh_10, at: [(35mm, 0mm)], z_top: 0mm, depth: 12mm, speed: 1800 rpm, feed: 180 mm/min, coolant: flood }
  }
}
"#;
    let res = compile_program_full(src, Some("fanuc_mill"), None, Some(1003), Some(true), Some("high"));
    let errs: Vec<_> = res.validation.diagnostics.iter().filter(|d| d.severity == Severity::Error).collect();
    assert!(errs.is_empty(), "Unexpected errors:\n{errs:#?}");
    assert!(res.simulation.as_ref().unwrap().collisions.is_empty(), "Unexpected collisions: {:#?}", res.simulation.as_ref().unwrap().collisions);
    let gcv = res.gcode_verification.as_ref().unwrap();
    assert!(gcv.ok, "G-code verify failed: {:#?}", gcv.issues);
    assert!(gcv.gouges.is_empty(), "Gouge verify failed: {:#?}", gcv.gouges);

    let nc = setup1_gcode(&res);
    assert!(nc.contains("G03") && nc.contains("G41") && nc.contains("G40"), "Helical circle_mill finish pass must emit G03 + G41/G40:\n{nc}");
    assert!(nc.contains("G81"), "Legacy bore_head bore must still emit G81 canned cycle:\n{nc}");
}

#[test]
fn multistage_profile_outside_step_over_roughs_both_stage_1a_and_stage_1b() {
    let src = r#"clearnc v1
program "MultiStage_ProfileOutside_StepOver" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (250mm, 125mm, 25mm) }
tools {
  tool face_50  { pocket: 1, type: face_mill,     dia: 50mm, flutes: 5, reach: 40mm, holder_dia: 50mm, max_step_over: 60%, material: indexable_carbide }
  tool rough_12 { pocket: 2, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 26mm, reach: 34mm, holder_dia: 40mm, center_cutting: true, comp_mode: wear, material: coated_carbide }
}
contour outer_profile {
  rect center: (0mm, 0mm), size: (225mm, 100mm), corner_rad: 8mm
}
setup "Op 1" (axis: +Z) {
  workholding {
    type:            strap_clamps
    clamp_clearance: 3.0mm
    blend_overlap:   4.0mm
    stages: [
      stage(
        name: "1A End Clamps",
        keep_out: [
          clamp(name: "end_c", center: (125mm, 0mm), size: (60mm, 40mm), z_top: 15mm, mirror: [x])
        ]
      ),
      stage(
        name: "1B Side Clamps",
        keep_out: [
          clamp(name: "side_c", center: (0mm, 62.5mm), size: (44mm, 50mm), z_top: 15mm, mirror: [y])
        ]
      )
    ]
  }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 35mm, clearance_z: 5mm, cut_direction: climb }
  step "Face top" {
    face_mill { tool: face_50, from_z: 2.0mm, to_z: 0mm, step_down: 1.0mm, step_over: 55%, speed: 600 rpm, feed: 260 mm/min, coolant: flood }
  }
  step "Single-op radial roughing + unbroken finish" {
    profile_outside { tool: rough_12, contour: outer_profile, z_top: 0mm, z_bottom: -10mm, step_down: 3.5mm, step_over: 3.0mm, leave_wall: 0.25mm, comp_mode: wear, lead_in: arc(rad: 4mm), speed: 1840 rpm, feed: 350 mm/min, coolant: flood }
    profile_outside { tool: rough_12, contour: outer_profile, z_top: 0mm, z_bottom: -10mm, step_down: 10mm, comp_mode: wear, lead_in: arc(rad: 4mm), speed: 1850 rpm, feed: 380 mm/min, coolant: flood }
  }
}
"#;
    let res = compile_program_full(src, Some("mitsubishi_m80"), None, Some(1004), Some(true), Some("high"));
    let errs: Vec<_> = res.validation.diagnostics.iter().filter(|d| d.severity == Severity::Error).collect();
    assert!(errs.is_empty(), "Unexpected errors:\n{errs:#?}");
    assert!(res.simulation.as_ref().unwrap().collisions.is_empty(), "Unexpected collisions: {:#?}", res.simulation.as_ref().unwrap().collisions);
    let gcv = res.gcode_verification.as_ref().unwrap();
    assert!(gcv.ok, "G-code verify failed: {:#?}", gcv.issues);
    assert!(gcv.gouges.is_empty(), "Gouge verify failed: {:#?}", gcv.gouges);

    let nc = setup1_gcode(&res);
    let swap_pos = nc.find("M00 (CLAMP SWAP").expect("missing M00 clamp swap");
    let stage1a_nc = &nc[..swap_pos];
    let stage1b_nc = &nc[swap_pos..];

    // Part half-X = 112.5mm, stock half-X = 125mm (12.5mm radial allowance), tool r = 6mm, leave_wall = 0.25mm.
    // Final rough pass X = ±(112.5 + 6.25) = ±118.75mm; radial step_over = 3.0mm -> intermediate passes at ±121.75, ±124.75, ±127.75!
    // Part half-Y = 50mm, stock half-Y = 62.5mm -> Stage 1A clears ±Y walls at Y = ±56.25, ±59.25, ±62.25, ±65.25!
    assert!(
        (stage1a_nc.contains("Y59.25") || stage1a_nc.contains("Y-59.25"))
            && (stage1a_nc.contains("Y62.25") || stage1a_nc.contains("Y-62.25")),
        "Stage 1A must emit multi-pass radial roughing along ±Y walls"
    );
    assert!(
        (stage1b_nc.contains("X121.75") || stage1b_nc.contains("X-121.75"))
            && (stage1b_nc.contains("X124.75") || stage1b_nc.contains("X-124.75")),
        "Stage 1B must ALSO emit full multi-pass radial roughing along ±X ends (bug fix verified!)"
    );
}

#[test]
fn multistage_orbital_countersink_routes_per_hole_and_validator_catches_invalid_geometry() {
    // 1. Orbital countersink across holes where end holes sit under Stage 1A clamps -> must split per-hole!
    let ms_csk = r#"clearnc v1
program "MultiStage_Orbital_CSK_Routing" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (300mm, 120mm, 25mm) }
tools {
  tool face_50  { pocket: 1, type: face_mill,    dia: 50mm,  flutes: 5, reach: 40mm, holder_dia: 50mm, max_step_over: 60%, material: indexable_carbide }
  tool spot_6   { pocket: 2, type: spot_drill,   dia: 6mm,   angle: 90deg, max_depth: 15mm, reach: 30mm, holder_dia: 32mm, material: coated_carbide }
  tool drill_65 { pocket: 3, type: twist_drill,  dia: 6.5mm, max_depth: 30mm, reach: 40mm, holder_dia: 36mm, material: hss_co }
  tool csk_10   { pocket: 4, type: chamfer_mill, dia: 10mm,  angle: 90deg, tip_rad: 0mm, reach: 32mm, holder_dia: 36mm, material: coated_carbide }
}
points all_holes {
  (-115mm, 0mm),
  (   0mm, 0mm),
  ( 115mm, 0mm)
}
setup "Op 1" (axis: +Z) {
  workholding {
    type:            strap_clamps
    clamp_clearance: 3.0mm
    blend_overlap:   4.0mm
    stages: [
      stage(name: "1A Ends", keep_out: [clamp(name: "end", center: (130mm, 0mm), size: (60mm, 44mm), z_top: 15mm, mirror: [x])]),
      stage(name: "1B Sides", keep_out: [clamp(name: "side", center: (0mm, 60mm), size: (44mm, 40mm), z_top: 15mm, mirror: [y])])
    ]
  }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 35mm, clearance_z: 5mm, cut_direction: climb }
  step "Face" {
    face_mill { tool: face_50, from_z: 2mm, to_z: 0mm, step_down: 1mm, step_over: 55%, speed: 600 rpm, feed: 260 mm/min, coolant: flood }
  }
  step "Spot, Drill & Orbital CSK" {
    drill       { tool: spot_6,   at: all_holes, z_top: 0mm, depth: 2.0mm, depth_ref: tip, speed: 2200 rpm, feed: 110 mm/min, coolant: flood }
    drill       { tool: drill_65, at: all_holes, z_top: 0mm, depth: 18mm, depth_ref: full_dia, peck: 2.6mm, speed: 680 rpm, feed: 55 mm/min, coolant: flood }
    countersink { tool: csk_10,   at: all_holes, z_top: 0mm, hole_dia: 6.5mm, dia: 12.6mm, tip_offset: 0.5mm, passes: 2, speed: 2600 rpm, feed: 280 mm/min, coolant: flood }
  }
}
"#;
    let res = compile_program_full(ms_csk, Some("mitsubishi_m80"), None, Some(1005), Some(true), Some("high"));
    let errs: Vec<_> = res.validation.diagnostics.iter().filter(|d| d.severity == Severity::Error).collect();
    assert!(errs.is_empty(), "Multi-stage orbital CSK errors:\n{errs:#?}");
    assert!(res.simulation.as_ref().unwrap().collisions.is_empty(), "Collisions: {:#?}", res.simulation.as_ref().unwrap().collisions);
    assert!(res.gcode_verification.as_ref().unwrap().ok);
    let nc = setup1_gcode(&res);
    let swap_pos = nc.find("M00 (CLAMP SWAP").expect("missing M00 swap");
    let stage1a = &nc[..swap_pos];
    let stage1b = &nc[swap_pos..];
    assert!(stage1a.contains("X0. Y0."), "Center hole must countersink in Stage 1A");
    assert!(!stage1a.contains("X115.") && !stage1a.contains("X-115."), "End holes under clamps must NOT run in Stage 1A");
    assert!(stage1b.contains("X115.") && stage1b.contains("X-115."), "End holes must route to Stage 1B after clamp swap & facing");

    // 2. Validator must reject helical bore where dia <= tool.dia and orbital CSK exceeding bevel capacity
    let bad_src = r#"clearnc v1
program "Bad_Helical_And_CSK" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6"
}
stock { form: block, size: (100mm, 80mm, 20mm) }
tools {
  tool em_10  { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 20mm, reach: 30mm, center_cutting: true }
  tool csk_10 { pocket: 2, type: chamfer_mill,  dia: 10mm, angle: 90deg, tip_rad: 0mm, reach: 30mm }
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -12mm, parallels_top_z: -20mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 5mm, cut_direction: climb }
  step "Bad ops" {
    bore        { tool: em_10,  at: [(0mm, 0mm)], dia: 10.0mm, z_top: 0mm, z_bottom: -8mm, step_down: 1mm, speed: 6000 rpm, feed: 600 mm/min, coolant: flood }
    countersink { tool: csk_10, at: [(20mm, 0mm)], z_top: 0mm, hole_dia: 6.0mm, dia: 20.0mm, speed: 3000 rpm, feed: 300 mm/min, coolant: flood }
  }
}
"#;
    let bad_res = compile_program_full(bad_src, Some("fanuc_mill"), None, Some(1006), Some(true), Some("low"));
    assert!(!bad_res.ok, "Invalid helical bore and oversize countersink must be rejected");
    assert!(
        bad_res.validation.diagnostics.iter().any(|d| d.rule == "mill_bore_tool_too_large"),
        "Expected mill_bore_tool_too_large error, got: {:#?}",
        bad_res.validation.diagnostics
    );
    assert!(
        bad_res.validation.diagnostics.iter().any(|d| d.rule == "mill_chamfer_exceeds_bevel"),
        "Expected mill_chamfer_exceeds_bevel error, got: {:#?}",
        bad_res.validation.diagnostics
    );
}
