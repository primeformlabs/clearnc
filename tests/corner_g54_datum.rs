use clearnc::{
    certify_program, compile_program_full, validate_source, CertifyExecOptions, CertifyRequest,
    CompiledGcode, Severity,
};

fn nc_for<'a>(gcode: &'a CompiledGcode, key: &str) -> &'a str {
    match gcode {
        CompiledGcode::Setups(map) => map
            .get(key)
            .map(String::as_str)
            .unwrap_or_else(|| panic!("missing G-code key '{key}'")),
        CompiledGcode::Single(s) => s.as_str(),
    }
}

fn certify_default(src: &str, controller: &str) -> clearnc::CertificationReport {
    certify_program(
        &CertifyRequest {
            source: src.to_string(),
            controller: Some(controller.to_string()),
            tooling_map: None,
            tool_offsets: None,
            program_number: Some(4100),
            optimize_tool_changes: Some(true),
            resolution: Some("standard".into()),
            mill3_post: None,
            lathe_post: None,
            has_probe: Some(false),
            pickup_mode: Some("manual".into()),
            gcode_override: None,
        },
        &CertifyExecOptions::default(),
    )
}

#[test]
fn op1_front_left_corner_rough_visual_compiles_simulates_verifies_and_certifies() {
    let make_src = |rough_visual: bool| -> String {
        let pickup_clause = if rough_visual {
            "pickup: rough_visual\n    visual_margin: 3.0mm"
        } else {
            ""
        };
        format!(
            r#"
clearnc v1
program "Op1_Corner_G54" {{
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
  author: engineer
}}

stock {{
  form: block
  size: (140mm, 100mm, 25mm)
}}

tools {{
  tool fm50 {{ pocket: 1, type: face_mill, dia: 50mm, flutes: 5, reach: 45mm }}
  tool em12 {{ pocket: 2, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 30mm, reach: 45mm, center_cutting: true }}
  tool dr8  {{ pocket: 3, type: twist_drill, dia: 8mm, max_depth: 50mm, reach: 65mm }}
}}

contour outer_profile {{
  rect center: (0mm, 0mm), size: (110mm, 70mm), corner_rad: 6mm
}}

contour center_pocket {{
  rect center: (0mm, 0mm), size: (44mm, 28mm), corner_rad: 8mm
}}

setup "Op 1 - Front-Left Corner Rough Visual" (axis: +Z) {{
  workholding {{
    type: vise
    jaw_top_z: -19mm
    parallels_top_z: -24mm
  }}
  datum {{
    work_offset: "G54"
    x_zero: stock_left
    y_zero: stock_front
    {pickup_clause}
    z_zero: stock_top
  }}
  safety {{
    retract_z: 30mm
    clearance_z: 2mm
    cut_direction: climb
  }}

  step "Face Top" {{
    face_mill {{
      tool: fm50
      from_z: 1.0mm
      to_z: 0mm
      step_down: 1.0mm
      step_over: 65%
      speed: 3200 rpm
      feed: 1200 mm/min
      coolant: flood
    }}
  }}

  step "Outer Profile" {{
    profile_outside {{
      tool: em12
      contour: outer_profile
      z_top: 0mm
      z_bottom: -10mm
      step_down: 5mm
      leave_wall: 0.3mm
      speed: 5500 rpm
      feed: 1100 mm/min
      coolant: flood
    }}
    profile_outside {{
      tool: em12
      contour: outer_profile
      z_top: 0mm
      z_bottom: -10mm
      step_down: 10mm
      leave_wall: 0mm
      speed: 6000 rpm
      feed: 900 mm/min
      coolant: flood
    }}
  }}

  step "Center Pocket" {{
    pocket {{
      tool: em12
      boundary: center_pocket
      z_top: 0mm
      z_bottom: -6mm
      step_down: 3mm
      step_over: 45%
      speed: 5500 rpm
      feed: 1000 mm/min
      coolant: flood
    }}
  }}

  step "Center Drill" {{
    drill {{
      tool: dr8
      at: (0mm, 0mm)
      z_top: -6mm
      depth: 10mm
      peck: 4mm
      speed: 3200 rpm
      feed: 320 mm/min
      coolant: flood
    }}
  }}
}}
"#
        )
    };

    let src_rv = make_src(true);
    let res = compile_program_full(&src_rv, Some("fanuc_mill"), None, Some(4100), Some(true), Some("standard"));

    let errors: Vec<_> = res
        .validation
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Error)
        .map(|d| format!("{} [{}]: {}", d.code, d.rule, d.message))
        .collect();
    assert!(errors.is_empty(), "Expected 0 errors, got:\n{}", errors.join("\n"));
    assert!(res.ok, "CompileResult.ok must be true");

    // 1. Verify emitted G-code coordinates sit in positive +X/+Y corner frame ([0..140] x [0..100])
    let gcode = res.gcode.as_ref().expect("compiled gcode");
    let nc1 = nc_for(gcode, "setup_1");
    // Center drill at internal (0, 0) must sit at X70. Y50. in front-left corner G54!
    assert!(
        nc1.contains("X70. Y50."),
        "Center hole (0, 0) must shift to X70. Y50. in front-left G54 frame:\n{nc1}"
    );
    // Rough visual header & M00 checklist instructions must be present
    assert!(
        nc1.contains("ROUGH VISUAL CORNER PICKUP")
            && nc1.contains("+/-3.0MM")
            && nc1.contains("FRONT-LEFT RAW CORNER")
            && nc1.contains("G54 X0 Y0")
            && nc1.contains("NO EDGE FINDER REQUIRED"),
        "Missing crystal-clear rough visual corner pickup instructions in NC header/M00:\n{nc1}"
    );
    assert!(
        nc1.contains("M00 (ROUGH VISUAL CORNER PICKUP"),
        "Expected start-of-setup M00 rough visual checklist pause:\n{nc1}"
    );

    // 2. Verify rough visual outer-roughing approach starts at least visual_margin (3.0mm)
    //    farther outside nominal raw stock than standard mode!
    let plan_rv = res.motion_plan.as_ref().expect("motion plan");
    let outer_moves_rv: Vec<(f64, f64)> = plan_rv.setups[0]
        .moves
        .iter()
        .filter(|m| m.op_kind == "profile_outside" && matches!(m.kind.as_str(), "linear" | "arc_cw" | "arc_ccw"))
        .filter_map(|m| Some((m.x?, m.y?)))
        .collect();
    let max_x_rv = outer_moves_rv.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
    let min_x_rv = outer_moves_rv.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
    let max_y_rv = outer_moves_rv.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max);
    let min_y_rv = outer_moves_rv.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
    // Nominal stock X is [0, 140], cutter radius = 6.0mm, visual_margin = 3.0mm ->
    // cutter center on outermost roughing approach must reach >= 140 + 3 + 6 = 149mm and <= 0 - 3 - 6 = -9mm!
    assert!(
        max_x_rv >= 148.9 && min_x_rv <= -8.9,
        "Rough visual outer roughing X [{min_x_rv:.2}, {max_x_rv:.2}] must approach >= 3.0mm outside nominal stock [0, 140] (+tool_r=6mm)"
    );
    assert!(
        max_y_rv >= 108.9 && min_y_rv <= -8.9,
        "Rough visual outer roughing Y [{min_y_rv:.2}, {max_y_rv:.2}] must approach >= 3.0mm outside nominal stock [0, 100] (+tool_r=6mm)"
    );

    // Compare against standard (non-rough-visual) front_left corner: outer roughing should be tighter
    let res_std = compile_program_full(&make_src(false), Some("fanuc_mill"), None, Some(4100), Some(true), Some("standard"));
    assert!(res_std.ok);
    let max_x_std = res_std.motion_plan.as_ref().unwrap().setups[0]
        .moves
        .iter()
        .filter(|m| m.op_kind == "profile_outside" && matches!(m.kind.as_str(), "linear" | "arc_cw" | "arc_ccw"))
        .filter_map(|m| m.x)
        .fold(f64::NEG_INFINITY, f64::max);
    assert!(
        max_x_rv > max_x_std + 2.5,
        "Rough visual outermost pass X ({max_x_rv:.2}) must extend beyond standard ({max_x_std:.2}) by visual_margin"
    );

    // 3. Verify simulation bounds, datum markers, referencing plan, and 0 collisions
    let sim = res.simulation.as_ref().expect("simulation");
    assert!(
        sim.collisions.is_empty(),
        "Expected 0 simulation collisions, got:\n{:#?}",
        sim.collisions
    );
    let ms = sim.setups[0].mill.as_ref().expect("mill sim");
    assert!((ms.stock_min[0] - 0.0).abs() < 1e-3 && (ms.stock_max[0] - 140.0).abs() < 1e-3);
    assert!((ms.stock_min[1] - 0.0).abs() < 1e-3 && (ms.stock_max[1] - 100.0).abs() < 1e-3);
    let ref_plan = sim.setups[0].referencing.as_ref().expect("referencing plan");
    assert_eq!(ref_plan.pickup_mode, "rough_visual");
    assert!(
        ms.datum_markers
            .iter()
            .any(|m| m.kind == "rough_visual_corner" && m.x.abs() < 1e-3 && m.y.abs() < 1e-3),
        "Expected rough_visual_corner datum marker at (0, 0)"
    );

    // 4. Verify G-code replay, 0 gouges, and Plan vs G-Code Compare matched === true (0.000mm deviation)
    let gcv = res.gcode_verification.as_ref().expect("gcode_verification");
    assert!(gcv.ok, "G-code verification failed:\n{:#?}", gcv.issues);
    assert!(gcv.gouges.is_empty(), "Expected 0 gouges, got:\n{:#?}", gcv.gouges);
    let cmp = gcv.compare.as_ref().expect("compare summary");
    assert!(cmp.matched, "Plan vs G-Code Compare must match:\n{cmp:#?}");
    assert!(
        cmp.max_deviation_mm <= 0.001,
        "Expected 0.000mm deviation, got {:.4}mm",
        cmp.max_deviation_mm
    );

    // 5. Verify Formal Safety Gate certifies 100% cleanly
    let cert = certify_default(&src_rv, "fanuc_mill");
    assert!(cert.ok, "Formal certification failed:\n{:#?}", cert.failures);
    assert_eq!(cert.status, "certified");
}

#[test]
fn op1_front_left_and_op2_rear_left_finished_wall_corner_g55_verify_and_certify() {
    let src = r#"
clearnc v1
program "TwoSetup_Corner_G54_G55" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
  author: engineer
}

stock {
  form: block
  size: (130mm, 90mm, 28mm)
}

tools {
  tool fm50 { pocket: 1, type: face_mill, dia: 50mm, flutes: 5, reach: 45mm }
  tool em10 { pocket: 2, type: flat_end_mill, dia: 10mm, flutes: 4, flute_len: 30mm, reach: 45mm, center_cutting: true }
  tool dr6  { pocket: 3, type: twist_drill, dia: 6mm, max_depth: 45mm, reach: 60mm }
}

contour outer_profile {
  rect center: (0mm, 0mm), size: (100mm, 64mm), corner_rad: 5mm
}

contour op1_pocket {
  rect center: (0mm, 0mm), size: (40mm, 24mm), corner_rad: 6mm
}

contour op2_pocket {
  rect center: (10mm, 0mm), size: (30mm, 20mm), corner_rad: 6mm
}

setup "Op 1 - Front-Left Raw Corner G54" (axis: +Z) {
  workholding {
    type: vise
    jaw_top_z: -21mm
    parallels_top_z: -27mm
  }
  datum {
    work_offset: "G54"
    corner: front_left
    pickup: rough_visual
    visual_margin: 3.0mm
    z_zero: finished_top_face
  }
  safety {
    retract_z: 30mm
    clearance_z: 2mm
    cut_direction: climb
  }

  step "Face Op 1" {
    face_mill {
      tool: fm50
      from_z: 1.0mm
      to_z: 0mm
      step_down: 1.0mm
      step_over: 65%
      speed: 3200 rpm
      feed: 1200 mm/min
      coolant: flood
    }
  }

  step "Profile Finished Outer Walls" {
    profile_outside {
      tool: em10
      contour: outer_profile
      z_top: 0mm
      z_bottom: -18.5mm
      step_down: 4.5mm
      leave_wall: 0mm
      speed: 6000 rpm
      feed: 950 mm/min
      coolant: flood
    }
  }

  step "Op 1 Pocket" {
    pocket {
      tool: em10
      boundary: op1_pocket
      z_top: 0mm
      z_bottom: -6mm
      step_down: 3mm
      step_over: 45%
      speed: 6000 rpm
      feed: 950 mm/min
      coolant: flood
    }
  }

  step "Through Holes" {
    drill {
      tool: dr6
      at: [(-35mm, 0mm), (35mm, 0mm)]
      z_top: 0mm
      depth: 19mm
      peck: 4mm
      speed: 4000 rpm
      feed: 350 mm/min
      coolant: flood
    }
  }
}

setup "Op 2 - Rear-Left Finished Wall Corner G55" (axis: -Z) {
  workholding {
    type: vise
    from_setup: 1
    flip: flip_front_to_back
    jaw_top_z: -8mm
    parallels_top_z: -18mm
  }
  datum {
    work_offset: "G55"
    part_thickness: 18mm
    x_zero: part_left
    y_zero: part_rear
    z_zero: finished_top_face
  }
  safety {
    retract_z: 30mm
    clearance_z: 2mm
    cut_direction: climb
  }

  step "Face Carrier Tab" {
    face_mill {
      tool: fm50
      from_z: 5.0mm
      to_z: 0mm
      step_down: 2.5mm
      step_over: 65%
      speed: 3200 rpm
      feed: 1200 mm/min
      coolant: flood
    }
  }

  step "Op 2 Pocket" {
    pocket {
      tool: em10
      boundary: op2_pocket
      z_top: 0mm
      z_bottom: -5mm
      step_down: 2.5mm
      step_over: 45%
      speed: 6000 rpm
      feed: 950 mm/min
      coolant: flood
    }
  }

  step "Op 2 Center Bore Hole" {
    drill {
      tool: dr6
      at: (0mm, 0mm)
      z_top: 0mm
      depth: 8mm
      peck: 4mm
      speed: 4000 rpm
      feed: 350 mm/min
      coolant: flood
    }
  }
}
"#;

    let res = compile_program_full(src, Some("mitsubishi_m80"), None, Some(4200), Some(true), Some("standard"));

    let errors: Vec<_> = res
        .validation
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Error)
        .map(|d| format!("{} [{}]: {}", d.code, d.rule, d.message))
        .collect();
    assert!(errors.is_empty(), "Expected 0 errors, got:\n{}", errors.join("\n"));
    assert!(res.ok, "CompileResult.ok must be true");

    // Op 2 uses finished part walls (`part_left` + `part_rear`) -> ZERO CNC-M15 warnings!
    let m15_diags: Vec<_> = res
        .validation
        .diagnostics
        .iter()
        .filter(|d| d.code == "CNC-M15")
        .collect();
    assert!(
        m15_diags.is_empty(),
        "Expected 0 CNC-M15 diagnostics on generous Op 1 + finished-wall Op 2, got: {m15_diags:#?}"
    );

    // Verify Op 2 G55 coordinates: part is 100mm x 64mm -> `part_left` + `part_rear` puts
    // part center (0, 0) at X=+50.0, Y=-32.0 (so finished part spans X[0..100] x Y[-64..0])!
    let gcode = res.gcode.as_ref().expect("compiled gcode");
    let nc2 = nc_for(gcode, "setup_2");
    assert!(
        nc2.contains("G55") && nc2.contains("X50. Y-32."),
        "Op 2 center hole must sit at X50. Y-32. in G55 part_left/part_rear frame:\n{nc2}"
    );
    assert!(
        nc2.contains("2-EDGE CORNER PICKUP")
            && nc2.contains("FINISHED LEFT")
            && nc2.contains("FINISHED REAR")
            && nc2.contains("G55"),
        "Op 2 G-code header must describe exact 2-edge finished-wall corner pickup:\n{nc2}"
    );

    // Verify simulation has 0 collisions across BOTH Op 1 & Op 2
    let sim = res.simulation.as_ref().expect("simulation");
    assert!(
        sim.collisions.is_empty(),
        "Expected 0 collisions across Op 1 + Op 2, got:\n{:#?}",
        sim.collisions
    );
    assert_eq!(sim.setups.len(), 2);
    let ms1 = sim.setups[0].mill.as_ref().unwrap();
    assert!((ms1.stock_min[0] - 0.0).abs() < 1e-3 && (ms1.stock_max[0] - 130.0).abs() < 1e-3);
    assert!((ms1.stock_min[1] - 0.0).abs() < 1e-3 && (ms1.stock_max[1] - 90.0).abs() < 1e-3);

    // Op 2 raw stock is 130x90 shifted by (+50, -32) -> X[-15..115], Y[-77..13]
    let ms2 = sim.setups[1].mill.as_ref().unwrap();
    assert!((ms2.stock_min[0] - (-15.0)).abs() < 1e-3 && (ms2.stock_max[0] - 115.0).abs() < 1e-3);
    assert!((ms2.stock_min[1] - (-77.0)).abs() < 1e-3 && (ms2.stock_max[1] - 13.0).abs() < 1e-3);

    // Verify G-code verification, 0 gouges, and Plan vs G-Code Compare
    let gcv = res.gcode_verification.as_ref().expect("gcode_verification");
    assert!(gcv.ok, "G-code verification failed:\n{:#?}", gcv.issues);
    assert!(gcv.gouges.is_empty(), "Expected 0 gouges, got:\n{:#?}", gcv.gouges);
    let cmp = gcv.compare.as_ref().expect("compare summary");
    assert!(cmp.matched, "Plan vs G-Code Compare must match:\n{cmp:#?}");
    assert!(cmp.max_deviation_mm <= 0.001);

    // Formal certification gate
    let cert = certify_default(src, "mitsubishi_m80");
    assert!(cert.ok, "Formal certification failed:\n{:#?}", cert.failures);
    assert_eq!(cert.status, "certified");
}

#[test]
fn rough_visual_on_tight_stock_triggers_cnc_m15_error() {
    // Stock 104x84 vs part 100x80 => only +2.0mm stock allowance per side.
    // `pickup: rough_visual, visual_margin: 5mm` requires >= 7.0mm per side => CNC-M15 ERROR!
    let src = r#"
clearnc v1
program "Tight_Rough_Visual" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
  author: engineer
}

stock {
  form: block
  size: (104mm, 84mm, 20mm)
}

tools {
  tool em10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 4, flute_len: 30mm, reach: 45mm, center_cutting: true }
}

contour outer_profile {
  rect center: (0mm, 0mm), size: (100mm, 80mm), corner_rad: 5mm
}

setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -15mm }
  datum {
    work_offset: "G54"
    corner: front_left
    pickup: rough_visual
    visual_margin: 5mm
    z_zero: stock_top
  }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }

  step "Outer" {
    profile_outside {
      tool: em10
      contour: outer_profile
      z_top: 0mm
      z_bottom: -10mm
      step_down: 5mm
      speed: 6000 rpm
      feed: 900 mm/min
      coolant: flood
    }
  }
}
"#;

    let (report, _) = validate_source(src);
    assert!(!report.ok(), "Tight stock with rough_visual must fail validation");
    let m15_err = report
        .diagnostics
        .iter()
        .find(|d| d.code == "CNC-M15" && d.severity == Severity::Error && d.rule == "rough_visual_insufficient_stock");
    assert!(
        m15_err.is_some(),
        "Expected CNC-M15 rough_visual_insufficient_stock error, got:\n{:#?}",
        report.diagnostics
    );
}

#[test]
fn raw_corner_zero_on_tight_stock_emits_cnc_m15_warning_and_compiles_cleanly() {
    // Stock 103x83 vs part 100x80 => +1.5mm allowance per side (< 3.0mm) without rough_visual or xy_from_datum.
    // Must emit an advisory CNC-M15 WARNING (NOT an error) and still compile, verify, and certify cleanly!
    let src = r#"
clearnc v1
program "Tight_Raw_Corner_Advisory" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
  author: engineer
}

stock {
  form: block
  size: (103mm, 83mm, 20mm)
}

tools {
  tool em10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 4, flute_len: 30mm, reach: 45mm, center_cutting: true }
}

contour outer_profile {
  rect center: (0mm, 0mm), size: (100mm, 80mm), corner_rad: 5mm
}

setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -15mm }
  datum {
    work_offset: "G54"
    corner: front_left
    z_zero: stock_top
  }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }

  step "Outer" {
    profile_outside {
      tool: em10
      contour: outer_profile
      z_top: 0mm
      z_bottom: -10mm
      step_down: 5mm
      speed: 6000 rpm
      feed: 900 mm/min
      coolant: flood
    }
  }
}
"#;

    let res = compile_program_full(src, Some("fanuc_mill"), None, Some(4300), Some(true), Some("standard"));
    assert!(res.ok, "Advisory CNC-M15 warning must NOT block compilation: {:?}", res.validation.diagnostics);
    let errors: Vec<_> = res
        .validation
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Error)
        .collect();
    assert!(errors.is_empty(), "Expected 0 errors, got: {errors:#?}");
    let warn = res.validation.diagnostics.iter().find(|d| {
        d.code == "CNC-M15"
            && d.severity == Severity::Warning
            && d.rule == "raw_corner_tight_stock_allowance"
    });
    assert!(
        warn.is_some(),
        "Expected CNC-M15 raw_corner_tight_stock_allowance warning, got:\n{:#?}",
        res.validation.diagnostics
    );

    let gcv = res.gcode_verification.as_ref().expect("gcode_verification");
    assert!(gcv.ok, "G-code verification failed:\n{:#?}", gcv.issues);
    assert!(gcv.compare.as_ref().unwrap().matched);
    let cert = certify_default(src, "fanuc_mill");
    assert!(cert.ok, "Formal certification failed:\n{:#?}", cert.failures);
}

#[test]
fn multistage_strap_clamps_with_rough_visual_front_left_corner_protects_clamps_and_certifies() {
    // 2-stage strap clamps with `corner: front_left` + `pickup: rough_visual, visual_margin: 3.0mm`.
    // Verifies that visual_margin is added to effective clamp clearance, clamps shift cleanly into
    // [0..200] x [0..140] corner frame, simulation has 0 collisions, compare matches, and certifier passes.
    let src = r#"
clearnc v1
program "Multistage_Corner_RoughVisual" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
  author: engineer
}

stock {
  form: block
  size: (200mm, 140mm, 25mm)
}

tools {
  tool fm50 { pocket: 1, type: face_mill, dia: 50mm, flutes: 5, reach: 45mm }
  tool em12 { pocket: 2, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 30mm, reach: 45mm, center_cutting: true }
  tool dr8  { pocket: 3, type: twist_drill, dia: 8mm, max_depth: 50mm, reach: 65mm }
}

contour outer_profile {
  rect center: (0mm, 0mm), size: (170mm, 110mm), corner_rad: 8mm
}

contour pocket_main {
  rect center: (0mm, 0mm), size: (60mm, 40mm), corner_rad: 8mm
}

setup "Op 1 - 2-Stage Clamps + Rough Visual Front-Left G54" (axis: +Z) {
  workholding {
    type: strap_clamps
    clamp_clearance: 3.0mm
    blend_overlap: 4.0mm
    stages: [
      stage(
        name: "1A",
        keep_out: [
          clamp(name: "end_clamp", edge: "+x", at: 0mm, width: 32mm, bite: 16mm, overhang: 35mm, z_top: 16mm, mirror: [x])
        ]
      ),
      stage(
        name: "1B",
        keep_out: [
          clamp(name: "side_clamp", edge: "+y", at: 0mm, width: 32mm, bite: 16mm, overhang: 35mm, z_top: 16mm, mirror: [y])
        ]
      )
    ]
  }
  datum {
    work_offset: "G54"
    corner: front_left
    pickup: rough_visual
    visual_margin: 3.0mm
    z_zero: stock_top
  }
  safety {
    retract_z: 35mm
    clearance_z: 2mm
    cut_direction: climb
  }

  step "Face Top" {
    face_mill {
      tool: fm50
      from_z: 1.0mm
      to_z: 0mm
      step_down: 1.0mm
      step_over: 65%
      speed: 3200 rpm
      feed: 1200 mm/min
      coolant: flood
    }
  }

  step "Center Pocket" {
    pocket {
      tool: em12
      boundary: pocket_main
      z_top: 0mm
      z_bottom: -6mm
      step_down: 3mm
      step_over: 45%
      speed: 5500 rpm
      feed: 1000 mm/min
      coolant: flood
    }
  }

  step "Mounting Holes" {
    drill {
      tool: dr8
      at: [(-55mm, 30mm), (55mm, 30mm), (-55mm, -30mm), (55mm, -30mm)]
      z_top: 0mm
      depth: 12mm
      peck: 4mm
      speed: 3200 rpm
      feed: 320 mm/min
      coolant: flood
    }
  }
}
"#;

    let res = compile_program_full(src, Some("mitsubishi_m80"), None, Some(4400), Some(true), Some("standard"));
    let errors: Vec<_> = res
        .validation
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Error)
        .map(|d| format!("{} [{}]: {}", d.code, d.rule, d.message))
        .collect();
    assert!(errors.is_empty(), "Expected 0 errors, got:\n{}", errors.join("\n"));
    assert!(res.ok);

    // Verify effective stage config added visual_margin (+3.0mm) to clamp_clearance (3.0 -> 6.0mm)
    let (_, expanded) = validate_source(src);
    let exp = expanded.expect("expanded program");
    let cfg = clearnc::workholding_stages::extract_stage_config_for_setup(&exp.setups[0])
        .expect("stage config");
    assert!(
        (cfg.clamp_clearance_mm - 6.0).abs() < 1e-6,
        "Expected effective clamp_clearance = 3.0 + 3.0 = 6.0mm, got {:.2}mm",
        cfg.clamp_clearance_mm
    );

    // Verify clamps in simulation shifted into [0..200] x [0..140] corner frame and 0 collisions
    let sim = res.simulation.as_ref().expect("simulation");
    assert!(sim.collisions.is_empty(), "Collisions:\n{:#?}", sim.collisions);
    let ms = sim.setups[0].mill.as_ref().expect("mill sim");
    assert_eq!(ms.clamps.len(), 4);
    // Clamps on +X/-X edges centered at Y=0 internal -> Y=70 in front-left corner frame!
    let end_clamps: Vec<_> = ms.clamps.iter().filter(|c| c.name.contains("end_clamp")).collect();
    assert_eq!(end_clamps.len(), 2);
    for c in end_clamps {
        let cy = 0.5 * (c.y_min + c.y_max);
        assert!((cy - 70.0).abs() < 0.1, "End clamp Y center should be 70.0mm, got {cy:.2}");
    }

    let gcv = res.gcode_verification.as_ref().expect("gcode_verification");
    assert!(gcv.ok, "G-code verification failed:\n{:#?}", gcv.issues);
    assert!(gcv.gouges.is_empty());
    assert!(gcv.compare.as_ref().unwrap().matched);

    let cert = certify_default(src, "mitsubishi_m80");
    assert!(cert.ok, "Formal certification failed:\n{:#?}", cert.failures);
    assert_eq!(cert.status, "certified");
}

#[test]
fn all_four_corner_shorthands_produce_exact_machine_coordinates() {
    // Stock 120 x 80 -> center hole at internal (0, 0) maps to:
    //   front_left  / bottom_left  -> (+60, +40)
    //   rear_left   / top_left     -> (+60, -40)
    //   front_right / bottom_right -> (-60, +40)
    //   rear_right  / top_right    -> (-60, -40)
    for (corner, expected_xy) in [
        ("front_left", "X60. Y40."),
        ("bottom_left", "X60. Y40."),
        ("rear_left", "X60. Y-40."),
        ("top_left", "X60. Y-40."),
        ("front_right", "X-60. Y40."),
        ("bottom_right", "X-60. Y40."),
        ("rear_right", "X-60. Y-40."),
        ("top_right", "X-60. Y-40."),
    ] {
        let src = format!(
            r#"
clearnc v1
program "Corner_{corner}" {{
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
  author: engineer
}}
stock {{ form: block, size: (120mm, 80mm, 20mm) }}
tools {{
  tool dr8 {{ pocket: 1, type: twist_drill, dia: 8mm, max_depth: 45mm, reach: 60mm }}
}}
setup "Op 1" (axis: +Z) {{
  workholding {{ type: vise, jaw_top_z: -15mm }}
  datum {{ work_offset: "G54", corner: {corner}, z_zero: stock_top }}
  safety {{ retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }}
  step "Center Hole" {{
    drill {{
      tool: dr8
      at: (0mm, 0mm)
      z_top: 0mm
      depth: 10mm
      peck: 4mm
      speed: 3200 rpm
      feed: 320 mm/min
      coolant: flood
    }}
  }}
}}
"#
        );
        let res = compile_program_full(&src, Some("fanuc_mill"), None, Some(4500), Some(true), Some("standard"));
        assert!(res.ok, "Corner '{corner}' failed: {:?}", res.validation.diagnostics);
        let nc = nc_for(res.gcode.as_ref().unwrap(), "setup_1");
        assert!(
            nc.contains(expected_xy),
            "Corner '{corner}' expected '{expected_xy}' in G-code:\n{nc}"
        );
        let gcv = res.gcode_verification.as_ref().unwrap();
        assert!(gcv.ok && gcv.compare.as_ref().unwrap().matched, "Corner '{corner}' compare failed");
    }
}

#[test]
fn rough_visual_margin_protects_single_stage_strap_clamp_and_op2_corner_shorthand_uses_part_walls() {
    // 1. Single-stage strap clamp clearance: clamp sits at X=[60..100], Y=[-15..15].
    //    Hole at X=58mm (2.0mm outside clamp) is clear without rough_visual, but inside
    //    `visual_margin: 3.0mm` => caught by CNC-M06 when `pickup: rough_visual` is active!
    let make_clamp_src = |rough_visual: bool| -> String {
        let rv = if rough_visual {
            "pickup: rough_visual\n    visual_margin: 3.0mm"
        } else {
            ""
        };
        format!(
            r#"
clearnc v1
program "SingleStageClampVisualMargin" {{
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
  author: engineer
}}
stock {{ form: block, size: (180mm, 120mm, 20mm) }}
tools {{
  tool dr6 {{ pocket: 1, type: twist_drill, dia: 6mm, max_depth: 40mm, reach: 55mm }}
}}
setup "Op 1" (axis: +Z) {{
  workholding {{
    type: strap_clamps
    keep_out: [
      clamp(name: "c_right", center: (80mm, 0mm), size: (40mm, 30mm), z_top: 15mm),
      clamp(name: "c_left",  center: (-80mm, 0mm), size: (40mm, 30mm), z_top: 15mm)
    ]
  }}
  datum {{
    work_offset: "G54"
    corner: front_left
    {rv}
    z_zero: stock_top
  }}
  safety {{ retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }}
  step "Near Clamp Hole" {{
    drill {{
      tool: dr6
      at: (58mm, 0mm)
      z_top: 0mm
      depth: 10mm
      peck: 4mm
      speed: 3500 rpm
      feed: 300 mm/min
      coolant: flood
    }}
  }}
}}
"#
        )
    };

    let (rep_std, _) = validate_source(&make_clamp_src(false));
    assert!(
        !rep_std.diagnostics.iter().any(|d| d.code == "CNC-M06"),
        "Standard mode should not flag hole 2mm outside clamp box: {:?}",
        rep_std.diagnostics
    );

    let (rep_rv, _) = validate_source(&make_clamp_src(true));
    assert!(
        rep_rv
            .diagnostics
            .iter()
            .any(|d| d.code == "CNC-M06" && d.severity == Severity::Error),
        "Rough visual mode (+3mm margin) must flag hole 2mm from clamp with CNC-M06: {:?}",
        rep_rv.diagnostics
    );

    // 2. Op 2 shorthand `corner: rear_left` (without explicit x_zero/y_zero) on a reduced Op 1 perimeter
    //    automatically uses finished part walls (`part_left` + `part_rear`)!
    let src_op2_short = r#"
clearnc v1
program "Op2_Corner_Shorthand" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
  author: engineer
}
stock { form: block, size: (130mm, 90mm, 28mm) }
tools {
  tool em10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 4, flute_len: 30mm, reach: 45mm, center_cutting: true }
  tool dr6  { pocket: 2, type: twist_drill, dia: 6mm, max_depth: 45mm, reach: 60mm }
}
contour outer_profile {
  rect center: (0mm, 0mm), size: (100mm, 64mm), corner_rad: 5mm
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -21mm, parallels_top_z: -27mm }
  datum { work_offset: "G54", corner: front_left, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "Outer" {
    profile_outside {
      tool: em10, contour: outer_profile, z_top: 0mm, z_bottom: -18.5mm, step_down: 4.5mm,
      speed: 6000 rpm, feed: 950 mm/min, coolant: flood
    }
  }
}
setup "Op 2" (axis: -Z) {
  workholding { type: vise, from_setup: 1, flip: flip_front_to_back, jaw_top_z: -8mm, parallels_top_z: -18mm }
  datum { work_offset: "G55", part_thickness: 18mm, corner: rear_left, z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "Center Hole" {
    drill { tool: dr6, at: (0mm, 0mm), z_top: 0mm, depth: 8mm, peck: 4mm, speed: 4000 rpm, feed: 350 mm/min, coolant: flood }
  }
}
"#;
    let res = compile_program_full(src_op2_short, Some("fanuc_mill"), None, Some(4600), Some(true), Some("standard"));
    assert!(res.ok, "Op 2 corner shorthand failed: {:?}", res.validation.diagnostics);
    let nc2 = nc_for(res.gcode.as_ref().unwrap(), "setup_2");
    assert!(
        nc2.contains("X50. Y-32."),
        "Op 2 `corner: rear_left` must automatically reference finished part walls (100x64 -> center at X50. Y-32.):\n{nc2}"
    );
}

