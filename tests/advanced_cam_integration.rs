//! Combined End-to-End Integration Suite covering all 5 Advanced CAM features together:
//!   1. 2D Adaptive Clearing (`strategy: adaptive`, corner relief, floor micro-lift, RCT feed, open pockets)
//!   2. True Stock-Aware Rest Machining (`RestStock2D`, auto `from_tool`, corner-only peeling)
//!   3. Native Helical Thread Milling (`thread_mill`, metric & UNC, G41 wear comp, spring pass)
//!   4. Closed-Loop In-Process Probing & Wear Compensation (`verify_size: 0.015mm` shorthand & multi-controller)
//!   5. Intent-Only Auto-Parameters (`auto_params` physics coupling with `effective_pocket_ae_mm`, live Z, prior-pocket inheritance)

use clearnc::certify::{certify_program, CertifyExecOptions, CertifyRequest};
use clearnc::diagnostics::Severity;
use clearnc::{compile_program_with_pickup_mode, validate_source_for_controller, CompiledGcode};

fn gcode_text(gc: &CompiledGcode) -> String {
    match gc {
        CompiledGcode::Single(s) => s.clone(),
        CompiledGcode::Setups(m) => {
            let mut entries: Vec<(&String, &String)> = m.iter().collect();
            entries.sort_by(|a, b| a.0.cmp(b.0));
            entries
                .into_iter()
                .map(|(k, v)| format!("==={k}===\n{v}"))
                .collect::<Vec<_>>()
                .join("\n")
        }
    }
}

fn certify_both_engines(source: &str, controller: &str, pickup_mode: &str, has_probe: bool) {
    let req = CertifyRequest {
        source: source.to_string(),
        controller: Some(controller.to_string()),
        tooling_map: None,
        tool_offsets: None,
        program_number: Some(5001),
        optimize_tool_changes: Some(false),
        resolution: Some("standard".into()),
        mill3_post: None,
        lathe_post: None,
        has_probe: Some(has_probe),
        pickup_mode: Some(pickup_mode.to_string()),
        gcode_override: None,
    };
    let wasm_rep = certify_program(
        &req,
        &CertifyExecOptions {
            force_wasm_engine: true,
            ..Default::default()
        },
    );
    assert!(
        wasm_rep.ok,
        "WASM certification failed for {controller} ({pickup_mode}): {:?}",
        wasm_rep.failures
    );
    let def_rep = certify_program(&req, &CertifyExecOptions::default());
    assert!(
        def_rep.ok,
        "Default certification failed for {controller} ({pickup_mode}): {:?}",
        def_rep.failures
    );
}

#[test]
fn all_five_features_compose_in_one_intent_only_sus304_program() {
    let src = r#"clearnc v1
program "SUS304_All_Five_CAM_Features" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (140mm, 100mm, 22mm) }
tools {
  tool probe3d  { pocket: 1, type: touch_probe,   tip_dia: 6mm,  reach: 50mm }
  tool face_63  { pocket: 2, type: face_mill,     dia: 63mm,     flutes: 5, reach: 40mm, max_step_over: 70%, material: indexable_carbide }
  tool em_10    { pocket: 3, type: flat_end_mill, dia: 10mm,     flutes: 4, flute_len: 22mm, reach: 26mm, center_cutting: true, material: coated_carbide }
  tool em_4     { pocket: 4, type: flat_end_mill, dia: 4mm,      flutes: 4, flute_len: 12mm, reach: 14mm, center_cutting: true, material: coated_carbide }
  tool em_6_fin { pocket: 5, type: flat_end_mill, dia: 6mm,      flutes: 4, flute_len: 14mm, reach: 16mm, center_cutting: true, comp_mode: wear, material: coated_carbide }
  tool drill_85 { pocket: 6, type: twist_drill,   dia: 8.5mm,    max_depth: 25mm, depth_ref: full_dia, material: hss_co }
  tool tm_m10   { pocket: 7, type: thread_mill,   dia: 7.5mm,    flutes: 3, flute_len: 16mm, reach: 20mm, pitch: 1.5mm, form: single_point, material: coated_carbide }
}

contour main_cavity { rect center: (-18mm, 0mm), size: (64mm, 50mm), corner_rad: 3.5mm }
contour finish_bore { circle center: (36mm, 18mm), dia: 24mm }

setup "Op 1 - SUS304 Combined 5-Feature Intent Program" (axis: +Z) {
  workholding { type: vise, grip_z: 8mm, jaw_top_z: -14mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }

  step "Face top skin (intent-only)" {
    face_mill { tool: face_63, to_z: -0.5mm }
  }

  step "Adaptive rough main cavity (Feature 1 + 5)" {
    pocket {
      tool: em_10,
      boundary: main_cavity,
      depth: 6.0mm,
      strategy: adaptive,
      leave_wall: 0.25mm,
      leave_floor: 0.0mm
    }
  }

  step "Stock-aware rest corners without from_tool (Feature 2 + 5)" {
    rest_pocket {
      tool: em_4,
      boundary: main_cavity
    }
  }

  step "Adaptive rough & verify_size precision bore (Feature 1 + 4 + 5)" {
    pocket {
      tool: em_10,
      boundary: finish_bore,
      depth: 6.0mm,
      strategy: adaptive,
      leave_wall: 0.25mm,
      leave_floor: 0.0mm
    }
    profile_inside {
      tool: em_6_fin,
      contour: finish_bore,
      comp_mode: wear,
      verify_size: 0.015mm
    }
  }

  step "Pilot drill & intent-only helical M10x1.5 thread mill (Feature 3 + 5)" {
    drill { tool: drill_85, at: [(36mm, -20mm)], depth: 11.5mm }
    thread_mill {
      tool: tm_m10,
      at: [(36mm, -20mm)],
      spec: "M10x1.5",
      depth: 9.0mm
    }
  }
}
"#;

    let res = compile_program_with_pickup_mode(
        src,
        Some("fanuc_mill"),
        None,
        None,
        Some(false),
        Some("standard"),
        Some(true),
        Some("probe"),
    );

    assert!(
        res.ok,
        "Combined 5-feature SUS304 program failed compilation:\n{}",
        res.validation.format_human()
    );

    let errors: Vec<_> = res
        .validation
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Error)
        .collect();
    let warnings: Vec<_> = res
        .validation
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Warning)
        .collect();
    assert!(errors.is_empty(), "Expected 0 errors, got: {errors:?}");
    assert!(warnings.is_empty(), "Expected 0 warnings, got: {warnings:?}");

    // 1. Verify Feature 5 (Auto-Params) derived physics-coupled params for every op
    assert_eq!(
        res.auto_derived_ops.len(),
        7,
        "Expected all 7 intent-only ops to report auto-derived parameters, got: {:?}",
        res.auto_derived_ops
            .iter()
            .map(|o| (&o.op_kind, &o.summary))
            .collect::<Vec<_>>()
    );

    // Adaptive pocket should derive low-ae HEM step_over (12%) and HEM-coupled deep step_down
    let adaptive_op = res
        .auto_derived_ops
        .iter()
        .find(|o| o.op_kind == "pocket" && o.tool_name == "em_10")
        .expect("missing auto-derived adaptive pocket");
    assert!(
        adaptive_op
            .fields
            .iter()
            .any(|f| f.field == "step_over" && f.value == "12%"),
        "Expected 12% low-ae adaptive step_over in SUS304, got: {:?}",
        adaptive_op.fields
    );
    assert!(
        adaptive_op
            .fields
            .iter()
            .any(|f| f.field == "step_down" && f.reason.contains("HEM")),
        "Expected HEM-coupled step_down on adaptive pocket via effective_pocket_ae_mm, got: {:?}",
        adaptive_op.fields
    );

    // Rest pocket should inherit z_top (-0.5mm), z_bottom (-6.5mm from prior pocket's depth: 6mm), and from_tool (em_10)
    let rest_op = res
        .auto_derived_ops
        .iter()
        .find(|o| o.op_kind == "rest_pocket")
        .expect("missing auto-derived rest_pocket");
    assert!(
        rest_op
            .fields
            .iter()
            .any(|f| f.field == "from_tool" && f.value == "em_10"),
        "Expected rest_pocket to inherit from_tool=em_10, got: {:?}",
        rest_op.fields
    );
    assert!(
        rest_op
            .fields
            .iter()
            .any(|f| f.field == "z_bottom" && f.value == "-6.5mm"),
        "Expected rest_pocket to inherit z_bottom=-6.5mm from prior depth-based pocket, got: {:?}",
        rest_op.fields
    );

    // Thread mill should derive speed, feed, z_top, passes, spring_pass, and coolant
    let tm_op = res
        .auto_derived_ops
        .iter()
        .find(|o| o.op_kind == "thread_mill")
        .expect("missing auto-derived thread_mill");
    for expected_field in ["z_top", "coolant", "speed", "feed", "passes", "spring_pass"] {
        assert!(
            tm_op.fields.iter().any(|f| f.field == expected_field),
            "Expected thread_mill to auto-derive '{expected_field}', got: {:?}",
            tm_op.fields
        );
    }

    // 2. Verify generated G-code integrates all 5 features cleanly
    let gcode = gcode_text(res.gcode.as_ref().expect("gcode missing"));
    assert!(gcode.contains("(AUTO:"), "Expected (AUTO: ...) operator comments in G-code");
    assert!(
        gcode.contains("G65 P9810") && gcode.contains("G65 P9814"),
        "Expected Renishaw protected positioning (P9810) and bore probe (P9814) from verify_size: 0.015mm"
    );
    assert!(
        gcode.contains("0.015"),
        "Expected bare tolerance shorthand 0.015mm in closed-loop probe macro"
    );
    assert!(
        gcode.contains("G41"),
        "Expected cutter wear compensation G41 for verified finish bore and thread mill"
    );
    assert!(
        gcode.contains("G03") && gcode.contains("Z-"),
        "Expected helical G03 Z- interpolation from thread_mill"
    );

    // 3. Verify simulation (0 collisions), gouge verification (0 gouges), process health, and certification
    let sim = res.simulation.as_ref().expect("simulation missing");
    assert_eq!(sim.collision_count, 0, "Expected 0 collisions: {:?}", sim.collisions);

    let gv = res.gcode_verification.as_ref().expect("gcode_verification missing");
    assert!(
        gv.ok && gv.sim_collisions_total == 0 && gv.part_gouges_total == 0,
        "gcode_verify failed (collisions={}, gouges={}): {:?}",
        gv.sim_collisions_total,
        gv.part_gouges_total,
        gv.issues
    );

    let health = res.process_health.as_ref().expect("process_health missing");
    assert!(
        health.ops.iter().all(|op| !op.auto_derived.is_empty()),
        "Expected ProcessHealthOp::auto_derived metadata to be populated on all ops"
    );

    certify_both_engines(src, "fanuc_mill", "probe", true);
}

#[test]
fn verify_size_shorthand_validation_and_multi_controller_equivalence() {
    let make_src = |verify_expr: &str| {
        format!(
            r#"clearnc v1
program "Verify_Size_Shorthand_Check" {{
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}}
stock {{ form: block, size: (100mm, 80mm, 22mm) }}
tools {{
  tool probe3d {{ pocket: 1, type: touch_probe, tip_dia: 6mm, reach: 50mm }}
  tool em_10   {{ pocket: 4, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 22mm, reach: 30mm, comp_mode: wear }}
}}
contour main_bore {{ circle center: (0mm, 0mm), dia: 30mm }}

setup "Op 1 - Precision Bore" (axis: +Z) {{
  workholding {{ type: vise, jaw_top_z: -15mm }}
  datum {{ work_offset: "G54", x_zero: center, y_zero: center, z_zero: top_of_part }}
  safety {{ retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }}

  step "Rough & Finish Bore" {{
    pocket {{ tool: em_10, boundary: main_bore, depth: 8mm, leave_wall: 0.25mm }}
    profile_inside {{
      tool: em_10,
      contour: main_bore,
      comp_mode: wear,
      verify_size: {verify_expr}
    }}
  }}
}}
"#
        )
    };

    // Shorthand `verify_size: 0.015mm` must be byte-identical to `{ tol: 0.015mm, max_adjust: 0.05mm, recut: true }`
    let shorthand_src = make_src("0.015mm");
    let record_src = make_src("{ tol: 0.015mm, max_adjust: 0.05mm, recut: true }");

    for ctrl in ["fanuc_mill", "haas_vf2ss", "siemens_828d_mill", "okuma_genos_m560v"] {
        let r_short = compile_program_with_pickup_mode(
            &shorthand_src,
            Some(ctrl),
            None,
            None,
            Some(false),
            Some("standard"),
            Some(true),
            Some("probe"),
        );
        let r_rec = compile_program_with_pickup_mode(
            &record_src,
            Some(ctrl),
            None,
            None,
            Some(false),
            Some("standard"),
            Some(true),
            Some("probe"),
        );
        assert!(
            r_short.ok,
            "Shorthand verify_size: 0.015mm failed on {ctrl}:\n{}",
            r_short.validation.format_human()
        );
        let g_short = gcode_text(r_short.gcode.as_ref().unwrap());
        let g_rec = gcode_text(r_rec.gcode.as_ref().unwrap());
        assert_eq!(
            g_short, g_rec,
            "Shorthand verify_size: 0.015mm diverged from explicit record on {ctrl}"
        );
        certify_both_engines(&shorthand_src, ctrl, "probe", true);
    }

    // Invalid shorthand `verify_size: 0mm` must be rejected cleanly with CNC-M17
    let bad_src = make_src("0mm");
    let (report, _) = validate_source_for_controller(&bad_src, Some("fanuc_mill"));
    assert!(
        report
            .diagnostics
            .iter()
            .any(|d| d.severity == Severity::Error && d.code == "CNC-M17"),
        "Expected CNC-M17 error for verify_size: 0mm, got: {:?}",
        report.diagnostics
    );
}

#[test]
fn intent_only_adaptive_open_pocket_and_imperial_thread_mill() {
    let src = r#"clearnc v1
program "Al6061_Open_Adaptive_UNC_Thread" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6"
}
stock { form: block, size: (100mm, 80mm, 20mm) }
tools {
  tool em_10    { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 22mm, reach: 28mm, center_cutting: true, material: carbide }
  tool drill_51 { pocket: 2, type: twist_drill,   dia: 5.1mm, max_depth: 20mm, depth_ref: full_dia, material: coated_carbide }
  tool tm_unc   { pocket: 3, type: thread_mill,   dia: 4.0mm, flutes: 3, flute_len: 12mm, reach: 16mm, pitch: 1.27mm, form: single_point, material: coated_carbide }
}

contour open_step { rect center: (-35mm, 0mm), size: (34mm, 44mm), corner_rad: 5mm }

setup "Op 1 - Open Adaptive + Imperial UNC" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -12mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }

  step "Open adaptive shelf" {
    pocket {
      tool: em_10,
      boundary: open_step,
      depth: 6mm,
      strategy: adaptive
    }
  }

  step "Drill & 1/4-20 UNC thread mill (intent-only)" {
    drill { tool: drill_51, at: [(25mm, 0mm)], depth: 11mm }
    thread_mill {
      tool: tm_unc,
      at: [(25mm, 0mm)],
      spec: "1/4-20 UNC",
      depth: 9mm
    }
  }
}
"#;

    let res = compile_program_with_pickup_mode(
        src,
        Some("haas_vf2ss"),
        None,
        None,
        Some(false),
        Some("standard"),
        Some(false),
        Some("manual"),
    );
    assert!(
        res.ok,
        "Al6061 open adaptive + UNC thread_mill failed:\n{}",
        res.validation.format_human()
    );
    let errors: Vec<_> = res
        .validation
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Error)
        .collect();
    let warnings: Vec<_> = res
        .validation
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Warning)
        .collect();
    assert!(errors.is_empty(), "Expected 0 errors, got: {errors:?}");
    assert!(warnings.is_empty(), "Expected 0 warnings, got: {warnings:?}");

    let tm_op = res
        .auto_derived_ops
        .iter()
        .find(|o| o.op_kind == "thread_mill")
        .expect("missing auto-derived UNC thread_mill");
    assert!(
        tm_op
            .fields
            .iter()
            .any(|f| f.field == "passes" && f.reason.contains("1.27mm")),
        "Expected UNC 20 TPI pitch (1.27mm) parsed via thread_mill::parse_thread_spec, got: {:?}",
        tm_op.fields
    );

    let sim = res.simulation.as_ref().expect("simulation missing");
    assert_eq!(sim.collision_count, 0, "Expected 0 collisions: {:?}", sim.collisions);
    let gv = res.gcode_verification.as_ref().expect("gcode_verification missing");
    assert!(
        gv.ok && gv.sim_collisions_total == 0 && gv.part_gouges_total == 0,
        "gcode_verify failed (collisions={}, gouges={}): {:?}",
        gv.sim_collisions_total,
        gv.part_gouges_total,
        gv.issues
    );

    certify_both_engines(src, "haas_vf2ss", "manual", false);
}
