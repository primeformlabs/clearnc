//! Integration & unit tests for Feature 5: Intent-Only Auto-Parameters / Smart Physics Defaults.

use std::collections::HashMap;

use clearnc::auto_params::apply_milling_auto_params;
use clearnc::diagnostics::Severity;
use clearnc::expander::{EvalVal, ExpandedOp, ExpandedProgram, ExpandedSetup, ExpandedStep, Transform2D};
use clearnc::units::{Dimension, Quantity};
use clearnc::wasm::{certify_json as wasm_certify_json, compile_json as wasm_compile_json};
use clearnc::{compile_program_full, validate_source_for_controller, CompiledGcode};
use serde_json::json;

fn canonical_gcode(gc: &CompiledGcode) -> String {
    match gc {
        CompiledGcode::Single(s) => s.clone(),
        CompiledGcode::Setups(map) => {
            let mut entries: Vec<(&String, &String)> = map.iter().collect();
            entries.sort_by(|a, b| a.0.cmp(b.0));
            entries
                .into_iter()
                .map(|(k, v)| format!("==={k}===\n{v}"))
                .collect::<Vec<_>>()
                .join("\n")
        }
    }
}

#[test]
fn intent_only_sus304_milling_compiles_clean_certifies_and_reports_transparency() {
    let src = r#"clearnc v1
program "Intent_Only_SUS304" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (125mm, 104mm, 16mm) }
tools {
  tool face_63  { pocket: 1, type: face_mill,     dia: 63mm,  flutes: 5, reach: 40mm, max_step_over: 70%, material: indexable_carbide }
  tool em_12    { pocket: 2, type: flat_end_mill, dia: 12mm,  flutes: 4, flute_len: 26mm, reach: 28mm, center_cutting: true, comp_mode: wear, material: coated_carbide }
  tool drill_85 { pocket: 3, type: twist_drill,   dia: 8.5mm, max_depth: 20mm, depth_ref: full_dia, material: hss_co }
  tool em_6     { pocket: 4, type: flat_end_mill, dia: 6mm,   flutes: 4, flute_len: 14mm, reach: 16mm, center_cutting: true, comp_mode: wear, material: coated_carbide }
}
contour outer_profile { rect center: (0mm, 0mm), size: (114mm, 100mm), corner_rad: 10mm }
contour left_slot     { rect center: (-45mm, 0mm), size: (9.10mm, 80mm), corner_rad: 4.55mm }

setup "Op 1 - Intent Only SUS304" (axis: +Z) {
  workholding { type: vise, grip_z: 9.0mm, jaw_top_z: -7.0mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }

  step "Face top skin" {
    face_mill { tool: face_63, to_z: -0.5mm }
  }

  step "Pre-drill slot pilot" {
    drill { tool: drill_85, at: [(-45mm, 0mm)], depth: 12.3mm }
  }

  step "HEM rough & finish narrow slot" {
    pocket         { tool: em_6, boundary: left_slot, z_bottom: -13.0mm, leave_wall: 0.25mm }
    profile_inside { tool: em_6, contour: left_slot }
  }

  step "Outer contour" {
    profile_outside { tool: em_12, contour: outer_profile, z_bottom: -5.5mm }
  }
}
"#;

    let res = compile_program_full(
        src,
        Some("mitsubishi_m80"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    assert!(
        res.ok,
        "Intent-only SUS304 program failed compilation:\n{}",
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

    let sim = res.simulation.as_ref().expect("simulation missing");
    assert_eq!(sim.collision_count, 0, "Expected 0 collisions: {:?}", sim.collisions);

    let gcv = res.gcode_verification.as_ref().expect("gcode_verification missing");
    assert!(
        gcv.ok && gcv.sim_collisions_total == 0 && gcv.part_gouges_total == 0,
        "Expected clean gcode_verify (collisions={}, gouges={}): {:?}",
        gcv.sim_collisions_total,
        gcv.part_gouges_total,
        gcv.issues
    );

    // Verify all Process Health gauges are healthy ("optimal") and expose auto_derived transparency
    let health = res.process_health.as_ref().expect("process_health missing");
    assert_eq!(
        health.overall_status, "optimal",
        "Expected optimal process health across all SUS304 intent-only ops, got:\n{:#?}",
        health.ops
    );
    assert_eq!(health.ops.len(), 5, "Expected 5 evaluated milling ops");
    for hop in &health.ops {
        assert_eq!(
            hop.overall_status, "optimal",
            "Op '{}' ({}) not optimal: note='{}' speed={:?} feed={:?} doc={:?} defl={}um",
            hop.op_kind, hop.tool_name, hop.summary_note, hop.speed, hop.feed, hop.doc, hop.deflection_um
        );
        assert!(
            !hop.auto_derived.is_empty(),
            "Expected auto_derived fields recorded on ProcessHealthOp for '{}'",
            hop.op_kind
        );
    }

    // Verify top-level CompileResult::auto_derived_ops transparency & exact physics choices
    assert_eq!(res.auto_derived_ops.len(), 5);
    let pocket_auto = res
        .auto_derived_ops
        .iter()
        .find(|o| o.op_kind == "pocket")
        .expect("pocket auto_derived_op");
    assert!(
        pocket_auto.fields.iter().any(|f| f.field == "z_top" && f.value == "-0.5mm"),
        "pocket should inherit live top Z -0.5mm after face_mill: {:?}",
        pocket_auto.fields
    );
    assert!(
        pocket_auto.fields.iter().any(|f| f.field == "step_over" && f.value == "10%"),
        "narrow SUS304 slot pocket should pick 10% D HEM step_over: {:?}",
        pocket_auto.fields
    );
    assert!(
        pocket_auto.fields.iter().any(|f| f.field == "entry" && f.value.starts_with("helix(")),
        "pocket should auto-derive safe helix entry: {:?}",
        pocket_auto.fields
    );

    let finish_auto = res
        .auto_derived_ops
        .iter()
        .find(|o| o.op_kind == "profile_inside")
        .expect("profile_inside auto_derived_op");
    assert!(
        finish_auto.fields.iter().any(|f| f.field == "z_top" && f.value == "-0.5mm"),
        "profile_inside should inherit z_top -0.5mm from prior pocket: {:?}",
        finish_auto.fields
    );
    assert!(
        finish_auto.fields.iter().any(|f| f.field == "z_bottom" && f.value == "-13mm"),
        "profile_inside should inherit z_bottom -13mm from prior pocket: {:?}",
        finish_auto.fields
    );
    assert!(
        finish_auto.fields.iter().any(|f| f.field == "step_down" && f.value == "12.5mm"),
        "post-pocket profile_inside should derive full-flute finish skim 12.5mm: {:?}",
        finish_auto.fields
    );
    assert!(
        finish_auto.fields.iter().any(|f| f.field == "lead_in" && f.value.starts_with("arc(")),
        "profile_inside should derive safe internal arc lead_in: {:?}",
        finish_auto.fields
    );

    // Verify (AUTO: ...) operator comments appear in G-code without nested parentheses
    let nc = canonical_gcode(res.gcode.as_ref().expect("gcode missing"));
    assert!(
        nc.contains("(AUTO: "),
        "Expected transparent (AUTO: ...) comment in generated G-code:\n{nc}"
    );
    for line in nc.lines().filter(|l| l.contains("(AUTO:")) {
        assert_eq!(line.matches('(').count(), 1, "No nested '(' in ISO comment: {line}");
        assert_eq!(line.matches(')').count(), 1, "No nested ')' in ISO comment: {line}");
    }

    // Verify WASM compile_json surfaces auto_derived_ops & WASM certify_json certifies cleanly!
    let compile_req = json!({
        "source": src,
        "controller": "mitsubishi_m80",
        "pickup_mode": "manual"
    });
    let comp_bytes = wasm_compile_json(compile_req.to_string().as_bytes()).expect("wasm compile");
    let comp_json: serde_json::Value = serde_json::from_slice(&comp_bytes).expect("valid json");
    assert_eq!(comp_json["ok"], json!(true));
    assert_eq!(comp_json["auto_derived_ops"].as_array().map(|a| a.len()), Some(5));

    let cert_req = json!({
        "source": src,
        "controller": "mitsubishi_m80",
        "pickup_mode": "manual",
        "strict": false
    });
    let cert_bytes = wasm_certify_json(cert_req.to_string().as_bytes()).expect("wasm certify");
    let cert: serde_json::Value = serde_json::from_slice(&cert_bytes).expect("valid certify json");
    assert_eq!(
        cert["ok"],
        json!(true),
        "Intent-only SUS304 program must certify cleanly: {cert}"
    );
    assert_eq!(
        cert["status"],
        json!("certified"),
        "Intent-only SUS304 program must reach certified status: {cert}"
    );
}

#[test]
fn intent_only_6061_t6_pocket_rest_pocket_finish_and_drill_compile_and_certify() {
    let src = r#"clearnc v1
program "Intent_Only_6061T6" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
}
params {
  stock_top_alw = 1.0mm
}
stock { form: block, size: (146mm, 96mm, 24mm) }
tools {
  tool face_50  { pocket: 1, type: face_mill,     dia: 50mm, flutes: 5, reach: 40mm, max_step_over: 75% }
  tool rough_12 { pocket: 2, type: flat_end_mill, dia: 12mm, flutes: 3, flute_len: 28mm, reach: 36mm, center_cutting: true }
  tool em_4     { pocket: 3, type: flat_end_mill, dia: 4mm,  flutes: 3, flute_len: 14mm, reach: 18mm, center_cutting: true }
  tool drill_65 { pocket: 4, type: twist_drill,   dia: 6.5mm, max_depth: 30mm }
}
contour outer_profile { rect center: (0mm, 0mm), size: (140mm, 90mm), corner_rad: 8mm }
contour cavity        { rect center: (0mm, 0mm), size: (64mm, 44mm), corner_rad: 3mm }

setup "Op 1 - 6061 Intent Only" (axis: +Z) {
  workholding { type: vise, grip_z: 8mm, jaw_top_z: -15mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }

  step "Face top" {
    face_mill { tool: face_50, to_z: 0mm }
  }

  step "Rough, rest-clear corners, and finish cavity" {
    pocket         { tool: rough_12, boundary: cavity, z_bottom: -10.0mm, leave_wall: 0.25mm }
    rest_pocket    { tool: em_4,     boundary: cavity }
    profile_inside { tool: em_4,     contour: cavity }
  }

  step "Profile outer perimeter" {
    profile_outside { tool: rough_12, contour: outer_profile, z_bottom: -10.0mm }
  }

  step "Drill mounting holes" {
    drill { tool: drill_65, at: [(52mm, 0mm), (-52mm, 0mm)], depth: 12.5mm }
  }
}
"#;

    let res = compile_program_full(
        src,
        Some("mitsubishi_m80"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    assert!(
        res.ok,
        "Intent-only 6061-T6 program failed compilation:\n{}",
        res.validation.format_human()
    );
    let warnings: Vec<_> = res
        .validation
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Warning)
        .collect();
    assert!(warnings.is_empty(), "Expected 0 warnings on 6061-T6, got: {warnings:?}");

    let gcv = res.gcode_verification.as_ref().expect("gcode_verification missing");
    assert!(
        gcv.ok && gcv.sim_collisions_total == 0 && gcv.part_gouges_total == 0,
        "6061-T6 verification failed: {:?}",
        gcv.issues
    );

    let health = res.process_health.as_ref().expect("process_health missing");
    assert_eq!(
        health.overall_status, "optimal",
        "Expected optimal Process Health on 6061-T6, got:\n{:#?}",
        health.ops
    );

    // Check face_mill auto-derived from_z: 1mm from stock_top_alw
    let face_auto = res
        .auto_derived_ops
        .iter()
        .find(|o| o.op_kind == "face_mill")
        .expect("face_mill auto_derived_op");
    assert!(face_auto.fields.iter().any(|f| f.field == "from_z" && f.value == "1mm"));

    // Check rest_pocket inherited z_top, z_bottom, from_tool, leave_wall from prior pocket!
    let rest_auto = res
        .auto_derived_ops
        .iter()
        .find(|o| o.op_kind == "rest_pocket")
        .expect("rest_pocket auto_derived_op");
    assert!(rest_auto.fields.iter().any(|f| f.field == "z_top" && f.value == "0mm"));
    assert!(rest_auto.fields.iter().any(|f| f.field == "z_bottom" && f.value == "-10mm"));
    assert!(rest_auto.fields.iter().any(|f| f.field == "from_tool" && f.value == "rough_12"));
    assert!(rest_auto.fields.iter().any(|f| f.field == "leave_wall" && f.value == "0.25mm"));

    // Check aluminum pocket picked 45% step_over
    let pocket_auto = res
        .auto_derived_ops
        .iter()
        .find(|o| o.op_kind == "pocket")
        .expect("pocket auto_derived_op");
    assert!(pocket_auto.fields.iter().any(|f| f.field == "step_over" && f.value == "45%"));

    // Certify cleanly via WASM engine
    let cert_req = json!({
        "source": src,
        "controller": "mitsubishi_m80",
        "pickup_mode": "manual",
        "strict": false
    });
    let cert_bytes = wasm_certify_json(cert_req.to_string().as_bytes()).expect("wasm certify");
    let cert: serde_json::Value = serde_json::from_slice(&cert_bytes).expect("valid certify json");
    assert_eq!(cert["ok"], json!(true), "6061-T6 certification failed: {cert}");
    assert_eq!(cert["status"], json!("certified"));
}

#[test]
fn explicit_user_values_are_never_overridden() {
    let src = r#"clearnc v1
program "Partial_Override_Test" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (125mm, 104mm, 16mm) }
tools {
  tool em_6 { pocket: 1, type: flat_end_mill, dia: 6mm, flutes: 4, flute_len: 14mm, reach: 16mm, center_cutting: true, material: coated_carbide }
}
contour left_slot { rect center: (-45mm, 0mm), size: (9.10mm, 80mm), corner_rad: 4.55mm }

setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 7.5mm, jaw_top_z: -8.5mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }

  step "Pocket with partial explicit overrides" {
    pocket {
      tool: em_6
      boundary: left_slot
      z_bottom: -10.0mm
      leave_wall: 0.25mm
      speed: 3100 rpm
      step_over: 15%
      entry: ramp(angle: 2deg)
      coolant: through_spindle
    }
  }
}
"#;

    let (report, exp_opt) = validate_source_for_controller(src, Some("mitsubishi_m80"));
    assert!(report.ok(), "validation failed:\n{}", report.format_human());
    let exp = exp_opt.expect("expanded program");
    let op = &exp.setups[0].steps[0].ops[0];

    // Explicit fields MUST stay exactly as written
    assert_eq!(op.fields.get("speed").and_then(EvalVal::as_qty).unwrap().value, 3100.0);
    assert_eq!(op.fields.get("step_over").and_then(EvalVal::as_qty).unwrap().value, 15.0);
    assert_eq!(op.fields.get("coolant").and_then(EvalVal::as_str), Some("through_spindle"));
    match op.fields.get("entry") {
        Some(EvalVal::Call { name, .. }) => assert_eq!(name, "ramp"),
        other => panic!("expected explicit entry: ramp(...), got {other:?}"),
    }

    // Omitted fields (`feed`, `step_down`, `z_top`) MUST be auto-derived
    assert!(op.fields.contains_key("feed"), "expected auto-derived feed");
    assert!(op.fields.contains_key("step_down"), "expected auto-derived step_down");
    assert!(op.fields.contains_key("z_top"), "expected auto-derived z_top");

    // And compile metadata MUST NOT claim explicit fields were auto-derived
    let res = compile_program_full(src, Some("mitsubishi_m80"), None, None, Some(false), Some("standard"));
    assert!(res.ok, "compile failed:\n{}", res.validation.format_human());
    assert_eq!(res.auto_derived_ops.len(), 1);
    let derived_names: Vec<&str> = res.auto_derived_ops[0]
        .fields
        .iter()
        .map(|f| f.field.as_str())
        .collect();
    assert!(!derived_names.contains(&"speed"));
    assert!(!derived_names.contains(&"step_over"));
    assert!(!derived_names.contains(&"coolant"));
    assert!(!derived_names.contains(&"entry"));
    assert!(derived_names.contains(&"feed"));
    assert!(derived_names.contains(&"step_down"));
}

#[test]
fn non_center_cutting_tool_in_intent_only_pocket_auto_derives_helix_and_passes() {
    let src = r#"clearnc v1
program "Non_Center_Cutting_Intent" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6"
}
stock { form: block, size: (100mm, 80mm, 20mm) }
tools {
  tool em_8 { pocket: 1, type: flat_end_mill, dia: 8mm, flutes: 3, flute_len: 20mm, reach: 30mm, center_cutting: false }
}
contour cav { rect center: (0mm, 0mm), size: (44mm, 30mm), corner_rad: 6mm }

setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 6mm, jaw_top_z: -14mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }

  step "Intent-only pocket with non-center-cutting cutter" {
    pocket { tool: em_8, boundary: cav, z_bottom: -6.0mm }
  }
}
"#;

    let res = compile_program_full(src, Some("mitsubishi_m80"), None, None, Some(false), Some("standard"));
    assert!(
        res.ok,
        "Non-center-cutting intent-only pocket should auto-derive helix entry and pass:\n{}",
        res.validation.format_human()
    );
    let gcv = res.gcode_verification.as_ref().expect("gcode_verification");
    assert!(gcv.ok && gcv.sim_collisions_total == 0 && gcv.part_gouges_total == 0);
}

#[test]
fn missing_mandatory_geometry_depth_still_rejected_with_cnc_u14() {
    // Bug #19 compatibility: omitting depth on drill or z_bottom on standalone profile_inside
    // (with no prior pocket to inherit from) MUST still fail with CNC-U14.
    let no_depth_drill = r#"clearnc v1
program "Drill_No_Depth" { flavor: mill_3axis, units: metric, material: "6061-T6" }
stock { form: block, size: (80mm, 80mm, 20mm) }
tools { tool d6 { type: twist_drill, dia: 6mm, max_depth: 25mm } }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 5mm, jaw_top_z: -15mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Drill missing depth" {
    drill { tool: d6, at: [(0mm, 0mm)] }
  }
}
"#;
    let r1 = compile_program_full(no_depth_drill, Some("mitsubishi_m80"), None, None, Some(false), Some("standard"));
    assert!(!r1.ok, "drill without depth must still be rejected");
    assert!(r1.validation.diagnostics.iter().any(|d| d.code == "CNC-U14"));

    let orphan_profile = r#"clearnc v1
program "Orphan_Profile_No_ZBottom" { flavor: mill_3axis, units: metric, material: "6061-T6" }
stock { form: block, size: (80mm, 80mm, 20mm) }
tools { tool em6 { type: flat_end_mill, dia: 6mm, flutes: 3, flute_len: 18mm, reach: 24mm, center_cutting: true } }
contour hole { circle center: (0mm, 0mm), dia: 20mm }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 5mm, jaw_top_z: -15mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Profile without prior pocket or z_bottom" {
    profile_inside { tool: em6, contour: hole }
  }
}
"#;
    let r2 = compile_program_full(orphan_profile, Some("mitsubishi_m80"), None, None, Some(false), Some("standard"));
    assert!(!r2.ok, "profile_inside without prior pocket or z_bottom must still be rejected");
    assert!(r2.validation.diagnostics.iter().any(|d| d.code == "CNC-U14"));
}

#[test]
fn thread_mill_resolver_extensibility_derives_speed_feed_ztop_passes_spring_pass_and_coolant() {
    let mut tool_fields = HashMap::new();
    tool_fields.insert("type".into(), EvalVal::Ident("thread_mill".into()));
    tool_fields.insert("dia".into(), EvalVal::Qty(Quantity::mm(6.0)));
    tool_fields.insert("flutes".into(), EvalVal::Qty(Quantity::count(3.0)));
    tool_fields.insert("material".into(), EvalVal::Ident("coated_carbide".into()));

    let mut op_fields = HashMap::new();
    op_fields.insert("tool".into(), EvalVal::Ident("tm_m8".into()));
    op_fields.insert("spec".into(), EvalVal::Str("M8x1.25".into()));
    op_fields.insert("depth".into(), EvalVal::Qty(Quantity::mm(12.0)));

    let mut face_fields = HashMap::new();
    face_fields.insert("tool".into(), EvalVal::Ident("tm_m8".into()));
    face_fields.insert("to_z".into(), EvalVal::Qty(Quantity::mm(-0.5)));

    let mut tools = HashMap::new();
    tools.insert("tm_m8".into(), tool_fields);

    let mut prog = ExpandedProgram {
        spec_version: "1".into(),
        name: "ThreadMillAutoTest".into(),
        flavor: "mill_3axis".into(),
        units: "metric".into(),
        material: "SUS304".into(),
        hardness_hb: Some(170.0),
        author: "test".into(),
        tool_order: None,
        params: HashMap::new(),
        machine: HashMap::new(),
        stock: HashMap::new(),
        tools,
        tools_declared: vec!["tm_m8".into()],
        tool_declared_slots: HashMap::new(),
        profiles: HashMap::new(),
        contours: HashMap::new(),
        points: HashMap::new(),
        setups: vec![ExpandedSetup {
            index: 1,
            title: "Op 1".into(),
            orientation: "+Z".into(),
            workholding: HashMap::new(),
            datum: HashMap::new(),
            safety: HashMap::new(),
            steps: vec![ExpandedStep {
                index: 1,
                title: "Face and thread mill".into(),
                order: None,
                already_done: false,
                ops: vec![
                    ExpandedOp {
                        kind: "face_mill".into(),
                        fields: face_fields,
                        setup_title: "Op 1".into(),
                        step_title: "Face and thread mill".into(),
                        step_index: 1,
                        op_index: 0,
                        transform: Transform2D::default(),
                        work_plane: None,
                        macro_trace: Vec::new(),
                        span: Default::default(),
                    },
                    ExpandedOp {
                        kind: "thread_mill".into(),
                        fields: op_fields,
                        setup_title: "Op 1".into(),
                        step_title: "Face and thread mill".into(),
                        step_index: 1,
                        op_index: 1,
                        transform: Transform2D::default(),
                        work_plane: None,
                        macro_trace: Vec::new(),
                        span: Default::default(),
                    },
                ],
                span: Default::default(),
            }],
            span: Default::default(),
        }],
    };

    let auto_ops = apply_milling_auto_params(&mut prog, None);
    let tm_op = &prog.setups[0].steps[0].ops[1];

    assert_eq!(tm_op.fields.get("z_top").and_then(EvalVal::as_qty).unwrap().value, -0.5);
    assert!(tm_op.fields.get("speed").and_then(EvalVal::as_qty).unwrap().dimension == Dimension::SpindleSpeed);
    assert!(tm_op.fields.get("feed").and_then(EvalVal::as_qty).unwrap().dimension == Dimension::FeedPerMin);
    assert_eq!(tm_op.fields.get("passes").and_then(EvalVal::as_qty).unwrap().value, 3.0);
    assert_eq!(tm_op.fields.get("spring_pass").and_then(EvalVal::as_bool), Some(true));
    assert_eq!(tm_op.fields.get("coolant").and_then(EvalVal::as_str), Some("flood"));

    let tm_auto = auto_ops.iter().find(|o| o.op_kind == "thread_mill").expect("thread_mill auto record");
    assert!(tm_auto.fields.iter().any(|f| f.field == "passes"));
    assert!(tm_auto.fields.iter().any(|f| f.field == "spring_pass"));
}
