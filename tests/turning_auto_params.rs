//! Integration & physics tests for Turning & Mill-Turn Intent-Only Auto-Parameters.

use clearnc::diagnostics::Severity;
use clearnc::expander::EvalVal;
use clearnc::units::Dimension;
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
fn intent_only_lathe_full_part_compiles_clean_with_safe_css_clamp_and_transparency() {
    let src = r#"clearnc v1

program "Intent_Only_Lathe_Shaft" {
  flavor:   lathe
  units:    metric
  material: "EN8" (180 HB)
  author:   auto_cam
}

params {
  bar_dia    = 45mm
  part_len   = 65mm
  face_allow = 1.5mm
}

stock {
  form:      round_bar
  dia:       bar_dia
  stick_out: part_len + face_allow + 12mm
}

tools {
  tool od_rough  { type: od_turn,      insert: "CNMG120408", hand: right, nose_rad: 0.8mm, approach: 95deg }
  tool od_finish { type: od_turn,      insert: "VNMG160404", hand: right, nose_rad: 0.4mm, approach: 93deg }
  tool cdrill_4  { type: center_drill, dia: 4.0mm, body_dia: 10mm, pilot_len: 4.0mm, max_depth: 10mm }
  tool drill_14  { type: twist_drill,  dia: 14mm, max_depth: 90mm }
  tool bore_bar  { type: id_bore,      insert: "DCMT11T304", hand: right, min_bore: 13mm, max_reach: 45mm, nose_rad: 0.4mm }
  tool od_groove { type: od_groove,    width: 3.0mm, max_depth: 10mm }
  tool od_thread { type: od_thread,    form: "ISO_60", pitch_range: 1.0mm..3.0mm }
  tool cutoff    { type: part_off,     width: 3.0mm, max_dia: 50mm }
}

profile od_shaft (side: od) {
  start dia 0mm,  z 0mm
  line  dia 24mm, z 0mm    chamfer 1.5mm
  line  dia 24mm, z -24mm
  line  dia 34mm, z -24mm  fillet rad 1.5mm
  line  dia 34mm, z -52mm  chamfer 1.0mm
  line  dia 42mm, z -52mm
  line  dia 42mm, z -part_len
}

profile id_bore_seat (side: id) {
  start dia 18mm, z 0mm    chamfer 1.0mm
  line  dia 18mm, z -28mm
  line  dia 14mm, z -28mm
}

setup "Op 1 - Intent Only Turning" {
  workholding {
    chuck:      hard_3jaw
    grip_len:   25mm
    jaw_face_z: -(part_len + 10mm)
  }

  datum { z_zero: finished_front_face }

  safety {
    safe_index:    (dia 180mm, z 50mm)
    clearance_rad: 2mm
    clearance_z:   2mm
  }

  step "Face raw bar end" {
    face { tool: od_rough, to_z: 0mm }
  }

  step "OD rough and finish" {
    turn_rough  { tool: od_rough,  profile: od_shaft }
    turn_finish { tool: od_finish, profile: od_shaft }
  }

  step "Relief groove and M24x1.5 OD thread" {
    groove { tool: od_groove, side: od, z_start: -21mm, width: 3.0mm, to_dia: dia 21.5mm }
    thread { tool: od_thread, side: od, spec: "M24x1.5", z_start: -1.5mm, z_end: -21mm }
  }

  step "Centerline drill and ID bore" {
    center_drill { tool: cdrill_4, depth: 4.5mm }
    drill        { tool: drill_14, depth: 34mm }
    bore_rough   { tool: bore_bar, profile: id_bore_seat }
    bore_finish  { tool: bore_bar, profile: id_bore_seat }
  }

  step "Part off finished shaft" {
    part_off { tool: cutoff, at_z: -part_len, to_dia: dia 0mm }
  }
}
"#;

    let res = compile_program_full(
        src,
        Some("syntec_22ta"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    assert!(
        res.ok,
        "Intent-only lathe part failed compilation:\n{}",
        res.validation.format_human()
    );
    let errors: Vec<_> = res
        .validation
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Error)
        .collect();
    assert!(errors.is_empty(), "Expected 0 errors, got: {errors:?}");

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

    // Every single one of the 10 turning/holemaking ops must be recorded in auto_derived_ops
    assert_eq!(
        res.auto_derived_ops.len(),
        10,
        "Expected 10 auto-derived turning ops, got: {:?}",
        res.auto_derived_ops.iter().map(|o| &o.op_kind).collect::<Vec<_>>()
    );

    // Check key auto-derived fields across ops
    let face_auto = res.auto_derived_ops.iter().find(|o| o.op_kind == "face").unwrap();
    assert!(face_auto.fields.iter().any(|f| f.field == "from_z" && f.value == "1.5mm"));
    assert!(face_auto.fields.iter().any(|f| f.field == "speed" && f.value.ends_with("m/min")));
    assert!(face_auto.fields.iter().any(|f| f.field == "max_spindle"));

    let tr_auto = res.auto_derived_ops.iter().find(|o| o.op_kind == "turn_rough").unwrap();
    assert!(tr_auto.fields.iter().any(|f| f.field == "doc"));
    assert!(tr_auto.fields.iter().any(|f| f.field == "leave_dia"));
    assert!(tr_auto.fields.iter().any(|f| f.field == "leave_z"));
    assert!(tr_auto.fields.iter().any(|f| f.field == "coolant"));

    let th_auto = res.auto_derived_ops.iter().find(|o| o.op_kind == "thread").unwrap();
    assert!(th_auto.fields.iter().any(|f| f.field == "speed" && f.value.ends_with("rpm")));
    assert!(th_auto.fields.iter().any(|f| f.field == "first_pass"));
    assert!(th_auto.fields.iter().any(|f| f.field == "min_pass"));
    assert!(th_auto.fields.iter().any(|f| f.field == "spring_passes"));
    assert!(th_auto.fields.iter().any(|f| f.field == "infeed" && f.value == "flank_29deg"));

    let po_auto = res.auto_derived_ops.iter().find(|o| o.op_kind == "part_off").unwrap();
    assert!(po_auto.fields.iter().any(|f| f.field == "max_rpm"));
    assert!(po_auto.fields.iter().any(|f| f.field == "slow_feed_below"));
    let po_cap = po_auto.max_rpm_cap.expect("part_off must set conservative max_rpm_cap");
    assert!(po_cap <= 1800.0, "part_off RPM cap should be conservative, got {po_cap}");

    // Process health must be optimal and populate auto_derived on every op
    let health = res.process_health.as_ref().expect("process_health missing");
    assert_eq!(
        health.overall_status, "optimal",
        "Expected optimal Process Health across all intent-only lathe ops:\n{:#?}",
        health.ops
    );
    for hop in &health.ops {
        assert!(
            !hop.auto_derived.is_empty(),
            "Expected ProcessHealthOp::auto_derived populated for '{}'",
            hop.op_kind
        );
    }

    // Verify ISO-safe G-code: G50 clamp + G96 CSS, tighter G50 on parting, G97 fixed RPM on thread/drill,
    // and (AUTO: ...) comments with zero nested parentheses!
    let nc = canonical_gcode(res.gcode.as_ref().expect("gcode missing"));
    assert!(nc.contains("G50 S"), "Expected G50 S<max_rpm> clamp in lathe G-code:\n{nc}");
    assert!(nc.contains("G96 S"), "Expected G96 CSS in lathe G-code:\n{nc}");
    assert!(nc.contains("G97 S"), "Expected G97 fixed RPM for thread/drill in lathe G-code:\n{nc}");
    assert!(
        nc.contains(&format!("G50 S{}", po_cap.round() as i64)),
        "Expected conservative parting G50 S{} clamp in lathe G-code:\n{nc}",
        po_cap.round() as i64
    );
    assert!(nc.contains("(AUTO: "), "Expected (AUTO: ...) comments in lathe G-code:\n{nc}");
    for line in nc.lines().filter(|l| l.contains("(AUTO:")) {
        assert_eq!(line.matches('(').count(), 1, "No nested '(' in ISO comment: {line}");
        assert_eq!(line.matches(')').count(), 1, "No nested ')' in ISO comment: {line}");
    }

    // Also verify Siemens SINUMERIK lathe dialect emits LIMS= and `; AUTO:` without parens
    let res_siem = compile_program_full(
        src,
        Some("siemens_828d_lathe"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    assert!(
        res_siem.ok,
        "Siemens lathe intent-only compile failed:\n{}",
        res_siem.validation.format_human()
    );
    let nc_siem = canonical_gcode(res_siem.gcode.as_ref().expect("siemens gcode"));
    assert!(nc_siem.contains("LIMS="), "Expected LIMS= CSS clamp on Siemens lathe");
    assert!(nc_siem.contains("; AUTO: "), "Expected `; AUTO:` comments on Siemens lathe");

    // Verify WASM compile_json & certify_json surface auto_derived_ops cleanly
    let comp_req = json!({ "source": src, "controller": "syntec_22ta" });
    let comp_bytes = wasm_compile_json(comp_req.to_string().as_bytes()).expect("wasm compile");
    let comp_json: serde_json::Value = serde_json::from_slice(&comp_bytes).expect("valid json");
    assert_eq!(comp_json["ok"], json!(true));
    assert_eq!(comp_json["auto_derived_ops"].as_array().map(|a| a.len()), Some(10));

    let cert_req = json!({ "source": src, "controller": "syntec_22ta", "strict": false });
    let cert_bytes = wasm_certify_json(cert_req.to_string().as_bytes()).expect("wasm certify");
    let cert: serde_json::Value = serde_json::from_slice(&cert_bytes).expect("valid certify");
    assert_eq!(cert["ok"], json!(true), "Intent-only lathe part must certify: {cert}");
    assert_eq!(cert["status"], json!("certified"));
}

#[test]
fn boring_bar_ld_reach_derates_doc_and_css_for_long_bar() {
    let make_src = |max_reach: f64, bore_depth: f64| {
        format!(
            r#"clearnc v1
program "Boring_LD_Test" {{
  flavor:   lathe
  units:    metric
  material: "4140 Alloy Steel" (220 HB)
}}
stock {{ form: round_bar, dia: 50mm, stick_out: 110mm }}
tools {{
  tool d16      {{ type: twist_drill, dia: 16mm, max_depth: 90mm }}
  tool bore_bar {{ type: id_bore, insert: "DCMT11T304", hand: right, min_bore: 14mm, max_reach: {max_reach}mm, nose_rad: 0.4mm }}
}}
profile id_p (side: id) {{
  start dia 22mm, z 0mm
  line  dia 22mm, z -{bore_depth}mm
  line  dia 16mm, z -{bore_depth}mm
}}
setup "Op1" {{
  workholding {{ chuck: hard_3jaw, grip_len: 25mm, jaw_face_z: -95mm }}
  safety {{ safe_index: (dia 160mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm }}
  step "Drill and Bore" {{
    drill       {{ tool: d16, depth: {drill_d}mm }}
    bore_rough  {{ tool: bore_bar, profile: id_p }}
    bore_finish {{ tool: bore_bar, profile: id_p }}
  }}
}}
"#,
            drill_d = bore_depth + 4.0
        )
    };

    // Short rigid bar: min_bore=14 -> bar_dia~10.9mm, depth=22mm, max_reach=28mm -> L/D ~ 2.4 (rigid)
    let (rep_s, exp_s) = validate_source_for_controller(&make_src(28.0, 22.0), Some("syntec_22ta"));
    assert!(rep_s.ok(), "short bar failed:\n{}", rep_s.format_human());
    let exp_s = exp_s.unwrap();

    // Long slender bar: min_bore=14 -> bar_dia~10.9mm, depth=65mm, max_reach=75mm -> L/D ~ 6.3 (slender!)
    let (rep_l, exp_l) = validate_source_for_controller(&make_src(75.0, 65.0), Some("syntec_22ta"));
    assert!(rep_l.ok(), "long bar failed:\n{}", rep_l.format_human());
    let exp_l = exp_l.unwrap();

    let br_short = &exp_s.setups[0].steps[0].ops[1];
    let br_long = &exp_l.setups[0].steps[0].ops[1];
    let bf_short = &exp_s.setups[0].steps[0].ops[2];
    let bf_long = &exp_l.setups[0].steps[0].ops[2];

    let doc_short = br_short.fields.get("doc").and_then(EvalVal::as_qty).unwrap().value;
    let doc_long = br_long.fields.get("doc").and_then(EvalVal::as_qty).unwrap().value;
    let vc_rough_short = br_short.fields.get("speed").and_then(EvalVal::as_qty).unwrap().value;
    let vc_rough_long = br_long.fields.get("speed").and_then(EvalVal::as_qty).unwrap().value;
    let vc_fin_short = bf_short.fields.get("speed").and_then(EvalVal::as_qty).unwrap().value;
    let vc_fin_long = bf_long.fields.get("speed").and_then(EvalVal::as_qty).unwrap().value;

    assert!(
        doc_long < doc_short * 0.70,
        "Long boring bar must get substantially lighter DOC than short bar (short={doc_short}mm, long={doc_long}mm)"
    );
    assert!(
        vc_rough_long < vc_rough_short,
        "Long boring bar must get lower roughing CSS than short bar (short={vc_rough_short}, long={vc_rough_long})"
    );
    assert!(
        vc_fin_long < vc_fin_short,
        "Long boring bar must get lower finishing CSS than short bar (short={vc_fin_short}, long={vc_fin_long})"
    );
}

#[test]
fn explicit_turning_user_overrides_are_strictly_preserved() {
    let src = r#"clearnc v1
program "Turning_Partial_Override" {
  flavor:   lathe
  units:    metric
  material: "EN8" (180 HB)
}
stock { form: round_bar, dia: 45mm, stick_out: 80mm }
tools {
  tool od_rough  { type: od_turn,   insert: "CNMG120408", hand: right, nose_rad: 0.8mm }
  tool od_thread { type: od_thread, form: "ISO_60", pitch_range: 1.0mm..3.0mm }
}
profile p_od (side: od) {
  start dia 0mm,  z 0mm
  line  dia 24mm, z 0mm
  line  dia 24mm, z -30mm
  line  dia 40mm, z -30mm
  line  dia 40mm, z -60mm
}
setup "Op 1" {
  workholding { chuck: hard_3jaw, grip_len: 20mm, jaw_face_z: -70mm }
  safety { safe_index: (dia 160mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2200 rpm }

  step "Partially explicit rough turn & thread" {
    turn_rough {
      tool:      od_rough
      profile:   p_od
      speed:     195 m/min
      leave_dia: 0.8mm
      coolant:   through_spindle
    }
    thread {
      tool:          od_thread
      side:          od
      spec:          "M24x1.5"
      z_start:       -1.5mm
      z_end:         -25mm
      spring_passes: 4
      infeed:        alternating
    }
  }
}
"#;

    let (rep, exp_opt) = validate_source_for_controller(src, Some("syntec_22ta"));
    assert!(rep.ok(), "validation failed:\n{}", rep.format_human());
    let exp = exp_opt.expect("expanded program");

    // Explicit setup safety.max_spindle MUST remain 2200 rpm
    assert_eq!(
        exp.setups[0]
            .safety
            .get("max_spindle")
            .and_then(EvalVal::as_qty)
            .unwrap()
            .value,
        2200.0
    );

    let tr = &exp.setups[0].steps[0].ops[0];
    assert_eq!(tr.fields.get("speed").and_then(EvalVal::as_qty).unwrap().value, 195.0);
    assert_eq!(tr.fields.get("leave_dia").and_then(EvalVal::as_qty).unwrap().value, 0.8);
    assert_eq!(tr.fields.get("coolant").and_then(EvalVal::as_str), Some("through_spindle"));
    // Omitted fields must be auto-derived
    assert!(tr.fields.contains_key("feed"));
    assert!(tr.fields.contains_key("doc"));
    assert!(tr.fields.contains_key("leave_z"));

    let th = &exp.setups[0].steps[0].ops[1];
    assert_eq!(th.fields.get("spring_passes").and_then(EvalVal::as_qty).unwrap().value, 4.0);
    assert_eq!(th.fields.get("infeed").and_then(EvalVal::as_str), Some("alternating"));
    assert_eq!(
        th.fields.get("speed").and_then(EvalVal::as_qty).unwrap().dimension,
        Dimension::SpindleSpeed
    );
    assert!(th.fields.contains_key("first_pass"));
    assert!(th.fields.contains_key("min_pass"));

    // Compile transparency MUST NOT claim explicit fields were auto-derived
    let res = compile_program_full(src, Some("syntec_22ta"), None, None, Some(false), Some("standard"));
    assert!(res.ok, "compile failed:\n{}", res.validation.format_human());
    let tr_auto = res.auto_derived_ops.iter().find(|o| o.op_kind == "turn_rough").unwrap();
    let tr_names: Vec<&str> = tr_auto.fields.iter().map(|f| f.field.as_str()).collect();
    assert!(!tr_names.contains(&"speed"));
    assert!(!tr_names.contains(&"leave_dia"));
    assert!(!tr_names.contains(&"coolant"));
    assert!(!tr_names.contains(&"max_spindle"));
    assert!(tr_names.contains(&"feed"));
    assert!(tr_names.contains(&"doc"));

    let th_auto = res.auto_derived_ops.iter().find(|o| o.op_kind == "thread").unwrap();
    let th_names: Vec<&str> = th_auto.fields.iter().map(|f| f.field.as_str()).collect();
    assert!(!th_names.contains(&"spring_passes"));
    assert!(!th_names.contains(&"infeed"));
    assert!(th_names.contains(&"speed"));
    assert!(th_names.contains(&"first_pass"));
}

#[test]
fn combined_mill_turn_program_uses_both_turning_and_milling_auto_defaults() {
    let src = r#"clearnc v1

program "Intent_Only_INTEGREX_Hub" {
  flavor:   mill_turn
  units:    metric
  material: "4140 Alloy Steel" (28 HRC)
  author:   engineer
}

machine {
  kinematics:           integrex_mill_turn_bc
  b_limits:             -30deg..210deg
  c_limits:             -360deg..360deg
  has_sub_spindle:      true
  clearance_sphere_rad: 150mm
}

params {
  face_allow = 1.5mm
}

stock {
  form:      round_bar
  dia:       50mm
  stick_out: 105mm
}

tools {
  tool od_rough  { type: od_turn,       insert: "CNMG120408", nose_rad: 0.8mm, hand: right }
  tool od_finish { type: od_turn,       insert: "DNMG150404", nose_rad: 0.4mm, hand: right }
  tool od_groove { type: od_groove,     width: 3mm, max_depth: 10mm }
  tool od_thread { type: od_thread,     form: "ISO_60" }
  tool cutoff    { type: part_off,      width: 3mm, max_dia: 60mm }
  tool em10      { type: flat_end_mill, dia: 10mm, flutes: 4, flute_len: 22mm, reach: 38mm, holder_dia: 32mm, holder_len: 42mm, center_cutting: true }
  tool d6        { type: twist_drill,   dia: 6mm, flute_len: 30mm, reach: 45mm, max_depth: 35mm, holder_dia: 28mm, holder_len: 38mm }
  tool d16       { type: twist_drill,   dia: 16mm, flute_len: 45mm, reach: 55mm, max_depth: 45mm }
  tool bore14    { type: id_bore,       min_bore: 14mm, max_reach: 35mm, nose_rad: 0.4mm }
}

profile hub_od (side: od) {
  start dia 0mm,  z 0mm
  line  dia 24mm, z 0mm,    chamfer 1.5mm
  line  dia 24mm, z -24mm
  line  dia 36mm, z -24mm,  fillet 2mm
  line  dia 36mm, z -52mm
  line  dia 46mm, z -52mm,  chamfer 1.5mm
  line  dia 46mm, z -82mm
}

profile rear_bore (side: id) {
  start dia 22mm, z -79mm
  line  dia 22mm, z -63mm
}

contour wrench_flat {
  rect center: (0mm, 0mm), size: (14mm, 38mm), corner_rad: 2mm
}

setup "Single-Channel Intent-Only Multi-Tasking" {
  workholding {
    main_chuck:     hard_3jaw
    grip_len:       25mm
    jaw_face_z:     -95mm
    sub_spindle:    true
    sub_jaw_face_z: 120mm
  }

  datum { work_offset: G54 }

  safety {
    safe_index:    (dia 150mm, z 50mm)
    clearance_rad: 2mm
    clearance_z:   2mm
    retract_z:     25mm
    jaw_margin:    3mm
    cut_direction: climb
  }

  step "Op 1 Turning (Intent Only)" {
    face        { tool: od_rough,  to_z: 0mm }
    turn_rough  { tool: od_rough,  profile: hub_od }
    turn_finish { tool: od_finish, profile: hub_od }
    groove      { tool: od_groove, z_start: -21mm, width: 3mm, to_dia: dia 20.5mm }
    thread      { tool: od_thread, side: od, spec: "M24x1.5", z_start: -1.5mm, z_end: -20mm }
  }

  step "B90 Live Milling & Radial Drilling (Intent Only)" {
    work_plane "Wrench_Flat_C0" (tilt_b: 90deg, rotate_c: 0deg, origin: (23mm, 0mm, -65mm)) {
      pocket { tool: em10, boundary: wrench_flat, z_bottom: -3mm }
    }
    work_plane "Radial_Oil_Port" (tilt_b: 90deg, rotate_c: 90deg, origin: (0mm, 18mm, -36mm)) {
      drill { tool: d6, at: [(0mm, 0mm)], depth: 15mm }
    }
  }

  step "Sub-Spindle Handoff & Op 2 Turning (Intent Only)" {
    part_transfer {
      sub_grip_len:  20mm
      part_off_tool: cutoff
      at_z:          -80mm
    }
    back_face   { tool: od_finish, to_z: -79mm }
    drill       { tool: d16, depth: 18mm }
    bore_finish { tool: bore14, profile: rear_bore }
  }
}
"#;

    let res = compile_program_full(
        src,
        Some("mazak_integrex_i200st"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    assert!(
        res.ok,
        "Combined mill-turn intent-only program failed:\n{}",
        res.validation.format_human()
    );
    let sim = res.simulation.as_ref().expect("simulation missing");
    assert_eq!(sim.collision_count, 0, "Expected 0 collisions: {:?}", sim.collisions);

    let gcv = res.gcode_verification.as_ref().expect("gcode_verification missing");
    assert!(
        gcv.ok && gcv.sim_collisions_total == 0 && gcv.part_gouges_total == 0,
        "Mill-turn gcode_verify failed: {:?}",
        gcv.issues
    );

    // Verify BOTH turning ops AND live milling ops are auto-derived seamlessly
    let kinds: Vec<&str> = res.auto_derived_ops.iter().map(|o| o.op_kind.as_str()).collect();
    for expected in [
        "face",
        "turn_rough",
        "turn_finish",
        "groove",
        "thread",
        "pocket",
        "drill",
        "part_transfer",
        "back_face",
        "bore_finish",
    ] {
        assert!(
            kinds.contains(&expected),
            "Expected '{expected}' in mill-turn auto_derived_ops, got: {kinds:?}"
        );
    }

    // Centerline Op 2 drill (d16) must use mm/rev; live radial drill (d6) must use mm/min!
    let live_drill = res
        .auto_derived_ops
        .iter()
        .find(|o| o.op_kind == "drill" && o.tool_name == "d6")
        .expect("live radial drill auto op");
    assert!(
        live_drill.fields.iter().any(|f| f.field == "feed" && f.value.contains("mm/min")),
        "Live mill-turn drill should derive mm/min feed: {:?}",
        live_drill.fields
    );
    let center_drill_op = res
        .auto_derived_ops
        .iter()
        .find(|o| o.op_kind == "drill" && o.tool_name == "d16")
        .expect("centerline sub-spindle drill auto op");
    assert!(
        center_drill_op.fields.iter().any(|f| f.field == "feed" && f.value.contains("mm/rev")),
        "Centerline sub-spindle drill should derive mm/rev feed: {:?}",
        center_drill_op.fields
    );

    let nc = canonical_gcode(res.gcode.as_ref().expect("gcode missing"));
    assert!(nc.contains("G50 S"), "Expected G50 S clamp in mill-turn G-code");
    assert!(nc.contains("G96 S"), "Expected G96 CSS in mill-turn G-code");
    assert!(nc.contains("(AUTO: "), "Expected (AUTO: ...) comments in mill-turn G-code");
    for line in nc.lines().filter(|l| l.contains("(AUTO:")) {
        assert_eq!(line.matches('(').count(), 1, "No nested '(' in ISO comment: {line}");
        assert_eq!(line.matches(')').count(), 1, "No nested ')' in ISO comment: {line}");
    }
}

#[test]
fn centerline_ream_tap_id_thread_and_heavy_stock_rpm_cap_work_safely() {
    let src = r#"clearnc v1
program "Heavy_Stock_ID_Tap_Ream" {
  flavor:   lathe
  units:    metric
  material: "SUS304" (170 HB)
}
stock { form: round_bar, dia: 140mm, stick_out: 90mm }
tools {
  tool od_rough  { type: od_turn,      insert: "CNMG120408", hand: right, nose_rad: 0.8mm }
  tool drill_85  { type: twist_drill,  dia: 8.5mm, max_depth: 50mm }
  tool tap_m10   { type: rigid_tap,    spec: "M10x1.5", max_depth: 40mm, lead_threads: 2.5 }
  tool ream_10   { type: reamer,       dia: 10.0mm, max_depth: 40mm }
}
setup "Op 1" {
  workholding { chuck: hard_3jaw, grip_len: 25mm, jaw_face_z: -80mm }
  safety { safe_index: (dia 220mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm }
  step "Face heavy Ø140mm stainless bar" {
    face { tool: od_rough, to_z: 0mm }
  }
  step "Centerline drill and tap M10x1.5" {
    drill { tool: drill_85, depth: 30mm }
    tap   { tool: tap_m10,  depth: 18mm }
  }
}
"#;
    let res = compile_program_full(src, Some("syntec_22ta"), None, None, Some(false), Some("standard"));
    assert!(res.ok, "Heavy SUS304 lathe compile failed:\n{}", res.validation.format_human());

    // Ø140mm heavy stock must receive a conservative max_spindle clamp <= 1200 rpm
    let (_, exp_opt) = validate_source_for_controller(src, Some("syntec_22ta"));
    let exp = exp_opt.unwrap();
    let max_sp = exp.setups[0]
        .safety
        .get("max_spindle")
        .and_then(EvalVal::as_qty)
        .unwrap()
        .value;
    assert!(
        max_sp <= 1200.0,
        "Heavy Ø140mm bar should get conservative max_spindle <= 1200 rpm, got {max_sp}"
    );

    // Tap must auto-derive fixed RPM + exact 1.5 mm/rev pitch feed
    let tap_op = &exp.setups[0].steps[1].ops[1];
    assert_eq!(tap_op.fields.get("speed").and_then(EvalVal::as_qty).unwrap().dimension, Dimension::SpindleSpeed);
    let tap_feed = tap_op.fields.get("feed").and_then(EvalVal::as_qty).unwrap();
    assert_eq!(tap_feed.dimension, Dimension::FeedPerRev);
    assert!((tap_feed.value - 1.5).abs() < 1e-6);

    // Reamer test on separate setup
    let ream_src = r#"clearnc v1
program "Centerline_Ream_Auto" {
  flavor:   lathe
  units:    metric
  material: "6061-T6"
}
stock { form: round_bar, dia: 40mm, stick_out: 60mm }
tools {
  tool d98    { type: twist_drill, dia: 9.8mm, max_depth: 45mm }
  tool ream10 { type: reamer,      dia: 10.0mm, max_depth: 45mm }
}
setup "Op 1" {
  workholding { chuck: hard_3jaw, grip_len: 20mm, jaw_face_z: -50mm }
  safety { safe_index: (dia 150mm, z 40mm), clearance_rad: 2mm, clearance_z: 2mm }
  step "Drill and ream" {
    drill { tool: d98,    depth: 28mm }
    ream  { tool: ream10, depth: 24mm }
  }
}
"#;
    let r_ream = compile_program_full(ream_src, Some("syntec_22ta"), None, None, Some(false), Some("standard"));
    assert!(r_ream.ok, "Ream auto compile failed:\n{}", r_ream.validation.format_human());
    assert!(r_ream.auto_derived_ops.iter().any(|o| o.op_kind == "ream"));
}

#[test]
fn id_groove_id_thread_corner_break_and_safety_guard_preservation() {
    // 1. Intent-only ID groove + ID thread + corner_break compile cleanly with 0 errors/collisions
    let id_src = r#"clearnc v1
program "Intent_ID_Thread_Groove_CornerBreak" {
  flavor:   lathe
  units:    metric
  material: "EN8" (180 HB)
}
stock { form: round_bar, dia: 45mm, stick_out: 72mm }
tools {
  tool od_rough  { type: od_turn,      insert: "CNMG120408", hand: right, nose_rad: 0.8mm }
  tool od_finish { type: od_turn,      insert: "VNMG160404", hand: right, nose_rad: 0.4mm }
  tool drill_18  { type: twist_drill,  dia: 18.0mm, max_depth: 70mm }
  tool bore_bar  { type: id_bore,      insert: "DCMT11T304", hand: right, min_bore: 16mm, max_reach: 55mm, nose_rad: 0.4mm }
  tool id_groove { type: id_groove,    width: 3.0mm, max_depth: 6mm, min_bore: 18mm, max_reach: 55mm }
  tool id_thread { type: id_thread,    form: "ISO_60", pitch_range: 1.5mm..3.0mm, tip_offset: 4.0mm, min_bore: 18mm, max_reach: 55mm, hand: right }
}
profile body_id (side: id) {
  start dia 25.95mm, z 0mm
  line  dia 21.95mm, z -2.0mm
  line  dia 21.95mm, z -44.0mm
  line  dia 18.0mm,  z -44.0mm
}
setup "Op 1 - Internal Threading Intent Only" {
  workholding { chuck: hard_3jaw, grip_len: 25mm, jaw_face_z: -62mm }
  safety { safe_index: (dia 160mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm }
  step "Face, corner break, drill, bore, ID groove, ID M24x2 thread" {
    face         { tool: od_rough,  to_z: 0mm }
    corner_break { tool: od_finish, side: od, at_dia: dia 45mm, at_z: 0mm, kind: chamfer, size: 1.0mm }
    drill        { tool: drill_18,  depth: 48mm }
    bore_rough   { tool: bore_bar,  profile: body_id }
    bore_finish  { tool: bore_bar,  profile: body_id }
    groove       { tool: id_groove, side: id, z_start: -36mm, width: 5.0mm, to_dia: dia 24.4mm }
    thread       { tool: id_thread, side: id, spec: "M24x2", class: "6H", cycle: g76, z_start: 0mm, z_end: -36mm }
  }
}
"#;
    let res = compile_program_full(id_src, Some("syntec_22ta"), None, None, Some(false), Some("standard"));
    assert!(
        res.ok,
        "Intent-only ID groove + ID thread + corner_break failed:\n{}",
        res.validation.format_human()
    );
    let sim = res.simulation.as_ref().expect("sim");
    assert_eq!(sim.collision_count, 0, "Unexpected collisions: {:?}", sim.collisions);
    let gcv = res.gcode_verification.as_ref().expect("gcode_verify");
    assert!(gcv.ok && gcv.sim_collisions_total == 0 && gcv.part_gouges_total == 0, "Verify failed: {:?}", gcv.issues);
    assert!(res.auto_derived_ops.iter().any(|o| o.op_kind == "corner_break"));
    assert!(res.auto_derived_ops.iter().any(|o| o.op_kind == "groove"));
    let id_th = res.auto_derived_ops.iter().find(|o| o.op_kind == "thread").unwrap();
    assert!(id_th.fields.iter().any(|f| f.field == "speed" && f.value.ends_with("rpm")));
    assert!(id_th.fields.iter().any(|f| f.field == "first_pass"));
    assert!(id_th.fields.iter().any(|f| f.field == "spring_passes"));

    // 2. Explicit CSS without safety.max_spindle MUST still fail with CNC-L01!
    let explicit_css_no_clamp = r#"clearnc v1
program "Explicit_CSS_No_MaxRpm" { flavor: lathe, units: metric, material: "EN8" }
stock { form: round_bar, dia: 40mm, stick_out: 60mm }
tools { tool od { type: od_turn, insert: "CNMG120408" } }
setup "Op 1" {
  safety { safe_index: (dia 150mm, z 40mm) }
  step "Face" { face { tool: od, from_z: 1mm, to_z: 0mm, doc: 1mm, speed: 180 m/min, feed: 0.2 mm/rev } }
}
"#;
    let (rep_css, _) = validate_source_for_controller(explicit_css_no_clamp, Some("syntec_22ta"));
    assert!(!rep_css.ok(), "Explicit CSS without max_spindle must still fail");
    assert!(rep_css.diagnostics.iter().any(|d| d.code == "CNC-L01"));

    // 3. Missing mandatory geometry (`depth` on centerline drill) MUST still fail with CNC-U14!
    let missing_depth = r#"clearnc v1
program "Lathe_Drill_No_Depth" { flavor: lathe, units: metric, material: "EN8" }
stock { form: round_bar, dia: 40mm, stick_out: 60mm }
tools { tool d10 { type: twist_drill, dia: 10mm, max_depth: 50mm } }
setup "Op 1" {
  safety { safe_index: (dia 150mm, z 40mm) }
  step "Drill" { drill { tool: d10 } }
}
"#;
    let (rep_u14, _) = validate_source_for_controller(missing_depth, Some("syntec_22ta"));
    assert!(!rep_u14.ok(), "Lathe drill omitting depth must still fail");
    assert!(rep_u14.diagnostics.iter().any(|d| d.code == "CNC-U14"));
}
