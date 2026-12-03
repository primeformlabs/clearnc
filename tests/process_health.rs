use std::path::PathBuf;

use clearnc::{compile_program, CompileOptions, compile_program_with_config};

fn read_example(name: &str) -> String {
    let mut p = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    p.push("examples");
    p.push(name);
    std::fs::read_to_string(p).expect("read example file")
}

fn shaft_304_ss_source(
    cd_rpm: f64,
    cd_feed: f64,
    rough_vc: f64,
    rough_feed: f64,
    rough_doc: f64,
    partoff_rpm: f64,
    partoff_feed: f64,
) -> String {
    format!(
        r#"clearnc v1

program "Shaft_189_304SS" {{
  flavor:   lathe
  units:    metric
  material: "304 Stainless Steel" (190 HB)
  author:   engineer
}}

machine {{
  turret:        rear_slant
  tool_mounting: upright
  headstock:     left
}}

stock {{
  form:      round_bar
  dia:       40mm
  stick_out: 110mm
}}

tools {{
  tool od_rough  {{ type: od_turn,      insert: "CNMG120408", hand: left, nose_rad: 0.8mm, approach: 95deg }}
  tool od_finish {{ type: od_turn,      insert: "VNMG160404", hand: left, nose_rad: 0.4mm, approach: 93deg }}
  tool center_3  {{ type: center_drill, dia: 3.15mm, body_dia: 8mm, angle: 60deg, max_depth: 10mm }}
  tool cutoff    {{ type: part_off,     width: 3.0mm, max_dia: 50mm }}
}}

profile shaft_189 (side: od) {{
  start dia 12mm, z 0mm
  line  dia 24mm, z 0mm
  line  dia 24mm, z -40mm
  line  dia 28mm, z -40mm
  line  dia 28mm, z -90mm
}}

setup "Op 1 - 304 SS Shaft" {{
  workholding {{
    chuck:      hard_3jaw
    grip_len:   25mm
    jaw_face_z: -102mm
  }}

  datum {{
    z_zero: finished_front_face
  }}

  safety {{
    safe_index:    (dia 160mm, z 60mm)
    clearance_rad: 2mm
    clearance_z:   2mm
    max_spindle:   2800 rpm
    jaw_margin:    3mm
  }}

  step "Center-drill live center seat" {{
    center_drill {{
      tool:    center_3
      depth:   4.5mm
      speed:   {cd_rpm} rpm
      feed:    {cd_feed} mm/rev
      coolant: flood
    }}
  }}

  step "Engage tailstock" {{
    tailstock {{
      action:   engage
      center_z: 8mm
    }}
  }}

  step "Rough turn OD" {{
    turn_rough {{
      tool:      od_rough
      profile:   shaft_189
      doc:       {rough_doc}mm
      leave_dia: 0.8mm
      leave_z:   0.15mm
      speed:     {rough_vc} m/min
      feed:      {rough_feed} mm/rev
      coolant:   flood
    }}
  }}

  step "Retract tailstock" {{
    tailstock {{
      action: retract
    }}
  }}

  step "Part off finished shaft" {{
    part_off {{
      tool:    cutoff
      at_z:    -90mm
      to_dia:  dia 0mm
      speed:   {partoff_rpm} rpm
      feed:    {partoff_feed} mm/rev
      coolant: flood
    }}
  }}
}}
"#
    )
}

#[test]
fn stainless_304_flags_aggressive_center_drill_shallow_doc_and_slow_partoff() {
    let src = shaft_304_ss_source(1400.0, 0.08, 145.0, 0.20, 0.5, 400.0, 0.06);
    let res = compile_program(&src, Some("syntec_22ta"), None, Some(5101));
    let health = res.process_health.expect("process_health must be present");

    assert_eq!(health.material_family, "Stainless Steel");
    assert_eq!(health.ops.len(), 3, "expected center_drill, turn_rough, part_off");
    assert!(
        health.risk_count + health.caution_count >= 3,
        "all three flawed ops should be flagged, got {:?}",
        health
    );

    // 1) Aggressive Ø3.15 center drill at 1400 rpm / 0.08 mm/rev
    let cd = health.ops.iter().find(|o| o.op_kind == "center_drill").expect("center_drill");
    assert!(
        matches!(cd.speed.status.as_str(), "high" | "risk"),
        "center_drill 1400 rpm should be flagged high/risk, got {} ({:?})",
        cd.speed.status,
        cd.speed
    );
    assert!(
        matches!(cd.feed.status.as_str(), "high" | "risk"),
        "center_drill 0.08 mm/rev should be flagged high/risk, got {} ({:?})",
        cd.feed.status,
        cd.feed
    );

    // 2) Shallow 0.5mm DOC on 0.8R insert in 304 SS
    let rough = health.ops.iter().find(|o| o.op_kind == "turn_rough").expect("turn_rough");
    let doc_g = rough.doc.as_ref().expect("turn_rough doc gauge");
    assert_eq!(doc_g.status, "low", "0.5mm DOC on 0.8R insert in 304 SS must be flagged low");
    assert!(
        doc_g
            .note
            .as_deref()
            .unwrap_or("")
            .contains("DOC smaller than insert nose radius"),
        "unexpected doc note: {:?}",
        doc_g.note
    );

    // 3) Slow 400 rpm carbide part-off on Ø28mm OD (< 45 m/min built-up edge risk)
    let po = health.ops.iter().find(|o| o.op_kind == "part_off").expect("part_off");
    assert_eq!(
        po.speed.status, "low",
        "400 rpm carbide part-off on Ø28mm 304 SS must be flagged low, got {:?}",
        po.speed
    );
    assert!(
        po.speed.actual_vc_m_min.unwrap_or(999.0) < 45.0,
        "actual Vc at 400 rpm on Ø28mm should be < 45 m/min"
    );

    // 4) Applying balanced presets from all 3 ops makes EVERY op land in optimal!
    let tuned_src = shaft_304_ss_source(
        cd.presets.balanced.speed,
        cd.presets.balanced.feed,
        rough.presets.balanced.speed,
        rough.presets.balanced.feed,
        rough.presets.balanced.doc.expect("rough balanced doc"),
        po.presets.balanced.speed,
        po.presets.balanced.feed,
    );
    let tuned_res = compile_program(&tuned_src, Some("syntec_22ta"), None, Some(5101));
    assert!(
        tuned_res.ok,
        "tuned program should compile cleanly, diagnostics: {:?}",
        tuned_res.validation.diagnostics
    );
    let tuned_health = tuned_res.process_health.expect("tuned process_health");

    for op in &tuned_health.ops {
        assert_eq!(
            op.overall_status, "optimal",
            "expected op '{}' to be optimal after balanced preset, got {} (note: {}, speed: {:?}, feed: {:?}, doc: {:?}, load: {}%, defl: {}um)",
            op.op_kind, op.overall_status, op.summary_note, op.speed, op.feed, op.doc, op.spindle_load_pct, op.deflection_um
        );
    }
    assert_eq!(tuned_health.overall_status, "optimal");
    assert_eq!(tuned_health.optimal_count, tuned_health.ops.len());
    assert_eq!(tuned_health.caution_count, 0);
    assert_eq!(tuned_health.risk_count, 0);
}

#[test]
fn sensor_bracket_mill3_produces_valid_health_gauges_and_deflection() {
    let src = read_example("sensor_bracket_mill3.cnc");
    let opts = CompileOptions {
        controller: Some("mitsubishi_m80".into()),
        optimize_tool_changes: Some(true),
        ..Default::default()
    };
    let res = compile_program_with_config(&src, &opts);
    assert!(res.ok, "sensor_bracket_mill3 should compile cleanly");
    let health = res.process_health.expect("process_health must be present");

    assert_eq!(health.flavor, "mill_3axis");
    assert_eq!(health.material_family, "Aluminum Alloy");
    assert!(health.machine_power_kw > 0.0);
    assert!(health.total_cycle_s > 0.0);
    assert!(health.ops.len() >= 8, "expected >= 8 milling ops, got {}", health.ops.len());

    let pocket = health.ops.iter().find(|o| o.op_kind == "pocket").expect("pocket op");
    assert!(pocket.is_milling);
    assert!(pocket.spindle_load_pct > 0.0 && pocket.spindle_load_pct.is_finite());
    assert!(pocket.deflection_um > 0.0 && pocket.deflection_um.is_finite());
    assert!(pocket.mrr_cm3_min > 0.0 && pocket.mrr_cm3_min.is_finite());
    assert!(pocket.est_cycle_s > 0.0 && pocket.est_cycle_s.is_finite());
    assert!(pocket.doc.is_some(), "pocket should have step_down gauge");
    assert_eq!(pocket.editable_fields.doc_key.as_deref(), Some("step_down"));
    assert!(pocket.feed.actual_fz_mm_tooth.unwrap_or(0.0) > 0.0);
    assert!(pocket.presets.balanced.speed > 0.0);
    assert!(pocket.presets.balanced.feed > 0.0);
    assert!(pocket.presets.balanced.doc.unwrap_or(0.0) > 0.0);

    // Tap op should be pitch-locked (feed_key = None)
    let tap = health.ops.iter().find(|o| o.op_kind == "tap").expect("tap op");
    assert!(tap.editable_fields.feed_key.is_none());
}

#[test]
fn all_four_flavors_produce_finite_process_health_reports() {
    let cases = [
        ("tailstock_shaft_lathe.cnc", Some("syntec_22ta")),
        ("drive_shaft_lathe.cnc", Some("fanuc_lathe")),
        ("sensor_bracket_mill3.cnc", Some("mitsubishi_m80")),
        ("manifold_5sided_mill5.cnc", Some("fanuc_5axis")),
        ("drive_hub_integrex_i200st.cnc", Some("mazak_integrex_i200st")),
    ];
    for (file, ctrl) in cases {
        let src = read_example(file);
        let res = compile_program(&src, ctrl, None, Some(1001));
        assert!(res.ok, "{file} failed to compile");
        let health = res.process_health.expect("process_health");
        assert!(!health.ops.is_empty(), "{file} should have ops");
        assert!(health.total_cycle_s.is_finite() && health.total_cycle_s > 0.0);
        assert!(health.peak_load_pct.is_finite() && health.peak_load_pct >= 0.0);
        assert!(health.peak_deflection_um.is_finite() && health.peak_deflection_um >= 0.0);
        for op in &health.ops {
            assert!(op.speed.prog_value.is_finite());
            assert!(op.feed.prog_value.is_finite());
            assert!(op.spindle_load_pct.is_finite());
            assert!(op.deflection_um.is_finite());
            assert!(op.mrr_cm3_min.is_finite());
            assert!(op.est_cycle_s.is_finite() && op.est_cycle_s > 0.0);
        }
    }
}
