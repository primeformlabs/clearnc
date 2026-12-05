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

#[test]
fn initial_face_uses_raw_stock_diameter_and_facing_mechanics() {
    // Ø40mm raw 6061-T6 bar sticking out 225mm, turned down to Ø19mm at Z=0 AFTER facing & tailstock engage.
    // Initial S1 - Face must evaluate stiffness against full Ø40mm raw stock (not finished Ø19mm tip)
    // and facing's axial-dominant cut load, landing cleanly in the green zone.
    let src = r#"
clearnc v1

program "Stepped_Shaft_Face_Test" {
  flavor:   lathe
  units:    metric
  material: "AL6061-T6"
}

stock {
  form:      round_bar
  dia:       40mm
  stick_out: 225mm
}

tools {
  tool t01 { type: od_turn, insert: "CNMG120404", hand: right, nose_rad: 0.4mm, approach: 95deg }
  tool t02 { type: center_drill, dia: 3.15mm, max_depth: 10mm }
}

profile od_main (side: od) {
  start dia 0mm, z 0mm
  line  dia 19mm, z 0mm
  line  dia 19mm, z -50mm
  line  dia 32mm, z -50mm
  line  dia 32mm, z -189mm
}

setup "Op 1" {
  workholding {
    chuck:      hard_3jaw
    grip_len:   22mm
    jaw_face_z: -225mm
  }
  datum { origin: "Z0 front face" }
  safety {
    max_spindle: 3500rpm
    safe_index:  (dia 160mm, z 80mm)
  }

  step "S1 - Face" {
    face {
      tool:  t01
      to_z:  0mm
      doc:   1mm
      feed:  0.2mm/rev
      speed: 387m/min
    }
  }

  step "S2 - Center drill" {
    center_drill {
      tool:  t02
      depth: 4mm
      feed:  0.08mm/rev
      speed: 1400rpm
    }
  }

  step "S3 - Engage tailstock" {
    tailstock { action: engage }
  }

  step "S4 - Rough OD" {
    turn_rough {
      tool:      t01
      profile:   od_main
      doc:       1.5mm
      leave_dia: 0.4mm
      feed:      0.22mm/rev
      speed:     350m/min
    }
  }

  step "S5 - Retract tailstock" {
    tailstock { action: retract }
  }
}
"#;

    let res = compile_program(src, Some("syntec_22ta"), None, Some(1001));
    assert!(res.ok, "program failed: {:?}", res.validation.diagnostics);
    let health = res.process_health.expect("process_health");
    let face_op = health.ops.iter().find(|o| o.op_kind == "face").expect("face op");

    assert!(
        face_op.deflection_um < 25.0,
        "Initial face on raw Ø40mm bar should have realistic ~12-15 µm deflection, not finished-tip ~450 µm; got {} µm",
        face_op.deflection_um
    );
    assert_eq!(face_op.deflection_status, "optimal");
    assert_eq!(
        face_op.overall_status, "optimal",
        "Healthy initial facing pass should be optimal/green, got {} ({})",
        face_op.overall_status, face_op.summary_note
    );
}

#[test]
fn extreme_slender_unsupported_face_still_flags_face_chatter_not_taper() {
    let src = r#"
clearnc v1

program "Slender_Face_Chatter" {
  flavor:   lathe
  units:    metric
  material: "AL6061-T6"
}

stock {
  form:      round_bar
  dia:       16mm
  stick_out: 180mm
}

tools {
  tool t01 { type: od_turn, insert: "CNMG120408", hand: right, nose_rad: 0.8mm, approach: 95deg }
}

setup "Op 1" {
  workholding {
    chuck:      hard_3jaw
    grip_len:   20mm
    jaw_face_z: -180mm
  }
  datum { origin: "Z0 front face" }
  safety {
    max_spindle: 3500rpm
    safe_index:  (dia 160mm, z 80mm)
  }

  step "S1 - Heavy Face" {
    face {
      tool:  t01
      to_z:  0mm
      doc:   2.5mm
      feed:  0.3mm/rev
      speed: 350m/min
    }
  }
}
"#;

    let res = compile_program(src, Some("syntec_22ta"), None, Some(1001));
    assert!(res.ok, "program failed: {:?}", res.validation.diagnostics);
    let health = res.process_health.expect("process_health");
    let face_op = health.ops.iter().find(|o| o.op_kind == "face").expect("face op");

    assert!(
        face_op.deflection_um > 80.0,
        "Extreme L/D=11.25 unsupported facing should still exceed 80 µm chatter threshold, got {} µm",
        face_op.deflection_um
    );
    assert_eq!(face_op.deflection_status, "risk");
    assert!(
        face_op.summary_note.contains("face chatter"),
        "Facing warning should report face chatter (not OD taper), got: {}",
        face_op.summary_note
    );
    assert!(
        !face_op.summary_note.contains("taper"),
        "Facing warning must not say taper, got: {}",
        face_op.summary_note
    );
}

#[test]
fn cantilevered_od_turn_skips_zero_diameter_centerline_start() {
    let src = r#"
clearnc v1

program "Short_Cantilever_Shaft" {
  flavor:   lathe
  units:    metric
  material: "AL6061-T6"
}

stock {
  form:      round_bar
  dia:       40mm
  stick_out: 60mm
}

tools {
  tool t01 { type: od_turn, insert: "CNMG120408", hand: right, nose_rad: 0.8mm, approach: 95deg }
}

profile od_main (side: od) {
  start dia 0mm, z 0mm
  line  dia 32mm, z 0mm
  line  dia 32mm, z -45mm
}

setup "Op 1" {
  workholding {
    chuck:      hard_3jaw
    grip_len:   25mm
    jaw_face_z: -60mm
  }
  datum { origin: "Z0 front face" }
  safety {
    max_spindle: 3500rpm
    safe_index:  (dia 160mm, z 80mm)
  }

  step "S1 - Turn OD" {
    turn_rough {
      tool:      t01
      profile:   od_main
      doc:       1.5mm
      leave_dia: 0.4mm
      feed:      0.22mm/rev
      speed:     350m/min
    }
  }
}
"#;

    let res = compile_program(src, Some("syntec_22ta"), None, Some(1001));
    assert!(res.ok, "program failed: {:?}", res.validation.diagnostics);
    let health = res.process_health.expect("process_health");
    let turn_op = health.ops.iter().find(|o| o.op_kind == "turn_rough").expect("turn_rough op");

    assert!(
        turn_op.deflection_um < 5.0,
        "Short stiff Ø32mm×60mm shaft must not evaluate centerline start dia=0mm as a 4mm needle; got {} µm",
        turn_op.deflection_um
    );
    assert_eq!(turn_op.deflection_status, "optimal");
}

#[test]
fn lathe_autotune_presets_clamp_doc_and_feed_into_green_deflection() {
    // Ø24mm AL6061-T6 shaft cantilevered 115mm: at heavy-but-green DOC=3.0mm & feed=0.30mm/rev,
    // all 3 gauges are green yet deflection exceeds 25 µm.
    // Applying the Balanced (and Safe) preset must dial down DOC/feed to bring deflection into green!
    let make_src = |speed: f64, feed: f64, doc: f64| {
        format!(
            r#"
clearnc v1

program "Deflection_Autotune_Lathe" {{
  flavor:   lathe
  units:    metric
  material: "AL6061-T6"
}}

stock {{
  form:      round_bar
  dia:       30mm
  stick_out: 115mm
}}

tools {{
  tool t01 {{ type: od_turn, insert: "CNMG120404", hand: right, nose_rad: 0.4mm, approach: 95deg }}
}}

profile od_main (side: od) {{
  start dia 0mm, z 0mm
  line  dia 24mm, z 0mm
  line  dia 24mm, z -90mm
}}

setup "Op 1" {{
  workholding {{
    chuck:      hard_3jaw
    grip_len:   25mm
    jaw_face_z: -115mm
  }}
  datum {{ origin: "Z0 front face" }}
  safety {{
    max_spindle: 3500rpm
    safe_index:  (dia 140mm, z 60mm)
  }}

  step "S1 - Rough OD" {{
    turn_rough {{
      tool:      t01
      profile:   od_main
      doc:       {doc}mm
      leave_dia: 0.4mm
      feed:      {feed}mm/rev
      speed:     {speed}m/min
    }}
  }}
}}
"#
        )
    };

    let res1 = compile_program(&make_src(350.0, 0.30, 3.0), Some("syntec_22ta"), None, Some(1001));
    assert!(res1.ok, "initial program failed: {:?}", res1.validation.diagnostics);
    let op1 = res1
        .process_health
        .expect("health")
        .ops
        .into_iter()
        .find(|o| o.op_kind == "turn_rough")
        .expect("turn_rough");

    assert_eq!(op1.speed.status, "optimal");
    assert_eq!(op1.feed.status, "optimal");
    assert_eq!(op1.doc.as_ref().unwrap().status, "optimal");
    assert!(
        op1.deflection_um > 25.0,
        "Initial heavy green cut should trigger deflection caution/risk (>25 µm), got {} µm",
        op1.deflection_um
    );
    assert_ne!(op1.overall_status, "optimal");

    // Apply Balanced preset (same as clicking Auto-Tune -> Balanced) and recompile
    let bal = &op1.presets.balanced;
    let res2 = compile_program(
        &make_src(bal.speed, bal.feed, bal.doc.unwrap()),
        Some("syntec_22ta"),
        None,
        Some(1001),
    );
    assert!(res2.ok, "tuned program failed: {:?}", res2.validation.diagnostics);
    let op2 = res2
        .process_health
        .expect("health")
        .ops
        .into_iter()
        .find(|o| o.op_kind == "turn_rough")
        .expect("turn_rough");

    assert!(
        op2.deflection_um <= 25.0,
        "Balanced Auto-Tune preset must reduce lathe deflection into green (<= 25 µm), got {} µm (doc={}, feed={})",
        op2.deflection_um, bal.doc.unwrap(), bal.feed
    );
    assert_eq!(op2.deflection_status, "optimal");
    assert_eq!(op2.overall_status, "optimal", "Tuned op should be fully green: {}", op2.summary_note);
}

#[test]
fn milling_autotune_presets_clamp_stepdown_and_feed_into_green_deflection() {
    // Long-reach Ø8mm carbide endmill (reach 44mm) pocketing Mild Steel:
    // at green upper-end step_down=5.0mm & feed=1200mm/min, deflection exceeds 25 µm.
    // Balanced preset must dial back step_down/feed into green deflection!
    let make_src = |speed: f64, feed: f64, step_down: f64| {
        format!(
            r#"
clearnc v1

program "Deflection_Autotune_Mill" {{
  flavor:   mill_3axis
  units:    metric
  material: "1018 Mild Steel"
}}

stock {{
  form: block
  size: (100mm, 80mm, 30mm)
}}

tools {{
  tool em8 {{ type: flat_end_mill, dia: 8mm, flutes: 4, flute_len: 24mm, reach: 44mm }}
}}

contour main_pocket {{
  rect center: (0mm, 0mm), size: (40mm, 30mm), corner_rad: 6mm
}}

setup "Op 1" (axis: +Z) {{
  workholding {{
    type:      vise
    grip_z:    10mm
    jaw_top_z: -20mm
  }}
  datum {{
    x_zero: stock_center
    y_zero: stock_center
    z_zero: finished_top_face
  }}
  safety {{
    clearance_z: 30mm
    retract_z:   5mm
    max_spindle: 10000rpm
  }}

  step "S1 - Pocket" {{
    pocket {{
      tool:      em8
      contour:   main_pocket
      z_top:     0mm
      depth:     12mm
      step_down: {step_down}mm
      step_over: 45%
      feed:      {feed}mm/min
      speed:     {speed}rpm
    }}
  }}
}}
"#
        )
    };

    let res1 = compile_program(&make_src(5500.0, 1200.0, 5.0), Some("mitsubishi_m80"), None, Some(1001));
    assert!(res1.ok, "initial mill program failed: {:?}", res1.validation.diagnostics);
    let op1 = res1
        .process_health
        .expect("health")
        .ops
        .into_iter()
        .find(|o| o.op_kind == "pocket")
        .expect("pocket");

    assert!(
        op1.deflection_um > 25.0,
        "Initial long-reach steel pocket cut should trigger deflection (>25 µm), got {} µm",
        op1.deflection_um
    );

    let bal = &op1.presets.balanced;
    let res2 = compile_program(
        &make_src(bal.speed, bal.feed, bal.doc.unwrap()),
        Some("mitsubishi_m80"),
        None,
        Some(1001),
    );
    assert!(res2.ok, "tuned mill program failed: {:?}", res2.validation.diagnostics);
    let op2 = res2
        .process_health
        .expect("health")
        .ops
        .into_iter()
        .find(|o| o.op_kind == "pocket")
        .expect("pocket");

    assert!(
        op2.deflection_um <= 25.0,
        "Balanced Auto-Tune preset must reduce endmill deflection into green (<= 25 µm), got {} µm (step_down={}, feed={})",
        op2.deflection_um, bal.doc.unwrap(), bal.feed
    );
    assert_eq!(op2.deflection_status, "optimal");
    assert_eq!(op2.overall_status, "optimal", "Tuned mill op should be fully green: {}", op2.summary_note);
}

#[test]
fn milling_chipload_diagnostics_strictly_enclose_health_optimal_windows() {
    let materials = [
        "6061-T6",
        "SUS304",
        "Ti-6Al-4V",
        "4140 Alloy Steel",
        "1018 Mild Steel",
        "Gray Cast Iron",
        "C360 Brass",
        "Acetal Delrin",
    ];
    let ops = [
        ("face_mill", "face_mill"),
        ("pocket", "flat_end_mill"),
        ("slot", "flat_end_mill"),
        ("profile_outside", "flat_end_mill"),
        ("profile_inside", "flat_end_mill"),
        ("surface_finish", "ball_end_mill"),
        ("edge_break", "chamfer_mill"),
        ("chamfer", "chamfer_mill"),
    ];
    let dias = [1.0, 2.0, 4.0, 6.0, 10.0, 12.0, 20.0, 32.0, 50.0, 63.0, 80.0, 100.0];

    for mat in materials {
        for (op_kind, tool_type) in ops {
            for dia in dias {
                let b = clearnc::turning_geom::milling_chip_load_bounds(mat, op_kind, tool_type, dia);
                assert!(
                    b.opt_min > 0.0 && b.opt_max > b.opt_min,
                    "invalid optimal window for ({mat}, {op_kind}, Ø{dia}): {b:?}"
                );
                assert!(
                    b.diag_rubbing_min < b.opt_min * 0.97,
                    "rubbing floor ({}) overlaps Health green lower band ({}) for ({mat}, {op_kind}, Ø{dia})",
                    b.diag_rubbing_min,
                    b.opt_min * 0.97
                );
                assert!(
                    b.diag_aggressive_max > b.opt_max * 1.38,
                    "aggressive ceiling ({}) overlaps Health yellow/green band ({}) for ({mat}, {op_kind}, Ø{dia})",
                    b.diag_aggressive_max,
                    b.opt_max * 1.38
                );
            }
        }
    }
}

#[test]
fn stainless_large_face_mill_health_tune_produces_zero_conflicting_diagnostics() {
    let make_src = |face_rpm: f64, face_feed: f64, face_ap: f64, prof_feed: f64| -> String {
        format!(
            r#"clearnc v1
program "SUS304_FaceMill_Consistency" {{
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
  author:   engineer
}}
stock {{ form: block, size: (125mm, 104mm, 16mm) }}
tools {{
  tool face_63 {{ type: face_mill,     dia: 63mm, flutes: 5, reach: 40mm, max_step_over: 75% }}
  tool em_12   {{ type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 28mm, reach: 45mm, center_cutting: true }}
  tool csk_10  {{ type: chamfer_mill,  dia: 10mm, angle: 90deg, tip_rad: 0.0mm, reach: 30mm }}
}}
contour outer_profile {{ rect center: (0mm, 0mm), size: (114mm, 100mm), corner_rad: 10mm }}
setup "Op 1" (axis: +Z) {{
  workholding {{ type: vise, grip_z: 2.0mm, jaw_top_z: -13.5mm }}
  datum {{ x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }}
  safety {{ retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }}
  step "Face top to Z0" {{
    face_mill {{
      tool:      face_63
      from_z:    0.5mm
      to_z:      0mm
      step_down: {face_ap}mm
      step_over: 65%
      speed:     {face_rpm} rpm
      feed:      {face_feed} mm/min
      coolant:   flood
    }}
  }}
  step "Finish outer profile" {{
    profile_outside {{
      tool:      em_12
      contour:   outer_profile
      z_top:     0mm
      z_bottom:  -12.5mm
      step_down: 12.5mm
      lead_in:   arc(rad: 6mm)
      speed:     3000 rpm
      feed:      {prof_feed} mm/min
      coolant:   flood
    }}
  }}
  step "Break top edge" {{
    edge_break {{
      tool:    csk_10
      contour: outer_profile
      side:    outside
      z_face:  0mm
      size:    1.0mm
      speed:   5150 rpm
      feed:    770 mm/min
      coolant: flood
    }}
  }}
}}
"#
        )
    };

    // 1) Original 490 mm/min on Ø63mm 5FL SUS304 face mill -> Load & Health flags high (> 450 mm/min)
    let res_orig = compile_program(&make_src(600.0, 490.0, 1.7, 720.0), Some("mitsubishi_m80"), None, Some(1001));
    assert!(res_orig.ok, "orig compile failed: {:?}", res_orig.validation.diagnostics);
    let h_orig = res_orig.process_health.expect("health");
    let face_orig = h_orig.ops.iter().find(|o| o.op_kind == "face_mill").expect("face_mill");
    assert_eq!(face_orig.feed.opt_min, 150.0);
    assert_eq!(face_orig.feed.opt_max, 450.0);
    assert_eq!(face_orig.feed.status, "high");

    // 2) Tuning feed to 333 mm/min (0.111 mm/tooth) AND profile_outside to lower green edge (340 mm/min -> 0.0283 mm/tooth)
    // must be 100% optimal in Load & Health AND produce ZERO CNC-M14 chip-load warnings in Diagnostics!
    let res_tuned = compile_program(&make_src(600.0, 333.0, 1.7, 340.0), Some("mitsubishi_m80"), None, Some(1001));
    assert!(res_tuned.ok, "tuned compile failed: {:?}", res_tuned.validation.diagnostics);
    let m14_tuned: Vec<_> = res_tuned
        .validation
        .diagnostics
        .iter()
        .filter(|d| d.code == "CNC-M14")
        .collect();
    assert!(
        m14_tuned.is_empty(),
        "Green-tuned SUS304 face_mill / profile_outside must NOT emit CNC-M14 warnings, got: {:?}",
        m14_tuned
    );
    let h_tuned = res_tuned.process_health.expect("tuned health");
    for op in &h_tuned.ops {
        assert_eq!(
            op.overall_status, "optimal",
            "expected '{}' to be optimal, got {} ({})",
            op.op_kind, op.overall_status, op.summary_note
        );
    }

    // 3) Every Load & Health preset (Safe, Balanced, Fast) on face_mill must yield optimal Health AND 0 CNC-M14 warnings
    for (name, preset) in [
        ("safe", &face_orig.presets.safe),
        ("balanced", &face_orig.presets.balanced),
        ("fast", &face_orig.presets.fast),
    ] {
        let res_p = compile_program(
            &make_src(preset.speed, preset.feed, preset.doc.unwrap_or(1.7), 720.0),
            Some("mitsubishi_m80"),
            None,
            Some(1001),
        );
        assert!(res_p.ok, "preset '{name}' compile failed: {:?}", res_p.validation.diagnostics);
        let m14_p: Vec<_> = res_p
            .validation
            .diagnostics
            .iter()
            .filter(|d| d.code == "CNC-M14")
            .collect();
        assert!(
            m14_p.is_empty(),
            "preset '{name}' (speed={}, feed={}) must NOT trigger CNC-M14, got: {:?}",
            preset.speed,
            preset.feed,
            m14_p
        );
        let face_p = res_p
            .process_health
            .expect("preset health")
            .ops
            .into_iter()
            .find(|o| o.op_kind == "face_mill")
            .expect("face_mill");
        assert_eq!(
            face_p.overall_status, "optimal",
            "preset '{name}' should be optimal in Load & Health, got {} ({})",
            face_p.overall_status, face_p.summary_note
        );
    }

    // 4) Genuine rubbing feed (100 mm/min = 0.0333 mm/tooth < 0.040 mm/tooth) flags BOTH Load & Health AND Diagnostics
    let res_rub = compile_program(&make_src(600.0, 100.0, 1.7, 720.0), Some("mitsubishi_m80"), None, Some(1001));
    assert!(
        res_rub
            .validation
            .diagnostics
            .iter()
            .any(|d| d.code == "CNC-M14" && d.rule == "mill_rubbing_work_hardening"),
        "True rubbing feed (0.0333 mm/tooth) must trigger CNC-M14 rubbing warning, got: {:?}",
        res_rub.validation.diagnostics
    );
    let face_rub = res_rub
        .process_health
        .expect("rub health")
        .ops
        .into_iter()
        .find(|o| o.op_kind == "face_mill")
        .expect("face_mill");
    assert_eq!(face_rub.feed.status, "low");

    // 5) Genuinely aggressive insert feed (950 mm/min = 0.3167 mm/tooth > 0.300 mm/tooth) flags BOTH panels
    let res_agg = compile_program(&make_src(600.0, 950.0, 1.7, 720.0), Some("mitsubishi_m80"), None, Some(1001));
    assert!(
        res_agg
            .validation
            .diagnostics
            .iter()
            .any(|d| d.code == "CNC-M14" && d.rule == "mill_aggressive_chip_load"),
        "Excessive face_mill feed (0.3167 mm/tooth) must trigger CNC-M14 aggressive chip-load warning, got: {:?}",
        res_agg.validation.diagnostics
    );
    let face_agg = res_agg
        .process_health
        .expect("agg health")
        .ops
        .into_iter()
        .find(|o| o.op_kind == "face_mill")
        .expect("face_mill");
    assert_eq!(face_agg.feed.status, "risk");
}
