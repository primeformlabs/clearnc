use clearnc::certify::{certify_program, CertifyExecOptions, CertifyRequest, GcodeOverride};
use clearnc::machines::resolve_machine;
use clearnc::{compile_program, compile_program_with_config, validate_source, CompileOptions};

// ============================================================================
// 1. Clamp Hardware Stud Clearance (`stud_z_top`, `stud_offset`, `stud_dia`)
// ============================================================================

#[test]
fn stud_keepout_box_respects_edge_orientation_mirror_and_backward_compat() {
    let src = r#"
clearnc v1

program "Stud_Geometry_Mirror_Test" {
  flavor:   mill_3axis
  units:    metric
  material: "AL6061-T6"
}

stock {
  form: rectangular_block
  size: (200mm, 120mm, 20mm)
}

tools {
  tool dr10 { type: twist_drill, dia: 10mm, flute_len: 25mm, reach: 35mm }
}

setup "Op 1" {
  workholding {
    type: strap_clamps
    keep_out: [
      clamp(name: "edge_y", edge: "+y", at: 40mm, width: 40mm, bite: 18mm, overhang: 40mm, z_top: 18mm, stud_z_top: 48mm, stud_offset: 25mm, stud_dia: 22mm, mirror: [x, y]),
      clamp(name: "plain_x", edge: "+x", at: 0mm, width: 40mm, bite: 18mm, overhang: 40mm, z_top: 18mm)
    ]
  }
  datum { origin: "Center top" }
  safety { retract_z: 55mm, clearance_z: 2mm, max_spindle: 10000 rpm }

  step "Spot" {
    drill { tool: dr10, at: (0mm, 0mm), z_top: 0mm, depth: 5mm, speed: 3000 rpm, feed: 200 mm/min }
  }
}
"#;

    let (report, expanded) = validate_source(src);
    assert!(
        report.ok(),
        "valid stud clamp program should validate cleanly, got: {:?}",
        report.diagnostics
    );
    let exp = expanded.expect("expanded program");
    let setup = &exp.setups[0];
    let items = match setup.workholding.get("keep_out") {
        Some(clearnc::expander::EvalVal::List(l)) => l,
        other => panic!("expected keep_out list, got {:?}", other),
    };

    let clamps: Vec<clearnc::workholding_stages::StageClamp> = items
        .iter()
        .enumerate()
        .filter_map(|(i, it)| clearnc::workholding_stages::parse_clamp_eval(it, i))
        .collect();

    // 4 mirrored edge_y clamps + 1 plain_x clamp without stud_z_top
    assert_eq!(clamps.len(), 5, "expected 5 expanded clamps");

    // Plain clamp without stud_z_top must return None (100% backward compatibility)
    let plain = clamps.iter().find(|c| c.name == "plain_x").expect("plain_x");
    assert!(plain.stud_z_top.is_none());
    assert!(plain.stud_keepout_box().is_none());

    // Stock Y is [-60, +60]. For edge "+y" with bite=18mm, y_min = 60 - 18 = 42mm.
    // stud_offset = 25mm back from bite tip -> stud_cy = 42 + 25 = +67mm (7mm outside part edge).
    // stud_dia = 22mm -> r = 11mm -> Y span [56, 78].
    let px_py = clamps.iter().find(|c| c.name == "edge_y_px_py").expect("edge_y_px_py");
    let ([x0, x1], [y0, y1], sz) = px_py.stud_keepout_box().expect("stud box");
    assert!((sz - 48.0).abs() < 1e-6);
    assert!((x0 - 29.0).abs() < 1e-6 && (x1 - 51.0).abs() < 1e-6, "got X=[{x0}, {x1}]");
    assert!((y0 - 56.0).abs() < 1e-6 && (y1 - 78.0).abs() < 1e-6, "got Y=[{y0}, {y1}]");

    // Mirrored -X, -Y clamp must reflect symmetrically to X=[-51, -29], Y=[-78, -56]
    let mx_my = clamps.iter().find(|c| c.name == "edge_y_mx_my").expect("edge_y_mx_my");
    let ([mx0, mx1], [my0, my1], msz) = mx_my.stud_keepout_box().expect("mirrored stud box");
    assert!((msz - 48.0).abs() < 1e-6);
    assert!((mx0 - (-51.0)).abs() < 1e-6 && (mx1 - (-29.0)).abs() < 1e-6, "got X=[{mx0}, {mx1}]");
    assert!((my0 - (-78.0)).abs() < 1e-6 && (my1 - (-56.0)).abs() < 1e-6, "got Y=[{my0}, {my1}]");
}

#[test]
fn validator_rejects_stud_z_top_below_clamp_z_top() {
    let src = r#"
clearnc v1

program "Invalid_Stud_Height" {
  flavor:   mill_3axis
  units:    metric
  material: "AL6061-T6"
}

stock { form: rectangular_block, size: (200mm, 120mm, 20mm) }

tools {
  tool em10 { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 35mm }
}

setup "Op 1" {
  workholding {
    type: strap_clamps
    keep_out: [
      clamp(name: "bad_stud", edge: "+y", at: 0mm, width: 40mm, bite: 18mm, overhang: 40mm, z_top: 20mm, stud_z_top: 12mm)
    ]
  }
  datum { origin: "Center top" }
  safety { retract_z: 35mm, clearance_z: 2mm, max_spindle: 10000 rpm }

  step "Drill" {
    drill { tool: em10, at: (0mm, 0mm), z_top: 0mm, depth: 5mm, speed: 3000 rpm, feed: 200 mm/min }
  }
}
"#;

    let (report, _) = validate_source(src);
    assert!(!report.ok(), "stud_z_top < z_top must fail validation");
    assert!(
        report
            .diagnostics
            .iter()
            .any(|d| d.code == "CNC-M06" && d.message.contains("stud_z_top")),
        "expected CNC-M06 stud_z_top error, got: {:?}",
        report.diagnostics
    );
}

#[test]
fn validator_catches_low_retract_and_low_rapid_over_stud_and_passes_when_retracting_above() {
    let make_src = |retract_z: f64, traverse_z: f64| -> String {
        format!(
            r#"
clearnc v1

program "Stud_Rapid_Check" {{
  flavor:   mill_3axis
  units:    metric
  material: "AL6061-T6"
}}

stock {{ form: rectangular_block, size: (200mm, 120mm, 20mm) }}

tools {{
  tool em10 {{ type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 35mm }}
}}

setup "Op 1" {{
  workholding {{
    type: strap_clamps
    keep_out: [
      clamp(name: "rear_c", edge: "+y", at: 0mm, width: 40mm, bite: 18mm, overhang: 40mm, z_top: 18mm, stud_z_top: 48mm, stud_offset: 25mm, stud_dia: 22mm)
    ]
  }}
  datum {{ origin: "Center top" }}
  safety {{ retract_z: {retract_z}mm, clearance_z: 2mm, max_spindle: 10000 rpm }}

  step "Traverse across stud" {{
    raw_toolpath {{
      tool: em10
      retract_z: {retract_z}mm
      speed: 4000 rpm
      feed: 600 mm/min
      moves: [
        rapid(x: -50mm, y: 67mm, z: {traverse_z}mm),
        rapid(x: 50mm, y: 67mm, z: {traverse_z}mm)
      ]
    }}
  }}
}}
"#
        )
    };

    // 1) retract_z = 30mm clears clamp strap z_top (18mm) but hits stud_z_top (48mm)!
    let (bad_ret, _) = validate_source(&make_src(30.0, 30.0));
    assert!(!bad_ret.ok(), "retract_z=30mm below stud_z_top=48mm must fail");
    assert!(
        bad_ret
            .diagnostics
            .iter()
            .any(|d| d.code == "CNC-M07" && d.message.contains("stud_z_top")),
        "expected CNC-M07 stud error, got: {:?}",
        bad_ret.diagnostics
    );
    assert!(
        bad_ret
            .diagnostics
            .iter()
            .any(|d| d.code == "CNC-M06" && d.message.contains("protruding stud")),
        "expected CNC-M06 rapid stud collision, got: {:?}",
        bad_ret.diagnostics
    );

    // 2) retract_z = 55mm, but raw_toolpath rapid drops to Z=30mm crossing the stud mid-flight!
    let (bad_mid, _) = validate_source(&make_src(55.0, 30.0));
    assert!(!bad_mid.ok(), "low rapid at Z=30mm over stud_z_top=48mm must fail");
    assert!(
        bad_mid
            .diagnostics
            .iter()
            .any(|d| d.code == "CNC-M06" && d.message.contains("protruding stud")),
        "expected CNC-M06 mid-flight rapid stud collision, got: {:?}",
        bad_mid.diagnostics
    );

    // 3) retract_z = 55mm and traverse at Z=55mm (above stud_z_top = 48mm) -> PASSES!
    let (ok_rep, _) = validate_source(&make_src(55.0, 55.0));
    assert!(
        ok_rep.ok(),
        "retracting & traversing at Z=55mm above stud_z_top=48mm must pass, got: {:?}",
        ok_rep.diagnostics
    );
}

#[test]
fn multistage_clearance_catches_retract_below_stud_and_holder_stud_interference() {
    let make_ms_src = |retract_z: f64, hole_y: f64| -> String {
        format!(
            r#"
clearnc v1

program "MultiStage_Stud_Test" {{
  flavor:   mill_3axis
  units:    metric
  material: "AL6061-T6"
}}

stock {{ form: rectangular_block, size: (240mm, 140mm, 20mm) }}

tools {{
  tool stub_drill {{
    type: twist_drill
    dia: 10mm
    flute_len: 18mm
    reach: 28mm
    holder_dia: 60mm
  }}
}}

setup "Op 1" {{
  workholding {{
    type: strap_clamps
    clamp_clearance: 3mm
    stages: [
      stage(name: "1A", keep_out: [
        clamp(name: "ends", edge: "+x", at: 0mm, width: 40mm, bite: 18mm, overhang: 40mm, z_top: 18mm, stud_z_top: 48mm, stud_offset: 25mm, stud_dia: 22mm, mirror: [x])
      ]),
      stage(name: "1B", keep_out: [
        clamp(name: "sides", edge: "+y", at: 0mm, width: 40mm, bite: 18mm, overhang: 40mm, z_top: 18mm, stud_z_top: 48mm, stud_offset: 25mm, stud_dia: 22mm, mirror: [y])
      ])
    ]
  }}
  datum {{ origin: "Center top" }}
  safety {{ retract_z: {retract_z}mm, clearance_z: 2mm, max_spindle: 10000 rpm }}

  step "Drill holes" {{
    drill {{
      tool: stub_drill
      at: [(0mm, {hole_y}mm), (0mm, -{hole_y}mm)]
      z_top: 0mm
      depth: 8mm
      speed: 2500 rpm
      feed: 250 mm/min
    }}
  }}
}}
"#
        )
    };

    // Multi-stage retract_z=30mm clears clamp z_top=18mm, but violates stud_z_top=48mm -> CNC-M07!
    let (bad_ret, _) = validate_source(&make_ms_src(30.0, 20.0));
    assert!(!bad_ret.ok(), "multistage retract_z below stud_z_top must fail");
    assert!(
        bad_ret
            .diagnostics
            .iter()
            .any(|d| d.code == "CNC-M07" && d.message.contains("stud_z_top")),
        "expected multistage CNC-M07 stud error, got: {:?}",
        bad_ret.diagnostics
    );

    // Retract_z=55mm clears stud_z_top=48mm -> compiles cleanly!
    let res = compile_program(&make_ms_src(55.0, 20.0), Some("mitsubishi_m80"), None, Some(5201));
    assert!(
        res.ok,
        "multistage program with retract_z=55mm above stud_z_top=48mm should compile cleanly, got: {:?}",
        res.validation.diagnostics
    );
}

#[test]
fn formal_certifier_catches_low_rapid_over_clamp_stud_and_passes_above_stud() {
    // Stock 200x120x20 -> Y in [-60, +60].
    // Edge "+y" at X=0, bite=18mm -> y_min = 42mm.
    // stud_offset = 25mm -> stud center at (0, 67), stud_dia = 22mm -> X=[-11, 11], Y=[56, 78], Z=[0, 48].
    // Test with non-zero datum shift (`x_zero: stock_left, y_zero: stock_front` -> shift = (+100, +60))!
    // In G-code coordinates, stud center is at (100, 127), X=[89, 111], Y=[116, 138], Z=[0, 48].
    let src = r#"
clearnc v1

program "Certify_Stud_Test" {
  flavor:   mill_3axis
  units:    metric
  material: "AL6061-T6"
}

stock { form: rectangular_block, size: (200mm, 120mm, 20mm) }

tools {
  tool em10 { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 35mm }
}

setup "Op 1" {
  workholding {
    type: strap_clamps
    keep_out: [
      clamp(name: "rear_c", edge: "+y", at: 0mm, width: 40mm, bite: 18mm, overhang: 40mm, z_top: 18mm, stud_z_top: 48mm, stud_offset: 25mm, stud_dia: 22mm)
    ]
  }
  datum {
    work_offset: "G54"
    x_zero: stock_left
    y_zero: stock_front
    z_zero: finished_top_face
  }
  safety { retract_z: 55mm, clearance_z: 2mm, max_spindle: 10000 rpm }

  step "Drill center" {
    drill { tool: em10, at: (0mm, 0mm), z_top: 0mm, depth: 8mm, speed: 3000 rpm, feed: 250 mm/min }
  }
}
"#;

    // 1) Low rapid at Z=30.0mm (clears clamp strap z_top=18mm, collides with shifted stud at X=100, Y=127, Z<=48mm!)
    let bad_gcode = r#"%
O5202
G90 G17 G40 G49 G80 G21
G91 G28 Z0.
G90
G54
T01 M06
S3000 M03
G00 X50.000 Y127.000
G43 H01 Z55.000
G00 Z30.000
G00 X150.000 Y127.000
G00 Z55.000
M05
G91 G28 Z0.
G90
M30
%
"#;

    let bad_cert = certify_program(
        &CertifyRequest {
            source: src.to_string(),
            controller: Some("fanuc_mill".into()),
            tooling_map: None,
            tool_offsets: None,
            program_number: Some(5202),
            optimize_tool_changes: None,
            resolution: None,
            mill3_post: None,
            lathe_post: None,
            has_probe: None,
            pickup_mode: None,
            gcode_override: Some(GcodeOverride::Single(bad_gcode.to_string())),
        },
        &CertifyExecOptions {
            force_wasm_engine: true,
            ..Default::default()
        },
    );

    assert!(
        !bad_cert.ok,
        "formal certifier MUST reject rapid at Z=30mm passing through shifted clamp stud (stud_z_top=48mm)"
    );
    assert!(
        bad_cert
            .failures
            .iter()
            .any(|f| f.message.contains("rear_c_stud") || f.code.contains("KEEP_OUT")),
        "expected keep-out stud failure, got: {:?}",
        bad_cert.failures
    );

    // 2) Same XY path but retracted to Z=55.0mm (above stud_z_top=48mm) -> PASSES formal certification!
    let good_gcode = bad_gcode.replace("G00 Z30.000", "G00 Z55.000");
    let good_cert = certify_program(
        &CertifyRequest {
            source: src.to_string(),
            controller: Some("fanuc_mill".into()),
            tooling_map: None,
            tool_offsets: None,
            program_number: Some(5202),
            optimize_tool_changes: None,
            resolution: None,
            mill3_post: None,
            lathe_post: None,
            has_probe: None,
            pickup_mode: None,
            gcode_override: Some(GcodeOverride::Single(good_gcode)),
        },
        &CertifyExecOptions {
            force_wasm_engine: true,
            ..Default::default()
        },
    );

    assert!(
        good_cert.ok,
        "formal certifier MUST pass when rapid stays at Z=55mm above stud_z_top=48mm, failures: {:?}",
        good_cert.failures
    );
}

// ============================================================================
// 2. Low-RPM Spindle Torque-vs-RPM Envelope
// ============================================================================

#[test]
fn machine_spindle_envelope_follows_constant_torque_and_constant_power_curve() {
    let m80 = resolve_machine("mitsubishi_m80").expect("mitsubishi_m80");
    assert_eq!(m80.options.spindle_power_kw, Some(11.0));
    assert_eq!(m80.options.base_rpm, Some(1500.0));
    assert_eq!(m80.options.max_torque_nm, Some(70.0));
    assert_eq!(m80.options.const_power_max_rpm, Some(4500.0));
    assert_eq!(m80.kinematics.max_spindle_rpm, 8000);

    // Zone 1 — Below base speed (300 RPM <= 1500 RPM): constant torque = 70.0 Nm, power derated linearly (~2.20 kW)
    let (p_low, t_low) = m80.available_spindle_envelope(300.0);
    assert!((t_low - 70.0).abs() < 0.1, "expected 70.0 Nm below base speed, got {t_low}");
    assert!((p_low - 2.20).abs() < 0.05, "expected ~2.20 kW at 300 RPM, got {p_low}");

    // Zone 2 — Constant-power band (3000 RPM in 1500..=4500 RPM): constant power = 11.0 kW, torque = 9549.3 * 11 / 3000 = 35.01 Nm
    let (p_mid, t_mid) = m80.available_spindle_envelope(3000.0);
    assert!((p_mid - 11.0).abs() < 0.05, "expected 11.0 kW in constant-power band, got {p_mid}");
    assert!((t_mid - 35.01).abs() < 0.1, "expected ~35.01 Nm at 3000 RPM, got {t_mid}");

    // Zone 3 — Field-weakening power droop (6000 RPM > 4500 RPM): power = 11.0 * (4500 / 6000) = 8.25 kW, torque = 13.13 Nm
    let (p_hi, t_hi) = m80.available_spindle_envelope(6000.0);
    assert!((p_hi - 8.25).abs() < 0.05, "expected 8.25 kW at 6000 RPM, got {p_hi}");
    assert!((t_hi - 13.13).abs() < 0.1, "expected ~13.13 Nm at 6000 RPM, got {t_hi}");

    // Key VMC presets have explicit OEM base_rpm & max_torque_nm
    for id in ["haas_vf2ss", "fanuc_mill", "makino_f5", "makino_a51nx"] {
        let m = resolve_machine(id).unwrap_or_else(|| panic!("missing machine {id}"));
        assert!(m.options.base_rpm.is_some(), "{id} must declare explicit base_rpm");
        assert!(m.options.max_torque_nm.is_some(), "{id} must declare explicit max_torque_nm");
    }
}

#[test]
fn low_rpm_sus304_heavy_facing_and_drilling_flag_spindle_torque_stall_vs_safe_high_rpm() {
    // 1) Heavy low-RPM SUS304 face milling + Ø32mm twist drilling on VM11 Mitsubishi M80 (11.0 kW S1, 1500 RPM base, 70.0 Nm, 8000 RPM max)
    let heavy_low_rpm_src = r#"
clearnc v1

program "Low_RPM_Torque_Stall_SUS304" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304 Stainless Steel"
}

stock { form: rectangular_block, size: (180mm, 120mm, 30mm) }

tools {
  tool fm80   { type: face_mill, dia: 80mm, flutes: 6, max_step_over: 85% }
  tool d32    { type: twist_drill, dia: 32mm, material: carbide, flute_len: 90mm, reach: 100mm }
  tool em16   { type: flat_end_mill, dia: 16mm, flutes: 4, material: coated_carbide, flute_len: 32mm, reach: 45mm }
}

contour outer {
  rect center: (0mm, 0mm), size: (160mm, 100mm), corner_rad: 5mm
}

setup "Op 1" {
  workholding { type: vise, jaw_top_z: -22mm, grip_z: 10mm }
  datum { origin: "Center top" }
  safety { retract_z: 35mm, clearance_z: 2mm, max_spindle: 8000 rpm }

  step "Heavy Low-RPM Face Mill" {
    face_mill {
      tool: fm80
      from_z: 4.0mm
      to_z: 0.0mm
      step_down: 4.0mm
      step_over: 80%
      speed: 300 rpm
      feed: 320 mm/min
      coolant: flood
    }
  }

  step "Heavy Low-RPM Large Drill" {
    drill {
      tool: d32
      at: (0mm, 0mm)
      z_top: 0mm
      depth: 20mm
      peck: 6mm
      speed: 250 rpm
      feed: 0.25 mm/rev
      coolant: flood
    }
  }

  step "Safe Above-Base-RPM Profile" {
    profile_outside {
      tool: em16
      contour: outer
      z_top: 0mm
      z_bottom: -6mm
      step_down: 2.0mm
      leave_wall: 0.4mm
      speed: 2000 rpm
      feed: 380 mm/min
      coolant: flood
    }
  }
}
"#;

    let res = compile_program(heavy_low_rpm_src, Some("mitsubishi_m80"), None, Some(5203));
    let health = res.process_health.expect("process_health must be present");
    assert_eq!(health.machine_power_kw, 11.0);
    assert_eq!(health.machine_base_rpm, Some(1500.0));
    assert_eq!(health.machine_max_torque_nm, Some(70.0));

    // Heavy low-RPM face mill: power_kw is < 5.5 kW (looks fine vs 11.0 kW peak!),
    // but req_torque_nm > 70.0 Nm at 300 RPM -> Risk!
    let fm = health.ops.iter().find(|o| o.op_kind == "face_mill").expect("face_mill op");
    assert!(
        fm.power_kw < health.machine_power_kw * 0.5,
        "test expects low peak-kW fraction (<50% of 11 kW), got {} kW",
        fm.power_kw
    );
    assert!(
        fm.req_torque_nm.unwrap_or(0.0) > fm.avail_torque_nm.unwrap_or(999.0),
        "face mill torque must exceed available low-RPM torque: {:?}",
        fm
    );
    assert_eq!(fm.torque_status.as_deref(), Some("risk"));
    assert_eq!(fm.overall_status, "risk");
    assert!(
        fm.summary_note.to_ascii_lowercase().contains("torque"),
        "summary_note should report torque stall risk, got: {}",
        fm.summary_note
    );

    // Heavy low-RPM Ø32mm twist drill: power_kw < 4.4 kW, but torque > 70.0 Nm at 250 RPM -> Risk!
    let dr = health.ops.iter().find(|o| o.op_kind == "drill").expect("drill op");
    assert!(
        dr.power_kw < health.machine_power_kw * 0.4,
        "drill power should be well below 11 kW peak, got {} kW",
        dr.power_kw
    );
    assert!(
        dr.torque_load_pct.unwrap_or(0.0) > 100.0,
        "drill torque load must exceed 100%, got {:?}",
        dr.torque_load_pct
    );
    assert_eq!(dr.torque_status.as_deref(), Some("risk"));
    assert_eq!(dr.overall_status, "risk");

    // Above base speed (2000 RPM in 1500..=4500 RPM): available power is full 11.0 kW, torque load is safely optimal!
    let prof = health
        .ops
        .iter()
        .find(|o| o.op_kind == "profile_outside")
        .expect("profile_outside op");
    assert!((prof.avail_power_kw.unwrap_or(0.0) - 11.0).abs() < 0.1);
    assert_eq!(prof.torque_status.as_deref(), Some("optimal"));
    assert!(prof.torque_load_pct.unwrap_or(999.0) < 50.0);
}

// ============================================================================
// 3. Cumulative Tool-Life / Cut-Distance Advisories
// ============================================================================

#[test]
fn cumulative_tool_life_advisories_flag_long_sus304_and_ti_runs_with_zero_false_alarms_on_short_or_al() {
    // 1) Long SUS304 plain-HSS drilling run: 70 holes x 20mm = 1.40m > 1.2m HSS threshold!
    let mut holes_70 = Vec::new();
    for row in 0..7 {
        for col in 0..10 {
            let x = -90.0 + (col as f64) * 20.0;
            let y = -45.0 + (row as f64) * 15.0;
            holes_70.push(format!("({x:.0}mm, {y:.0}mm)"));
        }
    }
    let holes_list_70 = holes_70.join(", ");

    let long_sus304_drill_src = format!(
        r#"
clearnc v1

program "Long_SUS304_HSS_Drilling" {{
  flavor:   mill_3axis
  units:    metric
  material: "SUS304 Stainless Steel"
}}

stock {{ form: rectangular_block, size: (220mm, 130mm, 25mm) }}

tools {{
  tool hss_d8 {{ type: twist_drill, dia: 8mm, material: hss, angle: 118deg, flute_len: 50mm, reach: 60mm }}
}}

setup "Op 1" {{
  workholding {{ type: vise, jaw_top_z: -22mm }}
  datum {{ origin: "Center top" }}
  safety {{ retract_z: 30mm, clearance_z: 2mm, max_spindle: 10000 rpm }}

  step "Drill 70 holes" {{
    drill {{
      tool: hss_d8
      at: [{holes_list_70}]
      z_top: 0mm
      depth: 20mm
      peck: 1.5mm
      speed: 300 rpm
      feed: 27 mm/min
      coolant: flood
    }}
  }}
}}
"#
    );

    let opts = CompileOptions {
        controller: Some("mitsubishi_m80".into()),
        ..Default::default()
    };
    let long_res = compile_program_with_config(&long_sus304_drill_src, &opts);
    assert!(
        long_res.ok,
        "long SUS304 HSS drilling program should compile cleanly: {:?}",
        long_res.validation.diagnostics
    );
    let long_health = long_res.process_health.expect("process_health");
    let adv = long_health
        .tool_life_advisories
        .iter()
        .find(|a| a.tool_name == "hss_d8")
        .expect("70 x 20mm HSS holes in SUS304 must emit a cumulative tool-life advisory");
    assert!(
        adv.total_cut_dist_m >= 1.2,
        "expected >= 1.2m cut distance, got {}",
        adv.total_cut_dist_m
    );
    assert!(
        adv.total_cut_min > 40.0,
        "expected substantial cutting time (~52 min) at 27 mm/min, got {}",
        adv.total_cut_min
    );
    assert!(
        adv.recommendation.contains("check_tool") || adv.recommendation.contains("M01"),
        "recommendation should guide operator to check_tool/M01: {}",
        adv.recommendation
    );

    // 2) Short SUS304 run (4 holes x 15mm = 0.06m): ZERO tool-life advisories (0 false alarms!)
    let short_sus304_src = long_sus304_drill_src.replace(
        &holes_list_70,
        "(-20mm, -15mm), (20mm, -15mm), (20mm, 15mm), (-20mm, 15mm)",
    );
    let short_res = compile_program_with_config(&short_sus304_src, &opts);
    let short_health = short_res.process_health.expect("short process_health");
    assert!(
        short_health.tool_life_advisories.is_empty(),
        "short SUS304 run must have zero tool-life advisories, got: {:?}",
        short_health.tool_life_advisories
    );

    // 3) Same 70-hole run in Aluminum 6061-T6: ZERO tool-life advisories (non-work-hardening alloy!)
    let al_src = long_sus304_drill_src.replace("SUS304 Stainless Steel", "AL6061-T6");
    let al_res = compile_program_with_config(&al_src, &opts);
    let al_health = al_res.process_health.expect("aluminum process_health");
    assert!(
        al_health.tool_life_advisories.is_empty(),
        "AL6061 run must have zero tool-life advisories, got: {:?}",
        al_health.tool_life_advisories
    );

    // 4) Long Ti-6Al-4V carbide milling run (large multi-pass pocket > 12m cut distance) -> emits advisory!
    let long_ti_mill_src = r#"
clearnc v1

program "Long_Ti6Al4V_Pocket" {
  flavor:   mill_3axis
  units:    metric
  material: "Ti-6Al-4V"
}

stock { form: rectangular_block, size: (260mm, 180mm, 30mm) }

tools {
  tool em12 { type: flat_end_mill, dia: 12mm, flutes: 4, material: coated_carbide, flute_len: 30mm, reach: 45mm }
}

contour big_pocket {
  rect center: (0mm, 0mm), size: (220mm, 140mm), corner_rad: 10mm
}

setup "Op 1" {
  workholding { type: vise, jaw_top_z: -25mm }
  datum { origin: "Center top" }
  safety { retract_z: 35mm, clearance_z: 2mm, max_spindle: 10000 rpm }

  step "Deep Ti-6Al-4V Pocket" {
    pocket {
      tool: em12
      boundary: big_pocket
      z_top: 0mm
      z_bottom: -16mm
      step_down: 1.5mm
      step_over: 25%
      entry: helix(dia: 10mm, pitch: 0.8mm)
      speed: 1200 rpm
      feed: 260 mm/min
      coolant: flood
    }
  }
}
"#;

    let ti_res = compile_program_with_config(long_ti_mill_src, &opts);
    let ti_health = ti_res.process_health.expect("Ti process_health");
    let ti_adv = ti_health
        .tool_life_advisories
        .iter()
        .find(|a| a.tool_name == "em12")
        .expect("long Ti-6Al-4V carbide pocket run must emit a cumulative tool-life advisory");
    assert!(
        ti_adv.total_cut_dist_m >= 12.0 || ti_adv.total_cut_min >= 18.0,
        "Ti advisory should exceed distance or time threshold: {:?}",
        ti_adv
    );
}

#[test]
fn stud_keepout_box_wired_into_simulator_and_setup_card() {
    let src = r#"
clearnc v1

program "Stud_Sim_And_SetupCard" {
  flavor:   mill_3axis
  units:    metric
  material: "AL6061-T6"
}

stock { form: rectangular_block, size: (140mm, 80mm, 20mm) }

tools {
  tool em10 { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 20mm, reach: 30mm, holder_dia: 40mm }
}

contour pkt {
  rect center: (0mm, 0mm), size: (40mm, 30mm), corner_rad: 6mm
}

setup "Op 1" {
  workholding {
    type: strap_clamps
    keep_out: [
      clamp(name: "left_c",  center: (-75mm, 0mm), size: (34mm, 24mm), z_top: 15mm, stud_z_top: 48mm, stud_dia: 16mm),
      clamp(name: "right_c", center: ( 75mm, 0mm), size: (34mm, 24mm), z_top: 15mm, stud_z_top: 48mm, stud_dia: 16mm)
    ]
  }
  datum { origin: "Center top" }
  safety { retract_z: 55mm, clearance_z: 3mm, max_spindle: 10000 rpm }

  step "Center Pocket" {
    pocket {
      tool: em10
      boundary: pkt
      z_top: 0mm
      z_bottom: -5mm
      step_down: 2.5mm
      step_over: 45%
      entry: helix(dia: 8mm, pitch: 1mm)
      speed: 8000 rpm
      feed: 1200 mm/min
      coolant: flood
    }
  }
}
"#;

    let opts = CompileOptions::default();
    let res = compile_program_with_config(src, &opts);
    assert!(
        res.ok,
        "unexpected validation errors: {:#?}",
        res.validation.diagnostics
    );

    // 1) Simulator emits companion `*_stud` SimClampBox entries with `is_stud == true` and `z_top == 48.0`
    let sim = res.simulation.as_ref().expect("simulation present");
    let mill = sim.setups[0].mill.as_ref().expect("mill sim present");
    let studs: Vec<_> = mill.clamps.iter().filter(|c| c.is_stud).collect();
    assert_eq!(studs.len(), 2, "expected 2 companion stud boxes, got: {:#?}", mill.clamps);
    assert!(
        studs.iter().any(|s| s.name == "left_c_stud" && (s.z_top - 48.0).abs() < 0.1),
        "missing left_c_stud at z_top=48.0: {:#?}",
        studs
    );
    assert!(
        studs.iter().any(|s| s.name == "right_c_stud" && (s.z_top - 48.0).abs() < 0.1),
        "missing right_c_stud at z_top=48.0: {:#?}",
        studs
    );

    // 2) PreFlightSetupCard surfaces stud_z_top_mm in JSON, Markdown table, and plain text
    let card = res.setup_card.as_ref().expect("setup_card present");
    let st = &card.setups[0].stages[0];
    assert_eq!(st.max_clamp_z_top_mm, 48.0);
    assert!(st.clamps.iter().all(|c| c.stud_z_top_mm == Some(48.0)));
    let md = card.render_markdown();
    assert!(md.contains("Stud Z-Top (mm)"), "Markdown clamp table missing Stud Z-Top column:\n{md}");
    assert!(md.contains("48.0"), "Markdown clamp table missing 48.0 stud height:\n{md}");
    let txt = card.render_plain_text();
    assert!(txt.contains("stud_z_top=48.0mm"), "Text setup card missing stud_z_top:\n{txt}");

    // 3) A tool/holder moving through a protruding stud (above strap body z_top=15mm, below stud_z_top=48mm)
    //    must trigger CNC-SIM02 in the simulator!
    let hit_src = r#"
clearnc v1

program "Stud_Sim_Collision" {
  flavor:   mill_3axis
  units:    metric
  material: "AL6061-T6"
}

stock { form: rectangular_block, size: (140mm, 80mm, 20mm) }

tools {
  tool em10 { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 18mm, reach: 20mm, holder_dia: 50mm }
}

setup "Op 1" {
  workholding {
    type: strap_clamps
    keep_out: [
      clamp(name: "left_c",  center: (-75mm, 0mm), size: (34mm, 24mm), z_top: 15mm, stud_z_top: 50mm, stud_offset: 5mm, stud_dia: 16mm),
      clamp(name: "right_c", center: ( 75mm, 0mm), size: (34mm, 24mm), z_top: 15mm, stud_z_top: 50mm, stud_offset: 5mm, stud_dia: 16mm)
    ]
  }
  datum { origin: "Center top" }
  safety { retract_z: 25mm, clearance_z: 3mm, max_spindle: 10000 rpm }

  step "Near-Stud Drill" {
    drill {
      tool: em10
      at: [(-52mm, 0mm), (52mm, 0mm)]
      z_top: 0mm
      z_bottom: -5mm
      speed: 6000 rpm
      feed: 600 mm/min
      coolant: flood
    }
  }
}
"#;
    let ast = clearnc::parser::parse(hit_src).expect("parse");
    let mut rep = clearnc::diagnostics::ValidationReport::default();
    let exp = clearnc::expander::expand_program(&ast, &mut rep);
    let plan = clearnc::compiler_mill3::compile_mill3(&exp);
    let sim_hit = clearnc::simulate::simulate_program(&exp, &plan);
    assert!(
        sim_hit.collisions.iter().any(|c| c.code == "CNC-SIM02" && c.message.contains("_stud")),
        "expected CNC-SIM02 collision against *_stud box, got collisions: {:#?}",
        sim_hit.collisions
    );
}
