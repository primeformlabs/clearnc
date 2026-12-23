//! Integration tests for Live-Z Rapid-to-Feed Approach, Smart Deep-Hole Peck Selection
//! (G73 chip-break vs G83 full-retract / Siemens CYCLE83 VARI=0 vs VARI=1),
//! Dynamic Controller Smoothing (G05.1 / G187 / CYCLE832), and Double-Arm ATC Pre-Staging.

use clearnc::{
    certify_program, compile_program_full, compile_program_with_config, resolve_machine,
    validate_source, CertifyExecOptions, CertifyRequest, CompileOptions, CompiledGcode,
    Mill3PostOptions,
};

fn extract_setup1(gcode: &CompiledGcode) -> String {
    match gcode {
        CompiledGcode::Single(s) => s.clone(),
        CompiledGcode::Setups(m) => m
            .get("setup_1")
            .cloned()
            .unwrap_or_else(|| m.values().next().cloned().unwrap_or_default()),
    }
}

fn assert_lean4_certified(source: &str, controller: &str, mill3_post: Option<Mill3PostOptions>) {
    let req = CertifyRequest {
        source: source.to_string(),
        controller: Some(controller.to_string()),
        tooling_map: None,
        tool_offsets: None,
        program_number: None,
        optimize_tool_changes: Some(true),
        resolution: Some("standard".into()),
        mill3_post,
        lathe_post: None,
        has_probe: None,
        pickup_mode: None,
        gcode_override: None,
    };
    let report = certify_program(&req, &CertifyExecOptions::default());
    assert!(
        report.ok,
        "Lean 4 / SafetyGate certification FAILED on {controller}:\n{:?}",
        report.failures
    );
}

#[test]
fn live_z_rapid_to_feed_reduces_slow_plunge_and_is_lean4_certified() {
    // Deep multi-level pocket + rest_pocket + stepped inner pocket + drill inside cleared pocket,
    // with generous 5mm clearance_z so Live-Z tightening to 1.5mm produces large measurable savings.
    let src = r#"
clearnc v1

program "Live_Z_Deep_Pocket" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6"
  author:   test
}

stock {
  form: block
  size: (120mm, 90mm, 45mm)
}

tools {
  tool rough_12 { type: flat_end_mill, dia: 12mm, flutes: 3, flute_len: 32mm, reach: 45mm, center_cutting: true }
  tool finish_6 { type: flat_end_mill, dia: 6mm,  flutes: 3, flute_len: 28mm, reach: 40mm, center_cutting: true }
  tool drill_8  { type: twist_drill,   dia: 8mm,  max_depth: 45mm }
}

contour outer_pkt {
  rect center: (0mm, 0mm), size: (80mm, 54mm), corner_rad: 5mm
}

contour inner_step {
  rect center: (0mm, 0mm), size: (36mm, 24mm), corner_rad: 4mm
}

setup "Op 1 - Live-Z Multi-Level Cavity" (axis: +Z) {
  workholding {
    type:      vise
    grip_z:    8mm
    jaw_top_z: -37mm
  }

  datum {
    x_zero: stock_center
    y_zero: stock_center
    z_zero: finished_top_face
  }

  safety {
    retract_z:     30mm
    clearance_z:   5mm
    cut_direction: climb
  }

  step "Rough deep outer pocket" {
    pocket {
      tool:       rough_12
      boundary:   outer_pkt
      z_top:      0mm
      z_bottom:   -15mm
      step_down:  5mm
      step_over:  50%
      entry:      plunge
      leave_wall: 0.2mm
      speed:      7000 rpm
      feed:       1400 mm/min
      coolant:    flood
    }
  }

  step "Rest-machine corners of deep pocket" {
    rest_pocket {
      tool:       finish_6
      boundary:   outer_pkt
      from_tool:  rough_12
      z_top:      0mm
      z_bottom:   -15mm
      step_down:  5mm
      speed:      9000 rpm
      feed:       1000 mm/min
      coolant:    flood
    }
  }

  step "Stepped deeper inner pocket inside cleared cavity" {
    pocket {
      tool:       finish_6
      boundary:   inner_step
      z_top:      -15mm
      z_bottom:   -25mm
      step_down:  5mm
      step_over:  50%
      entry:      plunge
      speed:      9000 rpm
      feed:       900 mm/min
      coolant:    flood
    }
  }

  step "Drill holes through cleared pocket floor" {
    drill {
      tool:    drill_8
      at:      [(-10mm, 0mm), (10mm, 0mm)]
      z_top:   0mm
      depth:   35mm
      peck:    6mm
      speed:   4000 rpm
      feed:    400 mm/min
      coolant: flood
    }
  }
}
"#;

    let res = compile_program_full(src, Some("fanuc_mill"), None, None, Some(true), Some("standard"));
    assert!(
        res.ok,
        "Live-Z program failed to compile:\n{}",
        res.validation.format_human()
    );
    let sim = res.simulation.as_ref().expect("simulation missing");
    assert_eq!(sim.collision_count, 0, "Unexpected collisions: {:?}", sim.collisions);
    let gcv = res.gcode_verification.as_ref().expect("gcode_verify missing");
    assert!(gcv.ok && gcv.sim_collisions_total == 0, "gcode_verify failed: {:?}", gcv.issues);

    let plan = res.motion_plan.as_ref().expect("motion_plan missing");
    let moves = &plan.setups[0].moves;

    // 1. Verify vertical Z-only rapids descend cleanly to `z_cur + 1.5mm` on cleared levels
    //    (-5 + 1.5 = -3.5, -10 + 1.5 = -8.5, -15 + 1.5 = -13.5, -20 + 1.5 = -18.5)
    let mut cur_z = 30.0_f64;
    let mut saw_live_z_rapid_minus_3_5 = false;
    let mut saw_live_z_rapid_minus_8_5 = false;
    let mut saw_live_z_rapid_minus_13_5 = false;
    let mut total_plunge_dz = 0.0_f64;
    let mut plunge_count = 0usize;

    for mv in moves {
        if mv.kind == "rapid" {
            let has_xy = mv.x.is_some() || mv.y.is_some();
            if has_xy {
                // CRITICAL SAFETY: every lateral XY rapid must remain strictly >= clearance_z (5.0mm)
                assert!(
                    cur_z >= 5.0 - 1e-4,
                    "Lateral XY rapid occurred below clearance_z=5mm at Z={cur_z} (op={})",
                    mv.op_kind
                );
                if let Some(z) = mv.z {
                    assert!(
                        z >= 5.0 - 1e-4,
                        "Lateral XY rapid targeted Z={z} < clearance_z=5mm (op={})",
                        mv.op_kind
                    );
                }
            } else if let Some(z) = mv.z {
                if (z - -3.5).abs() < 0.05 {
                    saw_live_z_rapid_minus_3_5 = true;
                }
                if (z - -8.5).abs() < 0.05 {
                    saw_live_z_rapid_minus_8_5 = true;
                }
                if (z - -13.5).abs() < 0.05 {
                    saw_live_z_rapid_minus_13_5 = true;
                }
            }
            if let Some(z) = mv.z {
                cur_z = z;
            }
        } else if mv.kind == "linear" {
            if let Some(z) = mv.z {
                if mv.x.is_none() && mv.y.is_none() && z < cur_z - 1e-4 {
                    total_plunge_dz += cur_z - z;
                    plunge_count += 1;
                }
                cur_z = z;
            }
        } else if matches!(mv.kind.as_str(), "cycle_drill" | "cycle_peck") {
            let r_plane = mv.meta["r_plane_mm"].as_f64().unwrap_or(99.0);
            // Drill inside cleared -25mm inner pocket must drop R-plane well below Z=0 (+5mm naive)
            assert!(
                r_plane < -10.0,
                "Expected stepped drill inside cleared cavity to drop R-plane below -10mm, got R={r_plane}"
            );
            // Because R-plane < clearance_z, lateral hop between holes MUST retract via G98!
            assert_eq!(
                mv.meta["return_plane"].as_str(),
                Some("G98"),
                "Stepped drill with R-plane below clearance_z must use G98 high retract between holes"
            );
            cur_z = mv.meta["retract_z_mm"].as_f64().unwrap_or(30.0);
        }
    }

    assert!(saw_live_z_rapid_minus_3_5, "Expected live-Z rapid down to Z-3.5 (z_cur=-5 + 1.5)");
    assert!(saw_live_z_rapid_minus_8_5, "Expected live-Z rapid down to Z-8.5 (z_cur=-10 + 1.5)");
    assert!(saw_live_z_rapid_minus_13_5, "Expected live-Z rapid down to Z-13.5 (z_cur=-15 + 1.5)");
    assert!(plunge_count >= 5, "Expected multiple Z plunges, got {plunge_count}");
    // Average plunge per 5mm step_down must be well below naive `step_down + clearance_z = 10.0mm`
    let avg_plunge = total_plunge_dz / (plunge_count as f64);
    assert!(
        avg_plunge < 7.5,
        "Live-Z should reduce average plunge well below 10.0mm (5mm cut + 5mm clearance), got {avg_plunge:.2}mm"
    );

    // Lean 4 formal safety gate certification
    assert_lean4_certified(src, "fanuc_mill", None);
    assert_lean4_certified(src, "haas_vf2ss", None);
    assert_lean4_certified(src, "siemens_828d_mill", None);
}

#[test]
fn smart_peck_mode_selects_g73_vs_g83_and_cycle83_vari_and_is_lean4_certified() {
    let make_prog = |material: &str, depth_mm: f64, peck_mode_line: &str, with_tap: bool| -> String {
        let tap_block = if with_tap {
            r#"
  step "Tap drilled holes" {
    tap {
      tool:    tap_m10
      at:      [(-15mm, 0mm), (15mm, 0mm)]
      z_top:   0mm
      depth:   16mm
      speed:   600 rpm
      coolant: flood
    }
  }
"#
        } else {
            ""
        };
        format!(
            r#"
clearnc v1

program "Smart_Peck_Test" {{
  flavor:   mill_3axis
  units:    metric
  material: "{material}"
  author:   test
}}

stock {{
  form: block
  size: (100mm, 60mm, 65mm)
}}

tools {{
  tool drill_85 {{ type: twist_drill, dia: 8.5mm, max_depth: 60mm }}
  tool tap_m10  {{ type: rigid_tap, spec: "M10x1.5", lead_threads: 2.5, max_depth: 30mm }}
}}

setup "Op 1 - Peck Drill" (axis: +Z) {{
  workholding {{
    type:      vise
    grip_z:    8mm
    jaw_top_z: -57mm
  }}

  datum {{
    x_zero: stock_center
    y_zero: stock_center
    z_zero: finished_top_face
  }}

  safety {{
    retract_z:     30mm
    clearance_z:   2mm
    cut_direction: climb
  }}

  step "Peck drill holes" {{
    drill {{
      tool:    drill_85
      at:      [(-15mm, 0mm), (15mm, 0mm)]
      z_top:   0mm
      depth:   {depth_mm}mm
      peck:    5mm
      {peck_mode_line}
      speed:   1200 rpm
      feed:    140 mm/min
      coolant: flood
    }}
  }}
  {tap_block}
}}
"#
        )
    };

    // 1. 3xD hole (~25.5mm / 8.5mm = 3.0xD) in EN8 & 4140 -> automatic G73 chip-break (+ tap proof!)
    for mat in ["EN8", "4140"] {
        let src = make_prog(mat, 25.5, "", true);
        for ctrl in ["fanuc_mill", "mitsubishi_m80", "haas_vf2ss", "okuma_genos_m560v"] {
            let res = compile_program_full(&src, Some(ctrl), None, None, Some(true), Some("standard"));
            assert!(res.ok, "{mat} on {ctrl} failed:\n{}", res.validation.format_human());
            let nc = extract_setup1(res.gcode.as_ref().unwrap());
            assert!(
                nc.contains("G73 "),
                "Expected G73 chip-break for 3xD hole in {mat} on {ctrl}, got:\n{nc}"
            );
            assert!(
                !nc.contains("G83 "),
                "Did not expect G83 for 3xD hole in {mat} on {ctrl}"
            );
            let gcv = res.gcode_verification.as_ref().unwrap();
            assert!(gcv.ok && gcv.sim_collisions_total == 0, "{mat} on {ctrl} gcode_verify failed: {:?}", gcv.issues);
            assert_lean4_certified(&src, ctrl, None);
        }

        // Siemens SINUMERIK: CYCLE83 with _VARI = 0 (chip-breaking)
        let res_s = compile_program_full(&src, Some("siemens_828d_mill"), None, None, Some(true), Some("standard"));
        assert!(res_s.ok, "{mat} on siemens failed:\n{}", res_s.validation.format_human());
        let nc_s = extract_setup1(res_s.gcode.as_ref().unwrap());
        assert!(
            nc_s.contains("CYCLE83(") && nc_s.contains(", 1., 0)"),
            "Expected Siemens CYCLE83 VARI=0 chip-break for 3xD {mat}, got:\n{nc_s}"
        );
        assert!(res_s.gcode_verification.as_ref().unwrap().ok);
        assert_lean4_certified(&src, "siemens_828d_mill", None);
    }

    // 2. 6xD deep hole (51mm / 8.5mm = 6.0xD) in EN8 -> automatic G83 full-retract & Siemens VARI=1
    let deep_en8 = make_prog("EN8", 51.0, "", false);
    let res_deep = compile_program_full(&deep_en8, Some("fanuc_mill"), None, None, Some(true), Some("standard"));
    assert!(res_deep.ok);
    let nc_deep = extract_setup1(res_deep.gcode.as_ref().unwrap());
    assert!(nc_deep.contains("G83 "), "Expected G83 full-retract for 6xD hole in EN8:\n{nc_deep}");
    assert!(!nc_deep.contains("G73 "), "Did not expect G73 for 6xD deep hole in EN8");
    assert_lean4_certified(&deep_en8, "fanuc_mill", None);

    let res_deep_s = compile_program_full(&deep_en8, Some("siemens_828d_mill"), None, None, Some(true), Some("standard"));
    assert!(res_deep_s.ok);
    let nc_deep_s = extract_setup1(res_deep_s.gcode.as_ref().unwrap());
    assert!(
        nc_deep_s.contains("CYCLE83(") && nc_deep_s.contains(", 1., 1)"),
        "Expected Siemens CYCLE83 VARI=1 full-retract for 6xD EN8:\n{nc_deep_s}"
    );
    assert_lean4_certified(&deep_en8, "siemens_828d_mill", None);

    // 3. Gummy / work-hardening alloys at 3xD -> automatic G83 full-retract
    for mat in ["SUS304", "6061-T6", "Ti-6Al-4V", "Inconel 718"] {
        let src = make_prog(mat, 25.0, "", false);
        let res = compile_program_full(&src, Some("fanuc_mill"), None, None, Some(true), Some("standard"));
        assert!(res.ok, "{mat} failed:\n{}", res.validation.format_human());
        let nc = extract_setup1(res.gcode.as_ref().unwrap());
        assert!(nc.contains("G83 "), "Expected G83 full-retract in {mat}:\n{nc}");
        assert!(!nc.contains("G73 "), "Did not expect G73 in gummy/work-hardening {mat}");
        assert_lean4_certified(&src, "fanuc_mill", None);
    }

    // 4. Explicit peck_mode overrides
    let forced_full = make_prog("EN8", 25.0, "peck_mode: full_retract", false);
    let res_ff = compile_program_full(&forced_full, Some("fanuc_mill"), None, None, Some(true), Some("standard"));
    assert!(res_ff.ok);
    let nc_ff = extract_setup1(res_ff.gcode.as_ref().unwrap());
    assert!(nc_ff.contains("G83 "), "Explicit peck_mode: full_retract must force G83:\n{nc_ff}");
    assert_lean4_certified(&forced_full, "fanuc_mill", None);

    let forced_cb = make_prog("6061-T6", 25.0, "peck_mode: chip_break", false);
    let res_cb = compile_program_full(&forced_cb, Some("fanuc_mill"), None, None, Some(true), Some("standard"));
    assert!(res_cb.ok);
    let nc_cb = extract_setup1(res_cb.gcode.as_ref().unwrap());
    assert!(nc_cb.contains("G73 "), "Explicit peck_mode: chip_break must force G73:\n{nc_cb}");
    assert_lean4_certified(&forced_cb, "fanuc_mill", None);

    // 5. Invalid peck_mode rejected cleanly by validator
    let bad_mode = make_prog("EN8", 25.0, "peck_mode: turbo_peck", false);
    let (rep, _) = validate_source(&bad_mode);
    assert!(
        !rep.ok() && rep.diagnostics.iter().any(|d| d.rule == "invalid_peck_mode"),
        "Expected invalid_peck_mode validation error, got: {:?}",
        rep.diagnostics
    );
}

#[test]
fn dynamic_smoothing_engages_for_adaptive_and_3d_and_cancels_before_bore_tap_probe_m06_m30() {
    let src = r#"
clearnc v1

program "Dynamic_Smoothing_MultiOp" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6"
  author:   test
}

stock {
  form: block
  size: (130mm, 90mm, 35mm)
}

tools {
  tool em_10     { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 26mm, reach: 40mm, center_cutting: true }
  tool ball_6    { type: ball_end_mill, dia: 6mm,  flutes: 2, flute_len: 18mm, reach: 35mm }
  tool drill_5   { type: twist_drill,   dia: 5.0mm, max_depth: 30mm }
  tool bore_16   { type: bore_head,     dia: 16mm, max_depth: 25mm }
  tool tap_m6    { type: rigid_tap,     spec: "M6x1.0", lead_threads: 2.5, max_depth: 20mm }
}

contour pocket_a {
  rect center: (-22mm, 0mm), size: (50mm, 44mm), corner_rad: 6mm
}

contour sculpt_b {
  rect center: (32mm, 0mm), size: (36mm, 44mm), corner_rad: 5mm
}

setup "Op 1 - Adaptive + 3D + Bore + Tap" (axis: +Z) {
  workholding {
    type:      vise
    grip_z:    7mm
    jaw_top_z: -28mm
  }

  datum {
    x_zero: stock_center
    y_zero: stock_center
    z_zero: finished_top_face
  }

  safety {
    retract_z:     30mm
    clearance_z:   2mm
    cut_direction: climb
  }

  step "Adaptive HEM roughing pocket" {
    pocket {
      tool:           em_10
      boundary:       pocket_a
      strategy:       adaptive
      max_engagement: 18%
      z_top:          0mm
      z_bottom:       -10mm
      step_down:      5mm
      entry:          helix(dia: 8mm, ramp: 3deg)
      leave_wall:     0.25mm
      speed:          9000 rpm
      feed:           2200 mm/min
      coolant:        flood
    }
  }

  step "3D level rough and surface finish" {
    level_rough {
      tool:       em_10
      boundary:   sculpt_b
      z_top:      0mm
      z_bottom:   -6mm
      step_down:  3mm
      step_over:  45%
      speed:      8500 rpm
      feed:       1600 mm/min
      coolant:    flood
    }

    surface_finish {
      tool:      ball_6
      boundary:  sculpt_b
      z_top:     -6mm
      z_bottom:  -8mm
      step_over: 1.5mm
      speed:     11000 rpm
      feed:      1800 mm/min
      coolant:   flood
    }
  }

  step "Drill, precision bore, and rigid tap" {
    drill {
      tool:    drill_5
      at:      [(-50mm, -30mm), (-50mm, 30mm), (0mm, 30mm)]
      z_top:   0mm
      depth:   14mm
      peck:    4mm
      speed:   4500 rpm
      feed:    400 mm/min
      coolant: flood
    }

    bore {
      tool:    bore_16
      at:      [(0mm, 30mm)]
      z_top:   0mm
      depth:   10mm
      speed:   2000 rpm
      feed:    150 mm/min
      coolant: flood
    }

    tap {
      tool:    tap_m6
      at:      [(-50mm, -30mm), (-50mm, 30mm)]
      z_top:   0mm
      depth:   10mm
      speed:   800 rpm
      coolant: flood
    }
  }
}
"#;

    // 1. Fanuc AICC II (`fanuc_robodrill_d21lib5`): engages G05.1 Q1 on adaptive & 3D, cancels G05.1 Q0 before M06/G84/M30
    {
        let res = compile_program_full(
            src,
            Some("fanuc_robodrill_d21lib5"),
            None,
            None,
            Some(true),
            Some("standard"),
        );
        assert!(res.ok, "fanuc_robodrill_d21lib5 failed:\n{}", res.validation.format_human());
        let nc = extract_setup1(res.gcode.as_ref().unwrap());
        assert!(nc.contains("G05.1 Q1"), "Fanuc AICC II must engage G05.1 Q1 during adaptive/3D roughing:\n{nc}");
        assert!(nc.contains("G05.1 Q0"), "Fanuc AICC II must cancel G05.1 Q0 before M06/G84/M30:\n{nc}");
        let gcv = res.gcode_verification.as_ref().unwrap();
        assert!(gcv.ok && gcv.sim_collisions_total == 0, "fanuc_robodrill_d21lib5 gcode_verify failed: {:?}", gcv.issues);
        assert_lean4_certified(src, "fanuc_robodrill_d21lib5", None);
    }

    // 2. Base un-optioned controls (`fanuc_mill` & `mitsubishi_m80`, where `smoothing_on: None`):
    //    MUST NOT emit paid-option G05.1 Q1 that would trigger PS010 alarms on base controls!
    for base_ctrl in ["fanuc_mill", "mitsubishi_m80"] {
        let res = compile_program_full(src, Some(base_ctrl), None, None, Some(true), Some("standard"));
        assert!(res.ok, "{base_ctrl} failed:\n{}", res.validation.format_human());
        let nc = extract_setup1(res.gcode.as_ref().unwrap());
        assert!(
            !nc.contains("G05.1 Q1"),
            "{base_ctrl} (smoothing_on: None) must NOT emit unsolicited paid-option G05.1 Q1:\n{nc}"
        );
        let gcv = res.gcode_verification.as_ref().unwrap();
        assert!(gcv.ok && gcv.sim_collisions_total == 0, "{base_ctrl} gcode_verify failed: {:?}", gcv.issues);
        assert_lean4_certified(src, base_ctrl, None);
    }

    // 3. Haas NGC (`haas_vf2ss`): G187 P1 for adaptive/level_rough, G187 P2 for surface_finish, bare G187 cancel
    {
        let res = compile_program_full(src, Some("haas_vf2ss"), None, None, Some(true), Some("standard"));
        assert!(res.ok, "haas_vf2ss failed:\n{}", res.validation.format_human());
        let nc = extract_setup1(res.gcode.as_ref().unwrap());
        assert!(nc.contains("G187 P1"), "Haas must engage G187 P1 during adaptive/level_rough:\n{nc}");
        assert!(nc.contains("G187 P2"), "Haas must engage G187 P2 during surface_finish:\n{nc}");
        assert!(nc.contains("G187 (RESET HAAS SMOOTHING)"), "Haas must cancel G187 before M06/G84/M30:\n{nc}");
        let gcv = res.gcode_verification.as_ref().unwrap();
        assert!(gcv.ok && gcv.sim_collisions_total == 0, "haas_vf2ss gcode_verify failed: {:?}", gcv.issues);
        assert_lean4_certified(src, "haas_vf2ss", None);
    }

    // 4. Siemens SINUMERIK (`siemens_828d_mill`): CYCLE832(_ROUGH) & CYCLE832(_FINISH), cancelled via CYCLE832()
    {
        let res = compile_program_full(src, Some("siemens_828d_mill"), None, None, Some(true), Some("standard"));
        assert!(res.ok, "siemens_828d_mill failed:\n{}", res.validation.format_human());
        let nc = extract_setup1(res.gcode.as_ref().unwrap());
        assert!(
            nc.contains("CYCLE832(0.05, _ROUGH, 1)"),
            "Siemens must engage CYCLE832 _ROUGH during adaptive/level_rough:\n{nc}"
        );
        assert!(
            nc.contains("CYCLE832(0.01, _FINISH, 1)"),
            "Siemens must engage CYCLE832 _FINISH during surface_finish:\n{nc}"
        );
        assert!(
            nc.contains("CYCLE832()"),
            "Siemens must cancel smoothing via CYCLE832() before cycles/M6/M30:\n{nc}"
        );
        let gcv = res.gcode_verification.as_ref().unwrap();
        assert!(gcv.ok && gcv.sim_collisions_total == 0, "siemens gcode_verify failed: {:?}", gcv.issues);
        assert_lean4_certified(src, "siemens_828d_mill", None);
    }
}

#[test]
fn atc_prestaging_and_double_arm_capability_metadata() {
    // 1. Machine capability metadata (`has_double_arm_atc`)
    for double_arm_id in [
        "haas_vf2ss",
        "haas_vf4ss",
        "dn_solutions_dnm5700",
        "makino_f5",
        "dmg_mori_cmx600v",
        "dmg_mori_cmx600v_siemens",
        "mazak_matrix_nexus2",
        "okuma_genos_m560v",
        "makino_a51nx",
        "ace_micromatic_mcv450",
    ] {
        let m = resolve_machine(double_arm_id).expect("machine must exist");
        assert!(
            m.has_double_arm_atc(),
            "Expected {double_arm_id} to advertise has_double_arm_atc() == true"
        );
    }
    for non_double_arm_id in ["fanuc_robodrill_d21lib5", "brother_speedio_s700xd1"] {
        let m = resolve_machine(non_double_arm_id).expect("machine must exist");
        assert!(
            !m.has_double_arm_atc(),
            "Expected turret/drum drill-tap {non_double_arm_id} to have has_double_arm_atc() == false"
        );
    }

    // 2. Multi-tool VMC program verifies automatic pre-staging on double-arm VMC profiles
    //    AND opt-in pre-staging via Mill3PostOptions on legacy profiles.
    let src = r#"
clearnc v1

program "ATC_Prestage_Check" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6"
  author:   test
}

stock {
  form: block
  size: (100mm, 70mm, 25mm)
}

tools {
  tool face_50 { type: face_mill,     dia: 50mm, flutes: 4, reach: 35mm }
  tool em_10   { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 22mm, reach: 35mm, center_cutting: true }
  tool drill_6 { type: twist_drill,   dia: 6mm,  max_depth: 30mm }
}

contour pkt {
  rect center: (0mm, 0mm), size: (50mm, 34mm), corner_rad: 6mm
}

setup "Op 1 - 3-Tool ATC Sequence" (axis: +Z) {
  workholding {
    type:      vise
    grip_z:    5mm
    jaw_top_z: -20mm
  }

  datum {
    x_zero: stock_center
    y_zero: stock_center
    z_zero: finished_top_face
  }

  safety {
    retract_z:     30mm
    clearance_z:   2mm
    cut_direction: climb
  }

  step "Face top" {
    face_mill {
      tool:      face_50
      from_z:    1.0mm
      to_z:      0mm
      step_down: 1.0mm
      step_over: 65%
      speed:     4000 rpm
      feed:      1500 mm/min
      coolant:   flood
    }
  }

  step "Mill pocket" {
    pocket {
      tool:       em_10
      boundary:   pkt
      z_top:      0mm
      z_bottom:   -6mm
      step_down:  3mm
      step_over:  50%
      speed:      8000 rpm
      feed:       1600 mm/min
      coolant:    flood
    }
  }

  step "Drill holes" {
    drill {
      tool:    drill_6
      at:      [(-35mm, 0mm), (35mm, 0mm)]
      z_top:   0mm
      depth:   12mm
      peck:    4mm
      speed:   4500 rpm
      feed:    400 mm/min
      coolant: flood
    }
  }
}
"#;

    for ctrl in ["haas_vf4ss", "dn_solutions_dnm5700", "okuma_genos_m560v"] {
        let res = compile_program_full(src, Some(ctrl), None, None, Some(true), Some("standard"));
        assert!(res.ok, "{ctrl} compile failed:\n{}", res.validation.format_human());
        let nc = extract_setup1(res.gcode.as_ref().unwrap());
        assert!(
            nc.contains("T01 M06") && nc.contains("T02 (PRE-STAGE NEXT"),
            "{ctrl} must pre-stage T02 right after T01 M06:\n{nc}"
        );
        assert!(
            nc.contains("T02 M06") && nc.contains("T03 (PRE-STAGE NEXT"),
            "{ctrl} must pre-stage T03 right after T02 M06:\n{nc}"
        );
        // Final tool T03 must NOT emit a bogus pre-stage after T03 M06
        let after_t3 = nc.split("T03 M06").nth(1).unwrap_or("");
        assert!(
            !after_t3.contains("PRE-STAGE NEXT"),
            "{ctrl} must not pre-stage after final tool T03"
        );
        let gcv = res.gcode_verification.as_ref().unwrap();
        assert!(gcv.ok && gcv.sim_collisions_total == 0, "{ctrl} gcode_verify failed: {:?}", gcv.issues);
        assert_lean4_certified(src, ctrl, None);
    }

    // Opt-in pre-staging via Mill3PostOptions on legacy `fanuc_mill`
    let opts = CompileOptions {
        controller: Some("fanuc_mill".into()),
        mill3_post: Mill3PostOptions {
            prestage_next_tool: true,
            ..Default::default()
        },
        ..Default::default()
    };
    let res_opt = compile_program_with_config(src, &opts);
    assert!(res_opt.ok, "fanuc_mill prestage opt-in failed:\n{}", res_opt.validation.format_human());
    let nc_opt = extract_setup1(res_opt.gcode.as_ref().unwrap());
    assert!(nc_opt.contains("T01 M06 (FACE_50)\nT02\n"), "Expected T02 pre-stage after T01 M06:\n{nc_opt}");
    assert!(nc_opt.contains("T02 M06 (EM_10)\nT03\n"), "Expected T03 pre-stage after T02 M06:\n{nc_opt}");
    assert_lean4_certified(
        src,
        "fanuc_mill",
        Some(Mill3PostOptions {
            prestage_next_tool: true,
            ..Default::default()
        }),
    );
}

#[test]
fn live_z_multi_level_slot_and_smoothing_cancel_before_inprocess_probe() {
    let src = r#"
clearnc v1

program "Slot_LiveZ_And_Probe_Smoothing" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6"
  author:   test
}

stock {
  form: block
  size: (110mm, 70mm, 30mm)
}

tools {
  tool em_8   { type: flat_end_mill, dia: 8mm, flutes: 3, flute_len: 24mm, reach: 38mm, center_cutting: true }
  tool probe1 { type: touch_probe,   dia: 6mm, reach: 45mm }
}

contour key_slot {
  polygon from: (-25mm, 0mm), to: (25mm, 0mm), width: 8mm
}

contour bore_pkt {
  circle center: (0mm, 18mm), dia: 26mm
}

setup "Op 1 - Slot Live-Z & Probe Cancel" (axis: +Z) {
  workholding {
    type:      vise
    grip_z:    6mm
    jaw_top_z: -24mm
  }

  datum {
    x_zero: stock_center
    y_zero: stock_center
    z_zero: finished_top_face
  }

  safety {
    retract_z:     30mm
    clearance_z:   4mm
    cut_direction: climb
  }

  step "Multi-level plunged slot with Live-Z" {
    slot {
      tool:      em_8
      contour:   key_slot
      z_top:     0mm
      z_bottom:  -12mm
      step_down: 4mm
      entry:     plunge
      speed:     8000 rpm
      feed:      1200 mm/min
      coolant:   flood
    }
  }

  step "Adaptive pocket followed by in-process probing" {
    pocket {
      tool:           em_8
      boundary:       bore_pkt
      strategy:       adaptive
      max_engagement: 18%
      z_top:          0mm
      z_bottom:       -8mm
      step_down:      4mm
      entry:          helix(dia: 6mm, ramp: 3deg)
      comp_mode:      wear
      verify_size:    true
      speed:          9000 rpm
      feed:           1800 mm/min
      coolant:        flood
    }
  }
}
"#;

    for ctrl in ["fanuc_robodrill_d21lib5", "fanuc_mill", "haas_vf2ss", "siemens_828d_mill"] {
        let res = compile_program_full(src, Some(ctrl), None, None, Some(true), Some("standard"));
        assert!(res.ok, "{ctrl} compile failed:\n{}", res.validation.format_human());
        let sim = res.simulation.as_ref().unwrap();
        assert_eq!(sim.collision_count, 0, "{ctrl} collisions: {:?}", sim.collisions);
        let gcv = res.gcode_verification.as_ref().unwrap();
        assert!(gcv.ok && gcv.sim_collisions_total == 0, "{ctrl} gcode_verify failed: {:?}", gcv.issues);

        let nc = extract_setup1(res.gcode.as_ref().unwrap());
        // Verify slot Level 2 (z_cur = -4) and Level 3 (z_cur = -8) rapid vertically to -2.5 and -6.5 (not 0 and -4)
        assert!(
            nc.contains("Z-2.5") && nc.contains("Z-6.5"),
            "Expected Live-Z slot vertical rapids Z-2.5 and Z-6.5 on {ctrl}:\n{nc}"
        );

        // Verify smoothing engaged and cancelled cleanly on smoothing-capable machines,
        // and NOT emitted on un-optioned base `fanuc_mill`
        match ctrl {
            "fanuc_robodrill_d21lib5" => {
                assert!(nc.contains("G05.1 Q1") && nc.contains("G05.1 Q0"));
            }
            "fanuc_mill" => {
                assert!(!nc.contains("G05.1 Q1"));
            }
            "haas_vf2ss" => {
                assert!(nc.contains("G187 P1") && nc.contains("G187 (RESET HAAS SMOOTHING)"));
            }
            "siemens_828d_mill" => {
                assert!(nc.contains("CYCLE832(0.05, _ROUGH, 1)") && nc.contains("CYCLE832()"));
            }
            _ => {}
        }

        assert_lean4_certified(src, ctrl, None);
    }
}

#[test]
fn haas_and_iso_air_and_mist_coolant_with_lean4_certification() {
    let src = r#"
clearnc v1

program "Air_And_Mist_Coolant_Check" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6"
  author:   test
}

stock {
  form: block
  size: (100mm, 70mm, 25mm)
}

tools {
  tool em_10 { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 22mm, reach: 36mm, center_cutting: true }
  tool em_6  { type: flat_end_mill, dia: 6mm,  flutes: 3, flute_len: 18mm, reach: 34mm, center_cutting: true }
}

contour pkt_outer {
  rect center: (0mm, 0mm), size: (50mm, 34mm), corner_rad: 6mm
}

contour pkt_inner {
  circle center: (0mm, 0mm), dia: 16mm
}

setup "Op 1 - Air, Mist, and Flood Coolant" (axis: +Z) {
  workholding {
    type:      vise
    grip_z:    5mm
    jaw_top_z: -20mm
  }

  datum {
    x_zero: stock_center
    y_zero: stock_center
    z_zero: finished_top_face
  }

  safety {
    retract_z:     30mm
    clearance_z:   2mm
    cut_direction: climb
  }

  step "Rough pocket with air blast" {
    pocket {
      tool:      em_10
      boundary:  pkt_outer
      z_top:     0mm
      z_bottom:  -4mm
      step_down: 4mm
      step_over: 50%
      speed:     9000 rpm
      feed:      1500 mm/min
      coolant:   air
    }
  }

  step "Finish inner pocket with mist coolant" {
    pocket {
      tool:      em_6
      boundary:  pkt_inner
      z_top:     -4mm
      z_bottom:  -8mm
      step_down: 4mm
      step_over: 45%
      speed:     10000 rpm
      feed:      1100 mm/min
      coolant:   mist
    }
  }

  step "Finish deeper pocket with flood coolant" {
    pocket {
      tool:      em_6
      boundary:  pkt_inner
      z_top:     -8mm
      z_bottom:  -11mm
      step_down: 3mm
      step_over: 45%
      speed:     10000 rpm
      feed:      1000 mm/min
      coolant:   flood
    }
  }
}
"#;

    for haas_ctrl in ["haas_vf2", "haas_vf2ss"] {
        let res = compile_program_full(src, Some(haas_ctrl), None, None, Some(true), Some("standard"));
        assert!(res.ok, "{haas_ctrl} compile failed:\n{}", res.validation.format_human());
        let gcv = res.gcode_verification.as_ref().unwrap();
        assert!(gcv.ok && gcv.sim_collisions_total == 0, "{haas_ctrl} gcode_verify failed: {:?}", gcv.issues);

        let nc = extract_setup1(res.gcode.as_ref().unwrap());
        assert!(nc.contains("M83 (AIR BLAST ON)"), "{haas_ctrl} must emit M83 for coolant: air:\n{nc}");
        assert!(nc.contains("M84 (AIR BLAST OFF)"), "{haas_ctrl} must emit M84 to cancel air blast:\n{nc}");
        assert!(nc.contains("M07 (MIST COOLANT ON)"), "{haas_ctrl} must emit M07 for coolant: mist:\n{nc}");
        assert!(nc.contains("M08"), "{haas_ctrl} must emit M08 for flood step:\n{nc}");

        // Ensure M08 is NOT emitted before M84 (air blast step)
        let before_m84 = nc.split("M84 (AIR BLAST OFF)").next().unwrap_or("");
        assert!(!before_m84.contains("M08"), "{haas_ctrl} must not emit M08 during coolant: air step:\n{before_m84}");

        assert_lean4_certified(src, haas_ctrl, None);
    }

    // Standard ISO / Fanuc controller without dedicated air M-codes falls back to M07/M09
    let res_fanuc = compile_program_full(src, Some("fanuc_mill"), None, None, Some(true), Some("standard"));
    assert!(res_fanuc.ok, "fanuc_mill compile failed:\n{}", res_fanuc.validation.format_human());
    let gcv_f = res_fanuc.gcode_verification.as_ref().unwrap();
    assert!(gcv_f.ok && gcv_f.sim_collisions_total == 0, "fanuc_mill gcode_verify failed: {:?}", gcv_f.issues);
    let nc_f = extract_setup1(res_fanuc.gcode.as_ref().unwrap());
    assert!(nc_f.contains("M07 (AIR BLAST ON)"), "fanuc_mill must emit ISO M07 for coolant: air:\n{nc_f}");
    assert!(nc_f.contains("M07 (MIST COOLANT ON)"), "fanuc_mill must emit ISO M07 for coolant: mist:\n{nc_f}");
    assert!(!nc_f.contains("M83") && !nc_f.contains("M84"), "fanuc_mill must not emit Haas M83/M84:\n{nc_f}");
    assert_lean4_certified(src, "fanuc_mill", None);
}

#[test]
fn haas_5axis_dynamic_g187_p1_p2_p3_and_air_coolant_with_lean4_certification() {
    let src = r#"
clearnc v1

program "Haas_5Axis_G187_And_Air" {
  flavor:   mill_5axis
  units:    metric
  material: "7075-T6"
  author:   test
}

machine {
  kinematics:           trunnion_bc
  a_limits:             -110deg..110deg
  b_limits:             -35deg..120deg
  c_limits:             -360deg..360deg
  clearance_sphere_rad: 135mm
}

stock {
  form: block
  size: (90mm, 70mm, 45mm)
}

tools {
  tool em8 { type: flat_end_mill, dia: 8mm, flutes: 3, flute_len: 20mm, reach: 38mm, shank_dia: 8mm, holder_dia: 32mm, holder_len: 42mm, gauge_len: 90mm, center_cutting: true }
  tool bm8 { type: ball_end_mill, dia: 8mm, flutes: 2, flute_len: 18mm, reach: 40mm, shank_dia: 8mm, holder_dia: 32mm, holder_len: 42mm, gauge_len: 92mm, center_cutting: true }
}

contour pkt_rough {
  rect center: (0mm, 0mm), size: (36mm, 24mm), corner_rad: 5mm
}

contour pkt_finish {
  circle center: (0mm, 0mm), dia: 18mm
}

setup "Op 1 - 5-Axis Dynamic G187 & Air Blast" (axis: +Z) {
  workholding {
    type:       five_axis_vise
    grip_z:     -38mm
    vise_top_z: -38mm
  }

  datum {
    work_offset: "G54"
    x_zero:      stock_center
    y_zero:      stock_center
    z_zero:      stock_top
  }

  safety {
    retract_z:            30mm
    clearance_z:          2mm
    clearance_sphere_rad: 135mm
    cut_direction:        climb
  }

  step "Adaptive rough pocket with air blast (G187 P1 + M83)" {
    pocket {
      tool:           em8
      boundary:       pkt_rough
      strategy:       adaptive
      max_engagement: 20%
      z_top:          0mm
      z_bottom:       -4mm
      step_down:      4mm
      entry:          helix(dia: 6mm, ramp: 3deg)
      speed:          11000 rpm
      feed:           1800 mm/min
      coolant:        air
    }
  }

  step "Standard 2D pocket with mist coolant (G187 P2 + M07)" {
    pocket {
      tool:      em8
      boundary:  pkt_finish
      z_top:     -4mm
      z_bottom:  -8mm
      step_down: 4mm
      entry:     helix
      speed:     11000 rpm
      feed:      1200 mm/min
      coolant:   mist
    }
  }

  step "Simultaneous 5-axis RTCP finish pass (G187 P3 + M83)" {
    sampled_5axis {
      tool:      bm8
      rtcp:      true
      feed_mode: inverse_time
      speed:     12000 rpm
      feed:      900 mm/min
      coolant:   air
      moves: [
        rapid(x: -15mm, y: 0mm, z: 18mm, b: 10deg, c: 0deg),
        line (x: -15mm, y: 0mm, z: -1mm, b: 10deg, c: 0deg,  feed: 600 mm/min),
        line (x:   0mm, y: 0mm, z: -1mm, b: 15deg, c: 15deg, feed: 900 mm/min),
        line (x:  15mm, y: 0mm, z: -1mm, b: 10deg, c: 30deg, feed: 900 mm/min)
      ]
    }
  }
}
"#;

    let res = compile_program_full(src, Some("haas_umc750ss"), None, None, Some(true), Some("standard"));
    assert!(res.ok, "haas_umc750ss compile failed:\n{}", res.validation.format_human());
    let gcv = res.gcode_verification.as_ref().unwrap();
    assert!(gcv.ok && gcv.sim_collisions_total == 0, "haas_umc750ss gcode_verify failed: {:?}", gcv.issues);

    let nc = extract_setup1(res.gcode.as_ref().unwrap());
    assert!(nc.contains("G187 P1"), "haas_umc750ss must emit G187 P1 for adaptive rough:\n{nc}");
    assert!(nc.contains("G187 P2"), "haas_umc750ss must emit G187 P2 for 2D pocket:\n{nc}");
    assert!(nc.contains("G187 P3"), "haas_umc750ss must emit G187 P3 for simultaneous sampled_5axis:\n{nc}");
    assert!(nc.contains("G187 (RESET HAAS SMOOTHING)"), "haas_umc750ss must cancel G187 cleanly:\n{nc}");
    assert!(nc.contains("M83 (AIR BLAST ON)"), "haas_umc750ss must emit M83 for coolant: air:\n{nc}");
    assert!(nc.contains("M84 (AIR BLAST OFF)"), "haas_umc750ss must emit M84 to cancel air blast:\n{nc}");
    assert!(nc.contains("M07 (MIST COOLANT ON)"), "haas_umc750ss must emit M07 for coolant: mist:\n{nc}");
    assert!(!nc.contains("M08"), "haas_umc750ss program without flood must not emit M08:\n{nc}");

    assert_lean4_certified(src, "haas_umc750ss", None);
}


