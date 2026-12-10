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
            program_number: Some(6100),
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

fn count_tool_changes_in_nc(nc: &str) -> usize {
    nc.lines()
        .filter(|line| {
            let code = line
                .split(';')
                .next()
                .unwrap_or("")
                .split('(')
                .next()
                .unwrap_or("")
                .to_ascii_uppercase();
            code.split_whitespace().any(|tok| tok == "M06" || tok == "M6")
        })
        .count()
}

fn multi_vise_bracket_source(datum_extra: &str) -> String {
    format!(
        r#"
clearnc v1
program "MultiVise_Bracket_4Station" {{
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
  author: engineer
}}

stock {{
  form: block
  size: (120mm, 80mm, 22mm)
}}

tools {{
  tool fm50 {{ pocket: 1, type: face_mill, dia: 50mm, flutes: 5, reach: 45mm }}
  tool em10 {{ pocket: 2, type: flat_end_mill, dia: 10mm, flutes: 4, flute_len: 28mm, reach: 45mm, center_cutting: true }}
  tool sp10 {{ pocket: 3, type: spot_drill, dia: 10mm, reach: 45mm }}
  tool dr6  {{ pocket: 4, type: twist_drill, dia: 6.8mm, max_depth: 45mm, reach: 60mm }}
}}

contour outer_plate {{
  rect center: (0mm, 0mm), size: (100mm, 64mm), corner_rad: 5mm
}}

contour center_pocket {{
  rect center: (0mm, 0mm), size: (46mm, 28mm), corner_rad: 6mm
}}

points mount_holes {{
  (-38mm, -22mm)
  ( 38mm, -22mm)
  ( 38mm,  22mm)
  (-38mm,  22mm)
}}

setup "Op 1 - 4-Vise Production Plate" (axis: +Z) {{
  workholding {{
    type: vise
    jaw_top_z: -16mm
    parallels_top_z: -21mm
  }}
  datum {{
    {datum_extra}
    x_zero: stock_center
    y_zero: stock_center
    z_zero: finished_top_face
  }}
  safety {{
    retract_z: 30mm
    clearance_z: 2mm
    cut_direction: climb
  }}

  step "Face Top Surface" {{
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

  step "Machine Pocket & Outer Profile" {{
    pocket {{
      tool: em10
      boundary: center_pocket
      z_top: 0mm
      z_bottom: -8mm
      step_down: 4mm
      step_over: 45%
      speed: 6500 rpm
      feed: 1100 mm/min
      coolant: flood
    }}
    profile_outside {{
      tool: em10
      contour: outer_plate
      z_top: 0mm
      z_bottom: -10mm
      step_down: 5mm
      speed: 6500 rpm
      feed: 1100 mm/min
      coolant: flood
    }}
  }}

  step "Spot & Drill Mounting Holes" {{
    spot_drill {{
      tool: sp10
      at: mount_holes
      depth: 2.0mm
      speed: 4000 rpm
      feed: 300 mm/min
      coolant: flood
    }}
    drill {{
      tool: dr6
      at: mount_holes
      depth: 14mm
      peck: 4mm
      speed: 3600 rpm
      feed: 320 mm/min
      coolant: flood
    }}
  }}
}}
"#
    )
}

#[test]
fn four_station_by_tool_sharing_across_controllers_verifies_and_certifies() {
    let src = multi_vise_bracket_source(
        r#"work_offsets: ["G54", "G55", "G56", "G57"]"#,
    );

    let controllers = [
        ("mitsubishi_m80", false, true),
        ("fanuc_mill", false, true),
        ("okuma_genos_m560v", true, true),
        ("haas_vf2ss", false, true),
        ("siemens_828d_mill", false, true),
        ("brother_speedio_s700xd1", false, false),
        ("mazak_matrix_nexus2", false, true),
    ];

    for (ctrl, is_okuma, run_cert) in controllers {
        let res = compile_program_full(&src, Some(ctrl), None, Some(6100), Some(true), Some("standard"));
        assert!(
            res.ok,
            "[{ctrl}] expected clean compile, got diagnostics: {:?}",
            res.validation.diagnostics
        );

        let opt = res.optimization.as_ref().expect("optimization summary");
        assert_eq!(opt.station_count, Some(4), "[{ctrl}] station_count should be 4");
        // 4 tools × 4 stations = 16 tool changes without sharing -> 4 tool changes with by_tool = 12 saved!
        assert_eq!(opt.tool_changes_before, 16, "[{ctrl}] before tool changes");
        assert_eq!(opt.tool_changes_after, 4, "[{ctrl}] after tool changes");
        assert_eq!(opt.multi_vise_tool_changes_saved, Some(12), "[{ctrl}] saved tool changes");
        assert_eq!(opt.tool_changes_saved, 12, "[{ctrl}] total tool changes saved");

        let plan = res.motion_plan.as_ref().expect("motion plan");
        assert_eq!(plan.setups.len(), 1);
        assert_eq!(
            plan.setups[0].work_offsets,
            vec!["G54", "G55", "G56", "G57"],
            "[{ctrl}] setup work_offsets"
        );
        assert_eq!(
            plan.setups[0].station_order.as_deref(),
            Some("by_tool"),
            "[{ctrl}] station_order"
        );

        let gcode = res.gcode.as_ref().expect("gcode");
        let nc = nc_for(gcode, "setup_1");

        // Tool-change count drops from 4 * 4 = 16 to 4!
        assert_eq!(
            count_tool_changes_in_nc(nc),
            4,
            "[{ctrl}] expected exactly 4 M06/M6 tool changes (1 per tool), got NC:\n{nc}"
        );

        // Header comment lists stations & savings
        assert!(
            nc.contains("MULTI-VISE:") && nc.contains("4 STATIONS") && nc.contains("12 TOOL CHANGES SAVED"),
            "[{ctrl}] missing multi-vise header comment in NC:\n{nc}"
        );

        // All 4 work offsets present in controller-native syntax
        if is_okuma {
            for wcs in ["G15 H1", "G15 H2", "G15 H3", "G15 H4"] {
                assert!(nc.contains(wcs), "[{ctrl}] missing Okuma WCS '{wcs}' in NC:\n{nc}");
            }
            assert!(
                !nc.lines().any(|l| {
                    let code = l.split('(').next().unwrap_or("");
                    code.contains("G54") || code.contains("G55") || code.contains("G57")
                }),
                "[{ctrl}] Okuma code must not emit Fanuc G54/G55/G57"
            );
        } else {
            for wcs in ["G54", "G55", "G56", "G57"] {
                assert!(nc.contains(wcs), "[{ctrl}] missing WCS '{wcs}' in NC:\n{nc}");
            }
        }

        // Simulation: 0 collisions & accurate SimSegment.work_offset progression!
        let sim = res.simulation.as_ref().expect("simulation");
        assert!(
            sim.collisions.is_empty(),
            "[{ctrl}] unexpected simulation collisions: {:?}",
            sim.collisions
        );
        let wo_seq: Vec<&str> = sim.setups[0]
            .segments
            .iter()
            .filter_map(|seg| seg.work_offset.as_deref())
            .collect();
        // 4 tools × 4 stations = 16 station runs: G54, G55, G56, G57 repeated 4 times!
        assert_eq!(
            wo_seq,
            vec![
                "G54", "G55", "G56", "G57",
                "G54", "G55", "G56", "G57",
                "G54", "G55", "G56", "G57",
                "G54", "G55", "G56", "G57",
            ],
            "[{ctrl}] SimSegment.work_offset progression mismatch"
        );

        // G-code Verification: 0 modal errors, compare.matched == true, 0.000mm deviation, 0 collisions, 0 gouges!
        let gv = res.gcode_verification.as_ref().expect("gcode_verification");
        assert!(
            gv.ok,
            "[{ctrl}] gcode_verification failed with issues: {:?}",
            gv.issues
        );
        let cmp = gv.compare.as_ref().expect("compare summary");
        assert!(
            cmp.matched,
            "[{ctrl}] compare.matched must be true; divergences: {:?}",
            cmp.divergences
        );
        assert!(
            gv.max_deviation_mm <= 0.001,
            "[{ctrl}] max_deviation_mm too large: {}",
            gv.max_deviation_mm
        );
        assert_eq!(gv.programs[0].sim_collisions, 0, "[{ctrl}] replay collisions");
        assert_eq!(gv.programs[0].part_gouges, 0, "[{ctrl}] part gouges");

        // Replayed G-code simulation ALSO tracks controller-native station progression cleanly!
        let gsim = gv.gcode_simulation.as_ref().expect("gcode_simulation");
        let replay_wo_seq: Vec<&str> = gsim.setups[0]
            .segments
            .iter()
            .filter_map(|seg| seg.work_offset.as_deref())
            .collect();
        let expected_replay_wo: Vec<&str> = if is_okuma {
            vec![
                "G15 H1", "G15 H2", "G15 H3", "G15 H4",
                "G15 H1", "G15 H2", "G15 H3", "G15 H4",
                "G15 H1", "G15 H2", "G15 H3", "G15 H4",
                "G15 H1", "G15 H2", "G15 H3", "G15 H4",
            ]
        } else {
            wo_seq.clone()
        };
        assert_eq!(
            replay_wo_seq, expected_replay_wo,
            "[{ctrl}] G-code replay SimSegment.work_offset progression mismatch"
        );

        // Formal Safety Certification: Certified with 0 failures!
        if run_cert {
            let cert = certify_default(&src, ctrl);
            assert!(
                cert.ok && cert.status == "certified",
                "[{ctrl}] certification failed (status={}): {:?}",
                cert.status,
                cert.failures
            );
            assert!(cert.failures.is_empty(), "[{ctrl}] cert failures: {:?}", cert.failures);
        }
    }
}

#[test]
fn by_station_mode_runs_complete_setup_per_station_and_verifies() {
    let src_by_tool = multi_vise_bracket_source(
        r#"work_offsets: ["G54", "G55", "G56", "G57"]
    station_order: by_tool"#,
    );
    let src_by_station = multi_vise_bracket_source(
        r#"work_offsets: ["G54", "G55", "G56", "G57"]
    station_order: by_station"#,
    );

    let res_tool = compile_program_full(&src_by_tool, Some("mitsubishi_m80"), None, Some(6200), Some(true), Some("standard"));
    let res_station = compile_program_full(&src_by_station, Some("mitsubishi_m80"), None, Some(6201), Some(true), Some("standard"));
    assert!(res_tool.ok);
    assert!(
        res_station.ok,
        "by_station compile failed: {:?}",
        res_station.validation.diagnostics
    );

    let opt = res_station.optimization.as_ref().expect("opt");
    assert_eq!(opt.station_count, Some(4));
    assert_eq!(opt.tool_changes_after, 16);
    assert_eq!(opt.multi_vise_tool_changes_saved, Some(0));

    let nc = nc_for(res_station.gcode.as_ref().unwrap(), "setup_1");
    assert_eq!(count_tool_changes_in_nc(nc), 16, "by_station must run 4 tools * 4 stations = 16 tool changes");
    assert!(nc.contains("BY_STATION ORDER"), "header should indicate BY_STATION ORDER:\n{nc}");

    // In by_station mode, SimSegment.work_offset transitions strictly G54 -> G55 -> G56 -> G57 (once each!)
    let sim = res_station.simulation.as_ref().expect("sim");
    assert!(sim.collisions.is_empty(), "collisions: {:?}", sim.collisions);
    let wo_seq: Vec<&str> = sim.setups[0]
        .segments
        .iter()
        .filter_map(|seg| seg.work_offset.as_deref())
        .collect();
    assert_eq!(wo_seq, vec!["G54", "G55", "G56", "G57"]);

    // Cycle time with by_tool sharing must be strictly faster than by_station!
    let t_tool = res_tool.estimated_cycle_seconds.unwrap();
    let t_station = res_station.estimated_cycle_seconds.unwrap();
    assert!(
        t_tool + 50.0 < t_station,
        "by_tool ({t_tool}s) should save substantial ATC time vs by_station ({t_station}s)"
    );

    let gv = res_station.gcode_verification.as_ref().expect("gv");
    assert!(gv.ok, "by_station verification failed: {:?}", gv.issues);
    assert!(gv.compare.as_ref().unwrap().matched);
    assert_eq!(gv.programs[0].sim_collisions, 0);
    assert_eq!(gv.programs[0].part_gouges, 0);

    let cert = certify_default(&src_by_station, "mitsubishi_m80");
    assert!(cert.ok && cert.status == "certified", "by_station cert failed: {:?}", cert.failures);
}

#[test]
fn extended_work_offsets_g54_1_p1_to_p4_work_on_fanuc_and_okuma() {
    let src = multi_vise_bracket_source(
        r#"work_offsets: ["G54.1 P1", "G54.1 P2", "G54.1 P3", "G54.1 P4"]"#,
    );

    // Fanuc ISO: emits G54.1 P1 .. G54.1 P4
    let fanuc = compile_program_full(&src, Some("fanuc_mill"), None, Some(6300), Some(true), Some("standard"));
    assert!(fanuc.ok, "fanuc extended offsets failed: {:?}", fanuc.validation.diagnostics);
    let nc_f = nc_for(fanuc.gcode.as_ref().unwrap(), "setup_1");
    for wcs in ["G54.1 P1", "G54.1 P2", "G54.1 P3", "G54.1 P4"] {
        assert!(nc_f.contains(wcs), "Fanuc NC missing {wcs}:\n{nc_f}");
    }
    assert_eq!(count_tool_changes_in_nc(nc_f), 4);
    assert!(fanuc.gcode_verification.as_ref().unwrap().ok);
    assert!(fanuc.gcode_verification.as_ref().unwrap().compare.as_ref().unwrap().matched);
    let f_cert = certify_default(&src, "fanuc_mill");
    assert!(f_cert.ok && f_cert.status == "certified", "fanuc cert failed: {:?}", f_cert.failures);

    // Okuma OSP: maps G54.1 P1..P4 cleanly to G15 H7..G15 H10
    let okuma = compile_program_full(&src, Some("okuma_genos_m560v"), None, Some(6301), Some(true), Some("standard"));
    assert!(okuma.ok, "okuma extended offsets failed: {:?}", okuma.validation.diagnostics);
    let nc_o = nc_for(okuma.gcode.as_ref().unwrap(), "setup_1");
    for wcs in ["G15 H7", "G15 H8", "G15 H9", "G15 H10"] {
        assert!(nc_o.contains(wcs), "Okuma NC missing {wcs}:\n{nc_o}");
    }
    assert_eq!(count_tool_changes_in_nc(nc_o), 4);
    assert!(okuma.gcode_verification.as_ref().unwrap().ok);
    assert!(okuma.gcode_verification.as_ref().unwrap().compare.as_ref().unwrap().matched);
    let o_cert = certify_default(&src, "okuma_genos_m560v");
    assert!(o_cert.ok && o_cert.status == "certified", "okuma cert failed: {:?}", o_cert.failures);
}

#[test]
fn multi_vise_with_corner_datum_and_m00_clamp_swap_respects_safety_ordering() {
    let src = r#"
clearnc v1
program "MultiVise_Corner_And_ClampSwap" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
  author: engineer
}

stock {
  form: block
  size: (120mm, 80mm, 20mm)
}

tools {
  tool em10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 4, flute_len: 28mm, reach: 45mm, center_cutting: true }
  tool dr6  { pocket: 2, type: twist_drill, dia: 6mm, max_depth: 40mm, reach: 55mm }
}

contour pocket_a {
  rect center: (0mm, 0mm), size: (40mm, 24mm), corner_rad: 6mm
}

points holes_b {
  (-30mm, 0mm)
  ( 30mm, 0mm)
}

setup "Op 1 - 2-Station Corner Datum with M00" (axis: +Z) {
  workholding {
    type: strap_clamps
    keep_out: [
      clamp(name: "left_c", center: (-54mm, 0mm), size: (18mm, 30mm), z_top: 12mm),
      clamp(name: "right_c", center: (54mm, 0mm), size: (18mm, 30mm), z_top: 12mm)
    ]
  }
  datum {
    work_offsets: ["G54", "G55"]
    corner: front_left
    z_zero: finished_top_face
  }
  safety {
    retract_z: 30mm
    clearance_z: 2mm
    cut_direction: climb
  }

  step "Stage 1A Pocket" {
    pocket {
      tool: em10
      boundary: pocket_a
      z_top: 0mm
      z_bottom: -6mm
      step_down: 3mm
      step_over: 45%
      speed: 6500 rpm
      feed: 1000 mm/min
      coolant: flood
    }
  }

  step "Mid-Cycle Clamp Swap" {
    clamp_swap {
      release_clamps: ["left_c", "right_c"]
      install_clamps: []
      pause_reason: "Move clamps to center pocket on both G54 and G55 stations"
    }
  }

  step "Stage 1B Drill" {
    drill {
      tool: dr6
      at: holes_b
      depth: 10mm
      peck: 4mm
      speed: 3500 rpm
      feed: 300 mm/min
      coolant: flood
    }
  }
}
"#;

    let res = compile_program_full(src, Some("mitsubishi_m80"), None, Some(6400), Some(true), Some("standard"));
    assert!(res.ok, "clamp_swap multi-vise failed: {:?}", res.validation.diagnostics);

    let nc = nc_for(res.gcode.as_ref().unwrap(), "setup_1");
    let m00_pos = nc.find("\nM00 ").expect("expected M00 clamp swap pause");
    let g55_first = nc.find("\nG55 ").expect("expected G55 before M00 for Stage 1A");
    let g55_last = nc.rfind("\nG55 ").expect("expected G55 after M00 for Stage 1B");
    assert!(
        g55_first < m00_pos && m00_pos < g55_last,
        "Stage 1A must finish G54+G55 BEFORE M00, and Stage 1B must run G54+G55 AFTER M00:\n{nc}"
    );
    assert_eq!(count_tool_changes_in_nc(nc), 2);

    let gv = res.gcode_verification.as_ref().expect("gv");
    assert!(gv.ok, "verification failed: {:?}", gv.issues);
    assert!(gv.compare.as_ref().unwrap().matched);
    assert_eq!(gv.programs[0].sim_collisions, 0);
    assert_eq!(gv.programs[0].part_gouges, 0);

    let cert = certify_default(src, "mitsubishi_m80");
    assert!(cert.ok && cert.status == "certified", "cert failed: {:?}", cert.failures);
}

#[test]
fn validation_rejects_duplicate_empty_invalid_and_oversized_work_offsets() {
    // 1. Duplicate work_offsets: ["G54", "G54"]
    let dup_src = multi_vise_bracket_source(r#"work_offsets: ["G54", "G54"]"#);
    let (rep_dup, _) = validate_source(&dup_src);
    assert!(!rep_dup.ok(), "duplicate work_offsets must fail validation");
    assert!(
        rep_dup.diagnostics.iter().any(|d| {
            d.severity == Severity::Error && d.code == "CNC-M17" && d.rule == "duplicate_work_offset"
        }),
        "expected CNC-M17 duplicate_work_offset error, got: {:?}",
        rep_dup.diagnostics
    );

    // 2. Empty work_offsets: []
    let empty_src = multi_vise_bracket_source(r#"work_offsets: []"#);
    let (rep_empty, _) = validate_source(&empty_src);
    assert!(!rep_empty.ok(), "empty work_offsets must fail validation");
    assert!(
        rep_empty.diagnostics.iter().any(|d| d.code == "CNC-M17" && d.rule == "empty_work_offsets"),
        "expected empty_work_offsets error, got: {:?}",
        rep_empty.diagnostics
    );

    // 3. Too few (single station in work_offsets)
    let one_src = multi_vise_bracket_source(r#"work_offsets: ["G54"]"#);
    let (rep_one, _) = validate_source(&one_src);
    assert!(!rep_one.ok(), "single-entry work_offsets must fail validation");
    assert!(
        rep_one.diagnostics.iter().any(|d| d.code == "CNC-M17" && d.rule == "too_few_work_offsets"),
        "expected too_few_work_offsets error, got: {:?}",
        rep_one.diagnostics
    );

    // 4. Too many (7 stations > max 6)
    let seven_src = multi_vise_bracket_source(
        r#"work_offsets: ["G54", "G55", "G56", "G57", "G58", "G59", "G54.1 P1"]"#,
    );
    let (rep_seven, _) = validate_source(&seven_src);
    assert!(!rep_seven.ok(), "7 work_offsets must fail validation");
    assert!(
        rep_seven.diagnostics.iter().any(|d| d.code == "CNC-M17" && d.rule == "too_many_work_offsets"),
        "expected too_many_work_offsets error, got: {:?}",
        rep_seven.diagnostics
    );

    // 5. Invalid offset code
    let bad_wo_src = multi_vise_bracket_source(r#"work_offsets: ["G54", "G99"]"#);
    let (rep_bad, _) = validate_source(&bad_wo_src);
    assert!(!rep_bad.ok(), "invalid work_offset must fail validation");
    assert!(
        rep_bad.diagnostics.iter().any(|d| d.code == "CNC-M17" && d.rule == "invalid_work_offset"),
        "expected invalid_work_offset error, got: {:?}",
        rep_bad.diagnostics
    );

    // 6. Invalid station_order
    let bad_order_src = multi_vise_bracket_source(
        r#"work_offsets: ["G54", "G55"]
    station_order: zigzag_invalid"#,
    );
    let (rep_ord, _) = validate_source(&bad_order_src);
    assert!(!rep_ord.ok(), "invalid station_order must fail validation");
    assert!(
        rep_ord.diagnostics.iter().any(|d| d.code == "CNC-M17" && d.rule == "invalid_station_order"),
        "expected invalid_station_order error, got: {:?}",
        rep_ord.diagnostics
    );
}

#[test]
fn single_work_offset_remains_100_percent_backwards_compatible() {
    let src = multi_vise_bracket_source(r#"work_offset: "G54""#);
    let res = compile_program_full(&src, Some("mitsubishi_m80"), None, Some(6500), Some(true), Some("standard"));
    assert!(res.ok, "single-offset compile failed: {:?}", res.validation.diagnostics);

    let opt = res.optimization.as_ref().expect("opt");
    assert_eq!(opt.station_count, None);
    assert_eq!(opt.multi_vise_tool_changes_saved, None);

    let plan = res.motion_plan.as_ref().expect("plan");
    assert!(plan.setups[0].work_offsets.is_empty());
    assert_eq!(plan.setups[0].station_order, None);
    assert_eq!(plan.setups[0].work_offset, "G54");

    let nc = nc_for(res.gcode.as_ref().unwrap(), "setup_1");
    assert!(!nc.contains("MULTI-VISE:"));
    assert_eq!(count_tool_changes_in_nc(nc), 4);
}

#[test]
fn multi_vise_drill_and_rigid_tap_across_4_stations_certifies_cleanly() {
    let src = r#"
clearnc v1
program "MultiVise_Drill_And_Tap" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
  author: engineer
}

stock {
  form: block
  size: (100mm, 70mm, 20mm)
}

tools {
  tool dr68 { pocket: 1, type: twist_drill, dia: 6.8mm, max_depth: 40mm, reach: 55mm }
  tool tap8 { pocket: 2, type: rigid_tap, spec: "M8x1.25", max_depth: 25mm, reach: 45mm }
}

points tap_holes {
  (-25mm, 0mm)
  ( 25mm, 0mm)
}

setup "Op 1 - 4-Vise Drill & Rigid Tap" (axis: +Z) {
  workholding {
    type: vise
    jaw_top_z: -16mm
  }
  datum {
    work_offsets: ["G54", "G55", "G56", "G57"]
    x_zero: stock_center
    y_zero: stock_center
    z_zero: finished_top_face
  }
  safety {
    retract_z: 30mm
    clearance_z: 2mm
    cut_direction: climb
  }

  step "Drill & Tap M8 Holes" {
    drill {
      tool: dr68
      at: tap_holes
      depth: 16mm
      peck: 4mm
      speed: 3200 rpm
      feed: 300 mm/min
      coolant: flood
    }
    tap {
      tool: tap8
      at: tap_holes
      depth: 10mm
      speed: 600 rpm
      feed: 750 mm/min
      coolant: flood
    }
  }
}
"#;

    for ctrl in ["mitsubishi_m80", "fanuc_mill", "okuma_genos_m560v", "siemens_828d_mill"] {
        let res = compile_program_full(src, Some(ctrl), None, Some(6600), Some(true), Some("standard"));
        assert!(res.ok, "[{ctrl}] drill+tap multi-vise failed: {:?}", res.validation.diagnostics);
        let nc = nc_for(res.gcode.as_ref().unwrap(), "setup_1");
        assert_eq!(count_tool_changes_in_nc(nc), 2, "[{ctrl}] expected 2 tool changes");
        let gv = res.gcode_verification.as_ref().expect("gv");
        assert!(gv.ok, "[{ctrl}] verification failed: {:?}", gv.issues);
        assert!(gv.compare.as_ref().unwrap().matched);
        let cert = certify_default(src, ctrl);
        assert!(cert.ok && cert.status == "certified", "[{ctrl}] cert failed: {:?}", cert.failures);
    }
}

#[test]
fn cross_setup_work_offset_overlap_emits_warning() {
    let src = r#"
clearnc v1
program "MultiVise_CrossSetup_Warn" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
  author: engineer
}

stock {
  form: block
  size: (100mm, 70mm, 20mm)
}

tools {
  tool fm50 { pocket: 1, type: face_mill, dia: 50mm, flutes: 5, reach: 45mm }
}

setup "Op 1 - Vises 1 & 2" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -16mm }
  datum { work_offsets: ["G54", "G55"], x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "Face Op 1" {
    face_mill { tool: fm50, from_z: 1mm, to_z: 0mm, step_down: 1mm, step_over: 65%, speed: 3000 rpm, feed: 1000 mm/min, coolant: flood }
  }
}

setup "Op 2 - Shares G55" (axis: -Z) {
  workholding { type: vise, from_setup: 1, flip: "flip_front_to_back", jaw_top_z: -16mm }
  datum { work_offset: "G55", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "Face Op 2" {
    face_mill { tool: fm50, from_z: 1mm, to_z: 0mm, step_down: 1mm, step_over: 65%, speed: 3000 rpm, feed: 1000 mm/min, coolant: flood }
  }
}
"#;
    let (rep, _) = validate_source(src);
    assert!(rep.ok(), "cross-setup overlap should warn (not hard error): {:?}", rep.diagnostics);
    assert!(
        rep.diagnostics.iter().any(|d| {
            d.severity == Severity::Warning
                && d.code == "CNC-M17"
                && d.rule == "shared_work_offset_across_setups"
        }),
        "expected CNC-M17 shared_work_offset_across_setups warning, got: {:?}",
        rep.diagnostics
    );
}

