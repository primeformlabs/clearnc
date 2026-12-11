use std::process::Command;

use clearnc::motion::{CompileOptions, Mill3PostOptions};
use clearnc::{
    certify_program, compile_program_full, compile_program_with_config_and_pickup,
    CertifyExecOptions, CertifyRequest, CompiledGcode, PreFlightSetupCard, Severity,
};

fn mocha01_src() -> String {
    std::fs::read_to_string("examples/mocha01_bedplate_multistage_mill3.cnc")
        .expect("read examples/mocha01_bedplate_multistage_mill3.cnc")
}

fn sensor_bracket_src() -> String {
    std::fs::read_to_string("examples/sensor_bracket_mill3.cnc")
        .expect("read examples/sensor_bracket_mill3.cnc")
}

fn get_setup_nc<'a>(gcode: &'a CompiledGcode, key: &str) -> &'a str {
    match gcode {
        CompiledGcode::Setups(map) => map
            .get(key)
            .map(String::as_str)
            .unwrap_or_else(|| panic!("missing setup key '{key}'")),
        CompiledGcode::Single(s) => s.as_str(),
    }
}

#[test]
fn default_compile_is_byte_identical_without_prove_or_safe_restart() {
    let src = mocha01_src();
    let baseline = compile_program_full(
        &src,
        Some("mitsubishi_m80"),
        None,
        Some(5010),
        Some(true),
        Some("standard"),
    );
    assert!(baseline.ok, "baseline compile failed: {:#?}", baseline.validation.diagnostics);

    let mut opts = CompileOptions {
        controller: Some("mitsubishi_m80".into()),
        program_number: Some(5010),
        optimize_tool_changes: Some(true),
        resolution: Some("standard".into()),
        ..Default::default()
    };
    opts.mill3_post.safe_restart_blocks = false;
    opts.mill3_post.prove_mode = false;
    let explicit_default = compile_program_with_config_and_pickup(&src, &opts, None, None);
    assert!(explicit_default.ok);

    let nc1_a = get_setup_nc(baseline.gcode.as_ref().unwrap(), "setup_1");
    let nc1_b = get_setup_nc(explicit_default.gcode.as_ref().unwrap(), "setup_1");
    let nc2_a = get_setup_nc(baseline.gcode.as_ref().unwrap(), "setup_2");
    let nc2_b = get_setup_nc(explicit_default.gcode.as_ref().unwrap(), "setup_2");

    assert_eq!(nc1_a, nc1_b, "setup_1 default G-code must remain 100% byte-identical");
    assert_eq!(nc2_a, nc2_b, "setup_2 default G-code must remain 100% byte-identical");
    assert!(!nc1_a.contains("SAFE RESTART"), "default G-code must not contain safe-restart headers");
    assert!(!nc1_a.contains("N100 "), "default G-code must not contain N100 restart blocks");
    assert!(!nc1_a.contains("FIRST-ARTICLE PROVING MODE"), "default G-code must not contain prove banner");
    assert!(!nc1_a.contains("PROVE CHECK:"), "default G-code must not contain prove check comments");
}

#[test]
fn safe_restart_blocks_emits_self_contained_headers_across_controllers_and_certifies() {
    let src = sensor_bracket_src();

    let controllers = [
        ("mitsubishi_m80", "N100 G17 G21 G40 G49 G80 G90 G94", "G54", "G91 G28 Z0.", "T01 M06", "G00 G43 H01", true),
        ("fanuc_mill", "N100 G17 G21 G40 G49 G80 G90 G94", "G54", "G91 G28 Z0.", "T01 M06", "G00 G43 H01", true),
        ("mazak_matrix_nexus2", "N100 G17 G21 G40 G49 G80 G90 G94", "G54", "G91 G28 Z0.", "T01 M06", "G00 G43 H01", true),
        ("haas_vf2ss", "N100 G17 G21 G40 G49 G80 G90 G94", "G54", "G91 G28 Z0.", "T01 M06", "G00 G43 H01", true),
        ("siemens_828d_mill", "N100 G17 G40 G90 G71 G94 G64", "G54", "SUPA G00 Z0. D0", "T1 M6", "D1", true),
        ("okuma_genos_m560v", "N100 G17 G40 G80 G90 G94", "G15 H1", "G30 P1", "T01 M06", "G56 H01", true),
        ("brother_speedio_s700xd1", "N100 G00 G17 G21 G40 G49 G80 G90 G94", "G54", "G91 G28 Z0.", "M06 T01", "G00 G43 H01", false),
    ];

    for (ctrl, expect_n100, expect_wcs, expect_home, expect_tc, expect_tlc, run_cert) in controllers {
        let mut opts = CompileOptions {
            controller: Some(ctrl.into()),
            optimize_tool_changes: Some(true),
            resolution: Some("standard".into()),
            ..Default::default()
        };
        opts.mill3_post.safe_restart_blocks = true;

        let res = compile_program_with_config_and_pickup(&src, &opts, Some(false), Some("manual"));
        let errors: Vec<_> = res
            .validation
            .diagnostics
            .iter()
            .filter(|d| d.severity == Severity::Error)
            .map(|d| format!("{} [{}]: {}", d.code, d.rule, d.message))
            .collect();
        assert!(
            res.ok && errors.is_empty(),
            "[{ctrl}] safe_restart_blocks compile failed:\n{}",
            errors.join("\n")
        );

        let gcv = res.gcode_verification.as_ref().expect("gcode_verification");
        assert!(gcv.ok, "[{ctrl}] gcode_verification failed: {:#?}", gcv.issues);

        let nc1 = get_setup_nc(res.gcode.as_ref().unwrap(), "setup_1");
        assert!(nc1.contains("SAFE RESTART N100"), "[{ctrl}] missing SAFE RESTART N100 comment:\n{nc1}");
        assert!(nc1.contains(expect_n100), "[{ctrl}] missing '{expect_n100}':\n{nc1}");
        assert!(nc1.contains("N200 "), "[{ctrl}] expected N200 block for second tool/step:\n{nc1}");
        assert!(nc1.contains(expect_wcs), "[{ctrl}] missing WCS '{expect_wcs}':\n{nc1}");
        assert!(nc1.contains(expect_home), "[{ctrl}] missing safe Z home '{expect_home}':\n{nc1}");
        assert!(nc1.contains(expect_tc), "[{ctrl}] missing tool change '{expect_tc}':\n{nc1}");
        assert!(nc1.contains(expect_tlc), "[{ctrl}] missing tool length offset '{expect_tlc}':\n{nc1}");
        assert!(nc1.contains("M03"), "[{ctrl}] missing spindle start M03:\n{nc1}");

        // Dialect isolation sanity checks
        if ctrl == "siemens_828d_mill" {
            assert!(!nc1.contains("G43") && !nc1.contains("G49"), "[siemens_828d_mill] illegal G43/G49:\n{nc1}");
            assert!(nc1.contains("; SAFE RESTART N100"), "[siemens_828d_mill] must use ';' comments:\n{nc1}");
        }
        if ctrl == "okuma_genos_m560v" {
            assert!(!nc1.contains("G43") && !nc1.contains("G49"), "[okuma] illegal G43/G49:\n{nc1}");
        }

        if run_cert {
            // Formal Safety Gate Certification (WASM 1:1 Lean 4 semantics)
            let cert = certify_program(
                &CertifyRequest {
                    source: src.clone(),
                    controller: Some(ctrl.into()),
                    tooling_map: None,
                    tool_offsets: None,
                    program_number: None,
                    optimize_tool_changes: Some(true),
                    resolution: Some("standard".into()),
                    mill3_post: Some(Mill3PostOptions {
                        safe_restart_blocks: true,
                        ..Default::default()
                    }),
                    lathe_post: None,
                    has_probe: Some(false),
                    pickup_mode: Some("manual".into()),
                    gcode_override: None,
                },
                &CertifyExecOptions {
                    force_wasm_engine: true,
                    ..Default::default()
                },
            );
            assert!(cert.ok, "[{ctrl}] Formal certification failed:\n{:#?}", cert.failures);
        }
    }
}

#[test]
fn same_tool_step_and_stage_boundaries_emit_safe_restart_blocks_and_certify() {
    let src = r#"
clearnc v1
program "Same_Tool_Restart_Test" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
  author: engineer
}
stock { form: block, size: (220mm, 120mm, 22mm) }
tools {
  tool face_50 { pocket: 1, type: face_mill, dia: 50mm, flutes: 5, reach: 45mm, holder_dia: 50mm }
}
setup "Op 1 - 2-Stage Same Tool" (axis: +Z) {
  workholding {
    type: strap_clamps
    clamp_clearance: 3.0mm
    blend_overlap: 4.0mm
    stages: [
      stage(name: "1A Ends", keep_out: [clamp(name: "end", center: (105mm, 0mm), size: (30mm, 40mm), z_top: 15mm, mirror: [x])]),
      stage(name: "1B Sides", keep_out: [clamp(name: "side", center: (0mm, 55mm), size: (40mm, 30mm), z_top: 15mm, mirror: [y])])
    ]
  }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 35mm, clearance_z: 3mm, cut_direction: climb }
  step "Rough face top" {
    face_mill { tool: face_50, from_z: 2.0mm, to_z: 0.5mm, step_down: 1.5mm, step_over: 60%, speed: 3000 rpm, feed: 1000 mm/min, coolant: flood }
  }
  step "Finish face top" {
    face_mill { tool: face_50, from_z: 0.5mm, to_z: 0.0mm, step_down: 0.5mm, step_over: 60%, speed: 3200 rpm, feed: 800 mm/min, coolant: flood }
  }
}
"#;

    let mut opts = CompileOptions {
        controller: Some("mitsubishi_m80".into()),
        optimize_tool_changes: Some(true),
        ..Default::default()
    };
    opts.mill3_post.safe_restart_blocks = true;

    let res = compile_program_with_config_and_pickup(src, &opts, Some(false), Some("manual"));
    assert!(
        res.ok,
        "same-tool multi-stage safe-restart compile failed: {:#?}",
        res.validation.diagnostics
    );
    assert!(
        res.gcode_verification.as_ref().is_some_and(|g| g.ok),
        "gcode verification failed: {:#?}",
        res.gcode_verification
    );

    let nc = get_setup_nc(res.gcode.as_ref().unwrap(), "setup_1");
    assert!(nc.contains("SAFE RESTART N100"), "missing N100:\n{nc}");
    assert!(nc.contains("N200 "), "missing N200 at step/stage boundary:\n{nc}");
    assert!(nc.contains("STAGE BOUNDARY"), "missing STAGE BOUNDARY restart header after clamp_swap:\n{nc}");

    let cert = certify_program(
        &CertifyRequest {
            source: src.into(),
            controller: Some("mitsubishi_m80".into()),
            tooling_map: None,
            tool_offsets: None,
            program_number: None,
            optimize_tool_changes: Some(true),
            resolution: None,
            mill3_post: Some(Mill3PostOptions {
                safe_restart_blocks: true,
                ..Default::default()
            }),
            lathe_post: None,
            has_probe: Some(false),
            pickup_mode: Some("manual".into()),
            gcode_override: None,
        },
        &CertifyExecOptions {
            force_wasm_engine: true,
            ..Default::default()
        },
    );
    assert!(cert.ok, "Formal certification failed:\n{:#?}", cert.failures);
}

#[test]
fn prove_mode_on_mocha01_emits_banner_m01_dtg_checkpoints_safe_restart_and_certifies() {
    let src = mocha01_src();
    let mut opts = CompileOptions {
        controller: Some("mitsubishi_m80".into()),
        program_number: Some(5010),
        optimize_tool_changes: Some(true),
        resolution: Some("high".into()),
        ..Default::default()
    };
    opts.mill3_post.prove_mode = true;

    let res = compile_program_with_config_and_pickup(&src, &opts, Some(false), Some("manual"));
    let errors: Vec<_> = res
        .validation
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Error)
        .map(|d| format!("{} [{}]: {}", d.code, d.rule, d.message))
        .collect();
    assert!(
        res.ok && errors.is_empty(),
        "MOCHA-01 prove_mode compile failed:\n{}",
        errors.join("\n")
    );

    let gcv = res.gcode_verification.as_ref().expect("gcode_verification");
    assert!(gcv.ok, "MOCHA-01 prove_mode gcode_verification failed:\n{:#?}", gcv.issues);
    assert!(
        res.simulation.as_ref().is_some_and(|s| s.collisions.is_empty()),
        "MOCHA-01 prove_mode simulation must have 0 collisions"
    );

    let nc1 = get_setup_nc(res.gcode.as_ref().unwrap(), "setup_1");
    let nc2 = get_setup_nc(res.gcode.as_ref().unwrap(), "setup_2");

    const BANNER: &str =
        "(=== FIRST-ARTICLE PROVING MODE: M01 ACTIVE, CHECK DTG BEFORE Z APPROACH ===)";
    assert!(nc1.contains(BANNER), "setup_1 missing prove banner");
    assert!(nc2.contains(BANNER), "setup_2 missing prove banner");

    // M01 optional stops must be emitted before new tools (even after check_tool!)
    let m01_count_1 = nc1.lines().filter(|l| l.starts_with("M01 ")).count();
    let m01_count_2 = nc2.lines().filter(|l| l.starts_with("M01 ")).count();
    assert!(
        m01_count_1 >= 6,
        "expected >= 6 M01 optional stops in MOCHA-01 setup_1 prove mode, got {m01_count_1}"
    );
    assert!(
        m01_count_2 >= 2,
        "expected >= 2 M01 optional stops in MOCHA-01 setup_2 prove mode, got {m01_count_2}"
    );

    // Safe restart blocks N100, N200, ... with full modal reset and stage boundary tag
    assert!(nc1.contains("(SAFE RESTART N100"), "setup_1 missing SAFE RESTART N100");
    assert!(nc1.contains("N100 G17 G21 G40 G49 G80 G90 G94"), "setup_1 missing N100 modal reset");
    assert!(nc1.contains("N200 G17 G21 G40 G49 G80 G90 G94"), "setup_1 missing N200 modal reset");
    assert!(nc1.contains("STAGE BOUNDARY"), "setup_1 missing post-clamp_swap STAGE BOUNDARY restart header");
    assert!(nc2.contains("(SAFE RESTART N100"), "setup_2 missing SAFE RESTART N100");
    assert!(nc2.contains("G55"), "setup_2 missing G55 work offset in restart header");

    // Z-approach DTG checkpoint comments
    let prove_checks_1 = nc1.lines().filter(|l| l.contains("PROVE CHECK: Z-APPROACH TO Z")).count();
    let prove_checks_2 = nc2.lines().filter(|l| l.contains("PROVE CHECK: Z-APPROACH TO Z")).count();
    assert!(
        prove_checks_1 >= 8,
        "expected >= 8 Z-approach DTG checkpoints in MOCHA-01 setup_1, got {prove_checks_1}"
    );
    assert!(
        prove_checks_2 >= 3,
        "expected >= 3 Z-approach DTG checkpoints in MOCHA-01 setup_2, got {prove_checks_2}"
    );
    assert!(
        nc1.contains("VERIFY DTG & RAPID OVERRIDE 25%"),
        "missing DTG & rapid override hint in prove check comment"
    );

    // Formal Safety Gate Certification on MOCHA-01 in --prove mode!
    let cert = certify_program(
        &CertifyRequest {
            source: src,
            controller: Some("mitsubishi_m80".into()),
            tooling_map: None,
            tool_offsets: None,
            program_number: Some(5010),
            optimize_tool_changes: Some(true),
            resolution: Some("high".into()),
            mill3_post: Some(Mill3PostOptions {
                prove_mode: true,
                ..Default::default()
            }),
            lathe_post: None,
            has_probe: Some(false),
            pickup_mode: Some("manual".into()),
            gcode_override: None,
        },
        &CertifyExecOptions {
            force_wasm_engine: true,
            ..Default::default()
        },
    );
    assert!(
        cert.ok,
        "MOCHA-01 prove_mode Formal Safety Gate Certification failed:\n{:#?}",
        cert.failures
    );
}

#[test]
fn setup_card_on_mocha01_captures_stock_datum_multistage_clamps_tools_and_inspection() {
    let src = mocha01_src();
    let mut opts = CompileOptions {
        controller: Some("mitsubishi_m80".into()),
        program_number: Some(5010),
        optimize_tool_changes: Some(true),
        ..Default::default()
    };
    opts.mill3_post.prove_mode = true;

    let res = compile_program_with_config_and_pickup(&src, &opts, Some(false), Some("manual"));
    assert!(res.ok, "MOCHA-01 compile failed");

    let card = res.setup_card.as_ref().expect("setup_card must be populated on CompileResult");
    assert_eq!(card.program_name, "MOCHA-01_Bedplate_MultiStage");
    assert_eq!(card.flavor, "mill_3axis");
    assert_eq!(card.material, "SUS304");
    assert_eq!(card.hardness_hb, Some(170.0));
    assert_eq!(card.controller, "mitsubishi_m80");
    assert_eq!(card.setup_count, 2);
    assert!(card.total_tool_changes >= 8);
    assert!(card.estimated_cycle_seconds > 0.0);
    assert!(card.prove_mode);
    assert!(card.safe_restart_blocks);

    // Raw stock dimensions: 650 x 145 x 25 mm
    assert_eq!(card.stock.form, "block");
    assert_eq!(card.stock.size_x_mm, Some(650.0));
    assert_eq!(card.stock.size_y_mm, Some(145.0));
    assert_eq!(card.stock.size_z_mm, Some(25.0));

    // Setups & multi-stage clamp layout
    assert_eq!(card.setups.len(), 2);
    let s1 = &card.setups[0];
    let s2 = &card.setups[1];
    assert_eq!(s1.datum.work_offset, "G54");
    assert_eq!(s2.datum.work_offset, "G55");
    assert_eq!(s2.parallels_top_z_mm, Some(-20.0));
    assert!(
        s2.datum.instructions.iter().any(|i| i.contains("Tram Op 1 rear wall")),
        "Op 2 datum instructions should include locate_datum manual_note: {:?}",
        s2.datum.instructions
    );

    assert_eq!(s1.stages.len(), 2, "Op 1 should have 2 workholding stages");
    assert_eq!(s1.stages[0].stage_name, "1A End Clamps 50mm");
    assert_eq!(s1.stages[0].clamps.len(), 2);
    assert_eq!(s1.stages[1].stage_name, "1B Edge Clamps Inset");
    assert_eq!(s1.stages[1].clamps.len(), 4);
    assert_eq!(s1.stages[0].max_clamp_z_top_mm, 16.0);
    assert!(
        s1.stages[0].clamps.iter().all(|c| c.bite_mm >= 10.0),
        "Op 1A strap clamps should have >= 10mm bite: {:#?}",
        s1.stages[0].clamps
    );
    assert!(
        !s1.swap_checkpoints.is_empty(),
        "Op 1 should include M00 clamp swap checkpoint"
    );
    assert!(!s1.swap_checkpoints[0].install_clamps.is_empty());
    assert!(!s1.swap_checkpoints[0].release_clamps.is_empty());

    assert_eq!(s2.stages.len(), 2, "Op 2 should have 2 workholding stages");
    assert_eq!(s2.stages[0].clamps.len(), 2);
    assert_eq!(s2.stages[1].clamps.len(), 4);
    assert!(!s2.swap_checkpoints.is_empty(), "Op 2 should include M00 clamp swap checkpoint");

    // Tool crib & minimum stickout table
    assert_eq!(card.tools.len(), 8, "MOCHA-01 declares & uses 8 tools (T01..T08)");
    let slot8 = card.tools.iter().find(|t| t.name == "slot_8").expect("missing slot_8");
    assert_eq!(slot8.tool_number, 3);
    assert_eq!(slot8.diameter_mm, Some(8.0));
    assert_eq!(slot8.flute_length_mm, Some(22.0));
    assert!(
        slot8.deepest_z_min_mm.is_some_and(|z| z <= -20.2),
        "slot_8 deepest Z should reach <= -20.2mm, got {:?}",
        slot8.deepest_z_min_mm
    );
    assert!(
        slot8.min_required_stickout_mm.is_some_and(|s| s >= 25.0),
        "slot_8 min stickout should be >= 25mm (cut depth + clearance), got {:?}",
        slot8.min_required_stickout_mm
    );
    assert_eq!(slot8.max_rpm, Some(2400.0));
    assert!(slot8.max_feed_mm_min.is_some_and(|f| f >= 220.0));

    // Inspection checkpoints
    assert!(
        card.inspection_checkpoints.iter().any(|c| c.category == "face_height"),
        "missing face_height inspection checkpoint"
    );
    assert!(
        card.inspection_checkpoints
            .iter()
            .any(|c| c.category == "outer_profile" && c.nominal_mm.contains("625.00 x 120.00")),
        "missing outer_profile 625.00 x 120.00 inspection checkpoint: {:#?}",
        card.inspection_checkpoints
    );
    assert!(
        card.inspection_checkpoints
            .iter()
            .any(|c| c.category == "slot_or_pocket" && c.nominal_mm.contains("9.10")),
        "missing thru-slot 9.10mm inspection checkpoint: {:#?}",
        card.inspection_checkpoints
    );
    assert!(
        card.inspection_checkpoints
            .iter()
            .any(|c| c.category == "hole_bore" && c.nominal_mm.contains("8.00")),
        "missing H7 dowel bore 8.00mm inspection checkpoint: {:#?}",
        card.inspection_checkpoints
    );
    assert!(
        card.inspection_checkpoints
            .iter()
            .any(|c| c.category == "thickness" && c.nominal_mm.contains("20.00")),
        "missing finished 20.00mm thickness inspection checkpoint: {:#?}",
        card.inspection_checkpoints
    );

    // JSON round-trip + Markdown + plain text rendering
    let json_str = serde_json::to_string_pretty(card).expect("serialize setup card JSON");
    let roundtrip: PreFlightSetupCard =
        serde_json::from_str(&json_str).expect("deserialize setup card JSON");
    assert_eq!(roundtrip.program_name, card.program_name);
    assert_eq!(roundtrip.tools.len(), 8);

    let md = card.render_markdown();
    assert!(md.contains("# Pre-Flight Setup Card: MOCHA-01_Bedplate_MultiStage"));
    assert!(md.contains("## Tool Crib & Minimum Stickout"));
    assert!(md.contains("| `T01` |"));
    assert!(md.contains("1A End Clamps 50mm"));
    assert!(md.contains("1B Edge Clamps Inset"));
    assert!(md.contains("## Mid-Stage & First-Article Caliper Inspection Checkpoints"));

    let txt = card.render_plain_text();
    assert!(txt.contains("CLEARNC PRE-FLIGHT SETUP CARD: MOCHA-01_Bedplate_MultiStage"));
    assert!(txt.contains("--- TOOL CRIB & MINIMUM STICKOUT ---"));
}

#[test]
fn cli_setup_card_and_prove_flags_work_end_to_end() {
    let bin = env!("CARGO_BIN_EXE_clearnc");

    // 1. `clearnc setup-card <file> --format md --machine mitsubishi_m80`
    let out_md = Command::new(bin)
        .args([
            "setup-card",
            "examples/mocha01_bedplate_multistage_mill3.cnc",
            "--format",
            "md",
            "--machine",
            "mitsubishi_m80",
        ])
        .output()
        .expect("run clearnc setup-card --format md");
    assert!(
        out_md.status.success(),
        "clearnc setup-card --format md failed: {}",
        String::from_utf8_lossy(&out_md.stderr)
    );
    let md_stdout = String::from_utf8_lossy(&out_md.stdout);
    assert!(md_stdout.contains("# Pre-Flight Setup Card: MOCHA-01_Bedplate_MultiStage"));
    assert!(md_stdout.contains("## Tool Crib & Minimum Stickout"));

    // 2. `clearnc setup-card <file> --format json --machine mitsubishi_m80`
    let out_json = Command::new(bin)
        .args([
            "setup-card",
            "examples/mocha01_bedplate_multistage_mill3.cnc",
            "--format",
            "json",
            "--machine",
            "mitsubishi_m80",
        ])
        .output()
        .expect("run clearnc setup-card --format json");
    assert!(out_json.status.success());
    let parsed: PreFlightSetupCard =
        serde_json::from_slice(&out_json.stdout).expect("valid setup-card JSON from CLI");
    assert_eq!(parsed.program_name, "MOCHA-01_Bedplate_MultiStage");
    assert_eq!(parsed.tools.len(), 8);

    // 3. `clearnc compile <file> --prove --setup-card --controller mitsubishi_m80`
    let out_prove = Command::new(bin)
        .args([
            "compile",
            "examples/sensor_bracket_mill3.cnc",
            "--prove",
            "--setup-card",
            "--controller",
            "mitsubishi_m80",
        ])
        .output()
        .expect("run clearnc compile --prove --setup-card");
    assert!(
        out_prove.status.success(),
        "clearnc compile --prove --setup-card failed: {}",
        String::from_utf8_lossy(&out_prove.stderr)
    );
    let prove_stdout = String::from_utf8_lossy(&out_prove.stdout);
    assert!(prove_stdout.contains("FIRST-ARTICLE PROVING MODE"));
    assert!(prove_stdout.contains("N100 G17 G21 G40 G49 G80 G90 G94"));
    assert!(prove_stdout.contains("PROVE CHECK: Z-APPROACH TO Z"));
    assert!(prove_stdout.contains("=== setup_card ==="));
}
