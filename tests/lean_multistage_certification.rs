use std::path::PathBuf;

use clearnc::{
    certify_program, CertifyExecOptions, CertifyRequest, GcodeOverride, ENGINE_LEAN4, ENGINE_WASM,
};

fn resolve_lean4_certifier_bin() -> Option<String> {
    if let Ok(env_bin) = std::env::var("CLEARNC_CERTIFY_BIN") {
        if !env_bin.trim().is_empty() {
            let p = PathBuf::from(&env_bin);
            assert!(
                p.is_file(),
                "CLEARNC_CERTIFY_BIN points to missing binary: {}",
                p.display()
            );
            return Some(env_bin);
        }
    }
    let manifest_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let bin = manifest_dir.join("proofs/.lake/build/bin/clearnc-certify");
    if bin.is_file() {
        return Some(bin.to_string_lossy().into_owned());
    }
    if std::env::var("CLEARNC_REQUIRE_LEAN4").ok().as_deref() == Some("1") {
        panic!(
            "CLEARNC_REQUIRE_LEAN4=1 is set, but Lean 4 clearnc-certify binary was not found at {} (run `cd proofs && lake build`)",
            bin.display()
        );
    }
    None
}

/// Returns `(exec_opts, expected_engine)`. Uses strict native Lean 4 whenever
/// `clearnc-certify` is available (always enforced in `lean-proofs.yml` via
/// `CLEARNC_CERTIFY_BIN` / `CLEARNC_REQUIRE_LEAN4=1`), and falls back cleanly
/// to the embedded WASM Safety Gate in Rust-only CI jobs where Lean is not built.
fn certifier_opts() -> (CertifyExecOptions, &'static str) {
    if let Some(bin) = resolve_lean4_certifier_bin() {
        (
            CertifyExecOptions {
                explicit_certifier_bin: Some(bin),
                force_wasm_engine: false,
                require_lean4_binary: true,
            },
            ENGINE_LEAN4,
        )
    } else {
        (CertifyExecOptions::default(), ENGINE_WASM)
    }
}

fn certify_req(source: String, gcode_override: Option<GcodeOverride>) -> CertifyRequest {
    CertifyRequest {
        source,
        controller: Some("mitsubishi_m80".into()),
        tooling_map: None,
        tool_offsets: None,
        program_number: Some(4100),
        optimize_tool_changes: Some(false),
        resolution: Some("standard".into()),
        mill3_post: None,
        lathe_post: None,
        has_probe: Some(false),
        pickup_mode: Some("manual".into()),
        gcode_override,
    }
}

// =============================================================================
// 2. Strict Stage-Aware Lean 4 Multistage Certification
// =============================================================================

const MULTISTAGE_TWO_STAGE_SRC: &str = r#"clearnc v1

program "Lean4_StageAware_TwoStage_Plate" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6"
  author:   engineer
}

stock {
  form: block
  size: (200mm, 120mm, 20mm)
}

tools {
  tool em10   { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 35mm, center_cutting: true, material: carbide }
  tool drill6 { pocket: 2, type: twist_drill,   dia: 6mm,  max_depth: 30mm, material: carbide }
}

contour inner_pocket {
  rect center: (0mm, 0mm), size: (40mm, 30mm), corner_rad: 6mm
}

setup "Op 1 - 2-Stage Strap Clamps" (axis: +Z) {
  workholding {
    type:            strap_clamps
    clamp_clearance: 3.0mm
    blend_overlap:   4.0mm
    stages: [
      stage(
        name: "1A Left Clamp",
        keep_out: [
          clamp(name: "stage1a_left", center: (-85mm, 0mm), size: (30mm, 40mm), z_top: 18mm)
        ]
      ),
      stage(
        name: "1B Front Clamp",
        keep_out: [
          clamp(name: "stage1b_front", center: (0mm, -55mm), size: (40mm, 20mm), z_top: 18mm)
        ]
      )
    ]
  }

  datum {
    work_offset: "G54"
    x_zero:      stock_center
    y_zero:      stock_center
    z_zero:      stock_top
  }

  safety {
    retract_z:     35mm
    clearance_z:   2mm
    cut_direction: climb
  }

  step "Machine center pocket in Stage 1A" {
    pocket {
      tool:      em10
      boundary:  inner_pocket
      z_top:     0mm
      z_bottom:  -6mm
      step_down: 3mm
      step_over: 45%
      entry:     helix(dia: 6mm, ramp: 3deg)
      speed:     6000 rpm
      feed:      800 mm/min
      coolant:   flood
    }
  }

  step "Drill holes across Stage 1A (under front clamp zone) and Stage 1B (under left clamp zone)" {
    drill {
      tool:    drill6
      at:      [(0mm, -55mm), (-85mm, 0mm)]
      z_top:   0mm
      depth:   12mm
      peck:    4mm
      speed:   3000 rpm
      feed:    240 mm/min
      coolant: flood
    }
  }
}
"#;

#[test]
fn lean4_strict_certifies_clamp_swap_plate_and_multistage_programs() {
    let (opts, expected_engine) = certifier_opts();

    // 1. Shipped `clamp_swap_plate_mill3.cnc` (manual `clamp_swap` releasing outer straps)
    let clamp_src = include_str!("../examples/clamp_swap_plate_mill3.cnc");
    let cert_clamp = certify_program(&certify_req(clamp_src.to_string(), None), &opts);
    assert!(
        cert_clamp.ok,
        "clamp_swap_plate_mill3.cnc must pass strict certification, failures: {:#?}",
        cert_clamp.failures
    );
    assert_eq!(cert_clamp.engine, expected_engine);
    assert!(
        cert_clamp
            .invariants_verified
            .iter()
            .any(|inv| inv.theorem == "mill3_soundness_multistage_keepouts"),
        "expected mill3_soundness_multistage_keepouts in verified invariants"
    );

    // 2. Shipped `mocha01_bedplate_multistage_mill3.cnc` (2 setups × 2-stage Stage A -> M00 -> Stage B)
    let mocha_src = include_str!("../examples/mocha01_bedplate_multistage_mill3.cnc");
    let cert_mocha = certify_program(&certify_req(mocha_src.to_string(), None), &opts);
    assert!(
        cert_mocha.ok,
        "mocha01_bedplate_multistage_mill3.cnc must pass strict certification, failures: {:#?}",
        cert_mocha.failures
    );
    assert_eq!(cert_mocha.engine, expected_engine);
    assert_eq!(cert_mocha.sections_checked, 2);

    // 3. Dedicated Stage 1A -> M00 -> Stage 1B program compiled & certified
    let cert_two = certify_program(
        &certify_req(MULTISTAGE_TWO_STAGE_SRC.to_string(), None),
        &opts,
    );
    assert!(
        cert_two.ok,
        "2-stage program must pass strict certification, failures: {:#?}",
        cert_two.failures
    );
    assert_eq!(cert_two.engine, expected_engine);
    assert!(
        cert_two.envelope_summary.contains("stages=2"),
        "expected stages=2 in envelope summary, got: {}",
        cert_two.envelope_summary
    );
}

#[test]
fn lean4_multistage_enforces_active_stage_clamps_and_clears_removed_stage1a_clamps() {
    let (opts, expected_engine) = certifier_opts();

    // Negative 1: Stage 1A rapid descends into active Stage 1A clamp (`stage1a_left` at X=-85, Y=0, Z<=18)
    let nc_stage1a_crash = "\
%
O4101 (STAGE 1A CLAMP CRASH)
G21 G17 G40 G49 G80 G90 G94
G54
G91 G28 Z0.
G90
T01 M06
S6000 M03
G00 G43 H01 Z35.
G00 X-85. Y0.
G00 Z10.
G00 Z35.
M05
G91 G28 Z0.
G90
M30
%
";
    let cert_1a_crash = certify_program(
        &certify_req(
            MULTISTAGE_TWO_STAGE_SRC.to_string(),
            Some(GcodeOverride::Single(nc_stage1a_crash.into())),
        ),
        &opts,
    );
    assert_eq!(cert_1a_crash.engine, expected_engine);
    assert!(
        !cert_1a_crash.ok,
        "Stage 1A rapid into active stage1a_left clamp MUST be rejected by Lean 4!"
    );
    assert!(
        cert_1a_crash
            .failures
            .iter()
            .any(|f| f.code.contains("RAPID_INTO_KEEPOUT_BOX(stage1a_left)")),
        "expected RAPID_INTO_KEEPOUT_BOX(stage1a_left), got: {:#?}",
        cert_1a_crash.failures
    );

    // Negative 2: Stage 1B rapid (after M00 CLAMP SWAP) descends into newly installed `stage1b_front`
    // clamp at (X=0, Y=-55, Z<=18) -> MUST be rejected by Lean 4!
    let nc_stage1b_crash = "\
%
O4102 (STAGE 1B CLAMP CRASH)
G21 G17 G40 G49 G80 G90 G94
G54
G91 G28 Z0.
G90
T01 M06
S6000 M03
G00 G43 H01 Z35.
G00 X0. Y0.
G00 Z10.
G00 Z35.
M05
G91 G28 Z0.
G90
M00 (CLAMP SWAP TO 1B FRONT CLAMP: TIGHTEN NEW FIRST, THEN REMOVE OLD)
G91 G28 Z0.
G90
T01 M06
S6000 M03
G00 G43 H01 Z35.
G00 X0. Y-55.
G00 Z10.
G00 Z35.
M05
G91 G28 Z0.
G90
M30
%
";
    let cert_1b_crash = certify_program(
        &certify_req(
            MULTISTAGE_TWO_STAGE_SRC.to_string(),
            Some(GcodeOverride::Single(nc_stage1b_crash.into())),
        ),
        &opts,
    );
    assert_eq!(cert_1b_crash.engine, expected_engine);
    assert!(
        !cert_1b_crash.ok,
        "Stage 1B rapid into newly installed stage1b_front clamp MUST be rejected by Lean 4!"
    );
    assert!(
        cert_1b_crash
            .failures
            .iter()
            .any(|f| f.code.contains("RAPID_INTO_KEEPOUT_BOX(stage1b_front)")),
        "expected RAPID_INTO_KEEPOUT_BOX(stage1b_front), got: {:#?}",
        cert_1b_crash.failures
    );

    // Positive 3: Stage 1B rapid (after M00 CLAMP SWAP) passes cleanly through the *removed*
    // Stage 1A clamp zone (`X=-85, Y=0, Z=10`) while clearing active `stage1b_front` -> ACCEPTED!
    let nc_stage1b_clears_removed = "\
%
O4103 (STAGE 1B CLEARS REMOVED STAGE 1A CLAMP)
G21 G17 G40 G49 G80 G90 G94
G54
G91 G28 Z0.
G90
T01 M06
S6000 M03
G00 G43 H01 Z35.
G00 X0. Y0.
G00 Z10.
G00 Z35.
M05
G91 G28 Z0.
G90
M00 (CLAMP SWAP TO 1B FRONT CLAMP: TIGHTEN NEW FIRST, THEN REMOVE OLD)
G91 G28 Z0.
G90
T01 M06
S6000 M03
G00 G43 H01 Z35.
G00 X-85. Y0.
G00 Z10.
G00 Z35.
M05
G91 G28 Z0.
G90
M30
%
";
    let cert_1b_ok = certify_program(
        &certify_req(
            MULTISTAGE_TWO_STAGE_SRC.to_string(),
            Some(GcodeOverride::Single(nc_stage1b_clears_removed.into())),
        ),
        &opts,
    );
    assert_eq!(cert_1b_ok.engine, expected_engine);
    assert!(
        cert_1b_ok.ok,
        "Stage 1B rapid over removed stage1a_left clamp zone MUST be accepted by Lean 4, failures: {:#?}",
        cert_1b_ok.failures
    );
}
