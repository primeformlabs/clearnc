use std::path::PathBuf;

use clearnc::{
    certify_program, certify_tool_setup_nc, CertifyExecOptions, CertifyRequest,
    ToolSetupCertConfig, ToolSetupSlotSpec, ENGINE_LEAN4, ENGINE_WASM,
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

fn wasm_opts() -> CertifyExecOptions {
    CertifyExecOptions {
        explicit_certifier_bin: None,
        force_wasm_engine: true,
        require_lean4_binary: false,
    }
}

fn certify_req(source: String, controller: &str) -> CertifyRequest {
    CertifyRequest {
        source,
        controller: Some(controller.into()),
        tooling_map: None,
        tool_offsets: None,
        program_number: Some(4200),
        optimize_tool_changes: Some(false),
        resolution: Some("standard".into()),
        mill3_post: None,
        lathe_post: None,
        has_probe: Some(false),
        pickup_mode: Some("manual".into()),
        gcode_override: None,
    }
}

fn with_unreferenced_tools(example_rel_path: &str) -> String {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join(example_rel_path);
    let src = std::fs::read_to_string(&path)
        .unwrap_or_else(|e| panic!("failed to read {}: {e}", path.display()));
    assert!(
        src.contains("tools {"),
        "expected 'tools {{' block in {example_rel_path}"
    );
    src.replacen("tools {", "tools {\n  referenced: false", 1)
}

#[test]
fn positive_tool_setup_certified_all_four_flavors() {
    let (opts, expected_engine) = certifier_opts();
    let cases = [
        ("examples/large_plate_strap_g68_mill3.cnc", "mitsubishi_m80", "mill_3axis"),
        ("examples/drive_shaft_lathe.cnc", "syntec_22ta", "lathe"),
        ("examples/manifold_5sided_mill5.cnc", "fanuc_5axis", "mill_5axis"),
        ("examples/drive_hub_integrex_i200st.cnc", "mazak_integrex_i200st", "mill_turn"),
    ];

    for (example, controller, expected_flavor) in cases {
        let src = with_unreferenced_tools(example);
        let report = certify_program(&certify_req(src, controller), &opts);
        assert_eq!(
            report.engine, expected_engine,
            "{example}: unexpected engine"
        );
        assert_eq!(
            report.flavor, expected_flavor,
            "{example}: unexpected flavor"
        );
        assert!(
            report.ok,
            "{example} failed certification: {:?}",
            report.failures
        );
        assert_eq!(
            report.tool_setup_certified,
            Some(true),
            "{example}: expected tool_setup_certified == Some(true)"
        );
        assert!(
            report
                .invariants_verified
                .iter()
                .any(|inv| inv.theorem == "checkToolSetup_sound"
                    && inv.module == "ClearNCProofs.ToolSetupSafety"),
            "{example}: missing checkToolSetup_sound in invariants_verified"
        );
    }
}

#[test]
fn backward_compat_no_tool_setup_leaves_field_none() {
    let (opts, expected_engine) = certifier_opts();
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("examples/large_plate_strap_g68_mill3.cnc");
    let src = std::fs::read_to_string(path).unwrap();
    let report = certify_program(&certify_req(src, "mitsubishi_m80"), &opts);
    assert_eq!(report.engine, expected_engine);
    assert!(report.ok, "failures: {:?}", report.failures);
    assert_eq!(report.tool_setup_certified, None);
    assert!(
        !report
            .invariants_verified
            .iter()
            .any(|inv| inv.theorem == "checkToolSetup_sound"),
        "checkToolSetup_sound should not appear when no tool_setup_gcode was generated"
    );
}

#[test]
fn negative_tool_setup_mutations_rejected_lean4_and_wasm_parity() {
    let (primary_opts, _primary_engine) = certifier_opts();
    let engines: Vec<(&str, CertifyExecOptions)> = if resolve_lean4_certifier_bin().is_some() {
        vec![("lean4", primary_opts), ("wasm", wasm_opts())]
    } else {
        vec![("wasm", wasm_opts())]
    };

    let lathe_cfg = ToolSetupCertConfig {
        dialect: "fanuc".into(),
        is_lathe_like: true,
        is_mill_turn: false,
        machine_max_rpm: 4000,
        stock_dia_um: 50_000,
        x_travel_um: 200_000,
        allowed_slots: vec![ToolSetupSlotSpec {
            tool_number: 1,
            h_offset: 1,
            d_offset: 1,
        }],
    };
    let mazak_mt_cfg = ToolSetupCertConfig {
        dialect: "mazak".into(),
        is_lathe_like: true,
        is_mill_turn: true,
        machine_max_rpm: 4000,
        stock_dia_um: 60_000,
        x_travel_um: 400_000,
        allowed_slots: vec![ToolSetupSlotSpec {
            tool_number: 1,
            h_offset: 1,
            d_offset: 1,
        }],
    };

    // Baseline valid tool setup NC passes both engines.
    let valid_lathe = "\
%
O5200
G21 G40 G90 G98
G28 U0. W0.
T0101
G97 S600 M03
G99
G01 U-0.5 F0.1
M05
G28 U0. W0.
M00
M30
%
";

    for (label, opts) in &engines {
        let ok_res = certify_tool_setup_nc(valid_lathe, &lathe_cfg, opts);
        assert!(ok_res.is_ok(), "[{label}] baseline valid NC rejected: {ok_res:?}");
    }

    let cases: Vec<(&str, &str, &ToolSetupCertConfig, &str)> = vec![
        (
            "g96_css",
            "%\nO5201\nG21 G40 G90 G98\nT0101\nG96 S180 M03\nM05\nM30\n%\n",
            &lathe_cfg,
            "TOOL_SETUP_FORBIDDEN_G96_CSS",
        ),
        (
            "workpiece_g00",
            "%\nO5202\nG21 G40 G90 G98\nT0101\nG00 X20. Z5.\nM30\n%\n",
            &lathe_cfg,
            "TOOL_SETUP_FORBIDDEN_G00_RAPID",
        ),
        (
            "spindle_on_at_m00",
            "%\nO5203\nG21 G40 G90 G98\nT0101\nG97 S500 M03\nM00\nM05\nM30\n%\n",
            &lathe_cfg,
            "TOOL_SETUP_SPINDLE_ON_AT_M00",
        ),
        (
            "rpm_exceeds_ceiling",
            "%\nO5204\nG21 G40 G90 G98\nT0101\nG97 S1500 M03\nM05\nM30\n%\n",
            &lathe_cfg,
            "TOOL_SETUP_RPM_EXCEEDS_CEILING",
        ),
        (
            "unauthorized_tool_slot",
            "%\nO5205\nG21 G40 G90 G98\nT9901\nM30\n%\n",
            &lathe_cfg,
            "TOOL_SETUP_TOOL_SLOT_MISMATCH",
        ),
        (
            "mazak_g28_w0",
            "%\nO5206\nG21 G40 G90 G98\nG28 W0.\nM30\n%\n",
            &mazak_mt_cfg,
            "TOOL_SETUP_MAZAK_G28_W0",
        ),
    ];

    for (name, nc, cfg, expected_code) in cases {
        for (label, opts) in &engines {
            let res = certify_tool_setup_nc(nc, cfg, opts);
            let errs = res.unwrap_err_or_else(|| {
                panic!("[{label}] case '{name}' unexpectedly passed certification")
            });
            assert!(
                errs.iter().any(|f| f.code == expected_code),
                "[{label}] case '{name}': expected {expected_code}, got {:?}",
                errs.iter().map(|f| &f.code).collect::<Vec<_>>()
            );
        }
    }
}

trait UnwrapErrOrElse<T, E> {
    fn unwrap_err_or_else<F: FnOnce() -> E>(self, f: F) -> E;
}

impl<T, E> UnwrapErrOrElse<T, E> for Result<T, E> {
    fn unwrap_err_or_else<F: FnOnce() -> E>(self, f: F) -> E {
        match self {
            Ok(_) => f(),
            Err(e) => e,
        }
    }
}
