use std::fs;
use std::process::Command;

use serde_json::json;

#[test]
fn cli_prove_mode_works_across_lathe_mill5_and_millturn() {
    let bin = env!("CARGO_BIN_EXE_clearnc");
    for (file, controller) in [
        ("examples/drive_shaft_lathe.cnc", "syntec_22ta"),
        ("examples/manifold_5sided_mill5.cnc", "fanuc_5axis"),
        (
            "examples/drive_hub_integrex_i200st.cnc",
            "mazak_integrex_i200st",
        ),
    ] {
        let out = Command::new(bin)
            .args(["compile", file, "--controller", controller, "--prove"])
            .output()
            .expect("run clearnc compile --prove");
        assert!(
            out.status.success(),
            "compile --prove failed for {file} ({controller}): {}",
            String::from_utf8_lossy(&out.stderr)
        );
        let stdout = String::from_utf8_lossy(&out.stdout);
        assert!(
            stdout.contains("FIRST-ARTICLE PROVING MODE"),
            "{file} ({controller}) missing prove banner"
        );
        assert!(
            stdout.contains("SAFE RESTART N"),
            "{file} ({controller}) missing safe-restart header"
        );
    }
}

#[test]
fn cli_machine_file_registers_and_selects_a_custom_machine() {
    let bin = env!("CARGO_BIN_EXE_clearnc");
    let profile = json!({
        "id": "test_custom_lathe_cli",
        "manufacturer": "ShopTurn",
        "model": "L-250",
        "flavor": "lathe",
        "dialect": "syntec_turn",
        "kinematics": {
            "archetype": "lathe_2axis",
            "x_travel_mm": 220.0,
            "y_travel_mm": 0.0,
            "z_travel_mm": 550.0,
            "max_spindle_rpm": 4500,
            "taper": "VDI40",
            "has_sub_spindle": false
        },
        "options": {
            "bar_feeder_mcode": "M68",
            "tsc_bar": 20.0,
            "high_speed_mode": "G05.1 Q1"
        }
    });
    let path = std::env::temp_dir().join(format!(
        "clearnc_custom_machine_{}_{}.json",
        std::process::id(),
        std::thread::current().name().unwrap_or("test").replace([':', '/'], "_")
    ));
    fs::write(&path, serde_json::to_vec_pretty(&profile).unwrap()).expect("write custom machine");

    let out = Command::new(bin)
        .args([
            "compile",
            "examples/drive_shaft_lathe.cnc",
            "--machine-file",
            path.to_str().expect("utf-8 temp path"),
            "--prove",
        ])
        .output()
        .expect("run clearnc compile --machine-file");
    let _ = fs::remove_file(&path);
    assert!(
        out.status.success(),
        "custom machine compile failed: {}",
        String::from_utf8_lossy(&out.stderr)
    );
    let stdout = String::from_utf8_lossy(&out.stdout);
    assert!(stdout.contains("FIRST-ARTICLE PROVING MODE"));
    assert!(stdout.contains("SAFE RESTART N"));
}

#[test]
fn wasm_compile_prove_flags_apply_across_flavors() {
    for (file, controller) in [
        ("examples/drive_shaft_lathe.cnc", "syntec_22ta"),
        ("examples/manifold_5sided_mill5.cnc", "fanuc_5axis"),
        (
            "examples/drive_hub_integrex_i200st.cnc",
            "mazak_integrex_i200st",
        ),
    ] {
        let source = fs::read_to_string(file).expect("read example");
        let req = serde_json::to_vec(&json!({
            "source": source,
            "controller": controller,
            "prove_mode": true,
            "safe_restart_blocks": true
        }))
        .unwrap();
        let out = clearnc::wasm::compile_json(&req).expect("wasm compile_json");
        let text = String::from_utf8(out).expect("utf-8 JSON");
        let val: serde_json::Value = serde_json::from_str(&text).expect("valid JSON");
        assert_eq!(val["ok"], true, "{file} ({controller}) failed: {text}");
        assert!(
            text.contains("FIRST-ARTICLE PROVING MODE"),
            "{file} ({controller}) API did not set prove mode"
        );
        assert!(
            text.contains("SAFE RESTART N"),
            "{file} ({controller}) API did not set safe-restart headers"
        );
    }
}
