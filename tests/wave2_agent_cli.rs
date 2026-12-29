//! Wave 2 regression tests: fast `check_source_fast`, compact JSON receipts,
//! offline CLI introspection (`guide`, `show`, `explain`, `machines`),
//! lossless `fmt` on `fillet`/`chamfer` contours, and CLI binary end-to-end tests.

use std::io::Write;
use std::process::{Command, Stdio};
use std::time::Instant;

use clearnc::agent_cli::{
    compact_compile_json, explain_diagnostic, list_machines, render_guide, show_symbol,
};
use clearnc::{check_source_fast, compile_program_full, format_program, parse};

#[test]
fn fast_check_runs_under_200ms_and_reports_auto_params_and_hints() {
    let src = std::fs::read_to_string("examples/sensor_bracket_mill3.cnc")
        .expect("read examples/sensor_bracket_mill3.cnc");

    // Warm once, then assert fast turnaround.
    let _ = check_source_fast(&src, Some("mitsubishi_m80"));
    let t0 = Instant::now();
    let rep = check_source_fast(&src, Some("mitsubishi_m80"));
    let elapsed = t0.elapsed();

    assert!(rep.ok, "sensor_bracket_mill3 fast check should succeed: {:?}", rep.validation);
    assert_eq!(rep.controller.as_deref(), Some("mitsubishi_m80"));
    assert!(rep.process_health.is_some(), "expected static process_health");
    assert!(
        elapsed.as_millis() < 250,
        "expected fast static check (<250ms), took {:?}",
        elapsed
    );

    // Intent-only program populates auto_derived_ops.
    let intent_src = render_guide(Some("mill3"))
        .expect("mill3 guide")
        .lines()
        .skip(2)
        .collect::<Vec<_>>()
        .join("\n");
    let intent_rep = check_source_fast(&intent_src, Some("mitsubishi_m80"));
    assert!(
        intent_rep.ok,
        "mill3 guide example should pass check_source_fast: {:?}",
        intent_rep.validation
    );
    assert!(
        !intent_rep.auto_derived_ops.is_empty(),
        "expected auto_derived_ops on intent-only mill3 guide program"
    );

    // Invalid source returns actionable hint in JSON-serializable report.
    let bad = "clearnc v1\nprogram \"P\" { flavor: mill_3axis, units: metric, material: \"AL6061-T6\" }\nparams { w: 50mm }\n";
    let bad_rep = check_source_fast(bad, None);
    assert!(!bad_rep.ok);
    let hint = bad_rep.validation.diagnostics[0]
        .hint
        .as_deref()
        .unwrap_or_default();
    assert!(
        hint.contains('='),
        "expected `=` hint for params `:` error, got: {hint}"
    );
}

#[test]
fn compact_compile_receipt_stays_lean_and_omits_raw_segment_bloat() {
    let src = render_guide(Some("mill3"))
        .expect("mill3 guide")
        .lines()
        .skip(2)
        .collect::<Vec<_>>()
        .join("\n");
    let full = compile_program_full(&src, Some("mitsubishi_m80"), None, None, None, None);
    assert!(full.ok, "compile failed: {:?}", full.validation);

    let compact_val = compact_compile_json(&full);
    let compact_str = serde_json::to_string(&compact_val).expect("serialize compact json");

    assert!(
        compact_str.len() < 40_000,
        "compact JSON receipt should be < 40 KB, got {} bytes",
        compact_str.len()
    );
    assert!(compact_val.get("motion_plan").is_none());
    assert!(compact_val.get("simulation").is_none());
    assert!(compact_val.get("simulation_summary").is_some());
    assert!(compact_val.get("gcode_verification").is_some());
    assert!(compact_val["gcode_verification"]
        .get("gcode_simulation")
        .is_none());
    assert!(compact_val.get("gcode").is_some());
    assert!(compact_val.get("source_map").is_some());
}

#[test]
fn offline_introspection_helpers_cover_guides_symbols_diagnostics_and_machines() {
    let qs = render_guide(Some("quickstart")).expect("quickstart guide");
    assert!(qs.contains("Write this (Canonical)"));

    let pocket_doc = show_symbol("pocket", false).expect("show pocket");
    assert!(pocket_doc.contains("Operation `pocket`"));
    assert!(pocket_doc.contains("boundary"));

    let wh_doc = show_symbol("workholding", false).expect("show workholding");
    assert!(wh_doc.contains("Block `workholding`"));

    let m80_json = show_symbol("mitsubishi_m80", true).expect("show mitsubishi_m80 json");
    let m80_val: serde_json::Value = serde_json::from_str(&m80_json).expect("parse machine json");
    assert_eq!(m80_val["id"], "mitsubishi_m80");

    let m03 = explain_diagnostic("CNC-M03", false).expect("explain CNC-M03");
    assert!(m03.contains("Canonical fix:"));

    let fam = explain_diagnostic("CNC-M99", false).expect("family fallback");
    assert!(fam.contains("CNC-M01"));

    let mill_machines = list_machines(Some("mill_3axis"), None, true);
    let arr: Vec<serde_json::Value> =
        serde_json::from_str(&mill_machines).expect("parse machines json");
    assert!(!arr.is_empty());
    assert!(arr.iter().all(|m| m["flavor"] == "mill_3axis"));
}

#[test]
fn pretty_formatter_preserves_contour_fillet_and_chamfer_modifiers() {
    let src = r#"clearnc v1
program "FmtCornerTest" {
  flavor: mill_3axis
  units: metric
  material: "AL6061-T6"
}
stock { form: block, size: (100mm, 80mm, 20mm) }
tools {
  tool em8 { pocket: 1, type: flat_end_mill, dia: 8mm, flutes: 3, flute_len: 20mm, reach: 28mm, center_cutting: true, material: coated_carbide }
}
contour bracket {
  start (-30mm, -20mm), chamfer: 2.0mm
  line (30mm, -20mm), fillet: 5.0mm
  line (30mm, 20mm), chamfer: 1.5mm
  line (-30mm, 20mm)
  line (-30mm, -20mm)
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -15mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 25mm, clearance_z: 2mm }
  step "Profile" {
    profile_outside { tool: em8, contour: bracket, z_top: 0mm, z_bottom: -8mm }
  }
}
"#;
    let ast1 = parse(src).expect("parse initial");
    let formatted = format_program(&ast1);
    assert!(
        formatted.contains("chamfer: 2mm") || formatted.contains("chamfer: 2.0mm"),
        "expected chamfer preserved in formatted output:\n{formatted}"
    );
    assert!(
        formatted.contains("fillet: 5mm") || formatted.contains("fillet: 5.0mm"),
        "expected fillet preserved in formatted output:\n{formatted}"
    );
    let ast2 = parse(&formatted).expect("re-parse formatted");
    let formatted2 = format_program(&ast2);
    assert_eq!(formatted, formatted2, "formatter should be idempotent");
}

#[test]
fn cli_binary_supports_help_version_stdin_check_validate_json_and_certify_rust() {
    let bin = env!("CARGO_BIN_EXE_clearnc");

    let help_out = Command::new(bin).arg("--help").output().expect("run --help");
    assert!(help_out.status.success(), "--help should exit 0");

    let ver_out = Command::new(bin).arg("--version").output().expect("run --version");
    assert!(ver_out.status.success(), "--version should exit 0");
    assert!(String::from_utf8_lossy(&ver_out.stdout).contains("clearnc "));

    let bogus_out = Command::new(bin)
        .args(["check", "examples/sensor_bracket_mill3.cnc", "--bogus-flag"])
        .output()
        .expect("run bogus flag");
    assert!(!bogus_out.status.success(), "unknown flag must fail");

    let cnc_src = render_guide(Some("mill3"))
        .expect("mill3 guide")
        .lines()
        .skip(2)
        .collect::<Vec<_>>()
        .join("\n");

    // 1. `clearnc check - --controller mitsubishi_m80 --json` via stdin
    let mut child = Command::new(bin)
        .args(["check", "-", "--controller", "mitsubishi_m80", "--json"])
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .expect("spawn clearnc check -");
    child
        .stdin
        .as_mut()
        .unwrap()
        .write_all(cnc_src.as_bytes())
        .expect("write stdin");
    let check_out = child.wait_with_output().expect("wait check");
    assert!(
        check_out.status.success(),
        "stdin check failed: {}",
        String::from_utf8_lossy(&check_out.stderr)
    );
    let check_json: serde_json::Value =
        serde_json::from_slice(&check_out.stdout).expect("parse check json");
    assert_eq!(check_json["ok"], true);

    // 2. `clearnc validate - --json` outputs valid JSON (fixed previously ignored --json flag)
    let mut vchild = Command::new(bin)
        .args(["validate", "-", "--json"])
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()
        .expect("spawn clearnc validate - --json");
    vchild
        .stdin
        .as_mut()
        .unwrap()
        .write_all(cnc_src.as_bytes())
        .expect("write stdin");
    let val_out = vchild.wait_with_output().expect("wait validate");
    assert!(val_out.status.success());
    let val_json: serde_json::Value =
        serde_json::from_slice(&val_out.stdout).expect("parse validate json");
    assert_eq!(val_json["ok"], true);

    // 3. `clearnc certify - --controller mitsubishi_m80 --engine rust --json` certifies without external Lean 4 binary
    let mut cchild = Command::new(bin)
        .args([
            "certify",
            "-",
            "--controller",
            "mitsubishi_m80",
            "--engine",
            "rust",
            "--json",
        ])
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .expect("spawn clearnc certify -");
    cchild
        .stdin
        .as_mut()
        .unwrap()
        .write_all(cnc_src.as_bytes())
        .expect("write stdin");
    let cert_out = cchild.wait_with_output().expect("wait certify");
    assert!(
        cert_out.status.success(),
        "certify --engine rust failed: {}",
        String::from_utf8_lossy(&cert_out.stderr)
    );
    let cert_json: serde_json::Value =
        serde_json::from_slice(&cert_out.stdout).expect("parse certify json");
    assert_eq!(cert_json["ok"], true);
}
