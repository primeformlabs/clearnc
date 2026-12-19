//! Integration tests for standalone external `.nc` verification (`verify_external_nc`)
//! and the deterministic Macro-B / subprogram / transform emulator.
//!
//! These programs deliberately contain no ClearNC `(REF ...)` comments: every tool,
//! offset and datum comes from the explicit request payload.

use clearnc::gcode_verify::{verify_external_nc, ExternalNcVerifyReport, ExternalNcVerifyRequest};
use serde_json::{json, Value};

fn mill_tools() -> Value {
    json!([
        {
            "t": 1,
            "h": 1,
            "d": 1,
            "tool_type": "flat_end_mill",
            "dia_mm": 10.0,
            "flute_len_mm": 22.0,
            "reach_mm": 35.0,
            "center_cutting": true
        }
    ])
}

fn stock_block() -> Value {
    json!({
        "form": "block",
        "size": [100.0, 80.0, 20.0]
    })
}

fn clamp_fixture() -> Value {
    json!({
        "kind": "vise",
        "clamps": [
            {
                "name": "clamp",
                "center": [0.0, 20.0],
                "size": [20.0, 20.0],
                "z_top": 15.0
            }
        ]
    })
}

fn verify_mill(gcode: &str) -> ExternalNcVerifyReport {
    verify_mill_with_fixture(gcode, None)
}

fn verify_mill_with_fixture(gcode: &str, fixtures: Option<Value>) -> ExternalNcVerifyReport {
    let mut payload = json!({
        "gcode": gcode,
        "controller": "fanuc_mill",
        "flavor": "mill_3axis",
        "stock": stock_block(),
        "tools": mill_tools(),
    });
    if let Some(fixtures) = fixtures {
        payload["fixtures"] = fixtures;
    }
    let req: ExternalNcVerifyRequest = serde_json::from_value(payload).expect("valid request");
    verify_external_nc(&req)
}

#[test]
fn external_mill_program_verifies_without_ref_comments() {
    let gcode = r#"O2001
G90 G21 G17
T01 M06
S6000 M03
G00 G43 H01 Z25.
G00 X0. Y0.
G01 Z-2. F400.
G01 X20. F800.
G00 Z25.
M05
G91 G28 Z0.
G90
M30
"#;
    assert!(!gcode.contains("(REF"));
    let report = verify_mill(gcode);
    assert!(report.ok, "issues: {:#?}", report.issues);
    assert_eq!(report.sim_collisions_total, 0);
    assert!(report.replayed_moves > 0);
}

#[test]
fn g68_rotation_moves_the_cut_into_a_clamp() {
    // With G68 R90, X20 Y0 is physically X0 Y20 — directly under the clamp.
    let rotated = r#"O3001
G90 G21 G17
T01 M06
S6000 M03
G00 G43 H01 Z25.
G68 X0. Y0. R90.
G00 X20. Y0.
G01 Z-2. F400.
G01 X20. Y0. F800.
G00 Z25.
G69
M05
G91 G28 Z0.
G90
M30
"#;
    let report = verify_mill_with_fixture(rotated, Some(clamp_fixture()));
    assert!(!report.ok, "expected clamp collision after G68 rotation");
    assert!(
        report.sim_collisions_total > 0,
        "expected simulated collision, issues: {:#?}",
        report.issues
    );

    // Same path without rotation stays at X20 Y0, clear of the clamp at (0,20).
    let unrotated = rotated
        .replace("G68 X0. Y0. R90.\n", "")
        .replace("G69\n", "");
    let baseline = verify_mill_with_fixture(&unrotated, Some(clamp_fixture()));
    assert!(baseline.ok, "unrotated baseline should pass: {:#?}", baseline.issues);
    assert_eq!(baseline.sim_collisions_total, 0);
}

#[test]
fn g10_l2_work_offset_shift_is_applied() {
    // P1 is G54. Shifting its Y to 20 moves the tool under the clamp at (0,20).
    let gcode = r#"O3002
G90 G21 G17
T01 M06
S6000 M03
G00 G43 H01 Z25.
G10 L2 P1 Y20.
G54
G00 X0. Y0.
G01 Z-2. F400.
G00 Z25.
M05
G91 G28 Z0.
G90
M30
"#;
    let report = verify_mill_with_fixture(gcode, Some(clamp_fixture()));
    assert!(!report.ok, "expected collision from G10 L2 offset shift");
    assert!(report.sim_collisions_total > 0, "issues: {:#?}", report.issues);

    // The same program under G55 (P2, untouched) must not pick up the shifted G54 table.
    let unshifted = gcode
        .replace("G10 L2 P1 Y20.\n", "")
        .replace("G54\n", "G55\n");
    let baseline = verify_mill_with_fixture(&unshifted, Some(clamp_fixture()));
    assert!(baseline.ok, "unshifted baseline should pass: {:#?}", baseline.issues);
}

#[test]
fn m98_subprogram_rapid_into_clamp_is_detected() {
    let gcode = r#"O3003
G90 G21 G17
T01 M06
S6000 M03
G00 G43 H01 Z25.
M98 P2000 L2
M05
G91 G28 Z0.
G90
M30

O2000
G00 X0. Y20.
G01 Z-2. F400.
G00 Z25.
M99
"#;
    let report = verify_mill_with_fixture(gcode, Some(clamp_fixture()));
    assert!(!report.ok, "expected subprogram collision");
    assert!(report.sim_collisions_total > 0, "issues: {:#?}", report.issues);
}

#[test]
fn missing_probe_off_is_reported() {
    let gcode = r#"O3004
G90 G21 G17
T01 M06
M05
G65 P9832
M30
"#;
    let report = verify_mill(gcode);
    assert!(!report.ok, "missing G65 P9833 must fail verification");
    assert!(
        report
            .issues
            .iter()
            .any(|issue| issue.message.contains("missing G65 P9833")),
        "issues: {:#?}",
        report.issues
    );
}
