//! Issue #18 comprehensive 22-case safety & correctness audit suite.
//! Verifies all static validation, parser safety, simulation panic guards,
//! and compiler/post correctness fixes across all 4 machining flavors.

use std::path::PathBuf;

use clearnc::{compile_program_full, validate_source, CompiledGcode};

fn repo_example(name: &str) -> String {
    let p = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("examples")
        .join(name);
    std::fs::read_to_string(&p)
        .unwrap_or_else(|e| panic!("failed to read {}: {e}", p.display()))
        .replace("\r\n", "\n")
}

fn compile(src: &str, controller: Option<&str>) -> clearnc::CompileResult {
    compile_program_full(src, controller, None, None, Some(true), Some("standard"))
}

fn gcode_text(res: &clearnc::CompileResult) -> String {
    match &res.gcode {
        Some(CompiledGcode::Single(s)) => s.clone(),
        Some(CompiledGcode::Setups(map)) => map.values().cloned().collect::<Vec<_>>().join("\n"),
        None => String::new(),
    }
}

fn error_codes(res: &clearnc::CompileResult) -> Vec<String> {
    res.validation
        .diagnostics
        .iter()
        .filter(|d| d.severity == clearnc::Severity::Error)
        .map(|d| d.code.clone())
        .collect()
}

fn replace_once(src: &str, from: &str, to: &str) -> String {
    assert!(
        src.contains(from),
        "test setup error: snippet not found in source: {from:?}"
    );
    src.replacen(from, to, 1)
}

fn minimal_lathe(body: &str, extra_tools: &str, extra_decls: &str) -> String {
    format!(
        r#"clearnc v1
program "L" {{
  flavor: lathe
  units: metric
  material: "EN8" (180 HB)
}}
stock {{
  form: round_bar
  dia: 45mm
  stick_out: 110mm
}}
tools {{
  tool od_rough {{ type: od_turn, insert: "CNMG120408", hand: right, nose_rad: 0.8mm, approach: 95deg }}
  tool drill20  {{ type: twist_drill, dia: 20mm, max_depth: 60mm }}
  tool tap10    {{ type: rigid_tap, dia: 10mm, max_depth: 20mm, spec: "M10x1.5" }}
  {extra_tools}
}}
{extra_decls}
setup "Op" {{
  workholding {{
    chuck: hard_3jaw
    grip_len: 25mm
    jaw_face_z: -90mm
  }}
  datum {{ z_zero: finished_front_face }}
  safety {{
    safe_index: (dia 180mm, z 50mm)
    clearance_rad: 2mm
    clearance_z: 2mm
    max_spindle: 2500 rpm
  }}
  step "s1" {{
    {body}
  }}
}}
"#
    )
}

fn minimal_mill3(body: &str, extra_tools: &str, workholding: Option<&str>) -> String {
    let wh = workholding.unwrap_or("workholding { type: vise\n grip_z: 5mm\n jaw_top_z: -20mm }");
    format!(
        r#"clearnc v1
program "M" {{
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
}}
stock {{
  form: block
  size: (100mm, 80mm, 25mm)
}}
tools {{
  tool face50 {{ type: face_mill, dia: 50mm, flutes: 5, reach: 40mm, max_step_over: 75% }}
  tool em12   {{ type: flat_end_mill, dia: 12mm, flutes: 3, flute_len: 26mm, reach: 42mm, center_cutting: true }}
  tool em6    {{ type: flat_end_mill, dia: 6mm, flutes: 3, flute_len: 22mm, reach: 32mm, center_cutting: true }}
  tool d68    {{ type: twist_drill, dia: 6.8mm, max_depth: 40mm }}
  tool tapm8  {{ type: rigid_tap, spec: "M8x1.25", lead_threads: 2.5, max_depth: 25mm }}
  {extra_tools}
}}
contour pk   {{ rect center: (0mm, 0mm), size: (50mm, 36mm), corner_rad: 8mm }}
contour boss {{ circle center: (0mm, 0mm), dia: 10mm }}
contour big  {{ circle center: (0mm, 0mm), dia: 90mm }}
contour out  {{ rect center: (0mm, 0mm), size: (90mm, 70mm), corner_rad: 8mm }}
setup "Op1" (axis: +Z) {{
  {wh}
  datum {{ x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }}
  safety {{ retract_z: 35mm, clearance_z: 2mm, cut_direction: climb }}
  step "s1" {{
    {body}
  }}
}}
"#
    )
}

// =========================================================================
// Bug #5: Unitless mill speed silently treated as surface speed -> S212207
// =========================================================================
#[test]
fn bug05_unitless_speed_is_rejected() {
    let sb = repo_example("sensor_bracket_mill3.cnc");
    let src = replace_once(&sb, "speed:       8000 rpm", "speed:       8000");
    let res = compile(&src, None);
    assert!(!res.ok, "unitless speed: 8000 must be rejected");
    assert!(
        error_codes(&res).iter().any(|c| c == "CNC-U01"),
        "expected CNC-U01 unit error, got:\n{}",
        res.validation.format_human()
    );
}

// =========================================================================
// Bug #6: Zero / negative spindle speed and feed rate rejected
// =========================================================================
#[test]
fn bug06_zero_and_negative_speed_or_feed_rejected() {
    let mill_zero = minimal_mill3(
        r#"drill { tool: d68, at: [(20mm, 10mm)], z_top: 0mm, depth: 20mm, peck: 5mm, speed: 0 rpm, feed: 300 mm/min }"#,
        "",
        None,
    );
    let r_m0 = compile(&mill_zero, None);
    assert!(!r_m0.ok, "0 rpm mill drill must be rejected");
    assert!(error_codes(&r_m0).iter().any(|c| c == "CNC-U03"));

    let mill_neg = minimal_mill3(
        r#"pocket { tool: em12, boundary: pk, z_top: 0mm, z_bottom: -8mm, step_down: 4mm, step_over: 45%, entry: helix(dia: 8mm, ramp: 3deg), speed: 0 rpm - 6000 rpm, feed: 600 mm/min }"#,
        "",
        None,
    );
    let r_mn = compile(&mill_neg, None);
    assert!(!r_mn.ok, "negative rpm mill pocket must be rejected");
    assert!(error_codes(&r_mn).iter().any(|c| c == "CNC-U03"));

    let lathe_zero = minimal_lathe(
        r#"drill { tool: drill20, depth: 40mm, speed: 0 rpm, feed: 0.1 mm/rev }"#,
        "",
        "",
    );
    let r_l0 = compile(&lathe_zero, None);
    assert!(!r_l0.ok, "0 rpm lathe drill must be rejected");
    assert!(error_codes(&r_l0).iter().any(|c| c == "CNC-U03"));

    let zero_feed = minimal_mill3(
        r#"drill { tool: d68, at: [(20mm, 10mm)], z_top: 0mm, depth: 20mm, peck: 5mm, speed: 3000 rpm, feed: 0 mm/min }"#,
        "",
        None,
    );
    let r_zf = compile(&zero_feed, None);
    assert!(!r_zf.ok, "0 mm/min feed must be rejected");
    assert!(error_codes(&r_zf).iter().any(|c| c == "CNC-U03"));
}

// =========================================================================
// Bug #7: Negative leave_floor / leave_wall gouging part floor/walls
// =========================================================================
#[test]
fn bug07_negative_stock_allowance_rejected() {
    let sb = repo_example("sensor_bracket_mill3.cnc");
    let neg_floor = replace_once(&sb, "leave_floor: floor_alw", "leave_floor: -5mm");
    let r1 = compile(&neg_floor, None);
    assert!(!r1.ok, "negative leave_floor must be rejected");
    assert!(
        error_codes(&r1).iter().any(|c| c == "CNC-U04"),
        "expected CNC-U04, got:\n{}",
        r1.validation.format_human()
    );

    let neg_wall = minimal_mill3(
        r#"profile_outside { tool: em12, contour: out, z_top: 0mm, z_bottom: -10mm, step_down: 5mm, leave_wall: 0mm - 5mm, speed: 6000 rpm, feed: 600 mm/min }"#,
        "",
        None,
    );
    let r2 = compile(&neg_wall, None);
    assert!(!r2.ok, "negative leave_wall must be rejected");
    assert!(error_codes(&r2).iter().any(|c| c == "CNC-U04"));
}

// =========================================================================
// Bug #8: Unknown island / points name silently ignored
// =========================================================================
#[test]
fn bug08_unknown_island_and_points_names_rejected() {
    let typo_island = minimal_mill3(
        r#"pocket { tool: em12, boundary: pk, islands: [bos], z_top: 0mm, z_bottom: -8mm, step_down: 4mm, step_over: 45%, entry: helix(dia: 8mm, ramp: 3deg), speed: 6000 rpm, feed: 600 mm/min }"#,
        "",
        None,
    );
    let r1 = compile(&typo_island, None);
    assert!(!r1.ok, "unknown island contour [bos] must be rejected");
    assert!(
        error_codes(&r1).iter().any(|c| c == "CNC-U12"),
        "expected CNC-U12, got:\n{}",
        r1.validation.format_human()
    );

    let bad_pts = minimal_mill3(
        r#"drill { tool: d68, at: no_such_points, z_top: 0mm, depth: 20mm, peck: 5mm, speed: 3000 rpm, feed: 300 mm/min }"#,
        "",
        None,
    );
    let r2 = compile(&bad_pts, None);
    assert!(!r2.ok, "unknown points list must be rejected");
    assert!(
        error_codes(&r2).iter().any(|c| c == "CNC-U13"),
        "expected CNC-U13, got:\n{}",
        r2.validation.format_human()
    );
}

// =========================================================================
// Bug #9: face_mill cutting below vise jaw_top_z must be rejected
// =========================================================================
#[test]
fn bug09_face_mill_below_jaw_top_z_rejected() {
    let src = minimal_mill3(
        r#"face_mill { tool: face50, from_z: 0mm, to_z: -24mm, step_down: 1mm, step_over: 60%, speed: 6000 rpm, feed: 600 mm/min }"#,
        "",
        None,
    );
    let res = compile(&src, None);
    assert!(!res.ok, "face_mill cutting below jaw_top_z must be rejected");
    let codes = error_codes(&res);
    assert!(
        codes.iter().any(|c| c == "CNC-M06"),
        "expected CNC-M06 vise jaw collision, got:\n{}",
        res.validation.format_human()
    );
    assert!(
        codes.iter().any(|c| c == "CNC-SIM02"),
        "expected CNC-SIM02 simulator vise jaw collision, got:\n{}",
        res.validation.format_human()
    );
}

// =========================================================================
// Bug #10: Thread diameter & shoulder Z-extent mismatch on lathe
// =========================================================================
#[test]
fn bug10_lathe_thread_diameter_and_shoulder_mismatch_rejected() {
    let ds = repo_example("drive_shaft_lathe.cnc");

    let wrong_dia = replace_once(&ds, "\"M24x1.5\"", "\"M10x1.5\"");
    let r1 = compile(&wrong_dia, None);
    assert!(!r1.ok, "M10x1.5 thread on dia 24 shaft must be rejected");
    assert!(
        error_codes(&r1).iter().any(|c| c == "CNC-L05"),
        "expected CNC-L05, got:\n{}",
        r1.validation.format_human()
    );

    let across_shoulder = replace_once(&ds, "z_end:         -23mm", "z_end:         -50mm");
    let r2 = compile(&across_shoulder, None);
    assert!(!r2.ok, "M24x1.5 thread running across dia 34 shoulder must be rejected");
    assert!(
        error_codes(&r2).iter().any(|c| c == "CNC-L05"),
        "expected CNC-L05, got:\n{}",
        r2.validation.format_human()
    );
}

// =========================================================================
// Bug #11: Impossible lathe drill / OD-vs-bore geometry
// =========================================================================
#[test]
fn bug11_lathe_oversize_drill_and_od_through_bore_rejected() {
    let big_drill = minimal_lathe(
        r#"drill { tool: d60, depth: 30mm, speed: 900 rpm, feed: 0.1 mm/rev }"#,
        r#"tool d60 { type: twist_drill, dia: 60mm, max_depth: 60mm }"#,
        "",
    );
    let r1 = compile(&big_drill, None);
    assert!(!r1.ok, "60mm drill on 45mm bar must be rejected");
    assert!(error_codes(&r1).iter().any(|c| c == "CNC-L08"));

    let od_into_bore = minimal_lathe(
        r#"drill { tool: drill20, depth: 40mm, speed: 900 rpm, feed: 0.1 mm/rev }
           turn_rough { tool: od_rough, profile: p, doc: 2mm, speed: 900 rpm, feed: 0.1 mm/rev }"#,
        "",
        r#"profile p (side: od) {
             start dia 0mm, z 0mm
             line dia 10mm, z 0mm
             line dia 10mm, z -30mm
             line dia 45mm, z -30mm
           }"#,
    );
    let r2 = compile(&od_into_bore, None);
    assert!(!r2.ok, "turning OD 10mm around a 20mm bore must be rejected");
    assert!(error_codes(&r2).iter().any(|c| c == "CNC-L09"));
}

// =========================================================================
// Bug #12: Lathe tap missing pilot / wrong pitch & thread outside pitch_range
// =========================================================================
#[test]
fn bug12_lathe_tap_pilot_pitch_and_thread_pitch_range_rejected() {
    let bad_tap = minimal_lathe(
        r#"tap { tool: tap10, depth: 15mm, speed: 400 rpm, feed: 3.0 mm/rev }"#,
        "",
        "",
    );
    let r1 = compile(&bad_tap, None);
    assert!(!r1.ok, "M10x1.5 tap with no pilot and feed 3.0 mm/rev must be rejected");
    let rules1: Vec<&str> = r1.validation.diagnostics.iter().map(|d| d.rule.as_str()).collect();
    assert!(
        rules1.contains(&"lathe_tap_requires_pilot") && rules1.contains(&"tap_feed_pitch_mismatch"),
        "expected both pilot and pitch mismatch errors, got:\n{}",
        r1.validation.format_human()
    );

    let ds = repo_example("drive_shaft_lathe.cnc");
    let bad_pr = replace_once(&ds, "pitch_range: 1.0mm..3.0mm", "pitch_range: 2.0mm..3.0mm");
    let r2 = compile(&bad_pr, None);
    assert!(!r2.ok, "M24x1.5 thread outside 2.0..3.0mm pitch_range must be rejected");
    assert!(error_codes(&r2).iter().any(|c| c == "CNC-L05"));
}

// =========================================================================
// Bug #13 & #14: Tool & workholding limits without mm unit rejected
// =========================================================================
#[test]
fn bug13_and_14_unitless_tool_and_jaw_limits_rejected() {
    let ds = repo_example("drive_shaft_lathe.cnc");
    for (orig, bare) in [
        ("max_depth: 95mm", "max_depth: 10"),
        ("width: 3.0mm, max_depth: 10mm", "width: 3.0mm, max_depth: 0.5"),
        ("max_reach: 50mm", "max_reach: 10"),
        ("max_dia: 50mm", "max_dia: 20"),
    ] {
        let src = replace_once(&ds, orig, bare);
        let res = compile(&src, None);
        assert!(!res.ok, "lathe unitless limit '{bare}' must be rejected");
        assert!(
            error_codes(&res).iter().any(|c| c == "CNC-U01"),
            "expected CNC-U01 for '{bare}', got:\n{}",
            res.validation.format_human()
        );
    }

    for field in ["flute_len: 5", "reach: 8"] {
        let src = minimal_mill3(
            r#"pocket { tool: u, boundary: pk, z_top: 0mm, z_bottom: -20mm, step_down: 4mm, step_over: 45%, entry: helix(dia: 8mm, ramp: 3deg), speed: 6000 rpm, feed: 600 mm/min }"#,
            &format!("tool u {{ type: flat_end_mill, dia: 12mm, flutes: 3, {field}, center_cutting: true }}"),
            None,
        );
        let res = compile(&src, None);
        assert!(!res.ok, "mill unitless limit '{field}' must be rejected");
        assert!(error_codes(&res).iter().any(|c| c == "CNC-U01"));
    }

    let unitless_jaw = minimal_mill3(
        r#"profile_outside { tool: em12, contour: out, z_top: 0mm, z_bottom: -23mm, step_down: 5mm, speed: 6000 rpm, feed: 600 mm/min }"#,
        "",
        Some("workholding { type: vise\n grip_z: 5mm\n jaw_top_z: -20 }"),
    );
    let rj = compile(&unitless_jaw, None);
    assert!(!rj.ok, "unitless jaw_top_z: -20 must be rejected");
    assert!(error_codes(&rj).iter().any(|c| c == "CNC-U01"));
}

// =========================================================================
// Bug #15 & #16: Tool-type vs operation mismatch across lathe, mill3, mill5
// =========================================================================
#[test]
fn bug15_and_16_tool_type_mismatch_rejected_all_flavors() {
    let lathe_drill_turn = minimal_lathe(
        r#"drill { tool: od_rough, depth: 80mm, peck: 6mm, speed: 1100 rpm, feed: 0.16 mm/rev }"#,
        "",
        "",
    );
    let r1 = compile(&lathe_drill_turn, None);
    assert!(!r1.ok, "lathe drill with od_turn tool must be rejected");
    assert!(error_codes(&r1).iter().any(|c| c == "CNC-L10"));

    let ds = repo_example("drive_shaft_lathe.cnc");
    let thread_with_drill = replace_once(&ds, "tool:          od_thread", "tool:          drill_14");
    let r2 = compile(&thread_with_drill, None);
    assert!(!r2.ok, "lathe thread with twist_drill must be rejected");
    assert!(error_codes(&r2).iter().any(|c| c == "CNC-L10"));

    let mill_tap_em = minimal_mill3(
        r#"drill { tool: d68, at: [(20mm, 10mm)], z_top: 0mm, depth: 20mm, peck: 5mm, speed: 3000 rpm, feed: 300 mm/min }
           tap   { tool: em6, at: [(20mm, 10mm)], z_top: 0mm, depth: 12mm, speed: 700 rpm }"#,
        "",
        None,
    );
    let r3 = compile(&mill_tap_em, None);
    assert!(!r3.ok, "mill3 tap with flat_end_mill must be rejected");
    assert!(error_codes(&r3).iter().any(|c| c == "CNC-M08"));

    let mill_pocket_tap = minimal_mill3(
        r#"pocket { tool: tapm8, boundary: pk, z_top: 0mm, z_bottom: -8mm, step_down: 4mm, step_over: 45%, speed: 6000 rpm, feed: 600 mm/min }"#,
        "",
        None,
    );
    let r4 = compile(&mill_pocket_tap, None);
    assert!(!r4.ok, "mill3 pocket with rigid_tap must be rejected");
    assert!(error_codes(&r4).iter().any(|c| c == "CNC-M08"));

    let man = repo_example("manifold_5sided_mill5.cnc");
    let mill5_tap_em = replace_once(&man, "tool: tap_m8,", "tool: em8,");
    let r5 = compile(&mill5_tap_em, None);
    assert!(!r5.ok, "mill5 tap with flat_end_mill must be rejected");
    assert!(error_codes(&r5).iter().any(|c| c == "CNC-M08"));
}

// =========================================================================
// Bug #19: Omitted required parameters rejected instead of hardcoded defaults
// =========================================================================
#[test]
fn bug19_missing_required_parameters_rejected() {
    let ds = repo_example("drive_shaft_lathe.cnc");

    let no_spec = replace_once(&ds, "spec:          \"M24x1.5\"\n", "");
    assert!(!compile(&no_spec, None).ok, "thread without spec must be rejected");

    let bad_spec = replace_once(&ds, "\"M24x1.5\"", "\"banana\"");
    assert!(!compile(&bad_spec, None).ok, "thread with invalid spec must be rejected");

    let no_zend = replace_once(&ds, "z_end:         -23mm\n", "");
    assert!(!compile(&no_zend, None).ok, "thread without z_end must be rejected");

    let no_atz = replace_once(&ds, "at_z:            -part_len\n", "");
    assert!(!compile(&no_atz, None).ok, "part_off without at_z must be rejected");

    let lathe_no_depth = minimal_lathe(
        r#"drill { tool: drill20, speed: 900 rpm, feed: 0.1 mm/rev }"#,
        "",
        "",
    );
    assert!(!compile(&lathe_no_depth, None).ok, "lathe drill without depth must be rejected");

    let mill_no_depth = minimal_mill3(
        r#"drill { tool: d68, at: [(0mm, 0mm)], z_top: 0mm, speed: 6000 rpm, feed: 600 mm/min }"#,
        "",
        None,
    );
    assert!(!compile(&mill_no_depth, None).ok, "mill drill without depth must be rejected");

    let tap_no_spec = minimal_mill3(
        r#"drill { tool: d68, at: [(20mm, 10mm)], z_top: 0mm, depth: 20mm, peck: 5mm, speed: 3000 rpm, feed: 300 mm/min }
           tap   { tool: tapm8, at: [(20mm, 10mm)], z_top: 0mm, depth: 12mm, speed: 700 rpm }"#,
        "",
        None,
    )
    .replace("spec: \"M8x1.25\", ", "");
    assert!(!compile(&tap_no_spec, None).ok, "tap tool without spec must be rejected");
}

// =========================================================================
// Bug #20: Operations silently producing no cutting moves rejected
// =========================================================================
#[test]
fn bug20_empty_cutting_operations_rejected() {
    let huge_island = minimal_mill3(
        r#"pocket { tool: em12, boundary: pk, islands: [big], z_top: 0mm, z_bottom: -8mm, step_down: 4mm, step_over: 45%, entry: helix(dia: 8mm, ramp: 3deg), speed: 6000 rpm, feed: 600 mm/min }"#,
        "",
        None,
    );
    let r1 = compile(&huge_island, None);
    assert!(!r1.ok, "island larger than pocket must be rejected");
    assert!(error_codes(&r1).iter().any(|c| c == "CNC-M10"));

    let oversize_slot = minimal_mill3(
        r#"slot { tool: em50, path: pk, z_top: 0mm, z_bottom: -2mm, step_down: 1mm, entry: plunge, speed: 6000 rpm, feed: 600 mm/min }"#,
        r#"tool em50 { type: flat_end_mill, dia: 50mm, flutes: 3, flute_len: 26mm, reach: 42mm, center_cutting: true }"#,
        None,
    );
    let r2 = compile(&oversize_slot, None);
    assert!(!r2.ok, "50mm cutter in 36mm slot must be rejected");
    assert!(error_codes(&r2).iter().any(|c| c == "CNC-M10"));

    let inverted_z = minimal_mill3(
        r#"profile_outside { tool: em12, contour: out, z_top: 0mm, z_bottom: 5mm, step_down: 5mm, speed: 6000 rpm, feed: 600 mm/min }"#,
        "",
        None,
    );
    let r3 = compile(&inverted_z, None);
    assert!(!r3.ok, "z_bottom above z_top must be rejected");
    assert!(error_codes(&r3).iter().any(|c| c == "CNC-M10"));
}

// =========================================================================
// Bug #21: Negative clamp size must NOT panic/crash and must be rejected
// =========================================================================
#[test]
fn bug21_negative_clamp_size_does_not_panic_and_is_rejected() {
    let cs = repo_example("clamp_swap_plate_mill3.cnc");
    let bad = replace_once(
        &cs,
        "size: (30mm, 40mm), z_top: 18mm),",
        "size: (-30mm, 40mm), z_top: 18mm),",
    );
    let res = compile(&bad, None);
    assert!(!res.ok, "negative clamp size must return clean diagnostic error, not crash");
    assert!(
        error_codes(&res).iter().any(|c| c == "CNC-M06" || c == "CNC-U03"),
        "expected CNC-M06/CNC-U03, got:\n{}",
        res.validation.format_human()
    );
}

// =========================================================================
// Bug #22: Unknown keys, duplicate tools, unknown tool type / chuck rejected
// =========================================================================
#[test]
fn bug22_typos_duplicate_tools_and_unknown_enums_rejected() {
    let base = minimal_lathe(
        r#"drill { tool: drill20, depth: 40mm, speed: 900 rpm, feed: 0.1 mm/rev }"#,
        "",
        "",
    );

    let typo = replace_once(&base, "depth: 40mm", "depth: 40mm\n dpeth: 200mm");
    let r1 = compile(&typo, None);
    assert!(!r1.ok, "unknown parameter dpeth must be rejected");
    assert!(error_codes(&r1).iter().any(|c| c == "CNC-U00"));

    let dup_tool = replace_once(
        &base,
        "tool tap10",
        "tool drill20 { type: twist_drill, dia: 20mm, max_depth: 200mm }\n  tool tap10",
    );
    let r2 = compile(&dup_tool, None);
    assert!(!r2.ok, "duplicate tool declaration drill20 must be rejected");
    assert!(error_codes(&r2).iter().any(|c| c == "CNC-SYN"));

    let bad_type = replace_once(&base, "type: twist_drill", "type: banana");
    let r3 = compile(&bad_type, None);
    assert!(!r3.ok, "unknown tool type banana must be rejected");
    assert!(error_codes(&r3).iter().any(|c| c == "CNC-U10"));

    let bad_chuck = replace_once(&base, "chuck: hard_3jaw", "chuck: banana");
    let r4 = compile(&bad_chuck, None);
    assert!(!r4.ok, "unknown chuck banana must be rejected");
    assert!(error_codes(&r4).iter().any(|c| c == "CNC-U00"));
}

// =========================================================================
// Cross-track Issue #18 checks: Bugs #1, #2, #3, #4, #17, #18
// =========================================================================
#[test]
fn bug01_02_03_04_17_18_compiler_and_post_safety() {
    // Bug #1: 5-axis rigid tap uses programmed RPM (not hardcoded M29 S600)
    let man = repo_example("manifold_5sided_mill5.cnc");
    let r_man = compile(&man, Some("fanuc_5axis"));
    assert!(r_man.ok, "manifold failed: {}", r_man.validation.format_human());
    let nc_man = gcode_text(&r_man);
    assert!(!nc_man.contains("M29 S600"), "Bug #1 regression: hardcoded M29 S600 still emitted");
    assert!(nc_man.contains("M29 S700"), "Expected M29 S700 in manifold Fanuc 5-axis NC");

    // Bug #2: Lathe mm/min feed never emitted raw under G99/G95
    let ds = repo_example("drive_shaft_lathe.cnc");
    let ds_mm_min = replace_once(&ds, "feed:      0.28 mm/rev", "feed:      80 mm/min");
    let r_f80 = compile(&ds_mm_min, Some("fanuc_lathe"));
    if r_f80.ok {
        let nc = gcode_text(&r_f80);
        let lines: Vec<&str> = nc.lines().collect();
        if let Some(idx) = lines.iter().position(|l| l.contains("F80.")) {
            let prefix = lines[..=idx].join("\n");
            let last_mode = prefix
                .split_whitespace()
                .filter(|w| matches!(*w, "G98" | "G99" | "G94" | "G95"))
                .last();
            assert!(
                matches!(last_mode, Some("G98") | Some("G94")),
                "Bug #2 regression: F80. emitted under feed-per-rev mode {last_mode:?}"
            );
        }
    }

    // Bug #3: level_rough & surface_finish emit multi-pass toolpaths (not one single diagonal)
    for kind in ["level_rough", "surface_finish"] {
        let extra = if kind == "level_rough" { "step_down: 2mm, step_over: 45%," } else { "step_over: 45%," };
        let src = minimal_mill3(
            &format!("{kind} {{ tool: em12, boundary: pk, z_top: 0mm, z_bottom: -8mm, {extra} speed: 6000 rpm, feed: 600 mm/min }}"),
            "",
            None,
        );
        let r = compile(&src, Some("fanuc_mill"));
        if r.ok {
            let nc = gcode_text(&r);
            let g01_count = nc.lines().filter(|l| l.trim_start().starts_with("G01 ")).count();
            assert!(
                g01_count > 1,
                "Bug #3 regression: {kind} emitted only {g01_count} G01 move(s)"
            );
        }
    }

    // Bug #4: mill3 tap with speed in m/min never emits raw M29 S10
    let tap_m_min = minimal_mill3(
        r#"drill { tool: d68, at: [(20mm, 10mm)], z_top: 0mm, depth: 20mm, peck: 5mm, speed: 3000 rpm, feed: 300 mm/min }
           tap   { tool: tapm8, at: [(20mm, 10mm)], z_top: 0mm, depth: 12mm, speed: 10 m/min }"#,
        "",
        None,
    );
    let r_tap = compile(&tap_m_min, Some("fanuc_mill"));
    if r_tap.ok {
        let nc = gcode_text(&r_tap);
        assert!(!nc.contains("M29 S10\n") && !nc.contains("M29 S10 "), "Bug #4 regression: raw M29 S10 emitted");
    }

    // Bug #17: lathe corner_break emits real cutting motion
    let cb = minimal_lathe(
        r#"corner_break { tool: od_rough, side: od, at_dia: dia 45mm, at_z: 0mm, kind: chamfer, size: 1mm, speed: 900 rpm, feed: 0.1 mm/rev }"#,
        "",
        "",
    );
    let r_cb = compile(&cb, Some("fanuc_lathe"));
    assert!(r_cb.ok, "corner_break failed: {}", r_cb.validation.format_human());
    let has_cut = r_cb
        .motion_plan
        .as_ref()
        .map(|mp| {
            mp.setups[0]
                .moves
                .iter()
                .any(|m| m.op_kind == "corner_break" && matches!(m.kind.as_str(), "linear" | "arc_cw" | "arc_ccw"))
        })
        .unwrap_or(false);
    assert!(has_cut, "Bug #17 regression: corner_break emitted zero cutting moves");

    // Bug #18: edge_chamfer, back_chamfer, infeed: radial, side: face affect G-code
    let r_base = compile(&ds, Some("fanuc_lathe"));
    assert!(r_base.ok, "drive_shaft baseline failed: {}", r_base.validation.format_human());
    let nc_base = gcode_text(&r_base);
    for (label, from, to) in [
        ("edge_chamfer", "edge_chamfer:  0.3mm", "edge_chamfer:  3mm"),
        ("back_chamfer", "back_chamfer:    0.5mm", "back_chamfer:    4mm"),
        ("infeed radial", "infeed:        flank_29deg", "infeed:        radial"),
        ("groove side face", "side:          od\n    z_start:       at_z", "side:          face\n    z_start:       at_z"),
    ] {
        let edited = replace_once(&ds, from, to);
        let r_ed = compile(&edited, Some("fanuc_lathe"));
        let unchanged = r_ed.ok && gcode_text(&r_ed) == nc_base;
        assert!(!unchanged, "Bug #18 regression: changing {label} produced identical G-code");
    }
}

// =========================================================================
// Zero false positives across all 15 canonical built-in examples
// =========================================================================
#[test]
fn all_15_builtin_examples_pass_strict_validation() {
    let dir = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("examples");
    let mut count = 0usize;
    for entry in std::fs::read_dir(&dir).expect("read examples dir") {
        let path = entry.expect("dir entry").path();
        if path.extension().and_then(|s| s.to_str()) != Some("cnc") {
            continue;
        }
        let src = std::fs::read_to_string(&path).expect("read example");
        let (report, _) = validate_source(&src);
        assert!(
            report.ok(),
            "Built-in example {} failed strict validation:\n{}",
            path.display(),
            report.format_human()
        );
        count += 1;
    }
    assert_eq!(count, 19, "expected 19 built-in examples");
}

// =========================================================================
// Issue #33: Setup 1 operations starting below Z0 must never rapid into uncut stock
// =========================================================================
#[test]
fn issue33_setup1_subzero_z_top_never_rapids_into_uncut_stock() {
    use clearnc::certify::{certify_program, resolve_certifier_bin, CertifyExecOptions, CertifyRequest};

    let mk = |body: &str| {
        minimal_mill3(body, "", None)
            .replace("retract_z: 35mm, clearance_z: 2mm", "retract_z: 30mm, clearance_z: 3mm")
    };
    let cases: Vec<(&str, String)> = vec![
        (
            "issue33_helical_pocket_z_top_neg_0_5",
            mk(r#"
                pocket {
                  tool: em6, boundary: pk,
                  z_top: -0.5mm, z_bottom: -6mm,
                  step_down: 2mm, step_over: 50%,
                  entry: helix (dia: 8mm, ramp_angle: 2 deg),
                  speed: 8000 rpm, feed: 600 mm/min, plunge_feed: 157.5 mm/min
                }
            "#),
        ),
        (
            "issue33_adaptive_pocket_z_top_neg_5",
            mk(r#"
                pocket {
                  tool: em12, boundary: pk,
                  strategy: adaptive,
                  z_top: -5mm, z_bottom: -12mm,
                  step_down: 7mm, step_over: 15%,
                  entry: helix (dia: 16mm, ramp_angle: 2 deg),
                  speed: 8000 rpm, feed: 900 mm/min, plunge_feed: 200 mm/min
                }
            "#),
        ),
        (
            "issue33_slot_and_profile_subzero_z_top",
            mk(r#"
                slot {
                  tool: em6, path: pk,
                  z_top: -0.5mm, z_bottom: -4mm,
                  step_down: 1.5mm,
                  speed: 8000 rpm, feed: 500 mm/min
                }
                profile_outside {
                  tool: em6, contour: out,
                  z_top: -5mm, z_bottom: -10mm,
                  step_down: 2.5mm,
                  speed: 8000 rpm, feed: 600 mm/min
                }
            "#),
        ),
    ];

    let has_lean = resolve_certifier_bin(None).is_some();

    for (label, src) in &cases {
        let res = compile(src, Some("mitsubishi_m80"));
        assert!(
            res.ok,
            "{label}: compile failed:\n{}",
            res.validation.format_human()
        );

        let nc = gcode_text(&res);
        if *label == "issue33_helical_pocket_z_top_neg_0_5" {
            // Must never emit a rapid to Z0. before helical entry; must stop at Z0.5
            assert!(
                !nc.lines().any(|l| l.trim() == "Z0." || l.trim() == "G00 Z0."),
                "{label}: emitted unsafe rapid Z0. into uncut stock!\n{nc}"
            );
            assert!(
                nc.contains("Z0.5") && nc.contains("G03"),
                "{label}: expected safe rapid to Z0.5 followed by G03 helical ramp!\n{nc}"
            );
        }

        let req = CertifyRequest {
            source: src.clone(),
            controller: Some("mitsubishi_m80".into()),
            tooling_map: None,
            tool_offsets: None,
            program_number: None,
            optimize_tool_changes: None,
            resolution: None,
            mill3_post: None,
            lathe_post: None,
            has_probe: None,
            pickup_mode: None,
            gcode_override: None,
        };
        let wasm_cert = certify_program(
            &req,
            &CertifyExecOptions {
                force_wasm_engine: true,
                ..Default::default()
            },
        );
        assert!(
            wasm_cert.ok,
            "{label}: WASM Safety Gate rejected program: {:?}",
            wasm_cert.failures
        );

        if has_lean {
            let lean_cert = certify_program(&req, &CertifyExecOptions::default());
            assert!(
                lean_cert.ok,
                "{label}: Lean 4 kernel rejected program: {:?}",
                lean_cert.failures
            );
        }
    }
}

// =========================================================================
// Issue #34: Lathe stepped / sub-Z0 OD & ID threading and flank-infeed Z-shifts
// must never rapid-plunge into uncut stock (Syntec 22TA, Fanuc, Haas, G92/G76)
// =========================================================================
#[test]
fn issue34_lathe_stepped_thread_and_flank_z_shift_never_rapid_plunge_into_stock() {
    use clearnc::certify::{certify_program, resolve_certifier_bin, CertifyExecOptions, CertifyRequest};

    // Exact Issue #34 geometry: 42mm A/F hex bar (envelope OD = 48.497mm),
    // front spigot Ø20mm, M24x2 OD thread starting at z_start = -10.5mm (run_in = 4.0mm -> lead_z = -6.5mm),
    // flank_29deg infeed (producing Z-6.67, Z-6.74, ... shifts), safe_index = (150, 50), jaw_face_z = -110mm.
    let issue34_hex_thread = |cycle_line: &str, infeed: &str, z_start: &str| {
        format!(
            r#"clearnc v1
program "Manual_Valve_Issue34" {{
  flavor:   lathe
  units:    metric
  material: "304 Stainless"
}}
stock {{
  form:      hex_bar
  across_flats: 42mm
  stick_out: 120mm
}}
tools {{
  tool od_rough  {{ type: od_turn,   insert: "CNMG120408", hand: right, nose_rad: 0.8mm, approach: 95deg }}
  tool od_finish {{ type: od_turn,   insert: "VNMG160404", hand: right, nose_rad: 0.4mm, approach: 93deg }}
  tool od_groove {{ type: od_groove, width: 3.0mm, max_depth: 12mm }}
  tool od_thread {{ type: od_thread, form: "ISO_60", pitch_range: 1.0mm..3.0mm, tip_offset: 3.0mm }}
}}
profile valve_od (side: od) {{
  start dia 0mm,    z 0mm
  line  dia 20mm,   z 0mm    chamfer 1.0mm
  line  dia 20mm,   z -10.5mm
  line  dia 24mm,   z -10.5mm
  line  dia 24mm,   z -38.0mm
  line  dia 40mm,   z -38.0mm
  line  dia 40mm,   z -80.0mm
}}
setup "Op 1" {{
  workholding {{
    chuck:      hard_3jaw
    grip_len:   25mm
    jaw_face_z: -110mm
  }}
  datum {{ z_zero: finished_front_face }}
  safety {{
    safe_index:    (dia 150mm, z 50mm)
    clearance_rad: 2mm
    clearance_z:   2mm
    max_spindle:   4000 rpm
  }}
  step "Turn stepped OD" {{
    turn_rough  {{ tool: od_rough,  profile: valve_od, doc: 2.0mm, leave_dia: 0.4mm, leave_z: 0.1mm, speed: 150 m/min, feed: 0.25 mm/rev, coolant: flood }}
    turn_finish {{ tool: od_finish, profile: valve_od, speed: 180 m/min, feed: 0.10 mm/rev, coolant: flood }}
  }}
  step "Thread relief groove" {{
    groove {{ tool: od_groove, side: od, z_start: -34.0mm, width: 4.0mm, to_dia: dia 21.0mm, peck: 1.0mm, speed: 90 m/min, feed: 0.06 mm/rev, coolant: flood }}
  }}
  step "Stepped OD Thread M24x2" {{
    thread {{
      tool:          od_thread
      side:          od
      spec:          "M24x2"
      {cycle_line}
      z_start:       {z_start}
      z_end:         -34.0mm
      run_in:        4.0mm
      infeed:        {infeed}
      first_pass:    0.30mm
      min_pass:      0.06mm
      spring_passes: 2
      speed:         700 rpm
      coolant:       flood
    }}
  }}
}}
"#
        )
    };

    // Case: stepped OD with mid-shaft turn_finish (starting at Z=-12mm < 0),
    // wide & narrow OD grooves at Z < 0, mid-shaft OD corner_break at Z=-12mm, and stepped OD thread!
    let behind_flange_src = r#"clearnc v1
program "Behind_Step_All_OD_Ops" {
  flavor:   lathe
  units:    metric
  material: "EN8" (180 HB)
}
stock {
  form:      round_bar
  dia:       48.5mm
  stick_out: 115mm
}
tools {
  tool od_rough  { type: od_turn,   insert: "CNMG120408", hand: right, nose_rad: 0.8mm, approach: 95deg }
  tool od_finish { type: od_turn,   insert: "VNMG160404", hand: right, nose_rad: 0.4mm, approach: 93deg }
  tool od_groove { type: od_groove, width: 3.0mm, max_depth: 14mm }
  tool od_thread { type: od_thread, form: "ISO_60", pitch_range: 1.0mm..3.0mm, tip_offset: 3.0mm }
}
profile full_stepped (side: od) {
  start dia 0mm,  z 0mm
  line  dia 20mm, z 0mm
  line  dia 20mm, z -12.0mm
  line  dia 24mm, z -12.0mm
  line  dia 24mm, z -40.0mm
  line  dia 46mm, z -40.0mm
  line  dia 46mm, z -75.0mm
}
setup "Op 1" {
  workholding {
    chuck:      hard_3jaw
    grip_len:   25mm
    jaw_face_z: -100mm
  }
  datum { z_zero: finished_front_face }
  safety {
    safe_index:    (dia 150mm, z 50mm)
    clearance_rad: 2mm
    clearance_z:   2mm
    max_spindle:   3000 rpm
  }
  step "Rough & finish stepped OD, corner_break & grooves" {
    turn_rough   { tool: od_rough,  profile: full_stepped, doc: 2.0mm, leave_dia: 0.4mm, leave_z: 0.1mm, speed: 160 m/min, feed: 0.22 mm/rev, coolant: flood }
    turn_finish  { tool: od_finish, profile: full_stepped, speed: 200 m/min, feed: 0.10 mm/rev, coolant: flood }
    corner_break { tool: od_finish, side: od, at_dia: dia 24mm, at_z: -12.0mm, kind: chamfer, size: 1.0mm, speed: 180 m/min, feed: 0.08 mm/rev, coolant: flood }
    groove       { tool: od_groove, side: od, z_start: -34.0mm, width: 6.0mm, to_dia: dia 21.0mm, peck: 1.0mm, speed: 100 m/min, feed: 0.07 mm/rev, coolant: flood }
    groove       { tool: od_groove, side: od, z_start: -52.0mm, width: 3.5mm, to_dia: dia 40.0mm, peck: 1.0mm, speed: 100 m/min, feed: 0.07 mm/rev, coolant: flood }
  }
  step "Thread behind step" {
    thread {
      tool:          od_thread
      side:          od
      spec:          "M24x2"
      z_start:       -18.0mm
      z_end:         -34.0mm
      run_in:        4.0mm
      infeed:        flank_29deg
      first_pass:    0.30mm
      min_pass:      0.06mm
      spring_passes: 2
      speed:         700 rpm
      coolant:       flood
    }
  }
}
"#;

    // Case: thread whose lead_z is barely positive (+0.2mm) so flank_29deg shifts zp across Z=0 into negative Z!
    let zero_crossing_flank = issue34_hex_thread("cycle: g92", "flank_29deg", "-3.8mm")
        .replace("line  dia 20mm,   z -10.5mm\n  line  dia 24mm,   z -10.5mm", "line  dia 24mm,   z 0mm");

    // Case: deep stepped ID thread starting behind front face (lead_z = -12mm < 0) with flank_29deg
    let deep_id_thread_src = r#"clearnc v1
program "Deep_Stepped_ID_Thread" {
  flavor:   lathe
  units:    metric
  material: "EN8" (180 HB)
}
stock {
  form:      round_bar
  dia:       48.5mm
  stick_out: 95mm
}
tools {
  tool drill20   { type: twist_drill, dia: 20mm, max_depth: 70mm }
  tool bore_bar  { type: id_bore,     min_bore: 16mm, max_reach: 60mm, nose_rad: 0.4mm }
  tool id_groove { type: id_groove,   width: 3.0mm, max_depth: 6mm, min_bore: 18mm, max_reach: 60mm }
  tool id_thread { type: id_thread,   form: "ISO_60", pitch_range: 1.0mm..3.0mm, min_bore: 18mm, max_reach: 60mm, tip_offset: 3.0mm }
}
profile bore_prof (side: id) {
  start dia 21.85mm, z 0mm
  line  dia 21.85mm, z -46mm
}
setup "Op 1" {
  workholding {
    chuck:      hard_3jaw
    grip_len:   25mm
    jaw_face_z: -80mm
  }
  datum { z_zero: finished_front_face }
  safety {
    safe_index:    (dia 150mm, z 50mm)
    clearance_rad: 2mm
    clearance_z:   2mm
    max_spindle:   3000 rpm
  }
  step "Drill, bore & relief groove" {
    drill       { tool: drill20,  depth: 50mm, peck: 6mm, speed: 900 rpm, feed: 0.14 mm/rev, coolant: flood }
    bore_rough  { tool: bore_bar, profile: bore_prof, doc: 0.8mm, leave_dia: 0.2mm, speed: 120 m/min, feed: 0.14 mm/rev, coolant: flood }
    bore_finish { tool: bore_bar, profile: bore_prof, speed: 150 m/min, feed: 0.08 mm/rev, coolant: flood }
    groove      { tool: id_groove, side: id, z_start: -36mm, width: 4.0mm, to_dia: dia 24.6mm, peck: 0.8mm, speed: 80 m/min, feed: 0.06 mm/rev, coolant: flood }
  }
  step "Deep ID Thread M24x2" {
    thread {
      tool:          id_thread
      side:          id
      spec:          "M24x2"
      class:         "6H"
      z_start:       -16.0mm
      z_end:         -36.0mm
      run_in:        4.0mm
      infeed:        flank_29deg
      first_pass:    0.25mm
      min_pass:      0.06mm
      spring_passes: 2
      speed:         650 rpm
      coolant:       flood
    }
  }
}
"#;

    let cases: Vec<(&str, &str, String)> = vec![
        ("issue34_syntec_g92_flank", "syntec_22ta", issue34_hex_thread("cycle: g92", "flank_29deg", "-10.5mm")),
        ("issue34_syntec_g92_alt", "syntec_22ta", issue34_hex_thread("cycle: g92", "alternating", "-10.5mm")),
        ("issue34_fanuc_g92_flank", "fanuc_lathe", issue34_hex_thread("cycle: g92", "flank_29deg", "-10.5mm")),
        ("issue34_fanuc_g76_two_line", "fanuc_lathe", issue34_hex_thread("cycle: g76", "flank_29deg", "-10.5mm")),
        ("issue34_fanuc_g76_one_line", "fanuc_lathe", issue34_hex_thread("cycle: g76_one_line", "flank_29deg", "-10.5mm")),
        ("issue34_haas_g92_flank", "haas_st20", issue34_hex_thread("cycle: g92", "flank_29deg", "-10.5mm")),
        ("issue34_zero_crossing_flank", "syntec_22ta", zero_crossing_flank),
        ("issue34_behind_flange_stepped", "syntec_22ta", behind_flange_src.to_string()),
        ("issue34_deep_id_thread", "syntec_22ta", deep_id_thread_src.to_string()),
    ];

    let has_lean = resolve_certifier_bin(None).is_some();

    for (label, ctrl, src) in &cases {
        let res = compile(src, Some(ctrl));
        assert!(
            res.ok,
            "{label} ({ctrl}): compile failed:\n{}",
            res.validation.format_human()
        );
        let sim = res.simulation.as_ref().expect("simulation missing");
        assert!(
            sim.ok && sim.collision_count == 0,
            "{label} ({ctrl}): 3D lathe simulator reported collisions: {:?}",
            sim.collisions
        );
        let gcv = res.gcode_verification.as_ref().expect("gcode_verification missing");
        assert!(
            gcv.ok && gcv.sim_collisions_total == 0 && gcv.part_gouges_total == 0,
            "{label} ({ctrl}): gcode_verify failed: {:?}",
            gcv.issues
        );

        let nc = gcode_text(&res);
        if *label == "issue34_syntec_g92_flank" {
            // Must never emit diagonal rapid `G00 X28. Z-6.5` or sub-Z0 rapid Z-shift `G00 Z-6.67`!
            assert!(
                !nc.lines().any(|l| l.trim() == "G00 X28. Z-6.5"),
                "{label}: emitted unsafe diagonal rapid G00 X28. Z-6.5!\n{nc}"
            );
            assert!(
                !nc.lines().any(|l| l.trim().starts_with("G00 Z-6.6")),
                "{label}: emitted unsafe rapid flank Z-shift G00 Z-6.67!\n{nc}"
            );
            assert!(
                nc.lines().any(|l| l.trim().starts_with("G01 Z-6.67 F")),
                "{label}: expected controlled linear feed G01 Z-6.67 F... for sub-Z0 flank shift!\n{nc}"
            );
        }

        let req = CertifyRequest {
            source: src.clone(),
            controller: Some((*ctrl).into()),
            tooling_map: None,
            tool_offsets: None,
            program_number: None,
            optimize_tool_changes: None,
            resolution: None,
            mill3_post: None,
            lathe_post: None,
            has_probe: None,
            pickup_mode: None,
            gcode_override: None,
        };
        let wasm_cert = certify_program(
            &req,
            &CertifyExecOptions {
                force_wasm_engine: true,
                ..Default::default()
            },
        );
        assert!(
            wasm_cert.ok,
            "{label} ({ctrl}): WASM Safety Gate rejected program: {:?}",
            wasm_cert.failures
        );

        if has_lean {
            let lean_cert = certify_program(&req, &CertifyExecOptions::default());
            assert!(
                lean_cert.ok,
                "{label} ({ctrl}): Lean 4 kernel rejected program: {:?}",
                lean_cert.failures
            );
            assert_eq!(
                lean_cert.engine, "lean4_kernel",
                "{label} ({ctrl}): expected live lean4_kernel engine"
            );
        }
    }

    // Also verify Siemens (G33) and Okuma (G71) compile, simulate, and pass gcode_verify cleanly
    // on the exact Issue #34 stepped thread with flank_29deg infeed.
    let hex_flank = issue34_hex_thread("cycle: g92", "flank_29deg", "-10.5mm");
    for ctrl in ["siemens_828d_lathe", "okuma_lb3000_ex2"] {
        let res = compile(&hex_flank, Some(ctrl));
        assert!(res.ok, "issue34 ({ctrl}): compile failed:\n{}", res.validation.format_human());
        let sim = res.simulation.as_ref().expect("simulation missing");
        assert!(sim.ok && sim.collision_count == 0, "issue34 ({ctrl}) sim collisions: {:?}", sim.collisions);
        let gcv = res.gcode_verification.as_ref().expect("gcode_verification missing");
        assert!(
            gcv.ok && gcv.sim_collisions_total == 0 && gcv.part_gouges_total == 0,
            "issue34 ({ctrl}) gcode_verify failed: {:?}",
            gcv.issues
        );
        if ctrl == "siemens_828d_lathe" {
            let nc = gcode_text(&res);
            assert!(
                nc.lines().any(|l| l.trim().starts_with("G01 Z-6.67 F")),
                "issue34 (siemens): expected G01 Z-6.67 F... for sub-Z0 flank shift!\n{nc}"
            );
        }
    }
}
