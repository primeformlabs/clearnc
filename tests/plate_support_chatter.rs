//! Regression tests for ClearNC v0.25.8:
//! - Setup-level & per-stage under-supports (`risers` / `parallels` / `supports`)
//! - Clamping-Over-Unsupported-Air Safety Gate (`CNC-M23` / `clamp_over_unsupported_air`)
//! - Cantilever Plate Overhang Deflection & Chatter Physics (`CNC-M24` / `workpiece_overhang_chatter` & `workpiece_overhang_advisory`)
//! - Datum-shifted 3D `under_supports` simulation JSON export + stage-aware `CNC-SIM02` collision checks

use clearnc::{compile_program_full, validate_source, Severity};

fn build_mocha01_op2_face(risers_setup_line: &str, stage_2a_extra: &str, extra_step: &str) -> String {
    format!(
        r#"
clearnc v1
program "MOCHA01_Op2_Face" {{
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
  author:   engineer
}}
stock {{
  form: block
  size: (650mm, 145mm, 22.5mm)
}}
tools {{
  tool face_63 {{ pocket: 1, type: face_mill, dia: 63mm, flutes: 5, reach: 45mm, holder_dia: 63mm, max_step_over: 65%, material: indexable_carbide }}
  tool em_12   {{ pocket: 2, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 26mm, reach: 34mm, shank_dia: 12mm, holder_dia: 40mm, center_cutting: true, material: coated_carbide }}
}}
contour outer_trim {{
  rect center: (0mm, 0mm), size: (625mm, 130mm), corner_rad: 10mm
}}
setup "Op 2 - Face Underside" (axis: +Z) {{
  workholding {{
    type:            strap_clamps
    clamp_clearance: 3.0mm
    blend_overlap:   4.0mm
    {risers_setup_line}
    stages: [
      stage(
        name: "2A",
        {stage_2a_extra}
        keep_out: [
          clamp(name: "clamp_left_2a",  edge: "+y", at: -155mm, width: 70mm, bite: 22mm, overhang: 40mm, z_top: 18mm, mirror: [y]),
          clamp(name: "clamp_right_2a", edge: "+y", at:  150mm, width: 70mm, bite: 22mm, overhang: 40mm, z_top: 18mm, mirror: [y])
        ]
      ),
      stage(
        name: "2B",
        keep_out: [
          clamp(name: "clamp_mid_2b", edge: "+y", at: 2mm, width: 70mm, bite: 22mm, overhang: 40mm, z_top: 18mm, mirror: [y])
        ]
      )
    ]
  }}
  datum {{
    work_offset:    "G55"
    corner:         front_left
    z_zero:         finished_top_face
    part_thickness: 20mm
  }}
  safety {{
    retract_z:     35mm
    clearance_z:   5mm
    cut_direction: climb
  }}
  step "Face Op 2 top (+2.5mm to Z0)" {{
    face_mill {{ tool: face_63, from_z: 2.5mm, to_z: 0.40mm, step_down: 1.2mm, step_over: 55%, speed: 480 rpm, feed: 240 mm/min, coolant: flood }}
    face_mill {{ tool: face_63, from_z: 0.40mm, to_z: 0.0mm, step_down: 0.40mm, step_over: 55%, speed: 420 rpm, feed: 150 mm/min, coolant: flood }}
  }}
  {extra_step}
}}
"#
    )
}

#[test]
fn mocha01_center_riser_fires_cnc_m23_m24_and_exports_shifted_under_supports() {
    let src = build_mocha01_op2_face(
        r#"risers: [ riser(name: "center_base", center: (0mm, 0mm), size: (265mm, 250mm), z_top: -20mm, height: 25mm) ]"#,
        "",
        "",
    );
    let res = compile_program_full(&src, Some("mitsubishi_m80"), None, Some(5801), Some(true), Some("standard"));
    let errs: Vec<_> = res
        .validation
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Error)
        .collect();
    assert!(errs.is_empty() && res.ok, "Expected 0 errors, got: {errs:#?}");

    // 1. CNC-M23 (clamp_over_unsupported_air, High-Risk Warning) must fire on Stage 2A left & right clamps,
    //    and MUST NOT fire on Stage 2B middle clamps!
    let m23_air: Vec<_> = res
        .validation
        .diagnostics
        .iter()
        .filter(|d| {
            d.severity == Severity::Warning
                && d.code == "CNC-M23"
                && d.rule == "clamp_over_unsupported_air"
        })
        .collect();
    assert!(
        m23_air.iter().any(|d| d.message.contains("clamp_left_2a")),
        "Expected CNC-M23 clamp_over_unsupported_air on clamp_left_2a, got: {m23_air:#?}"
    );
    assert!(
        m23_air.iter().any(|d| d.message.contains("clamp_right_2a")),
        "Expected CNC-M23 clamp_over_unsupported_air on clamp_right_2a, got: {m23_air:#?}"
    );
    assert!(
        !m23_air.iter().any(|d| d.message.contains("clamp_mid_2b")),
        "Stage 2B middle clamp sits 100% over center_base and MUST NOT trigger CNC-M23: {m23_air:#?}"
    );
    for d in &m23_air {
        assert_eq!(
            d.risk_tier.as_deref(),
            Some("high"),
            "CNC-M23 clamp_over_unsupported_air must be High-Risk tier: {d:#?}"
        );
    }
    let left_msg = &m23_air
        .iter()
        .find(|d| d.message.contains("clamp_left_2a"))
        .unwrap()
        .message;
    assert!(
        left_msg.contains("82%"),
        "Expected ~82% unsupported on clamp_left_2a, got: {left_msg}"
    );
    let right_msg = &m23_air
        .iter()
        .find(|d| d.message.contains("clamp_right_2a"))
        .unwrap()
        .message;
    assert!(
        right_msg.contains("75%"),
        "Expected ~75% unsupported on clamp_right_2a, got: {right_msg}"
    );

    // 2. High-Risk CNC-M24 (workpiece_overhang_chatter) reporting ~192.5mm (9.6x) & >= 50 um deflection!
    let m24_high: Vec<_> = res
        .validation
        .diagnostics
        .iter()
        .filter(|d| {
            d.severity == Severity::Warning
                && d.code == "CNC-M24"
                && d.rule == "workpiece_overhang_chatter"
        })
        .collect();
    assert!(
        !m24_high.is_empty(),
        "Expected High-Risk CNC-M24 workpiece_overhang_chatter warning, got: {:#?}",
        res.validation.diagnostics
    );
    let m24 = m24_high[0];
    assert_eq!(m24.risk_tier.as_deref(), Some("high"));
    assert!(
        m24.message.contains("192.5mm") && m24.message.contains("9.6×"),
        "Expected 192.5mm (9.6× plate thickness) in CNC-M24 message, got: {}",
        m24.message
    );
    assert!(
        m24.message.contains("left (-X)") && m24.message.contains("right (+X)"),
        "Expected both left (-X) & right (+X) in CNC-M24 message, got: {}",
        m24.message
    );
    // Extract estimated deflection µm from message (~<N> µm) and verify >= 50 µm
    let um_val: f64 = m24
        .message
        .split('~')
        .nth(1)
        .and_then(|s| s.split(" µm").next())
        .and_then(|n| n.trim().parse::<f64>().ok())
        .unwrap_or_else(|| panic!("Could not parse µm deflection from: {}", m24.message));
    assert!(
        um_val >= 50.0,
        "Expected cantilever wing deflection >= 50 µm, got {um_val} µm in: {}",
        m24.message
    );

    // 3. Exact datum-shifted under_supports exported in SimResult, SetupSimulation, and MillSimData!
    let sim = res.simulation.as_ref().expect("simulation must succeed");
    assert_eq!(sim.under_supports.len(), 1);
    assert_eq!(sim.setups[0].under_supports.len(), 1);
    let mill_sups = &sim.setups[0].mill.as_ref().unwrap().under_supports;
    assert_eq!(mill_sups.len(), 1);
    let sup = &mill_sups[0];
    assert_eq!(sup.name, "center_base");
    assert!((sup.x_min - 192.5).abs() < 1e-2, "x_min={}", sup.x_min);
    assert!((sup.x_max - 457.5).abs() < 1e-2, "x_max={}", sup.x_max);
    assert!((sup.y_min - (-52.5)).abs() < 1e-2, "y_min={}", sup.y_min);
    assert!((sup.y_max - 197.5).abs() < 1e-2, "y_max={}", sup.y_max);
    assert!((sup.z_top - (-20.0)).abs() < 1e-2, "z_top={}", sup.z_top);
    assert!((sup.z_bottom - (-45.0)).abs() < 1e-2, "z_bottom={}", sup.z_bottom);
    assert!(sup.stage_name.is_none());

    // Confirm JSON serialization contract exact keys
    let json = serde_json::to_value(sim).unwrap();
    let j_sup = &json["setups"][0]["mill"]["under_supports"][0];
    assert_eq!(j_sup["name"], "center_base");
    assert_eq!(j_sup["x_min"], 192.5);
    assert_eq!(j_sup["x_max"], 457.5);
    assert_eq!(j_sup["y_min"], -52.5);
    assert_eq!(j_sup["y_max"], 197.5);
    assert_eq!(j_sup["z_top"], -20.0);
    assert_eq!(j_sup["z_bottom"], -45.0);
    assert!(j_sup.get("stage_name").is_none());
    assert_eq!(json["under_supports"][0]["x_min"], 192.5);
    assert_eq!(json["setups"][0]["under_supports"][0]["x_max"], 457.5);
}

#[test]
fn mocha01_with_wing_supports_clears_m23_and_m24() {
    let src = build_mocha01_op2_face(
        r#"risers: [
          riser(name: "center_base", center: (0mm, 0mm), size: (265mm, 250mm), z_top: -20mm, height: 25mm),
          riser(name: "wing_block",  center: (215mm, 0mm), size: (160mm, 145mm), z_top: -20mm, height: 25mm, mirror: [x])
        ]"#,
        "",
        "",
    );
    let res = compile_program_full(&src, Some("mitsubishi_m80"), None, Some(5802), Some(true), Some("standard"));
    assert!(res.ok, "Expected ok compile, got: {:#?}", res.validation.diagnostics);
    let bad: Vec<_> = res
        .validation
        .diagnostics
        .iter()
        .filter(|d| d.code == "CNC-M23" || d.code == "CNC-M24")
        .collect();
    assert!(
        bad.is_empty(),
        "Wing support blocks keeping overhang <= 60mm and backing clamps must emit 0 CNC-M23 / CNC-M24 warnings, got: {bad:#?}"
    );
    let sim = res.simulation.as_ref().unwrap();
    assert_eq!(sim.setups[0].mill.as_ref().unwrap().under_supports.len(), 3);
}

#[test]
fn mocha01_with_full_length_inset_subplate_clears_m23_and_m24() {
    // 600 x 125mm inset subplate under 650 x 145mm plate -> 25mm X overhang, 10mm Y overhang (1.25x thickness)
    let src = build_mocha01_op2_face(
        r#"risers: [ riser(name: "inset_subplate", center: (0mm, 0mm), size: (600mm, 125mm), z_top: -20mm, height: 25mm) ]"#,
        "",
        "",
    );
    let res = compile_program_full(&src, Some("mitsubishi_m80"), None, Some(5803), Some(true), Some("standard"));
    assert!(res.ok, "Expected ok compile, got: {:#?}", res.validation.diagnostics);
    let bad: Vec<_> = res
        .validation
        .diagnostics
        .iter()
        .filter(|d| d.code == "CNC-M23" || d.code == "CNC-M24")
        .collect();
    assert!(
        bad.is_empty(),
        "Full-length 600x125mm inset subplate (25mm perimeter overhang) must emit 0 CNC-M23 / CNC-M24 warnings, got: {bad:#?}"
    );
}

#[test]
fn per_stage_temporary_jacks_support_stage_2a_and_clear_stage_2b_side_milling() {
    // Setup-wide inset center_base (265x90mm, inset inside the 120mm finished part width so side-milling clears it),
    // PLUS temporary Stage 2A wing jacks (160x145mm) that back Stage 2A clamps & ends during facing
    // and are removed in Stage 2B so Stage 2B can profile the outer perimeter below z_top=-20mm!
    let src = build_mocha01_op2_face(
        r#"risers: [ riser(name: "center_base", center: (0mm, 0mm), size: (265mm, 126mm), z_top: -20mm, height: 25mm) ]"#,
        r#"supports: [ jack(name: "temp_wing_jack", center: (215mm, 0mm), size: (160mm, 145mm), z_top: -20mm, height: 25mm, mirror: [x]) ],"#,
        r#"
  step "Profile outer ends in Stage 2B after removing temporary wing jacks" (stages: ["2B"]) {
    profile_outside { tool: em_12, contour: outer_trim, z_top: 0mm, z_bottom: -21.0mm, step_down: 11mm, step_over: 15%, lead_in: arc(rad: 4mm), speed: 1850 rpm, feed: 350 mm/min, coolant: flood }
  }
"#,
    );
    let res = compile_program_full(&src, Some("mitsubishi_m80"), None, Some(5804), Some(true), Some("standard"));
    let errs: Vec<_> = res
        .validation
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Error)
        .collect();
    assert!(
        errs.is_empty() && res.ok,
        "Removed Stage 2A temporary jacks must NOT trigger Stage 2B breakthrough errors, got: {errs:#?}"
    );
    // Stage 2A clamps are backed by temp_wing_jack, Stage 2B middle clamps by center_base -> 0 CNC-M23!
    let m23_air: Vec<_> = res
        .validation
        .diagnostics
        .iter()
        .filter(|d| d.code == "CNC-M23" && d.rule == "clamp_over_unsupported_air")
        .collect();
    assert!(
        m23_air.is_empty(),
        "Expected 0 CNC-M23 clamp-over-air warnings with Stage 2A temp jacks, got: {m23_air:#?}"
    );
    // Stage 2A facing step must have 0 CNC-M24 warnings!
    let m24_stage_2a: Vec<_> = res
        .validation
        .diagnostics
        .iter()
        .filter(|d| d.code == "CNC-M24" && d.stage_name.as_deref() == Some("2A"))
        .collect();
    assert!(
        m24_stage_2a.is_empty(),
        "Expected 0 CNC-M24 warnings in Stage 2A with temporary wing jacks, got: {m24_stage_2a:#?}"
    );

    // Simulation must have 0 CNC-SIM02 collisions against the removed Stage 2A jacks during Stage 2B!
    let sim = res.simulation.as_ref().unwrap();
    let sim02: Vec<_> = sim
        .collisions
        .iter()
        .filter(|c| c.code == "CNC-SIM02" && c.message.contains("temp_wing_jack"))
        .collect();
    assert!(
        sim02.is_empty(),
        "Removed Stage 2A temp_wing_jack must NOT collide in Stage 2B CNC-SIM02, got: {sim02:#?}"
    );

    // Exported under_supports must tag stage_name & released_at_segment on temp jacks, None on center_base
    let sups = &sim.setups[0].mill.as_ref().unwrap().under_supports;
    assert_eq!(sups.len(), 3, "Expected center_base + 2 mirrored temp_wing_jacks: {sups:#?}");
    let center = sups.iter().find(|s| s.name == "center_base").unwrap();
    assert!(center.stage_name.is_none());
    assert!(center.installed_at_segment.is_none());
    assert!(center.released_at_segment.is_none());
    let temp_jacks: Vec<_> = sups
        .iter()
        .filter(|s| s.name.starts_with("temp_wing_jack"))
        .collect();
    assert_eq!(temp_jacks.len(), 2);
    for j in temp_jacks {
        assert_eq!(j.stage_name.as_deref(), Some("2A"));
        assert!(
            j.released_at_segment.is_some(),
            "Stage 2A temporary jack must carry released_at_segment at Stage 2A->2B swap: {j:#?}"
        );
    }
}

#[test]
fn advisory_overhang_and_invalid_under_support_validation() {
    // 470mm wide center base under 650mm plate -> 90mm overhang on each side (4.5x plate thickness -> Advisory!)
    let adv_src = build_mocha01_op2_face(
        r#"risers: [ riser(name: "med_base", center: (0mm, 0mm), size: (470mm, 250mm), z_top: -20mm, height: 25mm) ]"#,
        "",
        "",
    );
    let (rep, _) = validate_source(&adv_src);
    let m24_adv: Vec<_> = rep
        .diagnostics
        .iter()
        .filter(|d| d.code == "CNC-M24" && d.rule == "workpiece_overhang_advisory")
        .collect();
    assert!(
        !m24_adv.is_empty(),
        "Expected Advisory CNC-M24 for 90mm (4.5x) overhang, got: {:#?}",
        rep.diagnostics
    );
    assert_eq!(m24_adv[0].risk_tier.as_deref(), Some("advisory"));

    // Invalid under-support with negative size and zero height must fail validation with CNC-M06
    let bad_src = build_mocha01_op2_face(
        r#"risers: [ riser(name: "bad_riser", center: (0mm, 0mm), size: (-50mm, 250mm), z_top: -20mm, height: 0mm) ]"#,
        "",
        "",
    );
    let (bad_rep, _) = validate_source(&bad_src);
    assert!(
        bad_rep
            .diagnostics
            .iter()
            .any(|d| d.severity == Severity::Error && d.code == "CNC-M06" && d.rule == "invalid_under_support_geometry"),
        "Expected CNC-M06 invalid_under_support_geometry error, got: {:#?}",
        bad_rep.diagnostics
    );
}

#[test]
fn flat_table_mocha01_and_all_builtin_examples_have_zero_spurious_m23_m24() {
    // 1. Flat-table mocha01 (no risers declared) -> 0 CNC-M23 and 0 CNC-M24 warnings!
    let flat_src = build_mocha01_op2_face("", "", "");
    let (flat_rep, _) = validate_source(&flat_src);
    let flat_bad: Vec<_> = flat_rep
        .diagnostics
        .iter()
        .filter(|d| {
            (d.code == "CNC-M23" && d.rule == "clamp_over_unsupported_air") || d.code == "CNC-M24"
        })
        .collect();
    assert!(
        flat_bad.is_empty(),
        "Flat-table mocha01 (no risers) must emit 0 CNC-M23/M24 warnings, got: {flat_bad:#?}"
    );

    // 2. ALL shipped examples in examples/*.cnc -> 0 spurious CNC-M23 (clamp_over_unsupported_air) / CNC-M24!
    let examples_dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("examples");
    let mut checked = 0usize;
    for entry in std::fs::read_dir(&examples_dir).expect("read examples dir") {
        let path = entry.unwrap().path();
        if path.extension().and_then(|e| e.to_str()) != Some("cnc") {
            continue;
        }
        let src = std::fs::read_to_string(&path).unwrap();
        let (rep, _) = validate_source(&src);
        let spurious: Vec<_> = rep
            .diagnostics
            .iter()
            .filter(|d| {
                (d.code == "CNC-M23" && d.rule == "clamp_over_unsupported_air")
                    || d.code == "CNC-M24"
            })
            .collect();
        assert!(
            spurious.is_empty(),
            "Built-in example {} produced spurious CNC-M23/M24 diagnostics: {spurious:#?}",
            path.display()
        );
        checked += 1;
    }
    assert!(checked >= 19, "Expected at least 19 built-in examples, checked {checked}");
}
