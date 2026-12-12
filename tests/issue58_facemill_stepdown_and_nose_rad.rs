//! Regression tests for GitHub Issue #58:
//! 1. `face_mill` `step_down` ceiling must never be exceeded by Z-level rounding
//!    (`from_z: 2.50mm, to_z: 0mm, step_down: 0.35mm` -> 8 passes of `0.3125mm`, NOT 7 passes of `0.357mm`),
//!    while exact multiples (`2.00mm / 0.50mm`) still emit 4 passes of `0.500mm`.
//! 2. `face_mill` tools accept optional `corner_rad` and `lead_angle` fields without unknown-field errors,
//!    and `CNC-M14` (`face_mill_min_doc_plowing`) warns in work-hardening stainless (`SUS304`) when
//!    `ap < corner_rad` (or `< 0.80mm` default for indexable carbide face mills on general/rough facing),
//!    while `ap >= 0.80mm` passes with 0 plowing warnings.

use clearnc::{compile_program_full, validate_source, Severity};

fn extract_face_mill_cut_z_levels(res: &clearnc::CompileResult, from_z: f64) -> Vec<f64> {
    let plan = res.motion_plan.as_ref().expect("motion_plan missing");
    let mut levels: Vec<f64> = Vec::new();
    let mut cur_z = 100.0_f64;
    for mv in &plan.setups[0].moves {
        if let Some(z) = mv.z {
            cur_z = z;
        }
        if mv.op_kind == "face_mill"
            && mv.kind == "linear"
            && (mv.x.is_some() || mv.y.is_some())
            && cur_z < from_z - 1e-4
        {
            if !levels.iter().any(|&z| (z - cur_z).abs() < 1e-3) {
                levels.push(cur_z);
            }
        }
    }
    levels.sort_by(|a, b| b.partial_cmp(a).unwrap());
    levels
}

#[test]
fn issue58_unstaged_face_mill_step_down_ceiling_never_exceeded() {
    let src = r#"clearnc v1
program "Issue58_Unstaged_StepDown_Ceiling" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6"
}
stock { form: block, size: (140mm, 100mm, 25mm) }
tools {
  tool fm_50 { pocket: 1, type: face_mill, dia: 50mm, flutes: 4, reach: 40mm, corner_rad: 0.8mm, lead_angle: 90deg, material: indexable_carbide }
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 8mm, jaw_top_z: -14mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }
  step "Face 2.50mm with 0.35mm max step_down" {
    face_mill { tool: fm_50, from_z: 2.50mm, to_z: 0mm, step_down: 0.35mm, step_over: 65%, speed: 2400 rpm, feed: 1200 mm/min, coolant: flood }
  }
}
"#;
    let res = compile_program_full(src, Some("mitsubishi_m80"), None, Some(5801), Some(false), None);
    assert!(res.ok, "Compile failed:\n{}", res.validation.format_human());

    let levels = extract_face_mill_cut_z_levels(&res, 2.50);
    assert_eq!(
        levels.len(),
        8,
        "Expected ceil((2.50 - 1e-6) / 0.35) = 8 Z levels of 0.3125mm, got {levels:?}"
    );
    let mut prev_z = 2.50;
    for &z in &levels {
        let step = prev_z - z;
        assert!(
            step <= 0.35 + 1e-4,
            "Z-step {prev_z:.4} -> {z:.4} ({step:.4}mm) exceeded step_down cap 0.350mm! levels={levels:?}"
        );
        assert!(
            (step - 0.3125).abs() < 1e-3,
            "Expected balanced 0.3125mm pass, got {step:.4}mm ({prev_z:.4} -> {z:.4})"
        );
        prev_z = z;
    }
    assert!((prev_z - 0.0).abs() < 1e-4, "Final Z level must reach 0.0mm, got {prev_z:.4}");
}

#[test]
fn issue58_staged_face_mill_step_down_ceiling_never_exceeded() {
    let src = r#"clearnc v1
program "Issue58_Staged_StepDown_Ceiling" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (440mm, 145mm, 25mm) }
tools {
  tool fm_50 { pocket: 1, type: face_mill, dia: 50mm, flutes: 4, reach: 40mm, max_step_over: 70%, corner_rad: 0.8mm, lead_angle: 90deg, material: indexable_carbide }
}
setup "Op 1" (axis: +Z) {
  workholding {
    type: strap_clamps
    clamp_clearance: 3.0mm
    blend_overlap: 4.0mm
    stages: [
      stage(name: "1A", keep_out: [
        clamp(name: "c_a", edge: "+y", at: 200mm, width: 70mm, bite: 50mm, overhang: 55mm, z_top: 23mm, mirror: [x, y])
      ]),
      stage(name: "1B", keep_out: [
        clamp(name: "c_b", edge: "+y", at: 70mm, width: 70mm, bite: 50mm, overhang: 55mm, z_top: 23mm, mirror: [x, y])
      ])
    ]
  }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }
  step "Face 2.50mm with 0.35mm max step_down across stages" {
    face_mill { tool: fm_50, from_z: 2.50mm, to_z: 0mm, step_down: 0.35mm, step_over: 65%, speed: 550 rpm, feed: 300 mm/min, coolant: flood }
  }
}
"#;
    let res = compile_program_full(src, Some("mitsubishi_m80"), None, Some(5802), Some(false), None);
    assert!(res.ok, "Compile failed:\n{}", res.validation.format_human());

    let levels = extract_face_mill_cut_z_levels(&res, 2.50);
    assert_eq!(
        levels.len(),
        8,
        "Staged face_mill must emit 8 passes of 0.3125mm (NOT 7 passes of 0.357mm), got {levels:?}"
    );
    let mut prev_z = 2.50;
    for &z in &levels {
        let step = prev_z - z;
        assert!(
            step <= 0.35 + 1e-4,
            "Staged Z-step {prev_z:.4} -> {z:.4} ({step:.4}mm) exceeded step_down cap 0.350mm!"
        );
        assert!(
            (step - 0.3125).abs() < 1e-3,
            "Expected balanced 0.3125mm pass, got {step:.4}mm ({prev_z:.4} -> {z:.4})"
        );
        prev_z = z;
    }
    assert!((prev_z - 0.0).abs() < 1e-4);
}

#[test]
fn issue58_exact_multiple_step_down_preserves_exact_pass_count() {
    let src = r#"clearnc v1
program "Issue58_Exact_Multiple" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6"
}
stock { form: block, size: (140mm, 100mm, 25mm) }
tools {
  tool fm_50 { pocket: 1, type: face_mill, dia: 50mm, flutes: 4, reach: 40mm, material: indexable_carbide }
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 8mm, jaw_top_z: -14mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }
  step "Face 2.00mm at 0.50mm exact multiple" {
    face_mill { tool: fm_50, from_z: 2.00mm, to_z: 0mm, step_down: 0.50mm, step_over: 65%, speed: 2400 rpm, feed: 1200 mm/min, coolant: flood }
  }
}
"#;
    let res = compile_program_full(src, Some("mitsubishi_m80"), None, Some(5803), Some(false), None);
    assert!(res.ok, "Compile failed:\n{}", res.validation.format_human());

    let levels = extract_face_mill_cut_z_levels(&res, 2.00);
    assert_eq!(levels.len(), 4, "2.00mm / 0.50mm must produce exactly 4 passes, got {levels:?}");
    let expected = [1.5, 1.0, 0.5, 0.0];
    for (&got, &exp) in levels.iter().zip(expected.iter()) {
        assert!((got - exp).abs() < 1e-4, "Expected Z={exp:.3}, got Z={got:.3} (all={levels:?})");
    }
}

#[test]
fn issue58_sus304_face_mill_plowing_warning_with_explicit_corner_rad_and_lead_angle() {
    let make_src = |step_down_mm: f64| {
        format!(
            r#"clearnc v1
program "Issue58_SUS304_Explicit_CornerRad" {{
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}}
stock {{ form: block, size: (140mm, 100mm, 25mm) }}
tools {{
  tool apmt_50 {{ pocket: 1, type: face_mill, dia: 50mm, flutes: 4, reach: 40mm, corner_rad: 0.8mm, lead_angle: 90deg, material: indexable_carbide, coolant_type: external }}
}}
setup "Op 1" (axis: +Z) {{
  workholding {{ type: vise, grip_z: 8.5mm, jaw_top_z: -14mm }}
  datum {{ work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }}
  safety {{ retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }}
  step "Face top" {{
    face_mill {{ tool: apmt_50, from_z: 2.50mm, to_z: 0mm, step_down: {step_down_mm:.2}mm, step_over: 65%, speed: 600 rpm, feed: 240 mm/min, coolant: flood }}
  }}
}}
"#
        )
    };

    // ap = 0.35mm < corner_rad 0.80mm -> must validate cleanly (no unknown-field errors) and emit CNC-M14 plowing warning
    let (rep_shallow, _) = validate_source(&make_src(0.35));
    assert!(
        rep_shallow.ok(),
        "corner_rad & lead_angle must be accepted on face_mill tools with 0 errors:\n{}",
        rep_shallow.format_human()
    );
    let plowing_diag = rep_shallow
        .diagnostics
        .iter()
        .find(|d| d.severity == Severity::Warning && d.code == "CNC-M14" && d.rule == "face_mill_min_doc_plowing")
        .unwrap_or_else(|| {
            panic!(
                "Expected CNC-M14 face_mill_min_doc_plowing warning for ap=0.35mm with R0.8mm insert in SUS304, got:\n{}",
                rep_shallow.format_human()
            )
        });
    assert!(
        plowing_diag.message.contains("0.80") && plowing_diag.message.contains("90°"),
        "Warning should mention insert nose radius (R0.80mm) and lead angle (90°), got: {}",
        plowing_diag.message
    );

    // Process health should also flag step_down as "low" against R0.80mm corner_rad
    let res_shallow = compile_program_full(&make_src(0.35), Some("mitsubishi_m80"), None, Some(5804), Some(false), None);
    let health_doc = res_shallow
        .process_health
        .as_ref()
        .and_then(|h| h.ops.iter().find(|o| o.op_kind == "face_mill"))
        .and_then(|o| o.doc.as_ref())
        .expect("face_mill process_health doc gauge");
    assert_eq!(health_doc.status, "low", "Expected process_health doc status 'low', got: {health_doc:?}");

    // ap = 0.80mm >= corner_rad 0.80mm -> 0 plowing warnings
    let (rep_ok, _) = validate_source(&make_src(0.80));
    assert!(rep_ok.ok(), "Unexpected errors:\n{}", rep_ok.format_human());
    let plowing_at_080: Vec<_> = rep_ok
        .diagnostics
        .iter()
        .filter(|d| d.rule == "face_mill_min_doc_plowing")
        .collect();
    assert!(
        plowing_at_080.is_empty(),
        "ap = 0.80mm (>= corner_rad 0.80mm) must emit 0 plowing warnings, got: {plowing_at_080:?}"
    );
}

#[test]
fn issue58_sus304_face_mill_plowing_warning_with_omitted_corner_rad_default() {
    let make_src = |step_down_mm: f64| {
        format!(
            r#"clearnc v1
program "Issue58_SUS304_Default_CornerRad" {{
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}}
stock {{ form: block, size: (140mm, 100mm, 25mm) }}
tools {{
  tool fm_50 {{ pocket: 1, type: face_mill, dia: 50mm, flutes: 4, reach: 40mm, material: indexable_carbide, coolant_type: external }}
}}
setup "Op 1" (axis: +Z) {{
  workholding {{ type: vise, grip_z: 8.5mm, jaw_top_z: -14mm }}
  datum {{ work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }}
  safety {{ retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }}
  step "Face top" {{
    face_mill {{ tool: fm_50, from_z: 2.50mm, to_z: 0mm, step_down: {step_down_mm:.2}mm, step_over: 65%, speed: 600 rpm, feed: 240 mm/min, coolant: flood }}
  }}
}}
"#
        )
    };

    // Omitted corner_rad on indexable carbide face_mill defaults to 0.80mm advisory for general/rough facing:
    // ap = 0.35mm -> must warn CNC-M14 face_mill_min_doc_plowing
    let (rep_035, _) = validate_source(&make_src(0.35));
    assert!(rep_035.ok(), "Unexpected errors:\n{}", rep_035.format_human());
    assert!(
        rep_035
            .diagnostics
            .iter()
            .any(|d| d.severity == Severity::Warning && d.code == "CNC-M14" && d.rule == "face_mill_min_doc_plowing"),
        "Expected CNC-M14 face_mill_min_doc_plowing warning at ap=0.35mm with omitted corner_rad, got:\n{}",
        rep_035.format_human()
    );

    // ap = 0.80mm -> 0 plowing warnings
    let (rep_080, _) = validate_source(&make_src(0.80));
    assert!(rep_080.ok(), "Unexpected errors:\n{}", rep_080.format_human());
    let plowing_080: Vec<_> = rep_080
        .diagnostics
        .iter()
        .filter(|d| d.rule == "face_mill_min_doc_plowing")
        .collect();
    assert!(
        plowing_080.is_empty(),
        "Expected 0 plowing warnings at ap=0.80mm with omitted corner_rad, got: {plowing_080:?}"
    );
}

#[test]
fn issue58_invalid_lead_angle_is_rejected() {
    let src = r#"clearnc v1
program "Issue58_BadLeadAngle" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304"
}
stock { form: block, size: (140mm, 100mm, 25mm) }
tools {
  tool fm_bad { pocket: 1, type: face_mill, dia: 50mm, flutes: 4, reach: 40mm, corner_rad: 0.8mm, lead_angle: 200deg, material: indexable_carbide }
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 8.5mm, jaw_top_z: -14mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }
  step "Face" {
    face_mill { tool: fm_bad, from_z: 1.0mm, to_z: 0mm, step_down: 1.0mm, step_over: 65%, speed: 600 rpm, feed: 240 mm/min, coolant: flood }
  }
}
"#;
    let (rep, _) = validate_source(src);
    assert!(
        rep.diagnostics.iter().any(|d| d.severity == Severity::Error && d.rule == "invalid_lead_angle"),
        "Expected invalid_lead_angle error for 200deg, got:\n{}",
        rep.format_human()
    );
}
