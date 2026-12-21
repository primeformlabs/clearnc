//! Regression tests for GitHub Issue #75:
//! - Single-setup finished-wall datum referencing (`datum { part_ref: <contour> }`)
//!   with explicit `x_zero: part_left` / `y_zero: part_front` and `corner: front_left`,
//!   plus header pickup comment showing exact raw-to-finished offsets.
//! - Missing `part_ref` contour rejected with `CNC-M15`.
//! - Omitted `part_ref` with `x_zero: part_left` in single-setup still rejected with `CNC-M15`.
//! - Material-aware default `step_over` (<= 25% D in SUS304, not 65% D) for partial-side
//!   `profile_outside { sides: [...] }` and `visual_margin_mm` inclusion under `rough_visual`.
//! - Per-side cleared wall allowance tracking in `LiveIpw25D`: partial-side rough (`leave_wall: 0.25mm`)
//!   followed by partial-side finish (`leave_wall: 0mm`) emits zero extra air roughing passes.
//! - MOCHA-01 SUS304 `650 x 140 -> 625 x 119.90 x 20.0 mm` partial-side trimming program.

use clearnc::datum_frame::{resolve_mill3_xy_datum, XZeroKind, YZeroKind};
use clearnc::diagnostics::{Severity, ValidationReport};
use clearnc::expander::expand_program;
use clearnc::parser::parse;
use clearnc::simulate::simulate_program;
use clearnc::{compile_program_full, CompiledGcode};

fn compile(src: &str) -> clearnc::CompileResult {
    compile_program_full(src, Some("fanuc_mill"), None, None, None, None)
}

fn extract_gcode(res: &clearnc::CompileResult) -> String {
    match res.gcode.as_ref().expect("gcode missing") {
        CompiledGcode::Single(s) => s.clone(),
        CompiledGcode::Setups(m) => m.values().cloned().collect::<Vec<_>>().join("\n"),
    }
}

fn expand(src: &str) -> clearnc::expander::ExpandedProgram {
    let ast = parse(src).expect("parse failed");
    let mut rep = ValidationReport::default();
    expand_program(&ast, &mut rep)
}

#[test]
fn issue75_part_ref_explicit_axes_and_corner_shorthand() {
    let make_src = |datum_line: &str| {
        format!(
            r#"
clearnc v1
program "Issue75_PartRef" {{
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
  author: engineer
}}
stock {{ form: block, size: (650mm, 140mm, 20mm) }}
tools {{
  tool em12 {{ pocket: 1, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 30mm, reach: 45mm, center_cutting: true }}
}}
contour outer_rect {{ rect center: (0mm, 0mm), size: (625mm, 119.90mm) }}
setup "Op1" (axis: +Z) {{
  {datum_line}
  safety {{ retract_z: 50mm, clearance_z: 5mm }}
  step "Trim Sides" {{
    profile_outside {{
      tool: em12
      contour: outer_rect
      sides: [front, rear]
      z_top: 0mm
      z_bottom: -20mm
      step_down: 10mm
      speed: 4000 rpm
      feed: 800 mm/min
      coolant: flood
    }}
  }}
}}
"#
        )
    };

    for (label, datum_line) in [
        (
            "explicit_axes",
            r#"datum { work_offset: "G54", x_zero: part_left, y_zero: part_front, part_ref: outer_rect, z_zero: stock_top }"#,
        ),
        (
            "corner_shorthand",
            r#"datum { work_offset: "G54", corner: front_left, part_ref: outer_rect, z_zero: stock_top }"#,
        ),
    ] {
        let src = make_src(datum_line);
        let prog = expand(&src);
        let df = resolve_mill3_xy_datum(&prog, &prog.setups[0]);
        assert_eq!(df.x_zero, XZeroKind::PartLeft, "{label}: expected PartLeft");
        assert_eq!(df.y_zero, YZeroKind::PartFront, "{label}: expected PartFront");
        // Finished left edge is -625/2 = -312.5 => shift_x = +312.5 (12.50mm inside raw -325.0)
        // Finished front edge is -119.90/2 = -59.95 => shift_y = +59.95 (10.05mm inside raw -70.0)
        assert!(
            (df.shift_x - 312.5).abs() < 1e-6,
            "{label}: expected shift_x=312.5, got {}",
            df.shift_x
        );
        assert!(
            (df.shift_y - 59.95).abs() < 1e-6,
            "{label}: expected shift_y=59.95, got {}",
            df.shift_y
        );

        let res = compile(&src);
        let errs: Vec<_> = res
            .validation
            .diagnostics
            .iter()
            .filter(|d| d.severity == Severity::Error)
            .collect();
        assert!(res.ok, "{label}: expected clean compile, got errors: {errs:#?}");

        let nc = extract_gcode(&res);
        let flat_comments = nc
            .lines()
            .filter_map(|l| l.trim().strip_prefix('(').and_then(|s| s.strip_suffix(')')))
            .collect::<Vec<_>>()
            .join(" ")
            .to_ascii_uppercase();
        assert!(
            flat_comments.contains("12.50MM INSIDE RAW -X")
                && flat_comments.contains("10.05MM INSIDE RAW -Y"),
            "{label}: expected raw-to-finished offset pickup comment in G-code header, got:\n{}",
            &nc[..nc.len().min(2000)]
        );
    }
}

#[test]
fn issue75_missing_part_ref_and_omitted_part_ref_rejected_with_m15() {
    let missing_src = r#"
clearnc v1
program "Issue75_MissingPartRef" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
  author: engineer
}
stock { form: block, size: (120mm, 100mm, 20mm) }
tools {
  tool em10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 40mm, center_cutting: true }
}
contour outer_rect { rect center: (0mm, 0mm), size: (100mm, 80mm) }
setup "Op1" (axis: +Z) {
  datum { work_offset: "G54", x_zero: part_left, y_zero: part_front, part_ref: nonexistent_contour, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 5mm }
  step "Trim" {
    profile_outside { tool: em10, contour: outer_rect, sides: [front], z_top: 0mm, z_bottom: -10mm, step_down: 5mm, speed: 5000 rpm, feed: 600 mm/min, coolant: flood }
  }
}
"#;
    let res_missing = compile(missing_src);
    assert!(!res_missing.ok, "missing part_ref contour must fail validation");
    assert!(
        res_missing
            .validation
            .diagnostics
            .iter()
            .any(|d| d.severity == Severity::Error && d.code == "CNC-M15" && d.message.contains("nonexistent_contour")),
        "expected CNC-M15 error naming nonexistent_contour, got:\n{:#?}",
        res_missing.validation.diagnostics
    );

    // Issue #57 must remain strictly enforced when `part_ref` is omitted.
    let omitted_src = r#"
clearnc v1
program "Issue75_OmittedPartRef" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
  author: engineer
}
stock { form: block, size: (120mm, 100mm, 20mm) }
tools {
  tool em10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 40mm, center_cutting: true }
}
contour outer_rect { rect center: (0mm, 0mm), size: (100mm, 80mm) }
setup "Op1" (axis: +Z) {
  datum { work_offset: "G54", x_zero: part_left, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 5mm }
  step "Trim" {
    profile_outside { tool: em10, contour: outer_rect, sides: [front], z_top: 0mm, z_bottom: -10mm, step_down: 5mm, speed: 5000 rpm, feed: 600 mm/min, coolant: flood }
  }
}
"#;
    let res_omitted = compile(omitted_src);
    assert!(!res_omitted.ok, "omitted part_ref with part_left must still fail (Issue #57)");
    assert!(
        res_omitted
            .validation
            .diagnostics
            .iter()
            .any(|d| d.severity == Severity::Error && d.code == "CNC-M15" && d.message.contains("part_left")),
        "expected CNC-M15 unresolved_part_datum_edge for part_left, got:\n{:#?}",
        res_omitted.validation.diagnostics
    );
}

#[test]
fn issue75_partial_side_sus304_default_stepover_is_material_aware() {
    // Stock Y = 120mm, contour Y = 100mm => 10.0mm raw overhang per side on front/rear.
    // Tool dia = 12mm => SUS304 material-aware default step_r = 25% * 12mm = 3.0mm (NOT 65% * 12 = 7.8mm!).
    // With 10.0mm overhang and 3.0mm stepover, we must emit at least 3 rough passes + 1 finish pass = 4 distinct Y passes per side.
    let src = r#"
clearnc v1
program "Issue75_SUS304_DefaultStepOver" {
  flavor: mill_3axis
  units: metric
  material: "SUS304" (170 HB)
  author: engineer
}
stock { form: block, size: (200mm, 120mm, 16mm) }
tools {
  tool em12 { pocket: 1, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 28mm, reach: 40mm, center_cutting: true, material: carbide }
}
contour outer_rect { rect center: (0mm, 0mm), size: (200mm, 100mm) }
setup "Op1" (axis: +Z) {
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 40mm, clearance_z: 5mm }
  step "Trim Front Rear" {
    profile_outside {
      tool: em12
      contour: outer_rect
      sides: [front, rear]
      z_top: 0mm
      z_bottom: -8mm
      step_down: 4mm
      speed: 2200 rpm
      feed: 280 mm/min
      coolant: flood
    }
  }
}
"#;
    let res = compile(src);
    assert!(
        res.ok,
        "Expected SUS304 partial-side profile_outside to compile cleanly, got:\n{:#?}",
        res.validation
            .diagnostics
            .iter()
            .filter(|d| d.severity == Severity::Error)
            .collect::<Vec<_>>()
    );
    let plan = res.motion_plan.as_ref().expect("motion_plan missing");
    // Collect distinct Y coordinates of linear cutting passes on the front side (Y < -50mm) at Z=-4mm.
    let mut front_ys: Vec<f64> = Vec::new();
    let mut cur_z = 100.0;
    for mv in &plan.setups[0].moves {
        if let Some(z) = mv.z {
            cur_z = z;
        }
        if mv.op_kind == "profile_outside"
            && mv.kind == "linear"
            && cur_z < -3.5
            && cur_z > -4.5
        {
            if let Some(y) = mv.y {
                if y < -55.0 && mv.x.is_some() && !front_ys.iter().any(|&py| (py - y).abs() < 0.05) {
                    front_ys.push(y);
                }
            }
        }
    }
    front_ys.sort_by(|a, b| a.partial_cmp(b).unwrap());
    assert!(
        front_ys.len() >= 4,
        "Expected >= 4 front-side Y passes (<= 25% D = 3.0mm stepover on 10mm overhang), got {front_ys:?}"
    );
    for w in front_ys.windows(2) {
        let step = (w[1] - w[0]).abs();
        assert!(
            step <= 3.05,
            "Expected radial stepover <= 25% D (3.0mm) in SUS304, got {step:.2}mm between {:.2} and {:.2} (all={front_ys:?})",
            w[0],
            w[1]
        );
    }
}

#[test]
fn issue75_partial_side_rough_then_finish_skips_air_roughing() {
    // Stock Y = 140mm, contour Y = 119.90mm => 10.05mm raw overhang per side.
    // Rough pass clears front/rear down to leave_wall: 0.25mm.
    // Finish pass (step "Finish Front Rear") clears leave_wall: 0mm.
    // Finish pass must ONLY emit the single final finish wall cut per side (zero air roughing passes!).
    let src = r#"
clearnc v1
program "Issue75_PartialSide_Ipw" {
  flavor: mill_3axis
  units: metric
  material: "SUS304" (170 HB)
  author: engineer
}
stock { form: block, size: (250mm, 140mm, 20mm) }
tools {
  tool em12 { pocket: 1, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 30mm, reach: 45mm, center_cutting: true, material: carbide }
}
contour outer_rect { rect center: (0mm, 0mm), size: (250mm, 119.90mm) }
setup "Op1" (axis: +Z) {
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 50mm, clearance_z: 5mm }
  step "Rough Front Rear" {
    profile_outside {
      tool: em12
      contour: outer_rect
      sides: [front, rear]
      leave_wall: 0.25mm
      z_top: 0mm
      z_bottom: -10mm
      step_down: 5mm
      speed: 2200 rpm
      feed: 280 mm/min
      coolant: flood
    }
  }
  step "Finish Front Rear" {
    profile_outside {
      tool: em12
      contour: outer_rect
      sides: [front, rear]
      leave_wall: 0mm
      z_top: 0mm
      z_bottom: -10mm
      step_down: 10mm
      speed: 2600 rpm
      feed: 220 mm/min
      coolant: flood
    }
  }
}
"#;
    let res = compile(src);
    assert!(
        res.ok,
        "Expected rough+finish partial-side program to compile cleanly, got:\n{:#?}",
        res.validation
            .diagnostics
            .iter()
            .filter(|d| d.severity == Severity::Error)
            .collect::<Vec<_>>()
    );
    let plan = res.motion_plan.as_ref().expect("motion_plan missing");
    let mut finish_front_ys: Vec<f64> = Vec::new();
    let mut finish_rear_ys: Vec<f64> = Vec::new();
    let mut cur_z = 100.0;
    for mv in &plan.setups[0].moves {
        if let Some(z) = mv.z {
            cur_z = z;
        }
        if mv.step_title == "Finish Front Rear"
            && mv.op_kind == "profile_outside"
            && mv.kind == "linear"
            && cur_z < -9.5
            && mv.x.is_some()
        {
            if let Some(y) = mv.y {
                if y < -60.0 && !finish_front_ys.iter().any(|&py| (py - y).abs() < 0.05) {
                    finish_front_ys.push(y);
                } else if y > 60.0 && !finish_rear_ys.iter().any(|&py| (py - y).abs() < 0.05) {
                    finish_rear_ys.push(y);
                }
            }
        }
    }
    assert_eq!(
        finish_front_ys.len(),
        1,
        "Finish pass on front side should emit ONLY 1 wall cut (zero air roughing), got {finish_front_ys:?}"
    );
    assert_eq!(
        finish_rear_ys.len(),
        1,
        "Finish pass on rear side should emit ONLY 1 wall cut (zero air roughing), got {finish_rear_ys:?}"
    );
}

#[test]
fn issue75_mocha01_sus304_single_setup_partial_side_trim() {
    // MOCHA-01 SUS304: 650 x 140 -> 625 x 119.90 x 20.0 mm
    // Single-setup G54 X0 = Finished Left, Y0 = Finished Front via `part_ref: outer_rect`,
    // 2 x 11.0 mm depth, 10% HEM, climb_only: true, Z120 retract.
    let src = r#"
clearnc v1
program "MOCHA_01_SUS304_Trim" {
  flavor: mill_3axis
  units: metric
  material: "SUS304" (170 HB)
  author: engineer
}
stock { form: block, size: (650mm, 140mm, 20.0mm) }
tools {
  tool em16 { pocket: 1, type: flat_end_mill, dia: 16mm, flutes: 5, flute_len: 36mm, reach: 55mm, center_cutting: true, material: carbide }
}
contour outer_rect { rect center: (0mm, 0mm), size: (625mm, 119.90mm) }
setup "Op1_Trim_Sides" (axis: +Z) {
  datum {
    work_offset: "G54"
    x_zero: part_left
    y_zero: part_front
    part_ref: outer_rect
    z_zero: stock_top
  }
  safety { retract_z: 120mm, clearance_z: 10mm }
  step "Rough Sides HEM" {
    profile_outside {
      tool: em16
      contour: outer_rect
      sides: [front, rear]
      strategy: hem
      step_over: 10%
      climb_only: true
      leave_wall: 0.25mm
      z_top: 0mm
      z_bottom: -22.0mm
      step_down: 11.0mm
      speed: 2000 rpm
      feed: 350 mm/min
      coolant: flood
    }
  }
  step "Finish Sides" {
    profile_outside {
      tool: em16
      contour: outer_rect
      sides: [front, rear]
      climb_only: true
      leave_wall: 0mm
      z_top: 0mm
      z_bottom: -22.0mm
      step_down: 11.0mm
      speed: 2400 rpm
      feed: 260 mm/min
      coolant: flood
    }
  }
}
"#;
    let res = compile(src);
    let errs: Vec<_> = res
        .validation
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Error)
        .collect();
    assert!(res.ok, "MOCHA-01 compile failed: {errs:#?}");

    let nc = extract_gcode(&res);
    let flat_comments = nc
        .lines()
        .filter_map(|l| l.trim().strip_prefix('(').and_then(|s| s.strip_suffix(')')))
        .collect::<Vec<_>>()
        .join(" ")
        .to_ascii_uppercase();
    assert!(
        flat_comments.contains("12.50MM INSIDE RAW -X"),
        "missing X offset pickup comment in:\n{}",
        &nc[..nc.len().min(2000)]
    );
    assert!(
        flat_comments.contains("10.05MM INSIDE RAW -Y"),
        "missing Y offset pickup comment in:\n{}",
        &nc[..nc.len().min(2000)]
    );
    assert!(nc.contains("Z120"), "expected Z120 retract plane in G-code");

    let prog = expand(src);
    let plan = res.motion_plan.as_ref().expect("motion_plan missing");
    let sim = simulate_program(&prog, plan);
    assert!(
        sim.collisions.is_empty(),
        "MOCHA-01 simulation had collisions: {:#?}",
        sim.collisions
    );
}
