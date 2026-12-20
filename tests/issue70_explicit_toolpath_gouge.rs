//! Regression tests for GitHub Issue #70:
//! - Optional `contour`, `boundary`, `side`, `islands`, `leave_wall`, `leave_floor`
//!   parameters on `sampled_surface` and `raw_toolpath`.
//! - Real `CNC-GC06` gouge verification (linear + mid-arc G02/G03 sampling + islands + floor).
//! - Unannotated explicit toolpaths emit `unchecked_explicit_toolpath` warning,
//!   populate `unchecked_explicit_steps`, AND still reject `z_bottom` floor overcuts.

use clearnc::diagnostics::Severity;
use clearnc::gcode_verify::verify_compiled_gcode;
use clearnc::simulate::SimResolution;
use clearnc::compile_program_full;

fn compile_and_verify(src: &str) -> clearnc::gcode_verify::GcodeVerificationReport {
    let res = compile_program_full(src, Some("fanuc_mill"), None, None, None, None);
    let non_gc06_errs: Vec<_> = res
        .validation
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Error && d.code != "CNC-GC06")
        .collect();
    assert!(
        non_gc06_errs.is_empty(),
        "unexpected non-CNC-GC06 compile errors:\n{non_gc06_errs:#?}"
    );
    let ast = clearnc::parser::parse(src).expect("parse failed");
    let mut rep = clearnc::diagnostics::ValidationReport::default();
    let exp = clearnc::expander::expand_program(&ast, &mut rep);
    let plan = res.motion_plan.as_ref().expect("motion_plan missing");
    let gcode = res.gcode.as_ref().expect("gcode missing");
    verify_compiled_gcode(&exp, plan, gcode, "fanuc_mill", None, SimResolution::High)
}

#[test]
fn issue70_annotated_explicit_straight_gouge_across_part_rejected() {
    for op_kind in ["sampled_surface", "raw_toolpath"] {
        let src = format!(
            r#"
clearnc v1
program "Issue70_StraightGouge" {{
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
}}
stock {{ form: block, size: (120mm, 100mm, 20mm) }}
tools {{
  tool em10 {{ pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 40mm, center_cutting: true }}
}}
contour outer {{ rect center: (0mm, 0mm), size: (80mm, 60mm) }}
setup "Op1" (axis: +Z) {{
  datum {{ work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }}
  safety {{ retract_z: 30mm, clearance_z: 5mm }}
  step "Bad Explicit Cut" {{
    {op_kind} {{
      tool: em10
      contour: outer
      side: outside
      z_top: 0mm
      z_bottom: -5mm
      speed: 6000 rpm
      feed: 1000 mm/min
      coolant: flood
      moves: [
        rapid(x: -55mm, y: 0mm, z: 5mm),
        line(x: -55mm, y: 0mm, z: -5mm, feed: 300mm/min),
        line(x: 55mm, y: 0mm, z: -5mm),
        rapid(z: 30mm)
      ]
    }}
  }}
}}
"#
        );
        let gv = compile_and_verify(&src);
        assert!(!gv.ok, "{op_kind}: cutting straight across outer contour must fail CNC-GC06");
        assert!(
            gv.part_gouges_total > 0,
            "{op_kind}: expected part_gouges_total > 0, got 0 (issues={:#?})",
            gv.issues
        );
        assert!(
            gv.issues
                .iter()
                .any(|i| i.code == "CNC-GC06" && i.severity == Severity::Error),
            "{op_kind}: expected CNC-GC06 error, got {:#?}",
            gv.issues
        );
        assert_eq!(gv.unchecked_explicit_steps, 0, "{op_kind}: annotated op must not be unchecked");
    }
}

#[test]
fn issue70_swapped_corner_arc_in_sampled_surface_rejected() {
    // Outer contour is 80x60 (x in [-40,40], y in [-30,30]), tool R=5mm.
    // Valid outside corner arc around NE corner (40,30) going from (40,35) to (45,30) is arc_cw (i:0, j:-5).
    // Swapping it to arc_ccw (i:0, j:-5) swings 270 degrees straight THROUGH the part!
    let src = r#"
clearnc v1
program "Issue70_SwappedArc" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
}
stock { form: block, size: (120mm, 100mm, 20mm) }
tools {
  tool em10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 40mm, center_cutting: true }
}
contour outer { rect center: (0mm, 0mm), size: (80mm, 60mm) }
setup "Op1" (axis: +Z) {
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 5mm }
  step "Swapped Corner Arc" {
    sampled_surface {
      tool: em10
      contour: outer
      side: outside
      z_top: 0mm
      z_bottom: -5mm
      speed: 6000 rpm
      feed: 1000 mm/min
      coolant: flood
      moves: [
        rapid(x: 40mm, y: 35mm, z: 5mm),
        line(x: 40mm, y: 35mm, z: -5mm, feed: 300mm/min),
        arc_ccw(x: 45mm, y: 30mm, i: 0mm, j: -5mm),
        rapid(z: 30mm)
      ]
    }
  }
}
"#;
    let gv = compile_and_verify(src);
    assert!(!gv.ok, "swapped G02/G03 corner arc must fail CNC-GC06");
    assert!(gv.part_gouges_total > 0, "expected gouge findings for swapped arc");
    assert!(
        gv.issues.iter().any(|i| i.code == "CNC-GC06" && i.severity == Severity::Error),
        "expected CNC-GC06 error, got {:#?}",
        gv.issues
    );
}

#[test]
fn issue70_boundary_island_and_floor_gouges_rejected() {
    let base = |cut_move: &str| {
        format!(
            r#"
clearnc v1
program "Issue70_PocketExplicit" {{
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
}}
stock {{ form: block, size: (120mm, 100mm, 20mm) }}
tools {{
  tool em10 {{ pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 40mm, center_cutting: true }}
}}
contour pkt {{ rect center: (0mm, 0mm), size: (80mm, 60mm) }}
contour boss {{ rect center: (0mm, 0mm), size: (20mm, 20mm) }}
setup "Op1" (axis: +Z) {{
  datum {{ work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }}
  safety {{ retract_z: 30mm, clearance_z: 5mm }}
  step "Explicit Pocket" {{
    sampled_surface {{
      tool: em10
      boundary: pkt
      islands: [boss]
      z_top: 0mm
      z_bottom: -5mm
      speed: 6000 rpm
      feed: 1000 mm/min
      coolant: flood
      moves: [
        {cut_move},
        rapid(z: 30mm)
      ]
    }}
  }}
}}
"#
        )
    };

    // 1) Outside boundary (pkt is [-40,40]x[-30,30], tool R=5 -> max X center is +35)
    let gv_wall = compile_and_verify(&base(
        "rapid(x: 20mm, y: 20mm, z: 5mm), line(x: 20mm, y: 20mm, z: -5mm, feed: 300mm/min), line(x: 39mm, y: 20mm, z: -5mm)",
    ));
    assert!(!gv_wall.ok && gv_wall.part_gouges_total > 0, "boundary overcut must fail");
    assert!(gv_wall.issues.iter().any(|i| i.code == "CNC-GC06" && i.rule == "part_gouge_pocket_wall"));

    // 2) Into island (boss is [-10,10]x[-10,10], tool R=5 -> must stay >= 15mm away from center)
    let gv_isl = compile_and_verify(&base(
        "rapid(x: -25mm, y: 0mm, z: 5mm), line(x: -25mm, y: 0mm, z: -5mm, feed: 300mm/min), line(x: 25mm, y: 0mm, z: -5mm)",
    ));
    assert!(!gv_isl.ok && gv_isl.part_gouges_total > 0, "island gouge must fail");
    assert!(gv_isl.issues.iter().any(|i| i.code == "CNC-GC06" && i.rule == "part_gouge_island"));

    // 3) Below z_bottom (-5mm)
    let gv_flr = compile_and_verify(&base(
        "rapid(x: -25mm, y: -20mm, z: 5mm), line(x: -25mm, y: -20mm, z: -6.5mm, feed: 300mm/min), line(x: 25mm, y: -20mm, z: -6.5mm)",
    ));
    assert!(!gv_flr.ok && gv_flr.part_gouges_total > 0, "floor overcut must fail");
    assert!(gv_flr.issues.iter().any(|i| i.code == "CNC-GC06" && i.rule == "part_gouge_floor"));
}

#[test]
fn issue70_clean_annotated_explicit_passes_with_zero_warnings_and_zero_unchecked() {
    let src_outside = r#"
clearnc v1
program "Issue70_CleanOutside" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
}
stock { form: block, size: (120mm, 100mm, 20mm) }
tools {
  tool em10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 40mm, center_cutting: true }
}
contour outer { rect center: (0mm, 0mm), size: (80mm, 60mm) }
setup "Op1" (axis: +Z) {
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 5mm }
  step "Clean Outside Pass" {
    sampled_surface {
      tool: em10
      contour: outer
      side: outside
      z_top: 0mm
      z_bottom: -5mm
      speed: 6000 rpm
      feed: 1000 mm/min
      coolant: flood
      moves: [
        rapid(x: -50mm, y: -35mm, z: 5mm),
        line(x: -50mm, y: -35mm, z: -5mm, feed: 300mm/min),
        line(x: 40mm, y: -35mm, z: -5mm),
        arc_ccw(x: 45mm, y: -30mm, i: 0mm, j: 5mm),
        line(x: 45mm, y: 30mm, z: -5mm),
        arc_ccw(x: 40mm, y: 35mm, i: -5mm, j: 0mm),
        line(x: -50mm, y: 35mm, z: -5mm),
        rapid(z: 30mm)
      ]
    }
  }
}
"#;
    let gv_out = compile_and_verify(src_outside);
    assert!(gv_out.ok, "clean outside sampled_surface must pass: {:#?}", gv_out.issues);
    assert_eq!(gv_out.part_gouges_total, 0);
    assert_eq!(gv_out.unchecked_explicit_steps, 0);
    assert!(
        !gv_out.issues.iter().any(|i| i.rule == "unchecked_explicit_toolpath"),
        "annotated sampled_surface must not emit unchecked_explicit_toolpath warning"
    );

    let src_inside = r#"
clearnc v1
program "Issue70_CleanInside" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
}
stock { form: block, size: (120mm, 100mm, 20mm) }
tools {
  tool em10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 40mm, center_cutting: true }
}
contour pkt { rect center: (0mm, 0mm), size: (80mm, 60mm) }
setup "Op1" (axis: +Z) {
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 5mm }
  step "Clean Inside Pass" {
    raw_toolpath {
      tool: em10
      boundary: pkt
      z_top: 0mm
      z_bottom: -5mm
      speed: 6000 rpm
      feed: 1000 mm/min
      coolant: flood
      moves: [
        rapid(x: -25mm, y: -15mm, z: 5mm),
        line(x: -25mm, y: -15mm, z: -5mm, feed: 300mm/min),
        line(x: 25mm, y: -15mm, z: -5mm),
        line(x: 25mm, y: 15mm, z: -5mm),
        line(x: -25mm, y: 15mm, z: -5mm),
        rapid(z: 30mm)
      ]
    }
  }
}
"#;
    let gv_in = compile_and_verify(src_inside);
    assert!(gv_in.ok, "clean inside raw_toolpath must pass: {:#?}", gv_in.issues);
    assert_eq!(gv_in.part_gouges_total, 0);
    assert_eq!(gv_in.unchecked_explicit_steps, 0);
}

#[test]
fn issue70_unannotated_explicit_warns_counts_and_checks_floor() {
    // Clean Z -> passes with warning + unchecked_explicit_steps == 1
    let clean_unannotated = r#"
clearnc v1
program "Issue70_UnannotatedOk" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
}
stock { form: block, size: (120mm, 100mm, 20mm) }
tools {
  tool em10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 40mm, center_cutting: true }
}
setup "Op1" (axis: +Z) {
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 5mm }
  step "Unannotated Pass" {
    sampled_surface {
      tool: em10
      z_top: 0mm
      z_bottom: -5mm
      speed: 6000 rpm
      feed: 1000 mm/min
      coolant: flood
      moves: [
        rapid(x: -20mm, y: 0mm, z: 5mm),
        line(x: -20mm, y: 0mm, z: -4mm, feed: 300mm/min),
        line(x: 20mm, y: 0mm, z: -4mm),
        rapid(z: 30mm)
      ]
    }
  }
}
"#;
    let gv_ok = compile_and_verify(clean_unannotated);
    assert!(gv_ok.ok, "unannotated clean sampled_surface should stay ok (warning only)");
    assert_eq!(gv_ok.unchecked_explicit_steps, 1);
    assert!(
        gv_ok
            .issues
            .iter()
            .any(|i| i.code == "CNC-GC06" && i.severity == Severity::Warning && i.rule == "unchecked_explicit_toolpath")
    );

    // Overcut Z below z_bottom -> still rejected with CNC-GC06 error!
    let bad_floor = clean_unannotated.replace("z: -4mm", "z: -6.2mm");
    let gv_bad = compile_and_verify(&bad_floor);
    assert!(!gv_bad.ok, "unannotated sampled_surface cutting below z_bottom must fail CNC-GC06");
    assert_eq!(gv_bad.unchecked_explicit_steps, 1);
    assert!(gv_bad.part_gouges_total > 0);
    assert!(
        gv_bad
            .issues
            .iter()
            .any(|i| i.code == "CNC-GC06" && i.severity == Severity::Error && i.rule == "part_gouge_floor")
    );
}
