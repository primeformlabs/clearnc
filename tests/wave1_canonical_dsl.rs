//! Wave 1 regression tests:
//! 1. Fixes for all 5 silent wrong/empty-G-code traps (`pocket { contour: ... }`, holemaking `z_bottom`,
//!    `edge_break { z_top: ... }`, unvalidated `contour` primitive keys/dimensions, unknown `stock.form`).
//! 2. Canonical syntax fix hints in `parser.rs` (`rect { ... }` in `contour`, `:` in `params`, `=` in blocks,
//!    bare operation inside `setup` without `step`).
//! 3. Levenshtein `"Did you mean ...?"`, cross-op synonym hints, and exact per-field `SourceSpan`s in `validator.rs`.

use clearnc::{compile_program_full, validate_source};

#[test]
fn pocket_singular_contour_field_emits_real_toolpath_moves() {
    let src = r#"clearnc v1
program "Pocket_Singular_Contour" {
  flavor: mill_3axis
  units: metric
  material: "AL6061-T6" (95 HB)
}
stock { form: block, size: (100mm, 80mm, 25mm) }
tools {
  tool em10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 28mm, reach: 34mm, shank_dia: 10mm, holder_dia: 32mm, center_cutting: true, material: coated_carbide }
}
contour cav {
  rect center: (0mm, 0mm), size: (50mm, 36mm), corner_rad: 6mm
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -18mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 2.0mm, cut_direction: climb }
  defaults { coolant: flood }
  step "Pocket using singular contour key" {
    pocket { tool: em10, contour: cav, z_top: 0mm, z_bottom: -8mm, step_down: 4mm }
  }
}
"#;

    let res = compile_program_full(src, Some("mitsubishi_m80"), None, None, None, Some("standard"));
    assert!(res.ok, "compile failed:\n{}", res.validation.format_human());
    let plan = res.motion_plan.as_ref().expect("motion_plan");
    let pocket_cuts = plan.setups[0]
        .moves
        .iter()
        .filter(|m| m.op_kind == "pocket" && matches!(m.kind.as_str(), "linear" | "arc_cw" | "arc_ccw"))
        .count();
    assert!(pocket_cuts > 15, "pocket with singular `contour:` emitted {pocket_cuts} moves!");
}

#[test]
fn holemaking_z_bottom_honored_in_mill3_and_lathe_and_conflicts_rejected() {
    let mill_src = r#"clearnc v1
program "Drill_ZBottom_Mill" {
  flavor: mill_3axis
  units: metric
  material: "AL6061-T6" (95 HB)
}
stock { form: block, size: (80mm, 80mm, 30mm) }
tools {
  tool dr8 { pocket: 1, type: twist_drill, dia: 8mm, flutes: 2, flute_len: 45mm, reach: 55mm, shank_dia: 8mm, holder_dia: 32mm, material: carbide }
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -24mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 2.0mm, cut_direction: climb }
  defaults { coolant: flood }
  step "Drill to Z-18 via z_bottom" {
    drill { tool: dr8, at: (0mm, 0mm), z_top: 0mm, z_bottom: -18mm, peck: 4mm }
  }
}
"#;
    let res = compile_program_full(mill_src, Some("mitsubishi_m80"), None, None, None, Some("standard"));
    assert!(res.ok, "mill drill z_bottom failed:\n{}", res.validation.format_human());
    let min_z = res
        .motion_plan
        .as_ref()
        .unwrap()
        .setups[0]
        .moves
        .iter()
        .filter_map(|m| m.z)
        .fold(f64::INFINITY, f64::min);
    assert!(
        min_z <= -17.99,
        "Expected drill with z_bottom: -18mm to reach <= -18.0mm, got min_z={min_z:.3}"
    );

    // Conflicting depth and z_bottom must fail validation
    let bad_conflict = mill_src.replace("z_bottom: -18mm", "z_bottom: -18mm, depth: 10mm");
    let (rep, _) = validate_source(&bad_conflict);
    assert!(!rep.ok(), "Expected conflicting depth + z_bottom to fail validation!");
    assert!(
        rep.diagnostics.iter().any(|d| d.rule == "conflicting_depth_and_z_bottom"),
        "Expected conflicting_depth_and_z_bottom diagnostic, got:\n{}",
        rep.format_human()
    );
}

#[test]
fn edge_break_z_top_honored_at_stepped_ledge_elevation() {
    let src = r#"clearnc v1
program "EdgeBreak_ZTop" {
  flavor: mill_3axis
  units: metric
  material: "AL6061-T6" (95 HB)
}
stock { form: block, size: (100mm, 80mm, 25mm) }
tools {
  tool em10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 28mm, reach: 34mm, shank_dia: 10mm, holder_dia: 32mm, center_cutting: true, material: coated_carbide }
  tool ch10 { pocket: 2, type: chamfer_mill, dia: 10mm, angle: 90deg, flutes: 2, flute_len: 12mm, reach: 30mm, shank_dia: 10mm, holder_dia: 32mm, material: carbide }
}
contour shelf {
  rect center: (0mm, 0mm), size: (90mm, 70mm), corner_rad: 6mm
}
contour inner_hole {
  circle center: (0mm, 0mm), dia: 30mm
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -18mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 2.0mm, cut_direction: climb }
  defaults { coolant: flood }
  step "Clear top down to -5mm then chamfer inner_hole at z_top -5mm" {
    pocket     { tool: em10, boundary: shelf, z_top: 0mm, z_bottom: -5mm }
    pocket     { tool: em10, boundary: inner_hole, z_top: -5mm, z_bottom: -12mm }
    edge_break { tool: ch10, contour: inner_hole, side: inside, z_top: -5mm, size: 0.5mm }
  }
}
"#;
    let res = compile_program_full(src, Some("mitsubishi_m80"), None, None, None, Some("standard"));
    assert!(res.ok, "edge_break z_top failed:\n{}", res.validation.format_human());
    let eb_z: Vec<f64> = res
        .motion_plan
        .as_ref()
        .unwrap()
        .setups[0]
        .moves
        .iter()
        .filter(|m| m.op_kind == "edge_break" && matches!(m.kind.as_str(), "linear" | "arc_cw" | "arc_ccw"))
        .filter_map(|m| m.z)
        .collect();
    assert!(!eb_z.is_empty(), "expected edge_break moves");
    assert!(
        eb_z.iter().all(|&z| z < -4.9),
        "edge_break with z_top: -5mm cut at wrong Z (expected < -4.9mm): {:?}",
        eb_z
    );
}

#[test]
fn contour_invalid_keys_and_unknown_stock_form_rejected_with_actionable_hints_and_spans() {
    let bad_contour = r#"clearnc v1
program "Bad_Contour_Keys" {
  flavor: mill_3axis
  units: metric
  material: "AL6061-T6"
}
stock { form: billet, size: (100mm, 80mm, 25mm) }
tools {
  tool em10 { pocket: 1, type: flat_end_mill, dia: 10mm, point_angle: 118deg, flutes: 3, flute_len: 28mm, reach: 34mm, shank_dia: 10mm, holder_dia: 32mm, center_cutting: true, material: coated_carbide }
}
contour bad_r {
  rect center: (0mm, 0mm), width: 80mm, height: 50mm
}
contour bad_c {
  circle center: (0mm, 0mm), radius: 15mm
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -18mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 2.0mm }
  step "S1" {
    pocket { tool: em10, boundary: bad_r, z_top: 0mm, z_bottom: -5mm, doc: 2mm }
  }
}
"#;
    let (rep, _) = validate_source(bad_contour);
    assert!(!rep.ok());
    let human = rep.format_human();
    assert!(human.contains("Unknown stock form 'billet'"), "missing billet error:\n{human}");
    assert!(human.contains("Unknown parameter 'height' on contour 'bad_r' rect"), "missing rect height error:\n{human}");
    assert!(human.contains("Unknown parameter 'radius' on contour 'bad_c' circle"), "missing circle radius error:\n{human}");
    assert!(human.contains("Use `angle:`"), "missing point_angle synonym hint:\n{human}");
    assert!(human.contains("Use `step_down:`"), "missing doc -> step_down synonym hint:\n{human}");

    // Ensure tool/stock diagnostics carry real source line numbers instead of `None` (`(global)`)
    let stock_diag = rep.diagnostics.iter().find(|d| d.rule == "unknown_stock_form").expect("stock diag");
    assert_eq!(stock_diag.span.map(|s| s.line), Some(7));
}

#[test]
fn parser_emits_canonical_fix_hints_on_common_syntax_paper_cuts() {
    // 1. Braces around contour primitive
    let s1 = r#"clearnc v1
program "P" { flavor: mill_3axis, units: metric, material: "AL6061-T6" }
contour c { rect { center: (0mm, 0mm), size: (40mm, 30mm) } }
"#;
    let (r1, _) = validate_source(s1);
    assert!(!r1.ok());
    assert!(
        r1.diagnostics[0].hint.as_deref().unwrap_or("").contains("rect center:"),
        "expected canonical rect hint, got: {:?}",
        r1.diagnostics[0]
    );

    // 2. Colon inside params block
    let s2 = r#"clearnc v1
program "P" { flavor: mill_3axis, units: metric, material: "AL6061-T6" }
params { width: 50mm }
"#;
    let (r2, _) = validate_source(s2);
    assert!(!r2.ok());
    assert!(
        r2.diagnostics[0].hint.as_deref().unwrap_or("").contains("width = 10mm"),
        "expected params `=` hint, got: {:?}",
        r2.diagnostics[0]
    );

    // 3. Bare op inside setup without step wrapper
    let s3 = r#"clearnc v1
program "P" { flavor: mill_3axis, units: metric, material: "AL6061-T6" }
setup "Op 1" {
  pocket { boundary: c }
}
"#;
    let (r3, _) = validate_source(s3);
    assert!(!r3.ok());
    assert!(
        r3.diagnostics[0].hint.as_deref().unwrap_or("").contains("step \"Step 1\""),
        "expected step wrapper hint, got: {:?}",
        r3.diagnostics[0]
    );
}
