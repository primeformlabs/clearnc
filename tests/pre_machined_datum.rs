//! Integration tests for Option A: `pre_machined` workpiece faces on `stock` and `datum`
//! enabling Setup-1 `part_left`/`part_right`/`part_front`/`part_rear` datums while keeping
//! raw-stock Setup-1 finished-wall datum mistakes hard-blocked by `CNC-M15`.

use clearnc::datum_frame::{
    resolve_mill3_xy_datum, unresolved_part_datum_edges, XZeroKind, YZeroKind,
};
use clearnc::diagnostics::ValidationReport;
use clearnc::expander::expand_program;
use clearnc::parser::parse;
use clearnc::{compile_program_full, CompiledGcode, Severity};

fn compile_mill3(src: &str) -> clearnc::CompileResult {
    compile_program_full(src, Some("fanuc_mill"), None, None, Some(true), None)
}

fn all_gcode(gcode: &CompiledGcode) -> String {
    match gcode {
        CompiledGcode::Single(s) => s.clone(),
        CompiledGcode::Setups(map) => map.values().cloned().collect::<Vec<_>>().join("\n"),
    }
}

#[test]
fn setup1_without_pre_machined_still_blocks_part_edge_datums() {
    let src = r#"
clearnc v1
program "RawOp1Blocked" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
  author: engineer
}
stock { form: block, size: (120mm, 80mm, 25mm) }
tools {
  tool em10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 4, flute_len: 25mm, reach: 40mm, center_cutting: true }
  tool d8 { pocket: 2, type: twist_drill, dia: 8mm, flutes: 2, flute_len: 40mm, reach: 55mm }
}
contour outer_box { rect center: (0mm, 0mm), size: (100mm, 64mm) }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -18mm }
  datum { work_offset: "G54", x_zero: part_left, y_zero: part_front, z_zero: stock_top }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Profile + Hole" {
    profile_outside { tool: em10, contour: outer_box, z_top: 0mm, z_bottom: -10mm, step_down: 5mm, speed: 5000 rpm, feed: 800 mm/min, coolant: flood }
    drill { tool: d8, at: [(0mm, 0mm)], z_top: 0mm, z_bottom: -10mm, peck: 4mm, speed: 3000 rpm, feed: 300 mm/min, coolant: flood }
  }
}
"#;
    let res = compile_mill3(src);
    assert!(!res.ok, "Setup 1 without pre_machined must be blocked");
    let errs: Vec<_> = res
        .validation
        .diagnostics
        .iter()
        .filter(|d| {
            d.severity == Severity::Error
                && d.code == "CNC-M15"
                && d.rule == "unresolved_part_datum_edge"
        })
        .collect();
    assert_eq!(
        errs.len(),
        2,
        "Expected 2 CNC-M15 unresolved_part_datum_edge errors without pre_machined, got: {:?}",
        res.validation.diagnostics
    );
    assert!(
        errs.iter()
            .all(|e| e.hint.as_deref().unwrap_or("").contains("pre_machined")),
        "Hint should guide user to stock.pre_machined: {:?}",
        errs
    );
}

#[test]
fn setup1_with_pre_machined_and_profile_outside_shifts_g54_to_part_bounds() {
    // Raw stock: 120x80 -> [-60, +60] x [-40, +40]
    // Finished part contour: 100x64 -> [-50, +50] x [-32, +32]
    // With `pre_machined: [left, front]`, `part_left` must shift by +50.0 (NOT +60.0)
    // and `part_front` must shift by +32.0 (NOT +40.0)!
    let src = r#"
clearnc v1
program "PreMachinedWithProfile" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
  author: engineer
}
stock { form: block, size: (120mm, 80mm, 25mm), pre_machined: [left, front] }
tools {
  tool em10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 4, flute_len: 25mm, reach: 40mm, center_cutting: true }
  tool d8 { pocket: 2, type: twist_drill, dia: 8mm, flutes: 2, flute_len: 40mm, reach: 55mm }
}
contour outer_box { rect center: (0mm, 0mm), size: (100mm, 64mm) }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -18mm }
  datum { work_offset: "G54", x_zero: part_left, y_zero: part_front, z_zero: stock_top }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Profile + Center Hole" {
    profile_outside { tool: em10, contour: outer_box, z_top: 0mm, z_bottom: -10mm, step_down: 5mm, speed: 5000 rpm, feed: 800 mm/min, coolant: flood }
    drill { tool: d8, at: [(0mm, 0mm)], z_top: 0mm, z_bottom: -10mm, peck: 4mm, speed: 3000 rpm, feed: 300 mm/min, coolant: flood }
  }
}
"#;
    let ast = parse(src).expect("parse");
    let mut rep = ValidationReport::default();
    let prog = expand_program(&ast, &mut rep);
    let df = resolve_mill3_xy_datum(&prog, &prog.setups[0]);
    assert!(
        (df.shift_x - 50.0).abs() < 1e-6,
        "Expected shift_x = +50.0 (part_bounds), got {}",
        df.shift_x
    );
    assert!(
        (df.shift_y - 32.0).abs() < 1e-6,
        "Expected shift_y = +32.0 (part_bounds), got {}",
        df.shift_y
    );

    let res = compile_mill3(src);
    let errs: Vec<_> = res
        .validation
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Error)
        .collect();
    assert!(
        errs.is_empty() && res.ok,
        "Expected zero errors with pre_machined: [left, front], got: {:?}",
        errs
    );
    let nc = all_gcode(res.gcode.as_ref().expect("compiled gcode"));
    assert!(
        nc.contains("X50.") && nc.contains("Y32."),
        "Center hole at internal (0,0) must land at G54 X50. Y32. (part wall, not raw X60. Y40.):\n{nc}"
    );
}

#[test]
fn setup1_with_partial_pre_machined_still_blocks_undeclared_edge() {
    let src = r#"
clearnc v1
program "PreMachinedPartialBlock" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
  author: engineer
}
stock { form: block, size: (120mm, 80mm, 25mm), pre_machined: [left, front] }
tools {
  tool d8 { pocket: 1, type: twist_drill, dia: 8mm, flutes: 2, flute_len: 40mm, reach: 55mm }
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -18mm }
  datum { work_offset: "G54", x_zero: part_right, y_zero: part_front, z_zero: stock_top }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Drill" {
    drill { tool: d8, at: [(0mm, 0mm)], z_top: 0mm, z_bottom: -10mm, peck: 4mm, speed: 3000 rpm, feed: 300 mm/min, coolant: flood }
  }
}
"#;
    let res = compile_mill3(src);
    let errs: Vec<_> = res
        .validation
        .diagnostics
        .iter()
        .filter(|d| {
            d.severity == Severity::Error
                && d.code == "CNC-M15"
                && d.rule == "unresolved_part_datum_edge"
        })
        .collect();
    assert_eq!(
        errs.len(),
        1,
        "Only undeclared part_right should be blocked: {:?}",
        errs
    );
    assert!(errs[0].message.contains("part_right"));
}

#[test]
fn setup1_with_pre_machined_all_holes_and_pockets_only_uses_stock_bounds() {
    // Pre-squared 100x64x20 blank — Op 2 standalone program with holes & pocket only (no profile_outside).
    let src = r#"
clearnc v1
program "StandaloneOp2PreSquared" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
  author: engineer
}
stock { form: block, size: (100mm, 64mm, 20mm), pre_machined: all }
tools {
  tool em8 { pocket: 1, type: flat_end_mill, dia: 8mm, flutes: 4, flute_len: 22mm, reach: 35mm, center_cutting: true }
  tool d6 { pocket: 2, type: twist_drill, dia: 6mm, flutes: 2, flute_len: 35mm, reach: 50mm }
}
contour pkt { rect center: (0mm, 0mm), size: (30mm, 20mm) }
setup "Standalone Op 2" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -15mm }
  datum { work_offset: "G54", x_zero: part_left, y_zero: part_front, z_zero: stock_top }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Pocket + Hole" {
    pocket { tool: em8, boundary: pkt, z_top: 0mm, z_bottom: -6mm, step_down: 3mm, step_over: 50%, speed: 6000 rpm, feed: 800 mm/min, coolant: flood }
    drill { tool: d6, at: [(25mm, 12mm)], z_top: 0mm, z_bottom: -10mm, peck: 4mm, speed: 3500 rpm, feed: 300 mm/min, coolant: flood }
  }
}
"#;
    let ast = parse(src).expect("parse");
    let mut rep = ValidationReport::default();
    let prog = expand_program(&ast, &mut rep);
    let df = resolve_mill3_xy_datum(&prog, &prog.setups[0]);
    assert!(df.part_bounds.is_none());
    assert!((df.shift_x - 50.0).abs() < 1e-6);
    assert!((df.shift_y - 32.0).abs() < 1e-6);

    let res = compile_mill3(src);
    let errs: Vec<_> = res
        .validation
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Error)
        .collect();
    assert!(
        errs.is_empty() && res.ok,
        "Standalone Op 2 with pre_machined: all should compile cleanly, got: {:?}",
        errs
    );
    let nc = all_gcode(res.gcode.as_ref().expect("compiled gcode"));
    // Drill at internal (25, 12) + shift (50, 32) -> G54 X75. Y44.
    assert!(
        nc.contains("X75.") && nc.contains("Y44."),
        "Drill hole must land at X75. Y44.:\n{nc}"
    );
}

#[test]
fn invalid_pre_machined_token_rejected_on_stock_and_datum() {
    let bad_stock = r#"
clearnc v1
program "BadStockPreMachined" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
  author: engineer
}
stock { form: block, size: (100mm, 64mm, 20mm), pre_machined: [bogus] }
tools {
  tool d6 { pocket: 1, type: twist_drill, dia: 6mm, flutes: 2, flute_len: 35mm, reach: 50mm }
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -15mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Drill" {
    drill { tool: d6, at: [(0mm, 0mm)], z_top: 0mm, z_bottom: -10mm, peck: 4mm, speed: 3500 rpm, feed: 300 mm/min, coolant: flood }
  }
}
"#;
    let res1 = compile_mill3(bad_stock);
    assert!(
        res1.validation.diagnostics.iter().any(|e| {
            e.severity == Severity::Error
                && e.code == "CNC-M15"
                && e.rule == "invalid_pre_machined"
                && e.message.contains("bogus")
        }),
        "Expected CNC-M15 invalid_pre_machined for stock.pre_machined: {:?}",
        res1.validation.diagnostics
    );

    let bad_datum = r#"
clearnc v1
program "BadDatumPreMachined" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
  author: engineer
}
stock { form: block, size: (100mm, 64mm, 20mm) }
tools {
  tool d6 { pocket: 1, type: twist_drill, dia: 6mm, flutes: 2, flute_len: 35mm, reach: 50mm }
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -15mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top, pre_machined: [not_a_face] }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Drill" {
    drill { tool: d6, at: [(0mm, 0mm)], z_top: 0mm, z_bottom: -10mm, peck: 4mm, speed: 3500 rpm, feed: 300 mm/min, coolant: flood }
  }
}
"#;
    let res2 = compile_mill3(bad_datum);
    assert!(
        res2.validation.diagnostics.iter().any(|e| {
            e.severity == Severity::Error
                && e.code == "CNC-M15"
                && e.rule == "invalid_pre_machined"
                && e.message.contains("not_a_face")
        }),
        "Expected CNC-M15 invalid_pre_machined for datum.pre_machined: {:?}",
        res2.validation.diagnostics
    );
}

#[test]
fn flipped_setup2_inherits_stock_pre_machined_through_mat3i_and_datum_override_works() {
    // Stock 120 x 100 x 80 -> canonical [-60,60] x [-50,50] x [-40,40].
    // `stock.pre_machined: [left, top]`:
    //   - Setup 1 (+Z): local left = canon left (OK), local front = canon front (NOT pre_machined).
    //   - Setup 2 (+Y, stand_back_up): local X = +canon X, local Y = -canon Z ->
    //     local left = canon left (OK!), local front = canon top (OK!), local rear = canon bottom (NOT OK!).
    //   - Setup 3 (-Z, flip_front_to_back) uses setup-local `datum.pre_machined: front` to enable `part_front`.
    let src = r#"
clearnc v1
program "PreMachinedFlippedInheritance" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
  author: engineer
}
stock { form: block, size: (120mm, 100mm, 80mm), pre_machined: [left, top] }
tools {
  tool d8 { pocket: 1, type: twist_drill, dia: 8mm, flutes: 2, flute_len: 35mm, reach: 50mm }
}
setup "Op1 +Z" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -60mm }
  datum { work_offset: "G54", x_zero: part_left, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Drill Top" {
    drill { tool: d8, at: [(0mm, 0mm)], z_top: 0mm, z_bottom: -10mm, peck: 4mm, speed: 3000 rpm, feed: 300 mm/min, coolant: flood }
  }
}
setup "Op2 +Y" (axis: +Y) {
  workholding { type: vise, from_setup: 1, flip: "stand_back_up", jaw_top_z: -80mm }
  datum { work_offset: "G55", x_zero: part_left, y_zero: part_front, z_zero: stock_top }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Drill Side" {
    drill { tool: d8, at: [(0mm, 0mm)], z_top: 0mm, z_bottom: -10mm, peck: 4mm, speed: 3000 rpm, feed: 300 mm/min, coolant: flood }
  }
}
setup "Op3 -Z Local Override" (axis: -Z) {
  workholding { type: vise, from_setup: 1, flip: "flip_front_to_back", jaw_top_z: -60mm }
  datum { work_offset: "G56", x_zero: stock_center, y_zero: part_front, z_zero: stock_top, pre_machined: front }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Drill Bottom" {
    drill { tool: d8, at: [(0mm, 0mm)], z_top: 0mm, z_bottom: -10mm, peck: 4mm, speed: 3000 rpm, feed: 300 mm/min, coolant: flood }
  }
}
"#;
    let ast = parse(src).expect("parse");
    let mut rep = ValidationReport::default();
    let prog = expand_program(&ast, &mut rep);

    for (idx, s) in prog.setups.iter().enumerate() {
        assert!(
            unresolved_part_datum_edges(&prog, s).is_empty(),
            "Setup {} should have no unresolved part datum edges",
            idx + 1
        );
    }

    let f2 = resolve_mill3_xy_datum(&prog, &prog.setups[1]);
    assert!((f2.shift_x - 60.0).abs() < 1e-6);
    assert!((f2.shift_y - 40.0).abs() < 1e-6);

    let f3 = resolve_mill3_xy_datum(&prog, &prog.setups[2]);
    assert!((f3.shift_x - 0.0).abs() < 1e-6);
    assert!((f3.shift_y - 50.0).abs() < 1e-6);

    let res = compile_mill3(src);
    let errs: Vec<_> = res
        .validation
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Error)
        .collect();
    assert!(
        errs.is_empty() && res.ok,
        "Flipped pre_machined setups should compile cleanly, got: {:?}",
        errs
    );
}

#[test]
fn corner_shorthand_respects_pre_machined_without_raw_corner_warning() {
    let src = r#"
clearnc v1
program "PreMachinedCorner" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
  author: engineer
}
stock { form: block, size: (100mm, 64mm, 20mm), pre_machined: [left, front] }
tools {
  tool em10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 4, flute_len: 25mm, reach: 40mm, center_cutting: true }
}
contour outer_box { rect center: (0mm, 0mm), size: (98mm, 62mm) }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -15mm }
  datum { work_offset: "G54", corner: front_left, z_zero: stock_top }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Profile" {
    profile_outside { tool: em10, contour: outer_box, z_top: 0mm, z_bottom: -8mm, step_down: 4mm, speed: 5000 rpm, feed: 800 mm/min, coolant: flood }
  }
}
"#;
    let ast = parse(src).expect("parse");
    let mut rep = ValidationReport::default();
    let prog = expand_program(&ast, &mut rep);
    let df = resolve_mill3_xy_datum(&prog, &prog.setups[0]);
    assert_eq!(df.x_zero, XZeroKind::PartLeft);
    assert_eq!(df.y_zero, YZeroKind::PartFront);
    assert!((df.shift_x - 49.0).abs() < 1e-6);
    assert!((df.shift_y - 31.0).abs() < 1e-6);

    let res = compile_mill3(src);
    let errs: Vec<_> = res
        .validation
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Error)
        .collect();
    assert!(errs.is_empty() && res.ok, "Expected zero errors: {:?}", errs);
    assert!(
        !res.validation
            .diagnostics
            .iter()
            .any(|w| w.severity == Severity::Warning && w.rule == "raw_corner_tight_stock_allowance"),
        "Pre-machined corner should not warn about raw billet saw-cut variation: {:?}",
        res.validation.diagnostics
    );
}
