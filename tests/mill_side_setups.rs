//! Side setups (a block stood on end or on its side) must use the stock as that setup sees it.

use clearnc::{compile_program_full, CompileResult, CompiledGcode};

fn setup_gcode(res: &CompileResult, key: &str) -> String {
    match res.gcode.as_ref().expect("gcode emitted") {
        CompiledGcode::Setups(m) => m.get(key).cloned().unwrap_or_default(),
        CompiledGcode::Single(s) => s.clone(),
    }
}

fn word(line: &str, letter: char) -> Option<f64> {
    line.split_whitespace()
        .find_map(|w| w.strip_prefix(letter).and_then(|v| v.parse::<f64>().ok()))
}

/// 40 x 60 x 160 block; Op 2 stands it on its -X face, so its X runs along the 160 mm length.
const STOOD_ON_END: &str = r#"clearnc v1
program "T" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (40mm, 60mm, 160mm) }
tools {
  tool face_50 { type: face_mill, dia: 50mm, flutes: 5, reach: 40mm, max_step_over: 75% }
  tool em10 { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 26mm, reach: 35mm, center_cutting: true }
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -120mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 35mm, clearance_z: 2mm, cut_direction: climb }
  step "face" {
    face_mill { tool: face_50, from_z: 1mm, to_z: 0mm, step_down: 1mm, step_over: 65%, speed: 2000 rpm, feed: 800 mm/min, coolant: flood }
  }
}
setup "Op 2" (axis: -X) {
  workholding { type: vise, from_setup: 1, flip: "stand_left_up", jaw_top_z: -20mm }
  datum { work_offset: "G55", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 35mm, clearance_z: 2mm, cut_direction: climb }
  step "face" {
    face_mill { tool: face_50, from_z: 1mm, to_z: 0mm, step_down: 1mm, step_over: 65%, speed: 2000 rpm, feed: 800 mm/min, coolant: flood }
  }
}
"#;

#[test]
fn face_mill_on_a_side_setup_covers_the_rotated_stock() {
    let res = compile_program_full(STOOD_ON_END, Some("fanuc_mill"), None, None, Some(false), Some("standard"));
    assert!(res.ok, "{}", res.validation.format_human());
    let nc = setup_gcode(&res, "setup_2");
    let xs: Vec<f64> = nc.lines().filter_map(|l| word(l, 'X')).collect();
    let (lo, hi) = xs.iter().fold((f64::MAX, f64::MIN), |(a, b), &x| (a.min(x), b.max(x)));
    // The 160 mm side spans X -80..80; the 50 mm face mill must start and finish clear of it.
    assert!(lo <= -80.0 - 25.0 && hi >= 80.0 + 25.0, "Op 2 face passes span X {lo}..{hi}:\n{nc}");
}

/// 30 x 60 x 100 block; Op 3 lies on its +X side, so its billet height is the 30 mm X side.
const SIDE_DATUM: &str = r#"clearnc v1
program "T" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (30mm, 60mm, 100mm) }
tools {
  tool em10 { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 40mm, reach: 45mm, center_cutting: true }
  tool probe_3d { type: touch_probe, dia: 4mm }
}
contour bore { circle center: (0mm, 0mm), dia: 20mm }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -60mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 35mm, clearance_z: 2mm, cut_direction: climb }
  step "nothing" {
    pocket { tool: em10, boundary: bore, z_top: 0mm, z_bottom: -2mm, step_down: 2mm, step_over: 40%, speed: 6000 rpm, feed: 600 mm/min }
  }
}
setup "Op 2" (axis: -X) {
  workholding { type: vise, from_setup: 1, flip: "stand_left_up", jaw_top_z: -12mm }
  datum { work_offset: "G55", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 35mm, clearance_z: 2mm, cut_direction: climb }
  step "bore through" {
    profile_inside { tool: em10, contour: bore, datum_tag: "D_BORE", z_top: 0mm, z_bottom: -30.5mm, step_down: 5mm, speed: 6000 rpm, feed: 600 mm/min }
  }
}
setup "Op 3" (axis: +X) {
  workholding { type: vise, from_setup: 2, flip: "flip_left_to_right", jaw_top_z: -12mm }
  datum { work_offset: "G56", xy_from_datum: "D_BORE", part_thickness: 28mm, x_zero: datum_bore, y_zero: datum_bore, z_zero: finished_top_face }
  safety { retract_z: 35mm, clearance_z: 2mm, cut_direction: climb }
  step "locate" {
    locate_datum { work_offset: "G56", xy: bore(datum: "D_BORE", dia: 20mm, tol: 0.05mm), z: fresh_faced_top(z: 0mm), probe_tool: probe_3d, manual_method: vise_stop_and_bore_indicator, manual_note: "x" }
  }
}
"#;

#[test]
fn side_setup_billet_height_comes_from_the_rotated_stock() {
    let res = compile_program_full(SIDE_DATUM, Some("fanuc_mill"), None, None, Some(false), Some("standard"));
    assert!(
        !res.validation.diagnostics.iter().any(|d| d.code == "CNC-M13" && d.message.contains("billet height")),
        "{}",
        res.validation.format_human()
    );
    assert!(res.ok, "{}", res.validation.format_human());
}
