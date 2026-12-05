//! Validator physics that under-reported or skipped a check.

use clearnc::{compile_program_full, CompileResult, CompiledGcode};

fn compile(src: &str, controller: &str) -> CompileResult {
    compile_program_full(src, Some(controller), None, None, Some(false), Some("standard"))
}

fn codes(res: &CompileResult) -> Vec<&str> {
    res.validation.diagnostics.iter().map(|d| d.code.as_str()).collect()
}

fn gcode(res: &CompileResult) -> String {
    match res.gcode.as_ref().expect("gcode emitted") {
        CompiledGcode::Single(s) => s.clone(),
        CompiledGcode::Setups(m) => m.values().cloned().collect(),
    }
}

fn word(line: &str, letter: char) -> Option<f64> {
    line.split_whitespace()
        .find_map(|w| w.strip_prefix(letter).and_then(|v| v.parse::<f64>().ok()))
}

/// Ø12 groove 90 mm out on a 214 mm shaft held between the chuck and a live centre.
const TAILSTOCK_GROOVE: &str = r#"clearnc v1
program "T" {
  flavor:   lathe
  units:    metric
  material: "4140 Alloy Steel" (220 HB)
}
machine { turret: rear_slant, tool_mounting: upright, headstock: left }
stock { form: round_bar, dia: 40mm, stick_out: 216mm }
tools {
  tool od_rough  { type: od_turn, insert: "CNMG120408", hand: left, nose_rad: 0.8mm, approach: 95deg }
  tool center_3  { type: center_drill, dia: 3.15mm, body_dia: 8mm, angle: 60deg, max_depth: 12mm }
  tool od_groove { type: od_groove, width: 3.0mm, max_depth: 16mm }
}
setup "Op 1" {
  workholding { chuck: hard_3jaw, grip_len: 28mm, jaw_face_z: -214mm }
  datum { z_zero: finished_front_face }
  safety { safe_index: (dia 160mm, z 60mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2800 rpm, jaw_margin: 3mm }
  step "face" { face { tool: od_rough, from_z: 1mm, to_z: 0mm, doc: 0.5mm, speed: 180 m/min, feed: 0.2 mm/rev } }
  step "center" { center_drill { tool: center_3, depth: 5mm, speed: 1400 rpm, feed: 0.08 mm/rev } }
  step "tail" { tailstock { action: engage, center_z: 8mm } }
  step "groove" {
    groove { tool: od_groove, side: od, z_start: -90mm, width: 3mm, to_dia: dia 12mm, peck: 1.5mm, speed: 110 m/min, feed: 0.08 mm/rev }
  }
  step "tail off" { tailstock { action: retract } }
}
"#;

#[test]
fn single_groove_between_centres_gets_a_deflection_check() {
    // One station used to set the span, so the groove sat "on the live centre" with zero deflection.
    let res = compile(TAILSTOCK_GROOVE, "fanuc_lathe");
    assert!(codes(&res).contains(&"CNC-L12"), "{}", res.validation.format_human());
}

/// Ø50 holder stage 15 mm above the tip of a Ø8 cutter, 30 mm down a 100 mm pocket.
const HOLDER_IN_POCKET: &str = r#"clearnc v1
program "T" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (150mm, 150mm, 50mm) }
tools {
  tool em8 { type: flat_end_mill, dia: 8mm, flutes: 3, flute_len: 32mm, reach: 35mm, holder_stages: [(50mm, 15mm)], center_cutting: true }
}
contour pk { rect center: (0mm, 0mm), size: (100mm, 100mm), corner_rad: 6mm }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 8mm, jaw_top_z: -40mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { clearance_z: 2mm, retract_z: 30mm, max_spindle: 10000rpm, cut_direction: climb }
  step "pocket" {
    pocket { tool: em8, boundary: pk, z_top: 0mm, z_bottom: -30mm, step_down: 2mm, step_over: 40%, entry: helix(dia: 6mm, ramp: 2deg), speed: 8000 rpm, feed: 1000 mm/min }
  }
}
"#;

#[test]
fn holder_wider_than_cutter_hits_the_wall_it_runs_along() {
    let res = compile(HOLDER_IN_POCKET, "fanuc_mill");
    assert!(codes(&res).contains(&"CNC-M12"), "{}", res.validation.format_human());
    let slim = compile(&HOLDER_IN_POCKET.replace("(50mm, 15mm)", "(8mm, 15mm)"), "fanuc_mill");
    assert!(!codes(&slim).contains(&"CNC-M12"), "{}", slim.validation.format_human());
}

/// 1 mm chamfer with a Ø3-tip chamfer mill, `tip_offset: 0.1mm` over a step floor at -1.2 mm.
const EDGE_BREAK: &str = r#"clearnc v1
program "T" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (100mm, 100mm, 30mm) }
tools {
  tool em10 { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 26mm, reach: 35mm, center_cutting: true }
  tool ch12 { type: chamfer_mill, dia: 12mm, angle: 90deg, tip_dia: 3mm, reach: 25mm }
}
contour outer { rect center: (0mm, 0mm), size: (80mm, 80mm) }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 8mm, jaw_top_z: -22mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { clearance_z: 30mm, retract_z: 5mm, max_spindle: 10000 rpm, cut_direction: climb }
  step "cut" {
    profile_outside { tool: em10, contour: outer, z_top: 0mm, z_bottom: -1.2mm, step_down: 1.2mm, speed: 8000rpm, feed: 1200mm/min }
  }
  step "chamfer" {
    edge_break { tool: ch12, contour: outer, z_face: 0mm, size: 1mm, floor_z: -1.2mm, tip_offset: 0.1mm, speed: 8000 rpm, feed: 800 mm/min }
  }
}
"#;

#[test]
fn edge_break_uses_tip_offset_and_tool_tip() {
    let res = compile(EDGE_BREAK, "fanuc_mill");
    assert!(res.ok, "{}", res.validation.format_human());
    let nc = gcode(&res);
    let chamfer: Vec<&str> = nc.lines().skip_while(|l| !l.contains("(CH12)")).collect();
    assert!(!chamfer.is_empty(), "{nc}");
    let min_z = chamfer.iter().filter_map(|l| word(l, 'Z')).fold(f64::INFINITY, f64::min);
    let max_x = chamfer.iter().filter_map(|l| word(l, 'X')).fold(0.0_f64, |a, x| a.max(x.abs()));
    // Tip at z_face - size - tip_offset, centre at wall + tip_r + tip_offset * tan(45deg).
    assert!((min_z + 1.1).abs() < 1e-3, "tip Z {min_z}, expected -1.1 (floor is -1.2)");
    assert!((max_x - 41.6).abs() < 1e-3, "centre X {max_x}, expected 41.6 for a 1mm chamfer");
}

/// `max_feed: 0.15 mm/rev` drill fed at 1500 mm/min and 500 rpm (3 mm/rev).
const MILL_FEED_UNITS: &str = r#"clearnc v1
program "T" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (100mm, 100mm, 30mm) }
tools {
  tool d5 { type: twist_drill, dia: 5mm, max_depth: 30mm, max_feed: 0.15 mm/rev }
}
points h { (0mm, 0mm) }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 8mm, jaw_top_z: -22mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { clearance_z: 2mm, retract_z: 30mm, max_spindle: 10000rpm }
  step "drill" {
    drill { tool: d5, at: h, z_top: 0mm, depth: 10mm, speed: 500 rpm, feed: 1500 mm/min }
  }
}
"#;

/// `max_feed: 0.05 mm/rev` groove insert fed at 100 mm/min (about 0.11 mm/rev).
const LATHE_FEED_UNITS: &str = r#"clearnc v1
program "T" {
  flavor:   lathe
  units:    metric
  material: "4140 Alloy Steel" (220 HB)
}
machine { turret: rear_slant, tool_mounting: upright, headstock: left }
stock { form: round_bar, dia: 40mm, stick_out: 216mm }
tools {
  tool od_rough  { type: od_turn, insert: "CNMG120408", hand: left, nose_rad: 0.8mm, approach: 95deg }
  tool center_3  { type: center_drill, dia: 3.15mm, body_dia: 8mm, angle: 60deg, max_depth: 12mm }
  tool od_groove { type: od_groove, width: 3.0mm, max_depth: 16mm, max_feed: 0.05 mm/rev }
}
setup "Op 1" {
  workholding { chuck: hard_3jaw, grip_len: 28mm, jaw_face_z: -214mm }
  datum { z_zero: finished_front_face }
  safety { safe_index: (dia 160mm, z 60mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2800 rpm, jaw_margin: 3mm }
  step "face" { face { tool: od_rough, from_z: 1mm, to_z: 0mm, doc: 0.5mm, speed: 180 m/min, feed: 0.2 mm/rev } }
  step "center" { center_drill { tool: center_3, depth: 5mm, speed: 1400 rpm, feed: 100 mm/min } }
  step "tail" { tailstock { action: engage, center_z: 8mm } }
  step "groove" {
    groove { tool: od_groove, side: od, z_start: -90mm, width: 3mm, to_dia: dia 12mm, peck: 1.5mm, speed: 110 m/min, feed: 100 mm/min }
  }
  step "tail off" { tailstock { action: retract } }
}
"#;

#[test]
fn max_feed_is_checked_across_feed_units() {
    let res = compile(MILL_FEED_UNITS, "fanuc_mill");
    assert!(codes(&res).contains(&"CNC-M13"), "{}", res.validation.format_human());
    let ok = compile(&MILL_FEED_UNITS.replace("feed: 1500 mm/min", "feed: 60 mm/min"), "fanuc_mill");
    assert!(!codes(&ok).contains(&"CNC-M13"), "{}", ok.validation.format_human());

    let res = compile(LATHE_FEED_UNITS, "fanuc_lathe");
    assert!(codes(&res).contains(&"CNC-L16"), "{}", res.validation.format_human());
}

/// Op 1 hex pocket 12 mm deep, Op 2 (flipped) round pocket 10 mm deep over it, 20 mm plate.
const POLYGON_BREAKTHROUGH: &str = r#"clearnc v1
program "T" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (100mm, 100mm, 20mm) }
tools {
  tool em10 { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 26mm, reach: 35mm, center_cutting: true }
}
contour hexpk { polygon center: (0mm, 0mm), sides: 6, across_flats: 40mm }
contour roundpk { circle center: (0mm, 0mm), dia: 30mm }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 4mm, jaw_top_z: -16mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { clearance_z: 30mm, retract_z: 5mm, max_spindle: 10000 rpm, cut_direction: climb }
  step "hex pocket" {
    pocket { tool: em10, boundary: hexpk, z_top: 0mm, z_bottom: -12mm, step_down: 3mm, step_over: 40%, speed: 8000 rpm, feed: 1000 mm/min }
  }
}
setup "Op 2" (axis: -Z) {
  workholding { type: vise, from_setup: 1, flip: "180deg_about_x", parallels_top_z: -20mm, jaw_top_z: -10mm }
  datum { part_thickness: 20mm, x_zero: stock_center, y_zero: stock_center, z_zero: finished_bottom_face }
  safety { clearance_z: 30mm, retract_z: 5mm, max_spindle: 10000 rpm, cut_direction: climb }
  step "round pocket" {
    pocket { tool: em10, boundary: roundpk, z_top: 0mm, z_bottom: -10mm, step_down: 2.5mm, step_over: 40%, speed: 8000 rpm, feed: 1000 mm/min }
  }
}
"#;

#[test]
fn polygon_pockets_are_tracked_for_breakthrough() {
    let res = compile(POLYGON_BREAKTHROUGH, "fanuc_mill");
    assert!(codes(&res).contains(&"CNC-M11"), "{}", res.validation.format_human());
}
