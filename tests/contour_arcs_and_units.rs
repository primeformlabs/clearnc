//! Contour arc and unit regressions: zero-sweep corner arcs on filleted polygons, the `-Z` arc
//! flip that Studio applied by default, arc direction changing with an unrelated fillet, and
//! `dia` values accepted as radii.

use clearnc::{compile_program_full, CompileResult, CompiledGcode};
use serde_json::{json, Value};

fn gcode_text(res: &CompileResult) -> String {
    match res.gcode.as_ref().expect("gcode emitted") {
        CompiledGcode::Single(s) => s.clone(),
        CompiledGcode::Setups(m) => m.values().cloned().collect::<Vec<_>>().join("\n"),
    }
}

fn compile(src: &str) -> CompileResult {
    compile_program_full(src, Some("fanuc_mill"), None, None, Some(false), Some("standard"))
}

/// Studio's path: the JSON entry point the WASM build exports, with no post options sent.
fn compile_like_studio(src: &str) -> Value {
    let out = clearnc::wasm::compile_json(
        json!({"source": src, "optimize_tool_changes": true, "resolution": "standard"})
            .to_string()
            .as_bytes(),
    )
    .expect("compile_json");
    serde_json::from_slice(&out).unwrap()
}

fn word(line: &str, letter: char) -> Option<f64> {
    line.split_whitespace()
        .find_map(|w| w.strip_prefix(letter).and_then(|v| v.parse::<f64>().ok()))
}

/// Every G02/G03 whose end point equals its start point (a full circle on the machine).
fn zero_length_arcs(nc: &str) -> Vec<String> {
    let (mut x, mut y) = (0.0_f64, 0.0_f64);
    let mut out = Vec::new();
    for line in nc.lines() {
        let nx = word(line, 'X').unwrap_or(x);
        let ny = word(line, 'Y').unwrap_or(y);
        let is_arc = line.starts_with("G02") || line.starts_with("G03");
        if is_arc && (nx - x).hypot(ny - y) < 1e-3 {
            out.push(line.to_string());
        }
        x = nx;
        y = ny;
    }
    out
}

const POLYGON: &str = r#"clearnc v1
program "T" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (100mm, 100mm, 30mm) }
tools {
  tool em16 { type: flat_end_mill, dia: 16mm, flutes: 3, flute_len: 26mm, reach: 35mm, center_cutting: true }
}
contour p { polygon center: (0mm, 0mm), sides: SIDES, across_flats: 24mm, corner_rad: 2mm }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 8mm, jaw_top_z: -22mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { clearance_z: 30mm, retract_z: 5mm, max_spindle: 10000rpm, cut_direction: climb }
  step "cut" {
    profile_outside { tool: em16, contour: p, z_top: 0mm, z_bottom: -6mm, step_down: 3mm, speed: 8000rpm, feed: 1200mm/min }
  }
}
"#;

#[test]
fn filleted_regular_polygons_have_no_full_circle_corner_arcs() {
    for sides in ["5", "6", "10"] {
        let res = compile(&POLYGON.replace("SIDES", sides));
        assert!(res.ok, "{sides} sides: {}", res.validation.format_human());
        let bad = zero_length_arcs(&gcode_text(&res));
        assert!(bad.is_empty(), "{sides} sides: zero-length arcs {bad:?}");
    }
}

const FLIPPED_RECT: &str = r#"clearnc v1
program "T" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (100mm, 100mm, 30mm) }
tools {
  tool em10 { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 26mm, reach: 35mm, center_cutting: true }
}
contour p { rect center: (0mm, 0mm), size: (60mm, 50mm), corner_rad: 5mm }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 8mm, jaw_top_z: -22mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { clearance_z: 30mm, retract_z: 5mm, max_spindle: 10000rpm, cut_direction: climb }
  step "cut" {
    profile_outside { tool: em10, contour: p, z_top: 0mm, z_bottom: -6mm, step_down: 3mm, speed: 8000rpm, feed: 1200mm/min }
  }
}
setup "Op 2" (axis: -Z) {
  workholding { type: vise, from_setup: 1, flip: "180deg_about_x", jaw_top_z: -22mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { clearance_z: 30mm, retract_z: 5mm, max_spindle: 10000rpm, cut_direction: climb }
  step "cut" {
    profile_outside { tool: em10, contour: p, z_top: 0mm, z_bottom: -6mm, step_down: 3mm, speed: 8000rpm, feed: 1200mm/min }
  }
}
"#;

#[test]
fn studio_default_does_not_reverse_minus_z_arcs() {
    let res = compile_like_studio(FLIPPED_RECT);
    assert_eq!(res["ok"], true, "{}", res["validation"]);
    assert_eq!(res["gcode_verification"]["ok"], true, "{}", res["gcode_verification"]);
    assert_eq!(res["gcode_verification"]["part_gouges_total"], 0);

    // The shipped sensor bracket: Op 2's outer edge break runs clockwise (climb, outside), so
    // its corner arcs are G02 exactly as the CLI writes them.
    let src = include_str!("../examples/sensor_bracket_mill3.cnc");
    let studio = compile_like_studio(src);
    let nc = studio["gcode"]["setup_2"].as_str().expect("setup_2 gcode");
    let cli = gcode_text(&compile_program_full(src, Some("fanuc_mill"), None, None, Some(true), Some("standard")));
    assert!(nc.contains("G02 X-70.7 Y-37. I0. J8.7"), "Op 2 edge break corner arc reversed:\n{nc}");
    assert!(cli.contains(nc.lines().find(|l| l.contains("X-70.7 Y-37.")).unwrap()));
}

const ARC_CONTOUR: &str = r#"clearnc v1
program "T" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (100mm, 100mm, 30mm) }
tools {
  tool em10 { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 26mm, reach: 35mm, center_cutting: true }
}
contour p {
  start (-25mm, -20mm)START_BLEND
  line to (25mm, -20mm)
  line to (25mm, 10mm)
  arc to (-25mm, 10mm), rad 30mm
  line to (-25mm, -20mm)
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 8mm, jaw_top_z: -22mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { clearance_z: 30mm, retract_z: 5mm, max_spindle: 10000rpm, cut_direction: climb }
  step "cut" {
    profile_outside { tool: em10, contour: p, z_top: 0mm, z_bottom: -3mm, step_down: 3mm, speed: 8000rpm, feed: 1200mm/min }
  }
}
"#;

/// Highest Y the cutter reaches at cutting feed, sampling G02/G03 arcs from their I/J centers.
fn max_cut_y(res: &CompileResult) -> f64 {
    let nc = gcode_text(res);
    let (mut x, mut y, mut mode) = (0.0_f64, 0.0_f64, 0);
    let mut max_y = f64::MIN;
    for line in nc.lines() {
        for g in ["G00", "G01", "G02", "G03"] {
            if line.contains(g) {
                mode = g[1..].parse().unwrap();
            }
        }
        let nx = word(line, 'X').unwrap_or(x);
        let ny = word(line, 'Y').unwrap_or(y);
        if mode == 2 || mode == 3 {
            if let (Some(i), Some(j)) = (word(line, 'I'), word(line, 'J')) {
                let (cx, cy) = (x + i, y + j);
                let r = i.hypot(j);
                let a0 = (y - cy).atan2(x - cx);
                let mut a1 = (ny - cy).atan2(nx - cx);
                if mode == 3 && a1 <= a0 {
                    a1 += std::f64::consts::TAU;
                }
                if mode == 2 && a1 >= a0 {
                    a1 -= std::f64::consts::TAU;
                }
                for k in 0..=64 {
                    let a = a0 + (a1 - a0) * k as f64 / 64.0;
                    max_y = max_y.max(cy + r * a.sin());
                }
            }
        } else if mode == 1 {
            max_y = max_y.max(ny);
        }
        x = nx;
        y = ny;
    }
    max_y
}

#[test]
fn arc_without_direction_does_not_flip_when_a_fillet_is_added() {
    let plain = compile(&ARC_CONTOUR.replace("START_BLEND", ""));
    let filleted = compile(&ARC_CONTOUR.replace("START_BLEND", ", fillet 4mm"));
    assert!(plain.ok && filleted.ok);
    // Counter-clockwise from (25, 10) to (-25, 10) bulges up: the cutter rises well above Y=25.
    let (a, b) = (max_cut_y(&plain), max_cut_y(&filleted));
    assert!(a > 25.0, "plain contour arc should bulge up, max Y {a}");
    assert!(b > 25.0, "fillet at the start flipped the arc: max Y {b} (plain {a})");
}

#[test]
fn dia_value_for_a_radius_is_rejected() {
    let src = POLYGON.replace("SIDES", "4").replace("corner_rad: 2mm", "corner_rad: dia 10mm");
    let res = compile(&src);
    assert!(!res.ok, "dia value accepted as corner radius");
    assert!(
        res.validation.diagnostics.iter().any(|d| d.code == "CNC-U01" && d.message.contains("corner_rad")),
        "{}",
        res.validation.format_human()
    );
    // A plain or rad-tagged radius is still fine.
    let ok = compile(&POLYGON.replace("SIDES", "4").replace("corner_rad: 2mm", "corner_rad: rad 2mm"));
    assert!(ok.ok, "{}", ok.validation.format_human());
}
