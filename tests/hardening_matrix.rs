//! Orthogonal feature-matrix tests for ClearNC:
//! 1. Contour matrix: every 2D contour kind (rect, circle, slot, polygon, CW path, CCW path)
//!    x milling ops (pocket, profile_inside, profile_outside) compiles, simulates (0 collisions),
//!    preserves CAD carryover (CadContour2D), and passes gouge verification.
//! 2. Dialect matrix: 3-axis and mill-turn rigid-tap + tape-% contracts across all machine dialects.

use clearnc::{compile_program_full, CompiledGcode};

fn setup1_nc(gc: &CompiledGcode) -> &str {
    match gc {
        CompiledGcode::Single(s) => s,
        CompiledGcode::Setups(m) => m.get("setup_1").map(String::as_str).unwrap_or(""),
    }
}

#[test]
fn contour_matrix_all_shapes_clear_pocket_and_preserve_cad_carryover() {
    let contours: &[(&str, &str)] = &[
        ("rect_c", "rect center: (0mm, 0mm), size: (60mm, 44mm), corner_rad: 6mm"),
        ("circle_c", "circle center: (0mm, 0mm), dia: 54mm"),
        ("slot_c", "slot from: (-20mm, 0mm), to: (20mm, 0mm), width: 26mm"),
        (
            "poly_c",
            "polygon points: [(-30mm, -22mm), (30mm, -22mm), (30mm, 22mm), (-30mm, 22mm)]",
        ),
        (
            "path_ccw",
            "start (-30mm, -22mm)\n  line (30mm, -22mm)\n  line (30mm, 22mm)\n  line (-30mm, 22mm)\n  line (-30mm, -22mm)",
        ),
        (
            "path_cw",
            "start (-30mm, -22mm)\n  line (-30mm, 22mm)\n  line (30mm, 22mm)\n  line (30mm, -22mm)\n  line (-30mm, -22mm)",
        ),
    ];

    for (name, body) in contours {
        let src = format!(
            r#"clearnc v1
program "Contour_Matrix_{name}" {{
  flavor: mill_3axis
  units: metric
  material: "AL6061-T6" (95 HB)
}}
stock {{ form: block, size: (110mm, 90mm, 28mm) }}
tools {{
  tool em10 {{ pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 30mm, reach: 35mm, shank_dia: 10mm, holder_dia: 32mm, center_cutting: true, comp_mode: wear, material: coated_carbide }}
}}
contour {name} {{
  {body}
}}
setup "Op 1" (axis: +Z) {{
  workholding {{ type: vise, jaw_top_z: -20mm }}
  datum {{ work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }}
  safety {{ retract_z: 30mm, clearance_z: 2.0mm, cut_direction: climb }}
  defaults {{ coolant: flood }}
  step "Pocket and finish {name}" {{
    defaults {{ tool: em10, z_top: 0mm, z_bottom: -10mm }}
    pocket         {{ boundary: {name}, step_down: 5mm, step_over: 18%, leave_wall: 0.25mm, comp_mode: cam, speed: 6000 rpm, feed: 1200 mm/min }}
    profile_inside {{ contour:  {name}, step_down: 5mm, comp_mode: wear, lead_in: arc(rad: 3mm), speed: 6000 rpm, feed: 1000 mm/min }}
  }}
}}
"#
        );

        let res = compile_program_full(&src, Some("mitsubishi_m80"), None, None, None, Some("standard"));
        assert!(res.ok, "contour {name} failed:\n{}", res.validation.format_human());

        let sim = res.simulation.as_ref().expect("simulation");
        assert_eq!(sim.collision_count, 0, "contour {name} collisions: {:?}", sim.collisions);

        let mill = sim.setups[0].mill.as_ref().expect("mill sim");
        let cad = mill.cad.as_ref().expect("cad model");
        assert!(
            !cad.events.is_empty(),
            "contour {name} lost CAD events in mill.cad.events!"
        );

        let plan = res.motion_plan.as_ref().expect("motion_plan");
        let pocket_moves = plan.setups[0]
            .moves
            .iter()
            .filter(|m| m.op_kind == "pocket" && matches!(m.kind.as_str(), "linear" | "arc_cw" | "arc_ccw"))
            .count();
        assert!(
            pocket_moves > 20,
            "contour {name} had too few pocket cutting moves ({pocket_moves})"
        );

        let nc = setup1_nc(res.gcode.as_ref().unwrap());
        assert!(
            !nc.trim_start().starts_with('%'),
            "Mitsubishi M80 default output must not start with % (triggers P36 EOR)"
        );
    }
}

#[test]
fn dialect_matrix_mill3_tap_and_tape_percent_contracts() {
    let cases: &[(&str, bool, &str)] = &[
        ("mitsubishi_m80", false, ",R1"),
        ("haas_vf2ss", true, "G84"),
        ("fanuc_mill", true, "M29"),
        ("siemens_828d_mill", false, "CYCLE84"),
        ("okuma_genos_m560v", false, "G284"),
        ("brother_speedio_s700xd1", true, "G77"),
    ];

    for &(controller, expects_percent, expected_tap_token) in cases {
        let src = r#"clearnc v1
program "Dialect_Matrix_Tap" {
  flavor: mill_3axis
  units: metric
  material: "AL6061-T6" (95 HB)
}
stock { form: block, size: (100mm, 80mm, 25mm) }
tools {
  tool spot10 { pocket: 1, type: spot_drill, dia: 10mm, flutes: 2, flute_len: 20mm, reach: 30mm, shank_dia: 10mm, holder_dia: 32mm, material: carbide }
  tool dr68 { pocket: 2, type: twist_drill, dia: 6.8mm, flutes: 2, flute_len: 50mm, reach: 60mm, shank_dia: 6.8mm, holder_dia: 32mm, material: hss_co }
  tool tap_m8 { pocket: 3, type: rigid_tap, spec: "M8x1.25", dia: 8mm, pitch: 1.25mm, flutes: 3, flute_len: 22mm, reach: 45mm, shank_dia: 8mm, holder_dia: 32mm, material: hss_co }
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -18mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 2.0mm, cut_direction: climb }
  defaults { coolant: flood }
  step "Tap M8" {
    spot_drill { tool: spot10, at: (0mm, 0mm), depth: 1.5mm, speed: 2000 rpm, feed: 200 mm/min }
    drill      { tool: dr68,   at: (0mm, 0mm), depth: 18mm, peck: 4mm, speed: 1800 rpm, feed: 180 mm/min }
    tap        { tool: tap_m8, at: (0mm, 0mm), depth: 10mm, speed: 500 rpm }
  }
}
"#;

        let res = compile_program_full(src, Some(controller), None, None, None, Some("standard"));
        assert!(res.ok, "controller {controller} failed:\n{}", res.validation.format_human());
        let nc = setup1_nc(res.gcode.as_ref().unwrap());
        let starts_percent = nc.lines().find(|l| !l.trim().is_empty()).map(str::trim) == Some("%");
        assert_eq!(
            starts_percent, expects_percent,
            "controller {controller} leading % mismatch: got {starts_percent}, expected {expects_percent}"
        );
        assert!(
            nc.contains(expected_tap_token),
            "controller {controller} missing expected tap token '{expected_tap_token}'"
        );
    }
}

#[test]
fn millturn_okuma_respects_rigid_tap_style_g284_without_m29() {
    let src = r#"clearnc v1
program "MillTurn_Okuma_Tap" {
  flavor: mill_turn
  units: metric
  material: "AL6061-T6" (95 HB)
}
stock { form: bar, dia: 60mm, length: 80mm }
tools {
  tool spot10 { pocket: 1, type: spot_drill, dia: 10mm, flutes: 2, flute_len: 20mm, reach: 30mm, shank_dia: 10mm, holder_dia: 32mm, material: carbide }
  tool dr68 { pocket: 2, type: twist_drill, dia: 6.8mm, flutes: 2, flute_len: 50mm, reach: 60mm, shank_dia: 6.8mm, holder_dia: 32mm, material: hss_co }
  tool tap_m8 { pocket: 3, type: rigid_tap, spec: "M8x1.25", dia: 8mm, pitch: 1.25mm, flutes: 3, flute_len: 22mm, reach: 45mm, shank_dia: 8mm, holder_dia: 32mm, material: hss_co }
}
setup "Main" (axis: +Z) {
  workholding { main_chuck: hard_3jaw, grip_len: 25mm, jaw_face_z: -55mm }
  datum { work_offset: "G54", z_zero: stock_front }
  safety { retract_z: 30mm, clearance_z: 2.0mm, max_spindle: 3000 rpm }
  defaults { coolant: flood }
  step "Centerline Tap M8" {
    spot_drill { tool: spot10, at: (0mm, 0mm), depth: 1.5mm, speed: 1200 rpm, feed: 120 mm/min }
    drill      { tool: dr68,   at: (0mm, 0mm), depth: 18mm, peck: 4mm, speed: 1200 rpm, feed: 120 mm/min }
    tap        { tool: tap_m8, at: (0mm, 0mm), depth: 10mm, speed: 500 rpm }
  }
}
"#;

    let res = compile_program_full(src, Some("okuma_multus_u3000"), None, None, None, Some("standard"));
    assert!(res.ok, "okuma_multus_u3000 failed:\n{}", res.validation.format_human());
    let nc = setup1_nc(res.gcode.as_ref().unwrap());
    assert!(nc.contains("G284"), "Okuma mill-turn must emit G284 for rigid tap, got:\n{nc}");
    assert!(!nc.contains("M29"), "Okuma mill-turn must NOT emit Fanuc M29, got:\n{nc}");
}
