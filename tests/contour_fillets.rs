use clearnc::{compile_program, CompiledGcode};

fn extract_gcode_text(gcode: &Option<CompiledGcode>) -> String {
    match gcode.as_ref().expect("compiled gcode") {
        CompiledGcode::Single(s) => s.clone(),
        CompiledGcode::Setups(m) => m.values().cloned().collect::<Vec<_>>().join("\n"),
    }
}

fn has_arc_gcode(gcode: &str) -> bool {
    gcode
        .lines()
        .any(|l| l.contains("G02") || l.contains("G2 ") || l.contains("G03") || l.contains("G3 "))
}

#[test]
fn freeform_contour_inline_fillet_and_chamfer_emit_true_arcs_and_verify_cleanly() {
    let src = r#"
clearnc v1

program "Bracket_Inline_Fillets" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6"
}

stock {
  form: block
  size: (110mm, 80mm, 24mm)
}

tools {
  tool em10 { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 26mm, reach: 35mm }
}

contour custom_bracket {
  start (-40mm, -25mm),  fillet 6mm
  line to (40mm, -25mm), fillet 8mm
  line to (40mm,  10mm), chamfer 4mm
  line to (15mm,  25mm), fillet rad 5mm
  line to (-40mm, 25mm), fillet 6mm
  line to (-40mm, -25mm)
}

setup "Op 1" (axis: +Z) {
  workholding {
    type:      vise
    grip_z:    8mm
    jaw_top_z: -16mm
  }
  datum {
    x_zero: stock_center
    y_zero: stock_center
    z_zero: finished_top_face
  }
  safety {
    clearance_z: 30mm
    retract_z:   5mm
    max_spindle: 10000rpm
  }

  step "Profile custom filleted bracket" {
    profile_outside {
      tool:      em10
      contour:   custom_bracket
      z_top:     0mm
      z_bottom:  -12mm
      step_down: 4mm
      speed:     8000rpm
      feed:      1200mm/min
      coolant:   flood
    }
  }
}
"#;

    let res = compile_program(src, Some("mitsubishi_m80"), None, Some(1001));
    assert!(res.ok, "Compile failed: {:?}", res.validation.diagnostics);
    assert_eq!(res.validation.error_count(), 0);
    let gcode = extract_gcode_text(&res.gcode);
    assert!(
        has_arc_gcode(&gcode),
        "Filleted freeform milling contour must emit true G02/G03 arcs in G-code"
    );
    if let Some(sim) = &res.simulation {
        assert_eq!(sim.collisions.len(), 0, "Expected 0 simulation collisions");
    }
    if let Some(gv) = &res.gcode_verification {
        assert!(gv.ok, "G-code verification failed: {:?}", gv.issues);
    }
}

#[test]
fn regular_hex_polygon_and_l_polygon_with_corner_rad_emit_true_arcs() {
    let src = r#"
clearnc v1

program "Polygon_Corner_Rad_Pockets" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6"
}

stock {
  form: block
  size: (160mm, 100mm, 25mm)
}

tools {
  tool em8 { type: flat_end_mill, dia: 8mm, flutes: 3, flute_len: 22mm, reach: 32mm }
}

contour hex_pocket {
  polygon center: (-40mm, 0mm), sides: 6, across_flats: 36mm, corner_rad: 5mm
}

contour l_pocket {
  polygon points: [(10mm, -25mm), (65mm, -25mm), (65mm, -5mm), (35mm, -5mm), (35mm, 25mm), (10mm, 25mm)],
          corner_rad: 5mm
}

setup "Op 1" (axis: +Z) {
  workholding {
    type:      vise
    grip_z:    8mm
    jaw_top_z: -16mm
  }
  datum {
    x_zero: stock_center
    y_zero: stock_center
    z_zero: finished_top_face
  }
  safety {
    clearance_z: 30mm
    retract_z:   5mm
    max_spindle: 10000rpm
  }

  step "Pocket filleted hex" {
    pocket {
      tool:      em8
      boundary:  hex_pocket
      z_top:     0mm
      z_bottom:  -8mm
      step_down: 4mm
      step_over: 45%
      speed:     9000rpm
      feed:      1100mm/min
      coolant:   flood
    }
  }

  step "Pocket filleted L-shape" {
    pocket {
      tool:      em8
      boundary:  l_pocket
      z_top:     0mm
      z_bottom:  -8mm
      step_down: 4mm
      step_over: 45%
      speed:     9000rpm
      feed:      1100mm/min
      coolant:   flood
    }
  }
}
"#;

    let res = compile_program(src, Some("mitsubishi_m80"), None, Some(1001));
    assert!(res.ok, "Compile failed: {:?}", res.validation.diagnostics);
    assert_eq!(res.validation.error_count(), 0);
    let gcode = extract_gcode_text(&res.gcode);
    assert!(
        has_arc_gcode(&gcode),
        "Polygons with corner_rad must emit true G02/G03 arcs"
    );
    if let Some(gv) = &res.gcode_verification {
        assert!(gv.ok, "G-code verification failed: {:?}", gv.issues);
    }
}

#[test]
fn oversized_contour_fillet_emits_clear_cnc_g01_error() {
    let src = r#"
clearnc v1

program "Oversized_Fillet_Error" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6"
}

stock {
  form: block
  size: (100mm, 80mm, 20mm)
}

tools {
  tool em8 { type: flat_end_mill, dia: 8mm, flutes: 3, flute_len: 22mm, reach: 30mm }
}

contour bad_rect {
  start (-10mm, -10mm), fillet 15mm
  line to (10mm, -10mm), fillet 15mm
  line to (10mm, 10mm)
  line to (-10mm, 10mm)
  line to (-10mm, -10mm)
}

setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 8mm, jaw_top_z: -12mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { clearance_z: 30mm, retract_z: 5mm, max_spindle: 10000rpm }
  step "Cut" {
    profile_outside {
      tool: em8, contour: bad_rect, z_top: 0mm, z_bottom: -6mm, step_down: 3mm, speed: 8000rpm, feed: 1000mm/min
    }
  }
}
"#;

    let res = compile_program(src, Some("mitsubishi_m80"), None, Some(1001));
    assert!(!res.ok, "Oversized overlapping fillets must fail validation");
    assert!(
        res.validation
            .diagnostics
            .iter()
            .any(|d| d.code == "CNC-G01" && d.rule == "contour_fillet_too_large"),
        "Expected CNC-G01 contour_fillet_too_large, got: {:?}",
        res.validation.diagnostics
    );
}
