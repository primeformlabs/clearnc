use clearnc::compile_program_full;

fn side_pocket_program(include_op1_back_step: bool) -> String {
    let op1_step_block = if include_op1_back_step {
        r#"
  step "Cut 25mm wide back-side step on +Y (Z=0..-35mm)" {
    pocket {
      tool: em12
      boundary: back_step_trim
      z_top: 0mm
      z_bottom: -35mm
      step_down: 5mm
      step_over: 45%
      entry: ramp(angle: 3deg)
      speed: 5500 rpm
      feed: 1100 mm/min
    }
  }
"#
    } else {
        ""
    };

    format!(
        r#"
clearnc v1

program "Unified3DIPW_SideAirCutTrim" {{
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
  author:   engineer
}}

stock {{
  form: block
  size: (120mm, 80mm, 80mm)
}}

tools {{
  tool fm50 {{ pocket: 1, type: face_mill,     dia: 50mm, flutes: 5, reach: 45mm }}
  tool em12 {{ pocket: 2, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 42mm, reach: 48mm, center_cutting: true }}
}}

safety {{
  retract_z: 35mm
  clearance_z: 2.0mm
  cut_direction: climb
}}

// Removes Y in [+15, +42] (25mm deep from +Y back face!) down to Z=-35mm (pz in [+5, +40]).
contour back_step_trim {{
  rect center: (0mm, 28.5mm), size: (124mm, 27mm)
}}

// In Op 2 (+Y via stand_back_up: sx = px, sy = -pz, sz = py - 40):
// Op 1's back_step_trim removed sz in [-25, 0] across sy in [-40, -5], sx in [-60, +60]!
// This Op 2 pocket sits inside sy in [-35, -11], sx in [-30, +30] from z_top=0 down to z_bottom=-35mm:
//   - Upper levels Z = -5, -10, -15, -20 are 100% pure air already carved by Op 1!
//   - Lower levels Z = -25, -30, -35 cut real solid metal below the step!
contour op2_deep_pocket {{
  rect center: (0mm, -23mm), size: (60mm, 24mm), corner_rad: 7mm
}}

setup "Op 1 - Top (+Z)" (axis: +Z) {{
  workholding {{
    type: vise
    jaw_top_z: -55mm
  }}
  datum {{
    work_offset: "G54"
    x_zero: stock_center
    y_zero: stock_center
    z_zero: stock_top
  }}
  defaults {{ coolant: flood }}

  step "Skim top" {{
    face_mill {{ tool: fm50, from_z: 0mm, to_z: -1mm, step_down: 1mm, step_over: 60%, speed: 3000 rpm, feed: 1000 mm/min }}
  }}
  {op1_step_block}
}}

setup "Op 2 - Back (+Y)" (axis: +Y) {{
  workholding {{
    type: vise
    from_setup: 1
    flip: "stand_back_up"
    jaw_top_z: -55mm
  }}
  datum {{
    work_offset: "G55"
    x_zero: stock_center
    y_zero: stock_center
    z_zero: stock_top
  }}
  defaults {{ coolant: flood }}

  step "Pocket deep into Back face (upper 20mm already cleared by Op 1)" {{
    pocket {{
      tool: em12
      boundary: op2_deep_pocket
      z_top: 0mm
      z_bottom: -35mm
      step_down: 5mm
      step_over: 45%
      entry: helix(dia: 6mm, ramp: 2deg)
      speed: 5500 rpm
      feed: 1100 mm/min
    }}
  }}
}}
"#
    )
}

#[test]
fn side_rotated_op2_pocket_skips_upper_z_levels_cleared_by_op1_via_unified_3d_ipw() {
    let baseline = compile_program_full(
        &side_pocket_program(false),
        Some("mitsubishi_m80"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    assert!(baseline.ok, "baseline failed: {:?}", baseline.validation.diagnostics);

    let trimmed = compile_program_full(
        &side_pocket_program(true),
        Some("mitsubishi_m80"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    assert!(trimmed.ok, "trimmed failed: {:?}", trimmed.validation.diagnostics);

    let sim_base = baseline.simulation.as_ref().expect("baseline sim");
    let sim_trim = trimmed.simulation.as_ref().expect("trimmed sim");
    assert!(
        sim_trim.ok && sim_trim.collision_count == 0,
        "trimmed sim must have 0 collisions, got: {:?}",
        sim_trim.collisions
    );

    // Count Op 2 pocket cutting segments in baseline vs IPW-trimmed
    let base_cuts = sim_base.setups[1]
        .segments
        .iter()
        .filter(|s| s.op_kind == "pocket" && matches!(s.kind.as_str(), "cut" | "arc_cw" | "arc_ccw"))
        .count();
    let trim_cuts = sim_trim.setups[1]
        .segments
        .iter()
        .filter(|s| s.op_kind == "pocket" && matches!(s.kind.as_str(), "cut" | "arc_cw" | "arc_ccw"))
        .count();
    assert!(
        trim_cuts > 0 && trim_cuts < (base_cuts * 70) / 100,
        "Unified 3D IPW should skip >=30% of pure-air upper Z-level cuts in Op 2 pocket (baseline={base_cuts}, trimmed={trim_cuts})"
    );

    // Verify Op 2 final pocket floor at Z=-35mm is STILL cleanly carved (zero unmachined solid at Z=-33mm!)
    let v2 = sim_trim.setups[1]
        .mill
        .as_ref()
        .and_then(|m| m.volumetric_mesh.as_ref())
        .expect("Op 2 volumetric mesh");
    assert!(
        !v2.is_solid_at(0.0, -23.0, -33.0),
        "Op 2 pocket floor must still be carved down to Z=-35mm"
    );
    assert!(
        v2.is_solid_at(0.0, -23.0, -39.0),
        "Solid material below Op 2 pocket floor must remain intact"
    );

    // Verify independent G-code replay verification & zero dimensional gouges!
    let gv = trimmed
        .gcode_verification
        .as_ref()
        .expect("gcode_verification present");
    assert!(
        gv.ok && gv.sim_collisions_total == 0 && gv.part_gouges_total == 0,
        "gcode_verification failed on 3D IPW trimmed Op 2: {:?}",
        gv.issues
    );
}
