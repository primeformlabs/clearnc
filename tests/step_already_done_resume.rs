use clearnc::{compile_program_full, format_program, parse, CompiledGcode};

fn setup_nc<'a>(gcode: &'a CompiledGcode, key: &str) -> &'a str {
    match gcode {
        CompiledGcode::Setups(map) => map
            .get(key)
            .map(String::as_str)
            .unwrap_or_else(|| panic!("missing G-code key '{key}'")),
        CompiledGcode::Single(s) => s.as_str(),
    }
}

#[test]
fn already_done_steps_skip_gcode_while_preserving_stock_datums_and_op2_carryover() {
    let src = r#"
clearnc v1

program "ResumeAfterDrill_StatePreserving" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
  author:   engineer
}

params {
  drilled_done = true
}

stock {
  form: block
  size: (120mm, 100mm, 60mm)
}

tools {
  tool fm50   { pocket: 1, type: face_mill,     dia: 50mm, flutes: 5, reach: 45mm }
  tool em12   { pocket: 2, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 35mm, reach: 45mm, center_cutting: true }
  tool dr8    { pocket: 3, type: twist_drill,   dia: 8.0mm, max_depth: 45mm, reach: 55mm }
  tool slot8  { pocket: 4, type: flat_end_mill, dia: 8.0mm, flutes: 3, flute_len: 25mm, reach: 35mm, center_cutting: true }
}

safety {
  retract_z: 35mm
  clearance_z: 2.0mm
  cut_direction: climb
}

contour outer_part {
  rect center: (0mm, 0mm), size: (110mm, 90mm), corner_rad: 6mm
}

contour center_slot {
  rect center: (0mm, 0mm), size: (30mm, 12mm), corner_rad: 6mm
}

points pilot_holes {
  (0mm, 0mm)
}

setup "Op 1 - Top (+Z)" (axis: +Z) {
  workholding {
    type: vise
    jaw_top_z: -42mm
  }
  datum {
    work_offset: "G54"
    x_zero: stock_center
    y_zero: stock_center
    z_zero: finished_top_face
  }
  defaults { coolant: flood }

  step "Face Top 6mm" (already_done: true) {
    face_mill { tool: fm50, from_z: 6.0mm, to_z: 0.0mm, step_down: 2.0mm, step_over: 60%, speed: 2500 rpm, feed: 900 mm/min }
  }

  step "Outer Profile Datum" (skip: true) {
    profile_outside { tool: em12, contour: outer_part, z_top: 0mm, z_bottom: -18mm, step_down: 6mm, datum_tag: "D_OUTER", speed: 5000 rpm, feed: 1000 mm/min }
  }

  step "Drill Slot Pilot" (already_done: drilled_done) {
    drill { tool: dr8, at: pilot_holes, z_top: 0mm, depth: 15mm, peck: 5mm, speed: 3000 rpm, feed: 300 mm/min }
  }

  step "Resume Here: Finish Slot Pocket" {
    pocket         { tool: slot8, boundary: center_slot, z_top: 0mm, z_bottom: -12mm, step_down: 4mm, step_over: 35%, entry: helix(dia: 2mm, ramp: 2deg), leave_wall: 0.2mm, speed: 6000 rpm, feed: 800 mm/min }
    profile_inside { tool: slot8, contour: center_slot, z_top: 0mm, z_bottom: -12mm, step_down: 6mm, speed: 6000 rpm, feed: 600 mm/min }
  }
}

setup "Op 2 - Side (+Y) linked to skipped Op 1 datums & face" (axis: +Y) {
  workholding {
    type: vise
    from_setup: 1
    flip: "stand_back_up"
    jaw_top_z: -70mm
  }
  datum {
    work_offset: "G55"
    xy_from_datum: "D_OUTER"
    x_zero: part_left
    y_zero: part_front
    z_zero: finished_top_face
  }
  defaults { coolant: flood }

  step "Skim Back Face" {
    face_mill { tool: fm50, from_z: 2.0mm, to_z: 0.0mm, step_down: 1.0mm, step_over: 60%, speed: 2500 rpm, feed: 900 mm/min }
  }
}
"#;

    // Verify pretty-printer round-trip preserves `already_done:` cleanly.
    let ast = parse(src).expect("parse should succeed");
    let formatted = format_program(&ast);
    assert!(
        formatted.contains("already_done: true"),
        "pretty printer should preserve already_done option:\n{formatted}"
    );

    for (controller, opt_tools) in [
        ("mitsubishi_m80", false),
        ("mitsubishi_m80", true),
        ("siemens_828d_mill", false),
    ] {
        let compiled = compile_program_full(
            src,
            Some(controller),
            None,
            None,
            Some(opt_tools),
            Some("standard"),
        );
        assert!(
            compiled.ok,
            "[{controller} opt={opt_tools}] compile failed: {:?}",
            compiled.validation.diagnostics
        );

        let sim = compiled.simulation.as_ref().expect("simulation present");
        assert!(
            sim.ok && sim.collision_count == 0,
            "[{controller}] expected 0 sim collisions, got: {:?}",
            sim.collisions
        );

        // Op 1 G-code must NOT contain skipped tools/cycles, and MUST start cleanly with T04!
        let gc = compiled.gcode.as_ref().expect("gcode present");
        let nc1 = setup_nc(gc, "setup_1");
        assert!(
            nc1.contains("SKIPPED - ALREADY DONE: STEP 1")
                && nc1.contains("SKIPPED - ALREADY DONE: STEP 2")
                && nc1.contains("SKIPPED - ALREADY DONE: STEP 3"),
            "[{controller}] Op 1 G-code missing skipped step comments:\n{nc1}"
        );
        assert!(
            !nc1.contains("T01 M06") && !nc1.contains("T03 M06") && !nc1.contains("G83"),
            "[{controller}] Op 1 G-code leaked skipped face_mill or drill blocks:\n{nc1}"
        );
        if controller == "siemens_828d_mill" {
            assert!(nc1.contains("T4 M6"), "[{controller}] Op 1 should load T4 for resumed step:\n{nc1}");
        } else {
            assert!(nc1.contains("T04 M06"), "[{controller}] Op 1 should load T04 for resumed step:\n{nc1}");
            assert!(nc1.contains("G43") && nc1.contains("H04"), "[{controller}] Op 1 should apply H04:\n{nc1}");
        }

        // Op 1 simulation segments must ONLY contain Step 4 (no skipped Steps 1..3 segments)
        assert!(
            sim.setups[0]
                .segments
                .iter()
                .all(|seg| seg.step_index == 4 || seg.op_kind == "setup_end"),
            "[{controller}] Op 1 segments should only contain resumed Step 4"
        );

        // Op 2 must still inherit Op 1's skipped 6.0mm facing & D_OUTER datum cleanly:
        // Raw Op 1 Z = 60mm minus 6mm faced = 54mm -> in Op 2 (G55 y_zero: part_front),
        // stock_min.Y = 0.0 and stock_max.Y = 54.0!
        let m2 = sim.setups[1].mill.as_ref().expect("Op 2 mill sim");
        assert!(
            (m2.stock_min[1] - 0.0).abs() <= 0.05 && (m2.stock_max[1] - 54.0).abs() <= 0.05,
            "[{controller}] Op 2 must carry skipped Op 1 6mm facing: got Y=[{:.2}, {:.2}]",
            m2.stock_min[1],
            m2.stock_max[1]
        );

        // Independent G-code verification must pass with 0 collisions, 0 divergences!
        let gv = compiled
            .gcode_verification
            .as_ref()
            .expect("gcode_verification present");
        assert!(
            gv.ok && gv.sim_collisions_total == 0,
            "[{controller}] gcode_verification failed: {:?}",
            gv.issues
        );
    }
}

#[test]
fn same_tool_resume_after_already_done_step_reemits_fresh_tool_call_and_spindle() {
    let src = r#"
clearnc v1

program "SameToolResume" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
  author:   engineer
}

stock {
  form: block
  size: (100mm, 80mm, 25mm)
}

tools {
  tool em12 { pocket: 2, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 30mm, reach: 40mm, center_cutting: true }
}

safety {
  retract_z: 30mm
  clearance_z: 2mm
  cut_direction: climb
}

contour pkt {
  rect center: (0mm, 0mm), size: (40mm, 30mm), corner_rad: 8mm
}

setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -20mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  defaults { coolant: flood }

  step "Rough Pocket Already Done" (already_done: true) {
    pocket { tool: em12, boundary: pkt, z_top: 0mm, z_bottom: -8mm, step_down: 4mm, step_over: 45%, entry: helix(dia: 6mm, ramp: 2deg), leave_wall: 0.3mm, speed: 6000 rpm, feed: 1000 mm/min }
  }

  step "Resume Same Tool: Finish Wall" {
    profile_inside { tool: em12, contour: pkt, z_top: 0mm, z_bottom: -8mm, step_down: 8mm, speed: 6000 rpm, feed: 700 mm/min }
  }
}
"#;

    let compiled = compile_program_full(src, Some("mitsubishi_m80"), None, None, Some(false), Some("standard"));
    assert!(compiled.ok, "compile failed: {:?}", compiled.validation.diagnostics);
    let nc = setup_nc(compiled.gcode.as_ref().expect("gcode"), "setup_1");
    assert!(nc.contains("SKIPPED - ALREADY DONE: STEP 1"), "missing skip comment:\n{nc}");
    assert!(
        nc.contains("T02 M06") && nc.contains("G43") && nc.contains("H02") && nc.contains("M03"),
        "resumed same-tool step MUST emit a fresh T02 M06 + G43 H02 + M03:\n{nc}"
    );
    let gv = compiled.gcode_verification.as_ref().expect("gcode_verification");
    assert!(gv.ok && gv.sim_collisions_total == 0, "gcode_verify failed: {:?}", gv.issues);
}
