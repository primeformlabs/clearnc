use clearnc::expander::expand_program;
use clearnc::gcode_verify::verify_compiled_gcode;
use clearnc::{compile_program_full, parse, CompileResult, CompiledGcode, SimResolution, ValidationReport};
use std::collections::BTreeMap;

fn compile_and_check(src: &str, controller: &str) -> CompileResult {
    compile_program_full(src, Some(controller), None, None, Some(false), Some("standard"))
}

fn tamper_and_verify(
    src: &str,
    controller: &str,
    mut mutate: impl FnMut(&str) -> String,
) -> clearnc::gcode_verify::GcodeVerificationReport {
    let compiled = compile_and_check(src, controller);
    assert!(compiled.ok, "baseline compile failed: {}", compiled.validation.format_human());
    let base_gv = compiled.gcode_verification.as_ref().expect("gcode_verification");
    assert!(
        base_gv.ok && base_gv.part_gouges_total == 0,
        "baseline should have 0 gouges, got: {:#?}",
        base_gv.issues
    );

    let program = parse(src).expect("parse");
    let mut val = ValidationReport::default();
    let expanded = expand_program(&program, &mut val);
    let plan = compiled.motion_plan.as_ref().expect("motion_plan");
    let gcode = compiled.gcode.as_ref().expect("gcode");

    let mutated = match gcode {
        CompiledGcode::Single(s) => CompiledGcode::Single(mutate(s)),
        CompiledGcode::Setups(map) => {
            let mut out = BTreeMap::new();
            for (idx, (k, v)) in map.iter().enumerate() {
                if idx == 0 {
                    out.insert(k.clone(), mutate(v));
                } else {
                    out.insert(k.clone(), v.clone());
                }
            }
            CompiledGcode::Setups(out)
        }
    };

    verify_compiled_gcode(&expanded, plan, &mutated, controller, None, SimResolution::Standard)
}

const MILL3_POCKET_WITH_BOSS: &str = r#"clearnc v1
program "Pocket_Boss_Verifier" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (140mm, 90mm, 26mm) }
tools {
  tool em_10 { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 26mm, reach: 42mm, center_cutting: true }
}
contour pocket_wall {
  rect center: (0mm, 0mm), size: (90mm, 54mm), corner_rad: 4mm
}
contour center_boss {
  circle center: (0mm, 0mm), dia: 24mm
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 5mm, jaw_top_z: -22mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "Rough pocket" {
    pocket {
      tool: em_10
      boundary: pocket_wall
      islands: [center_boss]
      z_top: 0mm
      z_bottom: -10mm
      step_down: 5.0mm
      step_over: 45%
      leave_wall: 0.25mm
      leave_floor: 0.15mm
      speed: 8000 rpm
      feed: 1600 mm/min
      coolant: flood
    }
  }
}
"#;

const MILL3_OUTSIDE_PROFILE: &str = r#"clearnc v1
program "Outside_Profile_Verifier" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (120mm, 80mm, 24mm) }
tools {
  tool em_10 { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 26mm, reach: 42mm, center_cutting: true }
}
contour outer {
  rect center: (0mm, 0mm), size: (80mm, 50mm), corner_rad: 4mm
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 5mm, jaw_top_z: -20mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "Finish outside profile" {
    profile_outside {
      tool: em_10
      contour: outer
      z_top: 0mm
      z_bottom: -10mm
      step_down: 5.0mm
      lead_in: arc(rad: 3mm)
      lead_out: arc(rad: 3mm)
      speed: 8000 rpm
      feed: 1400 mm/min
      coolant: flood
    }
  }
}
"#;

const LATHE_OD_AND_BORE: &str = r#"clearnc v1
program "Lathe_Gouge_Verifier" {
  flavor: lathe
  units: metric
  material: "4140"
}
stock { form: round_bar, dia: 60mm, stick_out: 75mm }
tools {
  tool od_rough  { type: od_turn,     insert: "CNMG120408", hand: right, nose_rad: 0.8mm, approach: 95deg }
  tool od_finish { type: od_turn,     insert: "VNMG160404", hand: right, nose_rad: 0.4mm, approach: 93deg }
  tool drill_16  { type: twist_drill, dia: 16mm, max_depth: 65mm }
  tool bore_bar  { type: id_bore,     min_bore: 14mm, max_reach: 55mm, nose_rad: 0.4mm }
}
profile od_prof (side: od) {
  start dia 30mm, z 0mm
  line  dia 30mm, z -25mm
  line  dia 50mm, z -25mm
  line  dia 50mm, z -55mm
}
profile id_prof (side: id) {
  start dia 28mm, z 0mm
  line  dia 28mm, z -18mm
  line  dia 20mm, z -18mm
  line  dia 20mm, z -38mm
}
setup "Op 1" {
  workholding { type: chuck_3jaw, grip_len: 22mm, jaw_clear_z: -62mm }
  datum { z_zero: front_face }
  safety { max_spindle: 2800 rpm, safe_index: (dia 120mm, z 80mm) }
  step "Rough & finish OD" {
    turn_rough {
      tool: od_rough, profile: od_prof, depth_of_cut: 2.0mm,
      leave_x: 0.4mm, leave_z: 0.15mm, speed: 180 m/min, feed: 0.25 mm/rev, coolant: flood
    }
    turn_finish {
      tool: od_finish, profile: od_prof, speed: 220 m/min, feed: 0.12 mm/rev, coolant: flood
    }
  }
  step "Drill & bore stepped ID" {
    drill {
      tool: drill_16, depth: 42mm, peck: 10mm, speed: 900 rpm, feed: 0.12 mm/rev, coolant: flood
    }
    bore_rough {
      tool: bore_bar, profile: id_prof, depth_of_cut: 1.0mm,
      leave_x: 0.2mm, leave_z: 0.1mm, speed: 150 m/min, feed: 0.15 mm/rev, coolant: flood
    }
  }
}
"#;

#[test]
fn catches_injected_pocket_wall_gouge_with_exact_line_and_coords() {
    let mut injected_line = 0usize;
    let report = tamper_and_verify(MILL3_POCKET_WITH_BOSS, "mitsubishi_m80", |nc| {
        let mut out = Vec::new();
        let mut done = false;
        for (idx, line) in nc.lines().enumerate() {
            if !done && line.contains("X39.75") && !line.trim_start().starts_with('(') {
                injected_line = idx + 1;
                done = true;
                // Push cutter 3.0mm past allowed wall center X39.75 -> X42.75
                let replaced = if line.contains("X39.750") {
                    line.replace("X39.750", "X42.750")
                } else {
                    line.replace("X39.75", "X42.75")
                };
                out.push(replaced);
            } else {
                out.push(line.to_string());
            }
        }
        assert!(done, "expected to find X39.75 wall cut in baseline G-code:\n{nc}");
        out.join("\n") + "\n"
    });

    assert!(!report.ok);
    assert!(report.part_gouges_total >= 1);
    let wall = report
        .gouges
        .iter()
        .find(|g| g.rule == "part_gouge_pocket_wall")
        .expect("expected part_gouge_pocket_wall finding");
    assert_eq!(wall.gcode_line, injected_line);
    assert!(
        (wall.depth_mm - 3.0).abs() < 0.2,
        "expected ~3.0mm gouge depth, got {:.3}",
        wall.depth_mm
    );
    assert!(wall.position_xyz[0] > 42.0);
    assert!(report.issues.iter().any(|i| i.code == "CNC-GC06"));
}

#[test]
fn catches_injected_island_boss_gouge() {
    let report = tamper_and_verify(MILL3_POCKET_WITH_BOSS, "mitsubishi_m80", |nc| {
        let mut out = Vec::new();
        let mut injected = false;
        for line in nc.lines() {
            out.push(line.to_string());
            // Right after plunging to first cutting depth (Z-4.925), slice straight through center (0,0) boss!
            if !injected && line.contains("Z-") && !line.contains("G00") && !line.trim_start().starts_with('(') {
                out.push("G01 X0.000 Y0.000 F1600".to_string());
                injected = true;
            }
        }
        assert!(injected, "failed to inject boss cut:\n{nc}");
        out.join("\n") + "\n"
    });

    assert!(!report.ok);
    let island = report
        .gouges
        .iter()
        .find(|g| g.rule == "part_gouge_island")
        .expect("expected part_gouge_island finding");
    assert!(
        island.depth_mm > 15.0,
        "cutting through Ø24 boss center should report >15mm gouge, got {}",
        island.depth_mm
    );
}

#[test]
fn catches_injected_pocket_floor_overcut() {
    let report = tamper_and_verify(MILL3_POCKET_WITH_BOSS, "mitsubishi_m80", |nc| {
        // Pocket z_bottom = -10.0, leave_floor = 0.15 -> min Z = -9.85. Push Z-9.85 down to Z-11.200!
        if nc.contains("Z-9.850") {
            nc.replacen("Z-9.850", "Z-11.200", 1)
        } else {
            assert!(nc.contains("Z-9.85"), "expected Z-9.85 floor pass in baseline G-code:\n{nc}");
            nc.replacen("Z-9.85", "Z-11.200", 1)
        }
    });

    assert!(!report.ok);
    let floor = report
        .gouges
        .iter()
        .find(|g| g.rule == "part_gouge_floor")
        .expect("expected part_gouge_floor finding");
    assert!(
        (floor.depth_mm - 1.35).abs() < 0.05,
        "expected ~1.35mm floor overcut, got {:.3}",
        floor.depth_mm
    );
}

#[test]
fn catches_injected_outside_profile_gouge() {
    let report = tamper_and_verify(MILL3_OUTSIDE_PROFILE, "mitsubishi_m80", |nc| {
        // Outer rect is 80x50 (±40, ±25), tool R=5 -> center runs at X±45, Y±30.
        // Pull the X+45 wall pass inward to X42.5 (2.5mm gouge into the part wall).
        assert!(nc.contains("G01 Y-21."), "expected G01 Y-21. wall pass in outside profile:\n{nc}");
        nc.replacen("G01 Y-21.", "G01 X42.5 Y-21.", 1)
    });

    assert!(!report.ok);
    let prof = report
        .gouges
        .iter()
        .find(|g| g.rule == "part_gouge_profile_outside")
        .expect("expected part_gouge_profile_outside finding");
    assert!(
        (prof.depth_mm - 2.5).abs() < 0.15,
        "expected ~2.5mm outside profile gouge, got {:.3}",
        prof.depth_mm
    );
}

#[test]
fn catches_injected_lathe_od_and_stepped_id_bore_gouges() {
    // 1. Inject OD gouge: pull OD Ø50 finish pass inward to Ø46 (2.0mm radial gouge)
    let od_report = tamper_and_verify(LATHE_OD_AND_BORE, "syntec_22ta", |nc| {
        assert!(nc.contains("G03 X50. Z-25.4 R0.4"), "expected G03 X50. OD finish:\n{nc}");
        nc.replacen("G03 X50. Z-25.4 R0.4\nG01 Z-55.4", "G01 X46. Z-25.4\nG01 Z-55.4", 1)
    });
    assert!(!od_report.ok);
    assert!(
        od_report.gouges.iter().any(|g| g.rule == "part_gouge_od_turn" || g.rule == "part_gouge_od_finish"),
        "expected part_gouge_od_turn/finish, got: {:#?}",
        od_report.gouges
    );

    // 2. Inject ID stepped-bore gouge: push bore roughing past Z-18 step -> Z-24.0!
    let id_report = tamper_and_verify(LATHE_OD_AND_BORE, "syntec_22ta", |nc| {
        assert!(nc.contains("G01 Z-18. F0.15"), "expected G01 Z-18. stepped bore stop:\n{nc}");
        nc.replacen("G01 Z-18. F0.15", "G01 Z-24. F0.15", 1)
    });
    assert!(!id_report.ok);
    assert!(
        id_report.gouges.iter().any(|g| g.rule == "part_gouge_id_bore"),
        "expected part_gouge_id_bore, got: {:#?}",
        id_report.gouges
    );
}

#[test]
fn catches_known_concave_l_shape_pocket_inner_ring_gouge() {
    // Documents & proves CNC-GC06 catches concave L-shape inner pocket ring gouging automatically!
    let src = r#"clearnc v1
program "Concave_L_Pocket_Probe" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (120mm, 120mm, 24mm) }
tools {
  tool em_10 { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 26mm, reach: 42mm, center_cutting: true }
}
contour l_pocket {
  polygon points: [
    (-40mm, -40mm),
    ( 40mm, -40mm),
    ( 40mm,   0mm),
    (  0mm,   0mm),
    (  0mm,  40mm),
    (-40mm,  40mm)
  ]
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 5mm, jaw_top_z: -20mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "Rough L pocket" {
    pocket {
      tool: em_10
      boundary: l_pocket
      z_top: 0mm
      z_bottom: -8mm
      step_down: 4.0mm
      step_over: 45%
      leave_wall: 0.25mm
      speed: 8000 rpm
      feed: 1600 mm/min
      coolant: flood
    }
  }
}
"#;
    let res = compile_and_check(src, "mitsubishi_m80");
    assert!(!res.ok, "CNC-GC06 must block compile_program_full ok status on a real part gouge");
    let gv = res.gcode_verification.as_ref().expect("gcode_verification");
    assert!(
        !gv.ok && gv.part_gouges_total > 0,
        "expected CNC-GC06 to catch concave L-shape pocket inner-ring gouge!"
    );
    let wall = gv
        .gouges
        .iter()
        .find(|g| g.rule == "part_gouge_pocket_wall")
        .expect("expected part_gouge_pocket_wall on concave L-pocket");
    assert!(wall.depth_mm > 1.0, "expected >1mm gouge near reflex corner, got {:.3}", wall.depth_mm);
}

#[test]
fn l_bracket_complex_example_compiles_simulates_and_verifies_with_zero_gouges() {
    let src = include_str!("../examples/l_bracket_complex_mill3.cnc");
    for controller in ["mitsubishi_m80", "fanuc_mill", "haas_vf2ss", "mazak_matrix_nexus2"] {
        let res = compile_program_full(
            src,
            Some(controller),
            None,
            None,
            Some(true),
            Some("standard"),
        );
        assert!(
            res.ok,
            "l_bracket_complex_mill3 failed on {controller}: {}",
            res.validation.format_human()
        );
        let sim = res.simulation.as_ref().expect("simulation");
        assert_eq!(sim.collision_count, 0, "crashes on {controller}: {:#?}", sim.collisions);
        let gv = res.gcode_verification.as_ref().expect("gcode_verification");
        assert!(
            gv.ok && gv.part_gouges_total == 0,
            "gcode verification failed on {controller}: {:#?}",
            gv.issues
        );
    }
}
