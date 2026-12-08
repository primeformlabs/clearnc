//! Wave 1 Global CNC Controllers & Machines Integration + `CNC-GC06` Gouge Verification Suite.
//!
//! - Validates every registered `builtin_machines()` profile across all 4 flavors.
//! - Compiles, simulates, and independently verifies (0 errors, 0 crashes, 0 gouges)
//!   ALL registered machines dynamically.
//! - Verifies controller-native dialect syntax across Wave 1 dialects (Siemens SINUMERIK
//!   3-axis & turning, Haas NGC 3-axis / 5-axis / lathe, Syntec 21MA).
//! - Verifies `CNC-GC06` finished-part gouge detection across ISO, Haas NGC, Syntec,
//!   and Siemens `.mpf` G-code (both compiled dynamically and direct `.mpf` replay).

use std::collections::{BTreeMap, HashSet};
use std::path::PathBuf;

use clearnc::expander::expand_program;
use clearnc::gcode_verify::verify_compiled_gcode;
use clearnc::gouge_verify::verify_finished_part_gouges;
use clearnc::{
    builtin_machines, compile_program_full, parse, resolve_machine_for_flavor,
    validate_machine_profile, CompiledGcode, ControllerDialect, SimResolution, ValidationReport,
};

fn flatten_gcode(gc: &CompiledGcode) -> String {
    match gc {
        CompiledGcode::Single(s) => s.clone(),
        CompiledGcode::Setups(map) => map.values().cloned().collect::<Vec<_>>().join("\n"),
    }
}

fn tamper_and_verify(
    src: &str,
    controller: &str,
    mut mutate: impl FnMut(&str) -> String,
) -> clearnc::gcode_verify::GcodeVerificationReport {
    let compiled = compile_program_full(src, Some(controller), None, None, Some(false), Some("standard"));
    assert!(
        compiled.ok,
        "baseline compile failed on {controller}: {}",
        compiled.validation.format_human()
    );
    let base_gv = compiled.gcode_verification.as_ref().expect("gcode_verification");
    assert!(
        base_gv.ok && base_gv.part_gouges_total == 0,
        "baseline on {controller} should have 0 errors and 0 gouges, got: {:#?}",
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
program "Wave1_Pocket_Boss" {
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
program "Wave1_Outside_Profile" {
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
program "Wave1_Lathe_Gouge" {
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

const HAAS_5AXIS_RTCP_BC: &str = r#"clearnc v1
program "Wave1_Haas_5Ax_TCPC" {
  flavor: mill_5axis
  units: metric
  material: "6061-T6"
}
machine {
  kinematics:           trunnion_bc
  a_limits:             -30deg..30deg
  b_limits:             -35deg..110deg
  c_limits:             -360deg..360deg
  clearance_sphere_rad: 135mm
}
stock { form: block, size: (90mm, 90mm, 50mm) }
tools {
  tool bm8 { type: ball_end_mill, dia: 8mm, flutes: 2, flute_len: 18mm, reach: 40mm, shank_dia: 8mm, holder_dia: 32mm, holder_len: 42mm, gauge_len: 92mm, center_cutting: true }
}
setup "Op 1" (axis: +Z) {
  workholding { type: five_axis_vise, grip_z: -42mm, vise_top_z: -42mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 2mm, clearance_sphere_rad: 135mm, cut_direction: climb }
  step "Simultaneous 5-Axis Blend" {
    sampled_5axis {
      tool:      bm8
      rtcp:      true
      feed_mode: inverse_time
      speed:     10000 rpm
      feed:      800 mm/min
      coolant:   flood
      moves: [
        rapid(x: -25mm, y: 0mm, z: 20mm, b: 0deg,  c: 0deg),
        line (x: -25mm, y: 0mm, z: -2mm, b: 15deg, c: 0deg,  feed: 600 mm/min),
        line (x: 0mm,   y: 0mm, z: -2mm, b: 20deg, c: 45deg, feed: 800 mm/min),
        line (x: 25mm,  y: 0mm, z: -2mm, b: 15deg, c: 90deg, feed: 800 mm/min)
      ]
    }
  }
}
"#;

#[test]
fn all_builtin_machines_pass_validation_and_file_extensions() {
    let machines = builtin_machines();
    assert!(
        machines.len() >= 18,
        "Expected at least 18 built-in machines, found {}",
        machines.len()
    );

    let mut ids = HashSet::new();
    let mut flavors = HashSet::new();
    for m in &machines {
        assert!(ids.insert(m.id.clone()), "Duplicate machine id '{}'", m.id);
        flavors.insert(m.flavor.clone());
        validate_machine_profile(m)
            .unwrap_or_else(|errs| panic!("Machine '{}' failed validation: {:?}", m.id, errs));
        let resolved = resolve_machine_for_flavor(&m.id, &m.flavor)
            .unwrap_or_else(|e| panic!("resolve_machine_for_flavor failed for '{}': {e}", m.id));
        assert_eq!(resolved.id, m.id);
        assert_eq!(
            m.file_extension(),
            m.dialect.file_extension(),
            "Machine '{}' file_extension '{}' disagrees with dialect extension '{}'",
            m.id,
            m.file_extension(),
            m.dialect.file_extension()
        );
    }

    for expected_flavor in ["mill_3axis", "mill_5axis", "lathe", "mill_turn"] {
        assert!(
            flavors.contains(expected_flavor),
            "Missing flavor '{expected_flavor}' in builtin_machines()"
        );
    }
}

#[test]
fn all_builtin_machines_compile_simulate_and_verify_zero_gouges() {
    let ex_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("examples");
    let mill3_src = std::fs::read_to_string(ex_dir.join("sensor_bracket_mill3.cnc")).unwrap();
    let mill5_src = std::fs::read_to_string(ex_dir.join("manifold_5sided_mill5.cnc")).unwrap();
    let lathe_src = std::fs::read_to_string(ex_dir.join("drive_shaft_lathe.cnc")).unwrap();
    let mt_src = std::fs::read_to_string(ex_dir.join("drive_hub_integrex_i200st.cnc")).unwrap();

    for m in builtin_machines() {
        let src = match m.flavor.as_str() {
            "mill_3axis" => &mill3_src,
            "mill_5axis" => &mill5_src,
            "lathe" => &lathe_src,
            "mill_turn" => &mt_src,
            other => panic!("unexpected flavor '{other}' on machine '{}'", m.id),
        };
        let res = compile_program_full(src, Some(&m.id), None, None, Some(true), Some("standard"));
        assert!(
            res.ok,
            "Machine '{}' ({} / {:?}) failed compilation:\n{}",
            m.id,
            m.name,
            m.dialect,
            res.validation.format_human()
        );
        let sim = res.simulation.as_ref().expect("simulation missing");
        assert_eq!(
            sim.collision_count, 0,
            "Machine '{}' had simulation collisions: {:?}",
            m.id, sim.collisions
        );
        let gcv = res.gcode_verification.as_ref().expect("gcode_verification missing");
        assert!(
            gcv.ok && gcv.sim_collisions_total == 0 && gcv.part_gouges_total == 0,
            "Machine '{}' failed verification (ok={}, collisions={}, gouges={}): {:#?}",
            m.id,
            gcv.ok,
            gcv.sim_collisions_total,
            gcv.part_gouges_total,
            gcv.issues
        );
    }
}

#[test]
fn wave1_dialects_emit_native_syntax_across_all_registered_machines() {
    let ex_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("examples");
    let mill3_src = std::fs::read_to_string(ex_dir.join("sensor_bracket_mill3.cnc")).unwrap();
    let mill5_src = std::fs::read_to_string(ex_dir.join("manifold_5sided_mill5.cnc")).unwrap();
    let lathe_src = std::fs::read_to_string(ex_dir.join("drive_shaft_lathe.cnc")).unwrap();

    for m in builtin_machines() {
        match (m.flavor.as_str(), m.dialect) {
            ("mill_3axis", ControllerDialect::Siemens840d) => {
                let res = compile_program_full(&mill3_src, Some(&m.id), None, None, Some(false), Some("standard"));
                assert!(res.ok, "Siemens 3-axis '{}' failed: {}", m.id, res.validation.format_human());
                let nc = flatten_gcode(res.gcode.as_ref().expect("gcode"));
                assert!(nc.contains("%_N_"), "{} must emit Siemens %_N_ header", m.id);
                assert!(nc.contains("G71"), "{} must emit Siemens metric G71", m.id);
                assert!(nc.contains("SUPA"), "{} must emit SUPA safe retract", m.id);
                assert!(nc.contains("D1"), "{} must activate D1 tool edge offset", m.id);
                assert!(nc.contains("; "), "{} must emit semicolon comments", m.id);
                assert!(nc.contains("CYCLE832"), "{} must emit CYCLE832 smoothing", m.id);
                assert!(nc.contains("MCALL CYCLE84("), "{} must emit native MCALL CYCLE84", m.id);
                assert!(!nc.contains("G43 "), "{} must NOT emit Fanuc G43", m.id);
                assert!(!nc.contains("M29 "), "{} must NOT emit Fanuc M29", m.id);
                assert!(!nc.contains("G21"), "{} must NOT emit ISO G21", m.id);
            }
            ("mill_3axis", ControllerDialect::HaasNgc) => {
                let res = compile_program_full(&mill3_src, Some(&m.id), None, None, Some(false), Some("standard"));
                assert!(res.ok, "Haas 3-axis '{}' failed: {}", m.id, res.validation.format_human());
                let nc = flatten_gcode(res.gcode.as_ref().expect("gcode"));
                assert!(nc.contains("G187 P2"), "{} must emit G187 P2 smoothing", m.id);
                assert!(nc.contains("G99 G84"), "{} must emit direct G84 rigid tap", m.id);
                assert!(!nc.contains("M29 "), "{} must NOT emit M29 before G84", m.id);
            }
            ("mill_3axis", ControllerDialect::SyntecMill) => {
                let res = compile_program_full(&mill3_src, Some(&m.id), None, None, Some(false), Some("standard"));
                assert!(res.ok, "Syntec 21MA '{}' failed: {}", m.id, res.validation.format_human());
                let nc = flatten_gcode(res.gcode.as_ref().expect("gcode"));
                assert!(
                    nc.contains("G05.1 Q1") || nc.contains("G05 P10000"),
                    "{} must emit Syntec HSHP smoothing",
                    m.id
                );
                assert!(nc.contains("M29 S"), "{} must emit standalone M29 sync before G84", m.id);
                assert!(nc.contains("G99 G84"), "{} must emit G99 G84 rigid tap", m.id);
            }
            ("mill_5axis", ControllerDialect::HaasNgc) => {
                let res = compile_program_full(&mill5_src, Some(&m.id), None, None, Some(false), Some("standard"));
                assert!(res.ok, "Haas 5-axis '{}' failed: {}", m.id, res.validation.format_human());
                let nc = flatten_gcode(res.gcode.as_ref().expect("gcode"));
                assert!(nc.contains("G254"), "{} must emit G254 DWO", m.id);
                assert!(nc.contains("G255"), "{} must emit G255 DWO cancel", m.id);
                assert!(nc.contains("G53 G00 Z0."), "{} must emit G53 G00 Z0. safe home", m.id);
                assert!(nc.contains("G187"), "{} must emit G187 smoothing", m.id);
                assert!(!nc.contains("M29 "), "{} must NOT emit M29 before G84", m.id);
                // Critical #132/#133 safety invariant: never nest G52 inside active G254 DWO
                let mut dwo_on = false;
                for line in nc.lines() {
                    let code = line.split('(').next().unwrap_or("");
                    if code.contains("G254") {
                        dwo_on = true;
                    }
                    if dwo_on {
                        assert!(
                            !code.contains("G52"),
                            "{} must NEVER emit G52 while G254 DWO is active: {line}",
                            m.id
                        );
                    }
                    if code.contains("G255") {
                        dwo_on = false;
                    }
                }
                // Simultaneous 5-axis TCPC check (G234 H.. + G49)
                let rtcp_res = compile_program_full(
                    HAAS_5AXIS_RTCP_BC,
                    Some(&m.id),
                    None,
                    None,
                    Some(true),
                    Some("standard"),
                );
                assert!(
                    rtcp_res.ok,
                    "Haas 5-axis '{}' simultaneous TCPC failed: {}",
                    m.id,
                    rtcp_res.validation.format_human()
                );
                let rtcp_nc = flatten_gcode(rtcp_res.gcode.as_ref().expect("rtcp gcode"));
                assert!(rtcp_nc.contains("G234 H"), "{} must emit G234 H.. TCPC", m.id);
                assert!(rtcp_nc.contains("G49"), "{} must cancel G234 with G49", m.id);
            }
            ("mill_5axis", ControllerDialect::Siemens840d) => {
                let res = compile_program_full(&mill5_src, Some(&m.id), None, None, Some(false), Some("standard"));
                assert!(res.ok, "Siemens 5-axis '{}' failed: {}", m.id, res.validation.format_human());
                let nc = flatten_gcode(res.gcode.as_ref().expect("gcode"));
                assert!(nc.contains("CYCLE800("), "{} must emit CYCLE800", m.id);
                assert!(nc.contains("TRAFOOF"), "{} must emit TRAFOOF", m.id);
            }
            ("lathe", ControllerDialect::HaasNgc) => {
                let res = compile_program_full(&lathe_src, Some(&m.id), None, None, Some(false), Some("standard"));
                assert!(res.ok, "Haas lathe '{}' failed: {}", m.id, res.validation.format_human());
                let nc = flatten_gcode(res.gcode.as_ref().expect("gcode"));
                assert!(nc.contains("G50 S"), "{} must emit G50 S.. clamp", m.id);
                assert!(nc.contains("G96 "), "{} must emit G96 CSS", m.id);
                assert!(nc.contains("G97 "), "{} must emit G97 constant RPM", m.id);
                assert!(nc.contains("G53 "), "{} must emit G53 safe index/home", m.id);
                assert!(!nc.contains("G187"), "{} must NEVER emit mill-only G187 on lathe", m.id);
                // Native 1-line Haas G74 (no Fanuc 2-line G74 R1.)
                assert!(!nc.contains("G74 R"), "{} must NOT emit Fanuc 2-line G74 R..", m.id);
                if nc.contains("G74 ") {
                    assert!(
                        nc.lines().any(|l| l.contains("G74 ") && l.contains(" K")),
                        "{} 1-line G74 must use decimal K peck word",
                        m.id
                    );
                }
            }
            ("lathe", ControllerDialect::Siemens840d) => {
                let res = compile_program_full(&lathe_src, Some(&m.id), None, None, Some(false), Some("standard"));
                assert!(res.ok, "Siemens lathe '{}' failed: {}", m.id, res.validation.format_human());
                let nc = flatten_gcode(res.gcode.as_ref().expect("gcode"));
                assert!(nc.contains("%_N_"), "{} must emit Siemens %_N_ header", m.id);
                assert!(nc.contains("G18"), "{} must emit G18 turning plane", m.id);
                assert!(nc.contains("G71"), "{} must emit Siemens metric G71", m.id);
                assert!(nc.contains("G95"), "{} must emit Siemens G95 mm/rev", m.id);
                assert!(nc.contains("DIAMON"), "{} must emit DIAMON", m.id);
                assert!(nc.contains("LIMS="), "{} must emit LIMS= CSS clamp", m.id);
                assert!(nc.contains("D1"), "{} must emit D1 edge offset", m.id);
                assert!(nc.contains("SUPA"), "{} must emit SUPA safe retract", m.id);
                assert!(nc.contains("G33 "), "{} must emit G33 threading", m.id);
                assert!(nc.contains("; "), "{} must emit semicolon comments", m.id);
                assert!(!nc.contains("G50 "), "{} must NOT emit Fanuc G50", m.id);
                assert!(!nc.contains("G21"), "{} must NOT emit ISO G21", m.id);
                assert!(!nc.contains("G99"), "{} must NOT emit Fanuc G99", m.id);
            }
            _ => {}
        }
    }
}

#[test]
fn wave1_cnc_gc06_catches_injected_mill3_gouges_across_all_registered_dialects() {
    // Pick one representative machine per registered mill_3axis dialect so every Wave 1 dialect
    // (Mitsubishi, Fanuc, Mazak, Haas, Syntec 21MA, Siemens 828D/840D) is tested end-to-end.
    let mut seen_dialects = Vec::new();
    let mut reps = Vec::new();
    for m in builtin_machines() {
        if m.flavor == "mill_3axis" && !seen_dialects.contains(&m.dialect) {
            seen_dialects.push(m.dialect);
            reps.push(m);
        }
    }
    assert!(!reps.is_empty());

    for m in reps {
        // 1. Pocket wall gouge (X39.75 -> X42.75 = 3.0mm past allowed wall)
        let mut injected_line = 0usize;
        let wall_rep = tamper_and_verify(MILL3_POCKET_WITH_BOSS, &m.id, |nc| {
            let mut out = Vec::new();
            let mut done = false;
            for (idx, line) in nc.lines().enumerate() {
                let trim = line.trim_start();
                let is_comment = trim.starts_with('(') || trim.starts_with(';');
                if !done && !is_comment && line.contains("X39.75") {
                    injected_line = idx + 1;
                    done = true;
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
            assert!(done, "expected X39.75 pocket wall pass on '{}':\n{nc}", m.id);
            out.join("\n") + "\n"
        });
        assert!(!wall_rep.ok, "wall gouge should fail verification on '{}'", m.id);
        let wall = wall_rep
            .gouges
            .iter()
            .find(|g| g.rule == "part_gouge_pocket_wall")
            .unwrap_or_else(|| panic!("expected part_gouge_pocket_wall on '{}': {:#?}", m.id, wall_rep.gouges));
        assert_eq!(wall.gcode_line, injected_line, "exact line mismatch on '{}'", m.id);
        assert!((wall.depth_mm - 3.0).abs() < 0.2);
        assert!(wall_rep.issues.iter().any(|i| i.code == "CNC-GC06"));

        // 2. Island boss gouge (slice through center (0, 0) Ø24 boss)
        let island_rep = tamper_and_verify(MILL3_POCKET_WITH_BOSS, &m.id, |nc| {
            let mut out = Vec::new();
            let mut injected = false;
            for line in nc.lines() {
                out.push(line.to_string());
                let trim = line.trim_start();
                let is_comment = trim.starts_with('(') || trim.starts_with(';');
                if !injected && !is_comment && line.contains("Z-") && !line.contains("G00") && !line.contains("CYCLE") {
                    out.push("G01 X0.000 Y0.000 F1600".to_string());
                    injected = true;
                }
            }
            assert!(injected, "failed to inject boss cut on '{}':\n{nc}", m.id);
            out.join("\n") + "\n"
        });
        assert!(!island_rep.ok);
        let island = island_rep
            .gouges
            .iter()
            .find(|g| g.rule == "part_gouge_island")
            .unwrap_or_else(|| panic!("expected part_gouge_island on '{}': {:#?}", m.id, island_rep.gouges));
        assert!(island.depth_mm > 15.0);

        // 3. Pocket floor overcut (Z-9.85 -> Z-11.200)
        let floor_rep = tamper_and_verify(MILL3_POCKET_WITH_BOSS, &m.id, |nc| {
            if nc.contains("Z-9.850") {
                nc.replacen("Z-9.850", "Z-11.200", 1)
            } else {
                assert!(nc.contains("Z-9.85"), "expected Z-9.85 on '{}':\n{nc}", m.id);
                nc.replacen("Z-9.85", "Z-11.200", 1)
            }
        });
        assert!(!floor_rep.ok);
        let floor = floor_rep
            .gouges
            .iter()
            .find(|g| g.rule == "part_gouge_floor")
            .unwrap_or_else(|| panic!("expected part_gouge_floor on '{}': {:#?}", m.id, floor_rep.gouges));
        assert!((floor.depth_mm - 1.35).abs() < 0.05);

        // 4. Outside profile gouge (pull X+45 wall inward to X42.5)
        let prof_rep = tamper_and_verify(MILL3_OUTSIDE_PROFILE, &m.id, |nc| {
            if nc.contains("G01 Y-21.") {
                nc.replacen("G01 Y-21.", "G01 X42.5 Y-21.", 1)
            } else {
                assert!(nc.contains("Y-21."), "expected Y-21. wall pass on '{}':\n{nc}", m.id);
                nc.replacen("Y-21.", "X42.5 Y-21.", 1)
            }
        });
        assert!(!prof_rep.ok);
        let prof = prof_rep
            .gouges
            .iter()
            .find(|g| g.rule == "part_gouge_profile_outside")
            .unwrap_or_else(|| panic!("expected part_gouge_profile_outside on '{}': {:#?}", m.id, prof_rep.gouges));
        assert!((prof.depth_mm - 2.5).abs() < 0.15);
    }
}

#[test]
fn wave1_cnc_gc06_catches_injected_lathe_gouges_across_all_registered_dialects() {
    let mut seen_dialects = Vec::new();
    let mut reps = Vec::new();
    for m in builtin_machines() {
        if m.flavor == "lathe" && !seen_dialects.contains(&m.dialect) {
            seen_dialects.push(m.dialect);
            reps.push(m);
        }
    }
    assert!(!reps.is_empty());

    for m in reps {
        // 1. OD turning gouge: pull Ø50 finish shoulder inward to Ø46 (2.0mm radial gouge)
        let od_rep = tamper_and_verify(LATHE_OD_AND_BORE, &m.id, |nc| {
            let mut out = Vec::new();
            let mut done = false;
            for line in nc.lines() {
                let trim = line.trim_start();
                let is_comment = trim.starts_with('(') || trim.starts_with(';');
                if !done && !is_comment && line.contains("X50.") && line.contains("Z-25.4") {
                    done = true;
                    out.push("G01 X46. Z-25.4".to_string());
                } else {
                    out.push(line.to_string());
                }
            }
            assert!(done, "expected X50. Z-25.4 OD finish move on '{}':\n{nc}", m.id);
            out.join("\n") + "\n"
        });
        assert!(!od_rep.ok, "OD gouge should fail on '{}'", m.id);
        assert!(
            od_rep
                .gouges
                .iter()
                .any(|g| g.rule == "part_gouge_od_turn" || g.rule == "part_gouge_od_finish"),
            "expected OD gouge on '{}', got: {:#?}",
            m.id,
            od_rep.gouges
        );
        assert!(od_rep.issues.iter().any(|i| i.code == "CNC-GC06"));

        // 2. ID stepped-bore gouge: push bore roughing past Z-18 step to Z-24.0
        let id_rep = tamper_and_verify(LATHE_OD_AND_BORE, &m.id, |nc| {
            let mut out = Vec::new();
            let mut done = false;
            for line in nc.lines() {
                let trim = line.trim_start();
                let is_comment = trim.starts_with('(') || trim.starts_with(';');
                if !done
                    && !is_comment
                    && line.contains("Z-18.")
                    && (line.contains("G01") || line.contains("G1"))
                    && !line.contains('X')
                {
                    done = true;
                    out.push(line.replace("Z-18.", "Z-24."));
                } else {
                    out.push(line.to_string());
                }
            }
            assert!(done, "expected G01/G1 Z-18. bore move on '{}':\n{nc}", m.id);
            out.join("\n") + "\n"
        });
        assert!(!id_rep.ok, "ID bore gouge should fail on '{}'", m.id);
        assert!(
            id_rep.gouges.iter().any(|g| g.rule == "part_gouge_id_bore"),
            "expected part_gouge_id_bore on '{}', got: {:#?}",
            m.id,
            id_rep.gouges
        );
        assert!(id_rep.issues.iter().any(|i| i.code == "CNC-GC06"));
    }
}

#[test]
fn siemens_mpf_and_haas_direct_gouge_replay_no_false_positives_and_catches_defects() {
    // --- Part A: Siemens SINUMERIK 3-axis `.mpf` direct gouge replay ---
    let mill_compiled = compile_program_full(
        MILL3_POCKET_WITH_BOSS,
        Some("mitsubishi_m80"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    assert!(mill_compiled.ok);
    let mill_prog = parse(MILL3_POCKET_WITH_BOSS).unwrap();
    let mut val = ValidationReport::default();
    let mill_exp = expand_program(&mill_prog, &mut val);
    let mill_plan = mill_compiled.motion_plan.as_ref().unwrap();
    let base_mill_nc = flatten_gcode(mill_compiled.gcode.as_ref().unwrap());

    // Translate cutting blocks into authentic Siemens `.mpf` with `;`, SUPA, T="em_10" M6, D1,
    // CYCLE832, MCALL CYCLE81/84 + MCALL.
    let mut mpf_mill_lines = vec![
        "%_N_WAVE1_POCKET_S1_MPF".to_string(),
        "; GENERATED BY CLEARNC - SIEMENS 828D/840D".to_string(),
        "G17 G40 G90 G71 G94 G64".to_string(),
        "G54".to_string(),
        "CYCLE832() ; ENSURE HSC OFF".to_string(),
        "; STEP 1: ROUGH POCKET".to_string(),
        "SUPA G00 Z0. D0".to_string(),
        "T=\"em_10\" M6 ; ENDMILL 10".to_string(),
        "D1".to_string(),
        "S8000 M3".to_string(),
        "M8".to_string(),
        "CYCLE832(0.01, _FINISH, 1)".to_string(),
    ];
    for line in base_mill_nc.lines() {
        let t = line.trim();
        if t.starts_with("G00 ") || t.starts_with("G01 ") || t.starts_with("G02 ") || t.starts_with("G03 ")
            || t.starts_with('X') || t.starts_with('Y') || t.starts_with('Z')
        {
            if !t.contains("G28") && !t.contains("G43") && !t.contains("G52") && !t.contains("G54") {
                mpf_mill_lines.push(t.to_string());
            }
        }
    }
    // Append Siemens modal drilling/tapping cycles & SUPA footer (must NOT false-trigger!)
    mpf_mill_lines.extend([
        "CYCLE832()".to_string(),
        "MCALL CYCLE81(30., 0., 2., -15., )".to_string(),
        "G00 X0. Y0.".to_string(),
        "MCALL".to_string(),
        "MCALL CYCLE84(30., 0., 2., -12., , 0., 3, , 1.25, 0., 600., 600.)".to_string(),
        "X0. Y0.".to_string(),
        "MCALL".to_string(),
        "M9".to_string(),
        "M5".to_string(),
        "SUPA G00 Z0. D0".to_string(),
        "M30".to_string(),
    ]);
    let clean_mpf_mill = mpf_mill_lines.join("\n") + "\n";

    let mut clean_map = BTreeMap::new();
    clean_map.insert("setup_1".to_string(), clean_mpf_mill.clone());
    let (clean_issues, clean_findings) =
        verify_finished_part_gouges(&mill_exp, mill_plan, &CompiledGcode::Setups(clean_map), None);
    assert!(
        clean_issues.is_empty() && clean_findings.is_empty(),
        "Clean Siemens .mpf mill3 program must have 0 false positives, got: {:#?}",
        clean_findings
    );

    // Inject pocket wall gouge into Siemens `.mpf` and verify exact 1-based line capture
    let mut mpf_wall_line = 0usize;
    let tampered_mpf_mill: String = clean_mpf_mill
        .lines()
        .enumerate()
        .map(|(idx, l)| {
            if mpf_wall_line == 0 && l.contains("X39.75") {
                mpf_wall_line = idx + 1;
                if l.contains("X39.750") {
                    l.replace("X39.750", "X42.750")
                } else {
                    l.replace("X39.75", "X42.75")
                }
            } else {
                l.to_string()
            }
        })
        .collect::<Vec<_>>()
        .join("\n")
        + "\n";
    assert!(mpf_wall_line > 0);
    let mut bad_map = BTreeMap::new();
    bad_map.insert("setup_1".to_string(), tampered_mpf_mill);
    let (bad_issues, bad_findings) =
        verify_finished_part_gouges(&mill_exp, mill_plan, &CompiledGcode::Setups(bad_map), None);
    let wall = bad_findings
        .iter()
        .find(|g| g.rule == "part_gouge_pocket_wall")
        .expect("CNC-GC06 must catch pocket wall gouge on Siemens .mpf");
    assert_eq!(wall.gcode_line, mpf_wall_line);
    assert!((wall.depth_mm - 3.0).abs() < 0.2);
    assert!(bad_issues.iter().any(|i| i.code == "CNC-GC06"));

    // --- Part B: Siemens SINUMERIK Lathe `.mpf` & Haas NGC Lathe direct gouge replay ---
    let lathe_compiled = compile_program_full(
        LATHE_OD_AND_BORE,
        Some("syntec_22ta"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    assert!(lathe_compiled.ok);
    let lathe_prog = parse(LATHE_OD_AND_BORE).unwrap();
    let mut lval = ValidationReport::default();
    let lathe_exp = expand_program(&lathe_prog, &mut lval);
    let lathe_plan = lathe_compiled.motion_plan.as_ref().unwrap();
    let base_lathe_nc = flatten_gcode(lathe_compiled.gcode.as_ref().unwrap());

    let mut mpf_lathe_lines = vec![
        "%_N_WAVE1_LATHE_MPF".to_string(),
        "; GENERATED BY CLEARNC - SIEMENS 828D TURNING".to_string(),
        "G18 G40 G90 G71 G95 DIAMON".to_string(),
        "G54".to_string(),
    ];
    for line in base_lathe_nc.lines() {
        let t = line.trim();
        if t.is_empty() || t == "%" || t.starts_with('O') || t.starts_with("G21") || t.starts_with("G50") {
            continue;
        }
        if t.starts_with("(STEP ") {
            mpf_lathe_lines.push(format!("; {}", t.trim_matches(&['(', ')'][..])));
        } else if t.starts_with('(') || t == "M30" {
            continue;
        } else if t.starts_with("T0101") {
            mpf_lathe_lines.push("T1 D1 ; od_rough".to_string());
        } else if t.starts_with("T0202") {
            mpf_lathe_lines.push("T=\"od_finish\" D1 ; od_finish".to_string());
        } else if t.starts_with("T0303") {
            mpf_lathe_lines.push("T3 D1 ; drill_16".to_string());
        } else if t.starts_with("T0404") {
            mpf_lathe_lines.push("T4 D1 ; bore_bar".to_string());
        } else if t.starts_with("G96 ") {
            mpf_lathe_lines.push(format!("{t} LIMS=2800"));
        } else if t.starts_with("G74 ") {
            // Skip Fanuc 2-line G74 in Siemens .mpf (use explicit or G33/MCALL below)
            continue;
        } else if (t.starts_with("G02 ") || t.starts_with("G03 ")) && t.contains(" R") {
            mpf_lathe_lines.push(t.replace(" R", " CR="));
        } else {
            mpf_lathe_lines.push(t.to_string());
        }
    }
    // Add Siemens G33 threading, MCALL CYCLE84 centerline tap, and SUPA retract (0 false positives!)
    mpf_lathe_lines.extend([
        "G97 S600 M3".to_string(),
        "G00 X28.5 Z2.".to_string(),
        "G33 Z-20. K1.5".to_string(),
        "G00 X35.".to_string(),
        "MCALL CYCLE84(5., 0., 2., -15., , 0., 3, , 1.25, 0., 600., 600.)".to_string(),
        "G00 Z0.".to_string(),
        "MCALL".to_string(),
        "M9".to_string(),
        "M5".to_string(),
        "SUPA G00 X300. Z300. D0".to_string(),
        "M30".to_string(),
    ]);
    let clean_mpf_lathe = mpf_lathe_lines.join("\n") + "\n";

    let (cl_issues, cl_findings) = verify_finished_part_gouges(
        &lathe_exp,
        lathe_plan,
        &CompiledGcode::Single(clean_mpf_lathe.clone()),
        None,
    );
    assert!(
        cl_issues.is_empty() && cl_findings.is_empty(),
        "Clean Siemens .mpf lathe program must have 0 false positives, got: {:#?}",
        cl_findings
    );

    // Inject OD gouge in Siemens `.mpf` using DIAMOF (radius mode: X23. = Ø46 into Ø50 OD)
    let mut od_line = 0usize;
    let bad_mpf_od: String = clean_mpf_lathe
        .lines()
        .enumerate()
        .map(|(idx, l)| {
            if od_line == 0 && l.contains("X50.") && l.contains("CR=0.4") {
                od_line = idx + 2; // line after DIAMOF
                "DIAMOF\nG01 X23. Z-25.4\nDIAMON".to_string()
            } else {
                l.to_string()
            }
        })
        .collect::<Vec<_>>()
        .join("\n")
        + "\n";
    assert!(od_line > 0, "expected CR=0.4 arc line in Siemens lathe .mpf");
    let (od_issues, od_findings) = verify_finished_part_gouges(
        &lathe_exp,
        lathe_plan,
        &CompiledGcode::Single(bad_mpf_od),
        None,
    );
    let od_g = od_findings
        .iter()
        .find(|g| g.rule == "part_gouge_od_finish" || g.rule == "part_gouge_od_turn")
        .expect("CNC-GC06 must catch DIAMOF OD gouge on Siemens .mpf");
    // Line `od_line` ramps to R23 (Ø46) at Z-25.4; the following longitudinal pass
    // `G01 Z-55.4` (2 lines later, after `DIAMON`) cuts full-length Ø46 into Ø50 OD!
    assert!(
        od_g.gcode_line == od_line || od_g.gcode_line == od_line + 2,
        "expected OD gouge at line {} or {}, got {}",
        od_line,
        od_line + 2,
        od_g.gcode_line
    );
    assert!(
        od_g.depth_mm >= 1.9,
        "expected >= 1.9mm radial OD gouge under DIAMOF, got {:.3}mm",
        od_g.depth_mm
    );
    assert!(od_issues.iter().any(|i| i.code == "CNC-GC06"));

    // Inject stepped ID bore gouge in Siemens `.mpf`
    let mut id_line = 0usize;
    let bad_mpf_id: String = clean_mpf_lathe
        .lines()
        .enumerate()
        .map(|(idx, l)| {
            let trim = l.trim_start();
            let is_comment = trim.starts_with('(') || trim.starts_with(';');
            if id_line == 0
                && !is_comment
                && l.contains("Z-18.")
                && (l.contains("G01") || l.contains("G1"))
                && !l.contains('X')
            {
                id_line = idx + 1;
                l.replace("Z-18.", "Z-24.")
            } else {
                l.to_string()
            }
        })
        .collect::<Vec<_>>()
        .join("\n")
        + "\n";
    assert!(id_line > 0);
    let (_, id_findings) = verify_finished_part_gouges(
        &lathe_exp,
        lathe_plan,
        &CompiledGcode::Single(bad_mpf_id),
        None,
    );
    let id_g = id_findings
        .iter()
        .find(|g| g.rule == "part_gouge_id_bore")
        .expect("CNC-GC06 must catch ID bore gouge on Siemens .mpf");
    assert_eq!(id_g.gcode_line, id_line);

    // --- Part C: Haas NGC Lathe 1-line G74 + G84/G80 + G53 zero false positives ---
    let mut haas_lathe = base_lathe_nc
        .replace("G74 R1.\n", "")
        .replace("Q10000", "K10.");
    haas_lathe = haas_lathe.replace(
        "M30",
        "G97 S600 M03\nG00 X0. Z2.\nG84 Z-15. F1.25\nG80\nG53 G00 X0.\nG53 G00 Z0.\nM30",
    );
    let (hl_issues, hl_findings) = verify_finished_part_gouges(
        &lathe_exp,
        lathe_plan,
        &CompiledGcode::Single(haas_lathe),
        None,
    );
    assert!(
        hl_issues.is_empty() && hl_findings.is_empty(),
        "Haas NGC lathe with 1-line G74, centerline G84/G80, and G53 must have 0 false positives: {:#?}",
        hl_findings
    );
}
