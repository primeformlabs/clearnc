//! Wave 2 Global CNC Controllers & Machines Integration + `CNC-GC06` Gouge Verification Suite.
//!
//! - Validates every registered `builtin_machines()` profile across all 4 flavors (55 machines in Wave 2).
//! - Compiles, simulates, and independently verifies (0 errors, 0 crashes, 0 gouges) ALL registered machines.
//! - Verifies native controller dialect idioms for Brother Speedio (`G77` without `F`, `M298`/`M299`),
//!   Okuma OSP-P300/P500 (`$...MIN%`, `G15 H1`, `G56 H`, `G284`, `CALL OO88`, `G169`, 6-digit `T`,
//!   `G71` threading, no `M51` on OSP-L, `G140`/`G141`, `M02`), and Makino a51nx (`hmc_4axis_b`).
//! - Verifies `CNC-GC06` finished-part gouge detection on Brother Speedio and Okuma `.min`
//!   (3-axis mill + lathe) via both compiled tamper-and-verify and direct `.min`/Brother replay.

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
    let compiled =
        compile_program_full(src, Some(controller), None, None, Some(false), Some("standard"));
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
program "Wave2_Pocket_Boss" {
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
program "Wave2_Outside_Profile" {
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
program "Wave2_Lathe_Gouge" {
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

fn contains_6digit_tool_word(nc: &str) -> bool {
    for line in nc.lines() {
        let code = line.split('(').next().unwrap_or("").split(';').next().unwrap_or("");
        for tok in code.split_whitespace() {
            let up = tok.to_ascii_uppercase();
            if let Some(rest) = up.strip_prefix('T') {
                if rest.len() == 6 && rest.bytes().all(|b| b.is_ascii_digit()) {
                    return true;
                }
            }
        }
    }
    false
}

#[test]
fn all_wave2_builtin_machines_pass_validation_and_file_extensions() {
    let machines = builtin_machines();
    assert!(
        machines.len() >= 55,
        "Expected at least 55 Wave 2 built-in machines, found {}",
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
        if m.id == "makino_a51nx" {
            assert_eq!(
                m.kinematics.archetype, "hmc_4axis_b",
                "Makino a51nx must declare hmc_4axis_b archetype"
            );
            assert!(
                m.kinematics.b_limits_deg.is_some(),
                "Makino a51nx must declare B-table rotary limits"
            );
        }
        if m.dialect == ControllerDialect::OkumaOsp && m.flavor == "lathe" {
            assert_ne!(
                m.options.tsc_on_mcode.as_deref(),
                Some("M51"),
                "Okuma OSP-L '{}' must NEVER map M51 as TSC (M51 is air blower/aux on OSP-L)",
                m.id
            );
        }
    }

    for expected_flavor in ["mill_3axis", "mill_5axis", "lathe", "mill_turn"] {
        assert!(
            flavors.contains(expected_flavor),
            "Missing flavor '{expected_flavor}' in builtin_machines()"
        );
    }
}

#[test]
fn all_wave2_builtin_machines_compile_simulate_and_verify_zero_gouges() {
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
fn wave2_dialects_emit_native_idioms() {
    let ex_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("examples");
    let mill3_src = std::fs::read_to_string(ex_dir.join("sensor_bracket_mill3.cnc")).unwrap();
    let mill5_src = std::fs::read_to_string(ex_dir.join("manifold_5sided_mill5.cnc")).unwrap();
    let impeller_src = std::fs::read_to_string(ex_dir.join("impeller_hub_tube_mill5.cnc")).unwrap();
    let lathe_src = std::fs::read_to_string(ex_dir.join("drive_shaft_lathe.cnc")).unwrap();
    let mt_src = std::fs::read_to_string(ex_dir.join("drive_hub_integrex_i200st.cnc")).unwrap();

    for m in builtin_machines() {
        match m.id.as_str() {
            "brother_speedio_s700xd1" => {
                let res = compile_program_full(
                    &mill3_src,
                    Some(&m.id),
                    None,
                    None,
                    Some(false),
                    Some("standard"),
                );
                assert!(res.ok, "Brother Speedio failed: {}", res.validation.format_human());
                let nc = flatten_gcode(res.gcode.as_ref().expect("gcode"));
                assert!(nc.contains("M298"), "Brother Speedio must emit M298 smoothing");
                assert!(nc.contains("M299"), "Brother Speedio must cancel smoothing with M299");
                assert!(nc.contains("G77"), "Brother Speedio must emit native G77 rigid tap");
                assert!(nc.contains("G80"), "Brother Speedio must cancel G77 with G80");
                assert!(!nc.contains("M29 "), "Brother Speedio must NOT emit Fanuc M29 before G77");
                assert!(!nc.contains("G84"), "Brother Speedio must use G77 instead of G84");
                // Critical OEM invariant: G77 must carry pitch I and strictly NO F word!
                for line in nc.lines() {
                    let code = line.split('(').next().unwrap_or("");
                    if code.contains("G77") {
                        assert!(
                            code.contains(" I"),
                            "Brother G77 block must specify pitch via I word: {line}"
                        );
                        let has_f = code
                            .split_whitespace()
                            .any(|tok| tok.to_ascii_uppercase().starts_with('F'));
                        assert!(
                            !has_f,
                            "Brother G77 block must NEVER contain an F word (controller alarm): {line}"
                        );
                    }
                }
            }
            "okuma_genos_m560v" => {
                let res = compile_program_full(
                    &mill3_src,
                    Some(&m.id),
                    None,
                    None,
                    Some(false),
                    Some("standard"),
                );
                assert!(res.ok, "Okuma GENOS M560-V failed: {}", res.validation.format_human());
                let nc = flatten_gcode(res.gcode.as_ref().expect("gcode"));
                assert!(
                    nc.lines().any(|l| l.trim().starts_with('$') && l.trim().to_ascii_uppercase().contains(".MIN%")),
                    "Okuma GENOS M560-V must emit $...MIN% header"
                );
                assert!(nc.contains("G15 H1"), "Okuma GENOS M560-V must emit G15 H1 work offset");
                assert!(nc.contains("G56 H"), "Okuma GENOS M560-V must emit G56 H tool length offset");
                assert!(nc.contains("G53"), "Okuma GENOS M560-V must cancel tool length with G53");
                assert!(nc.contains("G284"), "Okuma GENOS M560-V must emit G284 synchronized tap");
                assert!(nc.contains("M02"), "Okuma GENOS M560-V must end with M02");
                assert!(!nc.contains("G43 "), "Okuma GENOS M560-V must NOT emit Fanuc G43");
                assert!(!nc.contains("G54"), "Okuma GENOS M560-V must NOT emit Fanuc G54 WCS");
                assert!(!nc.contains("M29 "), "Okuma GENOS M560-V must NOT emit M29");
            }
            "okuma_mu5000v" => {
                let res = compile_program_full(
                    &mill5_src,
                    Some(&m.id),
                    None,
                    None,
                    Some(false),
                    Some("standard"),
                );
                assert!(res.ok, "Okuma MU-5000V 3+2 failed: {}", res.validation.format_human());
                let nc = flatten_gcode(res.gcode.as_ref().expect("gcode"));
                assert!(
                    nc.lines().any(|l| l.trim().starts_with('$') && l.trim().to_ascii_uppercase().contains(".MIN%")),
                    "Okuma MU-5000V must emit $...MIN% header"
                );
                assert!(nc.contains("G15 H1"), "Okuma MU-5000V must emit G15 H1");
                assert!(nc.contains("G56 H"), "Okuma MU-5000V must emit G56 H");
                assert!(nc.contains("CALL OO88"), "Okuma MU-5000V must emit CALL OO88 3D tilted plane");
                assert!(nc.contains("M02"), "Okuma MU-5000V must end with M02");

                // Simultaneous 5-axis RTCP check (G169 / G170)
                let imp = compile_program_full(
                    &impeller_src,
                    Some(&m.id),
                    None,
                    None,
                    Some(true),
                    Some("standard"),
                );
                assert!(imp.ok, "Okuma MU-5000V simultaneous RTCP failed: {}", imp.validation.format_human());
                let imp_sim = imp.simulation.as_ref().expect("imp sim");
                assert_eq!(imp_sim.collision_count, 0);
                let imp_gv = imp.gcode_verification.as_ref().expect("imp gv");
                assert!(imp_gv.ok && imp_gv.part_gouges_total == 0, "{:#?}", imp_gv.issues);
                let imp_nc = flatten_gcode(imp.gcode.as_ref().expect("imp gcode"));
                assert!(imp_nc.contains("G169"), "Okuma MU-5000V must emit G169 5-axis TCP");
                assert!(imp_nc.contains("G170"), "Okuma MU-5000V must cancel TCP with G170");
            }
            "okuma_lb3000_ex2" => {
                let res = compile_program_full(
                    &lathe_src,
                    Some(&m.id),
                    None,
                    None,
                    Some(false),
                    Some("standard"),
                );
                assert!(res.ok, "Okuma LB3000 EX II failed: {}", res.validation.format_human());
                let nc = flatten_gcode(res.gcode.as_ref().expect("gcode"));
                assert!(
                    nc.lines().any(|l| l.trim().starts_with('$') && l.trim().to_ascii_uppercase().contains(".MIN%")),
                    "Okuma LB3000 EX II must emit $...MIN% header"
                );
                assert!(contains_6digit_tool_word(&nc), "Okuma LB3000 EX II must emit 6-digit T010101 tool words");
                assert!(nc.contains("G71 "), "Okuma LB3000 EX II must emit Okuma G71 compound threading");
                assert!(nc.contains("G50 S"), "Okuma LB3000 EX II must emit G50 S.. clamp");
                assert!(nc.contains("M02"), "Okuma LB3000 EX II must end with M02");
                assert!(!nc.contains("M51"), "Okuma LB3000 EX II must NEVER emit M51 TSC on OSP-L");
            }
            "okuma_multus_u3000" => {
                let res = compile_program_full(
                    &mt_src,
                    Some(&m.id),
                    None,
                    None,
                    Some(false),
                    Some("standard"),
                );
                assert!(res.ok, "Okuma MULTUS U3000 failed: {}", res.validation.format_human());
                let nc = flatten_gcode(res.gcode.as_ref().expect("gcode"));
                assert!(
                    nc.lines().any(|l| l.trim().starts_with('$') && l.trim().to_ascii_uppercase().contains(".MIN%")),
                    "Okuma MULTUS U3000 must emit $...MIN% header"
                );
                assert!(nc.contains("G140"), "Okuma MULTUS U3000 must emit G140 main spindle select");
                assert!(nc.contains("G141"), "Okuma MULTUS U3000 must emit G141 sub-spindle select");
                assert!(nc.contains("M02"), "Okuma MULTUS U3000 must end with M02");
            }
            "makino_a51nx" => {
                assert_eq!(m.kinematics.archetype, "hmc_4axis_b");
                let res = compile_program_full(
                    &mill3_src,
                    Some(&m.id),
                    None,
                    None,
                    Some(false),
                    Some("standard"),
                );
                assert!(res.ok, "Makino a51nx failed: {}", res.validation.format_human());
                let nc = flatten_gcode(res.gcode.as_ref().expect("gcode"));
                assert!(nc.contains("G05.1 Q1"), "Makino a51nx must emit G05.1 Q1 SGI/AICC smoothing");
                assert!(nc.contains("G05.1 Q0"), "Makino a51nx must cancel G05.1 Q0 smoothing");
                assert!(nc.contains("M29 S"), "Makino a51nx must emit M29 rigid tap sync");
            }
            "bfw_bmv45_plus_siemens"
            | "bfw_bmv60_plus_siemens"
            | "jyoti_px20_siemens"
            | "lmw_jv55_siemens" => {
                let res = compile_program_full(
                    &mill3_src,
                    Some(&m.id),
                    None,
                    None,
                    Some(false),
                    Some("standard"),
                );
                assert!(res.ok, "Siemens Wave 2 VMC '{}' failed: {}", m.id, res.validation.format_human());
                let nc = flatten_gcode(res.gcode.as_ref().expect("gcode"));
                assert!(nc.contains("%_N_") && nc.contains("G71") && nc.contains("D1") && nc.contains("SUPA"));
            }
            "jyoti_dx200_siemens" | "dmg_mori_nlx2500_siemens" => {
                let res = compile_program_full(
                    &lathe_src,
                    Some(&m.id),
                    None,
                    None,
                    Some(false),
                    Some("standard"),
                );
                assert!(res.ok, "Siemens Wave 2 lathe '{}' failed: {}", m.id, res.validation.format_human());
                let nc = flatten_gcode(res.gcode.as_ref().expect("gcode"));
                assert!(nc.contains("%_N_") && nc.contains("DIAMON") && nc.contains("LIMS=") && nc.contains("SUPA"));
            }
            _ => {}
        }
    }
}

#[test]
fn wave2_cnc_gc06_catches_injected_gouges_on_brother_and_okuma_compiled_outputs() {
    for m in builtin_machines() {
        if m.flavor == "mill_3axis"
            && matches!(m.dialect, ControllerDialect::BrotherSpeedio | ControllerDialect::OkumaOsp)
        {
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
                assert!(done, "expected X39.75 wall cut on '{}':\n{nc}", m.id);
                out.join("\n") + "\n"
            });
            assert!(!wall_rep.ok, "wall gouge should fail verification on '{}'", m.id);
            let wall = wall_rep
                .gouges
                .iter()
                .find(|g| g.rule == "part_gouge_pocket_wall")
                .unwrap_or_else(|| panic!("expected part_gouge_pocket_wall on '{}': {:#?}", m.id, wall_rep.gouges));
            assert_eq!(wall.gcode_line, injected_line);
            assert!((wall.depth_mm - 3.0).abs() < 0.2);
            assert!(wall_rep.issues.iter().any(|i| i.code == "CNC-GC06"));

            // 2. Island boss gouge
            let island_rep = tamper_and_verify(MILL3_POCKET_WITH_BOSS, &m.id, |nc| {
                let mut out = Vec::new();
                let mut injected = false;
                for line in nc.lines() {
                    out.push(line.to_string());
                    let trim = line.trim_start();
                    let is_comment = trim.starts_with('(') || trim.starts_with(';');
                    if !injected && !is_comment && line.contains("Z-") && !line.contains("G00") {
                        out.push("G01 X0.000 Y0.000 F1600".to_string());
                        injected = true;
                    }
                }
                assert!(injected, "failed to inject boss cut on '{}':\n{nc}", m.id);
                out.join("\n") + "\n"
            });
            assert!(!island_rep.ok);
            assert!(island_rep.gouges.iter().any(|g| g.rule == "part_gouge_island" && g.depth_mm > 15.0));

            // 3. Floor overcut (Z-9.85 -> Z-11.200)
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

            // 4. Outside profile gouge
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

        if m.flavor == "lathe" && m.dialect == ControllerDialect::OkumaOsp {
            // 1. OD turning gouge on Okuma `.min` lathe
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

            // 2. Stepped ID bore gouge on Okuma `.min` lathe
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
            assert!(id_rep.gouges.iter().any(|g| g.rule == "part_gouge_id_bore"));
            assert!(id_rep.issues.iter().any(|i| i.code == "CNC-GC06"));
        }
    }
}

#[test]
fn okuma_min_and_brother_direct_gouge_replay_no_false_positives_and_catches_defects() {
    // --- Baseline Mill3 plan for direct Brother & Okuma `.min` CNC-GC06 replay ---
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

    let cutting_lines: Vec<String> = base_mill_nc
        .lines()
        .map(str::trim)
        .filter(|t| {
            (t.starts_with("G00 ")
                || t.starts_with("G01 ")
                || t.starts_with("G02 ")
                || t.starts_with("G03 ")
                || t.starts_with('X')
                || t.starts_with('Y')
                || t.starts_with('Z'))
                && !t.contains("G28")
                && !t.contains("G43")
                && !t.contains("G52")
                && !t.contains("G54")
        })
        .map(String::from)
        .collect();

    // --- Part A: Brother Speedio (M06 T01, G100, M298/M299, G77/G78 + G80) ---
    let mut brother_lines = vec![
        "%".to_string(),
        "O0001 (BROTHER SPEEDIO S700XD1)".to_string(),
        "G00 G17 G21 G40 G49 G80 G90 G94".to_string(),
        "M298 L0".to_string(),
        "G54".to_string(),
        "(STEP 1: ROUGH POCKET)".to_string(),
        "M06 T01 (EM_10)".to_string(),
        "G100 T01 X0. Y0. G43 H01 Z30. S8000 M03".to_string(),
        "M08".to_string(),
        "M298 L2".to_string(),
        "G05.1 Q1".to_string(),
    ];
    brother_lines.extend(cutting_lines.iter().cloned());
    brother_lines.extend([
        "G05.1 Q0".to_string(),
        "M298 L0".to_string(),
        "G99 G77 X0. Y0. Z-12. R2. I1.25 Q4.".to_string(),
        "G80".to_string(),
        "M299".to_string(),
        "M09".to_string(),
        "M05".to_string(),
        "G49".to_string(),
        "G91 G28 Z0.".to_string(),
        "G90".to_string(),
        "M30".to_string(),
        "%".to_string(),
    ]);
    let clean_brother = brother_lines.join("\n") + "\n";

    let mut b_map = BTreeMap::new();
    b_map.insert("setup_1".to_string(), clean_brother.clone());
    let (bi, bf) =
        verify_finished_part_gouges(&mill_exp, mill_plan, &CompiledGcode::Setups(b_map), None);
    assert!(
        bi.is_empty() && bf.is_empty(),
        "Clean Brother Speedio program must have 0 false positives: {:#?}",
        bf
    );

    let mut b_wall_line = 0usize;
    let bad_brother: String = clean_brother
        .lines()
        .enumerate()
        .map(|(idx, l)| {
            if b_wall_line == 0 && l.contains("X39.75") {
                b_wall_line = idx + 1;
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
    assert!(b_wall_line > 0);
    let mut b_bad_map = BTreeMap::new();
    b_bad_map.insert("setup_1".to_string(), bad_brother);
    let (bbi, bbf) =
        verify_finished_part_gouges(&mill_exp, mill_plan, &CompiledGcode::Setups(b_bad_map), None);
    let b_wall = bbf
        .iter()
        .find(|g| g.rule == "part_gouge_pocket_wall")
        .expect("CNC-GC06 must catch pocket wall gouge on Brother Speedio");
    assert_eq!(b_wall.gcode_line, b_wall_line);
    assert!((b_wall.depth_mm - 3.0).abs() < 0.2);
    assert!(bbi.iter().any(|i| i.code == "CNC-GC06"));

    // --- Part B: Okuma OSP-M `.min` ($...MIN%, G15 H1, G56 H1/G53, G30 P1, G131/G130, G71 Z + G284, CALL OO88, M02) ---
    let mut okuma_mill_lines = vec![
        "$WAVE2_POCKET.MIN%".to_string(),
        "OPART1 (OKUMA GENOS M560-V)".to_string(),
        "G17 G40 G80 G90 G94".to_string(),
        "G15 H1".to_string(),
        "G130".to_string(),
        "G53".to_string(),
        "(STEP 1: ROUGH POCKET)".to_string(),
        "G30 P1".to_string(),
        "T1 M06 (EM_10)".to_string(),
        "G00 G90 G15 H1 X0. Y0. S8000 M03".to_string(),
        "G56 H1 Z30.".to_string(),
        "M08".to_string(),
        "G131 F5000. E0.01 J1".to_string(),
    ];
    okuma_mill_lines.extend(cutting_lines);
    okuma_mill_lines.extend([
        "G130".to_string(),
        "G71 Z30.".to_string(),
        "G284 X0. Y0. Z-12. R2. F800. M53".to_string(),
        "G80".to_string(),
        "CALL OO88 PX=0. PY=0. PZ=0. PH=1 PA=0. PB=0. PC=0.".to_string(),
        "M09".to_string(),
        "M05".to_string(),
        "G53".to_string(),
        "G30 P1".to_string(),
        "M02".to_string(),
        "%".to_string(),
    ]);
    let clean_okuma_mill = okuma_mill_lines.join("\n") + "\n";

    let mut om_map = BTreeMap::new();
    om_map.insert("setup_1".to_string(), clean_okuma_mill.clone());
    let (omi, omf) =
        verify_finished_part_gouges(&mill_exp, mill_plan, &CompiledGcode::Setups(om_map), None);
    assert!(
        omi.is_empty() && omf.is_empty(),
        "Clean Okuma .min mill3 program must have 0 false positives: {:#?}",
        omf
    );

    let mut om_wall_line = 0usize;
    let bad_okuma_mill: String = clean_okuma_mill
        .lines()
        .enumerate()
        .map(|(idx, l)| {
            if om_wall_line == 0 && l.contains("X39.75") {
                om_wall_line = idx + 1;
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
    assert!(om_wall_line > 0);
    let mut om_bad_map = BTreeMap::new();
    om_bad_map.insert("setup_1".to_string(), bad_okuma_mill);
    let (ombi, ombf) =
        verify_finished_part_gouges(&mill_exp, mill_plan, &CompiledGcode::Setups(om_bad_map), None);
    let om_wall = ombf
        .iter()
        .find(|g| g.rule == "part_gouge_pocket_wall")
        .expect("CNC-GC06 must catch pocket wall gouge on Okuma .min mill3");
    assert_eq!(om_wall.gcode_line, om_wall_line);
    assert!((om_wall.depth_mm - 3.0).abs() < 0.2);
    assert!(ombi.iter().any(|i| i.code == "CNC-GC06"));

    // --- Part C: Okuma OSP-L `.min` Lathe ($...MIN%, G140/G141, 6-digit T010101, G71 threading, M02) ---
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

    let mut okuma_lathe_lines = vec![
        "$WAVE2_LATHE.MIN%".to_string(),
        "G140".to_string(),
        "G18 G40 G90 G95".to_string(),
        "G50 S2800".to_string(),
    ];
    for line in base_lathe_nc.lines() {
        let t = line.trim();
        if t.is_empty() || t == "%" || t.starts_with('O') || t.starts_with("G21") || t == "M30" {
            continue;
        }
        if t.starts_with("T0101") {
            okuma_lathe_lines.push("T010101 (OD_ROUGH)".to_string());
        } else if t.starts_with("T0202") {
            okuma_lathe_lines.push("T020202 (OD_FINISH)".to_string());
        } else if t.starts_with("T0303") {
            okuma_lathe_lines.push("T030303 (DRILL_16)".to_string());
        } else if t.starts_with("T0404") {
            okuma_lathe_lines.push("T040404 (BORE_BAR)".to_string());
        } else {
            okuma_lathe_lines.push(t.to_string());
        }
    }
    // Add Okuma G71 compound threading + G141/G140 + M02 footer (must NOT false-trigger!)
    okuma_lathe_lines.extend([
        "G97 S600 M03".to_string(),
        "G00 X32. Z2.".to_string(),
        "G71 X28.1 Z-20. B60 D0.3 U0.05 H0.95 F1.5 M32 M73".to_string(),
        "G00 X120. Z80.".to_string(),
        "G141".to_string(),
        "G140".to_string(),
        "M09".to_string(),
        "M05".to_string(),
        "M02".to_string(),
        "%".to_string(),
    ]);
    let clean_okuma_lathe = okuma_lathe_lines.join("\n") + "\n";

    let (oli, olf) = verify_finished_part_gouges(
        &lathe_exp,
        lathe_plan,
        &CompiledGcode::Single(clean_okuma_lathe.clone()),
        None,
    );
    assert!(
        oli.is_empty() && olf.is_empty(),
        "Clean Okuma .min lathe program must have 0 false positives: {:#?}",
        olf
    );

    // Inject OD gouge on Okuma `.min` lathe (Ø50 -> Ø46)
    let mut ol_od_line = 0usize;
    let bad_okuma_od: String = clean_okuma_lathe
        .lines()
        .enumerate()
        .map(|(idx, l)| {
            if ol_od_line == 0 && l.contains("X50.") && l.contains("Z-25.4") {
                ol_od_line = idx + 1;
                "G01 X46. Z-25.4".to_string()
            } else {
                l.to_string()
            }
        })
        .collect::<Vec<_>>()
        .join("\n")
        + "\n";
    assert!(ol_od_line > 0);
    let (olbi, olbf) = verify_finished_part_gouges(
        &lathe_exp,
        lathe_plan,
        &CompiledGcode::Single(bad_okuma_od),
        None,
    );
    assert!(
        olbf.iter()
            .any(|g| g.rule == "part_gouge_od_finish" || g.rule == "part_gouge_od_turn"),
        "CNC-GC06 must catch OD gouge on Okuma .min lathe: {:#?}",
        olbf
    );
    assert!(olbi.iter().any(|i| i.code == "CNC-GC06"));

    // Inject stepped ID bore gouge on Okuma `.min` lathe (Z-18. -> Z-24.)
    let mut ol_id_line = 0usize;
    let bad_okuma_id: String = clean_okuma_lathe
        .lines()
        .enumerate()
        .map(|(idx, l)| {
            let trim = l.trim_start();
            let is_comment = trim.starts_with('(') || trim.starts_with(';');
            if ol_id_line == 0
                && !is_comment
                && l.contains("Z-18.")
                && (l.contains("G01") || l.contains("G1"))
                && !l.contains('X')
            {
                ol_id_line = idx + 1;
                l.replace("Z-18.", "Z-24.")
            } else {
                l.to_string()
            }
        })
        .collect::<Vec<_>>()
        .join("\n")
        + "\n";
    assert!(ol_id_line > 0);
    let (_, ol_idf) = verify_finished_part_gouges(
        &lathe_exp,
        lathe_plan,
        &CompiledGcode::Single(bad_okuma_id),
        None,
    );
    let ol_id = ol_idf
        .iter()
        .find(|g| g.rule == "part_gouge_id_bore")
        .expect("CNC-GC06 must catch stepped ID bore gouge on Okuma .min lathe");
    assert_eq!(ol_id.gcode_line, ol_id_line);
}
