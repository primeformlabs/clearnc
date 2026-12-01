//! Issue #20 & v0.14.0 Turning Physics Regression Suite:
//! - Exact Issue #20 square OD recess insert-wedge gouge replay (`CNC-GC06`) for both roughing & finishing
//!   even when the static validator is bypassed (with ~6.9–7.9 mm radial depth & exact 1-based NC line).
//! - `VNMG160404` (35° insert, 52° trailing clearance) clears a 35° back-taper with 0 gouges, while
//!   `CNMG120404` (80° insert, 5° trailing clearance) flags a `CNC-GC06` insert-wedge gouge on the same taper.
//! - `hand: left` (Tip 4 OD / Tip 1 ID) and `hand: neutral` (Tip 8 OD / Tip 6 ID) apply exact corner-rolling
//!   nose-radius compensation on both `lathe` and `mill_turn` (no silent raw-profile fallback).
//! - `mounting: upright` emits `M04` (`M4` on Siemens, `M04`/`M304` on mill-turn) across all lathe dialects.
//! - Mill-turn (`flavor: mill_turn`) 2D insert-wedge gouge replay & all built-in turning examples at 0 gouges.

use clearnc::compiler_lathe::compile_lathe;
use clearnc::compiler_millturn::compile_millturn;
use clearnc::expander::expand_program;
use clearnc::gcode_verify::verify_compiled_gcode;
use clearnc::post_lathe::post_lathe;
use clearnc::post_millturn::post_millturn;
use clearnc::{
    compile_program_full, parse, CompiledGcode, Move, SimResolution, ValidationReport,
};

const ISSUE20_REPRO: &str = r#"clearnc v1

program "Recess_Proof" {
  flavor:   lathe
  units:    metric
  material: "EN8" (180 HB)
  author:   engineer
}

stock { form: round_bar, dia: 45mm, stick_out: 75mm }

tools {
  tool od_rough  { type: od_turn, insert: "CNMG120408", hand: right, nose_rad: 0.8mm, approach: 95deg }
  tool od_finish { type: od_turn, insert: "CNMG120404", hand: right, nose_rad: 0.4mm, approach: 95deg }
}

profile waist (side: od) {
  start dia 0mm,  z 0mm
  line  dia 40mm, z 0mm
  line  dia 40mm, z -15mm
  line  dia 24mm, z -15mm
  line  dia 24mm, z -35mm
  line  dia 40mm, z -35mm
  line  dia 40mm, z -55mm
}

setup "Op 1" {
  workholding { chuck: hard_3jaw, grip_len: 15mm, jaw_face_z: -60mm }
  datum { z_zero: finished_front_face }
  safety { safe_index: (dia 180mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2500 rpm }

  step "Rough" {
    turn_rough { tool: od_rough, profile: waist, doc: 2.0mm, leave_dia: 0.5mm, leave_z: 0.15mm, speed: 180 m/min, feed: 0.25 mm/rev, coolant: flood }
  }

  step "Finish" {
    turn_finish { tool: od_finish, profile: waist, speed: 200 m/min, feed: 0.12 mm/rev, coolant: flood }
  }
}
"#;

#[test]
fn issue20_repro_catches_insert_wedge_gouge_on_finish_and_rough_even_bypassing_validator() {
    // Bypass static validator: parse -> expand -> compile -> post -> verify_compiled_gcode
    let ast = parse(ISSUE20_REPRO).expect("parse issue #20 repro");
    let mut val = ValidationReport::default();
    let expanded = expand_program(&ast, &mut val);
    let plan = compile_lathe(&expanded);
    let (nc, _smap) = post_lathe(&plan, "syntec_22ta", None, 5001).expect("post_lathe");

    // 1. Compiler roughing respects TurningToolEnvelope trailing-edge clearance and must NOT
    // plunge into the Z=-15 front flange at Z-16.75 like v0.13.0 did.
    assert!(
        !nc.contains("Z-16.75"),
        "compiler turn_rough should respect CNMG trailing-edge clearance instead of plunging at Z-16.75:\n{nc}"
    );

    // 2. Direct post-G-code replay MUST catch the finish insert-wedge gouge (CNC-GC06)
    // at X24. Z-15.8 with accurate radial penetration (~6.9–8.0 mm) and exact 1-based NC line.
    let gcode = CompiledGcode::Single(nc.clone());
    let report = verify_compiled_gcode(
        &expanded,
        &plan,
        &gcode,
        "syntec_22ta",
        None,
        SimResolution::Standard,
    );
    assert!(!report.ok, "expected CNC-GC06 gouge failure on Issue #20 finish pass");
    assert!(report.issues.iter().any(|i| i.code == "CNC-GC06"));
    let fin_gouge = report
        .gouges
        .iter()
        .find(|g| g.rule == "part_gouge_od_finish")
        .expect("expected part_gouge_od_finish finding on Issue #20");
    assert!(
        (6.8..=8.1).contains(&fin_gouge.depth_mm),
        "expected Issue #20 radial insert-wedge gouge ~6.9..=8.0 mm, got {:.3} mm ({})",
        fin_gouge.depth_mm,
        fin_gouge.message
    );
    assert!(fin_gouge.gcode_line > 0, "expected 1-based NC line number");
    let flagged_nc_line = nc
        .lines()
        .nth(fin_gouge.gcode_line - 1)
        .unwrap_or("");
    assert!(
        flagged_nc_line.contains("X24.") || flagged_nc_line.contains("Z-35."),
        "expected exact NC line for recess bottom cut (L{}), got: '{}'",
        fin_gouge.gcode_line,
        flagged_nc_line
    );

    // 3. Roughing insert-wedge gouge check: inject Issue #20's v0.13.0 roughing plunge
    // (`G00 Z-16.75` / `G01 X24.5 F0.125`) into both direct NC replay AND MotionPlan,
    // verifying `CNC-GC06` (`part_gouge_od_turn`) catches it with exact line number & depth.
    let mut rough_inject_line = 0usize;
    let mut mutated_lines: Vec<String> = Vec::new();
    let mut injected = false;
    for line in nc.lines() {
        mutated_lines.push(line.to_string());
        if !injected && line.contains("STEP 1: ROUGH") {
            // Find the first cutting move inside Step 1 later
            continue;
        }
        if !injected && line.starts_with("G01") && line.contains("Z-55.") {
            mutated_lines.push("G00 X49.".into());
            mutated_lines.push("G00 Z-16.75".into());
            mutated_lines.push("G01 X24.5 F0.125".into());
            rough_inject_line = mutated_lines.len();
            mutated_lines.push("G01 Z-34.85 F0.25".into());
            mutated_lines.push("G00 X49.".into());
            injected = true;
        }
    }
    assert!(injected, "failed to locate roughing pass in NC:\n{nc}");
    let mutated_nc = mutated_lines.join("\n") + "\n";
    let rough_report = verify_compiled_gcode(
        &expanded,
        &plan,
        &CompiledGcode::Single(mutated_nc),
        "syntec_22ta",
        None,
        SimResolution::Standard,
    );
    let rough_gouge = rough_report
        .gouges
        .iter()
        .find(|g| g.rule == "part_gouge_od_turn")
        .expect("expected part_gouge_od_turn insert-wedge gouge on roughing plunge");
    assert_eq!(
        rough_gouge.gcode_line, rough_inject_line,
        "expected exact 1-based NC line L{rough_inject_line}, got L{}",
        rough_gouge.gcode_line
    );
    assert!(
        (6.8..=8.1).contains(&rough_gouge.depth_mm),
        "expected roughing insert-wedge radial gouge ~6.9..=8.0 mm, got {:.3} mm",
        rough_gouge.depth_mm
    );

    // Also confirm MotionPlan-level check catches roughing insert-wedge gouge even with empty NC text.
    let mut plan_with_plunge = plan.clone();
    let sample_rough_mv = plan_with_plunge.setups[0]
        .moves
        .iter()
        .find(|m| m.op_kind == "turn_rough" && m.kind == "linear")
        .cloned()
        .expect("turn_rough move");
    plan_with_plunge.setups[0].moves.push(Move {
        kind: "rapid".into(),
        dia: Some(49.0),
        z: Some(-16.75),
        ..sample_rough_mv.clone()
    });
    plan_with_plunge.setups[0].moves.push(Move {
        kind: "linear".into(),
        dia: Some(24.5),
        z: Some(-16.75),
        ..sample_rough_mv
    });
    let mp_report = verify_compiled_gcode(
        &expanded,
        &plan_with_plunge,
        &CompiledGcode::Single(String::new()),
        "syntec_22ta",
        None,
        SimResolution::Standard,
    );
    assert!(
        mp_report
            .gouges
            .iter()
            .any(|g| g.rule == "part_gouge_od_turn" && (6.8..=8.1).contains(&g.depth_mm)),
        "expected MotionPlan roughing wedge gouge ~6.9..=8.0 mm, got: {:?}",
        mp_report.gouges
    );
}

#[test]
fn vnmg_35deg_clears_35deg_back_taper_while_cnmg_80deg_flags_wedge_gouge() {
    // 35-degree falling back-taper from Ø40 at Z=-15 to Ø24 at Z=-26.425 (radial drop 8mm / tan(35°) = 11.425mm)
    let make_src = |insert: &str, approach: &str| {
        format!(
            r#"clearnc v1
program "Back_Taper_35deg" {{
  flavor:   lathe
  units:    metric
  material: "EN8" (180 HB)
}}
stock {{ form: round_bar, dia: 44mm, stick_out: 70mm }}
tools {{
  tool finisher {{ type: od_turn, insert: "{insert}", hand: right, nose_rad: 0.4mm, approach: {approach} }}
}}
profile tapered_waist (side: od) {{
  start dia 0mm,  z 0mm
  line  dia 40mm, z 0mm
  line  dia 40mm, z -15mm
  line  dia 24mm, z -26.425mm
  line  dia 24mm, z -38mm
  line  dia 40mm, z -38mm
  line  dia 40mm, z -52mm
}}
setup "Op 1" {{
  workholding {{ chuck: hard_3jaw, grip_len: 18mm, jaw_face_z: -58mm }}
  datum {{ z_zero: finished_front_face }}
  safety {{ safe_index: (dia 150mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2500 rpm }}
  step "Rough" {{
    turn_rough {{ tool: finisher, profile: tapered_waist, doc: 2.0mm, leave_dia: 0.4mm, leave_z: 0.15mm, speed: 180 m/min, feed: 0.20 mm/rev, coolant: flood }}
  }}
  step "Finish" {{
    turn_finish {{ tool: finisher, profile: tapered_waist, speed: 220 m/min, feed: 0.12 mm/rev, coolant: flood }}
  }}
}}
"#
        )
    };

    // 1. VNMG160404 (35° included, 93° approach -> 52° trailing clearance) MUST clear 35° back-taper with 0 gouges!
    let vnmg_src = make_src("VNMG160404", "93deg");
    let vnmg_res = compile_program_full(&vnmg_src, Some("syntec_22ta"), None, None, Some(false), Some("standard"));
    assert!(
        vnmg_res.ok,
        "VNMG160404 should pass 35° back-taper cleanly:\n{}",
        vnmg_res.validation.format_human()
    );
    let vnmg_gv = vnmg_res.gcode_verification.as_ref().expect("gcode_verification");
    assert!(
        vnmg_gv.ok && vnmg_gv.part_gouges_total == 0,
        "VNMG160404 should have 0 gouges on 35° back-taper, got: {:?}",
        vnmg_gv.gouges
    );

    // 2. CNMG120404 (80° included, 95° approach -> 5° trailing clearance) MUST flag a CNC-GC06 insert-wedge gouge
    // on the exact same 35° back-taper even when validator is bypassed!
    let cnmg_src = make_src("CNMG120404", "95deg");
    let ast = parse(&cnmg_src).expect("parse cnmg taper");
    let mut val = ValidationReport::default();
    let expanded = expand_program(&ast, &mut val);
    let plan = compile_lathe(&expanded);
    let (nc, _) = post_lathe(&plan, "syntec_22ta", None, 5001).expect("post cnmg taper");
    let cnmg_gv = verify_compiled_gcode(
        &expanded,
        &plan,
        &CompiledGcode::Single(nc),
        "syntec_22ta",
        None,
        SimResolution::Standard,
    );
    assert!(!cnmg_gv.ok, "CNMG120404 must fail CNC-GC06 gouge check on 35° back-taper");
    assert!(
        cnmg_gv
            .gouges
            .iter()
            .any(|g| g.rule == "part_gouge_od_finish" && g.depth_mm > 3.0),
        "expected >3.0mm insert-wedge gouge for CNMG120404 on 35° taper, got: {:?}",
        cnmg_gv.gouges
    );
}

#[test]
fn left_and_neutral_hand_finish_passes_apply_accurate_nose_radius_compensation() {
    // 1. hand: left (Tip 4 OD: mirrored Z offset = nose_center + (+R, -R))
    // On a true left-hand back-turning profile feeding +Z (away from chuck) from Z=-40 toward Z=-5
    // with a chuck-facing (-Z-facing) 90° rising shoulder at Z=-20 (Ø36 -> Ø40) and corner chamfers:
    // - Leading approach (93°) clears the 90° chuck-facing shoulder at Z=-20 cleanly!
    // - Tip 4 rolls the chamfer corners with R0.4 and shifts Z by +2R relative to Tip 3!
    let left_src = r#"clearnc v1
program "Left_Hand_Comp" {
  flavor:   lathe
  units:    metric
  material: "EN8"
}
stock { form: round_bar, dia: 40.5mm, stick_out: 60mm }
tools {
  tool od_left { type: od_turn, insert: "VNMG160404", hand: left, nose_rad: 0.4mm, approach: 93deg }
}
profile back_step (side: od) {
  start dia 36mm, z -40mm
  line  dia 36mm, z -20mm   chamfer 1.0mm
  line  dia 40mm, z -20mm   chamfer 1.0mm
  line  dia 40mm, z -5mm
}
setup "Op 1" {
  workholding { chuck: hard_3jaw, grip_len: 18mm, jaw_face_z: -50mm }
  datum { z_zero: finished_front_face }
  safety { safe_index: (dia 150mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2500 rpm }
  step "Left-hand finish" {
    turn_finish { tool: od_left, profile: back_step, speed: 200 m/min, feed: 0.12 mm/rev, coolant: flood }
  }
}
"#;
    let left_res = compile_program_full(left_src, Some("syntec_22ta"), None, None, Some(false), Some("standard"));
    assert!(
        left_res.ok,
        "left-hand finish should compile cleanly:\n{}",
        left_res.validation.format_human()
    );
    let CompiledGcode::Single(left_nc) = left_res.gcode.as_ref().expect("left gcode") else {
        panic!("expected single lathe gcode");
    };
    // Must roll corners with R0.4 (NOT raw uncompensated profile!) and shift Z for Tip 4
    // (nose center at Z=-40 -> Tip 4 Z = -39.6; nose center at Z=-5 -> Tip 4 Z = -4.6)
    assert!(
        left_nc.contains("R0.4"),
        "hand: left finish must emit nose-radius corner-rolling arc R0.4:\n{left_nc}"
    );
    assert!(
        left_nc.contains("Z-39.6") || left_nc.contains("Z-4.6"),
        "hand: left finish must apply mirrored Tip-4 Z offset:\n{left_nc}"
    );
    let left_gv = left_res.gcode_verification.as_ref().expect("left gv");
    assert!(
        left_gv.ok && left_gv.part_gouges_total == 0,
        "hand: left finish must pass gouge verification with 0 gouges, got: {:?}",
        left_gv.gouges
    );

    // 2. hand: neutral (Tip 8 OD: radial-only nose compensation with ZERO Z-shift from nose center!)
    // On a profile with 45° front chamfer and symmetric 30° tapers using VNMG160404 neutral (72.5° approach/trailing):
    // - 45° chamfer start (Ø36, Z0): outward normal (+1/√2, +1/√2) -> nose center Z = +0.283 -> Tip 8 Z = +0.283 (zero Z-shift!)
    // - Rolls corners with R0.4 arc!
    // - Ends on Ø40 cylinder at Z-52. (zero Z-shift from nose center, unlike Tip 3's Z-52.4 or Tip 4's Z-51.6!)
    let neutral_src = r#"clearnc v1
program "Neutral_Hand_Comp" {
  flavor:   lathe
  units:    metric
  material: "EN8"
}
stock { form: round_bar, dia: 40.5mm, stick_out: 65mm }
tools {
  tool od_neutral { type: od_turn, insert: "VNMG160404", hand: neutral, nose_rad: 0.4mm }
}
profile sym_groove (side: od) {
  start dia 36mm, z 0mm
  line  dia 40mm, z -2mm
  line  dia 40mm, z -15mm
  line  dia 36mm, z -22mm
  line  dia 36mm, z -32mm
  line  dia 40mm, z -39mm
  line  dia 40mm, z -52mm
}
setup "Op 1" {
  workholding { chuck: hard_3jaw, grip_len: 18mm, jaw_face_z: -58mm }
  datum { z_zero: finished_front_face }
  safety { safe_index: (dia 150mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2500 rpm }
  step "Neutral finish" {
    turn_finish { tool: od_neutral, profile: sym_groove, speed: 200 m/min, feed: 0.12 mm/rev, coolant: flood }
  }
}
"#;
    let neutral_res = compile_program_full(neutral_src, Some("syntec_22ta"), None, None, Some(false), Some("standard"));
    assert!(
        neutral_res.ok,
        "neutral-hand finish should compile cleanly:\n{}",
        neutral_res.validation.format_human()
    );
    let CompiledGcode::Single(neutral_nc) = neutral_res.gcode.as_ref().expect("neutral gcode") else {
        panic!("expected single lathe gcode");
    };
    assert!(
        neutral_nc.contains("R0.4"),
        "hand: neutral finish must emit nose-radius corner-rolling arc R0.4:\n{neutral_nc}"
    );
    assert!(
        neutral_nc.contains("Z0.283") && neutral_nc.contains("Z-52."),
        "hand: neutral (Tip 8) must apply radial-only comp with zero Z-shift from nose center (Z0.283 chamfer start, Z-52. end):\n{neutral_nc}"
    );
    let neutral_gv = neutral_res.gcode_verification.as_ref().expect("neutral gv");
    assert!(
        neutral_gv.ok && neutral_gv.part_gouges_total == 0,
        "hand: neutral finish must pass gouge verification with 0 gouges, got: {:?}",
        neutral_gv.gouges
    );
}

#[test]
fn upright_tool_mounting_emits_m04_across_all_lathe_dialects() {
    let src = r#"clearnc v1
program "Upright_M04_Check" {
  flavor:   lathe
  units:    metric
  material: "EN8"
}
stock { form: round_bar, dia: 40mm, stick_out: 50mm }
tools {
  tool od_upright { type: od_turn, insert: "VNMG160404", hand: right, mounting: upright, nose_rad: 0.4mm, approach: 93deg }
}
profile shaft (side: od) {
  start dia 0mm,  z 0mm
  line  dia 36mm, z 0mm
  line  dia 36mm, z -30mm
}
setup "Op 1" {
  workholding { chuck: hard_3jaw, grip_len: 18mm, jaw_face_z: -42mm }
  datum { z_zero: finished_front_face }
  safety { safe_index: (dia 140mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2500 rpm }
  step "Finish" {
    turn_finish { tool: od_upright, profile: shaft, speed: 200 m/min, feed: 0.12 mm/rev, coolant: flood }
  }
}
"#;

    // Bypass validator in case `mounting` schema is in-flight or validated; test compiler + all 4 post dialects!
    let ast = parse(src).expect("parse upright tool");
    let mut val = ValidationReport::default();
    let expanded = expand_program(&ast, &mut val);
    let plan = compile_lathe(&expanded);
    assert!(
        plan.setups[0]
            .moves
            .iter()
            .any(|m| m.kind == "spindle" && m.spindle_dir.as_deref() == Some("ccw")),
        "expected spindle_dir = 'ccw' for upright mounting on rear slant-bed lathe"
    );

    let (iso_nc, _) = post_lathe(&plan, "syntec_22ta", None, 5001).expect("iso post");
    assert!(iso_nc.contains("G96 S200 M04"), "ISO must emit M04:\n{iso_nc}");

    let (haas_nc, _) = post_lathe(&plan, "haas_st20", None, 5001).expect("haas post");
    assert!(haas_nc.contains("G96 S200 M04"), "Haas must emit M04:\n{haas_nc}");

    let (siemens_nc, _) = post_lathe(&plan, "siemens_828d_lathe", None, 5001).expect("siemens post");
    assert!(siemens_nc.contains("G96 S200 M4"), "Siemens must emit M4:\n{siemens_nc}");

    let (okuma_nc, _) = post_lathe(&plan, "okuma_lb3000_ex2", None, 5001).expect("okuma post");
    assert!(okuma_nc.contains("G96 S200 M04"), "Okuma must emit M04:\n{okuma_nc}");
}

#[test]
fn millturn_insert_wedge_gouge_replay_catches_square_od_recess() {
    let mt_src = r#"clearnc v1
program "MT_Recess_Proof" {
  flavor:   mill_turn
  units:    metric
  material: "4140"
}
machine {
  kinematics: integrex_mill_turn_bc
  b_limits:   -30deg..210deg
  c_limits:   -360deg..360deg
  has_sub_spindle: true
  clearance_sphere_rad: 150mm
}
stock { form: round_bar, dia: 45mm, stick_out: 75mm }
tools {
  tool od_finish { type: od_turn, insert: "CNMG120404", hand: right, nose_rad: 0.4mm, approach: 95deg }
}
profile waist (side: od) {
  start dia 0mm,  z 0mm
  line  dia 40mm, z 0mm
  line  dia 40mm, z -15mm
  line  dia 24mm, z -15mm
  line  dia 24mm, z -35mm
  line  dia 40mm, z -35mm
  line  dia 40mm, z -55mm
}
setup "Op 1" {
  workholding { main_chuck: hard_3jaw, grip_len: 18mm, jaw_face_z: -62mm }
  datum { work_offset: G54 }
  safety { safe_index: (dia 150mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2800 rpm }
  step "Finish OD" {
    turn_finish { tool: od_finish, profile: waist, speed: 200 m/min, feed: 0.12 mm/rev, coolant: flood }
  }
}
"#;
    let ast = parse(mt_src).expect("parse mt recess");
    let mut val = ValidationReport::default();
    let expanded = expand_program(&ast, &mut val);
    let plan = compile_millturn(&expanded);
    let (nc_map, _) = post_millturn(&plan, "mazak_integrex_i200st", None, 6001).expect("post_millturn");
    let report = verify_compiled_gcode(
        &expanded,
        &plan,
        &CompiledGcode::Setups(nc_map),
        "mazak_integrex_i200st",
        None,
        SimResolution::Standard,
    );
    assert!(!report.ok, "mill-turn direct G-code replay must catch CNMG square recess wedge gouge");
    assert!(
        report
            .gouges
            .iter()
            .any(|g| g.rule == "part_gouge_od_finish" && (6.8..=8.1).contains(&g.depth_mm) && g.gcode_line > 0),
        "expected ~6.9..=8.0 mm mill-turn insert-wedge gouge with exact NC line, got: {:?}",
        report.gouges
    );
}

#[test]
fn all_turning_and_millturn_builtin_examples_have_zero_gouges() {
    let cases: &[(&str, &str)] = &[
        ("drive_shaft_lathe.cnc", "syntec_22ta"),
        ("drive_shaft_lathe.cnc", "haas_st20"),
        ("drive_shaft_lathe.cnc", "siemens_828d_lathe"),
        ("drive_shaft_lathe.cnc", "okuma_lb3000_ex2"),
        ("tailstock_shaft_lathe.cnc", "syntec_22ta"),
        ("tailstock_shaft_lathe.cnc", "okuma_lb3000_ex2"),
        ("drive_hub_integrex_i200st.cnc", "mazak_integrex_i200st"),
        ("drive_hub_integrex_i200st.cnc", "okuma_multus_u3000"),
    ];
    let ex_dir = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("examples");
    for &(file, ctrl) in cases {
        let src = std::fs::read_to_string(ex_dir.join(file)).expect("read example");
        let res = compile_program_full(&src, Some(ctrl), None, None, Some(false), Some("standard"));
        assert!(
            res.ok,
            "{file} on {ctrl} failed:\n{}",
            res.validation.format_human()
        );
        let gv = res.gcode_verification.as_ref().expect("gcode_verification");
        assert!(
            gv.ok && gv.part_gouges_total == 0,
            "{file} on {ctrl} reported unexpected gouges: {:?}",
            gv.gouges
        );
    }
}
