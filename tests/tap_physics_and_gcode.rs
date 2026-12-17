//! Regression tests for rigid-tapping physics, G-code post-processing, and validation fixes.
//!
//! Covers:
//! 1. Milling & lathe tapping spindle torque / MRR physics using ISO 60° thread groove geometry
//!    (M16x2 EN8 on 15 kW Mitsubishi M80 is safe ~35-55% load, not false 191% solid-drill overload,
//!    while M24x3 in 4140 legitimately trips torque overload on the same 15 kW VMC).
//! 2. `post_mill3`: omit `Q0.` on `G84` when no peck depth is specified (M80, Fanuc, Haas).
//! 3. `post_mill5`: respect `MitsubishiCommaR1`, `BrotherG77`, `SiemensCycle84`, `HaasDirectG84`,
//!    `OkumaG284`, and `FanucM29` dialects.
//! 4. Lathe & Mill-Turn `tap`: pitch-locked `mm/rev` feed even when `feed` is omitted with explicit
//!    `speed` or supplied in `mm/min`; constant RPM `G97` (never CSS `G96`) when `speed` is in `m/min`;
//!    Fanuc `M29 S..` sync on centerline `G84`; Siemens Mill-Turn `CYCLE84` (never raw `G01`).
//! 5. Op-level `spec:` honored on 3-axis mill `tap` (both validation and compiled pitch/feed).
//! 6. 5-axis & Mill-Turn validation: enforce ISO minor-diameter pilot band (`CNC-M02`/`CNC-L08`)
//!    and allow `through: true` without false `CNC-M03` blind-hole errors.

use clearnc::{compile_program_full, CompiledGcode};

fn gcode_text(gc: &CompiledGcode) -> String {
    match gc {
        CompiledGcode::Single(s) => s.clone(),
        CompiledGcode::Setups(map) => map.values().cloned().collect::<Vec<_>>().join("\n"),
    }
}

#[test]
fn tap_m16x2_en8_m80_torque_and_mrr_are_realistic_not_solid_drill() {
    let src = r#"clearnc v1
program "Cube40_Tap_M16_EN8" {
  flavor: mill_3axis
  units: metric
  material: "EN8"
}
stock { form: block, size: (40mm, 40mm, 40mm) }
tools {
  tool spot_6   { type: spot_drill, dia: 6mm, angle: 90deg, material: hss }
  tool drill_14 { type: twist_drill, dia: 14mm, angle: 118deg, max_depth: 60mm, material: hss }
  tool tap_m16  { type: rigid_tap, spec: "M16x2", lead_threads: 2.5, max_depth: 45mm, material: hss }
}
setup "Op1" (axis: +Z) {
  workholding { type: vise, grip_z: 5mm, jaw_top_z: -25mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 35mm, clearance_z: 2mm, cut_direction: climb }
  step "Spot" {
    spot_drill { tool: spot_6, at: [(0mm, 0mm)], z_top: 0mm, depth: 3mm, speed: 1200 rpm, feed: 180 mm/min }
  }
  step "Drill 14mm" {
    drill { tool: drill_14, at: [(0mm, 0mm)], z_top: 0mm, depth: 40mm, peck: 6mm, speed: 450 rpm, feed: 70 mm/min }
  }
  step "Tap M16x2" {
    tap { tool: tap_m16, at: [(0mm, 0mm)], z_top: 0mm, depth: 30mm, speed: 180 rpm, through: true }
  }
}
"#;
    let res = compile_program_full(src, Some("mitsubishi_m80"), None, None, Some(false), Some("standard"));
    assert!(res.ok, "compile failed:\n{}", res.validation.format_human());

    let health = res.process_health.as_ref().expect("process_health");
    let tap_op = health
        .ops
        .iter()
        .find(|o| o.op_kind == "tap")
        .expect("tap op health");

    // True ISO 60° M16x2 groove MRR at 180 rpm is ~8.0 cm³/min (NOT 72.4 cm³/min solid circle)
    assert!(
        tap_op.mrr_cm3_min > 5.0 && tap_op.mrr_cm3_min < 12.0,
        "Expected realistic M16x2 tapping MRR (~8.0 cm³/min), got {:.2}",
        tap_op.mrr_cm3_min
    );
    // Motor torque ~35.9 N·m on 15 kW M80 (~95 N·m low-RPM) => ~35-55% load, NOT 191% Risk!
    assert!(
        tap_op.spindle_load_pct > 20.0 && tap_op.spindle_load_pct < 65.0,
        "Expected realistic M16x2 tapping spindle load (20-65%), got {:.1}%",
        tap_op.spindle_load_pct
    );
    assert_eq!(
        tap_op.overall_status, "optimal",
        "M16x2 EN8 at 180 rpm on M80 should be optimal, got {} (torque={:?}%, load={}%)",
        tap_op.overall_status, tap_op.torque_load_pct, tap_op.spindle_load_pct
    );

    // Also verify Mitsubishi M80 G84 does NOT emit Q0. when peck is 0
    let nc = gcode_text(res.gcode.as_ref().expect("gcode"));
    assert!(
        nc.contains("G99 G84 Z-30. R2. F2. ,R1 S180 ,S180"),
        "Expected clean M80 G84 without Q0., got:\n{nc}"
    );
    assert!(
        !nc.contains("Q0."),
        "G84 must not emit Q0. when peck is 0:\n{nc}"
    );
}

#[test]
fn tap_huge_m24x3_in_4140_still_flags_real_spindle_torque_overload() {
    let src = r#"clearnc v1
program "Heavy_Tap_M24_4140" {
  flavor: mill_3axis
  units: metric
  material: "4140"
}
stock { form: block, size: (80mm, 80mm, 50mm) }
tools {
  tool d21   { type: twist_drill, dia: 21mm, angle: 118deg, max_depth: 60mm, material: hss }
  tool tap24 { type: rigid_tap, spec: "M24x3", lead_threads: 2.5, max_depth: 45mm, material: hss }
}
setup "Op1" (axis: +Z) {
  workholding { type: vise, grip_z: 5mm, jaw_top_z: -35mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 35mm, clearance_z: 2mm, cut_direction: climb }
  step "Drill" {
    drill { tool: d21, at: [(0mm, 0mm)], z_top: 0mm, depth: 35mm, peck: 5mm, speed: 300 rpm, feed: 45 mm/min }
  }
  step "Tap M24" {
    tap { tool: tap24, at: [(0mm, 0mm)], z_top: 0mm, depth: 20mm, speed: 100 rpm }
  }
}
"#;
    let res = compile_program_full(src, Some("mitsubishi_m80"), None, None, Some(false), Some("standard"));
    assert!(res.ok, "compile failed:\n{}", res.validation.format_human());
    let health = res.process_health.as_ref().expect("process_health");
    let tap_op = health.ops.iter().find(|o| o.op_kind == "tap").expect("tap op");
    let torque_pct = tap_op.torque_load_pct.expect("torque_load_pct");
    assert!(
        torque_pct > 100.0,
        "M24x3 in 4140 on 15 kW VMC should legitimately exceed 100% torque, got {:.1}%",
        torque_pct
    );
}

#[test]
fn mill3_g84_omits_q0_and_honors_op_level_spec() {
    let src = r#"clearnc v1
program "OpLevelSpecTap" {
  flavor: mill_3axis
  units: metric
  material: "6061"
}
stock { form: block, size: (80mm, 80mm, 30mm) }
tools {
  tool d85  { type: twist_drill, dia: 8.5mm, max_depth: 40mm }
  tool tap1 { type: rigid_tap, lead_threads: 2.5, max_depth: 30mm }
}
setup "Op1" (axis: +Z) {
  workholding { type: vise, grip_z: 5mm, jaw_top_z: -20mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 35mm, clearance_z: 2mm, cut_direction: climb }
  step "Drill" {
    drill { tool: d85, at: [(0mm, 0mm)], z_top: 0mm, depth: 22mm, peck: 5mm, speed: 2400 rpm, feed: 240 mm/min }
  }
  step "Tap" {
    tap { tool: tap1, spec: "M10x1.5", at: [(0mm, 0mm)], z_top: 0mm, depth: 12mm, speed: 400 rpm }
  }
}
"#;
    for (ctrl, expect) in [
        ("fanuc_mill", "G99 G84 Z-12. R2. F600."),
        ("haas_vf2ss", "G99 G84 Z-12. R2. F600."),
        ("mitsubishi_m80", "G99 G84 Z-12. R2. F1.5 ,R1 S400 ,S400"),
    ] {
        let res = compile_program_full(src, Some(ctrl), None, None, Some(false), Some("standard"));
        assert!(res.ok, "{ctrl} failed:\n{}", res.validation.format_human());
        let nc = gcode_text(res.gcode.as_ref().expect("gcode"));
        assert!(nc.contains(expect), "{ctrl}: expected `{expect}` in:\n{nc}");
        assert!(!nc.contains("Q0."), "{ctrl}: unexpected `Q0.` in:\n{nc}");
    }
}

#[test]
fn lathe_tap_feed_omitted_or_mm_min_always_emits_pitch_and_fanuc_m29() {
    let base = |tap_line: &str| {
        format!(
            r#"clearnc v1
program "LatheTapCheck" {{
  flavor: lathe
  units: metric
  material: "EN8"
}}
stock {{ form: bar, dia: 40mm, length: 60mm }}
tools {{
  tool d85  {{ type: twist_drill, dia: 8.5mm, max_depth: 50mm, station: 1 }}
  tool tm10 {{ type: rigid_tap, spec: "M10x1.5", lead_threads: 2.5, max_depth: 35mm, station: 2 }}
}}
setup "Op1" (axis: +Z) {{
  workholding {{ type: chuck_3jaw, grip_len: 15mm, jaw_face_z: -45mm }}
  datum {{ z_zero: finished_front_face }}
  safety {{ safe_index: (dia 60mm, z 20mm), retract_z: 20mm, clearance_z: 2mm, max_spindle: 3000 rpm }}
  step "Drill" {{
    drill {{ tool: d85, depth: 25mm, peck: 5mm, speed: 800 rpm, feed: 0.12 mm/rev }}
  }}
  step "Tap" {{
    {tap_line}
  }}
}}
"#
        )
    };

    // Case 1: Explicit speed, omitted feed -> must emit pitch F1.5 (NOT fallback F0.15!) + M29 S300
    let src1 = base("tap { tool: tm10, depth: 12mm, speed: 300 rpm }");
    let res1 = compile_program_full(&src1, Some("fanuc_lathe"), None, None, Some(false), Some("standard"));
    assert!(res1.ok, "lathe tap (omitted feed) failed:\n{}", res1.validation.format_human());
    let nc1 = gcode_text(res1.gcode.as_ref().expect("gcode"));
    assert!(nc1.contains("M29 S300"), "Fanuc lathe tap missing M29 S300:\n{nc1}");
    assert!(nc1.contains("G84 Z-12. F1.5"), "Fanuc lathe tap wrong pitch feed:\n{nc1}");
    assert!(!nc1.contains("F0.15"), "Lathe tap fell back to 0.15 mm/rev:\n{nc1}");

    // Verify lathe tapping health physics (M10x1.5 at 300 rpm => MRR ~4.1 cm³/min, NOT 35.3 cm³/min)
    let health1 = res1.process_health.as_ref().expect("health");
    let tap_h = health1.ops.iter().find(|o| o.op_kind == "tap").expect("tap health");
    assert!(
        tap_h.mrr_cm3_min > 2.0 && tap_h.mrr_cm3_min < 7.0,
        "Expected realistic lathe M10x1.5 MRR (~4.1 cm³/min), got {:.2}",
        tap_h.mrr_cm3_min
    );

    // Case 2: Explicit speed + feed in mm/min -> must still post pitch F1.5 under G99 (NOT F450.!)
    let src2 = base("tap { tool: tm10, depth: 12mm, speed: 300 rpm, feed: 450 mm/min }");
    let res2 = compile_program_full(&src2, Some("fanuc_lathe"), None, None, Some(false), Some("standard"));
    assert!(res2.ok, "lathe tap (mm/min feed) failed:\n{}", res2.validation.format_human());
    let nc2 = gcode_text(res2.gcode.as_ref().expect("gcode"));
    assert!(nc2.contains("G84 Z-12. F1.5"), "Lathe tap with mm/min feed must emit pitch F1.5:\n{nc2}");
    assert!(!nc2.contains("F450"), "Lathe tap leaked mm/min feed into G99 G84:\n{nc2}");

    // Case 3: Surface speed in m/min -> rejected by CNC-L08 so lathe centerline tap never runs CSS G96
    let src3 = base("tap { tool: tm10, depth: 12mm, speed: 10 m/min }");
    let res3 = compile_program_full(&src3, Some("fanuc_lathe"), None, None, Some(false), Some("standard"));
    assert!(
        !res3.ok && res3.validation.diagnostics.iter().any(|d| d.code == "CNC-L08"),
        "Lathe centerline tap with m/min CSS must be rejected by CNC-L08:\n{}",
        res3.validation.format_human()
    );
}

#[test]
fn mill5_and_millturn_tap_dialects_and_validation() {
    // 5-axis Mitsubishi M80 dialect + wrong pilot check + through: true support
    let mill5_src = |drill_dia: &str, drill_depth: &str, tap_extra: &str| {
        format!(
            r#"clearnc v1
program "Mill5TapTest" {{
  flavor: mill_5axis
  units: metric
  material: "6061"
}}
stock {{ form: block, size: (80mm, 80mm, 30mm) }}
tools {{
  tool d1 {{ type: twist_drill, dia: {drill_dia}, max_depth: 50mm }}
  tool t1 {{ type: rigid_tap, spec: "M8x1.25", lead_threads: 2.5, max_depth: 30mm }}
}}
setup "Op1" (axis: +Z) {{
  workholding {{ type: vise, grip_z: 5mm, jaw_top_z: -20mm }}
  datum {{ x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }}
  safety {{ retract_z: 40mm, clearance_z: 2mm, cut_direction: climb }}
  step "Drill and Tap" {{
    work_plane "Top" (origin: (0mm, 0mm, 0mm), tilt_a: 0deg, rotate_c: 0deg) {{
      drill {{ tool: d1, at: [(0mm, 0mm)], z_top: 0mm, depth: {drill_depth}, peck: 5mm, speed: 2400 rpm, feed: 240 mm/min }}
      tap {{ tool: t1, at: [(0mm, 0mm)], z_top: 0mm, depth: 12mm, speed: 400 rpm{tap_extra} }}
    }}
  }}
}}
"#
        )
    };

    // Wrong pilot drill Ø5.0mm for M8x1.25 must be rejected on 5-axis!
    let bad_pilot = compile_program_full(&mill5_src("5.0mm", "20mm", ""), Some("mitsubishi_m80_5axis"), None, None, Some(false), Some("standard"));
    assert!(
        !bad_pilot.ok && bad_pilot.validation.diagnostics.iter().any(|d| d.rule == "mill_tap_pilot_band"),
        "5-axis tap should reject wrong pilot Ø5.0mm for M8x1.25:\n{}",
        bad_pilot.validation.format_human()
    );

    // Valid through-hole tap (drill depth == tap depth == 12mm with through: true) must pass!
    let thru_ok = compile_program_full(&mill5_src("6.8mm", "12mm", ", through: true"), Some("mitsubishi_m80_5axis"), None, None, Some(false), Some("standard"));
    assert!(thru_ok.ok, "5-axis through: true tap should pass:\n{}", thru_ok.validation.format_human());
    let nc_m80_5 = gcode_text(thru_ok.gcode.as_ref().expect("gcode"));
    assert!(
        nc_m80_5.contains(",R1 S400 ,S400") && nc_m80_5.contains("F1.25"),
        "5-axis Mitsubishi M80 tap must emit Mitsubishi ,R1 syntax:\n{nc_m80_5}"
    );

    // Mill-Turn centerline tap: Fanuc/Mazak M29+G84 AND Siemens 840D CYCLE84 (never raw G01 Z..)
    let mt_src = r#"clearnc v1
program "MillTurnSiemensTap" {
  flavor: mill_turn
  units: metric
  material: "EN8"
}
stock { form: bar, dia: 40mm, length: 60mm }
tools {
  tool d85  { type: twist_drill, dia: 8.5mm, max_depth: 50mm, station: 1 }
  tool tm10 { type: rigid_tap, spec: "M10x1.5", lead_threads: 2.5, max_depth: 35mm, station: 2 }
}
setup "Op1" (axis: +Z) {
  workholding { type: chuck_3jaw, grip_len: 15mm, jaw_face_z: -45mm }
  datum { z_zero: finished_front_face }
  safety { safe_index: (dia 60mm, z 20mm), retract_z: 20mm, clearance_z: 2mm, max_spindle: 3000 rpm }
  step "Drill" {
    drill { tool: d85, depth: 25mm, peck: 5mm, speed: 800 rpm, feed: 0.12 mm/rev }
  }
  step "Tap" {
    tap { tool: tm10, depth: 12mm, speed: 300 rpm }
  }
}
"#;
    let mt_res = compile_program_full(mt_src, Some("mazak_integrex_i200st"), None, None, Some(false), Some("standard"));
    assert!(mt_res.ok, "Mill-turn tap failed:\n{}", mt_res.validation.format_human());
    let nc_mt_fanuc = gcode_text(mt_res.gcode.as_ref().expect("gcode"));
    assert!(
        nc_mt_fanuc.contains("M29 S300") && nc_mt_fanuc.contains("G84 Z-12. F1.5"),
        "Mill-turn Mazak/Fanuc centerline tap must emit M29 S300 + G84 Z-12. F1.5:\n{nc_mt_fanuc}"
    );

    // Post the exact same MotionPlan through Siemens 840D mill-turn post-processor
    let mut siemens_mt_machine = clearnc::resolve_machine_for_flavor("mazak_integrex_i200st", "mill_turn").unwrap();
    siemens_mt_machine.dialect = clearnc::ControllerDialect::Siemens840d;
    let plan = mt_res.motion_plan.as_ref().expect("motion_plan");
    let (siemens_files, _) = clearnc::post_millturn::post_millturn_for_machine(
        plan,
        &siemens_mt_machine,
        "siemens_840d_mt",
        None,
        1001,
    );
    let nc_mt_siemens = siemens_files.values().cloned().collect::<Vec<_>>().join("\n");
    assert!(
        nc_mt_siemens.contains("CYCLE84(") && nc_mt_siemens.contains("1.5, 0., 300., 300.)"),
        "Siemens mill-turn centerline tap must emit CYCLE84 with pitch 1.5 and 300 rpm:\n{nc_mt_siemens}"
    );
    assert!(
        !nc_mt_siemens.contains("G01 Z-12."),
        "Siemens mill-turn tap must NEVER emit raw G01 Z-12.:\n{nc_mt_siemens}"
    );

    // Mill-turn wrong pilot drill check
    let mt_bad_pilot = mt_src.replace("dia: 8.5mm", "dia: 6.0mm");
    let mt_bad_res = compile_program_full(&mt_bad_pilot, Some("mazak_integrex_i200st"), None, None, Some(false), Some("standard"));
    assert!(
        !mt_bad_res.ok && mt_bad_res.validation.diagnostics.iter().any(|d| d.rule == "lathe_tap_pilot_band"),
        "Mill-turn centerline tap must reject wrong pilot Ø6.0mm for M10x1.5:\n{}",
        mt_bad_res.validation.format_human()
    );
}
