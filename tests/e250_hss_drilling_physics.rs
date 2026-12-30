//! Regression tests for E250 / IS2062 / low-carbon gummy steel HSS drilling physics:
//! 1. `"E250"` and `"IS2062"` map to low-carbon ductile steel (`AISI-1018`, 145 HB,
//!    `is_low_carbon_gummy_steel == true`), distinct from medium-carbon `EN8` / `AISI-1045` (200 HB).
//! 2. External-flood HSS twist drilling in E250 auto-derives short chip-breaking pecks
//!    (`0.20–0.45×D`, e.g. `~2.4mm` on Ø8 instead of `10.8mm`), `G73` chip-break mode, and
//!    firmer chip-curling `mm/rev` (`0.12–0.19 mm/rev`).
//! 3. Counter-drilling over an oversized pilot (`pilot_dia > 0.35×D`, e.g. Ø8 -> Ø16) triggers
//!    `CNC-M16` `drill_oversized_pilot_chatter`, derates auto RPM by 25%, and prefers `G73` over `G83`.
//! 4. Unspotted `118°` HSS entry onto raw hot-rolled E250 mill scale triggers `CNC-M14`
//!    `unspotted_hss_mill_scale_entry` and derates auto RPM by 15%.

use clearnc::cutting_physics::MaterialPhysics;
use clearnc::diagnostics::Severity;
use clearnc::turning_geom::is_low_carbon_gummy_steel;
use clearnc::{compile_program_full, validate_source, CompiledGcode};

fn gcode_text(gc: &CompiledGcode) -> String {
    match gc {
        CompiledGcode::Single(s) => s.clone(),
        CompiledGcode::Setups(m) => m.values().cloned().collect::<Vec<_>>().join("\n"),
    }
}

#[test]
fn e250_and_is2062_map_to_low_carbon_gummy_steel_not_en8_1045() {
    let e250 = MaterialPhysics::lookup("E250", None);
    let is2062 = MaterialPhysics::lookup("IS2062", None);
    let en8 = MaterialPhysics::lookup("EN8", None);

    assert_eq!(e250.canonical_grade, "AISI-1018");
    assert_eq!(is2062.canonical_grade, "AISI-1018");
    assert!((e250.hardness_hb - 145.0).abs() < 1e-6);
    assert!((is2062.hardness_hb - 145.0).abs() < 1e-6);

    assert_eq!(en8.canonical_grade, "AISI-1045");
    assert!((en8.hardness_hb - 200.0).abs() < 1e-6);

    assert!(is_low_carbon_gummy_steel("E250"));
    assert!(is_low_carbon_gummy_steel("IS2062 E250B"));
    assert!(!is_low_carbon_gummy_steel("EN8"));
    assert!(!is_low_carbon_gummy_steel("AISI 1045"));
}

#[test]
fn e250_hss_auto_drill_uses_short_chip_break_peck_and_firmer_chip_curling_feed() {
    let src = r#"clearnc v1
program "E250_HSS_Auto_Drill" {
  flavor:   mill_3axis
  units:    metric
  material: "E250"
}
stock { form: block, size: (120mm, 100mm, 32mm) }
tools {
  tool spot_10 { pocket: 1, type: spot_drill, dia: 10mm, angle: 120deg, reach: 35mm, material: carbide }
  tool dr_8    { pocket: 2, type: twist_drill, dia: 8mm, angle: 118deg, max_depth: 40mm, material: hss }
}
points h1 { (0mm, 0mm) }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 8mm, jaw_top_z: -20mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 35mm, clearance_z: 2mm, cut_direction: climb }
  step "Spot and drill Ø8 x 24mm in E250" {
    spot_drill { tool: spot_10, at: h1, z_top: 0mm, depth: 2.0mm }
    drill      { tool: dr_8,    at: h1, z_top: 0mm, depth: 24mm }
  }
}
"#;

    let res = compile_program_full(src, Some("mitsubishi_m80"), None, Some(1001), Some(false), None);
    assert!(res.ok, "Compile failed:\n{}", res.validation.format_human());
    assert!(
        !res.validation
            .diagnostics
            .iter()
            .any(|d| d.rule == "unspotted_hss_mill_scale_entry"),
        "Spotted hole must NOT trigger unspotted_hss_mill_scale_entry: {:?}",
        res.validation.diagnostics
    );

    let plan = res.motion_plan.as_ref().expect("motion_plan");
    let drill_mv = plan.setups[0]
        .moves
        .iter()
        .find(|m| m.op_kind == "drill" && m.kind == "cycle_peck")
        .expect("drill cycle_peck move");

    let peck_mm = drill_mv.meta["peck_mm"].as_f64().expect("peck_mm");
    assert!(
        (1.6..=3.6).contains(&peck_mm),
        "Ø8 HSS in E250 must auto-derive short chip-break peck (1.6–3.6mm, NOT 10.8mm!), got Q={peck_mm:.2}mm"
    );
    assert_eq!(
        drill_mv.meta["peck_mode"].as_str(),
        Some("chip_break"),
        "Ø8 x 24mm in E250 must use chip_break (G73)"
    );

    let rpm = drill_mv.spindle_rpm.expect("spindle_rpm");
    let feed = drill_mv.feed.expect("feed");
    let fpr = feed / rpm;
    assert!(
        (0.115..=0.20).contains(&fpr),
        "Ø8 HSS in E250 must use firmer chip-curling feed (~0.12–0.19 mm/rev), got {fpr:.3} mm/rev (S{rpm:.0} F{feed:.0})"
    );

    let nc = gcode_text(res.gcode.as_ref().unwrap());
    assert!(nc.contains("G73"), "Expected G73 chip-break peck cycle in NC:\n{nc}");
}

#[test]
fn counter_drilling_over_oversized_pilot_warns_derates_rpm_and_uses_g73() {
    let make_src = |use_pilot: bool, depth_mm: f64| {
        let pilot_op = if use_pilot {
            "    drill      { tool: dr_8,  at: h1, z_top: 0mm, depth: 24mm }"
        } else {
            ""
        };
        format!(
            r#"clearnc v1
program "E250_Counter_Drill_Pilot" {{
  flavor:   mill_3axis
  units:    metric
  material: "E250"
}}
stock {{ form: block, size: (140mm, 100mm, 80mm) }}
tools {{
  tool spot_10 {{ pocket: 1, type: spot_drill, dia: 10mm, angle: 120deg, reach: 35mm, material: carbide }}
  tool dr_8    {{ pocket: 2, type: twist_drill, dia: 8mm,  angle: 118deg, max_depth: 50mm, material: hss }}
  tool dr_16   {{ pocket: 3, type: twist_drill, dia: 16mm, angle: 118deg, max_depth: 80mm, material: hss }}
}}
points h1 {{ (0mm, 0mm) }}
setup "Op 1" (axis: +Z) {{
  workholding {{ type: vise, grip_z: 10mm, jaw_top_z: -50mm }}
  datum {{ work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }}
  safety {{ retract_z: 40mm, clearance_z: 2mm, cut_direction: climb }}
  step "Drill Ø16" {{
    spot_drill {{ tool: spot_10, at: h1, z_top: 0mm, depth: 2.0mm }}
{pilot_op}
    drill      {{ tool: dr_16, at: h1, z_top: 0mm, depth: {depth_mm:.1}mm }}
  }}
}}
"#
        )
    };

    // Deep >4xD (68mm on Ø16) with Ø8 pilot (50% D > 35% D)
    let src_piloted = make_src(true, 68.0);
    let src_solid = make_src(false, 68.0);

    let res_piloted = compile_program_full(&src_piloted, Some("mitsubishi_m80"), None, Some(1001), Some(false), None);
    let res_solid = compile_program_full(&src_solid, Some("mitsubishi_m80"), None, Some(1001), Some(false), None);
    assert!(res_piloted.ok, "Compile failed:\n{}", res_piloted.validation.format_human());
    assert!(res_solid.ok);

    // 1. Validation emits CNC-M16 drill_oversized_pilot_chatter
    assert!(
        res_piloted.validation.diagnostics.iter().any(|d| {
            d.severity == Severity::Warning
                && d.code == "CNC-M16"
                && d.rule == "drill_oversized_pilot_chatter"
        }),
        "Expected CNC-M16 drill_oversized_pilot_chatter warning for Ø8 -> Ø16, got:\n{}",
        res_piloted.validation.format_human()
    );

    // 2. RPM derated by ~25% vs solid drilling, and G73 chip_break preferred over G83
    let mv_piloted = res_piloted
        .motion_plan
        .as_ref()
        .unwrap()
        .setups[0]
        .moves
        .iter()
        .filter(|m| m.op_kind == "drill" && m.kind == "cycle_peck")
        .last()
        .expect("piloted Ø16 move");
    let mv_solid = res_solid
        .motion_plan
        .as_ref()
        .unwrap()
        .setups[0]
        .moves
        .iter()
        .filter(|m| m.op_kind == "drill" && m.kind == "cycle_peck")
        .last()
        .expect("solid Ø16 move");

    let rpm_piloted = mv_piloted.spindle_rpm.unwrap();
    let rpm_solid = mv_solid.spindle_rpm.unwrap();
    assert!(
        rpm_piloted <= rpm_solid * 0.80,
        "Counter-drilling Ø16 over Ø8 pilot must derate RPM by ~25% (piloted={rpm_piloted:.0} vs solid={rpm_solid:.0})"
    );
    assert_eq!(
        mv_piloted.meta["peck_mode"].as_str(),
        Some("chip_break"),
        "Oversized-pilot counter-drilling must prefer chip_break (G73) over G83 full-retract"
    );
}

#[test]
fn unspotted_118deg_hss_on_raw_e250_mill_scale_warns_and_derates_rpm() {
    let src_unspotted = r#"clearnc v1
program "E250_Unspotted_MillScale" {
  flavor:   mill_3axis
  units:    metric
  material: "E250"
}
stock { form: block, size: (120mm, 100mm, 30mm) }
tools {
  tool dr_8 { pocket: 2, type: twist_drill, dia: 8mm, angle: 118deg, max_depth: 40mm, material: hss }
}
points h1 { (0mm, 0mm) }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 8mm, jaw_top_z: -20mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 35mm, clearance_z: 2mm, cut_direction: climb }
  step "Direct drill without spot" {
    drill { tool: dr_8, at: h1, z_top: 0mm, depth: 20mm }
  }
}
"#;

    let (rep, _) = validate_source(src_unspotted);
    assert!(rep.ok());
    assert!(
        rep.diagnostics.iter().any(|d| {
            d.severity == Severity::Warning
                && d.code == "CNC-M14"
                && d.rule == "unspotted_hss_mill_scale_entry"
        }),
        "Expected CNC-M14 unspotted_hss_mill_scale_entry warning on raw E250 top, got:\n{}",
        rep.format_human()
    );

    let res_unspotted = compile_program_full(src_unspotted, Some("mitsubishi_m80"), None, Some(1001), Some(false), None);
    let rpm_unspotted = res_unspotted
        .motion_plan
        .as_ref()
        .unwrap()
        .setups[0]
        .moves
        .iter()
        .find(|m| m.op_kind == "drill" && matches!(m.kind.as_str(), "cycle_peck" | "cycle_drill"))
        .unwrap()
        .spindle_rpm
        .unwrap();

    // Compare against spotted hole (no mill-scale entry penalty)
    let src_spotted = src_unspotted
        .replace(
            "tools {",
            "tools {\n  tool spot_10 { pocket: 1, type: spot_drill, dia: 10mm, angle: 120deg, reach: 35mm, material: carbide }",
        )
        .replace(
            "drill { tool: dr_8,",
            "spot_drill { tool: spot_10, at: h1, z_top: 0mm, depth: 2.0mm }\n    drill { tool: dr_8,",
        );
    let res_spotted = compile_program_full(&src_spotted, Some("mitsubishi_m80"), None, Some(1001), Some(false), None);
    let rpm_spotted = res_spotted
        .motion_plan
        .as_ref()
        .unwrap()
        .setups[0]
        .moves
        .iter()
        .find(|m| m.op_kind == "drill" && matches!(m.kind.as_str(), "cycle_peck" | "cycle_drill"))
        .unwrap()
        .spindle_rpm
        .unwrap();
    assert!(
        rpm_unspotted < rpm_spotted,
        "Unspotted 118deg HSS on raw E250 mill scale should derate RPM vs spotted (unspotted={rpm_unspotted:.0} vs spotted={rpm_spotted:.0})"
    );
}
