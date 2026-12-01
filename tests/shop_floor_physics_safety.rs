//! Shop-Floor Physics Semantic Safety Suite (ClearNC v0.14.0 & Issue #20).
//!
//! Covers:
//! 1. Issue #20 turning tool validation (`hand`, `approach`, ISO `insert`, `mounting`) &
//!    insert-geometry accessibility (`CNC-L15`) on lathe & mill-turn.
//! 2. Euler-Bernoulli cantilever chatter/deflection (`CNC-L12`) with/without tailstock & steady rest.
//! 3. Minimum chuck grip length safety (`CNC-L13`).
//! 4. Blind-hole tap bottoming against drill point cone (`CNC-M11` / `CNC-L14`) across flavors.
//! 5. 3-axis drill point-cone breakthrough against `parallels_top_z` (`CNC-M04`).
//! 6. 3-axis non-relieved shank rubbing (`neck_dia`) & stepped holder clearance (`holder_dia`) (`CNC-M12`).
//! 7. All 15 built-in examples compile with 0 errors.

use std::path::PathBuf;

use clearnc::diagnostics::Severity;
use clearnc::{compile_program_full, validate_source};

fn has_error(rep: &clearnc::ValidationReport, code: &str, rule: &str) -> bool {
    rep.diagnostics
        .iter()
        .any(|d| d.severity == Severity::Error && d.code == code && d.rule == rule)
}

fn has_warning(rep: &clearnc::ValidationReport, code: &str, rule: &str) -> bool {
    rep.diagnostics
        .iter()
        .any(|d| d.severity == Severity::Warning && d.code == code && d.rule == rule)
}

// ============================================================================
// 1. Issue #20: Square OD Recess, Tool Field Validation & Insert Geometry
// ============================================================================

#[test]
fn issue20_exact_square_recess_cnmg95_rejected_with_cnc_l15() {
    let src = r#"clearnc v1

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
    let (rep, _) = validate_source(src);
    assert!(!rep.ok(), "Issue #20 square recess with CNMG 95deg MUST fail validation");
    let l15: Vec<_> = rep
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Error && d.code == "CNC-L15" && d.rule == "lathe_insert_geometry_collision")
        .collect();
    assert!(
        l15.len() >= 2,
        "Expected CNC-L15 on BOTH turn_rough and turn_finish, got:\n{}",
        rep.format_human()
    );
    assert!(
        l15.iter().any(|d| d.step.as_deref() == Some("Rough") && d.message.contains("Z=-15.00mm"))
            && l15.iter().any(|d| d.step.as_deref() == Some("Finish") && d.message.contains("Z=-15.00mm"))
            && l15.iter().all(|d| d.hint.is_some()),
        "Expected exact Z=-15.00mm location on Rough & Finish and actionable hints in CNC-L15, got:\n{}",
        rep.format_human()
    );
}

#[test]
fn issue20_rejects_bogus_insert_approach_hand_and_mounting() {
    let base = r#"clearnc v1
program "Bad_Tool_Fields" { flavor: lathe, units: metric, material: "EN8" }
stock { form: round_bar, dia: 45mm, stick_out: 60mm }
tools {
  tool t_bad_insert   { type: od_turn, insert: "HELLO",      hand: right,  nose_rad: 0.8mm, approach: 95deg }
  tool t_bad_hand1    { type: od_turn, insert: "CNMG120408", hand: rigth,  nose_rad: 0.8mm, approach: 95deg }
  tool t_bad_hand2    { type: od_turn, insert: "CNMG120408", hand: banana, nose_rad: 0.8mm, approach: 95deg }
  tool t_bad_app_lo   { type: od_turn, insert: "CNMG120408", hand: right,  nose_rad: 0.8mm, approach: 1deg }
  tool t_bad_app_hi   { type: od_turn, insert: "CNMG120408", hand: right,  nose_rad: 0.8mm, approach: 720deg }
  tool t_bad_mount    { type: od_turn, insert: "CNMG120408", hand: right,  nose_rad: 0.8mm, approach: 95deg, mounting: sideways }
  tool t_good_upright { type: od_turn, insert: "VNMG160404", hand: left,   nose_rad: 0.4mm, approach: 93deg, mounting: upright }
}
profile p (side: od) { start dia 0mm, z 0mm; line dia 40mm, z 0mm; line dia 40mm, z -40mm }
setup "Op 1" {
  workholding { chuck: hard_3jaw, grip_len: 18mm, jaw_face_z: -50mm }
  datum { z_zero: finished_front_face }
  safety { safe_index: (dia 120mm, z 40mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2500 rpm }
  step "Face" { face { tool: t_good_upright, from_z: 1mm, to_z: 0mm, doc: 1mm, speed: 180 m/min, feed: 0.2 mm/rev } }
}
"#;
    let (rep, _) = validate_source(base);
    assert!(!rep.ok());
    assert!(
        has_error(&rep, "CNC-U00", "invalid_turning_insert"),
        "Expected CNC-U00 invalid_turning_insert for \"HELLO\":\n{}",
        rep.format_human()
    );
    let hand_errs = rep
        .diagnostics
        .iter()
        .filter(|d| d.code == "CNC-U00" && d.rule == "invalid_tool_hand")
        .count();
    assert_eq!(hand_errs, 2, "Expected 2 invalid_tool_hand errors (rigth + banana):\n{}", rep.format_human());
    let app_errs = rep
        .diagnostics
        .iter()
        .filter(|d| d.code == "CNC-U03" && d.rule == "invalid_approach_angle")
        .count();
    assert_eq!(app_errs, 2, "Expected 2 invalid_approach_angle errors (1deg + 720deg):\n{}", rep.format_human());
    assert!(
        has_error(&rep, "CNC-U00", "invalid_tool_mounting"),
        "Expected CNC-U00 invalid_tool_mounting:\n{}",
        rep.format_human()
    );
    // Confirm valid tool had no errors attributed to it
    assert!(
        !rep.diagnostics.iter().any(|d| d.message.contains("t_good_upright")),
        "Valid tool t_good_upright should have 0 errors:\n{}",
        rep.format_human()
    );
}

#[test]
fn vnmg35_passes_gentle_30deg_taper_but_fails_90deg_wall_and_cnmg_fails_30deg_taper() {
    let build = |insert: &str, approach: &str, z_drop_end: &str| {
        format!(
            r#"clearnc v1
program "Insert_Clearance_Compare" {{ flavor: lathe, units: metric, material: "EN8" }}
stock {{ form: round_bar, dia: 45mm, stick_out: 75mm }}
tools {{
  tool od_t {{ type: od_turn, insert: "{insert}", hand: right, nose_rad: 0.4mm, approach: {approach} }}
}}
profile p (side: od) {{
  start dia 0mm,  z 0mm
  line  dia 40mm, z 0mm
  line  dia 40mm, z -15mm
  line  dia 24mm, z {z_drop_end}
  line  dia 24mm, z -45mm
  line  dia 40mm, z -45mm
  line  dia 40mm, z -55mm
}}
setup "Op 1" {{
  workholding {{ chuck: hard_3jaw, grip_len: 18mm, jaw_face_z: -62mm }}
  datum {{ z_zero: finished_front_face }}
  safety {{ safe_index: (dia 150mm, z 40mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2500 rpm }}
  step "Finish" {{
    turn_finish {{ tool: od_t, profile: p, speed: 200 m/min, feed: 0.12 mm/rev, coolant: flood }}
  }}
}}
"#
        )
    };

    // 30deg back-taper: radial drop = 8mm -> dz = 8 / tan(30deg) = 13.86mm => z = -29mm (29.7deg)
    let (rep_vnmg_ok, _) = validate_source(&build("VNMG160404", "93deg", "-29mm"));
    assert!(
        rep_vnmg_ok.ok(),
        "VNMG 35deg (52deg trailing clearance) must pass 30deg back-taper:\n{}",
        rep_vnmg_ok.format_human()
    );

    // Same 30deg back-taper with CNMG 80deg @ 95deg (5deg trailing clearance) MUST fail CNC-L15
    let (rep_cnmg_fail, _) = validate_source(&build("CNMG120404", "95deg", "-29mm"));
    assert!(
        has_error(&rep_cnmg_fail, "CNC-L15", "lathe_insert_geometry_collision"),
        "CNMG 80deg (5deg trailing clearance) MUST reject 30deg back-taper:\n{}",
        rep_cnmg_fail.format_human()
    );

    // 90deg square falling wall with VNMG 35deg @ 93deg MUST ALSO fail CNC-L15
    let (rep_vnmg_90, _) = validate_source(&build("VNMG160404", "93deg", "-15mm"));
    assert!(
        has_error(&rep_vnmg_90, "CNC-L15", "lathe_insert_geometry_collision"),
        "VNMG 35deg right-hand MUST reject 90deg square falling wall:\n{}",
        rep_vnmg_90.format_human()
    );
}

#[test]
fn millturn_also_enforces_cnc_l15_on_square_od_recess() {
    let src = r#"clearnc v1
program "MT_Recess_Check" { flavor: mill_turn, units: metric, material: "4140" }
machine { kinematics: integrex_mill_turn_bc, b_limits: -30deg..210deg, c_limits: -360deg..360deg, has_sub_spindle: false }
stock { form: round_bar, dia: 50mm, stick_out: 90mm }
tools {
  tool od_r { type: od_turn, insert: "CNMG120408", hand: right, nose_rad: 0.8mm, approach: 95deg }
}
profile recess_od (side: od) {
  start dia 0mm, z 0mm
  line dia 44mm, z 0mm
  line dia 44mm, z -15mm
  line dia 26mm, z -15mm
  line dia 26mm, z -40mm
  line dia 44mm, z -40mm
  line dia 44mm, z -60mm
}
setup "Op 1" {
  workholding { main_chuck: hard_3jaw, grip_len: 20mm, jaw_face_z: -75mm }
  datum { work_offset: G54 }
  safety { safe_index: (dia 150mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, retract_z: 25mm, max_spindle: 3000 rpm }
  step "Rough" {
    turn_rough { tool: od_r, profile: recess_od, doc: 2mm, leave_dia: 0.5mm, leave_z: 0.15mm, speed: 180 m/min, feed: 0.25 mm/rev }
  }
}
"#;
    let (rep, _) = validate_source(src);
    assert!(
        has_error(&rep, "CNC-L15", "lathe_insert_geometry_collision"),
        "mill_turn must also enforce CNC-L15 on impossible square OD recess:\n{}",
        rep.format_human()
    );
}

// ============================================================================
// 2. Chatter / Cantilever Deflection (CNC-L12) & Chuck Grip Safety (CNC-L13)
// ============================================================================

#[test]
fn lathe_cantilever_deflection_warns_errors_and_clears_with_tailstock_or_steady_rest() {
    let build = |dia_mm: f64, jaw_z: f64, stick_out: f64, with_tailstock: bool, steady_rest: bool| {
        let ts_steps = if with_tailstock {
            r#"
  step "Center & Tailstock" {
    center_drill { tool: cd3, depth: 4mm, speed: 1400 rpm, feed: 0.08 mm/rev }
    tailstock { action: engage, center_z: 6mm }
  }"#
        } else {
            ""
        };
        let ts_retract = if with_tailstock {
            r#"
  step "Retract Tailstock" {
    tailstock { action: retract }
  }"#
        } else {
            ""
        };
        let sr_field = if steady_rest { ", steady_rest: true" } else { "" };
        let z_end = jaw_z + 10.0;
        let bar_d = dia_mm + 4.0;
        format!(
            r#"clearnc v1
program "Deflection_Test" {{ flavor: lathe, units: metric, material: "4140" }}
stock {{ form: round_bar, dia: {bar_d}mm, stick_out: {stick_out}mm }}
tools {{
  tool od_r {{ type: od_turn, insert: "CNMG120408", hand: right, nose_rad: 0.8mm, approach: 95deg }}
  tool cd3  {{ type: center_drill, dia: 3.15mm, max_depth: 12mm }}
}}
profile shaft (side: od) {{
  start dia 8mm, z 0mm
  line  dia {dia_mm}mm, z 0mm
  line  dia {dia_mm}mm, z {z_end}mm
}}
setup "Op 1" {{
  workholding {{ chuck: hard_3jaw, grip_len: 30mm, jaw_face_z: {jaw_z}mm{sr_field} }}
  datum {{ z_zero: finished_front_face }}
  safety {{ safe_index: (dia 150mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2800 rpm }}
  {ts_steps}
  step "Rough" {{
    turn_rough {{ tool: od_r, profile: shaft, doc: 2.0mm, leave_dia: 0.4mm, leave_z: 0.1mm, speed: 180 m/min, feed: 0.25 mm/rev }}
  }}
  {ts_retract}
}}
"#
        )
    };

    // Case A: Moderate overhang (L=105mm, D=24mm => L/D = 4.38 > 3.5) unsupported -> CNC-L12 WARNING, compiles ok
    let (rep_warn, _) = validate_source(&build(24.0, -105.0, 110.0, false, false));
    assert!(rep_warn.ok(), "Moderate L/D=4.38 should warn, not error:\n{}", rep_warn.format_human());
    assert!(
        has_warning(&rep_warn, "CNC-L12", "lathe_chatter_deflection_risk"),
        "Expected CNC-L12 chatter warning at L/D=4.38:\n{}",
        rep_warn.format_human()
    );

    // Case B: Severe unsupported overhang (L=145mm, D=18mm => L/D = 8.06 & deflection > 0.20mm) -> CNC-L12 ERROR
    let (rep_err, _) = validate_source(&build(18.0, -145.0, 150.0, false, false));
    assert!(!rep_err.ok(), "Severe unsupported overhang MUST error");
    assert!(
        has_error(&rep_err, "CNC-L12", "lathe_severe_overhang_deflection"),
        "Expected CNC-L12 lathe_severe_overhang_deflection error:\n{}",
        rep_err.format_human()
    );

    // Case C: Same severe shaft WITH tailstock engaged -> PASS with 0 CNC-L12 errors/warnings!
    let (rep_ts, _) = validate_source(&build(18.0, -145.0, 150.0, true, false));
    assert!(rep_ts.ok(), "Tailstock support must clear CNC-L12 error:\n{}", rep_ts.format_human());
    assert!(
        !rep_ts.diagnostics.iter().any(|d| d.code == "CNC-L12"),
        "L/D=8.06 with tailstock should have 0 CNC-L12 diagnostics:\n{}",
        rep_ts.format_human()
    );

    // Case D: Ultra-slender shaft (L=180mm, D=16mm => L/D = 11.25 > 10.0) even WITH tailstock -> CNC-L12 WARNING recommending steady rest
    let (rep_ultra, _) = validate_source(&build(16.0, -180.0, 185.0, true, false));
    assert!(rep_ultra.ok(), "L/D=11.25 with tailstock should warn (not error):\n{}", rep_ultra.format_human());
    assert!(
        has_warning(&rep_ultra, "CNC-L12", "lathe_chatter_deflection_risk"),
        "Expected CNC-L12 steady-rest warning at L/D=11.25 with tailstock:\n{}",
        rep_ultra.format_human()
    );

    // Case E: Ultra-slender shaft with steady_rest: true -> 0 CNC-L12 warnings!
    let (rep_sr, _) = validate_source(&build(16.0, -180.0, 185.0, true, true));
    assert!(rep_sr.ok());
    assert!(
        !rep_sr.diagnostics.iter().any(|d| d.code == "CNC-L12"),
        "steady_rest: true should clear CNC-L12 warning:\n{}",
        rep_sr.format_human()
    );
}

#[test]
fn lathe_insufficient_chuck_grip_warns_and_errors() {
    let build = |grip_len: f64, stick_out: f64| {
        format!(
            r#"clearnc v1
program "Chuck_Grip_Check" {{ flavor: lathe, units: metric, material: "EN8" }}
stock {{ form: round_bar, dia: 40mm, stick_out: {stick_out}mm }}
tools {{ tool od_r {{ type: od_turn, insert: "CNMG120408", hand: right, nose_rad: 0.8mm, approach: 95deg }} }}
setup "Op 1" {{
  workholding {{ chuck: hard_3jaw, grip_len: {grip_len}mm, jaw_face_z: -50mm }}
  datum {{ z_zero: finished_front_face }}
  safety {{ safe_index: (dia 120mm, z 40mm), max_spindle: 2500 rpm }}
  step "Face" {{ face {{ tool: od_r, from_z: 1mm, to_z: 0mm, doc: 1mm, speed: 180 m/min, feed: 0.2 mm/rev }} }}
}}
"#
        )
    };

    // Dangerous grip < 5mm on stick_out > 40mm -> CNC-L13 ERROR
    let (rep_err, _) = validate_source(&build(4.0, 60.0));
    assert!(!rep_err.ok());
    assert!(
        has_error(&rep_err, "CNC-L13", "lathe_insufficient_chuck_grip"),
        "Expected CNC-L13 error for grip_len=4mm on stick_out=60mm:\n{}",
        rep_err.format_human()
    );

    // Shallow grip < 10mm (or < 15% of stick_out) -> CNC-L13 WARNING
    let (rep_warn1, _) = validate_source(&build(8.0, 60.0));
    assert!(rep_warn1.ok());
    assert!(has_warning(&rep_warn1, "CNC-L13", "lathe_insufficient_chuck_grip"));

    let (rep_warn2, _) = validate_source(&build(12.0, 100.0));
    assert!(rep_warn2.ok());
    assert!(has_warning(&rep_warn2, "CNC-L13", "lathe_insufficient_chuck_grip"));

    // Safe grip >= 10mm and >= 15% of stick_out -> 0 CNC-L13
    let (rep_ok, _) = validate_source(&build(22.0, 100.0));
    assert!(rep_ok.ok());
    assert!(!rep_ok.diagnostics.iter().any(|d| d.code == "CNC-L13"));
}

// ============================================================================
// 3. Blind-Hole Tap Bottoming (CNC-M11 / CNC-L14) & Drill Cone Breakthrough (CNC-M04)
// ============================================================================

#[test]
fn blind_hole_tap_bottoming_caught_on_mill3_mill5_and_lathe() {
    // 1. 3-axis M8x1.25 blind tap: depth 12mm + 2.5*1.25 = 15.125mm cyl needed.
    //    Ø6.8mm 118deg drill (cone=2.04mm) at 16mm -> cyl = 13.96mm (short by 1.17mm -> ERROR!).
    let mill3 = |drill_depth: f64, through: bool| {
        let th = if through { ", through: true" } else { "" };
        format!(
            r#"clearnc v1
program "Tap_Bottom_M3" {{ flavor: mill_3axis, units: metric, material: "6061-T6" }}
stock {{ form: block, size: (100mm, 80mm, 30mm) }}
tools {{
  tool d68    {{ type: twist_drill, dia: 6.8mm, max_depth: 35mm }}
  tool tap_m8 {{ type: rigid_tap, spec: "M8x1.25", lead_threads: 2.5, max_depth: 25mm }}
}}
setup "Op 1" (axis: +Z) {{
  workholding {{ type: vise, jaw_top_z: -25mm }}
  datum {{ x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }}
  safety {{ retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }}
  step "Drill & Tap" {{
    drill {{ tool: d68,    at: [(0mm, 0mm)], z_top: 0mm, depth: {drill_depth}mm, peck: 5mm, speed: 4000 rpm, feed: 400 mm/min }}
    tap   {{ tool: tap_m8, at: [(0mm, 0mm)], z_top: 0mm, depth: 12mm{th}, speed: 700 rpm }}
  }}
}}
"#
        )
    };
    let (rep_bot, _) = validate_source(&mill3(16.0, false));
    assert!(!rep_bot.ok());
    assert!(
        has_error(&rep_bot, "CNC-M11", "tap_bottoming_collision"),
        "Expected CNC-M11 tap_bottoming_collision on blind M8 tap:\n{}",
        rep_bot.format_human()
    );
    let (rep_safe, _) = validate_source(&mill3(18.0, false));
    assert!(rep_safe.ok(), "18mm drill for 12mm M8 tap must pass:\n{}", rep_safe.format_human());
    let (rep_thru, _) = validate_source(&mill3(16.0, true));
    assert!(rep_thru.ok(), "through: true must waive blind bottoming:\n{}", rep_thru.format_human());

    // 2. Lathe centerline M10x1.5 blind tap: depth 15mm + 2.5*1.5 = 18.75mm cyl needed.
    //    Ø8.5mm 118deg drill (cone=2.55mm) at 19.5mm -> cyl = 16.95mm (short by 1.80mm -> CNC-L14 ERROR!).
    let lathe = |drill_depth: f64| {
        format!(
            r#"clearnc v1
program "Tap_Bottom_Lathe" {{ flavor: lathe, units: metric, material: "EN8" }}
stock {{ form: round_bar, dia: 40mm, stick_out: 60mm }}
tools {{
  tool d85     {{ type: twist_drill, dia: 8.5mm, max_depth: 45mm }}
  tool tap_m10 {{ type: rigid_tap, spec: "M10x1.5", lead_threads: 2.5, max_depth: 30mm }}
}}
setup "Op 1" {{
  workholding {{ chuck: hard_3jaw, grip_len: 20mm, jaw_face_z: -50mm }}
  datum {{ z_zero: finished_front_face }}
  safety {{ safe_index: (dia 120mm, z 40mm), max_spindle: 2500 rpm }}
  step "Drill & Tap" {{
    drill {{ tool: d85,     depth: {drill_depth}mm, peck: 5mm, speed: 1200 rpm, feed: 0.14 mm/rev }}
    tap   {{ tool: tap_m10, depth: 15mm, speed: 400 rpm, feed: 1.5 mm/rev }}
  }}
}}
"#
        )
    };
    let (rep_l_bot, _) = validate_source(&lathe(19.5));
    assert!(!rep_l_bot.ok());
    assert!(
        has_error(&rep_l_bot, "CNC-L14", "tap_bottoming_collision"),
        "Expected CNC-L14 tap_bottoming_collision on lathe blind tap:\n{}",
        rep_l_bot.format_human()
    );
    let (rep_l_ok, _) = validate_source(&lathe(22.0));
    assert!(rep_l_ok.ok(), "22mm drill for 15mm M10 lathe tap must pass:\n{}", rep_l_ok.format_human());
}

#[test]
fn mill3_drill_point_cone_breakthrough_warns_against_parallels_top_z() {
    let build = |depth_mm: f64| {
        format!(
            r#"clearnc v1
program "Drill_Cone_Parallels" {{ flavor: mill_3axis, units: metric, material: "6061-T6" }}
stock {{ form: block, size: (100mm, 80mm, 20mm) }}
tools {{
  tool d10 {{ type: twist_drill, dia: 10mm, max_depth: 40mm }}
}}
setup "Op 1" (axis: +Z) {{
  workholding {{ type: vise, jaw_top_z: -15mm, parallels_top_z: -20mm }}
  datum {{ x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }}
  safety {{ retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }}
  step "Drill near bottom" {{
    drill {{ tool: d10, at: [(0mm, 0mm)], z_top: 0mm, depth: {depth_mm}mm, peck: 5mm, speed: 3000 rpm, feed: 300 mm/min }}
  }}
}}
"#
        )
    };
    // Ø10mm 118deg cone = 3.004mm. depth=18mm => programmed Z=-18 > -20, but tip Z=-21.00 < -20!
    let (rep_cone, _) = validate_source(&build(18.0));
    assert!(rep_cone.ok());
    assert!(
        has_warning(&rep_cone, "CNC-M04", "mill_drill_cone_breakthrough"),
        "Expected CNC-M04 mill_drill_cone_breakthrough warning:\n{}",
        rep_cone.format_human()
    );

    // depth=16mm => tip Z=-19.00 > -20 -> clean!
    let (rep_clear, _) = validate_source(&build(16.0));
    assert!(rep_clear.ok());
    assert!(
        !rep_clear.diagnostics.iter().any(|d| d.code == "CNC-M04"),
        "16mm drill + 3mm cone clears parallels at -20mm:\n{}",
        rep_clear.format_human()
    );
}

// ============================================================================
// 4. 3-Axis Non-Relieved Shank Rubbing & Stepped Holder Clearance (CNC-M12)
// ============================================================================

#[test]
fn mill3_shank_rubbing_relieved_neck_and_holder_clearance() {
    // 1. Non-relieved shank cutting deeper than flute_len -> CNC-M05 error + CNC-M12 shank rubbing warning
    let src_rub = r#"clearnc v1
program "Shank_Rub" { flavor: mill_3axis, units: metric, material: "6061-T6" }
stock { form: block, size: (100mm, 80mm, 40mm) }
tools {
  tool em10 { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 15mm, reach: 35mm, center_cutting: true }
}
contour p { rect center: (0mm, 0mm), size: (50mm, 40mm), corner_rad: 6mm }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -35mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "Deep Pocket" {
    pocket { tool: em10, boundary: p, z_top: 0mm, z_bottom: -22mm, step_down: 5mm, step_over: 45%, speed: 8000 rpm, feed: 1200 mm/min }
  }
}
"#;
    let (rep_rub, _) = validate_source(src_rub);
    assert!(has_error(&rep_rub, "CNC-M05", "mill_flute_length"));
    assert!(
        has_warning(&rep_rub, "CNC-M12", "mill_shank_rubbing_warning"),
        "Expected CNC-M12 mill_shank_rubbing_warning:\n{}",
        rep_rub.format_human()
    );

    // 2. Relieved neck (`neck_dia: 9.2mm < dia: 10mm`) allows cutting 22mm deep (within reach 35mm) cleanly!
    let src_relieved = src_rub.replace(
        "flute_len: 15mm, reach: 35mm",
        "flute_len: 15mm, reach: 35mm, neck_dia: 9.2mm",
    );
    let (rep_relieved, _) = validate_source(&src_relieved);
    assert!(
        rep_relieved.ok() && !rep_relieved.diagnostics.iter().any(|d| d.code == "CNC-M12"),
        "Relieved neck_dia < dia must pass cleanly up to reach:\n{}",
        rep_relieved.format_human()
    );

    // 3. Stepped holder radial collision in tight pocket (pocket 24mm < holder_dia 38mm, depth 34mm > reach - 2mm = 33mm)
    let src_holder = r#"clearnc v1
program "Holder_Crash" { flavor: mill_3axis, units: metric, material: "6061-T6" }
stock { form: block, size: (100mm, 80mm, 45mm) }
tools {
  tool em10 { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 15mm, reach: 35mm, neck_dia: 9.2mm, holder_dia: 38mm, center_cutting: true }
}
contour tight_p { rect center: (0mm, 0mm), size: (24mm, 24mm), corner_rad: 6mm }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -42mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "Deep Tight Pocket" {
    pocket { tool: em10, boundary: tight_p, z_top: 0mm, z_bottom: -34mm, step_down: 5mm, step_over: 45%, speed: 8000 rpm, feed: 1200 mm/min }
  }
}
"#;
    let (rep_holder, _) = validate_source(src_holder);
    assert!(!rep_holder.ok());
    assert!(
        has_error(&rep_holder, "CNC-M12", "mill_holder_clearance"),
        "Expected CNC-M12 mill_holder_clearance error:\n{}",
        rep_holder.format_human()
    );
}

// ============================================================================
// 5. All 15 Built-in Examples Still Compile with 0 Errors
// ============================================================================

#[test]
fn all_15_builtin_examples_compile_with_zero_errors() {
    let dir = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("examples");
    let mut files: Vec<PathBuf> = std::fs::read_dir(&dir)
        .expect("read examples/")
        .filter_map(|e| e.ok().map(|e| e.path()))
        .filter(|p| p.extension().and_then(|s| s.to_str()) == Some("cnc"))
        .collect();
    files.sort();
    assert_eq!(files.len(), 15, "Expected 15 built-in examples");

    for path in files {
        let src = std::fs::read_to_string(&path).expect("read example");
        let res = compile_program_full(&src, None, None, None, Some(false), Some("standard"));
        assert!(
            res.ok,
            "Built-in example '{}' failed with errors:\n{}",
            path.file_name().unwrap().to_string_lossy(),
            res.validation.format_human()
        );
    }
}
