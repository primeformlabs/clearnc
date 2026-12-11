//! Regression tests for GitHub Issue #43:
//! Process Health & Validator strict Speed (Vc), Feed (mm/rev), and Peck (Q) limits
//! for plain uncoated M2 HSS (`material: hss`) and steam-oxide HSS (`material: hss_oxide`)
//! twist drills in Stainless Steel (`SUS304`).

use clearnc::{compile_program_full, Severity};

fn compile_sus304_drill(
    tool_mat: &str,
    dia_mm: f64,
    depth_mm: f64,
    rpm: f64,
    feed_mm_min: f64,
    peck_mm: f64,
) -> clearnc::CompileResult {
    let src = format!(
        r#"
clearnc v1
program "Issue43_HSS_SUS304" {{
  flavor: mill_3axis
  units: metric
  material: "SUS304" (170 HB)
  author: engineer
}}
stock {{ form: block, size: (120mm, 80mm, 30mm) }}
tools {{
  tool spot_10 {{ pocket: 1, type: spot_drill, dia: 10mm, angle: 120deg, material: hss_co, reach: 30mm }}
  tool drill_t {{ pocket: 2, type: twist_drill, dia: {dia_mm}mm, angle: 118deg, max_depth: 35mm, reach: 42mm, depth_ref: full_dia, material: {tool_mat}, coolant_type: external }}
}}
setup "Op 1" (axis: +Z) {{
  workholding {{ type: vise, grip_z: 10mm, jaw_top_z: -20mm }}
  datum {{ work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }}
  safety {{ retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }}
  step "Spot" {{
    spot_drill {{ tool: spot_10, at: [(0mm, 0mm)], z_top: 0mm, depth: 1.5mm, speed: 400 rpm, feed: 35 mm/min, coolant: flood }}
  }}
  step "Drill SUS304" {{
    drill {{ tool: drill_t, at: [(0mm, 0mm)], z_top: 0mm, depth: {depth_mm}mm, peck: {peck_mm}mm, speed: {rpm} rpm, feed: {feed_mm_min} mm/min, coolant: flood }}
  }}
}}
"#
    );
    compile_program_full(&src, Some("mitsubishi_m80"), None, Some(5043), Some(false), None)
}

fn find_drill_health<'a>(res: &'a clearnc::CompileResult) -> &'a clearnc::process_health::ProcessHealthOp {
    res.process_health
        .as_ref()
        .expect("process_health must be present")
        .ops
        .iter()
        .find(|o| o.op_kind == "drill")
        .expect("drill op must exist in process_health")
}

fn warning_rules(res: &clearnc::CompileResult) -> Vec<String> {
    res.validation
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Warning)
        .map(|d| d.rule.clone())
        .collect()
}

#[test]
fn issue43_verified_shopfloor_optimal_recipes_are_all_green() {
    // Verified Recipe 1: Ø9.0 plain HSS at S230 F22 Q1.2 (Vc=6.5 m/min, f=0.096 mm/rev, Q=1.2mm)
    let r9 = compile_sus304_drill("hss", 9.0, 20.5, 230.0, 22.0, 1.2);
    assert!(r9.ok, "Ø9.0 optimal recipe must compile cleanly");
    let h9 = find_drill_health(&r9);
    assert_eq!(h9.speed.status, "optimal", "Ø9.0 S230 speed must be optimal, note={:?}", h9.speed.note);
    assert_eq!(h9.feed.status, "optimal", "Ø9.0 F22 feed must be optimal, note={:?}", h9.feed.note);
    assert_eq!(
        h9.doc.as_ref().expect("peck gauge").status,
        "optimal",
        "Ø9.0 Q1.2 peck must be optimal without false Too Slow warning, note={:?}",
        h9.doc.as_ref().and_then(|d| d.note.as_ref())
    );
    assert_eq!(h9.overall_status, "optimal", "Ø9.0 overall must be optimal: {}", h9.summary_note);
    assert!(
        warning_rules(&r9).is_empty(),
        "Ø9.0 S230 F22 Q1.2 must have 0 validator warnings, got {:?}",
        warning_rules(&r9)
    );

    // Verified Recipe 2: Ø6.5 plain HSS (and steam-oxide HSS) at S430 F45 Q1.5 (Vc=8.8 m/min, f=0.105 mm/rev, Q=1.5mm)
    for mat in ["hss", "hss_oxide"] {
        let r65 = compile_sus304_drill(mat, 6.5, 20.5, 430.0, 45.0, 1.5);
        assert!(r65.ok, "Ø6.5 ({mat}) optimal recipe must compile cleanly");
        let h65 = find_drill_health(&r65);
        assert_eq!(h65.speed.status, "optimal", "Ø6.5 ({mat}) S430 speed must be optimal, note={:?}", h65.speed.note);
        assert_eq!(h65.feed.status, "optimal", "Ø6.5 ({mat}) F45 feed must be optimal, note={:?}", h65.feed.note);
        assert_eq!(
            h65.doc.as_ref().expect("peck gauge").status,
            "optimal",
            "Ø6.5 ({mat}) Q1.5 peck must be optimal, note={:?}",
            h65.doc.as_ref().and_then(|d| d.note.as_ref())
        );
        assert_eq!(h65.overall_status, "optimal", "Ø6.5 ({mat}) overall must be optimal: {}", h65.summary_note);
        assert!(
            warning_rules(&r65).is_empty(),
            "Ø6.5 ({mat}) S430 F45 Q1.5 must have 0 validator warnings, got {:?}",
            warning_rules(&r65)
        );
    }
}

#[test]
fn issue43_speed_warn_and_risk_thresholds_for_plain_hss_in_sus304() {
    // Ø6.5 @ S450 => Vc = 9.19 m/min (> 9.0 Warn, <= 12.0), F45 => 0.100 mm/rev (opt), Q1.5 (opt)
    let r_warn = compile_sus304_drill("hss", 6.5, 20.5, 450.0, 45.0, 1.5);
    let h_warn = find_drill_health(&r_warn);
    assert_eq!(h_warn.speed.status, "high", "Vc=9.2 m/min must Warn (high)");
    assert_eq!(h_warn.overall_status, "caution");
    assert!(
        warning_rules(&r_warn).iter().any(|r| r == "mill_surface_speed_too_high"),
        "Validator must warn mill_surface_speed_too_high at Vc=9.2 m/min, got {:?}",
        warning_rules(&r_warn)
    );

    // Ø6.5 @ S600 => Vc = 12.25 m/min (> 12.0 Risk)
    let r_risk = compile_sus304_drill("hss", 6.5, 20.5, 600.0, 60.0, 1.5);
    let h_risk = find_drill_health(&r_risk);
    assert_eq!(h_risk.speed.status, "risk", "Vc=12.25 m/min must be Risk");
    assert_eq!(h_risk.overall_status, "risk");
    assert!(
        warning_rules(&r_risk).iter().any(|r| r == "mill_surface_speed_too_high"),
        "Validator must warn mill_surface_speed_too_high at Vc=12.25 m/min"
    );

    // hss_m2 alias must NOT be silently upgraded to hss_co
    let r_m2 = compile_sus304_drill("hss_m2", 9.0, 20.5, 330.0, 32.0, 1.5);
    let h_m2 = find_drill_health(&r_m2);
    assert_eq!(h_m2.speed.status, "high", "hss_m2 at Vc=9.33 m/min must Warn just like hss");
}

#[test]
fn issue43_feed_per_rev_low_warn_high_warn_and_risk_for_plain_hss() {
    // Low feed/rev: Ø6.5 @ S400 F28 => 0.070 mm/rev (< 0.075 Warn / rubbing)
    let r_low = compile_sus304_drill("hss", 6.5, 20.5, 400.0, 28.0, 1.5);
    let h_low = find_drill_health(&r_low);
    assert_eq!(h_low.feed.status, "low", "0.070 mm/rev must Warn (low/rubbing)");
    assert!(
        warning_rules(&r_low).iter().any(|r| r == "mill_drill_rubbing_work_hardening"),
        "Validator must warn mill_drill_rubbing_work_hardening below 0.075 mm/rev, got {:?}",
        warning_rules(&r_low)
    );

    // High Warn feed/rev: Ø9.0 @ S250 F32 => 0.128 mm/rev (> 0.12 Warn, <= 0.14)
    let r_hi = compile_sus304_drill("hss", 9.0, 20.5, 250.0, 32.0, 1.5);
    let h_hi = find_drill_health(&r_hi);
    assert_eq!(h_hi.feed.status, "high", "0.128 mm/rev must Warn (high)");
    assert_eq!(h_hi.overall_status, "caution");
    assert!(
        warning_rules(&r_hi).iter().any(|r| r == "mill_drill_feed_too_high"),
        "Validator must warn mill_drill_feed_too_high above 0.12 mm/rev, got {:?}",
        warning_rules(&r_hi)
    );

    // Risk feed/rev: Ø9.0 @ S310 F45 => 0.145 mm/rev (> 0.14 Risk — exact Issue #43 shop-floor melt case!)
    let r_risk = compile_sus304_drill("hss", 9.0, 20.5, 310.0, 45.0, 1.5);
    let h_risk = find_drill_health(&r_risk);
    assert_eq!(h_risk.feed.status, "risk", "0.145 mm/rev must be Risk");
    assert_eq!(h_risk.overall_status, "risk");
    assert!(
        warning_rules(&r_risk).iter().any(|r| r == "mill_drill_feed_too_high"),
        "Validator must warn mill_drill_feed_too_high at 0.145 mm/rev"
    );
}

#[test]
fn issue43_peck_depth_warn_and_risk_for_plain_hss_in_sus304() {
    // Ø6.5 @ Q1.8mm (0.277×D > 0.25×D & > 1.5mm cap) => Warn
    let r_w65 = compile_sus304_drill("hss", 6.5, 20.5, 400.0, 40.0, 1.8);
    let h_w65 = find_drill_health(&r_w65);
    assert_eq!(h_w65.doc.as_ref().unwrap().status, "high", "Ø6.5 Q1.8mm must Warn");
    assert!(
        warning_rules(&r_w65).iter().any(|r| r == "mill_drill_peck_too_deep"),
        "Validator must warn mill_drill_peck_too_deep for Ø6.5 Q1.8mm, got {:?}",
        warning_rules(&r_w65)
    );

    // Ø6.5 @ Q2.7mm (0.415×D > 0.40×D) => Risk
    let r_r65 = compile_sus304_drill("hss", 6.5, 20.5, 400.0, 40.0, 2.7);
    let h_r65 = find_drill_health(&r_r65);
    assert_eq!(h_r65.doc.as_ref().unwrap().status, "risk", "Ø6.5 Q2.7mm (>0.40×D) must be Risk");
    assert_eq!(h_r65.overall_status, "risk");
    assert!(warning_rules(&r_r65).iter().any(|r| r == "mill_drill_peck_too_deep"));

    // Ø9.0 @ Q2.0mm (> 1.8mm cap for Ø8–10mm — Issue #43 shop-floor case) => Warn
    let r_w9 = compile_sus304_drill("hss", 9.0, 20.5, 230.0, 22.0, 2.0);
    let h_w9 = find_drill_health(&r_w9);
    assert_eq!(h_w9.doc.as_ref().unwrap().status, "high", "Ø9.0 Q2.0mm (>1.8mm cap) must Warn");
    assert!(warning_rules(&r_w9).iter().any(|r| r == "mill_drill_peck_too_deep"));

    // Ø9.0 @ Q3.7mm (0.411×D > 0.40×D) => Risk
    let r_r9 = compile_sus304_drill("hss", 9.0, 20.5, 230.0, 22.0, 3.7);
    let h_r9 = find_drill_health(&r_r9);
    assert_eq!(h_r9.doc.as_ref().unwrap().status, "risk", "Ø9.0 Q3.7mm (>0.40×D) must be Risk");
}

#[test]
fn issue43_piloted_enlargement_flags_s310_f45_q2_and_passes_s230_f22_q12() {
    let make_src = |rpm9: f64, feed9: f64, peck9: f64| {
        format!(
            r#"
clearnc v1
program "Issue43_Piloted_Enlargement" {{
  flavor: mill_3axis
  units: metric
  material: "SUS304" (170 HB)
}}
stock {{ form: block, size: (120mm, 80mm, 30mm) }}
tools {{
  tool spot_10 {{ pocket: 1, type: spot_drill, dia: 10mm, angle: 120deg, material: hss_co, reach: 30mm }}
  tool drill_65 {{ pocket: 2, type: twist_drill, dia: 6.5mm, angle: 118deg, max_depth: 35mm, reach: 42mm, depth_ref: full_dia, material: hss_oxide, coolant_type: external }}
  tool drill_90 {{ pocket: 3, type: twist_drill, dia: 9.0mm, angle: 118deg, max_depth: 35mm, reach: 45mm, depth_ref: full_dia, material: hss, coolant_type: external }}
}}
setup "Op 1" (axis: +Z) {{
  workholding {{ type: vise, grip_z: 10mm, jaw_top_z: -20mm }}
  datum {{ work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }}
  safety {{ retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }}
  step "Spot" {{
    spot_drill {{ tool: spot_10, at: [(0mm, 0mm)], z_top: 0mm, depth: 1.5mm, speed: 400 rpm, feed: 35 mm/min, coolant: flood }}
  }}
  step "Pilot 6.5" {{
    drill {{ tool: drill_65, at: [(0mm, 0mm)], z_top: 0mm, depth: 20.5mm, peck: 1.5mm, speed: 430 rpm, feed: 45 mm/min, coolant: flood }}
  }}
  step "Enlarge 9.0" {{
    drill {{ tool: drill_90, at: [(0mm, 0mm)], z_top: 0mm, depth: 20.5mm, peck: {peck9}mm, speed: {rpm9} rpm, feed: {feed9} mm/min, coolant: flood }}
  }}
}}
"#
        )
    };

    // Failing shop-floor recipe: Ø9.0 @ S310 F45 Q2.0 after Ø6.5 pilot => warns on Speed (>7.5 piloted), Feed (Risk >0.14), and Peck (>1.8)
    let bad = compile_program_full(&make_src(310.0, 45.0, 2.0), Some("mitsubishi_m80"), None, Some(5044), Some(false), None);
    let bad_h9 = bad
        .process_health
        .as_ref()
        .unwrap()
        .ops
        .iter()
        .find(|o| o.tool_name == "drill_90")
        .unwrap();
    assert_eq!(bad_h9.speed.status, "high", "Piloted Ø9.0 @ S310 (8.8 m/min) must warn (>7.5 m/min)");
    assert_eq!(bad_h9.feed.status, "risk", "Ø9.0 @ F45/S310 (0.145 mm/rev) must be Risk");
    assert_eq!(bad_h9.doc.as_ref().unwrap().status, "high", "Ø9.0 @ Q2.0mm (>1.8mm) must warn");
    assert_eq!(bad_h9.overall_status, "risk");
    let bad_rules = warning_rules(&bad);
    assert!(bad_rules.iter().any(|r| r == "mill_surface_speed_too_high"));
    assert!(bad_rules.iter().any(|r| r == "mill_drill_feed_too_high"));
    assert!(bad_rules.iter().any(|r| r == "mill_drill_peck_too_deep"));

    // Clean shop-floor recipe: Ø6.5 @ S430 F45 Q1.5 + Ø9.0 @ S230 F22 Q1.2 => BOTH all green Optimal, 0 warnings!
    let good = compile_program_full(&make_src(230.0, 22.0, 1.2), Some("mitsubishi_m80"), None, Some(5045), Some(false), None);
    assert!(good.ok);
    assert!(warning_rules(&good).is_empty(), "Good piloted sequence must have 0 warnings, got {:?}", warning_rules(&good));
    for op in &good.process_health.as_ref().unwrap().ops {
        assert_eq!(op.overall_status, "optimal", "Op {} should be optimal: {}", op.tool_name, op.summary_note);
    }
}

#[test]
fn issue43_auto_params_for_plain_hss_in_sus304_stays_green() {
    let src = r#"
clearnc v1
program "Issue43_AutoParams_HSS" {
  flavor: mill_3axis
  units: metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (120mm, 80mm, 30mm) }
tools {
  tool drill_90 { pocket: 1, type: twist_drill, dia: 9.0mm, angle: 118deg, max_depth: 35mm, reach: 45mm, depth_ref: full_dia, material: hss, coolant_type: external }
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 10mm, jaw_top_z: -20mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "Auto Drill 9.0" {
    drill { tool: drill_90, at: [(0mm, 0mm)], z_top: 0mm, depth: 20.5mm, coolant: flood }
  }
}
"#;
    let res = compile_program_full(src, Some("mitsubishi_m80"), None, Some(5046), Some(false), None);
    assert!(res.ok);
    let h = find_drill_health(&res);
    assert_eq!(h.overall_status, "optimal", "Auto-params plain HSS drill must be optimal: {}", h.summary_note);
    assert!(warning_rules(&res).is_empty(), "Auto-params plain HSS drill must have 0 warnings, got {:?}", warning_rules(&res));
}
