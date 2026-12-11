//! Regression tests for GitHub Issue #42:
//! Process Health & Validator must catch the snapped Ø6.5mm HSS-Co SUS304 blind drill
//! (`S880`, `Vc=18 m/min`, `F75` = `0.085 mm/rev`, `Q2.6` = `0.40×D`, `3.15×D` blind, no spot)
//! via tightened external-flood HSS-Co Vc ceilings, drill-shank torsional breakage load %,
//! deep blind flute-packing checks, and missing spot-drill detection.

use clearnc::{compile_program_full, Severity};

#[test]
fn issue42_snapped_sus304_drill65_is_flagged_risk_with_torsion_and_warnings() {
    let src = r#"
clearnc v1
program "Issue42_SUS304_Snapped_Drill65" {
  flavor: mill_3axis
  units: metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (200mm, 120mm, 25mm) }
tools {
  tool drill_65 { pocket: 3, type: twist_drill, dia: 6.5mm, angle: 118deg, max_depth: 35mm, reach: 42mm, depth_ref: full_dia, material: hss_co, coolant_type: external }
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 10mm, jaw_top_z: -15mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 35mm, clearance_z: 2mm, cut_direction: climb }
  step "Snapped Ø6.5 blind SUS304 hole" {
    drill { tool: drill_65, at: [(0mm, 0mm)], z_top: 0mm, depth: 20.5mm, peck: 2.6mm, speed: 880 rpm, feed: 75 mm/min, coolant: flood }
  }
}
"#;
    let res = compile_program_full(src, Some("mitsubishi_m80"), None, Some(5421), Some(false), None);
    let h = res
        .process_health
        .as_ref()
        .expect("process_health")
        .ops
        .iter()
        .find(|o| o.op_kind == "drill")
        .expect("drill health");

    // Must NEVER show green Optimal while Vc=18 m/min & flute packing snap Ø6.5 drill!
    assert_eq!(h.speed.status, "risk", "Vc=18.0 m/min on external-flood HSS-Co must be Risk");
    assert_eq!(h.feed.status, "low", "0.085 mm/rev light feed in 3.15×D blind SUS304 must warn (low)");
    assert!(
        matches!(h.doc.as_ref().unwrap().status.as_str(), "high" | "risk"),
        "Q2.6 (0.40×D) in 3.15×D blind SUS304 must warn/risk, got {}",
        h.doc.as_ref().unwrap().status
    );
    let torsion_pct = h.drill_torsion_pct.expect("drill_torsion_pct must be reported");
    assert!(
        torsion_pct > 70.0,
        "Expected high drill-shank torsional breakage load (>70%), got {torsion_pct:.1}%"
    );
    assert_eq!(h.overall_status, "risk");

    let warns: Vec<_> = res
        .validation
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Warning)
        .map(|d| d.rule.as_str())
        .collect();
    for expected in [
        "mill_surface_speed_too_high",
        "mill_drill_peck_too_deep",
        "mill_drill_deep_stainless_light_feed",
        "mill_stainless_drill_missing_spot",
    ] {
        assert!(
            warns.contains(&expected),
            "Expected validator warning '{expected}', got: {warns:?}"
        );
    }
}

#[test]
fn issue42_safe_spotted_sus304_hssco_drill65_is_all_green() {
    let src = r#"
clearnc v1
program "Issue42_SUS304_Safe_Drill65" {
  flavor: mill_3axis
  units: metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (200mm, 120mm, 25mm) }
tools {
  tool spot_10  { pocket: 1, type: spot_drill, dia: 10mm, angle: 120deg, reach: 30mm, material: hss_co, coolant_type: external }
  tool drill_65 { pocket: 3, type: twist_drill, dia: 6.5mm, angle: 118deg, max_depth: 35mm, reach: 42mm, depth_ref: full_dia, material: hss_co, coolant_type: external }
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 10mm, jaw_top_z: -15mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 35mm, clearance_z: 2mm, cut_direction: climb }
  step "Spot" {
    spot_drill { tool: spot_10, at: [(0mm, 0mm)], z_top: 0mm, depth: 1.5mm, speed: 350 rpm, feed: 35 mm/min, coolant: flood }
  }
  step "Safe Ø6.5 blind SUS304 hole" {
    drill { tool: drill_65, at: [(0mm, 0mm)], z_top: 0mm, depth: 20.5mm, peck: 1.5mm, speed: 520 rpm, feed: 58 mm/min, coolant: flood }
  }
}
"#;
    let res = compile_program_full(src, Some("mitsubishi_m80"), None, Some(5422), Some(false), None);
    assert!(res.ok);
    let warns: Vec<_> = res
        .validation
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Warning)
        .collect();
    assert!(warns.is_empty(), "Expected 0 warnings on safe spotted HSS-Co drill, got: {warns:#?}");

    let h = res
        .process_health
        .as_ref()
        .expect("process_health")
        .ops
        .iter()
        .find(|o| o.op_kind == "drill")
        .expect("drill health");
    assert_eq!(h.overall_status, "optimal", "Safe spotted HSS-Co drill should be optimal: {}", h.summary_note);
    assert_eq!(h.drill_torsion_status.as_deref(), Some("optimal"));
    assert!(h.drill_torsion_pct.unwrap() < 50.0);
}
