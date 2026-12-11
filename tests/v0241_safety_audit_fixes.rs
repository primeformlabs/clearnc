//! Focused regression tests for all 8 v0.24.1 shop-floor safety & CNC physics audit fixes
//! applied during the integration of PRs #44, #47, #48, #49, and #50.

use clearnc::{compile_program_full, CompiledGcode, Severity};

fn warning_rules(res: &clearnc::CompileResult) -> Vec<String> {
    res.validation
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Warning)
        .map(|d| d.rule.clone())
        .collect()
}

#[test]
fn v0241_fix1_multiz_split_crc_finish_retracts_above_clamps() {
    let src = r#"
clearnc v1
program "V0241_MultiZ_Split_CRC" {
  flavor: mill_3axis
  units: metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (240mm, 120mm, 20mm) }
tools {
  tool em_10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 4, flute_len: 26mm, reach: 35mm, center_cutting: true, material: coated_carbide }
}
contour outer_plate (coords: centered) {
  rect center: (0mm, 0mm), size: (230mm, 110mm), corner_rad: 6mm
}
setup "Op 1" (axis: +Z) {
  workholding {
    type: strap_clamps
    clamp_clearance: 3mm
    blend_overlap: 4mm
    stages: [
      stage(name: "1A", keep_out: [
        clamp(name: "c_a", edge: "+y", at: 95mm, width: 30mm, bite: 35mm, overhang: 35mm, z_top: 23mm, mirror: [x, y])
      ]),
      stage(name: "1B", keep_out: [
        clamp(name: "c_b", edge: "+y", at: 20mm, width: 30mm, bite: 35mm, overhang: 35mm, z_top: 23mm, mirror: [x, y])
      ])
    ]
  }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 35mm, clearance_z: 2mm, cut_direction: climb }
  step "Rough Outer" {
    profile_outside {
      tool: em_10, contour: outer_plate,
      z_top: 0mm, z_bottom: -16mm, step_down: 4mm, leave_wall: 0.25mm,
      speed: 2200 rpm, feed: 350 mm/min, coolant: flood
    }
  }
  step "Multi-Z Split CRC Finish" {
    profile_outside {
      tool: em_10, contour: outer_plate,
      z_top: 0mm, z_bottom: -16mm, step_down: 4mm, leave_wall: 0mm,
      comp_mode: wear, lead_in: arc(rad: 4mm),
      speed: 2400 rpm, feed: 360 mm/min, coolant: flood
    }
  }
}
"#;
    let res = compile_program_full(src, Some("mitsubishi_m80"), None, Some(5241), Some(false), None);
    assert!(res.ok, "Multi-Z split CRC must compile cleanly: {:?}", res.validation.diagnostics);
    assert!(
        res.simulation.as_ref().is_some_and(|s| s.collisions.is_empty()),
        "Multi-Z split CRC must have 0 simulation collisions: {:?}",
        res.simulation.as_ref().map(|s| &s.collisions)
    );
    assert!(
        res.gcode_verification.as_ref().is_some_and(|v| v.ok),
        "Multi-Z split CRC must pass G-code verification"
    );
    let gcode = match res.gcode.as_ref().unwrap() {
        CompiledGcode::Setups(m) => m.get("setup_1").unwrap(),
        CompiledGcode::Single(s) => s,
    };
    // Verify no rapid XY traverse occurs below clamp top (Z23) across a long distance (> 25mm)
    let mut cur_x = 0.0f64;
    let mut cur_y = 0.0f64;
    let mut cur_z = 35.0f64;
    let mut modal_rapid = true;
    for ln in gcode.lines() {
        if ln.contains("G28") || ln.contains("G53") || ln.contains("G91") {
            cur_z = 35.0;
            continue;
        }
        if ln.contains("G00") {
            modal_rapid = true;
        } else if ln.contains("G01") || ln.contains("G02") || ln.contains("G03") {
            modal_rapid = false;
        }
        let mut nx = cur_x;
        let mut ny = cur_y;
        let mut nz = cur_z;
        let mut has_xy = false;
        for tok in ln.split_whitespace() {
            if let Some(v) = tok.strip_prefix('X').and_then(|s| s.parse::<f64>().ok()) {
                nx = v;
                has_xy = true;
            } else if let Some(v) = tok.strip_prefix('Y').and_then(|s| s.parse::<f64>().ok()) {
                ny = v;
                has_xy = true;
            } else if let Some(v) = tok.strip_prefix('Z').and_then(|s| s.parse::<f64>().ok()) {
                nz = v;
            }
        }
        if modal_rapid && has_xy {
            let dist = (nx - cur_x).hypot(ny - cur_y);
            // Any long rapid (> 30mm) crossing inside/over the workpiece/clamp zone must be >= 25mm
            let over_plate = (cur_x.abs() <= 120.0 && cur_y.abs() <= 60.0)
                || (nx.abs() <= 120.0 && ny.abs() <= 60.0);
            if dist > 30.0 && over_plate {
                assert!(
                    cur_z >= 25.0,
                    "Unsafe low-Z rapid traverse ({dist:.1}mm at Z={cur_z:.2}) on line: {ln}"
                );
            }
        }
        cur_x = nx;
        cur_y = ny;
        cur_z = nz;
    }
}

#[test]
fn v0241_fix5_plain_hss_spot_drill_micro_peck_and_scaled_feed() {
    // 1. Plain HSS spot_drill at 0.05 mm/rev must NOT trigger drill rubbing warning!
    // 2. Micro Ø1.5mm plain HSS drill with optimal Q0.80mm must NOT invert risk_q < ap_max!
    // 3. Ø4.5mm plain HSS drill at 0.06 mm/rev is optimal (scaled below 6mm)!
    // 4. Ø18.0mm plain HSS drill at 0.15 mm/rev is optimal (scaled above 10.5mm)!
    let src = r#"
clearnc v1
program "V0241_HSS_Scaling" {
  flavor: mill_3axis
  units: metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (140mm, 100mm, 25mm) }
tools {
  tool spot_hss { pocket: 1, type: spot_drill, dia: 6mm, angle: 90deg, material: hss, coolant_type: external, reach: 30mm }
  tool micro_15 { pocket: 2, type: twist_drill, dia: 1.5mm, angle: 118deg, max_depth: 12mm, reach: 18mm, depth_ref: full_dia, material: hss, coolant_type: external }
  tool d45 { pocket: 3, type: twist_drill, dia: 4.5mm, angle: 118deg, max_depth: 25mm, reach: 32mm, depth_ref: full_dia, material: hss, coolant_type: external }
  tool d18 { pocket: 4, type: twist_drill, dia: 18mm, angle: 118deg, max_depth: 35mm, reach: 50mm, depth_ref: full_dia, material: hss, coolant_type: external }
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 8mm, jaw_top_z: -18mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "Spot with plain HSS" {
    spot_drill { tool: spot_hss, at: [(-30mm, 0mm), (0mm, 0mm), (30mm, 0mm)], z_top: 0mm, depth: 1.5mm, speed: 350 rpm, feed: 21 mm/min, coolant: flood }
  }
  step "Micro 1.5mm" {
    drill { tool: micro_15, at: [(-30mm, 0mm)], z_top: 0mm, depth: 3.0mm, peck: 0.8mm, speed: 1500 rpm, feed: 50 mm/min, coolant: flood }
  }
  step "Mid 4.5mm" {
    drill { tool: d45, at: [(0mm, 0mm)], z_top: 0mm, depth: 12mm, peck: 1.0mm, speed: 500 rpm, feed: 30 mm/min, coolant: flood }
  }
  step "Large 18mm" {
    drill { tool: d18, at: [(30mm, 0mm)], z_top: 0mm, depth: 18mm, peck: 3.5mm, speed: 130 rpm, feed: 19.5 mm/min, coolant: flood }
  }
}
"#;
    let res = compile_program_full(src, Some("mitsubishi_m80"), None, Some(5242), Some(false), None);
    assert!(res.ok, "errs={:?}", res.validation.diagnostics);
    let ops = &res.process_health.as_ref().unwrap().ops;
    let spot = ops.iter().find(|o| o.tool_name == "spot_hss").unwrap();
    assert_eq!(spot.feed.status, "optimal", "plain HSS spot_drill at 0.05 mm/rev must not warn: {:?}", spot.feed.note);

    let micro = ops.iter().find(|o| o.tool_name == "micro_15").unwrap();
    assert_eq!(
        micro.doc.as_ref().unwrap().status,
        "optimal",
        "Ø1.5mm micro-drill at Q0.80mm must be optimal (no risk_q inversion): {:?}",
        micro.doc.as_ref().unwrap().note
    );

    let d45 = ops.iter().find(|o| o.tool_name == "d45").unwrap();
    assert_eq!(d45.feed.status, "optimal", "Ø4.5mm plain HSS at 0.06 mm/rev must be optimal: {:?}", d45.feed.note);

    let d18 = ops.iter().find(|o| o.tool_name == "d18").unwrap();
    assert_eq!(d18.feed.status, "optimal", "Ø18mm plain HSS at 0.15 mm/rev must be optimal: {:?}", d18.feed.note);

    let rules = warning_rules(&res);
    assert!(
        !rules.iter().any(|r| r == "mill_drill_rubbing_work_hardening" || r == "mill_drill_feed_too_high"),
        "Expected 0 false drill feed warnings, got {rules:?}"
    );
}

#[test]
fn v0241_fix6_and_fix7_scaled_hssco_light_feed_spot_drill_idiom_and_oxide_torsion() {
    let src = r#"
clearnc v1
program "V0241_HSSCo_And_Spot_Idiom" {
  flavor: mill_3axis
  units: metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (120mm, 80mm, 30mm) }
tools {
  tool spot_10 { pocket: 1, type: spot_drill, dia: 10mm, angle: 90deg, depth_ref: tip, material: hss_co, reach: 30mm }
  tool d4_co { pocket: 2, type: twist_drill, dia: 4.0mm, angle: 118deg, max_depth: 25mm, reach: 32mm, depth_ref: full_dia, material: hss_co, coolant_type: external }
  tool d65_hss { pocket: 3, type: twist_drill, dia: 6.5mm, angle: 118deg, max_depth: 35mm, reach: 42mm, depth_ref: full_dia, material: hss, coolant_type: external }
  tool d65_ox { pocket: 4, type: twist_drill, dia: 6.5mm, angle: 118deg, max_depth: 35mm, reach: 42mm, depth_ref: full_dia, material: hss_oxide, coolant_type: external }
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 8mm, jaw_top_z: -20mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "Spot via drill op idiom" {
    drill { tool: spot_10, at: [(-20mm, 0mm), (0mm, 0mm), (20mm, 0mm)], z_top: 0mm, depth: 1.4mm, speed: 350 rpm, feed: 30 mm/min, coolant: flood }
  }
  step "Deep Ø4.0 HSS-Co at 0.065 mm/rev" {
    drill { tool: d4_co, at: [(-20mm, 0mm)], z_top: 0mm, depth: 12mm, peck: 1.0mm, speed: 800 rpm, feed: 52 mm/min, coolant: flood }
  }
  step "Deep Ø6.5 plain HSS at 0.090 mm/rev" {
    drill { tool: d65_hss, at: [(0mm, 0mm)], z_top: 0mm, depth: 20.5mm, peck: 1.5mm, speed: 400 rpm, feed: 36 mm/min, coolant: flood }
  }
  step "Deep Ø6.5 hss_oxide identical to hss" {
    drill { tool: d65_ox, at: [(20mm, 0mm)], z_top: 0mm, depth: 20.5mm, peck: 1.5mm, speed: 400 rpm, feed: 36 mm/min, coolant: flood }
  }
}
"#;
    let res = compile_program_full(src, Some("mitsubishi_m80"), None, Some(5243), Some(false), None);
    assert!(res.ok, "errs={:?}", res.validation.diagnostics);
    let rules = warning_rules(&res);
    assert!(
        !rules.iter().any(|r| r == "mill_stainless_drill_missing_spot"),
        "`drill {{ tool: spot_10 }}` must satisfy prior spot check! got {rules:?}"
    );
    assert!(
        !rules.iter().any(|r| r == "mill_drill_deep_stainless_light_feed"),
        "Ø4.0 HSS-Co at 0.065 mm/rev and plain HSS at 0.090 mm/rev must not trigger light_feed! got {rules:?}"
    );
    let ops = &res.process_health.as_ref().unwrap().ops;
    let h_hss = ops.iter().find(|o| o.tool_name == "d65_hss").unwrap();
    let h_ox = ops.iter().find(|o| o.tool_name == "d65_ox").unwrap();
    assert_eq!(
        h_hss.drill_torsion_pct, h_ox.drill_torsion_pct,
        "hss_oxide must use 720 MPa torsional yield like hss (not carbide 950 MPa)!"
    );
}
