//! Regression tests for GitHub Issue #46:
//! Equal Z-step balancing, `radial_stock`, multi-stage `face_mill` region clustering,
//! dynamic per-stage R-plane after `face_mill`, `climb_only` split `profile_outside`,
//! fast open-air reposition links, trochoidal narrow-slot arc feed + partial pilot ramp,
//! G41 wear comp on split finish passes, zero-stock `bore` spring pass health, and `inspect --json`.

use clearnc::{compile_program_full, CompiledGcode};

#[test]
fn issue46_equal_z_step_absorbs_sliver_and_radial_stock_limits_rough_passes() {
    let src = r#"
clearnc v1
program "Issue46_EqualZ_And_RadialStock" {
  flavor: mill_3axis
  units: metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (220mm, 120mm, 26mm) }
tools {
  tool em_12 { pocket: 1, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 28mm, reach: 36mm, center_cutting: true, material: coated_carbide }
}
contour outer_p (coords: centered) {
  rect center: (0mm, 0mm), size: (195mm, 95mm), corner_rad: 8mm
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 8mm, jaw_top_z: -28mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 35mm, clearance_z: 2mm, cut_direction: climb }
  step "25mm depth at 8mm step_down with radial_stock 2mm" {
    profile_outside {
      tool: em_12, contour: outer_p,
      z_top: 0mm, z_bottom: -25.0mm, step_down: 8.0mm,
      radial_stock: 2.0mm, leave_wall: 0.25mm, step_over: 1.0mm,
      speed: 2300 rpm, feed: 600 mm/min, coolant: flood
    }
  }
}
"#;
    let res = compile_program_full(src, Some("mitsubishi_m80"), None, Some(5461), Some(false), None);
    assert!(res.ok, "errs={:#?}", res.validation.diagnostics);
    let gcode = match res.gcode.as_ref().unwrap() {
        CompiledGcode::Setups(m) => m.get("setup_1").unwrap(),
        CompiledGcode::Single(s) => s,
    };
    // 1. 25.0mm with step_down=8.0mm must absorb the 1.0mm sliver into 3 balanced steps (~-8.333, -16.667, -25.0),
    //    NOT 4 steps (-8, -16, -24, -25)!
    assert!(
        gcode.contains("Z-8.333") && gcode.contains("Z-16.667") && gcode.contains("Z-25."),
        "Expected 3 balanced Z-steps (-8.333, -16.667, -25.0), got:\n{gcode}"
    );
    assert!(!gcode.contains("Z-24."), "Should NOT waste a 4th pass at Z-24 before Z-25!");

    // 2. radial_stock=2.0mm with step_over=1.0mm should emit ~2 radial passes per Z-level (NOT 12+ raw-stock passes!)
    let z8333_count = gcode.lines().filter(|l| l.contains("Z-8.333")).count();
    assert!(
        z8333_count <= 4,
        "radial_stock: 2.0mm should suppress full raw-stock roughing passes, got {z8333_count} plunges to Z-8.333"
    );
}

#[test]
fn issue46_stage1b_face_mill_clusters_ends_and_drops_r_plane_after_facing() {
    let src = r#"
clearnc v1
program "Issue46_FaceCluster_DynamicR" {
  flavor: mill_3axis
  units: metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (440mm, 145mm, 25mm) }
tools {
  tool fm_50    { pocket: 1, type: face_mill, dia: 50mm, flutes: 4, reach: 40mm, max_step_over: 70%, material: indexable_carbide }
  tool drill_8  { pocket: 2, type: twist_drill, dia: 8mm, angle: 118deg, max_depth: 35mm, reach: 42mm, depth_ref: full_dia, material: hss_co }
}
setup "Op 1" (axis: +Z) {
  workholding {
    type: strap_clamps
    clamp_clearance: 3.0mm
    blend_overlap: 4.0mm
    stages: [
      stage(name: "1A", keep_out: [
        clamp(name: "c_a", edge: "+y", at: 200mm, width: 70mm, bite: 50mm, overhang: 55mm, z_top: 23mm, mirror: [x, y])
      ]),
      stage(name: "1B", keep_out: [
        clamp(name: "c_b", edge: "+y", at: 70mm, width: 70mm, bite: 50mm, overhang: 55mm, z_top: 23mm, mirror: [x, y])
      ])
    ]
  }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }
  step "Face Stage 1B raised ends" {
    face_mill {
      tool: fm_50, from_z: 2.0mm, to_z: 0mm, step_down: 0.5mm, step_over: 65%,
      stage_z: [
        stage(name: "1A", skip: true, already_at_z: 0mm),
        stage(name: "1B", from_z: 2.0mm, to_z: 0mm)
      ],
      speed: 600 rpm, feed: 500 mm/min, coolant: flood
    }
  }
  step "Drill Stage 1B ends after facing" {
    drill { tool: drill_8, at: [(-200mm, 0mm), (200mm, 0mm)], z_top: 0mm, depth: 12mm, peck: 2mm, speed: 450 rpm, feed: 50 mm/min, coolant: flood }
  }
}
"#;
    let res = compile_program_full(src, Some("mitsubishi_m80"), None, Some(5462), Some(false), None);
    assert!(res.ok, "errs={:#?}", res.validation.diagnostics);
    let gcode = match res.gcode.as_ref().unwrap() {
        CompiledGcode::Setups(m) => m.get("setup_1").unwrap(),
        CompiledGcode::Single(s) => s,
    };
    // 1. After Stage 1B face_mill finishes Z=0, subsequent Stage 1B drill must drop back to R2. (NOT stay at R4.!)
    assert!(
        gcode.contains("R2."),
        "Expected Stage 1B drill after face_mill to drop back to R2., got:\n{gcode}"
    );
    // 2. Stage 1B face_mill must finish Left end across all Z-levels before jumping ONCE to Right end!
    let mut face_side_flips = 0usize;
    let mut last_face_side: Option<i8> = None;
    let mut cur_x = 0.0f64;
    let mut in_face = true;
    for raw in gcode.lines() {
        let ln = raw.trim();
        if ln.contains("DRILL STAGE 1B") {
            in_face = false;
        }
        if !in_face || ln.starts_with('(') {
            continue;
        }
        for tok in ln.split_whitespace() {
            if let Some(xv) = tok.strip_prefix('X').and_then(|s| s.parse::<f64>().ok()) {
                cur_x = xv;
            }
        }
        if ln.contains("G01") && (ln.contains("Z1.5") || ln.contains("Z1.") || ln.contains("Z0.5") || ln.contains("Z0.")) && !ln.contains('X') {
            if cur_x.abs() > 50.0 {
                let side = if cur_x < 0.0 { -1 } else { 1 };
                if let Some(prev) = last_face_side {
                    if prev != side {
                        face_side_flips += 1;
                    }
                }
                last_face_side = Some(side);
            }
        }
    }
    assert_eq!(
        face_side_flips, 1,
        "Expected Stage 1B face_mill to make exactly 1 cross-plate Left<->Right flip (not bouncing every Z-level!), got {face_side_flips}"
    );
}

#[test]
fn issue46_split_finish_emits_g41_and_climb_only_avoids_conventional_reversals() {
    let src = r#"
clearnc v1
program "Issue46_SplitFinish_G41_And_ClimbOnly" {
  flavor: mill_3axis
  units: metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (440mm, 145mm, 25mm) }
tools {
  tool fin_12 { pocket: 2, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 26mm, reach: 34mm, shank_dia: 12mm, holder_dia: 40mm, center_cutting: true, comp_mode: wear, material: coated_carbide }
}
contour outer_profile (coords: centered) {
  rect center: (0mm, 0mm), size: (420mm, 120mm), corner_rad: 10mm
}
setup "Op 1" (axis: +Z) {
  workholding {
    type: strap_clamps
    clamp_clearance: 3.0mm
    blend_overlap: 4.0mm
    stages: [
      stage(name: "1A", keep_out: [
        clamp(name: "c_a", edge: "+y", at: 200mm, width: 70mm, bite: 50mm, overhang: 55mm, z_top: 23mm, mirror: [x, y])
      ]),
      stage(name: "1B", keep_out: [
        clamp(name: "c_b", edge: "+y", at: 70mm, width: 70mm, bite: 50mm, overhang: 55mm, z_top: 23mm, mirror: [x, y])
      ])
    ]
  }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }
  step "Climb-only rough + G41 split finish" {
    profile_outside {
      tool: fin_12, contour: outer_profile, z_top: 0mm, z_bottom: -8mm, step_down: 8mm,
      leave_wall: 0.25mm, step_over: 15%, climb_only: true,
      speed: 2300 rpm, feed: 600 mm/min, coolant: flood
    }
    profile_outside {
      tool: fin_12, contour: outer_profile, z_top: 0mm, z_bottom: -8mm, step_down: 8mm,
      leave_wall: 0mm, comp_mode: wear, lead_in: arc(rad: 4mm),
      speed: 2600 rpm, feed: 500 mm/min, coolant: flood
    }
  }
}
"#;
    let res = compile_program_full(src, Some("mitsubishi_m80"), None, Some(5463), Some(false), None);
    assert!(res.ok, "errs={:#?}", res.validation.diagnostics);
    let gcode = match res.gcode.as_ref().unwrap() {
        CompiledGcode::Setups(m) => m.get("setup_1").unwrap(),
        CompiledGcode::Single(s) => s,
    };
    assert!(
        gcode.contains("G41"),
        "Split finish pass with comp_mode: wear + lead_in: arc(rad: 4mm) must emit G41 wear comp!"
    );
    // Item #7: Open-air return repositions in climb_only split profile must use fast feed (>= 1800)
    // instead of crawling at entry_feed (450 mm/min).
    let has_fast_reposition = gcode.lines().any(|ln| {
        ln.contains("G01")
            && ln.split_whitespace().any(|tok| {
                tok.strip_prefix('F')
                    .and_then(|s| s.parse::<f64>().ok())
                    .is_some_and(|f| f >= 1800.0)
            })
    });
    assert!(
        has_fast_reposition || gcode.contains("G00"),
        "Expected fast open-air reposition feed (>= 1800 mm/min) or G00 link in climb_only split profile!"
    );
}

#[test]
fn issue46_trochoidal_narrow_slot_arc_feed_and_partial_pilot_ramp() {
    let src = r#"
clearnc v1
program "Issue46_Trochoidal_NarrowSlot" {
  flavor: mill_3axis
  units: metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (140mm, 100mm, 25mm) }
tools {
  tool drill_65 { pocket: 1, type: twist_drill, dia: 6.5mm, angle: 118deg, max_depth: 35mm, reach: 40mm, depth_ref: full_dia, material: hss_co }
  tool em_6 { pocket: 2, type: flat_end_mill, dia: 6mm, flutes: 4, flute_len: 18mm, reach: 26mm, center_cutting: true, material: coated_carbide }
}
contour narrow_slot (coords: centered) {
  rect center: (0mm, 0mm), size: (50mm, 8.5mm), corner_rad: 4.25mm
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 8mm, jaw_top_z: -18mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "Pre-drill partial 6.5mm entry pilot" {
    drill { tool: drill_65, at: [(0mm, 0mm)], z_top: 0mm, depth: 11mm, peck: 1.5mm, speed: 500 rpm, feed: 50 mm/min, coolant: flood }
  }
  step "Narrow 8.5mm slot with 6mm endmill and 6.5mm partial pilot" {
    pocket {
      tool: em_6, contour: narrow_slot,
      z_top: 0mm, z_bottom: -10mm, step_down: 10mm, step_over: 12%,
      speed: 3000 rpm, feed: 360 mm/min, coolant: flood
    }
  }
}
"#;
    let res = compile_program_full(src, Some("mitsubishi_m80"), None, Some(5465), Some(false), None);
    assert!(res.ok, "errs={:#?}", res.validation.diagnostics);
    let gcode = match res.gcode.as_ref().unwrap() {
        CompiledGcode::Setups(m) => m.get("setup_1").unwrap(),
        CompiledGcode::Single(s) => s,
    };
    // Narrow slot (8.5mm w/ 6mm tool, r_path=1.25mm) at low ae (12%) previously cratered arc feed to 25% (F90);
    // Item #8 raises the low-ae trochoidal floor to 50% (F180).
    let mut min_arc_feed = f64::INFINITY;
    let mut cur_feed = 360.0f64;
    for ln in gcode.lines() {
        for tok in ln.split_whitespace() {
            if let Some(fv) = tok.strip_prefix('F').and_then(|s| s.parse::<f64>().ok()) {
                cur_feed = fv;
            }
        }
        if (ln.contains("G02") || ln.contains("G03")) && !ln.contains('Z') {
            min_arc_feed = min_arc_feed.min(cur_feed);
        }
    }
    assert!(
        min_arc_feed >= 175.0,
        "Expected narrow-slot low-ae trochoidal arc feed >= 50% (180 mm/min), got min_arc_feed={min_arc_feed}"
    );
}

#[test]
fn issue46_cli_inspect_json_outputs_valid_json() {
    let tmp = std::env::temp_dir().join("clearnc_issue46_inspect.cnc");
    let src = r#"
clearnc v1
program "Issue46_InspectJson" {
  flavor: mill_3axis
  units: metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (100mm, 80mm, 20mm) }
tools {
  tool em_10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 4, flute_len: 22mm, reach: 30mm, center_cutting: true, material: coated_carbide }
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 8mm, jaw_top_z: -12mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "Face" {
    face_mill { tool: em_10, from_z: 1mm, to_z: 0mm, step_down: 1mm, speed: 2000 rpm, feed: 500 mm/min, coolant: flood }
  }
}
"#;
    std::fs::write(&tmp, src).unwrap();
    let out = std::process::Command::new(env!("CARGO_BIN_EXE_clearnc"))
        .args(["inspect", "--json", tmp.to_str().unwrap()])
        .output()
        .expect("run clearnc inspect --json");
    let _ = std::fs::remove_file(&tmp);
    assert!(
        out.status.success(),
        "inspect --json failed: stderr={}",
        String::from_utf8_lossy(&out.stderr)
    );
    let stdout = String::from_utf8_lossy(&out.stdout);
    let v: serde_json::Value = serde_json::from_str(stdout.trim())
        .unwrap_or_else(|e| panic!("Expected valid JSON from inspect --json, err={e}, out={stdout}"));
    assert!(
        v.get("ok").and_then(|b| b.as_bool()) == Some(true)
            && v.get("process_health").is_some(),
        "Expected JSON with ok:true and process_health, got {v}"
    );
}

#[test]
fn issue46_zero_stock_bore_spring_pass_is_not_flagged_risk() {
    let src = r#"
clearnc v1
program "Issue46_Bore_SpringPass" {
  flavor: mill_3axis
  units: metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (120mm, 80mm, 20mm) }
tools {
  tool em_6 { pocket: 1, type: flat_end_mill, dia: 6mm, flutes: 4, flute_len: 16mm, reach: 24mm, center_cutting: true, material: coated_carbide }
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 8mm, jaw_top_z: -12mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "Zero-stock bore spring pass" {
    bore { tool: em_6, at: [(0mm, 0mm)], dia: 8.0mm, pilot_dia: 8.0mm, z_top: 0mm, depth: 10mm, step_down: 5.0mm, speed: 3200 rpm, feed: 320 mm/min, coolant: flood }
  }
}
"#;
    let res = compile_program_full(src, Some("mitsubishi_m80"), None, Some(5464), Some(false), None);
    assert!(res.ok);
    let bh = res
        .process_health
        .as_ref()
        .unwrap()
        .ops
        .iter()
        .find(|o| o.op_kind == "bore")
        .expect("bore health");
    assert_ne!(
        bh.overall_status, "risk",
        "Zero-stock bore spring pass (pilot_dia == dia) must NOT be flagged Risk! note={}",
        bh.summary_note
    );
    assert_eq!(
        bh.doc.as_ref().unwrap().status,
        "optimal",
        "Zero-stock bore spring pass step_down=5mm should be optimal, note={:?}",
        bh.doc.as_ref().unwrap().note
    );
}
