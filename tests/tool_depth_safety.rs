//! Compile-time tool `max_depth` and `reach` (including recessed pocket immersion)
//! safety verification suite across all 4 machining flavors (`mill_3axis`, `mill_5axis`,
//! `lathe`, `mill_turn`).

use std::path::PathBuf;

use clearnc::compile_program_full;

fn compile_only(src: &str, controller: Option<&str>) -> clearnc::CompileResult {
    compile_program_full(src, controller, None, None, Some(false), Some("standard"))
}

#[test]
fn mill3_drill_exceeds_max_depth_even_when_reach_is_larger() {
    // Regression for `.or_else()` bug where `reach: 60mm` shadowed `max_depth: 30mm`.
    let src = r#"clearnc v1
program "Mill3_MaxDepth_Shadow" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (100mm, 80mm, 50mm) }
tools {
  tool d8 { type: twist_drill, dia: 8mm, flute_len: 32mm, reach: 60mm, max_depth: 30mm }
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 5mm, jaw_top_z: -45mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "Over-deep drill" {
    drill {
      tool: d8
      at: [(0mm, 0mm)]
      z_top: 0mm
      depth: 35mm
      peck: 5mm
      speed: 3500 rpm
      feed: 350 mm/min
      coolant: flood
    }
  }
}
"#;
    let res = compile_only(src, Some("mitsubishi_m80"));
    assert!(!res.ok, "drill exceeding max_depth must fail validation even when reach is larger");
    assert!(
        res.validation
            .diagnostics
            .iter()
            .any(|d| d.code == "CNC-M05" && d.rule == "mill_tool_max_depth"),
        "expected CNC-M05 / mill_tool_max_depth, got:\n{}",
        res.validation.format_human()
    );
}

#[test]
fn mill3_recessed_pocket_drill_and_pocket_exceed_reach() {
    // Drilling 30mm deep starting from a -15mm recessed pocket floor reaches Z=-45mm,
    // which fits max_depth (35mm) but collides the holder at reach (40mm).
    let src = r#"clearnc v1
program "Mill3_Recessed_Reach" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (120mm, 90mm, 55mm) }
tools {
  tool em10 { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 20mm, reach: 25mm, center_cutting: true }
  tool d8   { type: twist_drill, dia: 8mm, flute_len: 35mm, reach: 40mm, max_depth: 35mm }
}
contour pocket_c {
  rect center: (0mm, 0mm), size: (60mm, 40mm), corner_rad: 6mm
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 5mm, jaw_top_z: -50mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "Recessed pocket & drill" {
    pocket {
      tool: em10
      boundary: pocket_c
      z_top: -15mm
      z_bottom: -30mm
      step_down: 5mm
      step_over: 45%
      speed: 8000 rpm
      feed: 1400 mm/min
      coolant: flood
    }
    drill {
      tool: d8
      at: [(0mm, 0mm)]
      z_top: -15mm
      depth: 30mm
      peck: 5mm
      speed: 3500 rpm
      feed: 350 mm/min
      coolant: flood
    }
  }
}
"#;
    let res = compile_only(src, Some("mitsubishi_m80"));
    assert!(!res.ok, "recessed pocket immersion exceeding reach must fail validation");
    let reach_errs: Vec<_> = res
        .validation
        .diagnostics
        .iter()
        .filter(|d| d.code == "CNC-M05" && d.rule == "mill_tool_reach")
        .collect();
    assert!(
        reach_errs.len() >= 2,
        "expected reach errors on BOTH recessed pocket (30mm > 25mm) and recessed drill (45mm > 40mm), got:\n{}",
        res.validation.format_human()
    );
}

#[test]
fn mill5_drill_exceeds_max_depth_and_recessed_reach() {
    // 1. max_depth (30mm) exceeded with larger reach (60mm)
    let src_md = r#"clearnc v1
program "Mill5_MaxDepth_Shadow" {
  flavor: mill_5axis
  units: metric
  material: "6061-T6"
}
machine {
  kinematics: trunnion_ac
  a_limits: -120deg..120deg
  b_limits: -30deg..30deg
  c_limits: -360deg..360deg
  clearance_sphere_rad: 130mm
}
stock { form: block, size: (90mm, 90mm, 60mm) }
tools {
  tool d6 { type: twist_drill, dia: 6mm, flute_len: 32mm, reach: 60mm, max_depth: 30mm, holder_dia: 30mm, holder_len: 40mm }
}
setup "Op 1" (axis: +Z) {
  workholding { type: five_axis_vise, grip_z: -52mm, vise_top_z: -52mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 2mm, clearance_sphere_rad: 130mm, cut_direction: climb }
  step "Over-deep 5-axis drill" {
    drill { tool: d6, at: [(0mm, 0mm)], z_top: 0mm, depth: 35mm, peck: 5mm, speed: 4000 rpm, feed: 350 mm/min, coolant: flood }
  }
}
"#;
    let res_md = compile_only(src_md, Some("fanuc_5axis"));
    assert!(!res_md.ok);
    assert!(
        res_md
            .validation
            .diagnostics
            .iter()
            .any(|d| d.code == "CNC-5X03" && d.rule == "mill5_tool_max_depth"),
        "expected CNC-5X03 / mill5_tool_max_depth, got:\n{}",
        res_md.validation.format_human()
    );

    // 2. Recessed 5-axis drill exceeding reach (z_top: -15mm, depth: 30mm -> 45mm > reach 40mm)
    let src_reach = src_md
        .replace("reach: 60mm, max_depth: 30mm", "reach: 40mm, max_depth: 35mm")
        .replace("z_top: 0mm, depth: 35mm", "z_top: -15mm, depth: 30mm");
    let res_reach = compile_only(&src_reach, Some("fanuc_5axis"));
    assert!(!res_reach.ok);
    assert!(
        res_reach
            .validation
            .diagnostics
            .iter()
            .any(|d| d.code == "CNC-5X03" && d.rule == "holder_reach_exceeded"),
        "expected CNC-5X03 / holder_reach_exceeded, got:\n{}",
        res_reach.validation.format_human()
    );
}

#[test]
fn lathe_drill_exceeds_max_depth_and_reach() {
    let base = r#"clearnc v1
program "Lathe_Drill_Depth" {
  flavor: lathe
  units: metric
  material: "4140"
}
stock { form: round_bar, dia: 50mm, stick_out: 70mm }
tools {
  tool d14 { type: twist_drill, dia: 14mm, reach: 60mm, max_depth: 30mm }
}
setup "Op 1" {
  workholding { type: chuck_3jaw, grip_len: 20mm, jaw_face_z: -55mm }
  datum { z_zero: front_face }
  safety { max_spindle: 2800 rpm, safe_index: (dia 120mm, z 60mm) }
  step "Drill" {
    drill { tool: d14, depth: 35mm, peck: 8mm, speed: 900 rpm, feed: 0.12 mm/rev, coolant: flood }
  }
}
"#;
    let res_md = compile_only(base, Some("syntec_22ta"));
    assert!(!res_md.ok);
    assert!(
        res_md
            .validation
            .diagnostics
            .iter()
            .any(|d| d.code == "CNC-L08" && d.rule == "tool_depth_exceeded"),
        "expected CNC-L08 / tool_depth_exceeded, got:\n{}",
        res_md.validation.format_human()
    );

    let reach_src = base.replace("reach: 60mm, max_depth: 30mm", "reach: 30mm, max_depth: 50mm");
    let res_r = compile_only(&reach_src, Some("syntec_22ta"));
    assert!(!res_r.ok);
    assert!(
        res_r
            .validation
            .diagnostics
            .iter()
            .any(|d| d.code == "CNC-L08" && d.rule == "tool_reach_exceeded"),
        "expected CNC-L08 / tool_reach_exceeded, got:\n{}",
        res_r.validation.format_human()
    );
}

#[test]
fn millturn_centerline_and_live_angled_drill_and_mill_enforce_max_depth_and_reach() {
    // 1. Centerline drill exceeding max_depth (reach 60mm must NOT shadow max_depth 30mm!)
    let base = r#"clearnc v1
program "MillTurn_Depth_Safety" {
  flavor: mill_turn
  units: metric
  material: "4140"
}
machine {
  kinematics: integrex_mill_turn_bc
  b_limits: -30deg..210deg
  c_limits: -360deg..360deg
  has_sub_spindle: false
  clearance_sphere_rad: 150mm
}
stock { form: round_bar, dia: 50mm, stick_out: 90mm }
tools {
  tool d16  { type: twist_drill,   dia: 16mm, flute_len: 35mm, reach: 60mm, max_depth: 30mm }
  tool d5   { type: twist_drill,   dia: 5mm,  flute_len: 25mm, reach: 60mm, max_depth: 20mm }
  tool em10 { type: flat_end_mill, dia: 10mm, flutes: 4, flute_len: 12mm, reach: 15mm, center_cutting: true }
}
contour flat_c {
  rect center: (0mm, 0mm), size: (14mm, 30mm), corner_rad: 2mm
}
setup "Op 1" {
  workholding { main_chuck: hard_3jaw, grip_len: 25mm, jaw_face_z: -80mm }
  datum { work_offset: G54 }
  safety { safe_index: (dia 150mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, retract_z: 25mm, max_spindle: 3000 rpm, jaw_margin: 3mm }
  step "Centerline drill over max_depth" {
    drill { tool: d16, depth: 35mm, peck: 6mm, speed: 900 rpm, feed: 0.14 mm/rev, coolant: flood }
  }
}
"#;
    let res_cl = compile_only(base, Some("mazak_integrex_i200st"));
    assert!(!res_cl.ok);
    assert!(
        res_cl
            .validation
            .diagnostics
            .iter()
            .any(|d| d.code == "CNC-MT06" && d.rule == "millturn_tool_max_depth"),
        "expected CNC-MT06 / millturn_tool_max_depth on centerline drill, got:\n{}",
        res_cl.validation.format_human()
    );

    // 2. Live-tool B45 angled drill exceeding max_depth (25mm > max_depth 20mm, reach 60mm)
    let angled = base.replace(
        "drill { tool: d16, depth: 35mm, peck: 6mm, speed: 900 rpm, feed: 0.14 mm/rev, coolant: flood }",
        r#"work_plane "Angled_45" (tilt_b: 45deg, rotate_c: 0deg, origin: (20mm, 0mm, -30mm)) {
      drill { tool: d5, at: [(0mm, 0mm)], z_top: 0mm, depth: 25mm, peck: 4mm, speed: 3600 rpm, feed: 280 mm/min, coolant: flood }
    }"#,
    );
    let res_ang = compile_only(&angled, Some("mazak_integrex_i200st"));
    assert!(!res_ang.ok);
    assert!(
        res_ang
            .validation
            .diagnostics
            .iter()
            .any(|d| d.code == "CNC-MT06" && d.rule == "millturn_tool_max_depth"),
        "expected CNC-MT06 / millturn_tool_max_depth on live-tool angled drill, got:\n{}",
        res_ang.validation.format_human()
    );

    // 3. Live-tool recessed drill exceeding reach (z_top: -15mm, depth: 18mm -> immersion 33mm > reach 30mm)
    let recessed = base
        .replace("reach: 60mm, max_depth: 20mm", "reach: 30mm, max_depth: 25mm")
        .replace(
            "drill { tool: d16, depth: 35mm, peck: 6mm, speed: 900 rpm, feed: 0.14 mm/rev, coolant: flood }",
            r#"work_plane "Radial_90" (tilt_b: 90deg, rotate_c: 0deg, origin: (25mm, 0mm, -35mm)) {
      drill { tool: d5, at: [(0mm, 0mm)], z_top: -15mm, depth: 18mm, peck: 4mm, speed: 3600 rpm, feed: 280 mm/min, coolant: flood }
    }"#,
        );
    let res_rec = compile_only(&recessed, Some("mazak_integrex_i200st"));
    assert!(!res_rec.ok);
    assert!(
        res_rec
            .validation
            .diagnostics
            .iter()
            .any(|d| d.code == "CNC-MT06" && d.rule == "millturn_tool_reach"),
        "expected CNC-MT06 / millturn_tool_reach on recessed live-tool drill, got:\n{}",
        res_rec.validation.format_human()
    );

    // 4. Live-tool milling pocket exceeding reach (18mm > reach 15mm)
    let mill_over = base.replace(
        "drill { tool: d16, depth: 35mm, peck: 6mm, speed: 900 rpm, feed: 0.14 mm/rev, coolant: flood }",
        r#"work_plane "Flat_90" (tilt_b: 90deg, rotate_c: 0deg, origin: (25mm, 0mm, -40mm)) {
      pocket { tool: em10, boundary: flat_c, z_top: 0mm, z_bottom: -18mm, step_down: 3mm, step_over: 50%, speed: 4000 rpm, feed: 700 mm/min, coolant: flood }
    }"#,
    );
    let res_mill = compile_only(&mill_over, Some("mazak_integrex_i200st"));
    assert!(!res_mill.ok);
    assert!(
        res_mill
            .validation
            .diagnostics
            .iter()
            .any(|d| d.code == "CNC-MT06" && d.rule == "millturn_tool_reach"),
        "expected CNC-MT06 / millturn_tool_reach on over-reach live pocket, got:\n{}",
        res_mill.validation.format_human()
    );
}

#[test]
fn valid_drills_within_max_depth_and_reach_pass_across_all_four_flavors() {
    // 1. Valid 3-axis recessed pocket + drill (z_top: -10mm, depth: 20mm -> local 20 <= 25, immersion 30 <= 40)
    let m3 = r#"clearnc v1
program "Valid_M3" { flavor: mill_3axis, units: metric, material: "6061-T6" }
stock { form: block, size: (100mm, 80mm, 45mm) }
tools {
  tool em10 { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 20mm, reach: 35mm, center_cutting: true }
  tool d8   { type: twist_drill,   dia: 8mm,  flute_len: 25mm, reach: 40mm, max_depth: 25mm }
}
contour pocket_c {
  rect center: (0mm, 0mm), size: (40mm, 30mm), corner_rad: 6mm
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 5mm, jaw_top_z: -40mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "Cut pocket then drill floor" {
    pocket { tool: em10, boundary: pocket_c, z_top: 0mm, z_bottom: -10mm, step_down: 5mm, step_over: 45%, speed: 8000 rpm, feed: 1400 mm/min, coolant: flood }
    drill  { tool: d8,   at: [(0mm, 0mm)], z_top: -10mm, depth: 20mm, peck: 5mm, speed: 3500 rpm, feed: 350 mm/min, coolant: flood }
  }
}
"#;
    let r3 = compile_only(m3, Some("mitsubishi_m80"));
    assert!(r3.ok, "valid mill_3axis drill failed: {}", r3.validation.format_human());

    // 2. Valid 5-axis recessed pocket + drill (depth 25 <= max_depth 30, immersion 35 <= reach 45)
    let m5 = r#"clearnc v1
program "Valid_M5" { flavor: mill_5axis, units: metric, material: "6061-T6" }
machine { kinematics: trunnion_ac, a_limits: -120deg..120deg, b_limits: -30deg..30deg, c_limits: -360deg..360deg, clearance_sphere_rad: 130mm }
stock { form: block, size: (90mm, 90mm, 55mm) }
tools {
  tool em10 { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 20mm, reach: 35mm, holder_dia: 32mm, holder_len: 42mm, center_cutting: true }
  tool d6   { type: twist_drill,   dia: 6mm,  flute_len: 30mm, reach: 45mm, max_depth: 30mm, holder_dia: 30mm, holder_len: 40mm }
}
contour pocket_c {
  rect center: (0mm, 0mm), size: (40mm, 30mm), corner_rad: 6mm
}
setup "Op 1" (axis: +Z) {
  workholding { type: five_axis_vise, grip_z: -48mm, vise_top_z: -48mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 2mm, clearance_sphere_rad: 130mm, cut_direction: climb }
  step "Cut pocket then drill 5-axis floor" {
    pocket { tool: em10, boundary: pocket_c, z_top: 0mm, z_bottom: -10mm, step_down: 5mm, entry: helix, speed: 9000 rpm, feed: 1200 mm/min, coolant: flood }
    drill  { tool: d6,   at: [(0mm, 0mm)], z_top: -10mm, depth: 25mm, peck: 5mm, speed: 4000 rpm, feed: 350 mm/min, coolant: flood }
  }
}
"#;
    let r5 = compile_only(m5, Some("fanuc_5axis"));
    assert!(r5.ok, "valid mill_5axis drill failed: {}", r5.validation.format_human());

    // 3. Valid lathe drill (depth 25 <= max_depth 30 and reach 40)
    let lathe = r#"clearnc v1
program "Valid_Lathe" { flavor: lathe, units: metric, material: "4140" }
stock { form: round_bar, dia: 50mm, stick_out: 70mm }
tools {
  tool d14 { type: twist_drill, dia: 14mm, reach: 40mm, max_depth: 30mm }
}
setup "Op 1" {
  workholding { type: chuck_3jaw, grip_len: 20mm, jaw_face_z: -55mm }
  datum { z_zero: front_face }
  safety { max_spindle: 2800 rpm, safe_index: (dia 120mm, z 60mm) }
  step "Valid drill" {
    drill { tool: d14, depth: 25mm, peck: 8mm, speed: 900 rpm, feed: 0.12 mm/rev, coolant: flood }
  }
}
"#;
    let rl = compile_only(lathe, Some("syntec_22ta"));
    assert!(rl.ok, "valid lathe drill failed: {}", rl.validation.format_human());

    // 4. Valid mill_turn (both centerline and live angled drill within limits)
    let mt = r#"clearnc v1
program "Valid_MillTurn" { flavor: mill_turn, units: metric, material: "4140" }
machine { kinematics: integrex_mill_turn_bc, b_limits: -30deg..210deg, c_limits: -360deg..360deg, has_sub_spindle: false, clearance_sphere_rad: 150mm }
stock { form: round_bar, dia: 50mm, stick_out: 90mm }
tools {
  tool d16 { type: twist_drill, dia: 16mm, flute_len: 35mm, reach: 45mm, max_depth: 35mm }
  tool d5  { type: twist_drill, dia: 5mm,  flute_len: 25mm, reach: 38mm, max_depth: 25mm }
}
setup "Op 1" {
  workholding { main_chuck: hard_3jaw, grip_len: 25mm, jaw_face_z: -80mm }
  datum { work_offset: G54 }
  safety { safe_index: (dia 150mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, retract_z: 25mm, max_spindle: 3000 rpm, jaw_margin: 3mm }
  step "Centerline drill" {
    drill { tool: d16, depth: 25mm, peck: 6mm, speed: 900 rpm, feed: 0.14 mm/rev, coolant: flood }
  }
  step "Front-face live drill" {
    work_plane "Front_BCD" (tilt_b: 0deg, rotate_c: 0deg, origin: (0mm, 0mm, 0mm)) {
      drill { tool: d5, at: [(14mm, 0mm), (-14mm, 0mm)], z_top: 0mm, depth: 14mm, peck: 4mm, speed: 3600 rpm, feed: 280 mm/min, coolant: flood }
    }
  }
}
"#;
    let rmt = compile_only(mt, Some("mazak_integrex_i200st"));
    assert!(rmt.ok, "valid mill_turn drills failed: {}", rmt.validation.format_human());
}

#[test]
fn all_fourteen_examples_pass_tool_depth_and_reach_validation_without_false_positives() {
    let ex_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("examples");
    let mut count = 0usize;
    for entry in std::fs::read_dir(&ex_dir).expect("read examples/") {
        let path = entry.unwrap().path();
        if path.extension().and_then(|e| e.to_str()) != Some("cnc") {
            continue;
        }
        let src = std::fs::read_to_string(&path).unwrap();
        let res = compile_program_full(&src, None, None, None, Some(false), Some("standard"));
        assert!(
            res.ok,
            "Example '{}' failed validation after depth/reach safety hardening:\n{}",
            path.display(),
            res.validation.format_human()
        );
        count += 1;
    }
    assert_eq!(count, 19, "Expected all 19 canonical examples in examples/");
}
