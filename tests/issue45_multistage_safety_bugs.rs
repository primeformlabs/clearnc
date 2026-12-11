//! Regression tests for GitHub Issue #45:
//! 1. Cross-stage `outer_profile` roughing suppression must NEVER drop Stage 1B roughing
//!    passes when a stage-filtered Stage 1A op (e.g. `stages: ["1A"]`, Z-24..-26) ran first,
//!    and must track full Z-intervals `[z_bot, z_top]` rather than just `z_bot`.
//! 2. Tight `G99` drill traverses passing within `< 1.0mm` above `clamp_clearance` beside active
//!    stage clamps must force `G80` + full `retract_z` and emit `mill_drill_tight_clamp_clearance`.
//! 3. Under-part `parallels` / `risers` in Op 1 `workholding` must be collision-checked against
//!    full-depth outer profiles and through-drill tips in Validator, Simulator, and Certifier.

use clearnc::{compile_program_full, CompiledGcode, Severity};

#[test]
fn issue45_bug1_stage1a_bottom_shelf_never_drops_stage1b_roughing_passes() {
    let src = r#"
clearnc v1
program "Issue45_Bug1_CrossStage_OuterProfile" {
  flavor: mill_3axis
  units: metric
  material: "SUS304" (170 HB)
  author: engineer
}
stock { form: block, size: (440mm, 145mm, 26mm) }
tools {
  tool rough_12 { pocket: 2, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 28mm, reach: 36mm, shank_dia: 12mm, holder_dia: 40mm, center_cutting: true, material: coated_carbide }
}
contour outer_profile (coords: centered) {
  rect center: (0mm, 0mm), size: (415mm, 120mm), corner_rad: 10mm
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
  step "Stage 1A bottom shelf cleanup" {
    profile_outside {
      tool: rough_12, contour: outer_profile, stages: ["1A"],
      z_top: -24.0mm, z_bottom: -26.0mm, step_down: 2.0mm,
      leave_wall: 0.25mm, step_over: 12%, speed: 2300 rpm, feed: 600 mm/min, coolant: flood
    }
  }
  step "Stage 1B full depth rough outer profile" {
    profile_outside {
      tool: rough_12, contour: outer_profile, skip_stages: ["1A"],
      z_top: 0mm, z_bottom: -26.0mm, step_down: 8.7mm,
      leave_wall: 0.25mm, step_over: 12%, speed: 2300 rpm, feed: 600 mm/min, coolant: flood
    }
  }
}
"#;
    let res = compile_program_full(
        src,
        Some("mitsubishi_m80"),
        None,
        Some(5451),
        Some(false),
        None,
    );
    let errs: Vec<_> = res
        .validation
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Error)
        .collect();
    assert!(errs.is_empty() && res.ok, "Compilation failed: {errs:#?}");

    let gcode = match res.gcode.as_ref().expect("gcode") {
        CompiledGcode::Setups(map) => map.get("setup_1").expect("setup_1"),
        CompiledGcode::Single(s) => s,
    };
    let stage1b = gcode.split("M00").nth(1).expect("Stage 1B section after M00");
    // Count distinct outer-roughing cutting strokes in Stage 1B (with 12.5mm radial stock at
    // 12% step_over = 1.44mm over 3 Z-levels and 2 ends, Stage 1B MUST have dozens of radial
    // passes — NOT just 1 final ring!).
    let arc_count = stage1b
        .lines()
        .filter(|l| l.contains("G02") || l.contains("G03"))
        .count();
    assert!(
        arc_count >= 40,
        "Stage 1B radial roughing passes were suppressed! Expected >= 40 corner arcs across 3 Z-levels and multiple radial step-ins, got {arc_count}"
    );
}

#[test]
fn issue45_bug2_tight_g99_drill_traverse_beside_stage1b_clamps_forces_g80_and_warns() {
    let src = r#"
clearnc v1
program "Issue45_Bug2_Tight_G99_Clamp_Skim" {
  flavor: mill_3axis
  units: metric
  material: "SUS304" (170 HB)
  author: engineer
}
stock { form: block, size: (625mm, 145mm, 25mm) }
tools {
  tool drill_65 { pocket: 3, type: twist_drill, dia: 6.5mm, angle: 118deg, max_depth: 35mm, reach: 42mm, shank_dia: 6.5mm, holder_dia: 36mm, depth_ref: full_dia, material: hss_co, coolant_type: external }
}
points holes_c { (-297.5mm, 40.0mm), (-297.5mm, -40.0mm), (285.5mm, 40.0mm), (285.5mm, -40.0mm) }
setup "Op 1" (axis: +Z) {
  workholding {
    type: strap_clamps
    clamp_clearance: 3.0mm
    blend_overlap: 4.0mm
    stages: [
      stage(name: "1A", keep_out: [
        clamp(name: "op1_edge_a", center: (280mm, 59.5mm), size: (80mm, 26mm), z_top: 23mm),
        clamp(name: "op1_edge_a_mx", center: (-280mm, 59.5mm), size: (80mm, 26mm), z_top: 23mm),
        clamp(name: "op1_edge_a_my", center: (280mm, -59.5mm), size: (80mm, 26mm), z_top: 23mm),
        clamp(name: "op1_edge_a_mx_my", center: (-280mm, -59.5mm), size: (80mm, 26mm), z_top: 23mm)
      ]),
      stage(name: "1B", keep_out: [
        // Y spans [46.5, 72.5] and [-72.5, -46.5]; drill R=3.25 + clamp_clearance=3.0 => 40+6.25=46.25 (0.25mm margin!)
        clamp(name: "op1_edge_b_px_py", center: (130mm, 59.5mm), size: (110mm, 26mm), z_top: 23mm),
        clamp(name: "op1_edge_b_mx_py", center: (-130mm, 59.5mm), size: (110mm, 26mm), z_top: 23mm),
        clamp(name: "op1_edge_b_px_my", center: (130mm, -59.5mm), size: (110mm, 26mm), z_top: 23mm),
        clamp(name: "op1_edge_b_mx_my", center: (-130mm, -59.5mm), size: (110mm, 26mm), z_top: 23mm)
      ])
    ]
  }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }
  step "Drill C holes" {
    drill { tool: drill_65, at: holes_c, z_top: 0mm, depth: 18mm, peck: 1.5mm, speed: 500 rpm, feed: 50 mm/min, coolant: flood }
  }
}
"#;
    let res = compile_program_full(
        src,
        Some("mitsubishi_m80"),
        None,
        Some(5452),
        Some(false),
        None,
    );
    assert!(res.ok, "Should compile cleanly, errs={:#?}", res.validation.diagnostics);
    // 1. Validator must emit tight-clearance warning (< 1.0mm over clamp_clearance)
    assert!(
        res.validation
            .diagnostics
            .iter()
            .any(|d| d.severity == Severity::Warning && d.rule == "mill_drill_tight_clamp_clearance"),
        "Expected mill_drill_tight_clamp_clearance warning, got: {:#?}",
        res.validation.diagnostics
    );
    // 2. G-code MUST NOT cross from X=-297.5 to X=+285.5 at low G99 R-plane — must emit G80 + G00 Z35. first!
    let gcode = match res.gcode.as_ref().expect("gcode") {
        CompiledGcode::Setups(map) => map.get("setup_1").expect("setup_1"),
        CompiledGcode::Single(s) => s,
    };
    let mut in_g99_cycle = false;
    let mut cur_x = 0.0f64;
    let mut crossed_clamp_at_g99 = false;
    for raw in gcode.lines() {
        let ln = raw.trim();
        if ln.starts_with('(') || ln.is_empty() {
            continue;
        }
        if ln.contains("G80") {
            in_g99_cycle = false;
        }
        if ln.contains("G99") && (ln.contains("G81") || ln.contains("G82") || ln.contains("G83")) {
            in_g99_cycle = true;
        } else if ln.contains("G98") && (ln.contains("G81") || ln.contains("G82") || ln.contains("G83")) {
            in_g99_cycle = false;
        }
        let prev_x = cur_x;
        for tok in ln.split_whitespace() {
            if let Some(xv) = tok.strip_prefix('X').and_then(|s| s.parse::<f64>().ok()) {
                cur_x = xv;
            }
        }
        if in_g99_cycle && prev_x * cur_x < 0.0 && (cur_x - prev_x).abs() > 200.0 {
            crossed_clamp_at_g99 = true;
        }
    }
    assert!(
        !crossed_clamp_at_g99,
        "Drill crossed Stage 1B clamp X-span at low G99 R-plane instead of forcing G80 + G00 Z35.! G-code:\n{gcode}"
    );
}

#[test]
fn issue45_bug3_under_part_parallels_catch_profile_and_drill_collisions_and_pass_when_clear() {
    let make_src = |parallels_block: &str, hole_x: f64| {
        format!(
            r#"
clearnc v1
program "Issue45_Bug3_UnderPart_Parallels" {{
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
  author: engineer
}}
stock {{ form: block, size: (220mm, 120mm, 20mm) }}
tools {{
  tool em_10    {{ pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 26mm, reach: 34mm, center_cutting: true, material: carbide }}
  tool drill_8  {{ pocket: 2, type: twist_drill, dia: 8mm, angle: 118deg, max_depth: 35mm, reach: 42mm, depth_ref: full_dia, material: hss_co }}
}}
contour part_outer (coords: centered) {{
  rect center: (0mm, 0mm), size: (200mm, 100mm), corner_rad: 6mm
}}
setup "Op 1" (axis: +Z) {{
  workholding {{
    type: strap_clamps
    {parallels_block}
  }}
  datum {{ work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }}
  safety {{ retract_z: 30mm, clearance_z: 2.0mm, cut_direction: climb }}
  step "Breakthrough outer profile" {{
    profile_outside {{ tool: em_10, contour: part_outer, z_top: 0mm, z_bottom: -21.5mm, step_down: 11mm, speed: 5000 rpm, feed: 1000 mm/min, coolant: flood }}
  }}
  step "Through drill" {{
    drill {{ tool: drill_8, at: [({hole_x}mm, 0mm)], z_top: 0mm, depth: 20.5mm, peck: 4mm, speed: 2000 rpm, feed: 240 mm/min, coolant: flood }}
  }}
}}
"#
        )
    };

    // 1. Safe inward parallels (Y in [-25, +25], X in [±40, ±70], z_top = -20mm) + hole at X=0 => 0 errors & 0 sim collisions!
    let safe_src = make_src(
        r#"parallels: [ parallel(name: "par_mid", center: (55mm, 0mm), size: (30mm, 50mm), z_top: -20mm, mirror: [x]) ]"#,
        0.0,
    );
    let safe_res = compile_program_full(&safe_src, Some("mitsubishi_m80"), None, Some(5453), Some(true), Some("standard"));
    let safe_errs: Vec<_> = safe_res.validation.diagnostics.iter().filter(|d| d.severity == Severity::Error).collect();
    assert!(safe_errs.is_empty() && safe_res.ok, "Safe parallels must compile with 0 errors, got: {safe_errs:#?}");
    assert!(
        safe_res.simulation.as_ref().unwrap().collisions.is_empty(),
        "Safe parallels must have 0 sim collisions, got: {:#?}",
        safe_res.simulation.as_ref().unwrap().collisions
    );

    // 2. Parallel placed right under outer profile edge (Y in [45, 65]) => Validator error + Sim collision!
    let hit_prof_src = make_src(
        r#"risers: [ riser(name: "riser_edge", center: (0mm, 55mm), size: (60mm, 20mm), z_top: -20mm) ]"#,
        0.0,
    );
    let hit_prof_res = compile_program_full(&hit_prof_src, Some("mitsubishi_m80"), None, Some(5454), Some(true), Some("standard"));
    assert!(
        hit_prof_res
            .validation
            .diagnostics
            .iter()
            .any(|d| d.severity == Severity::Error && d.rule == "mill_parallel_riser_collision"),
        "Expected mill_parallel_riser_collision error when outer profile hits riser, got: {:#?}",
        hit_prof_res.validation.diagnostics
    );

    // 3. Through-drill punching into parallel at X=55, Y=0 => Validator error!
    let hit_drill_src = make_src(
        r#"parallels: [ parallel(name: "par_mid", center: (55mm, 0mm), size: (30mm, 50mm), z_top: -20mm, mirror: [x]) ]"#,
        55.0,
    );
    let hit_drill_res = compile_program_full(&hit_drill_src, Some("mitsubishi_m80"), None, Some(5455), Some(true), Some("standard"));
    assert!(
        hit_drill_res
            .validation
            .diagnostics
            .iter()
            .any(|d| d.severity == Severity::Error && d.rule == "mill_parallel_riser_collision"),
        "Expected mill_parallel_riser_collision error when drill tip hits parallel, got: {:#?}",
        hit_drill_res.validation.diagnostics
    );
}
