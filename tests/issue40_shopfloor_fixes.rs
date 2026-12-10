use clearnc::{
    certify_program, compile_program_full, format_program, parse, validate_source,
    CertifyExecOptions, CertifyRequest, CompiledGcode, Severity,
};

fn modal_cutting_x_extents(
    moves: &[clearnc::motion::Move],
    tool: &str,
    op_kind: &str,
    y_filter: impl Fn(f64) -> bool,
) -> (f64, f64, usize) {
    let mut cur_x = 0.0f64;
    let mut cur_y = 0.0f64;
    let mut cur_z = 50.0f64;
    let mut cur_tool = String::new();
    let mut max_abs_x = 0.0f64;
    let mut max_x = f64::NEG_INFINITY;
    let mut count = 0usize;
    for m in moves {
        if let Some(ref t) = m.tool_name { cur_tool = t.clone(); }
        if let Some(x) = m.x { cur_x = x; }
        if let Some(y) = m.y { cur_y = y; }
        if let Some(z) = m.z { cur_z = z; }
        if cur_tool == tool
            && m.op_kind == op_kind
            && matches!(m.kind.as_str(), "linear" | "arc_cw" | "arc_ccw")
            && cur_z < -0.05
            && y_filter(cur_y)
        {
            max_abs_x = max_abs_x.max(cur_x.abs());
            max_x = max_x.max(cur_x);
            count += 1;
        }
    }
    (max_abs_x, max_x, count)
}

fn setup_gcode(res: &clearnc::CompileResult, setup_key: &str) -> String {
    match res.gcode.as_ref().expect("compiled gcode") {
        CompiledGcode::Setups(map) => map
            .get(setup_key)
            .unwrap_or_else(|| panic!("missing {setup_key} G-code"))
            .clone(),
        CompiledGcode::Single(s) => s.clone(),
    }
}

// =============================================================================
// 1. Bug #1 — Strip leading UTF-8 BOM (\u{FEFF}) before lexing
// =============================================================================

#[test]
fn issue40_bug1_utf8_bom_parses_formats_validates_and_compiles_identically() {
    let base_src = r#"clearnc v1

program "BOM_Test_Part" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6"
  author:   engineer
}

stock {
  form: block
  size: (100mm, 80mm, 20mm)
}

tools {
  tool em10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 35mm, material: carbide }
}

safety {
  retract_z:     35mm
  clearance_z:   2.0mm
  cut_direction: climb
}

contour outer {
  rect center: (0mm, 0mm), size: (90mm, 70mm), corner_rad: 6mm
}

setup "Op 1" (axis: +Z) {
  workholding {
    type:            vise
    jaw_top_z:       -14mm
    parallels_top_z: -20mm
  }
  datum {
    work_offset: "G54"
    x_zero:      stock_center
    y_zero:      stock_center
    z_zero:      stock_top
  }
  step "Profile outer" {
    profile_outside { tool: em10, contour: outer, z_top: 0mm, z_bottom: -10mm, step_down: 5mm, speed: 6000 rpm, feed: 900 mm/min, coolant: flood }
  }
}
"#;
    let bom_src = format!("\u{FEFF}{base_src}");
    let double_bom_src = format!("\u{FEFF}\u{FEFF}{base_src}");

    // Parse & format cleanly
    let ast_plain = parse(base_src).expect("plain source must parse");
    let ast_bom = parse(&bom_src).expect("UTF-8 BOM-prefixed source must parse cleanly");
    let ast_double_bom = parse(&double_bom_src).expect("double BOM source must parse cleanly");
    assert_eq!(format_program(&ast_plain), format_program(&ast_bom));
    assert_eq!(format_program(&ast_plain), format_program(&ast_double_bom));

    // Validate cleanly with 0 errors
    let (val_bom, _) = validate_source(&bom_src);
    let errs: Vec<_> = val_bom
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Error)
        .collect();
    assert!(errs.is_empty(), "BOM source must validate with 0 errors: {errs:#?}");

    // Compile identically to non-BOM source
    let res_plain = compile_program_full(base_src, Some("fanuc_mill"), None, Some(1001), Some(false), Some("standard"));
    let res_bom = compile_program_full(&bom_src, Some("fanuc_mill"), None, Some(1001), Some(false), Some("standard"));
    assert!(res_plain.ok && res_bom.ok);
    assert_eq!(
        setup_gcode(&res_plain, "setup_1"),
        setup_gcode(&res_bom, "setup_1"),
        "BOM-prefixed file must compile byte-for-byte identically to non-BOM file"
    );

    // Line/col tracking starts cleanly at Line 1, Col 1 after BOM
    let bad_bom = "\u{FEFF}@invalid";
    let err = parse(bad_bom).expect_err("invalid token after BOM should error");
    assert_eq!(err.span.line, 1, "line must start at 1 after BOM");
    assert_eq!(err.span.column, 1, "column must start at 1 after BOM");
}

// =============================================================================
// 2. Bug #2 — Multi-stage edge_break never overruns unmilled wall/slot stock
// =============================================================================

#[test]
fn issue40_bug2_multistage_edge_break_stays_within_milled_span_and_certifies() {
    // Reproduces the exact shop-floor scenario from Issue #40 (plate_with_fixues.cnc):
    // - Clamps z_top = 23mm at X = ±282mm (Stage 1A) and X = ±180mm (Stage 1B)
    // - rough_12 (Ø40mm holder, reach 34mm, z_bottom -23.5mm) stops early around |X| <= 228mm
    // - slot_8 (Ø36mm holder, reach 24mm, z_bottom -20.25mm) stops early on slot_thru
    // - csk_10 (Ø10mm, reach 32mm, z_bottom -1.5mm) holder clears clamps completely!
    // Stage 1A edge_break MUST NOT exceed Stage 1A rough_12 / slot_8 milled X spans!
    let src = r#"clearnc v1

program "Issue40_EdgeBreak_Overrun_Guard" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
  author:   engineer
}

params {
  part_x      = 625mm
  part_y      = 120mm
  part_h      = 20mm
  top_alw     = 2.5mm
  bottom_alw  = 2.5mm
  stock_x_alw = 12.5mm
  stock_y_alw = 12.5mm
  wall_alw    = 0.25mm
}

coords {
  origin: (part_x / 2, part_y / 2)
}

stock {
  form: block
  size: (part_x + 2 * stock_x_alw, part_y + 2 * stock_y_alw, part_h + top_alw + bottom_alw)
}

tools {
  referenced: false
  tool face_63  { pocket: 1, type: face_mill,     dia: 63mm,  flutes: 5, reach: 45mm, holder_dia: 63mm, max_step_over: 60%, material: indexable_carbide }
  tool rough_12 { pocket: 2, type: flat_end_mill, dia: 12mm,  flutes: 4, flute_len: 26mm, reach: 34mm, shank_dia: 12mm, holder_dia: 40mm, center_cutting: true, comp_mode: wear, material: coated_carbide }
  tool slot_8   { pocket: 3, type: flat_end_mill, dia: 8mm,   flutes: 3, flute_len: 22mm, reach: 24mm, shank_dia: 8mm,  holder_dia: 36mm, center_cutting: true, comp_mode: wear, material: coated_carbide }
  tool csk_10   { pocket: 4, type: chamfer_mill,  dia: 10mm,  angle: 90deg, tip_rad: 0.0mm, reach: 32mm, shank_dia: 10mm, holder_dia: 36mm, material: coated_carbide }
}

safety {
  retract_z:     35mm
  clearance_z:   2.0mm
  cut_direction: climb
}

contour outer_profile (coords: centered) {
  rect center: (0mm, 0mm), size: (part_x, part_y), corner_rad: 10mm
}

contour slot_thru (mirror: [y]) {
  rect center: (437.50mm, 20.00mm), size: (274.10mm, 9.10mm), corner_rad: 4.55mm
}

setup "Op 1 - 2-Stage Strap Clamps" (axis: +Z) {
  workholding {
    type:            strap_clamps
    clamp_clearance: 3.0mm
    blend_overlap:   4.0mm
    stages: [
      stage(
        name: "1A Edge Clamps Inset",
        keep_out: [
          clamp(name: "op1_edge_a", edge: "+y", at: 282mm, width: 50mm, bite: 18mm, overhang: 37mm, z_top: 23mm, mirror: [x, y])
        ]
      ),
      stage(
        name: "1B Edge Clamps Inset",
        keep_out: [
          clamp(name: "op1_edge_b", edge: "+y", at: 180mm, width: 50mm, bite: 18mm, overhang: 37mm, z_top: 23mm, mirror: [x, y])
        ]
      )
    ]
  }

  datum {
    work_offset: "G54"
    x_zero:      stock_center
    y_zero:      stock_center
    z_zero:      finished_top_face
  }

  defaults { coolant: flood }

  step "Face Datum A (+2.5mm to Z0)" {
    defaults { tool: face_63, step_over: 55%, speed: 580 rpm }
    face_mill { from_z: top_alw, to_z: 0.40mm, step_down: 1.2mm,  feed: 430 mm/min }
    face_mill { from_z: 0.40mm,  to_z: 0mm,    step_down: 0.40mm, feed: 360 mm/min }
  }

  step "Outer perimeter" {
    defaults { tool: rough_12, contour: outer_profile, z_top: 0mm, z_bottom: -23.5mm, step_down: 12.0mm, comp_mode: wear, lead_in: arc(rad: 4mm), speed: 2300 rpm }
    profile_outside { leave_wall: wall_alw, step_over: 12%, feed: 600 mm/min }
    profile_outside { feed: 480 mm/min }
  }

  step "Mill 2x 9.10mm thru-slots" {
    defaults { tool: slot_8, z_bottom: -(part_h + 0.25mm), speed: 3450 rpm }
    pocket         { boundary: slot_thru, z_top: 0mm, step_down: 2.3mm, step_over: 35%, entry: helix(dia: 0.7mm, ramp: 2deg), leave_wall: 0.15mm, comp_mode: cam, feed: 540 mm/min }
    profile_inside { contour:  slot_thru, z_top: 0mm, step_down: 7.0mm, comp_mode: wear, lead_in: arc(rad: 0.45mm), feed: 430 mm/min }
  }

  step "Datum A chamfers" {
    defaults { tool: csk_10, tip_offset: 0.5mm, speed: 3400 rpm, feed: 550 mm/min }
    edge_break { contour: outer_profile, side: outside, z_face: 0mm, size: 1.0mm }
    edge_break { contour: slot_thru,     side: inside,  z_face: 0mm, size: 0.3mm }
  }
}
"#;

    let res = compile_program_full(
        src,
        Some("mitsubishi_m80"),
        None,
        Some(5040),
        Some(false),
        Some("standard"),
    );
    let errs: Vec<_> = res
        .validation
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Error)
        .map(|d| format!("{} [{}]: {}", d.code, d.rule, d.message))
        .collect();
    assert!(errs.is_empty(), "Expected 0 errors, got:\n{}", errs.join("\n"));
    assert!(res.ok, "CompileResult.ok must be true");

    let sim = res.simulation.as_ref().expect("simulation must exist");
    assert!(
        sim.collisions.is_empty(),
        "Expected 0 collisions, got: {:#?}",
        sim.collisions
    );

    let plan = res.motion_plan.as_ref().expect("motion plan must exist");
    let op1 = &plan.setups[0];
    let swap_idx = op1
        .moves
        .iter()
        .position(|m| m.op_kind == "clamp_swap")
        .expect("Op 1 must contain a Stage 1A -> 1B clamp_swap");

    let stage1a_moves = &op1.moves[..swap_idx];
    let stage1b_moves = &op1.moves[(swap_idx + 1)..];

    // Compare Stage 1A interior ±Y wall (|X| < 257mm clamp inner edge, |Y| > 55mm) milled extent
    // of rough_12 vs csk_10 edge_break! (Previously csk_10 overran ~9mm past rough_12 into uncut stock.)
    let mut rough_1a_y_wall_max_x = 0.0f64;
    let mut cur_x = 0.0f64;
    let mut cur_y = 0.0f64;
    let mut cur_z = 50.0f64;
    let mut cur_tool = String::new();
    for m in stage1a_moves {
        if let Some(ref t) = m.tool_name { cur_tool = t.clone(); }
        if let Some(x) = m.x { cur_x = x; }
        if let Some(y) = m.y { cur_y = y; }
        if let Some(z) = m.z { cur_z = z; }
        if cur_tool == "rough_12"
            && m.op_kind == "profile_outside"
            && matches!(m.kind.as_str(), "linear" | "arc_cw" | "arc_ccw")
            && cur_z < -0.05
            && cur_y.abs() > 55.0
            && cur_x.abs() < 257.0
        {
            rough_1a_y_wall_max_x = rough_1a_y_wall_max_x.max(cur_x.abs());
        }
    }
    let (max_abs_x_eb_outer_1a, _, cnt_eb_outer_1a) =
        modal_cutting_x_extents(stage1a_moves, "csk_10", "edge_break", |y| y.abs() > 55.0);

    eprintln!(
        "[Issue40 Bug2] Stage 1A interior ±Y wall: rough_12 max|X|={rough_1a_y_wall_max_x:.2}mm, csk_10 outer max|X|={max_abs_x_eb_outer_1a:.2}mm ({cnt_eb_outer_1a} moves)"
    );
    assert!(
        rough_1a_y_wall_max_x > 100.0 && max_abs_x_eb_outer_1a > 100.0,
        "Both rough_12 ({rough_1a_y_wall_max_x:.2}) and csk_10 ({max_abs_x_eb_outer_1a:.2}) must cut ±Y walls in Stage 1A"
    );
    assert!(
        max_abs_x_eb_outer_1a <= rough_1a_y_wall_max_x + 0.15,
        "BUG #2 REGRESSION: Stage 1A edge_break outer_profile reached |X|={max_abs_x_eb_outer_1a:.2}mm, exceeding Stage 1A rough_12 milled extent |X|={rough_1a_y_wall_max_x:.2}mm!"
    );

    // Verify Stage 1A slot edge_break (slot_thru lies at X ∈ [-15, 265], |Y| ∈ [34, 46]; exclude ±X outer_profile end wall at |X| ≈ 313)
    // NEVER exceeds Stage 1A slot_8 milled X span!
    let (_, max_x_slot_1a, cnt_slot_1a) =
        modal_cutting_x_extents(stage1a_moves, "slot_8", "profile_inside", |_| true);
    let mut cur_x = 0.0f64;
    let mut cur_y = 0.0f64;
    let mut cur_z = 50.0f64;
    let mut cur_tool = String::new();
    let mut max_x_eb_slot_1a = f64::NEG_INFINITY;
    let mut cnt_eb_slot_1a = 0usize;
    for m in stage1a_moves {
        if let Some(ref t) = m.tool_name { cur_tool = t.clone(); }
        if let Some(x) = m.x { cur_x = x; }
        if let Some(y) = m.y { cur_y = y; }
        if let Some(z) = m.z { cur_z = z; }
        if cur_tool == "csk_10"
            && m.op_kind == "edge_break"
            && matches!(m.kind.as_str(), "linear" | "arc_cw" | "arc_ccw")
            && cur_z < -0.05
            && (34.0..=46.0).contains(&cur_y.abs())
            && cur_x.abs() < 280.0
        {
            max_x_eb_slot_1a = max_x_eb_slot_1a.max(cur_x);
            cnt_eb_slot_1a += 1;
        }
    }
    eprintln!(
        "[Issue40 Bug2] Stage 1A slot_8 maxX={max_x_slot_1a:.2}mm ({cnt_slot_1a} moves), csk_10 slot maxX={max_x_eb_slot_1a:.2}mm ({cnt_eb_slot_1a} moves)"
    );
    if cnt_eb_slot_1a > 0 {
        assert!(
            max_x_eb_slot_1a <= max_x_slot_1a + 0.25,
            "BUG #2 REGRESSION: Stage 1A slot edge_break reached X={max_x_eb_slot_1a:.2}mm, exceeding Stage 1A slot_8 milled X={max_x_slot_1a:.2}mm!"
        );
    }

    // Verify Stage 1B edge_break finishes the remaining outer perimeter all the way around X = ±313mm
    // AND covers the full slot_thru (X ∈ [-15, 265] reaching X >= 260mm)!
    let (max_abs_x_eb_outer_1b, _, _) =
        modal_cutting_x_extents(stage1b_moves, "csk_10", "edge_break", |y| y.abs() > 55.0);
    assert!(
        max_abs_x_eb_outer_1b >= 300.0,
        "Stage 1B edge_break must complete remaining ±Y outer walls past clamp zone (|X| >= 300mm, got {max_abs_x_eb_outer_1b:.2})"
    );
    let mut cur_x = 0.0f64;
    let mut cur_y = 0.0f64;
    let mut cur_z = 50.0f64;
    let mut cur_tool = String::new();
    let mut max_x_eb_slot_1b = f64::NEG_INFINITY;
    for m in stage1b_moves {
        if let Some(ref t) = m.tool_name { cur_tool = t.clone(); }
        if let Some(x) = m.x { cur_x = x; }
        if let Some(y) = m.y { cur_y = y; }
        if let Some(z) = m.z { cur_z = z; }
        if cur_tool == "csk_10"
            && m.op_kind == "edge_break"
            && matches!(m.kind.as_str(), "linear" | "arc_cw" | "arc_ccw")
            && cur_z < -0.05
            && (34.0..=46.0).contains(&cur_y.abs())
            && cur_x.abs() < 280.0
        {
            max_x_eb_slot_1b = max_x_eb_slot_1b.max(cur_x);
        }
    }
    assert!(
        max_x_eb_slot_1b >= 260.0,
        "Stage 1B edge_break must complete full slot_thru to X >= 260mm (got {max_x_eb_slot_1b:.2})"
    );

    // Formal Safety Gate certification must PASS
    let cert = certify_program(
        &CertifyRequest {
            source: src.to_string(),
            controller: Some("mitsubishi_m80".into()),
            tooling_map: None,
            tool_offsets: None,
            program_number: Some(5040),
            optimize_tool_changes: Some(false),
            resolution: Some("standard".into()),
            mill3_post: None,
            lathe_post: None,
            has_probe: Some(false),
            pickup_mode: Some("manual".into()),
            gcode_override: None,
        },
        &CertifyExecOptions::default(),
    );
    assert!(
        cert.ok,
        "Multi-stage edge_break program must be Safety Gate Certified, failures: {:#?}",
        cert.failures
    );
}

#[test]
fn issue40_bug2_mocha01_example_edge_break_no_overrun_and_certified() {
    let src = std::fs::read_to_string("examples/mocha01_bedplate_multistage_mill3.cnc")
        .expect("read mocha01_bedplate_multistage_mill3.cnc");
    let res = compile_program_full(
        &src,
        Some("mitsubishi_m80"),
        None,
        Some(5010),
        Some(true),
        Some("standard"),
    );
    assert!(res.ok, "MOCHA-01 must compile cleanly");
    let sim = res.simulation.as_ref().expect("simulation");
    assert!(sim.collisions.is_empty(), "MOCHA-01 must have 0 collisions");

    let plan = res.motion_plan.as_ref().expect("plan");
    let op1 = &plan.setups[0];
    let swap_idx = op1
        .moves
        .iter()
        .position(|m| m.op_kind == "clamp_swap")
        .expect("MOCHA-01 Op 1 clamp_swap");
    let stage1a = &op1.moves[..swap_idx];

    let (max_x_rough, _, _) =
        modal_cutting_x_extents(stage1a, "rough_12", "profile_outside", |y| y.abs() > 55.0);
    let (max_x_eb_outer, _, _) =
        modal_cutting_x_extents(stage1a, "csk_10", "edge_break", |y| y.abs() > 55.0);
    eprintln!(
        "[MOCHA-01] Stage 1A (±Y walls) rough_12 max|X|={max_x_rough:.2}mm, csk_10 outer max|X|={max_x_eb_outer:.2}mm"
    );
    assert!(
        max_x_rough > 100.0 && max_x_eb_outer > 100.0,
        "MOCHA-01 Stage 1A must cut both rough_12 ({max_x_rough:.2}) and csk_10 ({max_x_eb_outer:.2})"
    );
    assert!(
        max_x_eb_outer <= max_x_rough + 0.15,
        "MOCHA-01 Stage 1A edge_break |X|={max_x_eb_outer:.2}mm exceeded Stage 1A rough_12 |X|={max_x_rough:.2}mm"
    );
}

// =============================================================================
// 3. Bug #4 — Remove hardcoded 20-pass cap on profile_outside { sides: ... }
// =============================================================================

#[test]
fn issue40_bug4_profile_outside_sides_emits_over_20_hem_radial_passes() {
    // 18mm stock allowance per X side with ae = 0.75mm -> requires 24 radial passes per side (> 20!)
    let src = r#"clearnc v1

program "Issue40_Sides_PassCap" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304"
  author:   engineer
}

stock {
  form: block
  size: (136mm, 80mm, 20mm)
}

tools {
  tool em10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 4, flute_len: 24mm, reach: 32mm, material: carbide }
}

safety {
  retract_z:     35mm
  clearance_z:   2.0mm
  cut_direction: climb
}

contour outer_rect {
  rect center: (0mm, 0mm), size: (100mm, 80mm)
}

setup "Op 1" (axis: +Z) {
  workholding {
    type:            vise
    jaw_top_z:       -14mm
    parallels_top_z: -20mm
  }
  datum {
    work_offset: "G54"
    x_zero:      stock_center
    y_zero:      stock_center
    z_zero:      stock_top
  }
  step "HEM x_ends 18mm stock at 0.75mm ae" {
    profile_outside {
      tool:      em10
      contour:   outer_rect
      sides:     x_ends
      z_top:     0mm
      z_bottom:  -10mm
      step_down: 10mm
      step_over: 0.75mm
      speed:     5000 rpm
      feed:      800 mm/min
      coolant:   flood
    }
  }
}
"#;

    let res = compile_program_full(src, Some("fanuc_mill"), None, Some(4004), Some(false), Some("standard"));
    assert!(res.ok, "Compile must succeed");
    let plan = res.motion_plan.as_ref().expect("motion plan");

    // Collect distinct left-wall cutting X coordinates (X < -50mm at Z = -10mm)
    let mut left_xs: Vec<i64> = plan.setups[0]
        .moves
        .iter()
        .filter(|m| {
            m.kind == "linear"
                && m.z.is_some_and(|z| (z + 10.0).abs() < 0.05)
                && m.x.is_some_and(|x| x < -50.0)
        })
        .filter_map(|m| m.x.map(|x| (x * 100.0).round() as i64))
        .collect();
    left_xs.sort_unstable();
    left_xs.dedup();

    assert!(
        left_xs.len() >= 24,
        "Expected >= 24 radial passes on left wall (18mm / 0.75mm ae, NOT capped at 20!), got {} passes: {:?}",
        left_xs.len(),
        left_xs
    );
    // Outermost pass must start near raw stock X = -(68 + 5 - 0.75) = -72.25mm, innermost at finish X = -55.0mm
    let outermost_x = (left_xs[0] as f64) / 100.0;
    let innermost_x = (*left_xs.last().unwrap() as f64) / 100.0;
    assert!(
        outermost_x <= -72.0,
        "Outermost radial pass must start at raw stock edge (<= -72.0mm), got {outermost_x:.2}mm"
    );
    assert!(
        (innermost_x + 55.0).abs() < 0.05,
        "Innermost finish pass must land at X = -55.0mm, got {innermost_x:.2}mm"
    );
}

// =============================================================================
// 4. Bug #5 — Accurate split-stage G-code step comments
// =============================================================================

#[test]
fn issue40_bug5_split_stage_step_comments_reflect_actual_stage_subset() {
    let src = r#"clearnc v1

program "Issue40_Split_Comments" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6"
  author:   engineer
}

stock {
  form: block
  size: (300mm, 120mm, 20mm)
}

tools {
  tool em12    { pocket: 1, type: flat_end_mill, dia: 12mm, flutes: 3, flute_len: 26mm, reach: 34mm, holder_dia: 40mm, material: carbide }
  tool drill65 { pocket: 2, type: twist_drill,   dia: 6.5mm, max_depth: 35mm, reach: 42mm, holder_dia: 36mm, depth_ref: full_dia, material: hss_co }
}

safety {
  retract_z:     35mm
  clearance_z:   2.0mm
  cut_direction: climb
}

contour outer_profile {
  rect center: (0mm, 0mm), size: (280mm, 100mm), corner_rad: 8mm
}

// 4 holes in center (clear in Stage 1A) + 2 holes under Stage 1A clamps (deferred to Stage 1B)
points group_a {
  (-40mm, 0mm),
  (-20mm, 0mm),
  ( 20mm, 0mm),
  ( 40mm, 0mm)
}

points group_d {
  (-120mm, 0mm),
  ( 120mm, 0mm)
}

setup "Op 1 - 2-Stage" (axis: +Z) {
  workholding {
    type:            strap_clamps
    clamp_clearance: 3.0mm
    blend_overlap:   4.0mm
    stages: [
      stage(
        name: "1A Ends",
        keep_out: [
          clamp(name: "end_a", edge: "+x", at: 0mm, width: 40mm, bite: 35mm, overhang: 25mm, z_top: 20mm, mirror: [x])
        ]
      ),
      stage(
        name: "1B Center",
        keep_out: [
          clamp(name: "mid_b", edge: "+y", at: 0mm, width: 45mm, bite: 18mm, overhang: 25mm, z_top: 20mm, mirror: [y])
        ]
      )
    ]
  }
  datum {
    work_offset: "G54"
    x_zero:      stock_center
    y_zero:      stock_center
    z_zero:      stock_top
  }
  step "Profile outer perimeter" {
    profile_outside { tool: em12, contour: outer_profile, z_top: 0mm, z_bottom: -15mm, step_down: 5mm, speed: 6000 rpm, feed: 900 mm/min, coolant: flood }
  }
  step "Drill 4x Group A + pilot 2x Group D" {
    defaults { tool: drill65, z_top: 0mm, depth_ref: full_dia, peck: 4mm, speed: 3000 rpm, feed: 250 mm/min, coolant: flood }
    drill { at: group_a, depth: 12mm }
    drill { at: group_d, depth: 8mm }
  }
  step "Single-stage center holes only" {
    drill { tool: drill65, at: [(0mm, 0mm)], z_top: 0mm, depth: 10mm, depth_ref: full_dia, peck: 4mm, speed: 3000 rpm, feed: 250 mm/min, coolant: flood }
  }
}
"#;

    let res = compile_program_full(src, Some("fanuc_mill"), None, Some(4005), Some(false), Some("standard"));
    let errs: Vec<_> = res
        .validation
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Error)
        .collect();
    assert!(errs.is_empty(), "Expected 0 errors, got: {errs:#?}");
    assert!(res.ok);

    let nc = setup_gcode(&res, "setup_1");
    let swap_pos = nc.find("M00 (CLAMP SWAP").expect("must have Stage 1A -> 1B clamp swap");
    let nc_1a = &nc[..swap_pos];
    let nc_1b = &nc[swap_pos..];

    // Split hole step must show exact 4/6 HOLES in Stage 1A and 2/6 HOLES in Stage 1B
    assert!(
        nc_1a.contains("1A ENDS - 4/6 HOLES"),
        "Stage 1A split drill comment must show '1A ENDS - 4/6 HOLES', got:\n{nc_1a}"
    );
    assert!(
        nc_1b.contains("1B CENTER - 2/6 HOLES"),
        "Stage 1B split drill comment must show '1B CENTER - 2/6 HOLES', got:\n{nc_1b}"
    );

    // Split milling step must show PARTIAL in Stage 1A and REMAINDER in Stage 1B
    assert!(
        nc_1a.contains("1A ENDS - PARTIAL"),
        "Stage 1A split profile comment must show '1A ENDS - PARTIAL', got:\n{nc_1a}"
    );
    assert!(
        nc_1b.contains("1B CENTER - REMAINDER"),
        "Stage 1B split profile comment must show '1B CENTER - REMAINDER', got:\n{nc_1b}"
    );

    // Unsplit step in multi-stage setup must NOT have PARTIAL/REMAINDER/hole-fraction suffix
    assert!(
        nc_1a.contains("1A ENDS  SINGLE-STAGE CENTER HOLES ONLY"),
        "Unsplit step in Stage 1A must keep clean stage title without split suffix, got:\n{nc_1a}"
    );

    // Single-stage program without workholding.stages must keep step comments 100% unchanged
    let single_src = r#"clearnc v1
program "Single_Stage_Unchanged" { flavor: mill_3axis, units: metric, material: "6061-T6", author: engineer }
stock { form: block, size: (100mm, 80mm, 20mm) }
tools { tool drill6 { pocket: 1, type: twist_drill, dia: 6mm, max_depth: 30mm, reach: 35mm, material: hss_co } }
safety { retract_z: 35mm, clearance_z: 2mm, cut_direction: climb }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -14mm, parallels_top_z: -20mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  step "Drill 2x holes" {
    drill { tool: drill6, at: [(-20mm, 0mm), (20mm, 0mm)], z_top: 0mm, depth: 10mm, speed: 3000 rpm, feed: 250 mm/min, coolant: flood }
  }
}
"#;
    let sres = compile_program_full(single_src, Some("fanuc_mill"), None, Some(4006), Some(false), Some("standard"));
    assert!(sres.ok);
    let snc = setup_gcode(&sres, "setup_1");
    assert!(snc.contains("(STEP 1: DRILL 2X HOLES)"), "Single-stage step comment must be unchanged:\n{snc}");
    assert!(!snc.contains("PARTIAL") && !snc.contains("REMAINDER") && !snc.contains("2/2 HOLES"));
}

// =============================================================================
// 5. Limitation #2 — corner_rad support on profile_outside { sides: ... }
// =============================================================================

#[test]
fn issue40_limitation2_profile_outside_sides_with_corner_rad_emits_arcs_and_certifies() {
    for (sides_expr, expected_min_arcs) in [
        ("x_ends", 4usize),
        ("y_ends", 4usize),
        ("front", 2usize),
        ("rear", 2usize),
        ("[left, rear]", 3usize), // Shared NW corner arc emitted ONCE (SW + NW + NE = 3 arcs, NOT 4!)
    ] {
        let src = format!(
            r#"clearnc v1

program "Issue40_Sides_CornerRad" {{
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6"
  author:   engineer
}}

stock {{
  form: block
  size: (120mm, 100mm, 20mm)
}}

tools {{
  tool em10 {{ pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 35mm, material: carbide }}
}}

safety {{
  retract_z:     35mm
  clearance_z:   2.0mm
  cut_direction: climb
}}

contour outer_rect {{
  rect center: (0mm, 0mm), size: (100mm, 80mm), corner_rad: 10mm
}}

setup "Op 1" (axis: +Z) {{
  workholding {{
    type:            vise
    jaw_top_z:       -14mm
    parallels_top_z: -20mm
  }}
  datum {{
    work_offset: "G54"
    x_zero:      stock_center
    y_zero:      stock_center
    z_zero:      stock_top
  }}
  step "Profile selected sides with R10 corners" {{
    profile_outside {{
      tool:      em10
      contour:   outer_rect
      sides:     {sides_expr}
      z_top:     0mm
      z_bottom:  -10mm
      step_down: 5mm
      step_over: 25%
      speed:     6000 rpm
      feed:      900 mm/min
      coolant:   flood
    }}
  }}
}}
"#
        );

        let res = compile_program_full(&src, Some("fanuc_mill"), None, Some(4007), Some(false), Some("standard"));
        let errs: Vec<_> = res
            .validation
            .diagnostics
            .iter()
            .filter(|d| d.severity == Severity::Error)
            .map(|d| format!("{} [{}]: {}", d.code, d.rule, d.message))
            .collect();
        assert!(
            errs.is_empty(),
            "sides={sides_expr}: expected 0 errors, got:\n{}",
            errs.join("\n")
        );
        assert!(res.ok, "sides={sides_expr}: compile must succeed");

        let sim = res.simulation.as_ref().expect("simulation");
        assert!(
            sim.collisions.is_empty(),
            "sides={sides_expr}: expected 0 collisions, got: {:#?}",
            sim.collisions
        );

        let nc = setup_gcode(&res, "setup_1");
        assert!(
            nc.contains("G02") || nc.contains("G03"),
            "sides={sides_expr}: emitted G-code must contain G02/G03 corner fillet arcs!\n{nc}"
        );

        // Verify finish-depth (Z = -10mm) corner arcs have exact radius R = corner_rad + tool_r = 15.0mm
        let plan = res.motion_plan.as_ref().expect("motion plan");
        let finish_arcs: Vec<_> = plan.setups[0]
            .moves
            .iter()
            .filter(|m| {
                matches!(m.kind.as_str(), "arc_cw" | "arc_ccw")
                    && m.z.is_some_and(|z| (z + 10.0).abs() < 0.05)
                    && m.i.is_some()
                    && m.j.is_some()
            })
            .filter(|m| {
                let r = m.i.unwrap().hypot(m.j.unwrap());
                (r - 15.0).abs() < 0.05
            })
            .collect();
        assert_eq!(
            finish_arcs.len(),
            expected_min_arcs,
            "sides={sides_expr}: expected exactly {expected_min_arcs} finish R15 corner arcs at Z=-10mm (zero double-cut corners), got {}",
            finish_arcs.len()
        );

        // Formal Safety Gate certification on x_ends & [left, rear]
        if matches!(sides_expr, "x_ends" | "[left, rear]") {
            let cert = certify_program(
                &CertifyRequest {
                    source: src.clone(),
                    controller: Some("fanuc_mill".into()),
                    tooling_map: None,
                    tool_offsets: None,
                    program_number: Some(4007),
                    optimize_tool_changes: Some(false),
                    resolution: Some("standard".into()),
                    mill3_post: None,
                    lathe_post: None,
                    has_probe: Some(false),
                    pickup_mode: Some("manual".into()),
                    gcode_override: None,
                },
                &CertifyExecOptions::default(),
            );
            assert!(
                cert.ok,
                "sides={sides_expr}: must be Safety Gate Certified, failures: {:#?}",
                cert.failures
            );
        }
    }
}
