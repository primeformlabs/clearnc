use std::fs;
use std::path::Path;

use clearnc::{
    certify_program, compile_program_full, validate_source, CertifyExecOptions, CertifyRequest,
    Severity,
};

#[test]
fn mocha01_bedplate_4stage_compiles_simulates_verifies_and_certifies_with_zero_collisions() {
    let src = std::fs::read_to_string("examples/mocha01_bedplate_multistage_mill3.cnc")
        .expect("read mocha01_bedplate_multistage_mill3.cnc");

    let res = compile_program_full(
        &src,
        Some("mitsubishi_m80"),
        None,
        Some(5010),
        Some(true),
        Some("high"),
    );

    let errors: Vec<_> = res
        .validation
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Error)
        .map(|d| format!("{} [{}]: {}", d.code, d.rule, d.message))
        .collect();
    assert!(
        errors.is_empty(),
        "Expected 0 validation/simulation errors on MOCHA-01 Bedplate, got:\n{}",
        errors.join("\n")
    );
    assert!(res.ok, "CompileResult.ok must be true");

    let sim = res.simulation.as_ref().expect("simulation must exist");
    assert!(
        sim.collisions.is_empty(),
        "Expected ZERO tool/holder/fixture/stock collisions, got:\n{:#?}",
        sim.collisions
    );

    // Verify 2 setups, each having 6 clamps total (2 Stage A end clamps + 4 Stage B edge clamps)
    assert_eq!(sim.setups.len(), 2, "Expected 2 setups (Op 1 + Op 2)");
    for (i, s) in sim.setups.iter().enumerate() {
        let ms = s.mill.as_ref().expect("mill sim data must exist");
        assert_eq!(
            ms.clamps.len(),
            6,
            "Setup {} should track 2 Stage A end clamps + 4 Stage B edge clamps",
            i + 1
        );
        let stage_a_released = ms
            .clamps
            .iter()
            .filter(|c| c.installed_at_segment.is_none() && c.released_at_segment.is_some())
            .count();
        let stage_b_installed = ms
            .clamps
            .iter()
            .filter(|c| c.installed_at_segment.is_some() && c.released_at_segment.is_none())
            .count();
        assert_eq!(stage_a_released, 2, "Setup {} must release 2 Stage A end clamps at M00", i + 1);
        assert_eq!(stage_b_installed, 4, "Setup {} must install 4 Stage B edge clamps at M00", i + 1);
    }

    // Verify ZERO floating-clamp warnings (CNC-M21) on MOCHA-01's physical table strap clamps
    assert!(
        !res.validation.diagnostics.iter().any(|d| d.code == "CNC-M21"),
        "MOCHA-01 physical table strap clamps must not trigger CNC-M21 floating_strap_clamp"
    );

    // Verify G-code prints full multi-line swap checklist and defers dowel holes D1/D2 after Stage 1B clamp swap!
    let nc1 = match res.gcode.as_ref().expect("compiled gcode") {
        clearnc::CompiledGcode::Setups(map) => map.get("setup_1").expect("setup_1 G-code"),
        clearnc::CompiledGcode::Single(s) => s,
    };
    assert!(
        nc1.contains("INSTALL") && nc1.contains("THEN REMOVE") && nc1.contains("OP1_EDGE_PX_PY"),
        "Expected full multi-line clamp swap checklist in setup_1 G-code"
    );
    let swap_pos = nc1.find("M00 (CLAMP SWAP").expect("missing Stage 1A->1B M00 clamp swap");
    let d1_pos = nc1.find("X-287.5 Y0.").expect("missing dowel hole D1");
    let d2_pos = nc1.find("X295.5 Y0.").expect("missing dowel hole D2");
    assert!(
        d1_pos > swap_pos && d2_pos > swap_pos,
        "Dowel holes D1/D2 must run AFTER Stage 1B clamp swap & end facing (never through unfaced raw steel)"
    );

    // Verify G-code verification passed with 0 errors
    let gcv = res
        .gcode_verification
        .as_ref()
        .expect("gcode_verification must exist");
    assert!(
        gcv.ok,
        "G-code verification failed:\n{:#?}",
        gcv.issues
    );

    // Formal certification gate (stage-aware keep-out verification!)
    let cert = certify_program(
        &CertifyRequest {
            source: src,
            controller: Some("mitsubishi_m80".into()),
            tooling_map: None,
            tool_offsets: None,
            program_number: Some(5010),
            optimize_tool_changes: Some(true),
            resolution: Some("high".into()),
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
        "Formal certification failed:\n{:#?}",
        cert.failures
    );

    println!(
        "MOCHA-01 Bedplate VERIFIED: 2 setups x 2 stages (4 workholdings), {} blocks formally certified, 0 collisions, cycle={:.1}s",
        cert.blocks_checked,
        res.estimated_cycle_seconds.unwrap_or(0.0)
    );
}

#[test]
fn rejects_overlapping_consecutive_stages_cnc_m18() {
    let src = r#"
clearnc v1
program "Overlap_Test" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
  author: engineer
}
stock { form: block, size: (200mm, 120mm, 20mm) }
tools {
  tool face_50 { pocket: 1, type: face_mill, dia: 50mm, flutes: 5, reach: 40mm }
}
setup "Op 1" (axis: +Z) {
  workholding {
    type: strap_clamps
    stages: [
      stage(name: "S1", keep_out: [clamp(name: "c1", center: (70mm, 0mm), size: (40mm, 40mm), z_top: 15mm, mirror: [x])]),
      stage(name: "S2", keep_out: [clamp(name: "c2", center: (55mm, 0mm), size: (40mm, 40mm), z_top: 15mm, mirror: [x])])
    ]
  }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 35mm, clearance_z: 3mm, cut_direction: climb }
  step "Face" {
    face_mill { tool: face_50, from_z: 1mm, to_z: 0mm, step_down: 1mm, step_over: 60%, speed: 3000 rpm, feed: 1000 mm/min, coolant: flood }
  }
}
"#;
    let (report, _) = validate_source(src);
    let errs: Vec<_> = report
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Error)
        .collect();
    assert!(
        errs.iter().any(|d| d.code == "CNC-M18"),
        "Expected CNC-M18 overlapping_stage_clamps error, got: {:#?}",
        errs
    );
}

#[test]
fn rejects_incomplete_coverage_when_hole_blocked_in_all_stages_cnc_m17() {
    let src = r#"
clearnc v1
program "Blocked_Hole_Test" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
  author: engineer
}
stock { form: block, size: (200mm, 120mm, 20mm) }
tools {
  tool drill_8 { pocket: 1, type: twist_drill, dia: 8mm, max_depth: 35mm, reach: 40mm }
}
setup "Op 1" (axis: +Z) {
  workholding {
    type: strap_clamps
    allow_overlapping_stages: true
    stages: [
      stage(name: "S1", keep_out: [clamp(name: "c1", center: (0mm, 0mm), size: (40mm, 40mm), z_top: 15mm), clamp(name: "c1b", center: (80mm, 0mm), size: (20mm, 20mm), z_top: 15mm)]),
      stage(name: "S2", keep_out: [clamp(name: "c2", center: (0mm, 0mm), size: (30mm, 30mm), z_top: 15mm), clamp(name: "c2b", center: (-80mm, 0mm), size: (20mm, 20mm), z_top: 15mm)])
    ]
  }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 35mm, clearance_z: 3mm, cut_direction: climb }
  step "Drill center" {
    drill { tool: drill_8, at: [(0mm, 0mm)], z_top: 0mm, depth: 10mm, speed: 3000 rpm, feed: 300 mm/min, coolant: flood }
  }
}
"#;
    let (report, _) = validate_source(src);
    let errs: Vec<_> = report
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Error)
        .collect();
    assert!(
        errs.iter().any(|d| d.code == "CNC-M17"),
        "Expected CNC-M17 incomplete_stage_coverage error, got: {:#?}",
        errs
    );
}

#[test]
fn supports_three_stage_workholding_and_mid_profile_splitting() {
    let src = r#"
clearnc v1
program "Three_Stage_Plate" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
  author: engineer
}
stock { form: block, size: (420mm, 120mm, 22mm) }
tools {
  tool face_50  { pocket: 1, type: face_mill,     dia: 50mm, flutes: 5, reach: 40mm, holder_dia: 50mm }
  tool rough_12 { pocket: 2, type: flat_end_mill, dia: 12mm, flutes: 3, flute_len: 26mm, reach: 34mm, holder_dia: 36mm, center_cutting: true }
  tool drill_8  { pocket: 3, type: twist_drill,   dia: 8mm,  max_depth: 35mm, reach: 40mm, holder_dia: 32mm }
}
contour plate_outer {
  rect center: (0mm, 0mm), size: (400mm, 100mm), corner_rad: 8mm
}
setup "Op 1 - 3-Stage Strap Clamps" (axis: +Z) {
  workholding {
    type: strap_clamps
    clamp_clearance: 3.0mm
    blend_overlap: 4.0mm
    stages: [
      stage(name: "1A Ends",   keep_out: [clamp(name: "end", center: (195mm, 45mm), size: (30mm, 30mm), z_top: 15mm, mirror: [x, y])]),
      stage(name: "1B Mid",    keep_out: [clamp(name: "mid", center: (110mm, 45mm), size: (30mm, 30mm), z_top: 15mm, mirror: [x, y])]),
      stage(name: "1C Center", keep_out: [clamp(name: "ctr", center: (40mm, 0mm),   size: (30mm, 36mm), z_top: 15mm, mirror: [x])])
    ]
  }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 35mm, clearance_z: 3mm, cut_direction: climb }
  step "Face top" {
    face_mill { tool: face_50, from_z: 2mm, to_z: 0mm, step_down: 2mm, step_over: 60%, speed: 4000 rpm, feed: 1600 mm/min, coolant: flood }
  }
  step "Profile outer" {
    profile_outside { tool: rough_12, contour: plate_outer, z_top: 0mm, z_bottom: -10mm, step_down: 5mm, leave_wall: 0.25mm, speed: 7000 rpm, feed: 1400 mm/min, coolant: flood }
    profile_outside { tool: rough_12, contour: plate_outer, z_top: 0mm, z_bottom: -10mm, step_down: 10mm, speed: 7500 rpm, feed: 1200 mm/min, coolant: flood }
  }
  step "Drill across all 3 zones" {
    drill { tool: drill_8, at: [(-185mm, 40mm), (-110mm, 40mm), (0mm, 0mm), (110mm, -40mm), (185mm, -40mm)], z_top: 0mm, depth: 12mm, peck: 4mm, speed: 4000 rpm, feed: 400 mm/min, coolant: flood }
  }
}
"#;
    let res = compile_program_full(src, Some("mitsubishi_m80"), None, Some(5020), Some(true), Some("high"));
    let errs: Vec<_> = res
        .validation
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Error)
        .collect();
    assert!(
        res.ok,
        "3-stage plate failed:\nerrors={:#?}\ngcv={:#?}",
        errs,
        res.gcode_verification
    );
    let sim = res.simulation.as_ref().unwrap();
    assert!(sim.collisions.is_empty(), "3-stage collisions: {:#?}", sim.collisions);
    let ms = sim.setups[0].mill.as_ref().unwrap();
    // 4 (1A) + 4 (1B) + 2 (1C) = 10 clamps across 3 stages
    assert_eq!(ms.clamps.len(), 10);
}

#[test]
fn mocha01_simulation_exposes_curved_arcs_and_stage_clamp_handoff() {
    let src = fs::read_to_string(
        Path::new(env!("CARGO_MANIFEST_DIR")).join("examples/mocha01_bedplate_multistage_mill3.cnc"),
    )
    .expect("read mocha01 example");
    let res = compile_program_full(&src, Some("mitsubishi_m80"), None, Some(5021), Some(true), Some("standard"));
    assert!(res.ok, "MOCHA-01 compile failed: {:#?}", res.validation.diagnostics);

    let sim = res.simulation.as_ref().expect("simulation present");
    let op1 = &sim.setups[0];

    // 1. Curved arcs (R10 corners, rounded slots, 360° helical bores/countersinks) must carry arc_center + arc_sweep_rad
    let profile_arcs: Vec<_> = op1
        .segments
        .iter()
        .filter(|s| s.op_kind == "profile_outside" && s.arc_center.is_some() && s.arc_sweep_rad.is_some())
        .collect();
    assert!(
        !profile_arcs.is_empty(),
        "Expected rounded-corner profile_outside segments to carry arc_center + arc_sweep_rad"
    );
    let edge_break_arcs: Vec<_> = op1
        .segments
        .iter()
        .filter(|s| s.op_kind == "edge_break" && s.arc_center.is_some() && s.arc_sweep_rad.is_some())
        .collect();
    assert!(
        !edge_break_arcs.is_empty(),
        "Expected rounded-corner edge_break segments to carry arc_center + arc_sweep_rad"
    );
    let full_circle_arcs: Vec<_> = op1
        .segments
        .iter()
        .filter(|s| {
            s.arc_center.is_some()
                && s.arc_sweep_rad.map(|sw| sw.abs() > 6.0).unwrap_or(false)
        })
        .collect();
    assert!(
        !full_circle_arcs.is_empty(),
        "Expected full 360° circular/helical segments to carry ~2*PI arc_sweep_rad"
    );

    // 2. Multi-stage clamp handoff at M00 clamp_swap segment
    let swap_idx = op1
        .segments
        .iter()
        .find(|s| s.kind == "pause" && s.op_kind == "clamp_swap")
        .expect("Op 1 clamp_swap pause segment")
        .index;
    let clamps = &op1.mill.as_ref().unwrap().clamps;
    let stage_a: Vec<_> = clamps.iter().filter(|c| c.installed_at_segment.is_none()).collect();
    let stage_b: Vec<_> = clamps.iter().filter(|c| c.installed_at_segment.is_some()).collect();
    assert_eq!(stage_a.len(), 2, "Stage 1A should have 2 end clamps");
    assert_eq!(stage_b.len(), 4, "Stage 1B should have 4 edge clamps");
    for c in &stage_a {
        assert_eq!(c.released_at_segment, Some(swap_idx));
    }
    for c in &stage_b {
        assert_eq!(c.installed_at_segment, Some(swap_idx));
        assert_eq!(c.released_at_segment, None);
    }
}

#[test]
fn issue36_mocha01_edge_clamps_splits_slots_across_stages_zero_crashes() {
    let base_src = fs::read_to_string(
        Path::new(env!("CARGO_MANIFEST_DIR")).join("examples/mocha01_bedplate_multistage_mill3.cnc"),
    )
    .expect("read mocha01 example");

    // Exact Issue #36 clamp configuration:
    // Stage 1A / 2A: strap clamps at (±282, ±82), size (50, 55), z_top: 23mm
    // Stage 1B / 2B: strap clamps at (±180, ±82), size (50, 55), z_top: 23mm
    let src = base_src
        .replace(
            r#"clamp(name: "op1_end", center: (325mm, 0mm), size: (100mm, 44mm), z_top: 16mm, mirror: [x])"#,
            r#"clamp(name: "op1_edge_a", center: (282mm, 82mm), size: (50mm, 55mm), z_top: 23mm, mirror: [x, y])"#,
        )
        .replace(
            r#"clamp(name: "op1_edge", center: (215mm, 82mm), size: (40mm, 68mm), z_top: 16mm, mirror: [x, y])"#,
            r#"clamp(name: "op1_edge_b", center: (180mm, 82mm), size: (50mm, 55mm), z_top: 23mm, mirror: [x, y])"#,
        )
        .replace(
            r#"clamp(name: "op2_end", center: (325mm, 0mm), size: (100mm, 44mm), z_top: 16mm, mirror: [x])"#,
            r#"clamp(name: "op2_edge_a", center: (282mm, 82mm), size: (50mm, 55mm), z_top: 23mm, mirror: [x, y])"#,
        )
        .replace(
            r#"clamp(name: "op2_edge", center: (215mm, 82mm), size: (40mm, 68mm), z_top: 16mm, mirror: [x, y])"#,
            r#"clamp(name: "op2_edge_b", center: (180mm, 82mm), size: (50mm, 55mm), z_top: 23mm, mirror: [x, y])"#,
        );

    let res = compile_program_full(
        &src,
        Some("mitsubishi_m80"),
        None,
        Some(5036),
        Some(true),
        Some("high"),
    );

    let errors: Vec<_> = res
        .validation
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Error)
        .map(|d| format!("{} [{}]: {}", d.code, d.rule, d.message))
        .collect();
    assert!(
        errors.is_empty(),
        "Issue #36: expected 0 errors (0 CNC-M17, 0 CNC-SIM02, 0 CNC-GC06), got:\n{}",
        errors.join("\n")
    );
    assert!(res.ok, "Issue #36: CompileResult.ok must be true");

    let sim = res.simulation.as_ref().expect("simulation must exist");
    assert!(
        sim.collisions.is_empty(),
        "Issue #36: expected ZERO collisions (0 CNC-SIM02), got:\n{:#?}",
        sim.collisions
    );

    // Verify slot pocket roughing AND finish profile_inside actually split cleanly across Stage 1A + Stage 1B!
    let op1 = &sim.setups[0];
    let swap_idx = op1
        .segments
        .iter()
        .find(|s| s.kind == "pause" && s.op_kind == "clamp_swap")
        .expect("Op 1 clamp_swap pause segment")
        .index;
    let slot_pocket_before = op1
        .segments
        .iter()
        .any(|s| s.index < swap_idx && s.op_kind == "pocket" && s.tool_name.as_deref() == Some("slot_8"));
    let slot_pocket_after = op1
        .segments
        .iter()
        .any(|s| s.index > swap_idx && s.op_kind == "pocket" && s.tool_name.as_deref() == Some("slot_8"));
    assert!(
        slot_pocket_before && slot_pocket_after,
        "Expected slot_8 pocket ops to be auto-split across BOTH Stage 1A (before M00) and Stage 1B (after M00)"
    );

    // Verify G-code verification (including CNC-GC06 finished-part gouge verifier) passes 100%!
    let gcv = res
        .gcode_verification
        .as_ref()
        .expect("gcode_verification must exist");
    assert!(
        gcv.ok,
        "Issue #36 G-code verification failed:\n{:#?}",
        gcv.issues
    );
    assert!(
        !gcv.issues.iter().any(|i| i.code == "CNC-GC06"),
        "Issue #36 must have 0 CNC-GC06 gouges"
    );

    // Formal certification gate
    let cert = certify_program(
        &CertifyRequest {
            source: src,
            controller: Some("mitsubishi_m80".into()),
            tooling_map: None,
            tool_offsets: None,
            program_number: Some(5036),
            optimize_tool_changes: Some(true),
            resolution: Some("high".into()),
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
        "Issue #36 formal certification failed:\n{:#?}",
        cert.failures
    );
}

#[test]
fn rejects_pocket_genuinely_blocked_in_all_stages_cnc_m17() {
    let src = r#"
clearnc v1
program "Blocked_Pocket_Test" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
  author: engineer
}
stock { form: block, size: (300mm, 140mm, 25mm) }
tools {
  tool em_10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 22mm, reach: 30mm, holder_dia: 36mm, center_cutting: true }
}
contour blocked_slot {
  rect center: (0mm, 40mm), size: (200mm, 12mm), corner_rad: 6mm
}
contour blocked_rect_pocket {
  rect center: (0mm, -30mm), size: (140mm, 40mm), corner_rad: 6mm
}
setup "Op 1" (axis: +Z) {
  workholding {
    type: strap_clamps
    allow_overlapping_stages: true
    clamp_clearance: 3.0mm
    stages: [
      stage(name: "S1", keep_out: [
        clamp(name: "s1_top", center: (0mm, 55mm), size: (50mm, 50mm), z_top: 20mm),
        clamp(name: "s1_bot", center: (0mm, -55mm), size: (50mm, 50mm), z_top: 20mm)
      ]),
      stage(name: "S2", keep_out: [
        clamp(name: "s2_top", center: (5mm, 55mm), size: (50mm, 50mm), z_top: 20mm),
        clamp(name: "s2_bot", center: (-5mm, -55mm), size: (50mm, 50mm), z_top: 20mm)
      ])
    ]
  }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 35mm, clearance_z: 3mm, cut_direction: climb }
  step "Blocked pockets" {
    pocket { tool: em_10, boundary: blocked_slot,        z_top: 0mm, z_bottom: -10mm, step_down: 5mm, step_over: 40%, entry: helix(dia: 1.5mm, ramp: 2deg), speed: 6000 rpm, feed: 1000 mm/min, coolant: flood }
    pocket { tool: em_10, boundary: blocked_rect_pocket, z_top: 0mm, z_bottom: -10mm, step_down: 5mm, step_over: 40%, entry: helix(dia: 4mm, ramp: 2deg),   speed: 6000 rpm, feed: 1000 mm/min, coolant: flood }
  }
}
"#;
    let (report, _) = validate_source(src);
    let m17_msgs: Vec<_> = report
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Error && d.code == "CNC-M17")
        .map(|d| d.message.clone())
        .collect();
    assert!(
        m17_msgs.iter().any(|m| m.contains("blocked_slot")),
        "Expected CNC-M17 for blocked_slot obstructed in all stages, got: {:#?}",
        m17_msgs
    );
    assert!(
        m17_msgs.iter().any(|m| m.contains("blocked_rect_pocket")),
        "Expected CNC-M17 for blocked_rect_pocket obstructed in all stages, got: {:#?}",
        m17_msgs
    );
}

#[test]
fn splits_general_2d_wide_pocket_and_slot_across_stages_zero_collisions() {
    let src = r#"
clearnc v1
program "General_2D_Split_Pocket" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
  author: engineer
}
stock { form: block, size: (360mm, 140mm, 25mm) }
tools {
  tool em_10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 22mm, reach: 30mm, shank_dia: 10mm, holder_dia: 36mm, center_cutting: true }
}
contour wide_pocket {
  rect center: (0mm, 25mm), size: (220mm, 50mm), corner_rad: 8mm
}
contour center_island {
  rect center: (0mm, 25mm), size: (30mm, 16mm), corner_rad: 4mm
}
contour narrow_slot_op {
  rect center: (0mm, -35mm), size: (220mm, 10mm), corner_rad: 5mm
}
setup "Op 1 - 2-Stage Split Wide Pocket + Slot" (axis: +Z) {
  workholding {
    type: strap_clamps
    clamp_clearance: 3.0mm
    blend_overlap: 4.0mm
    stages: [
      stage(name: "1A Outer Ends", keep_out: [
        clamp(name: "c1a", center: (135mm, 78mm), size: (50mm, 50mm), z_top: 22mm, mirror: [x, y])
      ]),
      stage(name: "1B Inner Mid", keep_out: [
        clamp(name: "c1b", center: (40mm, 78mm), size: (40mm, 50mm), z_top: 22mm, mirror: [x, y])
      ])
    ]
  }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 38mm, clearance_z: 3mm, cut_direction: climb }
  step "Mill wide pocket with island + slot" {
    pocket         { tool: em_10, boundary: wide_pocket, islands: [center_island], z_top: 0mm, z_bottom: -10mm, step_down: 5mm, step_over: 45%, entry: helix(dia: 4mm, ramp: 2deg), leave_wall: 0.2mm, speed: 6000 rpm, feed: 1200 mm/min, coolant: flood }
    profile_inside { tool: em_10, contour:  wide_pocket,                           z_top: 0mm, z_bottom: -10mm, step_down: 10mm, speed: 6500 rpm, feed: 1000 mm/min, coolant: flood }
    slot           { tool: em_10, contour:  narrow_slot_op,                        z_top: 0mm, z_bottom: -8mm,  step_down: 4mm,  speed: 6000 rpm, feed: 900 mm/min, coolant: flood }
  }
}
"#;
    let res = compile_program_full(
        src,
        Some("mitsubishi_m80"),
        None,
        Some(5037),
        Some(true),
        Some("high"),
    );
    let errs: Vec<_> = res
        .validation
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Error)
        .map(|d| format!("{} [{}]: {}", d.code, d.rule, d.message))
        .collect();
    assert!(
        errs.is_empty() && res.ok,
        "General 2D split pocket + slot failed:\nerrors={}\ngcv={:#?}",
        errs.join("\n"),
        res.gcode_verification
    );
    let sim = res.simulation.as_ref().expect("simulation must exist");
    assert!(
        sim.collisions.is_empty(),
        "General 2D split pocket + slot collisions:\n{:#?}",
        sim.collisions
    );
    let op1 = &sim.setups[0];
    let swap_idx = op1
        .segments
        .iter()
        .find(|s| s.kind == "pause" && s.op_kind == "clamp_swap")
        .expect("Op 1 clamp_swap pause segment")
        .index;
    assert!(
        op1.segments.iter().any(|s| s.index < swap_idx && s.op_kind == "pocket")
            && op1.segments.iter().any(|s| s.index > swap_idx && s.op_kind == "pocket"),
        "Expected wide_pocket to be split across Stage 1A and Stage 1B"
    );
    assert!(
        op1.segments.iter().any(|s| s.index < swap_idx && s.op_kind == "slot")
            && op1.segments.iter().any(|s| s.index > swap_idx && s.op_kind == "slot"),
        "Expected narrow_slot_op to be split across Stage 1A and Stage 1B"
    );
    let gcv = res
        .gcode_verification
        .as_ref()
        .expect("gcode_verification must exist");
    assert!(gcv.ok, "General 2D split pocket gcv failed:\n{:#?}", gcv.issues);
    assert!(
        !gcv.issues.iter().any(|i| i.code == "CNC-GC06"),
        "General 2D split pocket must have 0 CNC-GC06 gouges"
    );
}

#[test]
fn edge_based_clamp_syntax_expands_symmetrically_compiles_cleanly_and_enriches_checklist() {
    let src = r#"
clearnc v1
program "Edge_Clamp_Syntax_Test" {
  flavor: mill_3axis
  units: metric
  material: "SUS304" (170 HB)
  author: engineer
}
stock { form: block, size: (650mm, 145mm, 25mm) }
tools {
  tool face_63 { pocket: 1, type: face_mill, dia: 63mm, flutes: 5, reach: 45mm, holder_dia: 63mm, max_step_over: 60%, material: indexable_carbide }
  tool drill_8 { pocket: 2, type: twist_drill, dia: 8mm, max_depth: 35mm, reach: 42mm, holder_dia: 36mm, material: hss_co }
}
setup "Op 1 - Edge-Relative 2-Stage Clamps" (axis: +Z) {
  workholding {
    type: strap_clamps
    clamp_clearance: 3.0mm
    blend_overlap: 4.0mm
    stages: [
      stage(
        name: "1A Outer Edge",
        keep_out: [
          clamp(name: "op1_edge", edge: "+y", at: 282mm, width: 50mm, bite: 18mm, overhang: 37mm, z_top: 23mm, mirror: [x, y])
        ]
      ),
      stage(
        name: "1B Inner Edge",
        keep_out: [
          clamp(name: "op1_inner", edge: rear, at: 120mm, width: 44mm, bite: 18mm, z_top: 23mm, mirror: [x, y])
        ]
      )
    ]
  }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 35mm, clearance_z: 3mm, cut_direction: climb }
  step "Face top" {
    face_mill { tool: face_63, from_z: 1.5mm, to_z: 0mm, step_down: 1.5mm, step_over: 55%, speed: 480 rpm, feed: 240 mm/min, coolant: flood }
  }
  step "Drill holes" {
    drill { tool: drill_8, at: [(-200mm, 0mm), (0mm, 0mm), (200mm, 0mm)], z_top: 0mm, depth: 12mm, peck: 3mm, speed: 600 rpm, feed: 55 mm/min, coolant: flood }
  }
}
"#;
    let res = compile_program_full(
        src,
        Some("mitsubishi_m80"),
        None,
        Some(5040),
        Some(true),
        Some("high"),
    );
    let errs: Vec<_> = res
        .validation
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Error)
        .map(|d| format!("{} [{}]: {}", d.code, d.rule, d.message))
        .collect();
    assert!(
        errs.is_empty() && res.ok,
        "Edge-relative clamp program should compile with 0 errors, got:\n{}",
        errs.join("\n")
    );
    assert!(
        !res.validation.diagnostics.iter().any(|d| d.code == "CNC-M22" || d.code == "CNC-M21"),
        "Expected 0 CNC-M21/CNC-M22 diagnostics on valid 18mm-bite edge clamps, got: {:#?}",
        res.validation.diagnostics
    );

    let sim = res.simulation.as_ref().expect("simulation must exist");
    assert!(sim.collisions.is_empty(), "Expected 0 collisions, got: {:#?}", sim.collisions);
    let ms = sim.setups[0].mill.as_ref().expect("mill sim");
    assert_eq!(ms.clamps.len(), 8, "Expected 4 Stage 1A + 4 Stage 1B mirrored edge clamps");

    // Verify Stage 1A clamps (`edge: "+y", at: 282mm, width: 50mm, bite: 18mm, overhang: 37mm, mirror: [x, y]`)
    // expand to exact symmetric boxes: X in [±257..±307], Y in [54.5..109.5] and [-109.5..-54.5]
    let c_px_py = ms.clamps.iter().find(|c| c.name == "op1_edge_px_py").expect("op1_edge_px_py");
    assert!((c_px_py.x_min - 257.0).abs() < 0.05 && (c_px_py.x_max - 307.0).abs() < 0.05);
    assert!((c_px_py.y_min - 54.5).abs() < 0.05 && (c_px_py.y_max - 109.5).abs() < 0.05);
    assert_eq!(c_px_py.bite_mm, Some(18.0));
    assert_eq!(c_px_py.overhang_mm, Some(37.0));
    assert_eq!(c_px_py.workpiece_bounds, Some([-325.0, 325.0, -72.5, 72.5]));

    let c_mx_my = ms.clamps.iter().find(|c| c.name == "op1_edge_mx_my").expect("op1_edge_mx_my");
    assert!((c_mx_my.x_min - (-307.0)).abs() < 0.05 && (c_mx_my.x_max - (-257.0)).abs() < 0.05);
    assert!((c_mx_my.y_min - (-109.5)).abs() < 0.05 && (c_mx_my.y_max - (-54.5)).abs() < 0.05);
    assert_eq!(c_mx_my.bite_mm, Some(18.0));
    assert_eq!(c_mx_my.overhang_mm, Some(37.0));

    // Verify Stage 1B clamps (`edge: rear` alias + default overhang 40mm)
    let c_in = ms.clamps.iter().find(|c| c.name == "op1_inner_px_py").expect("op1_inner_px_py");
    assert!((c_in.y_min - 54.5).abs() < 0.05 && (c_in.y_max - 112.5).abs() < 0.05);
    assert_eq!(c_in.bite_mm, Some(18.0));
    assert_eq!(c_in.overhang_mm, Some(40.0));

    // Verify M00 clamp_swap operator checklist includes grip readout
    let swap_seg = sim.setups[0]
        .segments
        .iter()
        .find(|s| s.kind == "pause" && s.op_kind == "clamp_swap")
        .expect("clamp_swap pause segment");
    let cp = swap_seg.checkpoint.as_ref().expect("clamp_swap checkpoint");
    let joined = cp.checklist.join("\n");
    assert!(
        joined.contains("18.0mm bite on part") && joined.contains("40.0mm outside edge"),
        "Expected M00 clamp_swap checklist grip readout, got:\n{joined}"
    );
}

#[test]
fn op2_full_depth_outer_profile_warns_stale_center_clamp_and_edge_clamp_grips_finished_wall() {
    let mk_src = |op2_stage_a: &str, op2_stage_b: &str| {
        format!(
            r#"
clearnc v1
program "Op2_Bite_Awareness" {{
  flavor: mill_3axis
  units: metric
  material: "SUS304" (170 HB)
  author: engineer
}}
stock {{ form: block, size: (650mm, 145mm, 25mm) }}
tools {{
  tool face_63  {{ pocket: 1, type: face_mill,     dia: 63mm, flutes: 5, reach: 45mm, holder_dia: 63mm, max_step_over: 60%, material: indexable_carbide }}
  tool rough_12 {{ pocket: 2, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 26mm, reach: 34mm, shank_dia: 12mm, holder_dia: 40mm, center_cutting: true, material: coated_carbide }}
}}
contour outer_profile {{
  rect center: (0mm, 0mm), size: (625mm, 120mm), corner_rad: 10mm
}}
setup "Op 1" (axis: +Z) {{
  workholding {{
    type: strap_clamps
    clamp_clearance: 3.0mm
    blend_overlap: 4.0mm
    stages: [
      stage(name: "1A Ends", keep_out: [
        clamp(name: "op1_end", edge: "+x", width: 44mm, bite: 50mm, overhang: 50mm, z_top: 16mm, mirror: [x])
      ]),
      stage(name: "1B Edges", keep_out: [
        clamp(name: "op1_edge", edge: "+y", at: 215mm, width: 40mm, bite: 24.5mm, overhang: 43.5mm, z_top: 16mm, mirror: [x, y])
      ])
    ]
  }}
  datum {{ work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }}
  safety {{ retract_z: 35mm, clearance_z: 5mm, cut_direction: climb }}
  step "Face Op 1" {{
    face_mill {{ tool: face_63, from_z: 2.5mm, to_z: 0mm, step_down: 1.25mm, step_over: 55%, speed: 480 rpm, feed: 240 mm/min, coolant: flood }}
  }}
  step "Cut full-depth outer perimeter" {{
    profile_outside {{ tool: rough_12, contour: outer_profile, datum_tag: "D_OUTER", datum_tags: ["D_REAR", "D_LEFT"], z_top: 0mm, z_bottom: -23.5mm, step_down: 4.0mm, leave_wall: 0mm, lead_in: arc(rad: 4mm), speed: 1850 rpm, feed: 350 mm/min, coolant: flood }}
  }}
}}
setup "Op 2" (axis: -Z) {{
  workholding {{
    type: strap_clamps
    from_setup: 1
    flip: "180deg_about_x"
    parallels_top_z: -20mm
    clamp_clearance: 3.0mm
    blend_overlap: 4.0mm
    stages: [
      stage(name: "2A Outer", keep_out: [ {op2_stage_a} ]),
      stage(name: "2B Inner", keep_out: [ {op2_stage_b} ])
    ]
  }}
  datum {{ work_offset: "G55", xy_from_datum: "D_OUTER", part_thickness: 20mm, x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }}
  safety {{ retract_z: 35mm, clearance_z: 5mm, cut_direction: climb }}
  step "Locate Op 2" {{
    locate_datum {{
      work_offset: "G55"
      xy: corner(datum: "D_LEFT")
      rotation: edge_two_point(datum: "D_REAR", span: 400mm)
      z: parallels_plus_height(height: 20mm)
    }}
  }}
  step "Deck Op 2" {{
    face_mill {{ tool: face_63, from_z: 2.5mm, to_z: 0mm, step_down: 1.25mm, step_over: 55%, speed: 480 rpm, feed: 240 mm/min, coolant: flood }}
  }}
}}
"#
        )
    };

    // Case 1: Old raw center: (282mm, 82mm), size: (50mm, 55mm) silently drops from 18.0mm on raw stock
    // to only 5.5mm on the finished 120mm wall -> MUST emit CNC-M22 clamp_insufficient_bite warning!
    let stale_src = mk_src(
        r#"clamp(name: "op2_stale", center: (282mm, 82mm), size: (50mm, 55mm), z_top: 23mm, mirror: [x, y])"#,
        r#"clamp(name: "op2_mid", edge: "+y", at: 120mm, width: 44mm, bite: 18mm, overhang: 37mm, z_top: 23mm, mirror: [x, y])"#,
    );
    let (stale_rep, _) = validate_source(&stale_src);
    let m22_warns: Vec<_> = stale_rep
        .diagnostics
        .iter()
        .filter(|d| d.code == "CNC-M22" && d.rule == "clamp_insufficient_bite")
        .collect();
    assert!(
        !m22_warns.is_empty(),
        "Expected CNC-M22 clamp_insufficient_bite warning on stale Op 2 center clamp, got: {:#?}",
        stale_rep.diagnostics
    );
    assert!(
        m22_warns
            .iter()
            .any(|d| d.message.contains("18.0mm on raw stock") && d.message.contains("5.5mm on finished 120mm wall")),
        "Expected CNC-M22 message to explain 18.0mm raw -> 5.5mm finished 120mm wall, got: {:#?}",
        m22_warns
    );

    // Case 2: Edge-relative `edge: "+y", at: 282mm, width: 50mm, bite: 18mm, overhang: 37mm` in Op 2
    // automatically grips the finished 120mm wall (Y = [42..97]) with 0 CNC-M22 warnings & 0 crashes!
    let smart_src = mk_src(
        r#"clamp(name: "op2_smart", edge: "+y", at: 282mm, width: 50mm, bite: 18mm, overhang: 37mm, z_top: 23mm, mirror: [x, y])"#,
        r#"clamp(name: "op2_mid", edge: "+y", at: 120mm, width: 44mm, bite: 18mm, overhang: 37mm, z_top: 23mm, mirror: [x, y])"#,
    );
    let res = compile_program_full(
        &smart_src,
        Some("mitsubishi_m80"),
        None,
        Some(5041),
        Some(true),
        Some("high"),
    );
    let errs: Vec<_> = res
        .validation
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Error)
        .collect();
    assert!(
        errs.is_empty() && res.ok,
        "Smart Op 2 edge clamp program failed:\n{:#?}",
        errs
    );
    assert!(
        !res.validation.diagnostics.iter().any(|d| d.code == "CNC-M22"),
        "Smart Op 2 edge clamps must have 0 CNC-M22 diagnostics, got: {:#?}",
        res.validation.diagnostics
    );
    let sim = res.simulation.as_ref().expect("simulation must exist");
    assert!(sim.collisions.is_empty(), "Expected 0 collisions, got: {:#?}", sim.collisions);
    let ms2 = sim.setups[1].mill.as_ref().expect("Op 2 mill sim");
    let c2 = ms2.clamps.iter().find(|c| c.name == "op2_smart_px_py").expect("op2_smart_px_py");
    assert!(
        (c2.y_min - 42.0).abs() < 0.05 && (c2.y_max - 97.0).abs() < 0.05,
        "Op 2 edge clamp should grip 18mm inward from finished 60mm wall ([42..97]), got [{}, {}]",
        c2.y_min,
        c2.y_max
    );
    assert_eq!(c2.bite_mm, Some(18.0));
    assert_eq!(c2.overhang_mm, Some(37.0));
    assert_eq!(c2.workpiece_bounds, Some([-312.5, 312.5, -60.0, 60.0]));
}

#[test]
fn rejects_zero_bite_clamp_cnc_m22_and_respects_material_bite_thresholds() {
    // 1. Clamp completely outside stock -> ERROR CNC-M22 (clamp_no_part_contact)
    let zero_bite_src = r#"
clearnc v1
program "Zero_Bite_Test" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
  author: engineer
}
stock { form: block, size: (200mm, 120mm, 20mm) }
tools {
  tool drill_8 { pocket: 1, type: twist_drill, dia: 8mm, max_depth: 35mm, reach: 40mm }
}
setup "Op 1" (axis: +Z) {
  workholding {
    type: strap_clamps
    keep_out: [
      clamp(name: "missed_part", center: (0mm, 95mm), size: (40mm, 40mm), z_top: 15mm)
    ]
  }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 35mm, clearance_z: 3mm, cut_direction: climb }
  step "Drill" {
    drill { tool: drill_8, at: [(0mm, 0mm)], z_top: 0mm, depth: 10mm, speed: 3000 rpm, feed: 300 mm/min, coolant: flood }
  }
}
"#;
    let (rep0, _) = validate_source(zero_bite_src);
    assert!(
        rep0.diagnostics
            .iter()
            .any(|d| d.severity == Severity::Error && d.code == "CNC-M22" && d.rule == "clamp_no_part_contact"),
        "Expected ERROR CNC-M22 clamp_no_part_contact, got: {:#?}",
        rep0.diagnostics
    );

    // 2. Material threshold: 9mm bite passes in 6061-T6 (>= 8mm) but warns in SUS304 (< 10mm)
    let mk_mat = |mat: &str| {
        format!(
            r#"
clearnc v1
program "Mat_Bite_Test" {{
  flavor: mill_3axis
  units: metric
  material: {mat}
  author: engineer
}}
stock {{ form: block, size: (200mm, 120mm, 20mm) }}
tools {{
  tool drill_8 {{ pocket: 1, type: twist_drill, dia: 8mm, max_depth: 35mm, reach: 40mm }}
}}
setup "Op 1" (axis: +Z) {{
  workholding {{
    type: strap_clamps
    keep_out: [
      clamp(name: "edge_9mm", edge: "+y", at: 0mm, width: 40mm, bite: 9mm, overhang: 35mm, z_top: 15mm, mirror: [y]),
      clamp(name: "subplate_bolt", center: (40mm, 0mm), size: (24mm, 24mm), z_top: 12mm, mount: through_hole)
    ]
  }}
  datum {{ work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }}
  safety {{ retract_z: 35mm, clearance_z: 3mm, cut_direction: climb }}
  step "Drill" {{
    drill {{ tool: drill_8, at: [(-40mm, 0mm)], z_top: 0mm, depth: 10mm, speed: 2000 rpm, feed: 200 mm/min, coolant: flood }}
  }}
}}
"#
        )
    };
    let (rep_al, _) = validate_source(&mk_mat("\"6061-T6\" (95 HB)"));
    assert!(
        !rep_al.diagnostics.iter().any(|d| d.code == "CNC-M22" || d.code == "CNC-M21"),
        "9mm bite in 6061-T6 + through_hole bolt should have 0 CNC-M21/CNC-M22 diagnostics, got: {:#?}",
        rep_al.diagnostics
    );

    let (rep_ss, _) = validate_source(&mk_mat("\"SUS304\" (170 HB)"));
    assert!(
        rep_ss
            .diagnostics
            .iter()
            .any(|d| d.severity == Severity::Warning && d.code == "CNC-M22" && d.rule == "clamp_insufficient_bite"),
        "9mm bite in SUS304 (< 10mm) should warn CNC-M22 clamp_insufficient_bite, got: {:#?}",
        rep_ss.diagnostics
    );
    assert!(
        !rep_ss.diagnostics.iter().any(|d| d.code == "CNC-M21"),
        "through_hole clamp must be exempt from CNC-M21"
    );
}

#[test]
fn split_profile_outside_finishes_one_side_first_and_plunges_in_open_air() {
    // Regression for Issue #37: split `profile_outside` must (1) cluster passes by side/region
    // and finish all radial passes + Z-levels on one side before making ONE retract_z jump to the
    // opposite side, and (2) plunge open segments in open air outside raw stock (`dia + 2mm`).
    let src = r#"
clearnc v1
program "Split_Profile_SideFirst_OpenAir" {
  flavor: mill_3axis
  units: metric
  material: "SUS304" (170 HB)
  author: engineer
}
stock { form: block, size: (440mm, 145mm, 25.5mm) }
tools {
  tool rough_12 { pocket: 2, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 26mm, reach: 34mm, shank_dia: 12mm, holder_dia: 40mm, center_cutting: true, comp_mode: wear, material: coated_carbide }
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
      stage(name: "1A Ends", keep_out: [
        clamp(name: "c_a", edge: "+y", at: 200mm, width: 80mm, bite: 55mm, overhang: 60mm, z_top: 23mm, mirror: [x, y])
      ]),
      stage(name: "1B Mid", keep_out: [
        clamp(name: "c_b", edge: "+y", at: 70mm, width: 80mm, bite: 55mm, overhang: 60mm, z_top: 23mm, mirror: [x, y])
      ])
    ]
  }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }
  step "Rough outer profile" {
    profile_outside { tool: rough_12, contour: outer_profile, z_top: 0mm, z_bottom: -16.0mm, step_down: 8.0mm, leave_wall: 0.25mm, step_over: 12%, speed: 2300 rpm, feed: 600 mm/min, coolant: flood }
  }
}
"#;
    let res = compile_program_full(
        src,
        Some("mitsubishi_m80"),
        None,
        Some(5099),
        Some(true),
        Some("standard"),
    );
    let errs: Vec<_> = res
        .validation
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Error)
        .collect();
    assert!(errs.is_empty() && res.ok, "Compilation failed: {:#?}", errs);
    let sim = res.simulation.as_ref().expect("simulation must exist");
    assert!(
        sim.collisions.is_empty(),
        "Expected 0 collisions, got: {:#?}",
        sim.collisions
    );

    // Inspect Stage 1A G-code (everything before M00 clamp swap)
    let gcode = match res.gcode.as_ref().expect("compiled gcode") {
        clearnc::CompiledGcode::Setups(map) => map.get("setup_1").expect("setup_1 G-code"),
        clearnc::CompiledGcode::Single(s) => s,
    };
    let stage1a = gcode.split("M00").next().unwrap_or(gcode);
    let mut cur_x: f64 = 0.0;
    let mut cur_y: f64 = 0.0;
    let mut z35_count = 0usize;
    let mut side_flips = 0usize;
    let mut last_side: Option<i8> = None;
    let mut plunge_pts: Vec<(f64, f64)> = Vec::new();
    let mut long_x_cuts: Vec<(i8, f64, f64)> = Vec::new();
    let mut same_side_long_rapids = 0usize;
    let mut modal_g1 = false;

    for raw in stage1a.lines() {
        let ln = raw.trim();
        if ln.starts_with('(') || ln.is_empty() {
            continue;
        }
        if ln.contains("G00") {
            modal_g1 = false;
        } else if ln.contains("G01") || ln.contains("G02") || ln.contains("G03") {
            modal_g1 = true;
        }
        if ln.contains("Z35.") && !ln.contains("G43") {
            z35_count += 1;
        }
        let prev_x = cur_x;
        let prev_y = cur_y;
        for tok in ln.split_whitespace() {
            if let Some(xv) = tok.strip_prefix('X').and_then(|s| s.parse::<f64>().ok()) {
                cur_x = xv;
            } else if let Some(yv) = tok.strip_prefix('Y').and_then(|s| s.parse::<f64>().ok()) {
                cur_y = yv;
            }
        }
        // Merge consecutive collinear G01 cutting moves along X on the same Y wall
        // (corner/end-of-pass deceleration splits the final ~5mm of a straight cut into a second G01 line).
        if modal_g1 && (cur_x - prev_x).abs() > 0.1 && (cur_y - prev_y).abs() < 1e-3 && cur_y.abs() > 10.0 {
            let side = if cur_y > 0.0 { 1 } else { -1 };
            let dir = (cur_x - prev_x).signum();
            if let Some(last) = long_x_cuts.last_mut() {
                if last.0 == side
                    && (last.2 - prev_x).abs() < 0.05
                    && (last.2 - last.1).signum() == dir
                {
                    last.2 = cur_x;
                } else {
                    long_x_cuts.push((side, prev_x, cur_x));
                }
            } else {
                long_x_cuts.push((side, prev_x, cur_x));
            }
        }
        // Detect wasted full-length rapid air jumps across X on the same side
        if !modal_g1 && (cur_x - prev_x).abs() >= 100.0 && prev_y.signum() == cur_y.signum() && prev_y.abs() > 10.0 {
            same_side_long_rapids += 1;
        }
        // Detect Z plunges down to cutting depths (-8 or -16)
        if modal_g1 && (ln.contains("Z-8.") || ln.contains("Z-16.")) && !ln.contains('X') && !ln.contains('Y') {
            plunge_pts.push((cur_x, cur_y));
            let side = if cur_y > 0.0 { 1 } else { -1 };
            if let Some(prev) = last_side {
                if prev != side {
                    side_flips += 1;
                }
            }
            last_side = Some(side);
        }
    }
    let long_x_cuts: Vec<(i8, f64, f64)> = long_x_cuts
        .into_iter()
        .filter(|&(_, x0, x1)| (x1 - x0).abs() >= 100.0)
        .collect();

    assert!(
        plunge_pts.len() >= 4,
        "Expected open-air Z-level plunges on both sides in Stage 1A, got {}",
        plunge_pts.len()
    );
    // Every open-air plunge must be strictly outside raw stock (±220 x ±72.5, tool R=6mm)
    for &(px, py) in &plunge_pts {
        assert!(
            px.abs() >= 228.0 || py.abs() >= 80.5,
            "Split profile_outside plunged over raw stock at ({px:.3}, {py:.3})"
        );
    }
    // Bidirectional zigzag: zero wasted full-length rapid X return jumps on the same side!
    assert_eq!(
        same_side_long_rapids, 0,
        "Expected ZERO same-side long rapid X return jumps (should reverse from the end just reached!), got {same_side_long_rapids}"
    );
    // Consecutive long cutting passes on the same side must alternate direction (start where previous pass ended!)
    assert!(long_x_cuts.len() >= 12, "Expected >= 12 long X roughing cuts, got {}", long_x_cuts.len());
    for pair in long_x_cuts.windows(2) {
        if pair[0].0 == pair[1].0 {
            let dir0 = (pair[0].2 - pair[0].1).signum();
            let dir1 = (pair[1].2 - pair[1].1).signum();
            assert_eq!(
                dir0, -dir1,
                "Consecutive passes on side {} must reverse direction (start from previous end), got {:?} -> {:?}",
                pair[0].0, pair[0], pair[1]
            );
            assert!(
                (pair[0].2 - pair[1].1).abs() < 5.0,
                "Next pass on side {} should start right at previous end X={:.2}, got X={:.2}",
                pair[0].0, pair[0].2, pair[1].1
            );
        }
    }
    // Region-first: at most ONE side flip (+Y -> -Y) across all radial passes & Z-levels!
    assert_eq!(
        side_flips, 1,
        "Expected exactly 1 side transition (+Y -> -Y) in Stage 1A, got {side_flips} (plunge pts: {plunge_pts:?})"
    );
    // Only 1 mid-op Z35 jump (between +Y and -Y) + 1 final Z35 retract at step end = 2 total (not 20+)!
    assert!(
        z35_count <= 3,
        "Expected <= 3 Z35 retracts in Stage 1A (1 cross-side jump + final retract), got {z35_count}"
    );
}

#[test]
fn split_profile_outside_single_radial_multi_z_reverses_from_same_end_via_open_air_y() {
    // Regression: when a split `profile_outside` has 1 radial pass and multiple Z-levels,
    // after cutting -X -> +X at Z1 it must NOT jump back to -X; it must exit in Y outside
    // raw material at +X, drop Z in open air, feed back in, and cut +X -> -X at Z2.
    let src = r#"
clearnc v1
program "Split_Profile_SinglePass_MultiZ" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
  author: engineer
}
stock { form: block, size: (220mm, 100mm, 20mm) }
tools {
  tool em_10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 22mm, reach: 30mm, shank_dia: 10mm, holder_dia: 36mm, center_cutting: true, material: carbide }
}
contour part_outer (coords: centered) {
  rect center: (0mm, 0mm), size: (216mm, 96mm), corner_rad: 6mm
}
setup "Op 1" (axis: +Z) {
  workholding {
    type: strap_clamps
    clamp_clearance: 3.0mm
    blend_overlap: 4.0mm
    stages: [
      stage(name: "1A Ends", keep_out: [
        clamp(name: "c_a", edge: "+y", at: 100mm, width: 25mm, bite: 30mm, overhang: 35mm, z_top: 18mm, mirror: [x, y])
      ]),
      stage(name: "1B Mid", keep_out: [
        clamp(name: "c_b", edge: "+y", at: 20mm, width: 25mm, bite: 30mm, overhang: 35mm, z_top: 18mm, mirror: [x, y])
      ])
    ]
  }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }
  step "Profile outer multi-Z" {
    profile_outside { tool: em_10, contour: part_outer, z_top: 0mm, z_bottom: -15.0mm, step_down: 5.0mm, speed: 4000 rpm, feed: 800 mm/min, coolant: flood }
  }
}
"#;
    let res = compile_program_full(
        src,
        Some("mitsubishi_m80"),
        None,
        Some(5100),
        Some(true),
        Some("standard"),
    );
    let errs: Vec<_> = res
        .validation
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Error)
        .collect();
    assert!(errs.is_empty() && res.ok, "Compilation failed: {:#?}", errs);
    let sim = res.simulation.as_ref().expect("simulation must exist");
    assert!(
        sim.collisions.is_empty(),
        "Expected 0 collisions, got: {:#?}",
        sim.collisions
    );

    let gcode = match res.gcode.as_ref().expect("compiled gcode") {
        clearnc::CompiledGcode::Setups(map) => map.get("setup_1").expect("setup_1 G-code"),
        clearnc::CompiledGcode::Single(s) => s,
    };
    let stage1a = gcode.split("M00").next().unwrap_or(gcode);
    let mut cur_x: f64 = 0.0;
    let mut cur_y: f64 = 0.0;
    let mut modal_g1 = false;
    let mut cuts: Vec<(i8, f64, f64)> = Vec::new();
    let mut plunge_pts: Vec<(f64, f64)> = Vec::new();
    let mut same_side_long_rapids = 0usize;

    for raw in stage1a.lines() {
        let ln = raw.trim();
        if ln.starts_with('(') || ln.is_empty() {
            continue;
        }
        if ln.contains("G00") {
            modal_g1 = false;
        } else if ln.contains("G01") || ln.contains("G02") || ln.contains("G03") {
            modal_g1 = true;
        }
        let prev_x = cur_x;
        let prev_y = cur_y;
        for tok in ln.split_whitespace() {
            if let Some(xv) = tok.strip_prefix('X').and_then(|s| s.parse::<f64>().ok()) {
                cur_x = xv;
            } else if let Some(yv) = tok.strip_prefix('Y').and_then(|s| s.parse::<f64>().ok()) {
                cur_y = yv;
            }
        }
        if modal_g1 && (cur_x - prev_x).abs() > 0.1 && (cur_y - prev_y).abs() < 1e-3 && cur_y.abs() > 10.0 {
            let side = if cur_y > 0.0 { 1 } else { -1 };
            let dir = (cur_x - prev_x).signum();
            if let Some(last) = cuts.last_mut() {
                if last.0 == side
                    && (last.2 - prev_x).abs() < 0.05
                    && (last.2 - last.1).signum() == dir
                {
                    last.2 = cur_x;
                } else {
                    cuts.push((side, prev_x, cur_x));
                }
            } else {
                cuts.push((side, prev_x, cur_x));
            }
        }
        if !modal_g1 && (cur_x - prev_x).abs() >= 50.0 && prev_y.signum() == cur_y.signum() && prev_y.abs() > 10.0 {
            same_side_long_rapids += 1;
        }
        if modal_g1 && (ln.contains("Z-5.") || ln.contains("Z-10.") || ln.contains("Z-15.")) && !ln.contains('X') && !ln.contains('Y') {
            plunge_pts.push((cur_x, cur_y));
        }
    }

    let cuts: Vec<(i8, f64, f64)> = cuts.into_iter().filter(|&(_, x0, x1)| (x1 - x0).abs() >= 50.0).collect();
    assert_eq!(same_side_long_rapids, 0, "Zero same-side long rapid jumps expected");
    assert_eq!(cuts.len(), 6, "Expected 3 Z-levels x 2 sides = 6 cuts, got {cuts:?}");
    // Every Z-level plunge must occur outside raw material Y (±50 + R5 + 2 = ±57)
    assert_eq!(plunge_pts.len(), 6, "Expected 6 open-air Z drops, got {plunge_pts:?}");
    for &(px, py) in &plunge_pts {
        assert!(py.abs() >= 57.0, "Z drop must be in open air outside raw Y, got ({px:.3}, {py:.3})");
    }
    // Same-side consecutive Z-levels must start from the exact X end where the previous Z-level finished!
    for pair in cuts.windows(2) {
        if pair[0].0 == pair[1].0 {
            assert_eq!(
                (pair[0].2 - pair[0].1).signum(),
                -(pair[1].2 - pair[1].1).signum(),
                "Consecutive Z-levels on side {} must alternate direction: {:?} -> {:?}",
                pair[0].0, pair[0], pair[1]
            );
            assert!(
                (pair[0].2 - pair[1].1).abs() < 1.0,
                "Next Z-level must start right at previous X end {:.2}, got {:.2}",
                pair[0].2, pair[1].1
            );
        }
    }
}
