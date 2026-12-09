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
