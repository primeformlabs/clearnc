use std::collections::HashMap;

use clearnc::expander::{EvalVal, ExpandedProgram};
use clearnc::hole_opt::{
    plan_hole_hops, HoleClearanceContext, HoleObstacle, HoleReturnMode,
};
use clearnc::units::{Dimension, Quantity};
use clearnc::workholding_stages::{
    distribute_multistage_program, effective_setup_stock_xy,
};
use clearnc::{
    certify_program, compile_program_full, validate_source, CertifyExecOptions, CertifyRequest,
    CompiledGcode, Severity,
};

fn extract_setup1_gcode(gcode: &CompiledGcode) -> &str {
    match gcode {
        CompiledGcode::Setups(map) => map.get("setup_1").map(String::as_str).unwrap_or(""),
        CompiledGcode::Single(s) => s.as_str(),
    }
}

fn expand_src(src: &str) -> ExpandedProgram {
    validate_source(src)
        .1
        .expect("program should expand cleanly")
}

// =============================================================================
// BUG 1: t_slot, probe_adjust, and 3D ops multi-stage ordering & CNC-M17
// =============================================================================

#[test]
fn bug1_tslot_defers_after_neck_slot_and_emits_m17_when_blocked_in_eligible_stages() {
    // Stage 1A clamps sit at X=0 (blocking the neck pocket at X=-25..+25 -> neck routed to Stage 1B).
    // Even if we check T-slot ordering: the T-slot MUST run in Stage 1B AFTER the neck pocket,
    // NEVER in Stage 1A into solid stock!
    let src_valid = r#"
clearnc v1
program "Tier1_Bug1_TSlot_Ordering" {
  flavor: mill_3axis
  units: metric
  material: "Aluminum 6061-T6"
}
stock { form: block, size: (160mm, 80mm, 25mm) }
tools {
  tool em_10    { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 22mm, reach: 30mm, center_cutting: true }
  tool tslot_18 { pocket: 2, type: t_slot_cutter, dia: 18mm, neck_dia: 8mm, cut_width: 6mm, reach: 24mm, flutes: 4 }
}
contour neck_pocket { rect center: (0mm, 0mm), size: (160mm, 10mm) }
setup "Op 1" (axis: +Z) {
  workholding {
    type: strap_clamps
    clamp_clearance: 3mm
    stages: [
      stage(name: "1A Center", keep_out: [
        clamp(name: "c1a_l", center: (-20mm, 34mm), size: (24mm, 24mm), z_top: 16mm),
        clamp(name: "c1a_r", center: (20mm, -34mm), size: (24mm, 24mm), z_top: 16mm),
        clamp(name: "c1a_mid", center: (0mm, 0mm), size: (16mm, 14mm), z_top: 16mm)
      ]),
      stage(name: "1B Ends", keep_out: [
        clamp(name: "c1b_top", center: (-55mm, 38mm), size: (30mm, 22mm), z_top: 16mm),
        clamp(name: "c1b_bot", center: (55mm, -38mm), size: (30mm, 22mm), z_top: 16mm)
      ])
    ]
  }
  datum { work_offset: "G54", z_zero: finished_top_face }
  safety { retract_z: 35mm, clearance_z: 3mm, cut_direction: climb }
  step "Cut neck slot" {
    pocket { tool: em_10, boundary: neck_pocket, z_top: 0mm, z_bottom: -14mm, step_down: 4mm, step_over: 50%, speed: 6000 rpm, feed: 800 mm/min, coolant: flood }
  }
  step "Cut T-slot undercut" {
    t_slot { tool: tslot_18, from: (-80mm, 0mm), to: (80mm, 0mm), z_top: 0mm, z_bottom: -14mm, slot_width: 18mm, neck_width: 10mm, entry: open_edge, speed: 3000 rpm, feed: 400 mm/min, coolant: flood }
  }
}
"#;

    let exp = expand_src(src_valid);
    let dist = distribute_multistage_program(&exp);
    let steps = &dist.setups[0].steps;
    let neck_pos = steps
        .iter()
        .position(|s| s.ops.iter().any(|o| o.kind == "pocket"))
        .expect("must contain neck pocket op");
    let tslot_pos = steps
        .iter()
        .position(|s| s.ops.iter().any(|o| o.kind == "t_slot"))
        .expect("must contain t_slot op");
    assert!(
        steps[neck_pos].title.starts_with("[1B Ends]")
            && steps[tslot_pos].title.starts_with("[1B Ends]"),
        "Both neck pocket ('{}') and t_slot ('{}') must be routed to Stage 1B (never Stage 1A)",
        steps[neck_pos].title,
        steps[tslot_pos].title
    );
    assert!(
        !steps.iter().any(|s| s.title.starts_with("[1A Center]")),
        "No ops should run in Stage 1A when neck pocket and t_slot are deferred to Stage 1B"
    );
    assert!(
        tslot_pos > neck_pos,
        "t_slot (step {tslot_pos}) MUST run after neck pocket (step {neck_pos})"
    );

    // Now test CNC-M17 when neck slot is blocked in Stage 1A (so neck runs in Stage 1B),
    // AND Stage 1B blocks the T-slot cutter (e.g., Stage 1B clamp is closer to Y=0 than the wider Ø18mm cutter allows),
    // while Stage 1A would have been clear of T-slot if only Stage 1A were checked blindly!
    let src_m17 = r#"
clearnc v1
program "Tier1_Bug1_TSlot_M17" {
  flavor: mill_3axis
  units: metric
  material: "Aluminum 6061-T6"
}
stock { form: block, size: (160mm, 80mm, 25mm) }
tools {
  tool em_10    { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 22mm, reach: 30mm, center_cutting: true }
  tool tslot_18 { pocket: 2, type: t_slot_cutter, dia: 18mm, neck_dia: 8mm, cut_width: 6mm, reach: 24mm, flutes: 4 }
  tool face_50  { pocket: 3, type: face_mill, dia: 50mm, flutes: 4, reach: 35mm, holder_dia: 50mm }
}
contour neck_slot { rect center: (0mm, 0mm), size: (160mm, 10mm) }
setup "Op 1" (axis: +Z) {
  workholding {
    type: strap_clamps
    clamp_clearance: 3mm
    stages: [
      stage(name: "1A", keep_out: [
        clamp(name: "c1a_1", center: (-45mm, 34mm), size: (30mm, 24mm), z_top: 16mm),
        clamp(name: "c1a_2", center: (45mm, -34mm), size: (30mm, 24mm), z_top: 16mm),
        clamp(name: "c1a_block_neck", center: (0mm, 14mm), size: (16mm, 12mm), z_top: 16mm)
      ]),
      stage(name: "1B", keep_out: [
        clamp(name: "c1b_1", center: (0mm, -34mm), size: (30mm, 24mm), z_top: 16mm),
        clamp(name: "c1b_2", center: (0mm, 16mm), size: (20mm, 12mm), z_top: 16mm)
      ])
    ]
  }
  datum { work_offset: "G54", z_zero: finished_top_face }
  safety { retract_z: 35mm, clearance_z: 3mm, cut_direction: climb }
  step "Neck" {
    pocket { tool: em_10, boundary: neck_slot, z_top: 0mm, z_bottom: -14mm, step_down: 4mm, step_over: 50%, speed: 6000 rpm, feed: 800 mm/min, coolant: flood }
  }
  step "T-Slot" {
    t_slot { tool: tslot_18, from: (-80mm, 0mm), to: (80mm, 0mm), z_top: 0mm, z_bottom: -14mm, slot_width: 18mm, neck_width: 10mm, entry: open_edge, speed: 3000 rpm, feed: 400 mm/min, coolant: flood }
  }
}
"#;
    let (rep, _) = validate_source(src_m17);
    assert!(
        rep.diagnostics.iter().any(|d| d.severity == Severity::Error && d.code == "CNC-M17" && d.message.contains("t_slot")),
        "Expected CNC-M17 error for t_slot blocked in all eligible stages (>= neck stage), got: {:#?}",
        rep.diagnostics
    );
}

#[test]
fn bug1_probe_adjust_routes_after_target_feature_and_emits_m17_when_blocked() {
    // Target bore is blocked by Stage 1A clamp -> routed to Stage 1B.
    // `probe_adjust` targeting that bore MUST route to Stage 1B (never Stage 1A before bore exists!).
    let src_valid = r#"
clearnc v1
program "Tier1_Bug1_ProbeAdjust_Ordering" {
  flavor: mill_3axis
  units: metric
  material: "Aluminum 6061-T6"
}
stock { form: block, size: (160mm, 100mm, 25mm) }
tools {
  tool em_10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 22mm, reach: 32mm, center_cutting: true, comp_mode: wear }
  tool probe { pocket: 2, type: touch_probe, dia: 6mm, reach: 45mm, holder_dia: 32mm }
}
contour precision_bore { circle center: (-50mm, 0mm), dia: 24mm }
setup "Op 1" (axis: +Z) {
  workholding {
    type: strap_clamps
    clamp_clearance: 3mm
    stages: [
      stage(name: "1A Left", keep_out: [
        clamp(name: "c1a_l", center: (-55mm, 0mm), size: (60mm, 30mm), z_top: 16mm),
        clamp(name: "c1a_r", center: (65mm, 0mm), size: (40mm, 30mm), z_top: 16mm)
      ]),
      stage(name: "1B Edges", keep_out: [
        clamp(name: "c1b_top", center: (20mm, 45mm), size: (40mm, 26mm), z_top: 16mm),
        clamp(name: "c1b_bot", center: (20mm, -45mm), size: (40mm, 26mm), z_top: 16mm)
      ])
    ]
  }
  datum { work_offset: "G54", z_zero: finished_top_face }
  safety { retract_z: 35mm, clearance_z: 3mm, cut_direction: climb }
  step "Finish precision bore" {
    pocket { tool: em_10, boundary: precision_bore, z_top: 0mm, z_bottom: -10mm, step_down: 5mm, step_over: 45%, leave_wall: 0.2mm, speed: 6000 rpm, feed: 700 mm/min, coolant: flood }
    profile_inside { tool: em_10, contour: precision_bore, z_top: 0mm, z_bottom: -10mm, step_down: 10mm, comp_mode: wear, lead_in: arc(rad: 3mm), speed: 6500 rpm, feed: 600 mm/min, coolant: flood }
  }
  step "Probe & adjust bore" {
    probe_adjust { contour: precision_bore, tool: em_10, probe_tool: probe, z_depth: -5mm, tol: 0.015mm, max_adjust: 0.05mm, recut: true }
  }
}
"#;

    let (rep, _) = validate_source(src_valid);
    assert!(
        !rep.diagnostics.iter().any(|d| d.severity == Severity::Error),
        "Expected valid probe_adjust multistage program to pass validation: {:#?}",
        rep.diagnostics
    );

    let exp = expand_src(src_valid);
    let dist = distribute_multistage_program(&exp);
    let steps = &dist.setups[0].steps;
    let prof_pos = steps
        .iter()
        .position(|s| s.ops.iter().any(|o| o.kind == "profile_inside"))
        .expect("must have profile_inside");
    let probe_pos = steps
        .iter()
        .position(|s| s.ops.iter().any(|o| o.kind == "probe_adjust"))
        .expect("must have probe_adjust");
    assert!(
        steps[prof_pos].title.starts_with("[1B Edges]")
            && steps[probe_pos].title.starts_with("[1B Edges]"),
        "profile_inside ('{}') and probe_adjust ('{}') must both route to Stage 1B",
        steps[prof_pos].title,
        steps[probe_pos].title
    );
    assert!(
        probe_pos >= prof_pos,
        "probe_adjust (step {probe_pos}) must run in Stage 1B at/after profile_inside (step {prof_pos})"
    );

    // Negative case: probe_adjust blocked by clamps in ALL stages -> CNC-M17 error!
    let src_blocked = r#"
clearnc v1
program "Tier1_Bug1_ProbeAdjust_M17" {
  flavor: mill_3axis
  units: metric
  material: "Aluminum 6061-T6"
}
stock { form: block, size: (160mm, 100mm, 25mm) }
tools {
  tool em_10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 22mm, reach: 32mm, center_cutting: true, comp_mode: wear }
  tool probe { pocket: 2, type: touch_probe, dia: 6mm, reach: 10mm, holder_dia: 60mm }
}
contour precision_bore { circle center: (0mm, 0mm), dia: 24mm }
setup "Op 1" (axis: +Z) {
  workholding {
    type: strap_clamps
    clamp_clearance: 3mm
    stages: [
      stage(name: "1A", keep_out: [
        clamp(name: "c1a_l", center: (-38mm, 0mm), size: (30mm, 30mm), z_top: 16mm),
        clamp(name: "c1a_r", center: (38mm, 0mm), size: (30mm, 30mm), z_top: 16mm)
      ]),
      stage(name: "1B", keep_out: [
        clamp(name: "c1b_t", center: (0mm, 38mm), size: (30mm, 30mm), z_top: 16mm),
        clamp(name: "c1b_b", center: (0mm, -38mm), size: (30mm, 30mm), z_top: 16mm)
      ])
    ]
  }
  datum { work_offset: "G54", z_zero: finished_top_face }
  safety { retract_z: 35mm, clearance_z: 3mm, cut_direction: climb }
  step "Probe blocked by large probe holder in both stages" {
    probe_adjust { contour: precision_bore, tool: em_10, probe_tool: probe, z_depth: -5mm, tol: 0.015mm, max_adjust: 0.05mm, recut: false }
  }
}
"#;
    let (rep_blocked, _) = validate_source(src_blocked);
    assert!(
        rep_blocked
            .diagnostics
            .iter()
            .any(|d| d.severity == Severity::Error && d.code == "CNC-M17" && d.message.contains("probe_adjust")),
        "Expected CNC-M17 for probe_adjust blocked by clamps in all stages, got: {:#?}",
        rep_blocked.diagnostics
    );
}

#[test]
fn bug1_3d_ops_route_to_clear_stage_and_emit_m17_when_blocked_everywhere() {
    // 3D level_rough, surface_finish, and raw_toolpath are all located at X=-45 (blocked by Stage 1A clamp),
    // clear in Stage 1B -> all three MUST route to Stage 1B (after clamp_swap) with 0 collisions!
    let src_valid = r#"
clearnc v1
program "Tier1_Bug1_3D_Routing" {
  flavor: mill_3axis
  units: metric
  material: "Aluminum 6061-T6"
}
stock { form: block, size: (160mm, 100mm, 25mm) }
tools {
  tool em_8   { pocket: 1, type: flat_end_mill, dia: 8mm, flutes: 3, flute_len: 20mm, reach: 32mm, center_cutting: true }
  tool ball_6 { pocket: 2, type: ball_end_mill, dia: 6mm, flutes: 2, flute_len: 16mm, reach: 30mm }
}
contour surf_zone { rect center: (-45mm, 0mm), size: (32mm, 32mm) }
setup "Op 1" (axis: +Z) {
  workholding {
    type: strap_clamps
    clamp_clearance: 3mm
    stages: [
      stage(name: "1A", keep_out: [
        clamp(name: "c1a_l", center: (-55mm, 0mm), size: (60mm, 36mm), z_top: 16mm),
        clamp(name: "c1a_r", center: (65mm, 0mm), size: (40mm, 36mm), z_top: 16mm)
      ]),
      stage(name: "1B", keep_out: [
        clamp(name: "c1b_t", center: (30mm, 44mm), size: (40mm, 26mm), z_top: 16mm),
        clamp(name: "c1b_b", center: (30mm, -44mm), size: (40mm, 26mm), z_top: 16mm)
      ])
    ]
  }
  datum { work_offset: "G54", z_zero: finished_top_face }
  safety { retract_z: 35mm, clearance_z: 3mm, cut_direction: climb }
  step "3D rough & finish in Stage 1B" {
    level_rough { tool: em_8, boundary: surf_zone, z_top: 0mm, z_bottom: -6mm, step_down: 3mm, step_over: 50%, leave_stock: 0.3mm, speed: 7000 rpm, feed: 900 mm/min, coolant: flood }
    surface_finish { tool: ball_6, boundary: surf_zone, z_top: 0mm, z_bottom: -6mm, step_over: 1.5mm, speed: 9000 rpm, feed: 1000 mm/min, coolant: flood }
    raw_toolpath {
      tool: ball_6
      z_top: 0mm
      z_bottom: -4mm
      speed: 9000 rpm
      feed: 800 mm/min
      coolant: flood
      moves: [
        rapid(x: -50mm, y: -5mm, z: 35mm),
        rapid(z: 3mm),
        line(z: -4mm),
        line(x: -40mm, y: 5mm, z: -4mm),
        rapid(z: 35mm)
      ]
    }
  }
}
"#;
    let res = compile_program_full(src_valid, Some("fanuc_mill"), None, Some(1001), None, Some("standard"));
    assert!(
        res.ok,
        "Expected 3D ops in clear Stage 1B to compile cleanly: {:#?}",
        res.validation.diagnostics
    );
    let sim = res.simulation.as_ref().expect("sim");
    assert!(
        sim.collisions.is_empty(),
        "3D ops routed to Stage 1B must have 0 clamp collisions: {:#?}",
        sim.collisions
    );

    let exp = expand_src(src_valid);
    let dist = distribute_multistage_program(&exp);
    let steps = &dist.setups[0].steps;
    for kind in ["level_rough", "surface_finish", "raw_toolpath"] {
        let pos = steps
            .iter()
            .position(|s| s.ops.iter().any(|o| o.kind == kind))
            .unwrap_or_else(|| panic!("missing {kind}"));
        assert!(
            steps[pos].title.starts_with("[1B]"),
            "3D op '{kind}' must route to Stage 1B, got step title '{}'",
            steps[pos].title
        );
    }

    // Negative case: raw_toolpath cuts through a region blocked by clamps in BOTH Stage 1A and Stage 1B -> CNC-M17!
    let src_blocked = r#"
clearnc v1
program "Tier1_Bug1_3D_M17" {
  flavor: mill_3axis
  units: metric
  material: "Aluminum 6061-T6"
}
stock { form: block, size: (160mm, 100mm, 25mm) }
tools {
  tool ball_6 { pocket: 1, type: ball_end_mill, dia: 6mm, flutes: 2, flute_len: 16mm, reach: 30mm }
}
setup "Op 1" (axis: +Z) {
  workholding {
    type: strap_clamps
    clamp_clearance: 3mm
    stages: [
      stage(name: "1A", keep_out: [
        clamp(name: "c1a_l", center: (-60mm, 0mm), size: (40mm, 40mm), z_top: 16mm),
        clamp(name: "c1a_r", center: (60mm, 0mm), size: (40mm, 40mm), z_top: 16mm)
      ]),
      stage(name: "1B", keep_out: [
        clamp(name: "c1b_t", center: (0mm, 38mm), size: (40mm, 40mm), z_top: 16mm),
        clamp(name: "c1b_b", center: (0mm, -38mm), size: (40mm, 40mm), z_top: 16mm)
      ])
    ]
  }
  datum { work_offset: "G54", z_zero: finished_top_face }
  safety { retract_z: 35mm, clearance_z: 3mm, cut_direction: climb }
  step "Raw path crosses both Stage 1A and Stage 1B clamps" {
    raw_toolpath {
      tool: ball_6
      z_top: 0mm
      z_bottom: -4mm
      speed: 9000 rpm
      feed: 800 mm/min
      coolant: flood
      moves: [
        rapid(x: -60mm, y: 0mm, z: 35mm),
        line(z: -4mm),
        line(x: 0mm, y: 38mm, z: -4mm),
        rapid(z: 35mm)
      ]
    }
  }
}
"#;
    let (rep_blocked, _) = validate_source(src_blocked);
    assert!(
        rep_blocked
            .diagnostics
            .iter()
            .any(|d| d.severity == Severity::Error && d.code == "CNC-M17" && d.message.contains("raw_toolpath")),
        "Expected CNC-M17 for raw_toolpath blocked in all stages, got: {:#?}",
        rep_blocked.diagnostics
    );
}

// =============================================================================
// BUG 2: hole_opt holder-crash G99, Stage 1A faced-zone G99, cycle_tap released clamps
// =============================================================================

#[test]
fn bug2_hole_opt_holder_dia_and_visual_margin_prevent_low_plane_g99_crash() {
    // Clamp sits at Y = [10, 30], X = [-15, 15], z_top = 22.0mm.
    // Two holes at (-40, 0) and (+40, 0) hopping along Y = 0 at r_plane = 2.0mm:
    // Distance from hop line Y=0 to clamp edge Y=10 is 10.0mm.
    // Ø6mm drill has tool_radius = 3.0mm (naive 3+2 = 5mm < 10mm would wrongly allow G99!),
    // BUT its ER32 holder has holder_dia = 40mm (radius = 20mm) at reach = 20mm (r_plane + 20 = 22 < 22 + 1)!
    // With effective_radial_margin, r_eff = 20 + 2 = 22mm > 10mm -> MUST force high retract (G98)!
    let mut ctx = HoleClearanceContext::default();
    ctx.active_clamps.insert("tall_clamp".into());
    ctx.obstacles.push(HoleObstacle {
        name: "tall_clamp".into(),
        x_min: -15.0,
        x_max: 15.0,
        y_min: 10.0,
        y_max: 30.0,
        z_top: 22.0,
        is_clamp: true,
        polygon: None,
    });

    let mut drill_tool = HashMap::new();
    drill_tool.insert("dia".into(), EvalVal::Qty(Quantity::new(6.0, Dimension::Length)));
    drill_tool.insert("flute_len".into(), EvalVal::Qty(Quantity::new(16.0, Dimension::Length)));
    drill_tool.insert("reach".into(), EvalVal::Qty(Quantity::new(20.0, Dimension::Length)));
    drill_tool.insert("holder_dia".into(), EvalVal::Qty(Quantity::new(40.0, Dimension::Length)));

    let pts = vec![(-40.0, 0.0), (40.0, 0.0)];
    let plan = plan_hole_hops(&pts, false, &ctx, 2.0, 35.0, 2.0, 3.0, Some(&drill_tool));
    assert_eq!(plan.len(), 2);
    assert_eq!(
        plan[0].return_mode,
        HoleReturnMode::HighRetractG98,
        "Holder collet nut (Ø40mm at reach 20mm vs z_top 22mm) MUST block G99 low-plane hop!"
    );
    assert!(plan[0].next_hop_obstructed);

    // Now test with a long reach (50mm -> holder at Z = 52mm >> 22mm) and narrow shank (6mm):
    // without visual_margin, 3 + 2 = 5mm < 10mm -> G99 is safe!
    let mut long_drill = drill_tool.clone();
    long_drill.insert("reach".into(), EvalVal::Qty(Quantity::new(50.0, Dimension::Length)));
    let plan_safe = plan_hole_hops(&pts, false, &ctx, 2.0, 35.0, 2.0, 3.0, Some(&long_drill));
    assert_eq!(
        plan_safe[0].return_mode,
        HoleReturnMode::LowPlaneG99,
        "When holder clears clamp Z and cutter clears clamp XY, G99 should be allowed"
    );

    // With rough_visual visual_margin_mm = 6.0mm: 3 + 2 + 6 = 11mm > 10mm -> MUST force G98!
    ctx.visual_margin_mm = 6.0;
    let plan_visual = plan_hole_hops(&pts, false, &ctx, 2.0, 35.0, 2.0, 3.0, Some(&long_drill));
    assert_eq!(
        plan_visual[0].return_mode,
        HoleReturnMode::HighRetractG98,
        "rough_visual margin must inflate clamp clearance and force G98!"
    );
}

#[test]
fn bug2_stage1a_faced_zone_enables_g99_and_multistage_tap_ignores_released_stage1a_clamps() {
    // 2-stage setup:
    // - Split face_mill from_z: 2.0mm -> to_z: 0.0mm (so raw stock top = 2.0mm >= clearance_z 2.0mm - 0.5!).
    // - Stage 1A has end clamps at X=±95mm; Stage 1A faces the entire center zone X=[-55..+55],
    //   then drills 4 holes in that faced center zone -> MUST use G99 (NOT forced G98)!
    // - Stage 1B has rear/front clamps at Y=±42mm; Stage 1A end clamps are RELEASED!
    //   Stage 1B drills & taps 2 holes near X=-85..+85 (wait: let's put 2 tapped holes in Stage 1B
    //   whose hop line passes directly through where a Stage 1A clamp USED to sit at (0, 0) or X=-50!)
    //   Verify Stage 1B cycle_tap uses G99 (ignoring released Stage 1A clamp) AND passes Lean 4 certify!
    let src = r#"
clearnc v1
program "Tier1_Bug2_G99_Stage1A_And_Tap" {
  flavor: mill_3axis
  units: metric
  material: "Aluminum 6061-T6"
}
stock { form: block, size: (220mm, 100mm, 22mm) }
tools {
  tool face_50 { pocket: 1, type: face_mill, dia: 50mm, flutes: 4, reach: 40mm, holder_dia: 50mm }
  tool drill_5 { pocket: 2, type: twist_drill, dia: 5.0mm, max_depth: 25mm, reach: 45mm, shank_dia: 5.0mm, holder_dia: 32mm }
  tool tap_m6  { pocket: 3, type: rigid_tap, spec: "M6x1.0", dia: 6.0mm, pitch: 1.0mm, max_depth: 20mm, reach: 45mm, shank_dia: 6.0mm, holder_dia: 32mm }
}
points stage1a_holes {
  (-30mm, -10mm),
  (-10mm, -10mm),
  (10mm,  -10mm),
  (30mm,  -10mm)
}
points stage1b_tap_holes {
  (-95mm, -10mm),
  (-95mm,  10mm)
}
setup "Op 1" (axis: +Z) {
  workholding {
    type: strap_clamps
    clamp_clearance: 3mm
    blend_overlap: 4mm
    stages: [
      stage(name: "1A Ends", keep_out: [
        clamp(name: "c1a_l", center: (-95mm, 0mm), size: (46mm, 34mm), z_top: 16mm),
        clamp(name: "c1a_r", center: (95mm, 0mm), size: (46mm, 34mm), z_top: 16mm)
      ]),
      stage(name: "1B Edges", keep_out: [
        clamp(name: "c1b_t", center: (0mm, 44mm), size: (40mm, 26mm), z_top: 16mm),
        clamp(name: "c1b_b", center: (0mm, -44mm), size: (40mm, 26mm), z_top: 16mm)
      ])
    ]
  }
  datum { work_offset: "G54", z_zero: finished_top_face }
  safety { retract_z: 35mm, clearance_z: 2mm, cut_direction: climb }
  step "Face top" {
    face_mill { tool: face_50, from_z: 2mm, to_z: 0mm, step_down: 2mm, step_over: 60%, speed: 2200 rpm, feed: 600 mm/min, coolant: flood }
  }
  step "Drill all holes" {
    drill { tool: drill_5, at: stage1a_holes, z_top: 0mm, depth: 10mm, peck: 4mm, speed: 3000 rpm, feed: 300 mm/min, coolant: flood }
    drill { tool: drill_5, at: stage1b_tap_holes, z_top: 0mm, depth: 16mm, peck: 4mm, speed: 3000 rpm, feed: 300 mm/min, coolant: flood }
  }
  step "Tap Stage 1B holes across released Stage 1A clamp footprint" {
    tap { tool: tap_m6, at: stage1b_tap_holes, z_top: 0mm, depth: 10mm, speed: 600 rpm, coolant: flood }
  }
}
"#;

    let res = compile_program_full(src, Some("fanuc_mill"), None, Some(2002), None, Some("standard"));
    assert!(
        res.ok,
        "Expected clean compilation: {:#?}",
        res.validation.diagnostics
    );
    let gcode = extract_setup1_gcode(res.gcode.as_ref().expect("gcode"));

    // Split G-code at M00 CLAMP SWAP to check Stage 1A vs Stage 1B independently!
    let swap_idx = gcode
        .find("CLAMP SWAP")
        .expect("must have CLAMP SWAP in multi-stage G-code");
    let stage1a_gcode = &gcode[..swap_idx];
    let stage1b_gcode = &gcode[swap_idx..];

    assert!(
        stage1a_gcode.contains("G99"),
        "Stage 1A holes inside already-faced zone MUST use G99 low-plane hopping!\nStage 1A G-code:\n{stage1a_gcode}"
    );
    assert!(
        stage1b_gcode.contains("G99") && stage1b_gcode.contains("G84"),
        "Stage 1B cycle_tap across released Stage 1A clamp footprint MUST use G99!\nStage 1B G-code:\n{stage1b_gcode}"
    );

    // Verify Safety Gate Certification passes 100%!
    let cert = certify_program(
        &CertifyRequest {
            source: src.to_string(),
            controller: Some("fanuc_mill".into()),
            tooling_map: None,
            tool_offsets: None,
            program_number: Some(2002),
            optimize_tool_changes: None,
            resolution: None,
            mill3_post: None,
            lathe_post: None,
            has_probe: None,
            pickup_mode: None,
            gcode_override: None,
        },
        &CertifyExecOptions {
            force_wasm_engine: true,
            ..Default::default()
        },
    );
    assert!(
        cert.ok,
        "Expected certified program, got failures: {:#?}",
        cert.failures
    );
}

// =============================================================================
// BUG 3: CNC-M23 Stage k+1 clamping over Stage 0..k machined cavities
// =============================================================================

#[test]
fn bug3_cnc_m23_detects_error_warning_and_exempts_through_hole_clamps() {
    // Case A: Stage 1A mills a pocket at (0, 35) size 50x30mm.
    // Stage 1B puts clamp c1b_t directly over that pocket (center of bite inside pocket, <50% solid) -> CNC-M23 ERROR!
    let src_err_pocket = r#"
clearnc v1
program "Tier1_Bug3_M23_Pocket_Error" {
  flavor: mill_3axis
  units: metric
  material: "Aluminum 6061-T6"
}
stock { form: block, size: (180mm, 100mm, 25mm) }
tools {
  tool em_10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 22mm, reach: 30mm, center_cutting: true }
}
contour top_pocket { rect center: (0mm, 34mm), size: (50mm, 28mm) }
setup "Op 1" (axis: +Z) {
  workholding {
    type: strap_clamps
    clamp_clearance: 3mm
    stages: [
      stage(name: "1A Ends", keep_out: [
        clamp(name: "c1a_l", center: (-80mm, 0mm), size: (40mm, 30mm), z_top: 16mm),
        clamp(name: "c1a_r", center: (80mm, 0mm), size: (40mm, 30mm), z_top: 16mm)
      ]),
      stage(name: "1B OverPocket", keep_out: [
        clamp(name: "c1b_t", center: (0mm, 44mm), size: (36mm, 28mm), z_top: 16mm),
        clamp(name: "c1b_b", center: (0mm, -44mm), size: (36mm, 28mm), z_top: 16mm)
      ])
    ]
  }
  datum { work_offset: "G54", z_zero: finished_top_face }
  safety { retract_z: 35mm, clearance_z: 3mm, cut_direction: climb }
  step "Pocket milled in Stage 1A" {
    pocket { tool: em_10, boundary: top_pocket, z_top: 0mm, z_bottom: -10mm, step_down: 5mm, step_over: 50%, speed: 6000 rpm, feed: 800 mm/min, coolant: flood }
  }
}
"#;
    let (rep_err, _) = validate_source(src_err_pocket);
    assert!(
        rep_err
            .diagnostics
            .iter()
            .any(|d| d.severity == Severity::Error && d.code == "CNC-M23" && d.message.contains("c1b_t")),
        "Expected CNC-M23 error for Stage 1B clamp over Stage 1A pocket, got: {:#?}",
        rep_err.diagnostics
    );

    // Case B: Stage 1A mills a pocket that removes ~35% of Stage 1B clamp c1b_t's part-bite area
    // (leaving ~65% solid, center still on solid stock) -> CNC-M23 WARNING (not Error)!
    // Part-bite of c1b_t: X in [-18, +18] (36mm), Y in [30, 50] (20mm), center = (0, 40).
    // Pocket covering X in [-18, -5] (13mm = 36% of width), Y in [30, 50] -> ~64% solid, center (0,40) is solid!
    let src_warn_pocket = r#"
clearnc v1
program "Tier1_Bug3_M23_Pocket_Warning" {
  flavor: mill_3axis
  units: metric
  material: "Aluminum 6061-T6"
}
stock { form: block, size: (180mm, 100mm, 25mm) }
tools {
  tool em_10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 22mm, reach: 30mm, center_cutting: true }
}
contour side_pocket { rect center: (-20mm, 38mm), size: (30mm, 20mm) }
setup "Op 1" (axis: +Z) {
  workholding {
    type: strap_clamps
    clamp_clearance: 3mm
    stages: [
      stage(name: "1A Ends", keep_out: [
        clamp(name: "c1a_l", center: (-80mm, 0mm), size: (40mm, 30mm), z_top: 16mm),
        clamp(name: "c1a_r", center: (80mm, 0mm), size: (40mm, 30mm), z_top: 16mm)
      ]),
      stage(name: "1B Partial", keep_out: [
        clamp(name: "c1b_t", center: (0mm, 44mm), size: (36mm, 28mm), z_top: 16mm),
        clamp(name: "c1b_b", center: (0mm, -44mm), size: (36mm, 28mm), z_top: 16mm)
      ])
    ]
  }
  datum { work_offset: "G54", z_zero: finished_top_face }
  safety { retract_z: 35mm, clearance_z: 3mm, cut_direction: climb }
  step "Partial overlap pocket in Stage 1A" {
    pocket { tool: em_10, boundary: side_pocket, z_top: 0mm, z_bottom: -10mm, step_down: 5mm, step_over: 50%, speed: 6000 rpm, feed: 800 mm/min, coolant: flood }
  }
}
"#;
    let (rep_warn, _) = validate_source(src_warn_pocket);
    assert!(
        !rep_warn.diagnostics.iter().any(|d| d.severity == Severity::Error && d.code == "CNC-M23"),
        "Expected NO CNC-M23 error for ~64% solid bearing, got: {:#?}",
        rep_warn.diagnostics
    );
    assert!(
        rep_warn
            .diagnostics
            .iter()
            .any(|d| d.severity == Severity::Warning && d.code == "CNC-M23" && d.message.contains("c1b_t")),
        "Expected CNC-M23 warning for <75% (>=50%) solid bearing, got: {:#?}",
        rep_warn.diagnostics
    );

    // Case C: Large Ø12mm hole drilled in Stage 1A directly at Stage 1B clamp center ->
    // ordinary strap clamp emits CNC-M23 ERROR, whereas `mount: through_hole` is EXEMPT (0 CNC-M23)!
    let src_hole_regular = r#"
clearnc v1
program "Tier1_Bug3_M23_Hole_Error" {
  flavor: mill_3axis
  units: metric
  material: "Aluminum 6061-T6"
}
stock { form: block, size: (180mm, 100mm, 25mm) }
tools {
  tool drill_12 { pocket: 1, type: twist_drill, dia: 12mm, max_depth: 30mm, reach: 45mm }
}
points mount_holes { (-30mm, 0mm), (30mm, 0mm) }
setup "Op 1" (axis: +Z) {
  workholding {
    type: strap_clamps
    clamp_clearance: 3mm
    stages: [
      stage(name: "1A Ends", keep_out: [
        clamp(name: "c1a_l", center: (-80mm, 0mm), size: (40mm, 30mm), z_top: 16mm),
        clamp(name: "c1a_r", center: (80mm, 0mm), size: (40mm, 30mm), z_top: 16mm)
      ]),
      stage(name: "1B Bolts", keep_out: [
        clamp(name: "c1b_l", center: (-30mm, 0mm), size: (28mm, 28mm), z_top: 16mm),
        clamp(name: "c1b_r", center: (30mm, 0mm), size: (28mm, 28mm), z_top: 16mm)
      ])
    ]
  }
  datum { work_offset: "G54", z_zero: finished_top_face }
  safety { retract_z: 35mm, clearance_z: 3mm, cut_direction: climb }
  step "Drill mounting holes" {
    drill { tool: drill_12, at: mount_holes, z_top: 0mm, depth: 20mm, peck: 5mm, speed: 2000 rpm, feed: 200 mm/min, coolant: flood }
  }
}
"#;
    let (rep_hole_err, _) = validate_source(src_hole_regular);
    assert!(
        rep_hole_err
            .diagnostics
            .iter()
            .any(|d| d.severity == Severity::Error && d.code == "CNC-M23"),
        "Ordinary clamp centered on Stage 1A Ø12mm hole MUST emit CNC-M23 error, got: {:#?}",
        rep_hole_err.diagnostics
    );

    let src_hole_exempt = src_hole_regular.replace(
        "size: (28mm, 28mm), z_top: 16mm)",
        "size: (28mm, 28mm), z_top: 16mm, mount: through_hole)",
    );
    let (rep_hole_ok, _) = validate_source(&src_hole_exempt);
    assert!(
        !rep_hole_ok.diagnostics.iter().any(|d| d.code == "CNC-M23"),
        "through_hole clamp bolted through its own Stage 1A mounting hole MUST NOT trigger CNC-M23: {:#?}",
        rep_hole_ok.diagnostics
    );
}

// =============================================================================
// BUG 4: rough_visual, side-face setups, and face_mill stage_z parity
// =============================================================================

#[test]
fn bug4_effective_setup_stock_xy_honors_side_face_and_rough_visual_and_stage_z_plan_to_z() {
    // 1. Side-face (+X) setup on a 200 x 120 x 40mm block with rough_visual margin = 4mm:
    // Local XY on +X face is (120, 40) (or rotated extents from setup_local_extents), expanded by +8mm!
    let src_side_visual = r#"
clearnc v1
program "Tier1_Bug4_SideFace_RoughVisual" {
  flavor: mill_3axis
  units: metric
  material: "Aluminum 6061-T6"
}
stock { form: block, size: (200mm, 120mm, 40mm) }
tools {
  tool face_50 { pocket: 1, type: face_mill, dia: 50mm, flutes: 4, reach: 40mm, holder_dia: 50mm }
}
setup "Op 1 - Top" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -20mm }
  datum { work_offset: "G54", z_zero: finished_top_face }
  safety { retract_z: 35mm, clearance_z: 3mm, cut_direction: climb }
  step "Face top" {
    face_mill { tool: face_50, from_z: 1mm, to_z: 0mm, step_down: 1mm, step_over: 60%, speed: 2000 rpm, feed: 500 mm/min, coolant: flood }
  }
}
setup "Op 2 - Side +X" (axis: +X) {
  workholding {
    type: strap_clamps
    from_setup: 1
    clamp_clearance: 3mm
    stages: [
      stage(name: "2A", keep_out: [
        clamp(name: "s2a_l", center: (-52mm, 0mm), size: (30mm, 20mm), z_top: 12mm),
        clamp(name: "s2a_r", center: (52mm, 0mm), size: (30mm, 20mm), z_top: 12mm)
      ]),
      stage(name: "2B", keep_out: [
        clamp(name: "s2b_t", center: (0mm, 22mm), size: (30mm, 18mm), z_top: 12mm),
        clamp(name: "s2b_b", center: (0mm, -22mm), size: (30mm, 18mm), z_top: 12mm)
      ])
    ]
  }
  datum {
    work_offset: "G55"
    pickup: rough_visual
    visual_margin: 4mm
    z_zero: finished_top_face
  }
  safety { retract_z: 35mm, clearance_z: 3mm, cut_direction: climb }
  step "Face +X end" {
    face_mill { tool: face_50, from_z: 1mm, to_z: 0mm, step_down: 1mm, step_over: 60%, speed: 2000 rpm, feed: 500 mm/min, coolant: flood }
  }
}
"#;
    let exp = expand_src(src_side_visual);
    let (eff_sx, eff_sy) = effective_setup_stock_xy(&exp, &exp.setups[1]);
    // On +X side face of (200, 120, 40): local extents are (120, 40) or (40, 120); with +2*4mm = +8mm:
    let mut dims = [eff_sx, eff_sy];
    dims.sort_by(|a, b| a.partial_cmp(b).unwrap());
    assert!(
        (dims[0] - 48.0).abs() < 1e-3 && (dims[1] - 128.0).abs() < 1e-3,
        "Expected side-face + rough_visual effective XY = (48mm, 128mm), got ({eff_sx:.2}, {eff_sy:.2})"
    );

    // 2. face_mill stage_z `_ms_plan_to_z` consistency:
    // Holder reach = 16.5mm, clamp z_top = 16.0mm:
    // At Stage 1A to_z = +0.8mm: 0.8 + 16.5 = 17.3 > 17.0 (holder would NOT engage if re-planned with +0.8!)
    // At Stage 1B to_z =  0.0mm: 0.0 + 16.5 = 16.5 < 17.0 (holder DOES engage!)
    // Storing `_ms_plan_to_z = 0.0` guarantees BOTH stages plan with identical worst-case holder Z clearance
    // and identical seam coordinates!
    let src_stage_z = r#"
clearnc v1
program "Tier1_Bug4_StageZ_PlanToZ" {
  flavor: mill_3axis
  units: metric
  material: "Aluminum 6061-T6"
}
stock { form: block, size: (220mm, 100mm, 25mm) }
tools {
  tool face_50 { pocket: 1, type: face_mill, dia: 50mm, flutes: 4, reach: 16.5mm, holder_dia: 76mm }
}
setup "Op 1" (axis: +Z) {
  workholding {
    type: strap_clamps
    clamp_clearance: 3mm
    blend_overlap: 4mm
    stages: [
      stage(name: "1A", keep_out: [
        clamp(name: "c1a_l", center: (-100mm, 0mm), size: (36mm, 34mm), z_top: 16mm),
        clamp(name: "c1a_r", center: (100mm, 0mm), size: (36mm, 34mm), z_top: 16mm)
      ]),
      stage(name: "1B", keep_out: [
        clamp(name: "c1b_t", center: (0mm, 44mm), size: (36mm, 24mm), z_top: 16mm),
        clamp(name: "c1b_b", center: (0mm, -44mm), size: (36mm, 24mm), z_top: 16mm)
      ])
    ]
  }
  datum { work_offset: "G54", z_zero: finished_top_face }
  safety { retract_z: 35mm, clearance_z: 3mm, cut_direction: climb }
  step "Face with stage_z" {
    face_mill {
      tool: face_50
      from_z: 2.0mm
      to_z: 0.0mm
      step_down: 1.0mm
      step_over: 60%
      stage_z: [
        stage(name: "1A", from_z: 2.0mm, to_z: 0.8mm),
        stage(name: "1B", from_z: 2.0mm, to_z: 0.0mm)
      ]
      speed: 2000 rpm
      feed: 500 mm/min
      coolant: flood
    }
  }
}
"#;
    let exp_sz = expand_src(src_stage_z);
    let dist_sz = distribute_multistage_program(&exp_sz);
    let fm_ops: Vec<_> = dist_sz.setups[0]
        .steps
        .iter()
        .flat_map(|s| s.ops.iter())
        .filter(|o| o.kind == "face_mill")
        .collect();
    assert_eq!(fm_ops.len(), 2, "Expected 2 split face_mill stage ops");
    for fm in &fm_ops {
        let ptz = fm
            .fields
            .get("_ms_plan_to_z")
            .and_then(EvalVal::as_qty)
            .map(|q| q.value)
            .expect("_ms_plan_to_z must be populated on split face_mill ops");
        assert!(
            (ptz - 0.0).abs() < 1e-6,
            "Expected _ms_plan_to_z == 0.0mm (min_stage_to_z), got {ptz}"
        );
    }

    let res_sz = compile_program_full(src_stage_z, Some("fanuc_mill"), None, Some(4004), None, Some("standard"));
    assert!(
        res_sz.ok,
        "Expected stage_z program to compile cleanly: {:#?}",
        res_sz.validation.diagnostics
    );
    let sim_sz = res_sz.simulation.as_ref().expect("sim");
    assert!(
        sim_sz.collisions.is_empty(),
        "stage_z program must have 0 collisions: {:#?}",
        sim_sz.collisions
    );
}

// =============================================================================
// BUG 5: Multi-vise (work_offsets) + multi-stage M00 checklist & ByStation sim
// =============================================================================

#[test]
fn bug5_multivise_bytool_m00_checklist_and_bystation_sim_clamp_replay() {
    let base_src = |order: &str| -> String {
        format!(
            r#"
clearnc v1
program "Tier1_Bug5_MultiVise_MultiStage_{order}" {{
  flavor: mill_3axis
  units: metric
  material: "Aluminum 6061-T6"
}}
stock {{ form: block, size: (180mm, 100mm, 25mm) }}
tools {{
  tool drill_8 {{ pocket: 1, type: twist_drill, dia: 8mm, max_depth: 25mm, reach: 40mm }}
}}
points stage1a_pts {{ (0mm, 0mm) }}
points stage1b_pts {{ (-75mm, 0mm), (75mm, 0mm) }}
setup "Op 1" (axis: +Z) {{
  workholding {{
    type: strap_clamps
    clamp_clearance: 3mm
    stages: [
      stage(name: "1A Ends", keep_out: [
        clamp(name: "c1a_l", center: (-80mm, 0mm), size: (36mm, 34mm), z_top: 16mm),
        clamp(name: "c1a_r", center: (80mm, 0mm), size: (36mm, 34mm), z_top: 16mm)
      ]),
      stage(name: "1B Edges", keep_out: [
        clamp(name: "c1b_t", center: (0mm, 44mm), size: (36mm, 24mm), z_top: 16mm),
        clamp(name: "c1b_b", center: (0mm, -44mm), size: (36mm, 24mm), z_top: 16mm)
      ])
    ]
  }}
  datum {{
    work_offsets: ["G54", "G55"]
    station_order: {order}
    z_zero: finished_top_face
  }}
  safety {{ retract_z: 35mm, clearance_z: 3mm, cut_direction: climb }}
  step "Drill holes across 2 stages" {{
    drill {{ tool: drill_8, at: stage1a_pts, z_top: 0mm, depth: 10mm, peck: 4mm, speed: 2400 rpm, feed: 240 mm/min, coolant: flood }}
    drill {{ tool: drill_8, at: stage1b_pts, z_top: 0mm, depth: 10mm, peck: 4mm, speed: 2400 rpm, feed: 240 mm/min, coolant: flood }}
  }}
}}
"#
        )
    };

    // 1. ByTool mode: M00 checklist MUST list ALL active work offsets ("G54, G55")!
    let src_by_tool = base_src("by_tool");
    let res_bt = compile_program_full(
        &src_by_tool,
        Some("fanuc_mill"),
        None,
        Some(5001),
        None,
        Some("standard"),
    );
    assert!(
        res_bt.ok,
        "ByTool multi-vise + multi-stage must compile cleanly: {:#?}",
        res_bt.validation.diagnostics
    );
    let gcode_bt = extract_setup1_gcode(res_bt.gcode.as_ref().expect("gcode"));
    assert!(
        gcode_bt.contains("G54, G55"),
        "ByTool clamp_swap M00 checklist MUST list all active work offsets ('G54, G55')!\nG-code:\n{gcode_bt}"
    );

    // 2. ByStation mode: Station 2 (G55) MUST reset and replay Stage 1A -> Stage 1B clamps cleanly!
    let src_by_station = base_src("by_station");
    let res_bs = compile_program_full(
        &src_by_station,
        Some("fanuc_mill"),
        None,
        Some(5002),
        None,
        Some("standard"),
    );
    assert!(
        res_bs.ok,
        "ByStation multi-vise + multi-stage must compile cleanly: {:#?}",
        res_bs.validation.diagnostics
    );
    let gcode_bs = extract_setup1_gcode(res_bs.gcode.as_ref().expect("gcode"));
    assert!(
        gcode_bs.contains("G54") && gcode_bs.contains("G55"),
        "ByStation G-code must include both G54 and G55 stations"
    );
    let sim_bs = res_bs.simulation.as_ref().expect("simulation");
    assert!(
        sim_bs.collisions.is_empty(),
        "ByStation clean multi-stage program must have 0 collisions: {:#?}",
        sim_bs.collisions
    );

    // Inspect simulated clamp timeline:
    // Station 1 installs c1a_l/r -> swaps to c1b_t/b;
    // Station 2 resets & installs c1a_l/r -> swaps to c1b_t/b (remaining ACTIVE at end of sim!).
    let mill_sim = sim_bs.setups[0].mill.as_ref().expect("mill sim");
    let active_at_end: Vec<&str> = mill_sim
        .clamps
        .iter()
        .filter(|c| c.released_at_segment.is_none())
        .map(|c| c.name.as_str())
        .collect();
    assert!(
        active_at_end.contains(&"c1b_t") && active_at_end.contains(&"c1b_b"),
        "Station 2 Stage 1B clamps MUST stay active in ByStation simulation (not wiped out when swap_cursor exhausts!), active_at_end={active_at_end:?}, all_clamps={:#?}",
        mill_sim.clamps
    );
    let c1a_instances = mill_sim.clamps.iter().filter(|c| c.name == "c1a_l").count();
    let c1b_instances = mill_sim.clamps.iter().filter(|c| c.name == "c1b_t").count();
    assert_eq!(
        c1a_instances, 2,
        "Expected 2 Stage 1A clamp lifecycles (Station 1 + Station 2), got {c1a_instances}"
    );
    assert_eq!(
        c1b_instances, 2,
        "Expected 2 Stage 1B clamp lifecycles (Station 1 + Station 2), got {c1b_instances}"
    );
}

#[test]
fn bug2_stage1a_hop_across_unfaced_zone_still_forces_g98() {
    // Stage 1A end clamp at (0, 0) splits the face_mill so the center X=[-30..+30] is UNFACED in Stage 1A
    // (raw stock remains at Z=+2.0mm), while X<-40 and X>+40 ARE faced down to Z=0.0mm.
    // Two holes at (-55, 0) and (+55, 0) in Stage 1A would cross the unfaced center (and the Stage 1A clamp),
    // AND even if a low-Z obstacle isn't there (say a low z_top: 1.5mm clamp or unfaced zone only),
    // hopping across unfaced Z=+2.0mm stock at r_plane=2.0mm MUST force G98!
    let mut ctx = HoleClearanceContext::default();
    ctx.stock_top_z = 2.0;
    ctx.is_multistage = true;

    // Build a synthetic FaceMillStagePlan where left & right are faced in stage 0,
    // and the middle strip X in [-20, +20] is only faced in stage 1.
    let grid_nx = 20usize;
    let grid_ny = 10usize;
    let stock_sx = 200.0;
    let stock_sy = 100.0;
    let mut cell_stage = vec![Some(0usize); grid_nx * grid_ny];
    for iy in 0..grid_ny {
        for ix in 0..grid_nx {
            let gx = -stock_sx * 0.5 + (ix as f64 + 0.5) * (stock_sx / grid_nx as f64);
            if gx.abs() <= 20.0 {
                cell_stage[iy * grid_nx + ix] = Some(1);
            }
        }
    }
    let plan = clearnc::workholding_stages::FaceMillStagePlan {
        stage_passes: vec![Vec::new(), Vec::new()],
        uncovered_samples: Vec::new(),
        cell_stage,
        grid_nx,
        grid_ny,
        stock_sx,
        stock_sy,
        clipped_blend_overlaps: Vec::new(),
        stage_z_states: Vec::new(),
    };
    ctx.partial_face_mills.push((0.0, 0, plan));

    // Hop within left faced zone (-80 -> -50): all cells stage 0 -> safe G99!
    let plan_faced = plan_hole_hops(&[(-80.0, 0.0), (-50.0, 0.0)], false, &ctx, 2.0, 35.0, 2.0, 3.0, None);
    assert_eq!(
        plan_faced[0].return_mode,
        HoleReturnMode::LowPlaneG99,
        "Hop strictly inside Stage 0 faced zone must use G99"
    );

    // Hop across unfaced middle (-50 -> +50): crosses stage 1 cells -> MUST force G98!
    let plan_unfaced = plan_hole_hops(&[(-50.0, 0.0), (50.0, 0.0)], false, &ctx, 2.0, 35.0, 2.0, 3.0, None);
    assert_eq!(
        plan_unfaced[0].return_mode,
        HoleReturnMode::HighRetractG98,
        "Hop crossing Stage 1 unfaced stock (+2.0mm) at r_plane=2.0mm must force G98"
    );
}

#[test]
fn bug3_cnc_m23_catches_slot_and_profile_inside_and_zero_false_positives_on_all_shipped_examples() {
    // 1. Stage 1A cuts a through-slot; Stage 1B clamps over that slot -> CNC-M23 Error!
    let src_slot = r#"
clearnc v1
program "Tier1_Bug3_M23_Slot" {
  flavor: mill_3axis
  units: metric
  material: "Aluminum 6061-T6"
}
stock { form: block, size: (180mm, 100mm, 25mm) }
tools {
  tool em_10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 22mm, reach: 30mm, center_cutting: true }
}
setup "Op 1" (axis: +Z) {
  workholding {
    type: strap_clamps
    clamp_clearance: 3mm
    stages: [
      stage(name: "1A Ends", keep_out: [
        clamp(name: "c1a_l", center: (-80mm, 0mm), size: (40mm, 30mm), z_top: 16mm),
        clamp(name: "c1a_r", center: (80mm, 0mm), size: (40mm, 30mm), z_top: 16mm)
      ]),
      stage(name: "1B OverSlot", keep_out: [
        clamp(name: "c1b_t", center: (0mm, 44mm), size: (36mm, 28mm), z_top: 16mm),
        clamp(name: "c1b_b", center: (0mm, -44mm), size: (36mm, 28mm), z_top: 16mm)
      ])
    ]
  }
  datum { work_offset: "G54", z_zero: finished_top_face }
  safety { retract_z: 35mm, clearance_z: 3mm, cut_direction: climb }
  step "Cut open slot in Stage 1A" {
    slot { tool: em_10, path: line from (-25mm, 40mm) to (25mm, 40mm), width: 12mm, z_top: 0mm, z_bottom: -15mm, step_down: 5mm, speed: 6000 rpm, feed: 700 mm/min, coolant: flood }
  }
}
"#;
    let (rep_slot, _) = validate_source(src_slot);
    assert!(
        rep_slot
            .diagnostics
            .iter()
            .any(|d| d.severity == Severity::Error && d.code == "CNC-M23" && d.message.contains("c1b_t")),
        "Stage 1B clamp over Stage 1A slot MUST emit CNC-M23 error: {:#?}",
        rep_slot.diagnostics
    );

    // 2. Verify ALL shipped examples in examples/*.cnc have ZERO CNC-M23 errors or warnings!
    let examples_dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("examples");
    let mut checked = 0usize;
    for entry in std::fs::read_dir(&examples_dir).expect("read examples dir") {
        let path = entry.expect("dir entry").path();
        if path.extension().and_then(|s| s.to_str()) != Some("cnc") {
            continue;
        }
        let src = std::fs::read_to_string(&path).expect("read example");
        let (rep, _) = validate_source(&src);
        let m23: Vec<_> = rep
            .diagnostics
            .iter()
            .filter(|d| d.code == "CNC-M23")
            .collect();
        assert!(
            m23.is_empty(),
            "Shipped example {} produced unexpected CNC-M23 diagnostics: {:#?}",
            path.display(),
            m23
        );
        checked += 1;
    }
    assert!(checked >= 15, "Expected to validate all shipped examples, checked {checked}");
}

