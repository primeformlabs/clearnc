use std::collections::HashMap;
use std::f64::consts::TAU;

use clearnc::motion::{estimate_arc_length_mm, estimate_move_seconds, MotionPlan, Move, SetupMotion};
use clearnc::compile_program_full;
use serde_json::json;

#[test]
fn cycle_time_estimator_computes_true_360_circle_and_helical_arc_lengths() {
    // 1. Full 360-degree 2D circle (start XY == end XY, R = 10mm)
    let full_circle = Move {
        kind: "arc_ccw".into(),
        x: Some(10.0),
        y: Some(0.0),
        z: Some(-5.0),
        i: Some(-10.0),
        j: Some(0.0),
        feed: Some(600.0),
        ..Default::default()
    };
    let len_2d = estimate_arc_length_mm(&full_circle, 10.0, 0.0, -5.0, 10.0, 0.0, -5.0);
    let expected_2d = TAU * 10.0;
    assert!(
        (len_2d - expected_2d).abs() < 1e-4,
        "Expected full 360° circle length {expected_2d:.4}, got {len_2d:.4}"
    );

    // 2. Full 360-degree helical turn (R = 0.7mm, dz = -0.107mm)
    let helix = Move {
        kind: "arc_ccw".into(),
        x: Some(0.7),
        y: Some(0.0),
        z: Some(-0.107),
        i: Some(-0.7),
        j: Some(0.0),
        feed: Some(92.0),
        ..Default::default()
    };
    let len_helix = estimate_arc_length_mm(&helix, 0.7, 0.0, 0.0, 0.7, 0.0, -0.107);
    let expected_helix = (TAU * 0.7).hypot(0.107);
    assert!(
        (len_helix - expected_helix).abs() < 1e-4,
        "Expected 360° helix length {expected_helix:.4}, got {len_helix:.4}"
    );
    assert!(
        len_helix > 40.0 * 0.107,
        "Helix arc length must not collapse to chord dz"
    );

    // 3. Plan estimate_cycle_seconds uses true helical arc length
    let plan = MotionPlan {
        program_name: "HelixTime".into(),
        flavor: "mill_3axis".into(),
        material: "SUS304".into(),
        tools_used: vec!["em_6".into()],
        tools_declared: vec!["em_6".into()],
        tool_declared_slots: HashMap::new(),
        setups: vec![SetupMotion {
            index: 1,
            title: "Op 1".into(),
            orientation: "+Z".into(),
            work_offset: "G54".into(),
            work_offsets: Vec::new(),
            station_order: None,
            g52_shift: None,
            datum_comments: Vec::new(),
            soft_jaw: None,
            flipped: false,
            setup_pause: None,
            engagement_opt: None,
            moves: vec![
                Move {
                    kind: "rapid".into(),
                    x: Some(0.7),
                    y: Some(0.0),
                    z: Some(0.0),
                    ..Default::default()
                },
                helix,
            ],
        }],
    };
    let secs = plan.estimate_cycle_seconds(15000.0, 6.0);
    let expected_helix_s = (expected_helix / 92.0) * 60.0;
    assert!(
        secs >= expected_helix_s,
        "Plan cycle time {secs:.2}s must include full helical turn ({expected_helix_s:.2}s)"
    );
}

#[test]
fn cycle_time_estimator_models_drill_rapid_retract_vs_tap_feed_retract() {
    // Deep drill: R=2.0, Z=-20.0 (cut_depth=22mm) at F=60 mm/min (1 mm/s) -> 22s feed + tiny rapid retract
    let drill_mv = Move {
        kind: "cycle_drill".into(),
        x: Some(0.0),
        y: Some(0.0),
        z: Some(-20.0),
        feed: Some(60.0),
        meta: json!({
            "r_plane_mm": 2.0,
            "z_bottom_mm": -20.0,
            "depth_mm": 20.0,
            "retract_z_mm": 35.0,
            "return_plane": "G98"
        }),
        ..Default::default()
    };
    let (drill_s, _, _, drill_end_z) =
        estimate_move_seconds(&drill_mv, 0.0, 0.0, 35.0, 60.0, 1000.0, 15000.0, 6.0);
    assert!(
        drill_s > 22.0 && drill_s < 23.0,
        "Expected ~22.35s (22s feed + rapid retract), got {drill_s:.2}s (must not charge 2*d/F = 40s!)"
    );
    assert!((drill_end_z - 35.0).abs() < 1e-6);

    // Peck drill G83: adds rapid peck retracts but still cuts total 22mm once at F=60 -> ~23s, NOT 40s
    let peck_mv = Move {
        kind: "cycle_peck".into(),
        x: Some(0.0),
        y: Some(0.0),
        z: Some(-20.0),
        feed: Some(60.0),
        meta: json!({
            "r_plane_mm": 2.0,
            "z_bottom_mm": -20.0,
            "depth_mm": 20.0,
            "peck_mm": 4.0,
            "retract_z_mm": 35.0,
            "return_plane": "G98"
        }),
        ..Default::default()
    };
    let (peck_s, _, _, _) =
        estimate_move_seconds(&peck_mv, 0.0, 0.0, 35.0, 60.0, 1000.0, 15000.0, 6.0);
    assert!(
        peck_s > drill_s && peck_s < 25.0,
        "Expected peck G83 slightly above single drill ({drill_s:.2}s) and << 40s, got {peck_s:.2}s"
    );

    // Rigid tap: MUST feed BOTH down and up (~44s for 22mm @ 60 mm/min)
    let tap_mv = Move {
        kind: "cycle_tap".into(),
        x: Some(0.0),
        y: Some(0.0),
        z: Some(-20.0),
        feed: Some(60.0),
        meta: json!({
            "r_plane_mm": 2.0,
            "z_bottom_mm": -20.0,
            "depth_mm": 20.0,
            "retract_z_mm": 35.0,
            "return_plane": "G98"
        }),
        ..Default::default()
    };
    let (tap_s, _, _, _) =
        estimate_move_seconds(&tap_mv, 0.0, 0.0, 35.0, 60.0, 1000.0, 15000.0, 6.0);
    assert!(
        tap_s > 44.0 && tap_s < 46.0,
        "Expected rigid tap ~44.3s (2*22mm feed + rapids), got {tap_s:.2}s"
    );
}

#[test]
fn predrilled_open_pilot_skips_redundant_solid_helix_in_pocket_with_zero_crashes() {
    let src = r#"clearnc v1
program "Pilot_Pocket_Direct_Entry" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304"
}
stock { form: block, size: (100mm, 80mm, 20mm) }
tools {
  tool drill_65 { pocket: 1, type: twist_drill,   dia: 6.5mm, max_depth: 30mm, reach: 40mm, depth_ref: full_dia, material: hss_co }
  tool em_6     { pocket: 2, type: flat_end_mill, dia: 6.0mm, flutes: 3, flute_len: 16mm, reach: 20mm, center_cutting: true, material: coated_carbide }
}
points hole_pt { (0mm, 0mm) }
contour dowel_8 { circle center: (0mm, 0mm), dia: 8.0mm }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_height: 8mm, parallels_top_z: -20mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 2.0mm, cut_direction: climb }
  step "Pilot & Pocket" {
    drill  { tool: drill_65, at: hole_pt, z_top: 0mm, depth: 10.5mm, depth_ref: full_dia, peck: 2.5mm, speed: 880 rpm, feed: 75 mm/min, coolant: flood }
    pocket { tool: em_6, boundary: dowel_8, z_top: 0mm, z_bottom: -10.0mm, step_down: 1.0mm, step_over: 35%, entry: helix(dia: 1.4mm, ramp: 1.5deg), leave_wall: 0.15mm, comp_mode: cam, speed: 4500 rpm, feed: 450 mm/min, coolant: flood }
  }
}
"#;
    let res = compile_program_full(
        src,
        Some("mitsubishi_m80"),
        None,
        None,
        Some(true),
        Some("standard"),
    );
    assert!(res.ok, "Compile failed:\n{}", res.validation.format_human());
    let sim = res.simulation.as_ref().expect("sim");
    assert_eq!(sim.collision_count, 0);
    let gv = res.gcode_verification.as_ref().expect("gv");
    assert!(gv.ok, "gv failed: {:?}", gv.issues);
    assert_eq!(gv.sim_collisions_total, 0);
    assert_eq!(gv.part_gouges_total, 0);

    // Because Ø6.5mm pilot > Ø6.0mm cutter covers Z0..-10mm, pocket must NOT burn dozens of helical arc turns!
    let plan = res.motion_plan.as_ref().expect("plan");
    let pocket_helical_turns = plan.setups[0]
        .moves
        .iter()
        .filter(|m| m.op_kind == "pocket" && matches!(m.kind.as_str(), "arc_cw" | "arc_ccw"))
        .count();
    // 10 Z-levels -> 1 circular cut per level (10 arcs) instead of 10 * 14 = 140+ helical turns!
    assert!(
        pocket_helical_turns <= 25,
        "Expected direct open-pilot drop with <= 25 pocket arcs, got {pocket_helical_turns}"
    );
}

#[test]
fn multistage_face_and_outer_profile_optimizations_verify_cleanly_with_zero_crashes() {
    let src = std::fs::read_to_string(
        std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("examples")
            .join("mocha01_bedplate_multistage_mill3.cnc"),
    )
    .expect("read MOCHA-01 example");
    let res = compile_program_full(
        &src,
        Some("mitsubishi_m80"),
        None,
        None,
        Some(true),
        Some("high"),
    );
    assert!(res.ok, "MOCHA-01 failed:\n{}", res.validation.format_human());
    let sim = res.simulation.as_ref().expect("sim");
    assert_eq!(sim.collision_count, 0, "MOCHA-01 collisions: {:?}", sim.collisions);
    let gv = res.gcode_verification.as_ref().expect("gv");
    assert!(gv.ok, "MOCHA-01 gv failed: {:?}", gv.issues);
    assert_eq!(gv.sim_collisions_total, 0);
    assert_eq!(gv.part_gouges_total, 0);
    assert!(gv.compare.as_ref().is_some_and(|c| c.matched));
}
