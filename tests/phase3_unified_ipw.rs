//! Phase 3 Integration Tests:
//! 1. Unified Live 2.5D IPW (`LiveIpw25D`) heightfield + analytical ledger tracking across
//!    `face_mill` -> `pocket` -> `profile_outside` -> `drill` -> multi-stage recovery.
//! 2. `stock_top_z(x, y)` & `region_stock_top_z(...)` over cleared pockets, faced surfaces,
//!    and uncut trimmed face rims.
//! 3. Setup-level engagement-aware feed modulation (`modulate_engagement_feeds`):
//!    full-slot / internal-corner deceleration AND light-`ae` radial chip-thinning (RCT) boost
//!    capped by both `1.5x` and `max_feed`.
//! 4. Sim/Verify fast-path integrity & zero-weakening defect-injection regression tests.

use std::path::PathBuf;

use clearnc::compiler_mill3::setup_opt::modulate_engagement_feeds;
use clearnc::compiler_mill3::{compile_mill3_with_ipw, PickupMode};
use clearnc::gcode_verify::verify_mill_gcode;
use clearnc::ipw25d::{LiveIpw25D, IPW_MAX_CELLS};
use clearnc::motion::Move;
use clearnc::simulate::SimResolution;
use clearnc::{compile_program_full, validate_source, CompiledGcode};

fn read_example(name: &str) -> String {
    let p = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("examples")
        .join(name);
    std::fs::read_to_string(&p).unwrap_or_else(|e| panic!("failed to read {}: {e}", p.display()))
}

#[test]
fn unified_ipw_tracks_face_pocket_profile_drill_and_stage_recovery() {
    let src = r#"
clearnc v1

program "phase3_ipw_chain" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
}

stock {
  form: block
  size: (160mm, 120mm, 25mm)
}

tools {
  tool face_50 { type: face_mill,     dia: 50mm, flutes: 5, reach: 30mm, max_step_over: 75% }
  tool em_10   { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 35mm, center_cutting: true }
  tool drill_6 { type: twist_drill,   dia: 6mm,  flutes: 2, max_depth: 30mm, angle: 118deg }
}

contour outer_part {
  rect center: (0mm, 0mm), size: (110mm, 80mm), corner_rad: 5mm
}

contour center_pkt {
  rect center: (0mm, 0mm), size: (50mm, 34mm), corner_rad: 6mm
}

setup "Op 1 Top" (axis: +Z) {
  workholding {
    type: vise
    grip_z: 5mm
    jaw_top_z: -18mm
  }
  datum {
    x_zero: stock_center
    y_zero: stock_center
    z_zero: finished_top_face
  }
  safety {
    retract_z: 25mm
    clearance_z: 2mm
    cut_direction: climb
  }

  step "Face top" {
    face_mill { tool: face_50, from_z: 1.5mm, to_z: 0mm, step_down: 1.5mm, step_over: 65%, speed: 3500 rpm, feed: 1200 mm/min, coolant: flood }
  }
  step "Pocket cavity" {
    pocket { tool: em_10, boundary: center_pkt, z_top: 0mm, z_bottom: -10mm, step_down: 5mm, step_over: 40%, entry: helix(dia: 6mm, ramp: 3deg), speed: 6000 rpm, feed: 1000 mm/min, coolant: flood }
  }
  step "Outer profile" {
    profile_outside { tool: em_10, contour: outer_part, z_top: 0mm, z_bottom: -12mm, step_down: 6mm, leave_wall: 0mm, speed: 6000 rpm, feed: 900 mm/min, coolant: flood }
  }
  step "Drill mounting hole" {
    drill { tool: drill_6, at: [(40mm, 0mm)], z_top: 0mm, depth: 18mm, peck: 6mm, speed: 5000 rpm, feed: 450 mm/min, coolant: flood }
  }
}
"#;

    let (report, exp_opt) = validate_source(src);
    assert!(report.ok(), "validation failed:\n{}", report.format_human());
    let exp = exp_opt.expect("expanded program");
    let (plan, ipws) = compile_mill3_with_ipw(&exp, PickupMode::Manual);
    assert_eq!(plan.setups.len(), 1);
    assert_eq!(ipws.len(), 1);

    let mut ipw = ipws.into_iter().next().unwrap();
    assert!(ipw.cell_count() <= IPW_MAX_CELLS);
    assert!(ipw.carved_cell_count() > 0, "expected carved cells in LiveIpw25D");

    // 1. Faced flat land outside pocket & inside outer_part should be lowered from 1.5mm to ~0.0mm
    let land_z = ipw.stock_top_z(-40.0, 25.0);
    assert!(
        land_z <= 0.05 && land_z >= -0.05,
        "expected faced land at Z~0.0mm, got {land_z}"
    );

    // 2. Interior of center_pkt must be lowered to ~-10.0mm and open air at Z=-5.0mm
    let pkt_z = ipw.stock_top_z(0.0, 0.0);
    assert!(
        (pkt_z - (-10.0)).abs() <= 0.05,
        "expected pocket center at Z~-10.0mm, got {pkt_z}"
    );
    let pkt_region_z = ipw.region_stock_top_z(-15.0, 15.0, -8.0, 8.0);
    assert!(
        (pkt_region_z - (-10.0)).abs() <= 0.05,
        "expected pocket region max Z~-10.0mm, got {pkt_region_z}"
    );
    assert!(ipw.is_open_air_at(0.0, 0.0, -5.0));
    assert!(!ipw.is_open_air_at(0.0, 0.0, -11.5));

    // 3. Exterior cleared channel around outer_part (x = 60mm, just outside half-width 55mm)
    //    must be lowered to ~-12.0mm and analytical ledger must record outer_part cleared.
    let ext_z = ipw.stock_top_z(60.0, 0.0);
    assert!(
        (ext_z - (-12.0)).abs() <= 0.05,
        "expected outer profile channel at Z~-12.0mm, got {ext_z}"
    );
    assert_eq!(
        ipw.min_outer_profile_cleared_lw("outer_part", None, 0.0, -12.0),
        Some(0.0)
    );

    // 4. Drilled hole at (40, 0) must reach Z=-18.0mm and be tracked in RestStock2D
    let drill_z = ipw.stock_top_z(40.0, 0.0);
    assert!(
        (drill_z - (-18.0)).abs() <= 0.05,
        "expected drilled hole at Z~-18.0mm, got {drill_z}"
    );
    assert!(
        !ipw.rest_stock().records.is_empty(),
        "expected RestStock2D records unified inside LiveIpw25D"
    );

    // 5. Multi-stage recovery override: simulate Stage 1A region pre-machined to Z=-2.0mm
    //    while Stage 1B region stays untouched.
    ipw.apply_stage_recovery_z(Some((-80.0, -25.0, -60.0, 60.0)), -2.0);
    assert!(
        (ipw.stock_top_z(-45.0, 25.0) - (-2.0)).abs() <= 0.02,
        "expected stage-recovered region at Z=-2.0mm"
    );
    assert!(
        (ipw.stock_top_z(35.0, 25.0) - 0.0).abs() <= 0.05,
        "unrecovered region should stay at Z=0.0mm"
    );
}

#[test]
fn ipw_preserves_uncut_trimmed_face_rim_above_faced_part_region() {
    // Stock has wide Y scrap margins so profile-aware `face_mill (trim_to_profile: auto)`
    // trims the outer Y scrap passes and records `trimmed_face_rim` in `LiveIpw25D`.
    let src = r#"
clearnc v1

program "phase3_trimmed_rim" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}

stock {
  form: block
  size: (440mm, 140mm, 28mm)
}

tools {
  tool face_50 { pocket: 1, type: face_mill,     dia: 50mm, flutes: 4, reach: 40mm, max_step_over: 70%, material: indexable_carbide }
  tool em_12   { pocket: 2, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 28mm, reach: 36mm, center_cutting: true, material: coated_carbide }
}

contour small_part (coords: centered) {
  rect center: (0mm, 0mm), size: (424mm, 100mm), corner_rad: 8mm
}

setup "Op 1" (axis: +Z) {
  workholding {
    type: vise
    grip_z: 8mm
    jaw_top_z: -28mm
  }
  datum {
    work_offset: "G54"
    x_zero: stock_center
    y_zero: stock_center
    z_zero: stock_top
  }
  safety {
    retract_z: 35mm
    clearance_z: 2mm
    cut_direction: climb
  }

  step "Profile-aware face mill" {
    face_mill {
      tool: face_50, from_z: 2.5mm, to_z: 0mm, step_down: 0.5mm, step_over: 65%,
      trim_to_profile: auto,
      speed: 600 rpm, feed: 500 mm/min, coolant: flood
    }
  }
  step "Rough Outer Profile" {
    profile_outside {
      tool: em_12, contour: small_part, z_top: 0mm, z_bottom: -18mm, step_down: 7mm,
      leave_wall: 0.25mm, step_over: 25%,
      speed: 2300 rpm, feed: 600 mm/min, coolant: flood
    }
  }
}
"#;

    let (report, exp_opt) = validate_source(src);
    assert!(report.ok(), "validation failed:\n{}", report.format_human());
    let exp = exp_opt.unwrap();
    let (plan, ipws) = compile_mill3_with_ipw(&exp, PickupMode::Manual);
    let ipw = &ipws[0];

    assert!(
        ipw.has_trimmed_face_rim(),
        "expected profile-aware face_mill to record trimmed_face_rim in LiveIpw25D"
    );
    let (bounds, rim_z) = ipw.trimmed_face_rim().unwrap();
    assert!((rim_z - 2.5).abs() <= 0.02, "expected rim_z=2.5mm, got {rim_z}");

    // Faced part interior is at Z=0.0mm
    let faced_center_z = ipw.region_stock_top_z(-150.0, 150.0, -35.0, 35.0);
    assert!(
        faced_center_z <= 0.05 && faced_center_z >= -0.05,
        "expected faced part center at Z~0.0mm, got {faced_center_z}"
    );

    // Replay ONLY the face_mill moves into a fresh LiveIpw25D to verify the trimmed outer Y rim
    // stays uncut at Z=2.5mm prior to profile_outside clearing!
    let mut face_only_ipw = LiveIpw25D::new(-220.0, 220.0, -70.0, 70.0, 2.5, 28.0);
    let fm_moves: Vec<Move> = plan.setups[0]
        .moves
        .iter()
        .filter(|m| m.op_kind == "face_mill")
        .cloned()
        .collect();
    face_only_ipw.carve_moves(&fm_moves, 50.0, (0.0, 0.0, 35.0));
    assert!(
        face_only_ipw.region_stock_top_z(-150.0, 150.0, -35.0, 35.0) <= 0.05,
        "faced center must be lowered to Z=0.0mm"
    );
    let rim_y = (bounds.3 + 70.0) * 0.5;
    let uncut_rim_z = face_only_ipw.region_stock_top_z(-50.0, 50.0, rim_y.max(66.0), 69.5);
    assert!(
        (uncut_rim_z - 2.5).abs() <= 0.05,
        "expected uncut trimmed face rim at Z~2.5mm (trimmed_bounds={bounds:?}), got {uncut_rim_z}"
    );
}

fn make_linear_move(x: f64, y: f64, z: f64, feed: f64) -> Move {
    Move {
        kind: "linear".into(),
        x: Some(x),
        y: Some(y),
        z: Some(z),
        feed: Some(feed),
        feed_mode: Some("mm_min".into()),
        ..Default::default()
    }
}

fn make_rapid_move(x: f64, y: f64, z: f64) -> Move {
    Move {
        kind: "rapid".into(),
        x: Some(x),
        y: Some(y),
        z: Some(z),
        ..Default::default()
    }
}

#[test]
fn engagement_feed_modulation_decelerates_full_slot_and_boosts_light_ae_with_cap() {
    let tool_dia = 10.0; // R = 5.0 mm
    let nominal_ae = 3.0; // 30% D nominal stepover
    let nominal_feed = 1000.0;

    // Case A: Full-width slot through solid stock (ae ~ 10 mm > 1.25 * 3.0 mm = 3.75 mm)
    // followed by a light side-step pass (ae ~ 2.0 mm < 0.35 * 10 mm = 3.5 mm).
    let ipw = LiveIpw25D::new(-60.0, 60.0, -60.0, 60.0, 0.0, 20.0);
    let mut moves = vec![
        make_rapid_move(-35.0, 0.0, 5.0),
        make_linear_move(-35.0, 0.0, -5.0, 300.0), // plunge (must NOT be altered)
        make_linear_move(35.0, 0.0, -5.0, nominal_feed), // full slot: ae ~ 10 mm -> decelerate!
        make_rapid_move(35.0, 0.0, 5.0),
        // Step over by +2.0 mm in Y (tool center at y = +2.0mm; slot cleared y in [-5, +5],
        // so leading edge only engages y in [+5.0, +7.0] -> ae ~ 2.0 mm -> RCT boost!)
        make_rapid_move(-35.0, 2.0, 5.0),
        make_linear_move(-35.0, 2.0, -5.0, 300.0),
        make_linear_move(35.0, 2.0, -5.0, nominal_feed), // light side cut -> RCT boost!
    ];

    let max_feed = 1350.0; // tighter than 1.5x (1500) to prove max_feed cap is honored
    let stats = modulate_engagement_feeds(&mut moves, &ipw, tool_dia, nominal_ae, max_feed, true);

    assert_eq!(stats.cutting_moves_evaluated, 2);
    assert_eq!(stats.moves_decelerated, 1, "expected full-slot move to decelerate: {stats:?}");
    assert_eq!(stats.moves_boosted_rct, 1, "expected light-ae move to receive RCT boost: {stats:?}");

    // Plunge moves must remain untouched
    assert_eq!(moves[1].feed, Some(300.0));
    assert_eq!(moves[5].feed, Some(300.0));

    // Full-slot move slowed down to safe floor >= 0.55x and < nominal
    let slot_feed = moves[2].feed.unwrap();
    assert!(
        slot_feed >= 550.0 - 0.1 && slot_feed <= 700.0,
        "expected full-slot feed decelerated to 550..700 mm/min, got {slot_feed}"
    );

    // Light-ae move boosted above nominal AND capped strictly at <= max_feed (1350) & <= 1.5x
    let rct_feed = moves[6].feed.unwrap();
    assert!(
        rct_feed > nominal_feed + 50.0 && rct_feed <= max_feed + 1e-6,
        "expected light-ae RCT feed in (1050, 1350], got {rct_feed}"
    );
    assert!(stats.min_feed_scale >= 0.55 - 1e-4 && stats.min_feed_scale < 0.9);
    assert!(stats.max_feed_scale > 1.05 && stats.max_feed_scale <= 1.50 + 1e-4);

    // Case B: Verify `allow_rct_boost = false` still decelerates full-slot but NEVER boosts light-ae
    let mut moves_no_rct = vec![
        make_rapid_move(-35.0, 0.0, 5.0),
        make_linear_move(-35.0, 0.0, -5.0, 300.0),
        make_linear_move(35.0, 0.0, -5.0, nominal_feed),
        make_rapid_move(-35.0, 2.0, 5.0),
        make_linear_move(-35.0, 2.0, -5.0, 300.0),
        make_linear_move(35.0, 2.0, -5.0, nominal_feed),
    ];
    let stats_no_rct =
        modulate_engagement_feeds(&mut moves_no_rct, &ipw, tool_dia, nominal_ae, 1800.0, false);
    assert_eq!(stats_no_rct.moves_decelerated, 1);
    assert_eq!(stats_no_rct.moves_boosted_rct, 0);
    assert_eq!(moves_no_rct[5].feed, Some(nominal_feed));

    // Case C: Internal 90-degree corner entry decelerates when leading arc meets perpendicular wall
    let mut corner_ipw = LiveIpw25D::new(-60.0, 60.0, -60.0, 60.0, 0.0, 20.0);
    // Clear an interior cavity [-40, 15] x [-40, 0] leaving solid walls at y > 0 AND x > 15
    corner_ipw.carve_rect(-40.0, 15.0, -40.0, 0.0, -5.0);
    let mut corner_moves = vec![
        make_rapid_move(-20.0, -3.0, 5.0),
        make_linear_move(-20.0, -3.0, -5.0, 300.0),
        // Straight light side pass along y = -3.0 (engages only 2mm into y > 0)
        make_linear_move(5.0, -3.0, -5.0, nominal_feed),
        // Corner approach into x = 15.0 wall (leading arc engages both y > 0 AND x > 15 walls!)
        make_linear_move(14.5, -3.0, -5.0, nominal_feed),
    ];
    let corner_stats =
        modulate_engagement_feeds(&mut corner_moves, &corner_ipw, tool_dia, 2.0, 1500.0, false);
    assert!(
        corner_stats.moves_decelerated >= 1,
        "expected internal corner approach to decelerate: {corner_stats:?}"
    );
    assert!(
        corner_moves[3].feed.unwrap() < nominal_feed,
        "corner entry feed should slow below nominal: {:?}",
        corner_moves[3].feed
    );
}

#[test]
fn sim_verify_fast_path_preserves_zero_weakening_on_injected_crashes() {
    // 1. Clean compile of MOCHA-01 & sensor_bracket passes fast-path with full fidelity
    for (file, ctrl, res_str) in [
        ("sensor_bracket_mill3.cnc", "mitsubishi_m80", "standard"),
        ("mocha01_bedplate_multistage_mill3.cnc", "mitsubishi_m80", "standard"),
    ] {
        let src = read_example(file);
        let res = compile_program_full(&src, Some(ctrl), None, None, Some(true), Some(res_str));
        assert!(res.ok, "{file} failed compile:\n{}", res.validation.format_human());
        let gv = res.gcode_verification.as_ref().expect("gcode_verification");
        assert!(gv.ok, "{file} gv failed: {:?}", gv.issues);
        assert_eq!(gv.sim_collisions_total, 0);
        assert_eq!(gv.part_gouges_total, 0);
        let cmp = gv.compare.as_ref().expect("compare");
        assert!(cmp.matched, "{file} compare mismatch");
        let gsim = gv.gcode_simulation.as_ref().expect("gcode_simulation");
        assert!(gsim.ok && gsim.collision_count == 0);
        for s in &gsim.setups {
            assert!(!s.segments.is_empty());
            assert!(s.segments.iter().all(|seg| seg.gcode_line.is_some()));
            assert!(s.mill.as_ref().is_some_and(|m| m.cad.is_none()));
        }
    }

    // 2. Inject a rapid stock crash (`G00 Z-8.000`) into compiled G-code and verify that
    //    `verify_mill_gcode` STILL catches both equivalence divergence (CNC-GC04) AND simulated
    //    rapid collision (CNC-GC05) with zero weakened checks!
    let src = read_example("sensor_bracket_mill3.cnc");
    let (_, exp_opt) = validate_source(&src);
    let exp = exp_opt.unwrap();
    let (opt, _) = clearnc::optimizer::optimize_program(&exp, Some(true));
    let plan = clearnc::compiler_mill3::compile_mill3(&opt);
    let (mut nc_map, _) =
        clearnc::post_mill3::post_mill3(&plan, "mitsubishi_m80", None, 1001).unwrap();

    let s1 = nc_map.get("setup_1").unwrap().clone();
    let mut injected = false;
    let bad_s1: String = s1
        .lines()
        .map(|ln| {
            if !injected && ln.starts_with("G01 ") && ln.contains("Z-") {
                injected = true;
                "G00 X0.000 Y0.000 Z-8.000".to_string()
            } else {
                ln.to_string()
            }
        })
        .collect::<Vec<_>>()
        .join("\n");
    assert!(injected, "expected cutting line to inject crash into");
    nc_map.insert("setup_1".into(), bad_s1);

    let bad_rep = verify_mill_gcode(
        &opt,
        &plan,
        &CompiledGcode::Setups(nc_map),
        "mitsubishi_m80",
        None,
        SimResolution::Standard,
    );
    assert!(!bad_rep.ok, "injected rapid crash MUST fail gcode verification");
    assert!(
        bad_rep.issues.iter().any(|i| i.code == "CNC-GC04"),
        "expected CNC-GC04 divergence on injected rapid crash: {:?}",
        bad_rep.issues
    );
    assert!(
        bad_rep.sim_collisions_total > 0 || bad_rep.issues.iter().any(|i| i.code == "CNC-GC05"),
        "expected CNC-GC05 simulated crash on injected G00 Z-8.000: {:?}",
        bad_rep.issues
    );
}
