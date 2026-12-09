use clearnc::{
    adaptive_mill::{compute_rct_factor, max_engagement_to_ae_mm},
    build_schema, compile_program_full,
    diagnostics::Severity,
    expander::EvalVal,
    units::{Dimension, Quantity},
    validate_source,
    wasm::certify_json as wasm_certify_json,
};
use serde_json::json;

fn assert_certified(src: &str, controller: &str) {
    let cert_bytes = wasm_certify_json(
        json!({
            "source": src,
            "controller": controller,
            "pickup_mode": "manual",
            "strict": false
        })
        .to_string()
        .as_bytes(),
    )
    .expect("wasm certify call succeeded");
    let cert: serde_json::Value = serde_json::from_slice(&cert_bytes).expect("valid certify json");
    assert_eq!(
        cert["ok"],
        json!(true),
        "Safety Gate certification failed on {controller}: {cert}"
    );
    assert_eq!(
        cert["status"],
        json!("certified"),
        "Expected certified status on {controller}: {cert}"
    );
}

#[test]
fn rct_formula_and_max_engagement_math_are_exact() {
    // ae = 50% D -> no thinning (1.0x)
    assert!((compute_rct_factor(5.0, 10.0) - 1.0).abs() < 1e-6);
    // ae = 25% D -> 1 / sqrt(1 - 0.5^2) = 1 / sqrt(0.75) = 1.1547005
    assert!((compute_rct_factor(2.5, 10.0) - 1.1547005).abs() < 1e-4);
    // ae = 15% D -> 1 / sqrt(1 - 0.7^2) = 1 / sqrt(0.51) = 1.40028
    assert!((compute_rct_factor(1.5, 10.0) - 1.40028).abs() < 1e-4);
    // ae = 5% D -> theoretical 2.294x, safely capped at 1.6x
    assert!((compute_rct_factor(0.5, 10.0) - 1.6).abs() < 1e-6);

    // max_engagement Angle -> ae = 0.5 * D * (1 - cos(theta))
    let q45 = EvalVal::Qty(Quantity::new(45.0, Dimension::Angle));
    let ae45 = max_engagement_to_ae_mm(Some(&q45), 10.0).unwrap();
    let expected45 = 5.0 * (1.0 - 45.0_f64.to_radians().cos());
    assert!((ae45 - expected45).abs() < 1e-6);

    let q60 = EvalVal::Qty(Quantity::new(60.0, Dimension::Angle));
    let ae60 = max_engagement_to_ae_mm(Some(&q60), 10.0).unwrap();
    assert!((ae60 - 2.5).abs() < 1e-6);

    let q15pct = EvalVal::Qty(Quantity::new(15.0, Dimension::Percent));
    let ae15 = max_engagement_to_ae_mm(Some(&q15pct), 10.0).unwrap();
    assert!((ae15 - 1.5).abs() < 1e-6);
}

#[test]
fn open_pocket_auto_enters_from_outside_stock_in_open_air_with_zero_crashes_or_gouges() {
    // Stock is 100 x 80 (X in [-50, 50], Y in [-40, 40]).
    // Pocket `side_bay` spans X in [10, 50] (+X edge flush with stock face!) and Y in [-18, 18].
    // Zero syntax changes: standard `pocket { ... }` automatically detects the open +X face
    // and enters from outside the stock in open air instead of helical plunging inside metal!
    let src = r#"clearnc v1
program "Open_Pocket_Outside_Entry" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
}
stock { form: block, size: (100mm, 80mm, 20mm) }
tools {
  tool em_10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 22mm, reach: 28mm, center_cutting: true, material: coated_carbide }
}
contour side_bay { rect center: (30mm, 0mm), size: (40mm, 36mm), corner_rad: 6mm }

setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 6mm, jaw_top_z: -14mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }

  step "Open side pocket" {
    pocket { tool: em_10, boundary: side_bay, z_top: 0mm, z_bottom: -8mm, step_down: 4mm, step_over: 25%, entry: helix(dia: 6mm, ramp: 3deg), leave_wall: 0.25mm, speed: 8000 rpm, feed: 1600 mm/min, coolant: flood }
  }
}
"#;

    let res = compile_program_full(src, Some("mitsubishi_m80"), None, None, Some(false), Some("standard"));
    assert!(res.ok, "open pocket compile failed:\n{}", res.validation.format_human());
    let gv = res.gcode_verification.as_ref().expect("gcode_verification");
    assert!(
        gv.ok && gv.sim_collisions_total == 0 && gv.part_gouges_total == 0,
        "open pocket verification failed (crashes={}, gouges={}): {:?}",
        gv.sim_collisions_total,
        gv.part_gouges_total,
        gv.issues
    );

    let s1 = &res.motion_plan.as_ref().unwrap().setups[0];
    let mut cur_x = 0.0f64;
    let mut cur_z = 30.0f64;
    let mut saw_outside_air_drop = false;
    let mut saw_helix_in_pocket = false;
    let mut saw_micro_lift = false;
    for mv in &s1.moves {
        let nx = mv.x.unwrap_or(cur_x);
        let nz = mv.z.unwrap_or(cur_z);
        if mv.op_kind == "pocket" {
            if mv.meta.get("open_pocket_outside_entry").and_then(|v| v.as_bool()) == Some(true) {
                assert!(
                    nx >= 55.0,
                    "open-pocket outside entry drop must occur outside +X stock edge (X >= 55.0mm), got X={nx:.2}"
                );
                saw_outside_air_drop = true;
            }
            if mv.kind.starts_with("arc") && (nz - cur_z).abs() > 1e-4 {
                saw_helix_in_pocket = true;
            }
            if mv.meta.get("micro_lift").and_then(|v| v.as_bool()) == Some(true) {
                saw_micro_lift = true;
            }
        }
        cur_x = nx;
        cur_z = nz;
    }
    assert!(saw_outside_air_drop, "expected outside-in open-air entry drop for open pocket");
    assert!(!saw_helix_in_pocket, "open pocket must NOT helical plunge inside solid metal");
    assert!(saw_micro_lift, "expected floor micro-lift return chords during open-pocket peeling");

    assert_certified(src, "mitsubishi_m80");
    assert_certified(src, "fanuc_mill");
}

#[test]
fn corner_notch_and_through_channel_open_pockets_clear_cleanly_and_certify() {
    let src = r#"clearnc v1
program "Open_Notch_And_Channel" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
}
stock { form: block, size: (100mm, 80mm, 20mm) }
tools {
  tool em_10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 22mm, reach: 28mm, center_cutting: true, material: coated_carbide }
}
contour corner_notch { rect center: (35mm, 25mm), size: (30mm, 30mm) }
contour left_channel { rect center: (-35mm, 0mm), size: (24mm, 80mm) }

setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 6mm, jaw_top_z: -14mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }

  step "Corner notch open on +X and +Y" {
    pocket { tool: em_10, boundary: corner_notch, z_top: 0mm, z_bottom: -6mm, step_down: 3mm, step_over: 20%, strategy: adaptive, speed: 8000 rpm, feed: 1400 mm/min, coolant: flood }
  }

  step "Through channel open on -Y and +Y" {
    pocket { tool: em_10, boundary: left_channel, z_top: 0mm, z_bottom: -6mm, step_down: 3mm, step_over: 20%, strategy: adaptive, speed: 8000 rpm, feed: 1400 mm/min, coolant: flood }
  }
}
"#;

    let res = compile_program_full(src, Some("mitsubishi_m80"), None, None, Some(false), Some("standard"));
    assert!(res.ok, "compile failed:\n{}", res.validation.format_human());
    let gv = res.gcode_verification.as_ref().expect("gcode_verification");
    assert!(
        gv.ok && gv.sim_collisions_total == 0 && gv.part_gouges_total == 0,
        "verification failed: {:?}",
        gv.issues
    );
    assert_certified(src, "mitsubishi_m80");
}

#[test]
fn adaptive_rect_pocket_emits_corner_relief_micro_lift_and_rct_feed_and_certifies() {
    // 80 x 50 sharp-cornered rectangle pocket in SUS304 with explicit `strategy: adaptive`,
    // `step_over: 15%`, full-flute `step_down: 12mm` on Ø8mm 16mm-flute cutter.
    let src = r#"clearnc v1
program "Adaptive_Rect_Corner_Relief_RCT" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (120mm, 90mm, 20mm) }
tools {
  tool em_8 { pocket: 1, type: flat_end_mill, dia: 8mm, flutes: 4, flute_len: 16mm, reach: 20mm, center_cutting: true, max_feed: 1200 mm/min, material: coated_carbide }
}
contour main_rect { rect center: (0mm, 0mm), size: (80mm, 50mm) }

setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 6mm, jaw_top_z: -14mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }

  step "Adaptive clear rect pocket" {
    pocket {
      tool:           em_8
      boundary:       main_rect
      z_top:          0mm
      z_bottom:       -12mm
      step_down:      12mm
      step_over:      15%
      strategy:       adaptive
      micro_lift:     0.25mm
      entry:          helix(dia: 5mm, ramp: 2deg)
      leave_wall:     0.25mm
      speed:          2800 rpm
      feed:           480 mm/min
      coolant:        flood
    }
  }
}
"#;

    let res = compile_program_full(src, Some("mitsubishi_m80"), None, None, Some(false), Some("standard"));
    assert!(res.ok, "adaptive rect compile failed:\n{}", res.validation.format_human());

    // Zero validation warnings (full-flute step_down unlocked at 15% D adaptive!)
    let warns: Vec<_> = res
        .validation
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Warning)
        .collect();
    assert!(
        warns.is_empty(),
        "Adaptive 15% D pocket in SUS304 should unlock full-flute step_down with 0 warnings, got: {warns:?}"
    );

    // Process Health must rate step_down=12mm on 16mm flute as optimal
    let health = res.process_health.as_ref().expect("process_health");
    let pkt_h = health.ops.iter().find(|o| o.op_kind == "pocket").expect("pocket health");
    assert_eq!(
        pkt_h.doc.as_ref().unwrap().status,
        "optimal",
        "Expected optimal full-flute DOC for 15% D adaptive pocket, got {:?}",
        pkt_h.doc
    );

    // Zero simulation collisions and zero part gouges
    let gv = res.gcode_verification.as_ref().expect("gcode_verification");
    assert!(
        gv.ok && gv.sim_collisions_total == 0 && gv.part_gouges_total == 0,
        "adaptive rect verification failed (crashes={}, gouges={}): {:?}",
        gv.sim_collisions_total,
        gv.part_gouges_total,
        gv.issues
    );

    // Inspect motion plan for corner relief arcs, 0.25mm floor micro-lift, and ~1.40x RCT feed
    let moves = &res.motion_plan.as_ref().unwrap().setups[0].moves;
    let mut corner_relief_arcs = 0usize;
    let mut micro_lift_chords = 0usize;
    let mut max_cutting_linear_feed = 0.0f64;
    let mut min_concave_relief_feed = f64::INFINITY;
    let mut max_reposition_feed = 0.0f64;

    for mv in moves {
        if mv.op_kind != "pocket" {
            continue;
        }
        if mv.meta.get("corner_relief").and_then(|v| v.as_bool()) == Some(true) {
            corner_relief_arcs += 1;
            if let Some(f) = mv.feed {
                min_concave_relief_feed = min_concave_relief_feed.min(f);
            }
        }
        if mv.meta.get("reposition_chord").and_then(|v| v.as_bool()) == Some(true) {
            micro_lift_chords += 1;
            assert!(
                (mv.z.unwrap_or(-99.0) - (-11.75)).abs() < 0.01,
                "expected 0.25mm micro-lift to Z=-11.75mm above Z=-12.0mm floor, got Z={:?}",
                mv.z
            );
            if let Some(f) = mv.feed {
                max_reposition_feed = max_reposition_feed.max(f);
            }
        } else if mv.kind == "linear"
            && mv.z.is_some_and(|z| (z - (-12.0)).abs() < 0.01)
            && mv.x.is_some()
            && mv.meta.get("micro_lift_reentry").is_none()
        {
            if let Some(f) = mv.feed {
                max_cutting_linear_feed = max_cutting_linear_feed.max(f);
            }
        }
    }
    assert!(
        corner_relief_arcs >= 8,
        "expected micro-trochoidal corner relief arcs in 4 corners across rings, got {corner_relief_arcs}"
    );
    assert!(
        micro_lift_chords >= 8,
        "expected floor micro-lift open-air return chords, got {micro_lift_chords}"
    );
    // Nominal 480 mm/min * 1.4003 RCT ≈ 672.1 mm/min (and <= tool max_feed 1200 mm/min)
    assert!(
        max_cutting_linear_feed > 640.0 && max_cutting_linear_feed <= 700.0,
        "expected RCT-boosted cutting feed ~672 mm/min for 15% D, got {max_cutting_linear_feed}"
    );
    assert!(
        max_reposition_feed > max_cutting_linear_feed && max_reposition_feed <= 1200.0,
        "expected high-feed micro-lift reposition respecting tool max_feed <= 1200, got {max_reposition_feed}"
    );
    assert!(
        min_concave_relief_feed < max_cutting_linear_feed,
        "concave corner-relief arcs must apply inverse-radius scaling below linear RCT feed ({min_concave_relief_feed} vs {max_cutting_linear_feed})"
    );

    assert_certified(src, "mitsubishi_m80");
    assert_certified(src, "fanuc_mill");
}

#[test]
fn micro_lift_zero_disables_lift_and_chip_thinning_false_disables_rct() {
    let src = r#"clearnc v1
program "Adaptive_Disable_MicroLift_And_RCT" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (100mm, 80mm, 18mm) }
tools {
  tool em_8 { pocket: 1, type: flat_end_mill, dia: 8mm, flutes: 4, flute_len: 16mm, reach: 20mm, center_cutting: true, material: coated_carbide }
}
contour main_rect { rect center: (0mm, 0mm), size: (60mm, 40mm) }

setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 6mm, jaw_top_z: -12mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }

  step "Adaptive with micro_lift: 0mm and chip_thinning: false" {
    pocket {
      tool:          em_8
      boundary:      main_rect
      z_top:         0mm
      z_bottom:      -8mm
      step_down:     8mm
      step_over:     12%
      strategy:      hem
      micro_lift:    0mm
      chip_thinning: false
      entry:         helix(dia: 4mm, ramp: 2deg)
      leave_wall:    0.2mm
      speed:         2800 rpm
      feed:          450 mm/min
      coolant:       flood
    }
  }
}
"#;

    let res = compile_program_full(src, Some("mitsubishi_m80"), None, None, Some(false), Some("standard"));
    assert!(res.ok, "compile failed:\n{}", res.validation.format_human());
    let moves = &res.motion_plan.as_ref().unwrap().setups[0].moves;
    let has_micro_lift = moves
        .iter()
        .any(|m| m.meta.get("micro_lift").and_then(|v| v.as_bool()) == Some(true));
    assert!(!has_micro_lift, "micro_lift: 0mm must disable floor micro-lift");

    // Cutting arcs/lines (excluding reposition chords) must stay <= nominal 450 mm/min when chip_thinning: false
    let arc_feeds: Vec<f64> = moves
        .iter()
        .filter(|m| m.op_kind == "pocket" && m.kind.starts_with("arc") && m.z.is_some_and(|z| (z - (-8.0)).abs() < 0.01))
        .filter_map(|m| m.feed)
        .collect();
    assert!(!arc_feeds.is_empty());
    assert!(
        arc_feeds.iter().all(|&f| f <= 450.1),
        "chip_thinning: false must not boost cutting feed above nominal 450 mm/min, got {arc_feeds:?}"
    );
    assert_certified(src, "mitsubishi_m80");
}

#[test]
fn auto_adaptive_activates_on_work_hardening_pocket_at_or_below_20_percent_without_syntax_changes() {
    // Plain `pocket { ... }` with NO `strategy` key in Titanium Ti-6Al-4V with `step_over: 15%`
    // and full-flute `step_down: 10mm` on Ø8mm 16mm-flute cutter.
    let src = r#"clearnc v1
program "Auto_Adaptive_Titanium_Zero_Syntax_Change" {
  flavor:   mill_3axis
  units:    metric
  material: "Ti-6Al-4V" (330 HB)
}
stock { form: block, size: (110mm, 80mm, 20mm) }
tools {
  tool em_8 { pocket: 1, type: flat_end_mill, dia: 8mm, flutes: 4, flute_len: 16mm, reach: 20mm, center_cutting: true, material: coated_carbide }
}
contour ti_pocket { rect center: (0mm, 0mm), size: (70mm, 44mm), corner_rad: 6mm }

setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 6mm, jaw_top_z: -14mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }

  step "Auto-adaptive Titanium pocket" {
    pocket {
      tool:       em_8
      boundary:   ti_pocket
      z_top:      0mm
      z_bottom:   -10mm
      step_down:  10mm
      step_over:  15%
      entry:      helix(dia: 4mm, ramp: 2deg)
      leave_wall: 0.25mm
      speed:      2000 rpm
      feed:       300 mm/min
      coolant:    flood
    }
  }
}
"#;

    let res = compile_program_full(src, Some("mitsubishi_m80"), None, None, Some(false), Some("standard"));
    assert!(res.ok, "Ti auto-adaptive failed:\n{}", res.validation.format_human());
    let gv = res.gcode_verification.as_ref().expect("gcode_verification");
    assert!(gv.ok && gv.sim_collisions_total == 0 && gv.part_gouges_total == 0, "issues: {:?}", gv.issues);

    // Must not emit mill_coupled_load_excessive despite ap=10mm (125% D) in Ti-6Al-4V!
    assert!(
        !res.validation.diagnostics.iter().any(|d| d.rule == "mill_coupled_load_excessive"),
        "Auto-adaptive 15% D Titanium pocket should not warn mill_coupled_load_excessive: {:?}",
        res.validation.diagnostics
    );
    // Must automatically include floor micro-lift (default 0.2mm) and RCT feed boost (> 300 mm/min)
    let moves = &res.motion_plan.as_ref().unwrap().setups[0].moves;
    assert!(
        moves.iter().any(|m| m.meta.get("micro_lift").and_then(|v| v.as_bool()) == Some(true)),
        "expected automatic floor micro-lift in Ti-6Al-4V <= 20% D pocket"
    );
    assert!(
        moves.iter().any(|m| m.op_kind == "pocket"
            && m.kind == "linear"
            && m.z.is_some_and(|z| (z - (-10.0)).abs() < 0.01)
            && m.meta.get("micro_lift_reentry").is_none()
            && m.feed.is_some_and(|f| f > 390.0)),
        "expected automatic RCT feed compensation (~420 mm/min vs 300 mm/min nominal) in Ti-6Al-4V"
    );
    assert_certified(src, "mitsubishi_m80");
}

#[test]
fn adaptive_clearing_supports_circle_polygon_lshape_and_islands_with_zero_gouges() {
    let src = r#"clearnc v1
program "Adaptive_Shapes_And_Islands" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (180mm, 140mm, 20mm) }
tools {
  tool em_8 { pocket: 1, type: flat_end_mill, dia: 8mm, flutes: 4, flute_len: 18mm, reach: 22mm, center_cutting: true, material: coated_carbide }
}
contour circ_pkt { circle center: (-55mm, 35mm), dia: 36mm }
contour hex_pkt {
  polygon points: [
    (25mm, 20mm), (55mm, 20mm), (68mm, 38mm),
    (55mm, 56mm), (25mm, 56mm), (12mm, 38mm)
  ]
}
contour l_pkt {
  polygon points: [
    (-75mm, -55mm), (-20mm, -55mm), (-20mm, -35mm),
    (-50mm, -35mm), (-50mm, -10mm), (-75mm, -10mm)
  ]
}
contour isl_pkt  { rect center: (35mm, -35mm), size: (66mm, 44mm), corner_rad: 6mm }
contour isl_boss { circle center: (35mm, -35mm), dia: 18mm }

setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 6mm, jaw_top_z: -14mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }

  step "Adaptive circular pocket" {
    pocket { tool: em_8, boundary: circ_pkt, z_top: 0mm, z_bottom: -6mm, step_down: 6mm, max_engagement: 45deg, strategy: adaptive, entry: helix(dia: 4mm, ramp: 2deg), leave_wall: 0.2mm, speed: 2800 rpm, feed: 450 mm/min, coolant: flood }
  }

  step "Adaptive hexagon polygon pocket" {
    pocket { tool: em_8, boundary: hex_pkt, z_top: 0mm, z_bottom: -6mm, step_down: 6mm, step_over: 15%, strategy: adaptive, entry: helix(dia: 4mm, ramp: 2deg), leave_wall: 0.2mm, speed: 2800 rpm, feed: 450 mm/min, coolant: flood }
  }

  step "Adaptive non-convex L-shaped polygon pocket" {
    pocket { tool: em_8, boundary: l_pkt, z_top: 0mm, z_bottom: -6mm, step_down: 6mm, step_over: 15%, strategy: adaptive, entry: helix(dia: 4mm, ramp: 2deg), leave_wall: 0.2mm, speed: 2800 rpm, feed: 450 mm/min, coolant: flood }
  }

  step "Adaptive pocket with circular island" {
    pocket { tool: em_8, boundary: isl_pkt, islands: [isl_boss], z_top: 0mm, z_bottom: -6mm, step_down: 6mm, step_over: 15%, strategy: hem, entry: helix(dia: 4mm, ramp: 2deg), leave_wall: 0.2mm, speed: 2800 rpm, feed: 450 mm/min, coolant: flood }
  }
}
"#;

    let res = compile_program_full(src, Some("mitsubishi_m80"), None, None, Some(false), Some("standard"));
    assert!(res.ok, "adaptive shapes compile failed:\n{}", res.validation.format_human());
    let gv = res.gcode_verification.as_ref().expect("gcode_verification");
    assert!(
        gv.ok && gv.sim_collisions_total == 0 && gv.part_gouges_total == 0,
        "adaptive shapes verification failed (crashes={}, gouges={}): {:?}",
        gv.sim_collisions_total,
        gv.part_gouges_total,
        gv.issues
    );
    assert_certified(src, "mitsubishi_m80");
    assert_certified(src, "fanuc_mill");
    assert_certified(src, "mazak_matrix_nexus2");
}

#[test]
fn open_pocket_with_island_and_rct_1_6x_cap_verify_cleanly() {
    let src = r#"clearnc v1
program "Open_Pocket_Island_And_RCT_Cap" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (120mm, 90mm, 20mm) }
tools {
  tool em_8 { pocket: 1, type: flat_end_mill, dia: 8mm, flutes: 4, flute_len: 18mm, reach: 22mm, center_cutting: true, max_feed: 900 mm/min, material: coated_carbide }
}
contour open_bay  { rect center: (30mm, 0mm), size: (60mm, 54mm), corner_rad: 6mm }
contour bay_boss  { circle center: (32mm, 0mm), dia: 16mm }
contour deep_rect { rect center: (-28mm, 0mm), size: (42mm, 40mm), corner_rad: 6mm }

setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 6mm, jaw_top_z: -14mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }

  step "Open side bay with island boss" {
    pocket {
      tool:           em_8
      boundary:       open_bay
      islands:        [bay_boss]
      z_top:          0mm
      z_bottom:       -8mm
      step_down:      8mm
      step_over:      15%
      strategy:       adaptive
      leave_wall:     0.25mm
      speed:          2800 rpm
      feed:           450 mm/min
      coolant:        flood
    }
  }

  step "Ultra-low 8% D adaptive pocket caps RCT at <= 1.6x" {
    pocket {
      tool:           em_8
      boundary:       deep_rect
      z_top:          0mm
      z_bottom:       -10mm
      step_down:      10mm
      step_over:      8%
      strategy:       hem
      entry:          helix(dia: 4mm, ramp: 2deg)
      leave_wall:     0.25mm
      speed:          2800 rpm
      feed:           500 mm/min
      coolant:        flood
    }
  }
}
"#;

    let res = compile_program_full(src, Some("mitsubishi_m80"), None, None, Some(false), Some("standard"));
    assert!(res.ok, "compile failed:\n{}", res.validation.format_human());
    let gv = res.gcode_verification.as_ref().expect("gcode_verification");
    assert!(
        gv.ok && gv.sim_collisions_total == 0 && gv.part_gouges_total == 0,
        "verification failed (crashes={}, gouges={}): {:?}",
        gv.sim_collisions_total,
        gv.part_gouges_total,
        gv.issues
    );

    // Step 2 (500 mm/min * 1.6x cap = 800.0 mm/min, never > 800.1 mm/min on cutting moves)
    let moves = &res.motion_plan.as_ref().unwrap().setups[0].moves;
    let step2_cut_feeds: Vec<f64> = moves
        .iter()
        .filter(|m| {
            m.step_index == 2
                && m.op_kind == "pocket"
                && m.kind == "linear"
                && m.z.is_some_and(|z| (z - (-10.0)).abs() < 0.01)
                && m.x.is_some()
                && m.meta.get("micro_lift_reentry").is_none()
        })
        .filter_map(|m| m.feed)
        .collect();
    assert!(!step2_cut_feeds.is_empty());
    let max_f = step2_cut_feeds.iter().copied().fold(0.0f64, f64::max);
    assert!(
        (max_f - 800.0).abs() < 1.0,
        "expected 8% D RCT feed capped exactly at 1.6x (800.0 mm/min), got {max_f}"
    );

    assert_certified(src, "mitsubishi_m80");
    assert_certified(src, "fanuc_mill");
}

#[test]
fn schema_exposes_adaptive_params_and_validator_rejects_invalid_values() {
    let schema = build_schema();
    let pocket_op = schema
        .operations
        .iter()
        .find(|o| o.name == "pocket" && o.flavor == "mill_3axis")
        .expect("mill_3axis pocket schema");
    for expected in ["strategy", "micro_lift", "max_engagement", "chip_thinning"] {
        assert!(
            pocket_op.params.iter().any(|p| p.name == expected),
            "pocket schema missing optional param '{expected}'"
        );
    }

    let bad_src = r#"clearnc v1
program "Bad_Adaptive_Params" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
}
stock { form: block, size: (100mm, 80mm, 20mm) }
tools {
  tool em_10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 20mm, reach: 25mm, center_cutting: true }
}
contour p1 { rect center: (0mm, 0mm), size: (50mm, 40mm) }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 6mm, jaw_top_z: -14mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }
  step "Invalid strategy and negative micro_lift" {
    pocket { tool: em_10, boundary: p1, z_top: 0mm, z_bottom: -5mm, step_down: 2.5mm, strategy: "invalid_mode", micro_lift: -0.5mm, speed: 6000 rpm, feed: 1000 mm/min, coolant: flood }
  }
}
"#;
    let (report, _) = validate_source(bad_src);
    assert!(!report.ok(), "invalid strategy and negative micro_lift must fail validation");
    assert!(
        report.diagnostics.iter().any(|d| d.rule == "invalid_pocket_strategy"),
        "expected invalid_pocket_strategy error, got {:?}",
        report.diagnostics
    );
}
