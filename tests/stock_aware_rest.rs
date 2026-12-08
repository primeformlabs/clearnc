//! Integration tests for Feature 2: True Stock-Aware Rest Machining (`RestStock2D`).
//!
//! Proves:
//! 1. Massive reduction in cutting travel distance (eliminating straight-wall air-cutting)
//!    on Ø12 -> Ø4 rest-pocketed rectangle, polygon, and island pockets.
//! 2. Multi-pass corner cusp peeling when leftover corner material exceeds the rest tool's
//!    `step_over`, with concave-arc inverse-radius / sharp-corner feed scaling.
//! 3. Automatic `from_tool` inference (omitting `from_tool:` when a prior larger rougher exists
//!    on the same boundary) AND proper validator rejection when omitted without a prior rougher.
//! 4. Narrow-neck & tight-island uncut region clearing (Ø12 -> Ø4 on dumbbell & concave L-boss).
//! 5. Per-Z-interval remaining stock tracking (shallow rough -> deeper rest cuts corners on
//!    roughed Z-levels and full walls on deeper Z-levels).
//! 6. Full `gcode_verify` + `gouge_verifier` + `wasm::certify_json` pass with 0 collisions and 0 gouges.

use clearnc::{compile_program_full, motion::Move, CompileResult};

fn compile_verify_and_certify(src: &str, controller: &str) -> CompileResult {
    let res = compile_program_full(
        src,
        Some(controller),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    assert!(
        res.ok,
        "compilation failed on {controller}:\n{}",
        res.validation.format_human()
    );
    let sim = res.simulation.as_ref().expect("simulation missing");
    assert_eq!(
        sim.collision_count, 0,
        "simulation collisions on {controller}: {:?}",
        sim.collisions
    );
    let gv = res
        .gcode_verification
        .as_ref()
        .expect("gcode_verification missing");
    assert!(
        gv.ok && gv.sim_collisions_total == 0 && gv.part_gouges_total == 0,
        "gcode_verify failed on {controller} (crashes={}, gouges={}): {:?}",
        gv.sim_collisions_total,
        gv.part_gouges_total,
        gv.issues
    );

    #[cfg(feature = "wasm")]
    {
        let req = serde_json::to_vec(&serde_json::json!({
            "source": src,
            "controller": controller,
            "optimize_tool_changes": false
        }))
        .unwrap();
        let cert_bytes = clearnc::wasm::certify_json(&req).expect("wasm::certify_json error");
        let cert: serde_json::Value = serde_json::from_slice(&cert_bytes).unwrap();
        assert_eq!(
            cert["ok"], true,
            "wasm::certify_json rejected program on {controller}: {cert}"
        );
        assert_eq!(cert["status"], "certified");
    }

    res
}

/// Compute total XY cutting travel distance (linear + arc moves at Z < z_top) for a given `op_kind`.
fn op_xy_cutting_distance(moves: &[Move], op_kind: &str) -> f64 {
    let mut cur = (0.0_f64, 0.0_f64, 30.0_f64);
    let mut total = 0.0;
    for m in moves {
        let to = (
            m.x.unwrap_or(cur.0),
            m.y.unwrap_or(cur.1),
            m.z.unwrap_or(cur.2),
        );
        if m.op_kind == op_kind {
            match m.kind.as_str() {
                "linear" => {
                    total += (to.0 - cur.0).hypot(to.1 - cur.1);
                }
                "arc_cw" | "arc_ccw" => {
                    let cx = cur.0 + m.i.unwrap_or(0.0);
                    let cy = cur.1 + m.j.unwrap_or(0.0);
                    let r = (cur.0 - cx).hypot(cur.1 - cy);
                    let a0 = (cur.1 - cy).atan2(cur.0 - cx);
                    let a1 = (to.1 - cy).atan2(to.0 - cx);
                    let ccw = m.kind == "arc_ccw";
                    let mut sweep =
                        (if ccw { a1 - a0 } else { a0 - a1 }).rem_euclid(std::f64::consts::TAU);
                    if sweep < 1e-9 {
                        sweep = std::f64::consts::TAU;
                    }
                    total += r * sweep;
                }
                _ => {}
            }
        }
        cur = to;
    }
    total
}

/// Sample all cutting XY points of `op_kind` at a specific Z level (within 1e-3mm).
fn op_points_at_z(moves: &[Move], op_kind: &str, target_z: f64) -> Vec<(f64, f64)> {
    let mut cur = (0.0_f64, 0.0_f64, 30.0_f64);
    let mut pts = Vec::new();
    for m in moves {
        let to = (
            m.x.unwrap_or(cur.0),
            m.y.unwrap_or(cur.1),
            m.z.unwrap_or(cur.2),
        );
        if m.op_kind == op_kind
            && matches!(m.kind.as_str(), "linear" | "arc_cw" | "arc_ccw")
            && (to.2 - target_z).abs() < 1e-3
            && (cur.2 - target_z).abs() < 1e-3
        {
            if m.kind == "linear" {
                let len = (to.0 - cur.0).hypot(to.1 - cur.1);
                let n = ((len / 0.25).ceil() as usize).max(1);
                for k in 0..=n {
                    let t = k as f64 / n as f64;
                    pts.push((cur.0 + (to.0 - cur.0) * t, cur.1 + (to.1 - cur.1) * t));
                }
            } else {
                let cx = cur.0 + m.i.unwrap_or(0.0);
                let cy = cur.1 + m.j.unwrap_or(0.0);
                let r = (cur.0 - cx).hypot(cur.1 - cy);
                let a0 = (cur.1 - cy).atan2(cur.0 - cx);
                let a1 = (to.1 - cy).atan2(to.0 - cx);
                let ccw = m.kind == "arc_ccw";
                let mut sweep =
                    (if ccw { a1 - a0 } else { a0 - a1 }).rem_euclid(std::f64::consts::TAU);
                if sweep < 1e-9 {
                    sweep = std::f64::consts::TAU;
                }
                let dir = if ccw { 1.0 } else { -1.0 };
                let n = (sweep.to_degrees().ceil() as usize).max(1);
                for k in 0..=n {
                    let a = a0 + dir * sweep * (k as f64 / n as f64);
                    pts.push((cx + r * a.cos(), cy + r * a.sin()));
                }
            }
        }
        cur = to;
    }
    pts
}

#[test]
fn rect_pocket_12_to_4_eliminates_straight_wall_air_cutting_and_uses_tangential_arcs() {
    let src = r#"clearnc v1
program "Rest_Rect_12_to_4" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (140mm, 90mm, 25mm) }
tools {
  tool rough_12 { type: flat_end_mill, dia: 12mm, flutes: 3, flute_len: 25mm, reach: 40mm, center_cutting: true }
  tool rest_4   { type: flat_end_mill, dia: 4mm,  flutes: 3, flute_len: 16mm, reach: 28mm, center_cutting: true }
}
contour main_pocket {
  rect center: (0mm, 0mm), size: (100mm, 60mm), corner_rad: 3mm
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 5mm, jaw_top_z: -20mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "Rough pocket" {
    pocket {
      tool: rough_12, boundary: main_pocket,
      z_top: 0mm, z_bottom: -6mm, step_down: 3mm, step_over: 45%,
      leave_wall: 0.25mm, leave_floor: 0mm,
      entry: helix(dia: 8mm, ramp: 3deg),
      speed: 8000 rpm, feed: 1600 mm/min, coolant: flood
    }
  }
  step "Rest pocket corners" {
    rest_pocket {
      tool: rest_4, boundary: main_pocket, from_tool: rough_12,
      z_top: 0mm, z_bottom: -6mm, step_down: 3mm,
      leave_wall: 0.25mm,
      speed: 12000 rpm, feed: 1000 mm/min, coolant: flood
    }
  }
}
"#;

    let res = compile_verify_and_certify(src, "mitsubishi_m80");
    let moves = &res.motion_plan.as_ref().unwrap().setups[0].moves;

    // Full perimeter of inset wall (95.5 x 55.5) across 2 Z-levels is ~604mm!
    // Stock-aware rest machining cuts ONLY the 4 corners (+ tangential lead-in/out arcs),
    // eliminating >65% of cutting travel!
    let rest_dist = op_xy_cutting_distance(moves, "rest_pocket");
    let full_perimeter_2z = 2.0 * (2.0 * (95.5 + 55.5));
    assert!(
        rest_dist < full_perimeter_2z * 0.35,
        "expected >65% cutting travel reduction vs full perimeter: rest_dist={rest_dist:.1}mm vs full={full_perimeter_2z:.1}mm"
    );
    assert!(
        rest_dist > 30.0,
        "rest_pocket must actually cut all 4 corners (got {rest_dist:.1}mm)"
    );

    // Straight-wall midpoints (0, ±27.75) and (±47.75, 0) must NOT be air-cut!
    let floor_pts = op_points_at_z(moves, "rest_pocket", -6.0);
    assert!(!floor_pts.is_empty());
    for wall_mid in [(0.0, 27.75), (0.0, -27.75), (47.75, 0.0), (-47.75, 0.0)] {
        let min_d = floor_pts
            .iter()
            .map(|p| (p.0 - wall_mid.0).hypot(p.1 - wall_mid.1))
            .fold(f64::INFINITY, f64::min);
        assert!(
            min_d > 20.0,
            "straight wall midpoint {wall_mid:?} should be skipped as air (nearest cut {min_d:.1}mm)"
        );
    }

    // All 4 corners MUST be reached!
    for corner in [(47.0, 27.0), (-47.0, 27.0), (-47.0, -27.0), (47.0, -27.0)] {
        let min_d = floor_pts
            .iter()
            .map(|p| (p.0 - corner.0).hypot(p.1 - corner.1))
            .fold(f64::INFINITY, f64::min);
        assert!(
            min_d < 1.5,
            "corner {corner:?} was not cleaned by rest_pocket (nearest cut {min_d:.2}mm)"
        );
    }

    // Verify concave-arc inverse-radius feed scaling fired on the tight corner arcs
    let rest_arc_feeds: Vec<f64> = moves
        .iter()
        .filter(|m| m.op_kind == "rest_pocket" && matches!(m.kind.as_str(), "arc_ccw" | "arc_cw"))
        .filter_map(|m| m.feed)
        .collect();
    assert!(
        rest_arc_feeds.len() >= 12,
        "expected tangential lead-in/out + corner arcs, got {}",
        rest_arc_feeds.len()
    );
    assert!(
        rest_arc_feeds.iter().any(|&f| f < 500.0),
        "expected concave-arc inverse-radius feed slowdown (<500 mm/min) in R3 corner, got {rest_arc_feeds:?}"
    );
}

#[test]
fn multipass_corner_cusp_peeling_triggers_when_cusp_exceeds_step_over() {
    // Ø16 rougher -> Ø4 rest tool on sharp 90-degree corners (corner_rad: 0mm):
    // Leftover diagonal cusp thickness is ~2.49mm, which exceeds Ø4's step_over (30% = 1.2mm).
    // RestStock2D must peel each corner in multiple progressive radial passes!
    let src = r#"clearnc v1
program "Rest_MultiPass_Peel" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (120mm, 80mm, 24mm) }
tools {
  tool rough_16 { type: flat_end_mill, dia: 16mm, flutes: 3, flute_len: 24mm, reach: 40mm, center_cutting: true }
  tool rest_4   { type: flat_end_mill, dia: 4mm,  flutes: 3, flute_len: 16mm, reach: 28mm, center_cutting: true }
}
contour sharp_pocket {
  rect center: (0mm, 0mm), size: (80mm, 50mm), corner_rad: 0mm
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 5mm, jaw_top_z: -18mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "Rough" {
    pocket {
      tool: rough_16, boundary: sharp_pocket,
      z_top: 0mm, z_bottom: -5mm, step_down: 5mm, step_over: 45%,
      leave_wall: 0.25mm, leave_floor: 0mm,
      entry: helix(dia: 10mm, ramp: 3deg),
      speed: 6500 rpm, feed: 1600 mm/min, coolant: flood
    }
  }
  step "Rest peel" {
    rest_pocket {
      tool: rest_4, boundary: sharp_pocket,
      z_top: 0mm, z_bottom: -5mm, step_down: 5mm, step_over: 30%,
      leave_wall: 0.25mm,
      speed: 12000 rpm, feed: 900 mm/min, coolant: flood
    }
  }
}
"#;

    let res = compile_verify_and_certify(src, "fanuc_mill");
    let moves = &res.motion_plan.as_ref().unwrap().setups[0].moves;

    // Count distinct Z plunges on Z=-5.0 for rest_pocket:
    // With 4 corners and >= 2 radial peel passes per corner, we expect >= 8 plunges (runs)!
    let plunges = moves
        .iter()
        .filter(|m| {
            m.op_kind == "rest_pocket"
                && m.kind == "linear"
                && m.x.is_none()
                && m.y.is_none()
                && m.z.is_some_and(|z| (z + 5.0).abs() < 1e-3)
        })
        .count();
    assert!(
        plunges >= 8,
        "expected multi-pass corner peeling (>= 8 runs for 4 sharp corners with Ø16->Ø4 @ 30% step_over), got {plunges}"
    );

    // Check that near the top-right corner (+40, +25), rest_4 cuts at BOTH an inner peel offset
    // and the final wall offset (37.75, 22.75), AND skips the mid-wall!
    let pts = op_points_at_z(moves, "rest_pocket", -5.0);
    let tr_pts: Vec<(f64, f64)> = pts
        .iter()
        .copied()
        .filter(|&(x, y)| x > 30.0 && y > 15.0)
        .collect();
    let max_x = tr_pts.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
    assert!(
        (max_x - 37.75).abs() < 0.05,
        "final corner pass should reach X=37.75, got {max_x:.3}"
    );
    // Inner peel pass should cut strictly inward of X=37.3 near corner diagonal
    assert!(
        tr_pts.iter().any(|&(x, y)| x > 35.5 && x < 37.2 && y > 20.5 && y < 22.2),
        "expected an inner progressive peel pass before the final corner wall"
    );
    // Sharp-corner feed derating should slow down below programmed 900 mm/min
    let min_cut_feed = moves
        .iter()
        .filter(|m| {
            m.op_kind == "rest_pocket"
                && m.kind == "linear"
                && (m.x.is_some() || m.y.is_some())
        })
        .filter_map(|m| m.feed)
        .fold(f64::INFINITY, f64::min);
    assert!(
        min_cut_feed <= 500.0,
        "expected sharp-corner feed slowdown (<= 500 mm/min), got {min_cut_feed:.1}"
    );
}

#[test]
fn automatic_from_tool_inference_works_and_validator_rejects_orphan_rest_pocket() {
    // 1. Omitting `from_tool:` when a prior larger pocket exists on `cav` compiles cleanly
    //    and produces identical stock-aware corner cutting as explicit `from_tool: rough_12`.
    let make_src = |from_tool_clause: &str| {
        format!(
            r#"clearnc v1
program "Rest_Auto_From_Tool" {{
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}}
stock {{ form: block, size: (120mm, 80mm, 24mm) }}
tools {{
  tool rough_12 {{ type: flat_end_mill, dia: 12mm, flutes: 3, flute_len: 24mm, reach: 40mm, center_cutting: true }}
  tool rest_4   {{ type: flat_end_mill, dia: 4mm,  flutes: 3, flute_len: 16mm, reach: 28mm, center_cutting: true }}
}}
contour cav {{
  rect center: (0mm, 0mm), size: (84mm, 50mm), corner_rad: 3mm
}}
setup "Op 1" (axis: +Z) {{
  workholding {{ type: vise, grip_z: 5mm, jaw_top_z: -18mm }}
  datum {{ x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }}
  safety {{ retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }}
  step "Rough" {{
    pocket {{
      tool: rough_12, boundary: cav,
      z_top: 0mm, z_bottom: -6mm, step_down: 3mm, step_over: 45%,
      leave_wall: 0.25mm, leave_floor: 0mm,
      entry: helix(dia: 8mm),
      speed: 8000 rpm, feed: 1600 mm/min, coolant: flood
    }}
  }}
  step "Rest" {{
    rest_pocket {{
      tool: rest_4, boundary: cav, {from_tool_clause}
      z_top: 0mm, z_bottom: -6mm, step_down: 3mm,
      leave_wall: 0.25mm,
      speed: 12000 rpm, feed: 1000 mm/min, coolant: flood
    }}
  }}
}}
"#
        )
    };

    let res_inferred = compile_verify_and_certify(&make_src(""), "mitsubishi_m80");
    let res_explicit = compile_verify_and_certify(&make_src("from_tool: rough_12,"), "mitsubishi_m80");
    let d_inf = op_xy_cutting_distance(
        &res_inferred.motion_plan.as_ref().unwrap().setups[0].moves,
        "rest_pocket",
    );
    let d_exp = op_xy_cutting_distance(
        &res_explicit.motion_plan.as_ref().unwrap().setups[0].moves,
        "rest_pocket",
    );
    assert!(
        (d_inf - d_exp).abs() < 0.05,
        "inferred from_tool should match explicit from_tool (inferred={d_inf:.2}mm, explicit={d_exp:.2}mm)"
    );

    // 2. Omitting `from_tool:` with NO prior rougher MUST fail static validation cleanly.
    let orphan_src = r#"clearnc v1
program "Rest_Orphan" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (120mm, 80mm, 24mm) }
tools {
  tool rest_4 { type: flat_end_mill, dia: 4mm, flutes: 3, flute_len: 16mm, reach: 28mm, center_cutting: true }
}
contour cav {
  rect center: (0mm, 0mm), size: (84mm, 50mm), corner_rad: 3mm
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 5mm, jaw_top_z: -18mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "Orphan rest" {
    rest_pocket {
      tool: rest_4, boundary: cav,
      z_top: 0mm, z_bottom: -6mm, step_down: 3mm,
      leave_wall: 0.25mm,
      speed: 12000 rpm, feed: 1000 mm/min, coolant: flood
    }
  }
}
"#;
    let res_orphan = compile_program_full(
        orphan_src,
        Some("mitsubishi_m80"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    assert!(
        !res_orphan.ok,
        "rest_pocket without from_tool and without prior rougher must be rejected"
    );
    assert!(
        res_orphan
            .validation
            .diagnostics
            .iter()
            .any(|d| d.rule == "rest_pocket_missing_from_tool"),
        "expected rest_pocket_missing_from_tool diagnostic, got: {:?}",
        res_orphan.validation.diagnostics
    );

    // 3. Explicit unknown `from_tool` is still rejected!
    let bad_ft_res = compile_program_full(
        &make_src("from_tool: nonexistent_tool,"),
        Some("mitsubishi_m80"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    assert!(!bad_ft_res.ok, "unknown explicit from_tool must be rejected");
}

#[test]
fn polygon_dumbbell_and_island_pocket_rest_clears_narrow_neck_and_skips_cleared_walls() {
    // Dumbbell: two 44mm squares joined by a 10mm narrow neck.
    // Ø12 roughs both 44mm squares (cannot fit in the 10mm neck!), then Ø4 rest_pocket
    // must clear the entire 10mm neck + square corners while skipping already-cleared walls!
    let dumbbell_src = r#"clearnc v1
program "Rest_Dumbbell_Neck" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (156mm, 90mm, 24mm) }
tools {
  tool rough_12 { type: flat_end_mill, dia: 12mm, flutes: 3, flute_len: 24mm, reach: 40mm, center_cutting: true }
  tool rest_4   { type: flat_end_mill, dia: 4mm,  flutes: 3, flute_len: 16mm, reach: 28mm, center_cutting: true }
}
contour shape {
  polygon points: [
    (-54mm, -22mm), (-10mm, -22mm), (-10mm, -5mm), (10mm, -5mm),
    (10mm, -22mm), (54mm, -22mm), (54mm, 22mm), (10mm, 22mm),
    (10mm, 5mm), (-10mm, 5mm), (-10mm, 22mm), (-54mm, 22mm)
  ]
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 5mm, jaw_top_z: -18mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "Rough lobes" {
    pocket {
      tool: rough_12, boundary: shape,
      z_top: 0mm, z_bottom: -5mm, step_down: 5mm, step_over: 45%,
      leave_wall: 0.25mm, leave_floor: 0mm,
      entry: helix(dia: 8mm),
      speed: 8000 rpm, feed: 1600 mm/min, coolant: flood
    }
  }
  step "Rest neck and corners" {
    rest_pocket {
      tool: rest_4, boundary: shape,
      z_top: 0mm, z_bottom: -5mm, step_down: 5mm, step_over: 40%,
      leave_wall: 0.25mm,
      speed: 12000 rpm, feed: 1000 mm/min, coolant: flood
    }
  }
}
"#;
    let res = compile_verify_and_certify(dumbbell_src, "mitsubishi_m80");
    let moves = &res.motion_plan.as_ref().unwrap().setups[0].moves;
    let floor_pts = op_points_at_z(moves, "rest_pocket", -5.0);

    // Center of the 10mm narrow neck (0, 0) MUST be cleared by Ø4 (radius 2mm)!
    let neck_near = floor_pts
        .iter()
        .map(|p| p.0.hypot(p.1))
        .fold(f64::INFINITY, f64::min);
    assert!(
        neck_near <= 2.0 + 0.1,
        "10mm narrow neck center (0,0) was left uncut by rest_pocket (nearest pass {neck_near:.2}mm)"
    );

    // Midpoints of the outer far-left (-51.75, 0) and far-right (51.75, 0) walls were ALREADY
    // cleared by Ø12 and must NOT be air-cut!
    for cleared_wall in [(-51.75, 0.0), (51.75, 0.0)] {
        let min_d = floor_pts
            .iter()
            .map(|p| (p.0 - cleared_wall.0).hypot(p.1 - cleared_wall.1))
            .fold(f64::INFINITY, f64::min);
        assert!(
            min_d > 8.0,
            "already-cleared outer lobe wall {cleared_wall:?} should not be air-cut (nearest {min_d:.2}mm)"
        );
    }

    // Island pocket with circular boss + concave L-boss: Ø12 -> Ø4 rest cuts corners + tight boss cusp
    let island_src = r#"clearnc v1
program "Rest_Island_Boss" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (140mm, 90mm, 24mm) }
tools {
  tool rough_12 { type: flat_end_mill, dia: 12mm, flutes: 3, flute_len: 24mm, reach: 40mm, center_cutting: true }
  tool rest_4   { type: flat_end_mill, dia: 4mm,  flutes: 3, flute_len: 16mm, reach: 28mm, center_cutting: true }
}
contour wall {
  rect center: (0mm, 0mm), size: (100mm, 60mm), corner_rad: 3mm
}
contour l_boss {
  polygon points: [(-16mm, -10mm), (10mm, -10mm), (10mm, -2mm), (-6mm, -2mm), (-6mm, 10mm), (-16mm, 10mm)]
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 5mm, jaw_top_z: -18mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "Rough island pocket" {
    pocket {
      tool: rough_12, boundary: wall, islands: [l_boss],
      z_top: 0mm, z_bottom: -5mm, step_down: 5mm, step_over: 45%,
      leave_wall: 0.25mm, leave_floor: 0mm,
      entry: helix(dia: 6mm),
      speed: 8000 rpm, feed: 1600 mm/min, coolant: flood
    }
  }
  step "Rest island pocket" {
    rest_pocket {
      tool: rest_4, boundary: wall, islands: [l_boss],
      z_top: 0mm, z_bottom: -5mm, step_down: 5mm, step_over: 40%,
      leave_wall: 0.25mm,
      speed: 12000 rpm, feed: 1000 mm/min, coolant: flood
    }
  }
}
"#;
    let res_isl = compile_verify_and_certify(island_src, "mitsubishi_m80");
    let isl_moves = &res_isl.motion_plan.as_ref().unwrap().setups[0].moves;
    let isl_pts = op_points_at_z(isl_moves, "rest_pocket", -5.0);

    // Concave re-entrant corner of L-boss at (-6, -2): Ø4 center reaches (-6 + 2.25, -2 + 2.25) = (-3.75, +0.25)
    let boss_corner_near = isl_pts
        .iter()
        .map(|p| (p.0 + 3.75).hypot(p.1 - 0.25))
        .fold(f64::INFINITY, f64::min);
    assert!(
        boss_corner_near < 1.0,
        "concave re-entrant corner of L-boss was not rest-machined (nearest pass {boss_corner_near:.2}mm)"
    );
    let isl_dist = op_xy_cutting_distance(isl_moves, "rest_pocket");
    assert!(
        isl_dist < 140.0,
        "expected island rest_pocket to skip cleared walls and open boss flanks (got {isl_dist:.1}mm)"
    );
}

#[test]
fn z_interval_tracking_clips_roughed_levels_and_cuts_deeper_levels_fully() {
    // Prior pocket only clears down to -4mm; rest_pocket runs to -8mm (step_down: 4mm).
    // Z = -4mm MUST cut only the 4 corners; Z = -8mm MUST cut the entire perimeter!
    let src = r#"clearnc v1
program "Rest_Z_Interval" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (120mm, 80mm, 24mm) }
tools {
  tool rough_12 { type: flat_end_mill, dia: 12mm, flutes: 3, flute_len: 24mm, reach: 40mm, center_cutting: true }
  tool rest_4   { type: flat_end_mill, dia: 4mm,  flutes: 3, flute_len: 16mm, reach: 28mm, center_cutting: true }
}
contour cav {
  rect center: (0mm, 0mm), size: (80mm, 50mm), corner_rad: 3mm
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 5mm, jaw_top_z: -18mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "Shallow rough" {
    pocket {
      tool: rough_12, boundary: cav,
      z_top: 0mm, z_bottom: -4mm, step_down: 4mm, step_over: 45%,
      leave_wall: 0.25mm, leave_floor: 0mm,
      entry: helix(dia: 8mm),
      speed: 8000 rpm, feed: 1600 mm/min, coolant: flood
    }
  }
  step "Deeper rest" {
    rest_pocket {
      tool: rest_4, boundary: cav,
      z_top: 0mm, z_bottom: -8mm, step_down: 4mm,
      leave_wall: 0.25mm,
      speed: 12000 rpm, feed: 1000 mm/min, coolant: flood
    }
  }
}
"#;
    let res = compile_verify_and_certify(src, "mitsubishi_m80");
    let moves = &res.motion_plan.as_ref().unwrap().setups[0].moves;

    let z4_pts = op_points_at_z(moves, "rest_pocket", -4.0);
    let z8_pts = op_points_at_z(moves, "rest_pocket", -8.0);
    // At Z=-4, straight-wall midpoint (0, 22.75) must be skipped (already roughed)
    let mid_d_z4 = z4_pts
        .iter()
        .map(|p| p.0.hypot(p.1 - 22.75))
        .fold(f64::INFINITY, f64::min);
    assert!(
        mid_d_z4 > 15.0,
        "Z=-4 straight wall midpoint should be skipped (nearest {mid_d_z4:.2}mm)"
    );
    // At Z=-8 (below rough_12's -4mm floor!), straight-wall midpoint (0, 22.75) MUST be cut!
    let mid_d_z8 = z8_pts
        .iter()
        .map(|p| p.0.hypot(p.1 - 22.75))
        .fold(f64::INFINITY, f64::min);
    assert!(
        mid_d_z8 < 0.25,
        "Z=-8 unroughed wall midpoint MUST be cut (nearest {mid_d_z8:.2}mm)"
    );
}

#[test]
fn drill_relief_and_chained_rest_pockets_are_tracked_by_rest_stock2d() {
    // 1. Pre-drilling a Ø10 relief hole at the top-right corner of a 60x40 R5-cornered pocket
    //    (center at (25, 15)) clears the top-right corner before rest_pocket runs, so rest_pocket
    //    only cuts the other 3 corners!
    let drill_src = r#"clearnc v1
program "Rest_With_Corner_Drill" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (100mm, 80mm, 24mm) }
tools {
  tool drill_10 { type: twist_drill,   dia: 10mm, angle: 118deg, max_depth: 30mm }
  tool rough_12 { type: flat_end_mill, dia: 12mm, flutes: 3, flute_len: 24mm, reach: 40mm, center_cutting: true }
  tool rest_4   { type: flat_end_mill, dia: 4mm,  flutes: 3, flute_len: 16mm, reach: 28mm, center_cutting: true }
}
contour cav {
  rect center: (0mm, 0mm), size: (60mm, 40mm), corner_rad: 5mm
}
points tr_corner { (25mm, 15mm) }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 5mm, jaw_top_z: -18mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "Drill top-right corner relief" {
    drill {
      tool: drill_10, at: tr_corner,
      z_top: 0mm, depth: 10mm, peck: 4mm,
      speed: 2400 rpm, feed: 350 mm/min, coolant: flood
    }
  }
  step "Rough pocket" {
    pocket {
      tool: rough_12, boundary: cav,
      z_top: 0mm, z_bottom: -5mm, step_down: 5mm, step_over: 45%,
      leave_wall: 0.25mm, leave_floor: 0mm,
      entry: helix(dia: 6mm),
      speed: 8000 rpm, feed: 1600 mm/min, coolant: flood
    }
  }
  step "Rest corners" {
    rest_pocket {
      tool: rest_4, boundary: cav,
      z_top: 0mm, z_bottom: -5mm, step_down: 5mm,
      leave_wall: 0.25mm,
      speed: 12000 rpm, feed: 1000 mm/min, coolant: flood
    }
  }
}
"#;
    let res = compile_verify_and_certify(drill_src, "mitsubishi_m80");
    let moves = &res.motion_plan.as_ref().unwrap().setups[0].moves;
    let floor_pts = op_points_at_z(moves, "rest_pocket", -5.0);

    // Top-right corner (+25, +15) was already cleared by Ø10 drill -> skipped by rest_pocket!
    let tr_near = floor_pts
        .iter()
        .map(|p| (p.0 - 25.0).hypot(p.1 - 15.0))
        .fold(f64::INFINITY, f64::min);
    assert!(
        tr_near > 5.0,
        "pre-drilled top-right corner should be skipped by rest_pocket (nearest {tr_near:.2}mm)"
    );
    // Other 3 corners MUST still be rest-machined!
    for c in [(-25.0, 15.0), (-25.0, -15.0), (25.0, -15.0)] {
        let near = floor_pts
            .iter()
            .map(|p| (p.0 - c.0).hypot(p.1 - c.1))
            .fold(f64::INFINITY, f64::min);
        assert!(
            near < 3.5,
            "undrilled corner {c:?} must still be rest-machined (nearest {near:.2}mm)"
        );
    }

    // 2. Chained Ø12 -> Ø6 -> Ø3 rest machining (both rest_pockets omitting `from_tool`)
    let chain_src = r#"clearnc v1
program "Rest_Chain_12_6_3" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (100mm, 80mm, 24mm) }
tools {
  tool rough_12 { type: flat_end_mill, dia: 12mm, flutes: 3, flute_len: 24mm, reach: 40mm, center_cutting: true }
  tool rest_6   { type: flat_end_mill, dia: 6mm,  flutes: 3, flute_len: 18mm, reach: 30mm, center_cutting: true }
  tool rest_3   { type: flat_end_mill, dia: 3mm,  flutes: 3, flute_len: 10mm, reach: 15mm, center_cutting: true }
}
contour cav {
  rect center: (0mm, 0mm), size: (70mm, 44mm), corner_rad: 2mm
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 5mm, jaw_top_z: -18mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "Rough" {
    pocket {
      tool: rough_12, boundary: cav,
      z_top: 0mm, z_bottom: -5mm, step_down: 5mm, step_over: 45%,
      leave_wall: 0.25mm, leave_floor: 0mm,
      entry: helix(dia: 8mm),
      speed: 8000 rpm, feed: 1600 mm/min, coolant: flood
    }
  }
  step "Rest 6mm" {
    rest_pocket {
      tool: rest_6, boundary: cav,
      z_top: 0mm, z_bottom: -5mm, step_down: 5mm,
      leave_wall: 0.25mm,
      speed: 10000 rpm, feed: 1200 mm/min, coolant: flood
    }
  }
  step "Rest 3mm" {
    rest_pocket {
      tool: rest_3, boundary: cav,
      z_top: 0mm, z_bottom: -5mm, step_down: 5mm,
      leave_wall: 0.25mm,
      speed: 14000 rpm, feed: 800 mm/min, coolant: flood
    }
  }
}
"#;
    let res_chain = compile_verify_and_certify(chain_src, "mitsubishi_m80");
    let chain_moves = &res_chain.motion_plan.as_ref().unwrap().setups[0].moves;
    let rest6_moves: Vec<Move> = chain_moves
        .iter()
        .filter(|m| m.step_title == "Rest 6mm")
        .cloned()
        .collect();
    let rest3_moves: Vec<Move> = chain_moves
        .iter()
        .filter(|m| m.step_title == "Rest 3mm")
        .cloned()
        .collect();
    let d6 = op_xy_cutting_distance(&rest6_moves, "rest_pocket");
    let d3 = op_xy_cutting_distance(&rest3_moves, "rest_pocket");
    assert!(d6 > 15.0 && d3 > 10.0, "both chained rest passes must cut corners (d6={d6:.1}, d3={d3:.1})");
    assert!(
        d3 < d6,
        "second chained rest pass (Ø3 after Ø6) should cut strictly less material than Ø6 after Ø12 (d3={d3:.1}mm vs d6={d6:.1}mm)"
    );
}
