//! Integration tests for Shortest-Path Hole Ordering & Smart Clamp/Boss-Aware Low-Plane Hopping.

use clearnc::{
    certify_program, compile_program_full, validate_source, CertifyExecOptions, CertifyRequest,
    CompiledGcode, MotionPlan,
};

fn extract_setup1(gcode: &Option<CompiledGcode>) -> String {
    match gcode.as_ref().expect("compiled gcode") {
        CompiledGcode::Setups(map) => map.get("setup_1").expect("setup_1 G-code").clone(),
        CompiledGcode::Single(s) => s.clone(),
    }
}

fn assert_certified(src: &str, controller: &str, gcode: &str) {
    let req: CertifyRequest = serde_json::from_value(serde_json::json!({
        "source": src,
        "controller": controller,
        "gcode_override": gcode,
        "program_number": 2001,
        "optimize_tool_changes": true
    }))
    .expect("valid CertifyRequest JSON");
    let report = certify_program(
        &req,
        &CertifyExecOptions {
            force_wasm_engine: true,
            ..Default::default()
        },
    );
    assert!(
        report.ok,
        "Formal certification failed for '{controller}':\n{:#?}\nG-code:\n{gcode}",
        report.failures
    );
}

fn hole_visit_sequence(plan: &MotionPlan, op_kind: &str) -> Vec<(f64, f64)> {
    plan.setups[0]
        .moves
        .iter()
        .filter(|m| {
            m.op_kind == op_kind
                && matches!(m.kind.as_str(), "cycle_drill" | "cycle_peck" | "cycle_tap")
        })
        .map(|m| (m.x.unwrap(), m.y.unwrap()))
        .collect()
}

fn path_distance(pts: &[(f64, f64)]) -> f64 {
    pts.windows(2)
        .map(|w| ((w[1].0 - w[0].0).powi(2) + (w[1].1 - w[0].1).powi(2)).sqrt())
        .sum()
}

fn canonical_point_set(pts: &[(f64, f64)]) -> Vec<(i64, i64)> {
    let mut out: Vec<(i64, i64)> = pts
        .iter()
        .map(|&(x, y)| ((x * 100.0).round() as i64, (y * 100.0).round() as i64))
        .collect();
    out.sort();
    out
}

#[test]
fn scrambled_12_hole_grid_reduces_rapid_travel_and_keeps_paired_ops_deterministic() {
    // 12-hole 4x3 grid declared in deliberately scrambled cross-plate order
    let scrambled = [
        (-60.0, -30.0),
        (60.0, 30.0),
        (-20.0, -30.0),
        (20.0, 30.0),
        (60.0, -30.0),
        (-60.0, 30.0),
        (20.0, -30.0),
        (-20.0, 30.0),
        (-60.0, 0.0),
        (60.0, 0.0),
        (-20.0, 0.0),
        (20.0, 0.0),
    ];
    let naive_dist = path_distance(&scrambled);

    let src = r#"clearnc v1
program "scrambled_12_holes" {
  flavor: mill_3axis
  units: metric
  material: "Aluminum 6061-T6"
}
stock { form: block, size: (160mm, 100mm, 25mm) }

tools {
  tool spot_10 { pocket: 1, type: spot_drill,  dia: 10mm,  angle: 90deg, reach: 35mm }
  tool drill_5 { pocket: 2, type: twist_drill, dia: 5.0mm, max_depth: 35mm }
  tool tap_m6  { pocket: 3, type: rigid_tap,   spec: "M6x1.0", lead_threads: 2.5, max_depth: 25mm }
}

points manifold_holes {
  (-60mm, -30mm), (60mm, 30mm), (-20mm, -30mm), (20mm, 30mm),
  (60mm, -30mm), (-60mm, 30mm), (20mm, -30mm), (-20mm, 30mm),
  (-60mm, 0mm), (60mm, 0mm), (-20mm, 0mm), (20mm, 0mm)
}

setup "Top" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -20mm }
  datum { work_offset: "G54", x_zero: center, y_zero: center, z_zero: top_of_part }
  safety { retract_z: 30mm, clearance_z: 2mm }

  step "Spot, Drill & Tap 12 Holes" {
    spot_drill { tool: spot_10, at: manifold_holes, z_top: 0mm, depth: 3.0mm, speed: 4500 rpm, feed: 350 mm/min, coolant: flood }
    drill      { tool: drill_5, at: manifold_holes, z_top: 0mm, depth: 16mm, peck: 4mm, speed: 5000 rpm, feed: 500 mm/min, coolant: flood }
    tap        { tool: tap_m6,  at: manifold_holes, z_top: 0mm, depth: 12mm, speed: 800 rpm, coolant: flood }
  }
}
"#;

    let res = compile_program_full(
        src,
        Some("mitsubishi_m80"),
        None,
        Some(2001),
        Some(true),
        Some("standard"),
    );
    assert!(
        res.ok,
        "Expected clean compilation, got: {}",
        res.validation.format_human()
    );
    let sim = res.simulation.as_ref().expect("sim");
    assert_eq!(sim.collision_count, 0, "Unexpected collisions: {:?}", sim.collisions);
    let gv = res.gcode_verification.as_ref().expect("gcode_verify");
    assert!(gv.ok && gv.sim_collisions_total == 0, "gcode_verify failed: {:?}", gv.issues);

    let plan = res.motion_plan.as_ref().expect("plan");
    let spot_seq = hole_visit_sequence(plan, "spot_drill");
    let drill_seq = hole_visit_sequence(plan, "drill");
    let tap_seq = hole_visit_sequence(plan, "tap");

    assert_eq!(spot_seq.len(), 12);
    assert_eq!(drill_seq.len(), 12);
    assert_eq!(tap_seq.len(), 12);

    // Exact same set of 12 holes drilled
    assert_eq!(canonical_point_set(&spot_seq), canonical_point_set(&scrambled));
    assert_eq!(canonical_point_set(&drill_seq), canonical_point_set(&scrambled));
    assert_eq!(canonical_point_set(&tap_seq), canonical_point_set(&scrambled));

    // Paired hole ops (spot_drill -> drill -> tap) follow the exact same deterministic order
    assert_eq!(spot_seq, drill_seq, "spot_drill and drill should follow identical optimal tour");
    assert_eq!(drill_seq, tap_seq, "drill and tap should follow identical optimal tour");

    // Measurably shorter XY rapid travel (>= 30% reduction; actually > 55% on this scrambled grid!)
    let opt_dist = path_distance(&drill_seq);
    let reduction = 1.0 - (opt_dist / naive_dist);
    assert!(
        reduction >= 0.30,
        "Expected >= 30% XY travel reduction, got {:.1}% (naive={naive_dist:.1}mm, opt={opt_dist:.1}mm)",
        reduction * 100.0
    );

    let nc = extract_setup1(&res.gcode);
    assert_certified(src, "mitsubishi_m80", &nc);
}

#[test]
fn strict_tool_order_and_op_order_preserve_exact_written_sequence() {
    let expected = vec![
        (-60.0, -30.0),
        (60.0, 30.0),
        (-20.0, -30.0),
        (20.0, 30.0),
        (60.0, -30.0),
        (-60.0, 30.0),
    ];

    // 1. Program-level `tool_order: strict`
    let src_prog_strict = r#"clearnc v1
program "strict_prog_holes" {
  flavor: mill_3axis
  units: metric
  material: "Aluminum 6061-T6"
  tool_order: strict
}
stock { form: block, size: (160mm, 100mm, 25mm) }
tools {
  tool drill_5 { pocket: 1, type: twist_drill, dia: 5.0mm, max_depth: 35mm }
}
setup "Top" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -20mm }
  datum { work_offset: "G54", x_zero: center, y_zero: center, z_zero: top_of_part }
  safety { retract_z: 30mm, clearance_z: 2mm }
  step "Strict Program Order" {
    drill {
      tool: drill_5,
      at: [(-60mm, -30mm), (60mm, 30mm), (-20mm, -30mm), (20mm, 30mm), (60mm, -30mm), (-60mm, 30mm)],
      z_top: 0mm, depth: 12mm, speed: 5000 rpm, feed: 500 mm/min, coolant: flood
    }
  }
}
"#;
    let res1 = compile_program_full(
        src_prog_strict,
        Some("fanuc_mill"),
        None,
        Some(2002),
        Some(true),
        Some("standard"),
    );
    assert!(res1.ok, "{}", res1.validation.format_human());
    let seq1 = hole_visit_sequence(res1.motion_plan.as_ref().unwrap(), "drill");
    assert_eq!(seq1, expected, "tool_order: strict must preserve exact user hole order");

    // 2. Op-level `order: strict` inside a default batched program
    let src_op_strict = r#"clearnc v1
program "strict_op_holes" {
  flavor: mill_3axis
  units: metric
  material: "Aluminum 6061-T6"
}
stock { form: block, size: (160mm, 100mm, 25mm) }
tools {
  tool drill_5 { pocket: 1, type: twist_drill, dia: 5.0mm, max_depth: 35mm }
}
setup "Top" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -20mm }
  datum { work_offset: "G54", x_zero: center, y_zero: center, z_zero: top_of_part }
  safety { retract_z: 30mm, clearance_z: 2mm }
  step "Strict Op Order" {
    drill {
      tool: drill_5,
      at: [(-60mm, -30mm), (60mm, 30mm), (-20mm, -30mm), (20mm, 30mm), (60mm, -30mm), (-60mm, 30mm)],
      order: strict,
      z_top: 0mm, depth: 12mm, speed: 5000 rpm, feed: 500 mm/min, coolant: flood
    }
  }
}
"#;
    let res2 = compile_program_full(
        src_op_strict,
        Some("fanuc_mill"),
        None,
        Some(2003),
        Some(true),
        Some("standard"),
    );
    assert!(res2.ok, "{}", res2.validation.format_human());
    let seq2 = hole_visit_sequence(res2.motion_plan.as_ref().unwrap(), "drill");
    assert_eq!(seq2, expected, "op-level order: strict must preserve exact user hole order");

    // 3. Invalid `order` value is rejected by validator
    let src_bad_order = src_op_strict.replace("order: strict", "order: random_walk");
    let (val, _) = validate_source(&src_bad_order);
    assert!(
        !val.ok() && val.diagnostics.iter().any(|d| d.rule == "invalid_hole_order"),
        "Expected invalid_hole_order error, got: {:?}",
        val.diagnostics
    );
}

#[test]
fn unobstructed_plate_uses_low_r_plane_g99_while_strap_clamp_forces_safe_high_retract_and_certifies() {
    // A. Unobstructed multi-hole plate -> G99 low-plane hopping between holes + full retract_z at end
    let unobstructed_src = r#"clearnc v1
program "unobstructed_plate" {
  flavor: mill_3axis
  units: metric
  material: "Aluminum 6061-T6"
}
stock { form: block, size: (180mm, 100mm, 25mm) }
tools {
  tool drill_8 { pocket: 1, type: twist_drill, dia: 8.0mm, max_depth: 40mm }
}
setup "Top" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -20mm }
  datum { work_offset: "G54", x_zero: center, y_zero: center, z_zero: top_of_part }
  safety { retract_z: 30mm, clearance_z: 2mm }

  step "Drill 4 Unobstructed Holes" {
    drill {
      tool: drill_8,
      at: [(-60mm, 0mm), (-20mm, 0mm), (20mm, 0mm), (60mm, 0mm)],
      z_top: 0mm, depth: 15mm, peck: 5mm, speed: 3200 rpm, feed: 320 mm/min, coolant: flood
    }
  }
}
"#;
    let res_clear = compile_program_full(
        unobstructed_src,
        Some("fanuc_mill"),
        None,
        Some(2004),
        Some(true),
        Some("standard"),
    );
    assert!(res_clear.ok, "{}", res_clear.validation.format_human());
    assert_eq!(res_clear.simulation.as_ref().unwrap().collision_count, 0);
    assert!(res_clear.gcode_verification.as_ref().unwrap().ok);
    let nc_clear = extract_setup1(&res_clear.gcode);
    assert!(
        nc_clear.contains("G99 G83"),
        "Unobstructed multi-hole plate must use G99 R-plane hopping:\n{nc_clear}"
    );
    assert!(
        !nc_clear.contains("G98 G83"),
        "Unobstructed multi-hole plate should not retract to G98 between unobstructed holes:\n{nc_clear}"
    );
    assert!(
        nc_clear.contains("G80\nG00 Z30."),
        "Unobstructed plate must still retract to full retract_z (Z30.) after G80:\n{nc_clear}"
    );
    assert_certified(unobstructed_src, "fanuc_mill", &nc_clear);

    // B. Two-hole plate WITH a tall strap clamp directly between the holes -> switches to G98!
    let clamped_2_src = r#"clearnc v1
program "clamped_two_holes" {
  flavor: mill_3axis
  units: metric
  material: "Aluminum 6061-T6"
}
stock { form: block, size: (180mm, 100mm, 25mm) }
tools {
  tool drill_8 { pocket: 1, type: twist_drill, dia: 8.0mm, max_depth: 40mm }
}
setup "Top" (axis: +Z) {
  workholding {
    type: strap_clamps
    keep_out: [
      clamp(name: "center_strap", center: (0mm, 0mm), size: (26mm, 60mm), z_top: 18mm)
    ]
  }
  datum { work_offset: "G54", x_zero: center, y_zero: center, z_zero: top_of_part }
  safety { retract_z: 30mm, clearance_z: 2mm }

  step "Drill Across Center Strap Clamp" {
    drill {
      tool: drill_8,
      at: [(-50mm, 0mm), (50mm, 0mm)],
      z_top: 0mm, depth: 15mm, peck: 5mm, speed: 3200 rpm, feed: 320 mm/min, coolant: flood
    }
  }
}
"#;
    let res_clamp2 = compile_program_full(
        clamped_2_src,
        Some("fanuc_mill"),
        None,
        Some(2005),
        Some(true),
        Some("standard"),
    );
    assert!(res_clamp2.ok, "{}", res_clamp2.validation.format_human());
    assert_eq!(
        res_clamp2.simulation.as_ref().unwrap().collision_count,
        0,
        "Expected 0 collisions over center strap clamp: {:?}",
        res_clamp2.simulation.as_ref().unwrap().collisions
    );
    let gv2 = res_clamp2.gcode_verification.as_ref().unwrap();
    assert!(gv2.ok && gv2.sim_collisions_total == 0, "gcode_verify failed: {:?}", gv2.issues);
    let nc_clamp2 = extract_setup1(&res_clamp2.gcode);
    assert!(
        nc_clamp2.contains("G98 G83"),
        "Strap clamp between holes must force safe G98 high retract:\n{nc_clamp2}"
    );
    assert_certified(clamped_2_src, "fanuc_mill", &nc_clamp2);

    // C. 4-hole plate (2 left + 2 right) split by a center strap clamp, including rigid tap,
    // verified across Fanuc, Siemens 840D, and Okuma OSP-M!
    let clamped_4_src = r#"clearnc v1
program "clamped_four_holes_drill_tap" {
  flavor: mill_3axis
  units: metric
  material: "Aluminum 6061-T6"
}
stock { form: block, size: (180mm, 100mm, 25mm) }
tools {
  tool drill_5 { pocket: 1, type: twist_drill, dia: 5.0mm, max_depth: 35mm }
  tool tap_m6  { pocket: 2, type: rigid_tap,   spec: "M6x1.0", lead_threads: 2.5, max_depth: 25mm }
}
setup "Top" (axis: +Z) {
  workholding {
    type: strap_clamps
    keep_out: [
      clamp(name: "center_strap", center: (0mm, 0mm), size: (26mm, 60mm), z_top: 18mm)
    ]
  }
  datum { work_offset: "G54", x_zero: center, y_zero: center, z_zero: top_of_part }
  safety { retract_z: 30mm, clearance_z: 2mm }

  step "Drill & Tap Split by Center Clamp" {
    drill {
      tool: drill_5,
      at: [(-60mm, 0mm), (-30mm, 0mm), (30mm, 0mm), (60mm, 0mm)],
      z_top: 0mm, depth: 16mm, peck: 4mm, speed: 5000 rpm, feed: 500 mm/min, coolant: flood
    }
    tap {
      tool: tap_m6,
      at: [(-60mm, 0mm), (-30mm, 0mm), (30mm, 0mm), (60mm, 0mm)],
      z_top: 0mm, depth: 12mm, speed: 800 rpm, coolant: flood
    }
  }
}
"#;
    for ctrl in ["fanuc_mill", "siemens_828d_mill", "okuma_genos_m560v"] {
        let res4 = compile_program_full(
            clamped_4_src,
            Some(ctrl),
            None,
            Some(2006),
            Some(true),
            Some("standard"),
        );
        assert!(res4.ok, "{ctrl}: {}", res4.validation.format_human());
        let sim4 = res4.simulation.as_ref().unwrap();
        assert_eq!(
            sim4.collision_count, 0,
            "{ctrl}: unexpected collisions: {:?}",
            sim4.collisions
        );
        let gv4 = res4.gcode_verification.as_ref().unwrap();
        assert!(
            gv4.ok && gv4.sim_collisions_total == 0,
            "{ctrl}: gcode_verify failed: {:?}",
            gv4.issues
        );
        let nc4 = extract_setup1(&res4.gcode);
        if ctrl == "fanuc_mill" {
            // Left pair hops low (G99), retracts cleanly to Z30. over center_strap, then right pair hops low (G99)!
            assert!(
                nc4.contains("G99 G83 X-60. Y0.") && nc4.contains("G80\nG00 Z30.\nX30. Y0."),
                "Expected G99 on unobstructed pairs + high Z30. retract over center strap:\n{nc4}"
            );
        }
        assert_certified(clamped_4_src, ctrl, &nc4);
    }
}

#[test]
fn pocket_floor_holes_below_clearance_z_force_safe_g98_and_certify() {
    // Holes drilled on a pocket floor (z_top: -10mm -> r_plane = -8mm < clearance_z = 2mm)
    // around a raised central boss must ALWAYS retract to full retract_z (G98) so
    // Lean 4 `RAPID_LATERAL_BELOW_CLEARANCE` is never violated and the boss is cleared.
    let src = r#"clearnc v1
program "pocket_floor_holes" {
  flavor: mill_3axis
  units: metric
  material: "Aluminum 6061-T6"
}
stock { form: block, size: (140mm, 100mm, 30mm) }
tools {
  tool rough_12 { pocket: 1, type: flat_end_mill, dia: 12mm, flutes: 3, flute_len: 28mm, reach: 45mm, center_cutting: true }
  tool drill_5  { pocket: 2, type: twist_drill,   dia: 5.0mm, max_depth: 35mm }
}
contour main_pocket { rect center: (0mm, 0mm), size: (110mm, 70mm), corner_rad: 8mm }
contour center_boss { circle center: (0mm, 0mm), dia: 24mm }

setup "Top" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -25mm }
  datum { work_offset: "G54", x_zero: center, y_zero: center, z_zero: top_of_part }
  safety { retract_z: 30mm, clearance_z: 2mm }

  step "Rough Pocket Around Boss" {
    pocket {
      tool: rough_12, boundary: main_pocket, islands: [center_boss],
      z_top: 0mm, z_bottom: -10mm, step_down: 5mm, step_over: 45%,
      entry: helix(dia: 10mm, ramp: 3deg), speed: 8000 rpm, feed: 1600 mm/min, coolant: flood
    }
  }
  step "Drill Pocket Floor Holes" {
    drill {
      tool: drill_5,
      at: [(-35mm, 0mm), (35mm, 0mm), (35mm, 20mm), (-35mm, 20mm)],
      z_top: -10mm, depth: 10mm, speed: 5000 rpm, feed: 500 mm/min, coolant: flood
    }
  }
}
"#;
    let res = compile_program_full(
        src,
        Some("fanuc_mill"),
        None,
        Some(2007),
        Some(true),
        Some("standard"),
    );
    assert!(res.ok, "{}", res.validation.format_human());
    assert_eq!(res.simulation.as_ref().unwrap().collision_count, 0);
    let gv = res.gcode_verification.as_ref().unwrap();
    assert!(gv.ok && gv.sim_collisions_total == 0, "gcode_verify failed: {:?}", gv.issues);
    let nc = extract_setup1(&res.gcode);
    assert!(
        nc.contains("G98 G81"),
        "Holes with r_plane < clearance_z must force G98 high retract:\n{nc}"
    );
    assert!(
        !nc.contains("G99 G81"),
        "Holes with r_plane < clearance_z must NEVER emit G99:\n{nc}"
    );
    assert_certified(src, "fanuc_mill", &nc);
}

#[test]
fn multi_hole_thread_milling_gets_shortest_path_ordering_and_certifies() {
    let scrambled = [
        (-50.0, -25.0),
        (50.0, 25.0),
        (0.0, -25.0),
        (0.0, 25.0),
        (50.0, -25.0),
        (-50.0, 25.0),
    ];
    let naive_dist = path_distance(&scrambled);

    let src = r#"clearnc v1
program "multi_hole_thread_mill_opt" {
  flavor: mill_3axis
  units: metric
  material: "Aluminum 6061-T6"
}
stock { form: block, size: (150mm, 90mm, 25mm) }
tools {
  tool drill_68 { pocket: 1, type: twist_drill, dia: 6.8mm, reach: 45mm, material: carbide }
  tool tm_m8    { pocket: 2, type: thread_mill, dia: 6.0mm, pitch: 1.25mm, flutes: 3, teeth: 1, reach: 24mm, material: coated_carbide, comp_mode: wear }
}
points m8_holes {
  (-50mm, -25mm), (50mm, 25mm), (0mm, -25mm),
  (0mm, 25mm), (50mm, -25mm), (-50mm, 25mm)
}
setup "Top" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -20mm }
  datum { work_offset: "G54", x_zero: center, y_zero: center, z_zero: top_of_part }
  safety { retract_z: 30mm, clearance_z: 2mm }

  step "Drill M8 Pilots" {
    drill { tool: drill_68, at: m8_holes, z_top: 0mm, depth: 16mm, peck: 4mm, speed: 4500 rpm, feed: 450 mm/min, coolant: flood }
  }
  step "Thread Mill 6 M8 Holes" {
    thread_mill {
      tool: tm_m8,
      at: m8_holes,
      spec: "M8x1.25",
      z_top: 0mm,
      depth: 12mm,
      side: inside,
      hand: right,
      passes: 1,
      comp_mode: wear,
      speed: 7000 rpm,
      feed: 600 mm/min,
      coolant: flood
    }
  }
}
"#;
    let res = compile_program_full(
        src,
        Some("mitsubishi_m80"),
        None,
        Some(2008),
        Some(true),
        Some("standard"),
    );
    assert!(res.ok, "{}", res.validation.format_human());
    assert_eq!(res.simulation.as_ref().unwrap().collision_count, 0);
    let gv = res.gcode_verification.as_ref().unwrap();
    assert!(gv.ok && gv.sim_collisions_total == 0, "gcode_verify failed: {:?}", gv.issues);

    // Extract hole center visit sequence from CAD hole events emitted by thread_mill
    let plan = res.motion_plan.as_ref().unwrap();
    let tm_seq: Vec<(f64, f64)> = plan.setups[0]
        .moves
        .iter()
        .filter(|m| {
            m.op_kind == "thread_mill"
                && m.meta
                    .get("cad_event")
                    .and_then(|ev| ev.get("hole_kind"))
                    .and_then(|k| k.as_str())
                    == Some("thread_mill")
        })
        .map(|m| {
            let ev = &m.meta["cad_event"];
            (ev["x"].as_f64().unwrap(), ev["y"].as_f64().unwrap())
        })
        .collect();
    assert_eq!(tm_seq.len(), 6);
    assert_eq!(canonical_point_set(&tm_seq), canonical_point_set(&scrambled));

    let drill_seq = hole_visit_sequence(plan, "drill");
    assert_eq!(
        tm_seq, drill_seq,
        "thread_mill and pilot drill on the same hole set should follow the same deterministic optimal tour"
    );

    let opt_dist = path_distance(&tm_seq);
    let reduction = 1.0 - (opt_dist / naive_dist);
    assert!(
        reduction >= 0.30,
        "Expected >= 30% XY travel reduction for thread_mill, got {:.1}% (naive={naive_dist:.1}mm, opt={opt_dist:.1}mm)",
        reduction * 100.0
    );

    let nc = extract_setup1(&res.gcode);
    assert_certified(src, "mitsubishi_m80", &nc);
}

#[test]
fn apply_grid_pattern_coalesces_into_snake_tour_with_g99_hopping() {
    let src = r#"clearnc v1
program "grid_snake_opt" {
  flavor: mill_3axis
  units: metric
  material: "Aluminum 6061-T6"
}
stock { form: block, size: (180mm, 120mm, 25mm) }
tools {
  tool drill_6 { pocket: 1, type: twist_drill, dia: 6.0mm, max_depth: 35mm }
}
setup "Top" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -20mm }
  datum { work_offset: "G54", x_zero: center, y_zero: center, z_zero: top_of_part }
  safety { retract_z: 30mm, clearance_z: 2mm }

  step "Drill 4x3 Grid" {
    apply grid(origin: (-60mm, -30mm), nx: 4, ny: 3, dx: 40mm, dy: 30mm) {
      drill {
        tool: drill_6, at: [(0mm, 0mm)], z_top: 0mm, depth: 12mm,
        speed: 4500 rpm, feed: 450 mm/min, coolant: flood
      }
    }
  }
}
"#;
    let res = compile_program_full(
        src,
        Some("fanuc_mill"),
        None,
        Some(2009),
        Some(true),
        Some("standard"),
    );
    assert!(res.ok, "{}", res.validation.format_human());
    assert_eq!(res.simulation.as_ref().unwrap().collision_count, 0);
    assert!(res.gcode_verification.as_ref().unwrap().ok);

    let seq = hole_visit_sequence(res.motion_plan.as_ref().unwrap(), "drill");
    assert_eq!(seq.len(), 12);
    // Naive column-major 4x3 grid travel = 4*(2*30) + 3*sqrt(40^2+60^2) = 240 + 216.33 = 456.33mm.
    // Optimal snake tour = 4*(2*30) + 3*40 = 360.0mm!
    let opt_dist = path_distance(&seq);
    assert!(
        opt_dist <= 365.0,
        "Expected optimal snake travel <= 365mm on 4x3 grid (vs 456.3mm naive), got {opt_dist:.1}mm"
    );

    let nc = extract_setup1(&res.gcode);
    assert!(nc.contains("G99 G81"), "Expected G99 low-plane hopping on unobstructed grid:\n{nc}");
    assert_certified(src, "fanuc_mill", &nc);
}
