//! Comprehensive integration tests for Native Helical Thread Milling in ClearNC.

use clearnc::{
    certify_program, compile_program, compile_program_full, validate_source, CertifyExecOptions,
    CertifyRequest, CompiledGcode,
};

fn extract_setup1(gcode: &Option<CompiledGcode>) -> String {
    match gcode.as_ref().expect("compiled gcode") {
        CompiledGcode::Setups(map) => map
            .get("setup_1")
            .expect("setup_1 G-code")
            .clone(),
        CompiledGcode::Single(s) => s.clone(),
    }
}

fn assert_certified(src: &str, controller: &str, gcode: &str) {
    let req: CertifyRequest = serde_json::from_value(serde_json::json!({
        "source": src,
        "controller": controller,
        "gcode_override": gcode,
        "program_number": 1001,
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

#[test]
fn internal_rh_single_point_multipass_spring_pass_wear_comp_and_inverse_feed() {
    let src = r#"clearnc v1
program "m8_thread_mill_demo" {
  flavor: mill_3axis
  units: metric
  material: "Stainless Steel 304"
}
stock { form: block, size: (80mm, 60mm, 25mm) }

tools {
  tool spot_10  { pocket: 1, type: spot_drill, dia: 10mm, angle: 90deg, reach: 35mm, material: carbide }
  tool drill_68 { pocket: 2, type: twist_drill, dia: 6.8mm, angle: 135deg, reach: 45mm, material: carbide }
  tool tm_m8    { pocket: 6, type: thread_mill, dia: 6.0mm, pitch: 1.25mm, flutes: 3, teeth: 1, reach: 24mm, material: coated_carbide, comp_mode: wear }
}

setup "Top Face" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -20mm }
  datum { work_offset: "G54", x_zero: center, y_zero: center, z_zero: top_of_part }
  safety { retract_z: 25mm, clearance_z: 2mm }

  step "Spot & Drill M8 Pilot" {
    spot_drill { tool: spot_10, at: [(0mm, 0mm)], z_top: 0mm, depth: 4.2mm, speed: 1200 rpm, feed: 120 mm/min, coolant: flood }
    drill { tool: drill_68, at: [(0mm, 0mm)], z_top: 0mm, depth: 16mm, peck: 4mm, speed: 1600 rpm, feed: 140 mm/min, coolant: flood }
  }

  step "Thread Mill M8x1.25" {
    thread_mill {
      tool: tm_m8,
      at: [(0mm, 0mm)],
      spec: "M8x1.25",
      z_top: 0mm,
      depth: 14mm,
      side: inside,
      hand: right,
      passes: 2,
      spring_pass: true,
      comp_mode: wear,
      speed: 3200 rpm,
      feed: 240 mm/min,
      coolant: flood
    }
  }
}
"#;

    let res = compile_program_full(src, Some("mitsubishi_m80"), None, Some(1001), Some(true), Some("standard"));
    assert!(
        res.ok,
        "Expected valid compilation, got diagnostics: {:#?}",
        res.validation.diagnostics
    );

    // Simulation: 0 collisions & CAD hole metadata emitted
    let sim = res.simulation.as_ref().expect("simulation");
    assert!(sim.ok && sim.collision_count == 0, "Unexpected sim collisions: {:?}", sim.collisions);
    let cad_events = &sim.setups[0]
        .mill
        .as_ref()
        .expect("mill sim data")
        .cad
        .as_ref()
        .expect("cad model")
        .events;
    let has_tm_cad = cad_events.iter().any(|ev| {
        serde_json::to_value(ev)
            .ok()
            .and_then(|v| v.get("hole_kind").and_then(|k| k.as_str()).map(|s| s == "thread_mill"))
            .unwrap_or(false)
    });
    assert!(has_tm_cad, "Expected CAD thread_mill hole metadata event in simulation");

    // Motion plan: verify exact bottom-up G03 turns, 2 radial passes + 1 spring pass = 3 passes * 12 turns = 36 helix moves
    let plan = res.motion_plan.as_ref().expect("motion plan");
    let tm_helix_moves: Vec<_> = plan.setups[0]
        .moves
        .iter()
        .filter(|m| m.op_kind == "thread_mill" && m.meta["thread_mill_helix"].as_bool() == Some(true))
        .collect();
    assert_eq!(tm_helix_moves.len(), 36, "Expected 3 passes (2 radial + 1 spring) * 12 turns = 36 helical turns");
    assert!(tm_helix_moves.iter().all(|m| m.kind == "arc_ccw"), "RH internal climb must be CCW (G03)");

    // Verify bottom-up Z progression within first pass (Z increases by +1.25mm per turn)
    let first_pass_z: Vec<f64> = tm_helix_moves[..12].iter().map(|m| m.z.unwrap()).collect();
    for w in first_pass_z.windows(2) {
        assert!((w[1] - w[0] - 1.25).abs() < 1e-3, "Expected +1.25mm Z pitch step per turn, got {} -> {}", w[0], w[1]);
    }

    // Verify exact inverse-radius concave-arc feedrate scaling on final pass:
    // M8 major R = 4.0mm, tool R = 3.0mm -> R_orbit = 1.0mm -> F_center = 240 * (1.0 / 4.0) = 60.0 mm/min!
    let finish_feed = tm_helix_moves[12].feed.expect("finish pass feed");
    assert!(
        (finish_feed - 60.0).abs() < 1.0,
        "Expected inverse-radius scaled centerline feed ~60 mm/min, got {finish_feed}"
    );
    // Rough pass (65% depth) has even smaller R_orbit -> strictly slower centerline feed!
    let rough_feed = tm_helix_moves[0].feed.expect("rough pass feed");
    assert!(
        rough_feed < finish_feed && rough_feed > 20.0,
        "Expected 65% rough pass centerline feed < finish feed ({finish_feed}), got {rough_feed}"
    );

    // G-code checks: G41 D06 activation, explicit G03 X.. Y.. Z.. I.. J.., G40 cancel
    let nc = extract_setup1(&res.gcode);
    assert!(nc.contains("G41 D06"), "Expected G41 D06 wear compensation activation:\n{nc}");
    assert!(nc.contains("G40"), "Expected G40 cutter comp cancellation:\n{nc}");
    assert!(
        nc.lines().any(|l| l.starts_with("G03 ") && l.contains("X") && l.contains("Y") && l.contains("Z") && l.contains("I") && l.contains("J")),
        "Expected explicit helical G03 X.. Y.. Z.. I.. J.. block:\n{nc}"
    );

    // G-code verification & formal safety certification
    let gv = res.gcode_verification.as_ref().expect("gcode verification");
    assert!(gv.ok, "G-code verification failed: {:?}", gv.issues);
    assert_certified(src, "mitsubishi_m80", &nc);

    // Process Health check
    let health = res.process_health.as_ref().expect("process health");
    let tm_health = health
        .ops
        .iter()
        .find(|o| o.op_kind == "thread_mill")
        .expect("thread_mill process health entry");
    assert_eq!(tm_health.speed.status, "optimal", "Expected optimal Vc for 3200 rpm Ø6mm in SS304: {:?}", tm_health.speed);
    assert_eq!(tm_health.feed.status, "optimal", "Expected optimal fz=0.025 for 240 mm/min 3-flute in SS304: {:?}", tm_health.feed);
    assert!(tm_health.deflection_um > 0.0 && tm_health.deflection_um < 80.0, "Expected realistic deflection_um, got {}", tm_health.deflection_um);
}

#[test]
fn internal_lh_thread_milling_top_down_ccw() {
    let src = r#"clearnc v1
program "m10_lh_thread_mill" {
  flavor: mill_3axis
  units: metric
  material: "Aluminum 6061-T6"
}
stock { form: block, size: (80mm, 60mm, 25mm) }

tools {
  tool drill_85 { pocket: 1, type: twist_drill, dia: 8.5mm, reach: 45mm, material: carbide }
  tool tm_m10   { pocket: 2, type: thread_mill, dia: 7.0mm, pitch: 1.5mm, flutes: 3, teeth: 1, reach: 30mm, material: coated_carbide, comp_mode: wear }
}

setup "Top" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -20mm }
  datum { work_offset: "G54", x_zero: center, y_zero: center, z_zero: top_of_part }
  safety { retract_z: 25mm, clearance_z: 2mm }

  step "Drill Pilot" {
    drill { tool: drill_85, at: [(0mm, 0mm)], z_top: 0mm, depth: 18mm, speed: 3500 rpm, feed: 450 mm/min, coolant: flood }
  }
  step "LH Internal Thread Mill" {
    thread_mill {
      tool: tm_m10,
      at: [(0mm, 0mm)],
      spec: "M10x1.5",
      z_top: 0mm,
      depth: 15mm,
      side: inside,
      hand: left,
      direction: climb,
      speed: 7500 rpm,
      feed: 750 mm/min,
      coolant: flood
    }
  }
}
"#;

    let res = compile_program(src, Some("fanuc_mill"), None, Some(1002));
    assert!(res.ok, "LH internal thread mill failed: {:?}", res.validation.diagnostics);

    let plan = res.motion_plan.as_ref().expect("plan");
    let helix: Vec<_> = plan.setups[0]
        .moves
        .iter()
        .filter(|m| m.op_kind == "thread_mill" && m.meta["thread_mill_helix"].as_bool() == Some(true))
        .collect();
    assert_eq!(helix.len(), 10, "15mm / 1.5mm = 10 turns");
    assert!(helix.iter().all(|m| m.kind == "arc_ccw"), "LH internal climb is CCW (G03)");
    // Top-down: Z MUST decrease by -1.5mm per turn!
    let zs: Vec<f64> = helix.iter().map(|m| m.z.unwrap()).collect();
    for w in zs.windows(2) {
        assert!((w[1] - w[0] + 1.5).abs() < 1e-3, "LH internal climb must advance -1.5mm/turn, got {} -> {}", w[0], w[1]);
    }
    let nc = extract_setup1(&res.gcode);
    assert_certified(src, "fanuc_mill", &nc);
}

#[test]
fn external_boss_thread_milling_cw_top_down_no_pilot_required() {
    let src = r#"clearnc v1
program "external_boss_m16_thread" {
  flavor: mill_3axis
  units: metric
  material: "Aluminum 6061-T6"
}
stock { form: block, size: (80mm, 80mm, 25mm) }

tools {
  tool tm_ext { pocket: 4, type: thread_mill, dia: 10.0mm, pitch: 2.0mm, flutes: 4, teeth: 8, reach: 30mm, material: coated_carbide, comp_mode: wear }
}

setup "Boss Top" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -20mm }
  datum { work_offset: "G54", x_zero: center, y_zero: center, z_zero: top_of_part }
  safety { retract_z: 25mm, clearance_z: 2mm }

  step "External M16x2 Boss Thread" {
    thread_mill {
      tool: tm_ext,
      at: [(0mm, 0mm)],
      spec: "M16x2.0",
      z_top: 0mm,
      depth: 12mm,
      side: outside,
      hand: right,
      passes: 2,
      spring_pass: true,
      speed: 6000 rpm,
      feed: 800 mm/min,
      coolant: flood
    }
  }
}
"#;

    let res = compile_program(src, Some("haas_vf2ss"), None, Some(1003));
    assert!(res.ok, "External boss thread mill failed: {:?}", res.validation.diagnostics);
    let sim = res.simulation.as_ref().expect("sim");
    assert!(sim.ok && sim.collision_count == 0, "External thread collisions: {:?}", sim.collisions);

    let plan = res.motion_plan.as_ref().expect("plan");
    let helix: Vec<_> = plan.setups[0]
        .moves
        .iter()
        .filter(|m| m.op_kind == "thread_mill" && m.meta["thread_mill_helix"].as_bool() == Some(true))
        .collect();
    // Multi-form with 8 teeth * 2.0mm = 16mm >= 12mm depth -> 1 turn per pass * (2 + 1 spring) = 3 helical turns
    assert_eq!(helix.len(), 3, "Multi-form 8 teeth covering 12mm should emit 1 turn/pass * 3 passes = 3 turns");
    assert!(helix.iter().all(|m| m.kind == "arc_cw"), "External RH climb must orbit CW (G02)");

    // External boss uses G03 tangential lead-in/out outside the boss and G41/G40
    let nc = extract_setup1(&res.gcode);
    assert!(nc.contains("G41 D04"), "Expected G41 D04 on external thread:\n{nc}");
    assert!(nc.contains("G02 "), "Expected CW G02 helical cut on external RH thread:\n{nc}");
    assert!(nc.contains("G03 "), "Expected CCW G03 external tangent lead-in/out arcs:\n{nc}");
    assert!(nc.contains("G40"), "Expected G40 cancel:\n{nc}");
    assert_certified(src, "haas_vf2ss", &nc);
}

#[test]
fn multiform_vs_single_point_and_bolt_circle_pattern() {
    let src = r#"clearnc v1
program "flange_bolt_circle_thread_mill" {
  flavor: mill_3axis
  units: metric
  material: "Aluminum 6061-T6"
}
stock { form: block, size: (120mm, 120mm, 25mm) }

tools {
  tool spot_10  { pocket: 1, type: spot_drill, dia: 10mm, angle: 90deg, reach: 35mm, material: carbide }
  tool drill_50 { pocket: 2, type: twist_drill, dia: 5.0mm, reach: 45mm, material: carbide }
  tool tm_m6_mf { pocket: 3, type: thread_mill, dia: 4.5mm, pitch: 1.0mm, flutes: 3, teeth: 14, reach: 22mm, material: coated_carbide, comp_mode: wear }
}

setup "Flange Face" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -20mm }
  datum { work_offset: "G54", x_zero: center, y_zero: center, z_zero: top_of_part }
  safety { retract_z: 25mm, clearance_z: 2mm }

  step "4x M6x1.0 Bolt Circle" {
    apply bolt_circle(center: (0mm, 0mm), dia: 60mm, count: 4, start_angle: 45deg) {
      spot_drill { tool: spot_10, at: [(0mm, 0mm)], z_top: 0mm, depth: 3.2mm, speed: 5000 rpm, feed: 350 mm/min, coolant: flood }
      drill { tool: drill_50, at: [(0mm, 0mm)], z_top: 0mm, depth: 14mm, peck: 5mm, speed: 6000 rpm, feed: 550 mm/min, coolant: flood }
      thread_mill {
        tool: tm_m6_mf,
        at: [(0mm, 0mm)],
        spec: "M6x1.0",
        z_top: 0mm,
        depth: 12mm,
        speed: 9000 rpm,
        feed: 650 mm/min,
        coolant: flood
      }
    }
  }
}
"#;

    let res = compile_program_full(src, Some("mitsubishi_m80"), None, Some(1004), Some(true), Some("standard"));
    assert!(res.ok, "Bolt circle thread mill failed: {:?}", res.validation.diagnostics);
    let sim = res.simulation.as_ref().expect("sim");
    assert!(sim.ok && sim.collision_count == 0, "Bolt circle collisions: {:?}", sim.collisions);

    let plan = res.motion_plan.as_ref().expect("plan");
    let helix: Vec<_> = plan.setups[0]
        .moves
        .iter()
        .filter(|m| m.op_kind == "thread_mill" && m.meta["thread_mill_helix"].as_bool() == Some(true))
        .collect();
    // 4 bolt-circle holes * 1 multi-form turn each = 4 helical turns total!
    assert_eq!(helix.len(), 4, "Expected 4 multi-form helical turns across 4 bolt-circle holes");

    // Verify tool-change batching ran all drills BEFORE all thread mills
    let first_tm_idx = plan.setups[0]
        .moves
        .iter()
        .position(|m| m.op_kind == "thread_mill")
        .expect("first thread_mill move");
    let last_drill_idx = plan.setups[0]
        .moves
        .iter()
        .rposition(|m| m.op_kind == "drill")
        .expect("last drill move");
    assert!(
        last_drill_idx < first_tm_idx,
        "Optimizer must complete all pilot drills before thread milling"
    );

    let nc = extract_setup1(&res.gcode);
    assert_certified(src, "mitsubishi_m80", &nc);
}

#[test]
fn multi_controller_post_processing_and_verification() {
    let src = r#"clearnc v1
program "multi_ctrl_thread_mill" {
  flavor: mill_3axis
  units: metric
  material: "Mild Steel 1018"
}
stock { form: block, size: (80mm, 60mm, 25mm) }

tools {
  tool drill_68 { pocket: 1, type: twist_drill, dia: 6.8mm, reach: 45mm, material: carbide }
  tool tm_m8    { pocket: 5, type: thread_mill, dia: 5.5mm, pitch: 1.25mm, flutes: 3, teeth: 10, reach: 24mm, material: coated_carbide, comp_mode: wear }
}

setup "Top" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -20mm }
  datum { work_offset: "G54", x_zero: center, y_zero: center, z_zero: top_of_part }
  safety { retract_z: 25mm, clearance_z: 2mm }

  step "Drill Pilot" {
    drill { tool: drill_68, at: [(0mm, 0mm)], z_top: 0mm, depth: 15mm, speed: 2400 rpm, feed: 240 mm/min, coolant: flood }
  }
  step "Thread Mill M8" {
    thread_mill {
      tool: tm_m8,
      at: [(0mm, 0mm)],
      spec: "M8x1.25",
      z_top: 0mm,
      depth: 12mm,
      passes: 2,
      spring_pass: true,
      speed: 5500 rpm,
      feed: 400 mm/min,
      coolant: flood
    }
  }
}
"#;

    let controllers = [
        "mitsubishi_m80",
        "fanuc_mill",
        "haas_vf2ss",
        "siemens_828d_mill",
        "mazak_matrix_nexus2",
        "okuma_genos_m560v",
    ];
    for ctrl in controllers {
        let res = compile_program_full(src, Some(ctrl), None, Some(2001), Some(true), Some("standard"));
        assert!(
            res.ok,
            "Controller '{ctrl}' failed compilation:\n{:#?}",
            res.validation.diagnostics
        );
        let sim = res.simulation.as_ref().expect("sim");
        assert!(
            sim.ok && sim.collision_count == 0,
            "Controller '{ctrl}' had sim collisions: {:?}",
            sim.collisions
        );
        let gv = res.gcode_verification.as_ref().expect("gcode_verification");
        assert!(
            gv.ok,
            "Controller '{ctrl}' failed G-code verification: {:?}",
            gv.issues
        );
        let nc = extract_setup1(&res.gcode);
        assert!(nc.contains("G03 "), "{ctrl} missing G03 helical cut:\n{nc}");
        assert!(nc.contains("G41"), "{ctrl} missing G41 wear comp:\n{nc}");
        assert!(nc.contains("G40"), "{ctrl} missing G40 cancel:\n{nc}");
        if ctrl == "siemens_828d_mill" {
            // Siemens uses active D1 from tool change, not G41 D05
            assert!(!nc.contains("G41 D05"), "Siemens must not emit G41 D05:\n{nc}");
        } else {
            assert!(nc.contains("G41 D05"), "{ctrl} should emit G41 D05:\n{nc}");
        }
        // Run formal WASM certification on ISO-G43 3-axis controllers
        if matches!(
            ctrl,
            "mitsubishi_m80" | "fanuc_mill" | "haas_vf2ss" | "mazak_matrix_nexus2"
        ) {
            assert_certified(src, ctrl, &nc);
        }
    }
}

#[test]
fn unc_inch_spec_and_controller_comp_mode_and_circular_pocket_pilot() {
    let src = r#"clearnc v1
program "unc_and_large_metric_tm" {
  flavor: mill_3axis
  units: metric
  material: "Titanium Ti-6Al-4V"
}
stock { form: block, size: (100mm, 80mm, 30mm) }

contour m24_pilot {
  circle center: (25mm, 0mm), dia: 21.0mm
}

tools {
  tool em_10    { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 4, flute_len: 25mm, reach: 35mm, material: coated_carbide }
  tool drill_51 { pocket: 2, type: twist_drill, dia: 5.1mm, reach: 40mm, material: carbide }
  tool tm_unc   { pocket: 3, type: thread_mill, dia: 4.2mm, flutes: 3, teeth: 1, reach: 20mm, material: coated_carbide, comp_mode: controller }
  tool tm_m24   { pocket: 4, type: thread_mill, dia: 16.0mm, pitch: 3.0mm, flutes: 4, teeth: 1, reach: 30mm, material: coated_carbide, comp_mode: wear }
}

setup "Top" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -25mm }
  datum { work_offset: "G54", x_zero: center, y_zero: center, z_zero: top_of_part }
  safety { retract_z: 25mm, clearance_z: 2mm }

  step "Drill 1/4-20 Pilot & Pocket M24 Pilot" {
    drill { tool: drill_51, at: [(-20mm, 0mm)], z_top: 0mm, depth: 14mm, peck: 2mm, speed: 1200 rpm, feed: 70 mm/min, coolant: flood }
    pocket { tool: em_10, boundary: m24_pilot, z_top: 0mm, z_bottom: -20mm, step_down: 2.0mm, step_over: 15%, entry: helix(dia: 8mm, ramp: 2deg), speed: 1500 rpm, feed: 240 mm/min, coolant: flood }
  }

  step "Thread Mill 1/4-20 UNC (Controller Comp) & M24x3.0 (Auto 3-Pass in Ti)" {
    thread_mill {
      tool: tm_unc,
      at: [(-20mm, 0mm)],
      spec: "1/4-20 UNC",
      z_top: 0mm,
      depth: 10mm,
      comp_mode: controller,
      speed: 2800 rpm,
      feed: 160 mm/min,
      coolant: flood
    }
    thread_mill {
      tool: tm_m24,
      at: [(25mm, 0mm)],
      spec: "M24x3.0",
      z_top: 0mm,
      depth: 18mm,
      speed: 750 rpm,
      feed: 90 mm/min,
      coolant: flood
    }
  }
}
"#;

    let res = compile_program(src, Some("fanuc_mill"), None, Some(3001));
    assert!(
        res.ok,
        "Expected UNC + circular-pocket M24 Ti thread mill to compile cleanly, got: {:#?}",
        res.validation.diagnostics
    );
    let plan = res.motion_plan.as_ref().expect("plan");
    // In Titanium with omitted `passes`, auto-selects 3 radial passes!
    // M24x3.0 depth 18mm -> 6 turns * 3 passes = 18 helical moves
    let m24_helix_count = plan.setups[0]
        .moves
        .iter()
        .filter(|m| {
            m.op_kind == "thread_mill"
                && m.meta["spec"].as_str() == Some("M24x3.0")
                && m.meta["thread_mill_helix"].as_bool() == Some(true)
        })
        .count();
    assert_eq!(m24_helix_count, 18, "Titanium auto 3-pass * 6 turns = 18 turns");

    let nc = extract_setup1(&res.gcode);
    assert!(nc.contains("G41 D03"), "Expected G41 D03 for controller-comp UNC thread mill:\n{nc}");

    // Verify controller-comp G41/G40 on internal UNC thread occurs tangentially in open air at z_approach >= 2.0mm
    // with ramp-on/off length > R_tool (2.1mm) and strictly along Y (X constant at p_arc_start = cx - R_tool = -22.1mm)
    let ctrl_crc_in: Vec<_> = plan.setups[0]
        .moves
        .iter()
        .enumerate()
        .filter(|(_, m)| {
            m.op_kind == "thread_mill"
                && m.meta["comp_mode"].as_str() == Some("controller")
                && m.meta["crc_lead_in"].as_bool() == Some(true)
        })
        .collect();
    assert!(!ctrl_crc_in.is_empty(), "Expected controller-comp G41 lead-in move");
    for (idx, mv) in ctrl_crc_in {
        let prev = &plan.setups[0].moves[idx - 1];
        assert!(mv.z.unwrap() >= 2.0 - 1e-3, "Controller-comp G41 startup must be in open air at z_approach, got Z={:?}", mv.z);
        assert!((prev.x.unwrap() - mv.x.unwrap()).abs() < 1e-3, "Controller-comp G41 startup must be pure Y tangent (same X), got {:?} -> {:?}", prev.x, mv.x);
        let dy = (prev.y.unwrap() - mv.y.unwrap()).abs();
        assert!(dy > 2.1 + 0.1, "Controller-comp G41 startup length must exceed R_tool (2.1mm), got {dy:.3}mm");
    }
    let ctrl_crc_out: Vec<_> = plan.setups[0]
        .moves
        .iter()
        .enumerate()
        .filter(|(_, m)| {
            m.op_kind == "thread_mill"
                && m.meta["comp_mode"].as_str() == Some("controller")
                && m.meta["crc_lead_out"].as_bool() == Some(true)
        })
        .collect();
    assert!(!ctrl_crc_out.is_empty(), "Expected controller-comp G40 lead-out move");
    for (idx, mv) in ctrl_crc_out {
        let prev = &plan.setups[0].moves[idx - 1];
        assert!(mv.z.unwrap() >= 2.0 - 1e-3, "Controller-comp G40 cancel must be in open air at z_approach, got Z={:?}", mv.z);
        assert!((prev.x.unwrap() - mv.x.unwrap()).abs() < 1e-3, "Controller-comp G40 cancel must be pure Y tangent (same X), got {:?} -> {:?}", prev.x, mv.x);
        let dy = (prev.y.unwrap() - mv.y.unwrap()).abs();
        assert!(dy > 2.1 + 0.1, "Controller-comp G40 cancel length must exceed R_tool (2.1mm), got {dy:.3}mm");
    }

    let sim = res.simulation.as_ref().expect("sim");
    assert!(sim.ok && sim.collision_count == 0, "Expected 0 collisions on UNC controller-comp + M24 Ti: {:?}", sim.collisions);
    let gv = res.gcode_verification.as_ref().expect("gcode_verify");
    assert!(gv.ok, "Expected clean gcode_verify on UNC controller-comp + M24 Ti: {:?}", gv.issues);
    assert_certified(src, "fanuc_mill", &nc);
}

#[test]
fn validator_catches_pilot_cutter_pitch_and_reach_errors() {
    // 1. Missing pilot hole
    let missing_pilot = r#"clearnc v1
program "err_missing_pilot" {
  flavor: mill_3axis
  units: metric
  material: "Aluminum 6061-T6"
}
stock { form: block, size: (60mm, 60mm, 20mm) }
tools {
  tool tm_m8 { pocket: 1, type: thread_mill, dia: 6.0mm, pitch: 1.25mm, flutes: 3, teeth: 1, reach: 20mm }
}
setup "Top" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -16mm }
  datum { work_offset: "G54", x_zero: center, y_zero: center, z_zero: top_of_part }
  safety { retract_z: 25mm, clearance_z: 2mm }
  step "No Pilot" {
    thread_mill { tool: tm_m8, at: [(0mm, 0mm)], spec: "M8x1.25", z_top: 0mm, depth: 12mm, speed: 6000 rpm, feed: 500 mm/min }
  }
}
"#;
    let (rep, _) = validate_source(missing_pilot);
    assert!(!rep.ok(), "Missing pilot must fail validation");
    assert!(
        rep.diagnostics.iter().any(|d| d.rule == "mill_hole_sequence"),
        "Expected mill_hole_sequence error, got: {:?}",
        rep.diagnostics
    );

    // 2. Cutter diameter >= internal minor diameter (crash into pilot wall)
    let oversize_cutter = r#"clearnc v1
program "err_oversize_cutter" {
  flavor: mill_3axis
  units: metric
  material: "Aluminum 6061-T6"
}
stock { form: block, size: (60mm, 60mm, 20mm) }
tools {
  tool drill_68 { pocket: 1, type: twist_drill, dia: 6.8mm, reach: 35mm }
  tool tm_big   { pocket: 2, type: thread_mill, dia: 7.0mm, pitch: 1.25mm, flutes: 3, teeth: 1, reach: 20mm }
}
setup "Top" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -16mm }
  datum { work_offset: "G54", x_zero: center, y_zero: center, z_zero: top_of_part }
  safety { retract_z: 25mm, clearance_z: 2mm }
  step "Drill" {
    drill { tool: drill_68, at: [(0mm, 0mm)], z_top: 0mm, depth: 14mm, speed: 4000 rpm, feed: 400 mm/min }
  }
  step "Oversize TM" {
    thread_mill { tool: tm_big, at: [(0mm, 0mm)], spec: "M8x1.25", z_top: 0mm, depth: 12mm, speed: 6000 rpm, feed: 500 mm/min }
  }
}
"#;
    let (rep, _) = validate_source(oversize_cutter);
    assert!(!rep.ok(), "Cutter >= minor dia must fail validation");
    assert!(
        rep.diagnostics.iter().any(|d| d.rule == "thread_mill_dia_exceeds_minor"),
        "Expected thread_mill_dia_exceeds_minor error, got: {:?}",
        rep.diagnostics
    );

    // 3. Multi-form pitch mismatch + depth > reach + pilot too shallow
    let bad_multiform_and_reach = r#"clearnc v1
program "err_pitch_and_reach" {
  flavor: mill_3axis
  units: metric
  material: "Aluminum 6061-T6"
}
stock { form: block, size: (60mm, 60mm, 30mm) }
tools {
  tool drill_68 { pocket: 1, type: twist_drill, dia: 6.8mm, reach: 35mm }
  tool tm_wrong { pocket: 2, type: thread_mill, dia: 5.8mm, pitch: 1.5mm, flutes: 3, teeth: 10, reach: 15mm }
}
setup "Top" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -25mm }
  datum { work_offset: "G54", x_zero: center, y_zero: center, z_zero: top_of_part }
  safety { retract_z: 25mm, clearance_z: 2mm }
  step "Shallow Pilot" {
    drill { tool: drill_68, at: [(0mm, 0mm)], z_top: 0mm, depth: 12mm, speed: 4000 rpm, feed: 400 mm/min }
  }
  step "Bad Pitch & Too Deep" {
    thread_mill { tool: tm_wrong, at: [(0mm, 0mm)], spec: "M8x1.25", z_top: 0mm, depth: 18mm, speed: 6000 rpm, feed: 500 mm/min }
  }
}
"#;
    let (rep, _) = validate_source(bad_multiform_and_reach);
    assert!(!rep.ok());
    assert!(
        rep.diagnostics.iter().any(|d| d.rule == "thread_mill_pitch_mismatch"),
        "Expected multi-form pitch mismatch error, got: {:?}",
        rep.diagnostics
    );
    assert!(
        rep.diagnostics.iter().any(|d| d.rule == "mill_tool_reach"),
        "Expected depth > reach error, got: {:?}",
        rep.diagnostics
    );
    assert!(
        rep.diagnostics.iter().any(|d| d.rule == "mill_blind_thread_mill_depth"),
        "Expected thread depth > pilot depth error, got: {:?}",
        rep.diagnostics
    );

    // 4. Pilot diameter outside minor band (too small)
    let small_pilot = r#"clearnc v1
program "err_small_pilot" {
  flavor: mill_3axis
  units: metric
  material: "Aluminum 6061-T6"
}
stock { form: block, size: (60mm, 60mm, 20mm) }
tools {
  tool drill_62 { pocket: 1, type: twist_drill, dia: 6.2mm, reach: 35mm }
  tool tm_m8    { pocket: 2, type: thread_mill, dia: 5.5mm, pitch: 1.25mm, flutes: 3, teeth: 1, reach: 20mm }
}
setup "Top" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -16mm }
  datum { work_offset: "G54", x_zero: center, y_zero: center, z_zero: top_of_part }
  safety { retract_z: 25mm, clearance_z: 2mm }
  step "Undersized Pilot" {
    drill { tool: drill_62, at: [(0mm, 0mm)], z_top: 0mm, depth: 14mm, speed: 4000 rpm, feed: 400 mm/min }
  }
  step "TM" {
    thread_mill { tool: tm_m8, at: [(0mm, 0mm)], spec: "M8x1.25", z_top: 0mm, depth: 12mm, speed: 6000 rpm, feed: 500 mm/min }
  }
}
"#;
    let (rep, _) = validate_source(small_pilot);
    assert!(!rep.ok());
    assert!(
        rep.diagnostics.iter().any(|d| d.rule == "mill_thread_mill_pilot_band"),
        "Expected pilot band error, got: {:?}",
        rep.diagnostics
    );
}
