//! Regression tests for GitHub Issue #55:
//! `adaptive_mill` clipped pocket toolpaths against a shifted corner-datum stock box
//! while pocket boundaries were still in ClearNC's unshifted internal stock-center frame
//! `[-sx/2, +sx/2] × [-sy/2, +sy/2]`, silently skipping ~50–60% of the pocket and causing
//! downstream `CNC-SIM01` rapid crashes and `CNC-SIM05` engagement spikes.

use clearnc::{
    compile_program_full,
    datum_frame::resolve_mill3_xy_datum,
    diagnostics::Severity,
    motion::Move,
    validate_source,
};

/// Extract all pocket-operation moves from a compiled setup.
fn pocket_moves(moves: &[Move]) -> Vec<&Move> {
    moves.iter().filter(|m| m.op_kind == "pocket").collect()
}

/// Assert that `actual` pocket moves have the EXACT same count, kinds, feeds, arc offsets,
/// and translated `(x + shift_x, y + shift_y, z)` geometry as the `stock_center` baseline `ref_moves`.
fn assert_exact_translated_pocket_parity(
    label: &str,
    ref_moves: &[&Move],
    actual: &[&Move],
    shift_x: f64,
    shift_y: f64,
) {
    assert!(
        !ref_moves.is_empty(),
        "{label}: baseline stock_center produced 0 pocket moves"
    );
    assert_eq!(
        actual.len(),
        ref_moves.len(),
        "{label}: pocket move count mismatch vs stock_center (corner={}, stock_center={}) — adaptive_mill clipped the pocket!",
        actual.len(),
        ref_moves.len()
    );
    for (idx, (rm, am)) in ref_moves.iter().zip(actual.iter()).enumerate() {
        assert_eq!(
            am.kind, rm.kind,
            "{label}: move[{idx}] kind mismatch (corner='{}', stock_center='{}')",
            am.kind, rm.kind
        );
        match (rm.x, am.x) {
            (Some(rx), Some(ax)) => {
                let err = (ax - (rx + shift_x)).abs();
                assert!(
                    err <= 1e-4,
                    "{label}: move[{idx}] X mismatch: corner={ax:.4}, expected={:.4} (ref={rx:.4} + shift_x={shift_x:.4})",
                    rx + shift_x
                );
            }
            (None, None) => {}
            (rx, ax) => panic!("{label}: move[{idx}] X presence mismatch: corner={ax:?}, ref={rx:?}"),
        }
        match (rm.y, am.y) {
            (Some(ry), Some(ay)) => {
                let err = (ay - (ry + shift_y)).abs();
                assert!(
                    err <= 1e-4,
                    "{label}: move[{idx}] Y mismatch: corner={ay:.4}, expected={:.4} (ref={ry:.4} + shift_y={shift_y:.4})",
                    ry + shift_y
                );
            }
            (None, None) => {}
            (ry, ay) => panic!("{label}: move[{idx}] Y presence mismatch: corner={ay:?}, ref={ry:?}"),
        }
        match (rm.z, am.z) {
            (Some(rz), Some(az)) => {
                let err = (az - rz).abs();
                assert!(
                    err <= 1e-4,
                    "{label}: move[{idx}] Z mismatch: corner={az:.4}, ref={rz:.4}"
                );
            }
            (None, None) => {}
            (rz, az) => panic!("{label}: move[{idx}] Z presence mismatch: corner={az:?}, ref={rz:?}"),
        }
        // Incremental arc center offsets (I, J) are invariant under pure XY translation
        for (axis, rv, av) in [("I", rm.i, am.i), ("J", rm.j, am.j)] {
            match (rv, av) {
                (Some(r), Some(a)) => assert!(
                    (a - r).abs() <= 1e-4,
                    "{label}: move[{idx}] {axis} mismatch: corner={a:.4}, ref={r:.4}"
                ),
                (None, None) => {}
                (r, a) => panic!("{label}: move[{idx}] {axis} presence mismatch: corner={a:?}, ref={r:?}"),
            }
        }
        match (rm.feed, am.feed) {
            (Some(rf), Some(af)) => assert!(
                (af - rf).abs() <= 1e-3,
                "{label}: move[{idx}] feed mismatch: corner={af:.2}, ref={rf:.2}"
            ),
            (None, None) => {}
            (rf, af) => panic!("{label}: move[{idx}] feed presence mismatch: corner={af:?}, ref={rf:?}"),
        }
    }
}

/// Assert zero validation errors, zero `CNC-SIM01` rapid crashes, zero `CNC-SIM05` engagement spikes,
/// zero simulation collisions, and clean G-code verification with Plan vs G-Code match.
fn assert_clean_compile_sim_and_gcode(label: &str, src: &str) -> clearnc::CompileResult {
    let res = compile_program_full(
        src,
        Some("mitsubishi_m80"),
        None,
        Some(5500),
        Some(true),
        Some("standard"),
    );
    let errors: Vec<String> = res
        .validation
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Error)
        .map(|d| format!("{} [{}]: {}", d.code, d.rule, d.message))
        .collect();
    assert!(
        errors.is_empty() && res.ok,
        "{label}: compile failed:\n{}",
        errors.join("\n")
    );

    let sim = res.simulation.as_ref().expect("simulation result");
    let sim01: Vec<_> = sim.collisions.iter().filter(|c| c.code == "CNC-SIM01").collect();
    assert!(
        sim01.is_empty(),
        "{label}: expected 0 CNC-SIM01 rapid crashes, got:\n{sim01:#?}"
    );
    assert!(
        sim.collisions.is_empty(),
        "{label}: expected 0 simulation collisions, got:\n{:#?}",
        sim.collisions
    );
    let sim05: Vec<_> = sim
        .all_warnings()
        .into_iter()
        .filter(|w| w.code == "CNC-SIM05")
        .collect();
    assert!(
        sim05.is_empty(),
        "{label}: expected 0 CNC-SIM05 engagement spikes, got:\n{sim05:#?}"
    );

    let gcv = res.gcode_verification.as_ref().expect("gcode_verification");
    assert!(
        gcv.ok && gcv.sim_collisions_total == 0 && gcv.part_gouges_total == 0,
        "{label}: G-code verification failed (crashes={}, gouges={}):\n{:#?}",
        gcv.sim_collisions_total,
        gcv.part_gouges_total,
        gcv.issues
    );
    let cmp = gcv.compare.as_ref().expect("compare summary");
    assert!(
        cmp.matched && cmp.max_deviation_mm <= 0.001,
        "{label}: Plan vs G-Code mismatch:\n{cmp:#?}"
    );
    res
}

#[test]
fn closed_adaptive_pocket_corner_datums_match_stock_center_with_zero_crashes_or_spikes() {
    // Stock 120 x 90 x 25mm, outer finished part 100 x 70mm, central 76 x 46mm adaptive pocket
    // in SUS304 (spanning all 4 quadrants around internal (0, 0)).
    // Previously, shifting StockBox2D clipped ~50-75% of the pocket on every corner datum!
    let make_src = |x_zero: &str, y_zero: &str| -> String {
        format!(
            r#"clearnc v1
program "Issue55_Closed_Adaptive_{x_zero}_{y_zero}" {{
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
  author:   engineer
}}
stock {{ form: block, size: (120mm, 90mm, 25mm) }}
tools {{
  tool em10 {{ pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 4, flute_len: 25mm, reach: 35mm, center_cutting: true, max_feed: 1600 mm/min, material: coated_carbide }}
}}
contour outer_part {{ rect center: (0mm, 0mm), size: (100mm, 70mm), corner_rad: 5mm }}
contour main_pocket {{ rect center: (0mm, 0mm), size: (76mm, 46mm), corner_rad: 6mm }}

setup "Op 1" (axis: +Z) {{
  workholding {{ type: vise, grip_z: 8mm, jaw_top_z: -17mm }}
  datum {{
    work_offset: "G54"
    x_zero: {x_zero}
    y_zero: {y_zero}
    z_zero: stock_top
  }}
  safety {{ retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }}

  step "Outer Profile" {{
    profile_outside {{
      tool: em10
      contour: outer_part
      z_top: 0mm
      z_bottom: -10mm
      step_down: 5mm
      speed: 2600 rpm
      feed: 480 mm/min
      coolant: flood
    }}
  }}

  step "Adaptive Pocket" {{
    pocket {{
      tool: em10
      boundary: main_pocket
      z_top: 0mm
      z_bottom: -8mm
      step_down: 8mm
      step_over: 15%
      strategy: adaptive
      micro_lift: 0.25mm
      entry: helix(dia: 6mm, ramp: 2deg)
      leave_wall: 0.2mm
      speed: 2600 rpm
      feed: 480 mm/min
      coolant: flood
    }}
  }}
}}
"#
        )
    };

    let ref_src = make_src("stock_center", "stock_center");
    let ref_res = assert_clean_compile_sim_and_gcode("stock_center", &ref_src);
    let ref_plan = ref_res.motion_plan.as_ref().unwrap();
    let ref_pockets = pocket_moves(&ref_plan.setups[0].moves);
    assert!(
        ref_pockets.len() >= 20,
        "Expected substantial adaptive pocket toolpath, got only {} moves",
        ref_pockets.len()
    );

    let cases = [
        ("stock_left", "stock_rear", 60.0, -45.0),
        ("stock_left", "stock_front", 60.0, 45.0),
        ("stock_right", "stock_rear", -60.0, -45.0),
        ("stock_right", "stock_front", -60.0, 45.0),
    ];

    for (x_zero, y_zero, exp_dx, exp_dy) in cases {
        let label = format!("closed_adaptive[{x_zero}/{y_zero}]");
        let src = make_src(x_zero, y_zero);
        let (_, expanded) = validate_source(&src);
        let prog = expanded.expect("expanded program");
        let df = resolve_mill3_xy_datum(&prog, &prog.setups[0]);
        assert!(
            (df.shift_x - exp_dx).abs() < 1e-6 && (df.shift_y - exp_dy).abs() < 1e-6,
            "{label}: unexpected datum shift ({:.3}, {:.3}) vs expected ({exp_dx:.3}, {exp_dy:.3})",
            df.shift_x,
            df.shift_y
        );

        let res = assert_clean_compile_sim_and_gcode(&label, &src);
        let plan = res.motion_plan.as_ref().unwrap();
        let actual_pockets = pocket_moves(&plan.setups[0].moves);
        assert_exact_translated_pocket_parity(&label, &ref_pockets, &actual_pockets, df.shift_x, df.shift_y);
    }
}

#[test]
fn closed_adaptive_pocket_op2_part_wall_datums_match_stock_center_with_zero_crashes_or_spikes() {
    // 2-setup part in SUS304:
    //   Op 1 (+Z, G54, raw stock corner): profiles finished 100 x 70mm outer part walls.
    //   Op 2 (-Z, G55, flip_front_to_back): cuts closed 76 x 46mm adaptive pocket referencing
    //        Op 1's finished part walls (`part_left/part_front`, `part_right/part_rear`,
    //        `part_left/part_rear`).
    // Verifies exact move count & translated geometry parity against `stock_center` Op 2,
    // with 0 CNC-SIM01 crashes, 0 CNC-SIM05 spikes, and clean G-code verification.
    let make_src = |op2_x_zero: &str, op2_y_zero: &str| -> String {
        format!(
            r#"clearnc v1
program "Issue55_Op2_PartWall_Adaptive_{op2_x_zero}_{op2_y_zero}" {{
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
  author:   engineer
}}
stock {{ form: block, size: (120mm, 90mm, 28mm) }}
tools {{
  tool em10 {{ pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 4, flute_len: 25mm, reach: 35mm, center_cutting: true, max_feed: 1600 mm/min, material: coated_carbide }}
}}
contour outer_part {{ rect center: (0mm, 0mm), size: (100mm, 70mm), corner_rad: 5mm }}
contour op2_pocket {{ rect center: (0mm, 0mm), size: (76mm, 46mm), corner_rad: 6mm }}

setup "Op 1 - Profile Finished Walls" (axis: +Z) {{
  workholding {{ type: vise, grip_z: 8mm, jaw_top_z: -20mm, parallels_top_z: -27mm }}
  datum {{
    work_offset: "G54"
    x_zero: stock_left
    y_zero: stock_rear
    z_zero: stock_top
  }}
  safety {{ retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }}

  step "Outer Profile" {{
    profile_outside {{
      tool: em10
      contour: outer_part
      z_top: 0mm
      z_bottom: -15mm
      step_down: 5mm
      speed: 2600 rpm
      feed: 480 mm/min
      coolant: flood
    }}
  }}
}}

setup "Op 2 - Adaptive Pocket on Finished Walls" (axis: -Z) {{
  workholding {{ type: vise, from_setup: 1, flip: flip_front_to_back, jaw_top_z: -14mm, parallels_top_z: -24mm }}
  datum {{
    work_offset: "G55"
    part_thickness: 24mm
    x_zero: {op2_x_zero}
    y_zero: {op2_y_zero}
    z_zero: finished_top_face
  }}
  safety {{ retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }}

  step "Op2 Adaptive Pocket" {{
    pocket {{
      tool: em10
      boundary: op2_pocket
      z_top: 0mm
      z_bottom: -8mm
      step_down: 8mm
      step_over: 15%
      strategy: adaptive
      micro_lift: 0.25mm
      entry: helix(dia: 6mm, ramp: 2deg)
      leave_wall: 0.2mm
      speed: 2600 rpm
      feed: 480 mm/min
      coolant: flood
    }}
  }}
}}
"#
        )
    };

    let ref_src = make_src("stock_center", "stock_center");
    let ref_res = assert_clean_compile_sim_and_gcode("op2_part_wall_stock_center", &ref_src);
    let ref_pockets = pocket_moves(&ref_res.motion_plan.as_ref().unwrap().setups[1].moves);
    assert!(
        ref_pockets.len() >= 20,
        "Expected substantial Op 2 adaptive pocket toolpath, got only {} moves",
        ref_pockets.len()
    );

    let cases = [
        ("part_left", "part_front", 50.0, 35.0),
        ("part_right", "part_rear", -50.0, -35.0),
        ("part_left", "part_rear", 50.0, -35.0),
    ];

    for (x_zero, y_zero, exp_dx, exp_dy) in cases {
        let label = format!("op2_part_wall_adaptive[{x_zero}/{y_zero}]");
        let src = make_src(x_zero, y_zero);
        let (_, expanded) = validate_source(&src);
        let prog = expanded.expect("expanded program");
        let df = resolve_mill3_xy_datum(&prog, &prog.setups[1]);
        assert!(
            (df.shift_x - exp_dx).abs() < 1e-6 && (df.shift_y - exp_dy).abs() < 1e-6,
            "{label}: unexpected datum shift ({:.3}, {:.3}) vs expected ({exp_dx:.3}, {exp_dy:.3})",
            df.shift_x,
            df.shift_y
        );

        let res = assert_clean_compile_sim_and_gcode(&label, &src);
        let actual_pockets = pocket_moves(&res.motion_plan.as_ref().unwrap().setups[1].moves);
        assert_exact_translated_pocket_parity(&label, &ref_pockets, &actual_pockets, df.shift_x, df.shift_y);
    }
}

#[test]
fn open_adaptive_pocket_corner_datums_preserve_outside_entry_and_exact_geometry() {
    // Stock 100 x 80 x 20mm (internal X in [-50, 50], Y in [-40, 40]).
    // Open corner pocket `l_bay` touches +X and +Y stock faces, plus a narrow open side bay
    // (width 24mm with Ø10mm endmill) touching -X stock face.
    // Verifies detect_open_pocket, build_open_pocket_wall_cleanup_paths, StockGrid,
    // validator tool-fit, and gouge_verify all operate cleanly in internal stock-center frame.
    let make_src = |x_zero: &str, y_zero: &str| -> String {
        format!(
            r#"clearnc v1
program "Issue55_Open_Adaptive_{x_zero}_{y_zero}" {{
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
  author:   engineer
}}
stock {{ form: block, size: (100mm, 80mm, 20mm) }}
tools {{
  tool em10 {{ pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 22mm, reach: 30mm, center_cutting: true, material: coated_carbide }}
}}
contour l_bay {{ rect center: (20mm, 15mm), size: (60mm, 50mm), corner_rad: 6mm }}
contour left_shelf {{ rect center: (-38mm, -15mm), size: (24mm, 22mm), corner_rad: 4mm }}

setup "Op 1" (axis: +Z) {{
  workholding {{ type: vise, grip_z: 6mm, jaw_top_z: -14mm }}
  datum {{
    work_offset: "G54"
    x_zero: {x_zero}
    y_zero: {y_zero}
    z_zero: stock_top
  }}
  safety {{ retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }}

  step "Open L-Bay" {{
    pocket {{
      tool: em10
      boundary: l_bay
      z_top: 0mm
      z_bottom: -6mm
      step_down: 3mm
      step_over: 20%
      strategy: adaptive
      leave_wall: 0.25mm
      speed: 8000 rpm
      feed: 1500 mm/min
      coolant: flood
    }}
  }}

  step "Open Left Shelf" {{
    pocket {{
      tool: em10
      boundary: left_shelf
      z_top: 0mm
      z_bottom: -6mm
      step_down: 3mm
      step_over: 20%
      strategy: adaptive
      speed: 8000 rpm
      feed: 1500 mm/min
      coolant: flood
    }}
  }}
}}
"#
        )
    };

    let ref_src = make_src("stock_center", "stock_center");
    let ref_res = assert_clean_compile_sim_and_gcode("open_stock_center", &ref_src);
    let ref_pockets = pocket_moves(&ref_res.motion_plan.as_ref().unwrap().setups[0].moves);
    assert!(
        ref_pockets
            .iter()
            .any(|m| m.meta.get("open_pocket_outside_entry").and_then(|v| v.as_bool()) == Some(true)),
        "Baseline open pocket must emit open_pocket_outside_entry moves"
    );

    for (x_zero, y_zero, exp_dx, exp_dy) in [
        ("stock_left", "stock_rear", 50.0, -40.0),
        ("stock_left", "stock_front", 50.0, 40.0),
        ("stock_right", "stock_rear", -50.0, -40.0),
        ("stock_right", "stock_front", -50.0, 40.0),
    ] {
        let label = format!("open_adaptive[{x_zero}/{y_zero}]");
        let src = make_src(x_zero, y_zero);
        let res = assert_clean_compile_sim_and_gcode(&label, &src);
        let actual_pockets = pocket_moves(&res.motion_plan.as_ref().unwrap().setups[0].moves);
        assert!(
            actual_pockets
                .iter()
                .any(|m| m.meta.get("open_pocket_outside_entry").and_then(|v| v.as_bool()) == Some(true)),
            "{label}: open pocket must still emit outside-in open-air entry on corner datum"
        );
        assert_exact_translated_pocket_parity(&label, &ref_pockets, &actual_pockets, exp_dx, exp_dy);
    }
}

#[test]
fn multi_setup_flip_and_side_setup_adaptive_corner_datums_match_stock_center() {
    // 3-setup part:
    //   Op 1 (+Z, G54): faces top, cuts 100x70 outer profile, cuts adaptive pocket on +Z.
    //   Op 2 (-Z, G55, flip_front_to_back): cuts adaptive pocket on back face using `part_left`/`part_rear`.
    //   Op 3 (+Y, G56, stand_back_up): 90-degree side setup (local stock 120 x 30 x 90mm)
    //        cutting an adaptive pocket using `stock_left`/`stock_rear`.
    let make_src = |use_corners: bool| -> String {
        let (op1_xy, op2_xy, op3_xy) = if use_corners {
            (
                "x_zero: stock_left, y_zero: stock_rear",
                "x_zero: part_left, y_zero: part_rear",
                "x_zero: stock_left, y_zero: stock_rear",
            )
        } else {
            (
                "x_zero: stock_center, y_zero: stock_center",
                "x_zero: stock_center, y_zero: stock_center",
                "x_zero: stock_center, y_zero: stock_center",
            )
        };
        format!(
            r#"clearnc v1
program "Issue55_MultiSetup_SideFlip" {{
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
  author:   engineer
}}
stock {{ form: block, size: (120mm, 90mm, 38mm) }}
tools {{
  tool em10 {{ pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 35mm, center_cutting: true, material: coated_carbide }}
}}
contour outer_part {{ rect center: (0mm, 0mm), size: (100mm, 70mm), corner_rad: 5mm }}
contour op1_pkt    {{ rect center: (0mm, 0mm), size: (64mm, 40mm), corner_rad: 6mm }}
contour op2_pkt    {{ rect center: (0mm, 0mm), size: (56mm, 36mm), corner_rad: 6mm }}
contour op3_side   {{ rect center: (0mm, 0mm), size: (60mm, 24mm), corner_rad: 6mm }}

setup "Op 1 - Top +Z" (axis: +Z) {{
  workholding {{ type: vise, grip_z: 8mm, jaw_top_z: -28mm, parallels_top_z: -36mm }}
  datum {{ work_offset: "G54", {op1_xy}, z_zero: stock_top }}
  safety {{ retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }}

  step "Outer Profile" {{
    profile_outside {{
      tool: em10, contour: outer_part, z_top: 0mm, z_bottom: -14mm, step_down: 7mm,
      speed: 7500 rpm, feed: 1400 mm/min, coolant: flood
    }}
  }}

  step "Op1 Adaptive Pocket" {{
    pocket {{
      tool: em10, boundary: op1_pkt, z_top: 0mm, z_bottom: -6mm, step_down: 6mm, step_over: 18%,
      strategy: adaptive, entry: helix(dia: 6mm, ramp: 2.5deg), leave_wall: 0.2mm,
      speed: 7500 rpm, feed: 1500 mm/min, coolant: flood
    }}
  }}
}}

setup "Op 2 - Back -Z" (axis: -Z) {{
  workholding {{ type: vise, from_setup: 1, flip: flip_front_to_back, jaw_top_z: -20mm, parallels_top_z: -32mm }}
  datum {{ work_offset: "G55", part_thickness: 32mm, {op2_xy}, z_zero: finished_top_face }}
  safety {{ retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }}

  step "Op2 Adaptive Pocket" {{
    pocket {{
      tool: em10, boundary: op2_pkt, z_top: 0mm, z_bottom: -5mm, step_down: 5mm, step_over: 18%,
      strategy: adaptive, entry: helix(dia: 6mm, ramp: 2.5deg), leave_wall: 0.2mm,
      speed: 7500 rpm, feed: 1500 mm/min, coolant: flood
    }}
  }}
}}

setup "Op 3 - Side +Y" (axis: +Y) {{
  workholding {{ type: vise, from_setup: 1, flip: stand_back_up, jaw_top_z: -50mm, parallels_top_z: -80mm }}
  datum {{ work_offset: "G56", {op3_xy}, z_zero: stock_top }}
  safety {{ retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }}

  step "Op3 Side Adaptive Pocket" {{
    pocket {{
      tool: em10, boundary: op3_side, z_top: 0mm, z_bottom: -6mm, step_down: 6mm, step_over: 18%,
      strategy: adaptive, entry: helix(dia: 6mm, ramp: 2.5deg), leave_wall: 0.2mm,
      speed: 7500 rpm, feed: 1500 mm/min, coolant: flood
    }}
  }}
}}
"#
        )
    };

    let ref_src = make_src(false);
    let ref_res = assert_clean_compile_sim_and_gcode("multisetup_stock_center", &ref_src);
    let ref_plan = ref_res.motion_plan.as_ref().unwrap();

    let corner_src = make_src(true);
    let (_, expanded) = validate_source(&corner_src);
    let prog = expanded.expect("expanded multi-setup program");
    let corner_res = assert_clean_compile_sim_and_gcode("multisetup_corner_datums", &corner_src);
    let corner_plan = corner_res.motion_plan.as_ref().unwrap();

    for setup_i in 0..3 {
        let df = resolve_mill3_xy_datum(&prog, &prog.setups[setup_i]);
        assert!(
            df.is_shifted(),
            "Setup {} should have a non-zero corner datum shift",
            setup_i + 1
        );
        let ref_pkts = pocket_moves(&ref_plan.setups[setup_i].moves);
        let act_pkts = pocket_moves(&corner_plan.setups[setup_i].moves);
        assert_exact_translated_pocket_parity(
            &format!("multisetup_op{}", setup_i + 1),
            &ref_pkts,
            &act_pkts,
            df.shift_x,
            df.shift_y,
        );
    }
}
