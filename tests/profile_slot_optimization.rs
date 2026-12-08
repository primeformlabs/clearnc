use clearnc::{
    certify_program, compile_program_full, CertifyExecOptions, CertifyRequest, CompiledGcode,
    ENGINE_LEAN4, ENGINE_WASM,
};

fn gcode_text(gc: &CompiledGcode) -> String {
    match gc {
        CompiledGcode::Single(s) => s.clone(),
        CompiledGcode::Setups(map) => {
            let mut entries: Vec<(&String, &String)> = map.iter().collect();
            entries.sort_by(|a, b| a.0.cmp(b.0));
            entries
                .into_iter()
                .map(|(_, v)| v.as_str())
                .collect::<Vec<_>>()
                .join("\n")
        }
    }
}

fn certify_with_lean4_if_available(src: &str, controller: &str) {
    let req = CertifyRequest {
        source: src.to_string(),
        controller: Some(controller.to_string()),
        tooling_map: None,
        tool_offsets: None,
        program_number: None,
        optimize_tool_changes: Some(false),
        resolution: Some("standard".to_string()),
        mill3_post: None,
        lathe_post: None,
        pickup_mode: Some("manual".to_string()),
        has_probe: Some(false),
        gcode_override: None,
    };
    let wasm_rep = certify_program(
        &req,
        &CertifyExecOptions {
            force_wasm_engine: true,
            ..Default::default()
        },
    );
    assert!(
        wasm_rep.ok && wasm_rep.status == "certified",
        "WASM safety certification failed on {controller}: {:#?}",
        wasm_rep.failures
    );
    let rep = certify_program(&req, &CertifyExecOptions::default());
    assert!(
        rep.ok && rep.status == "certified",
        "Safety certification failed on {controller} (engine={}): {:#?}",
        rep.engine,
        rep.failures
    );
    assert!(
        rep.engine == ENGINE_LEAN4 || rep.engine == ENGINE_WASM,
        "unexpected engine: {}",
        rep.engine
    );
}

#[test]
fn multi_depth_closed_profiles_use_continuous_helical_ramping_and_flat_floor_cleanup() {
    let src = r#"clearnc v1
program "Helical_Profiles_Test" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (110mm, 80mm, 24mm) }
tools {
  tool em_10 { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 26mm, reach: 42mm, center_cutting: true }
  tool em_6  { type: flat_end_mill, dia: 6mm,  flutes: 3, flute_len: 22mm, reach: 35mm, center_cutting: true }
}
contour outer_rect { rect center: (0mm, 0mm), size: (80mm, 50mm), corner_rad: 4mm }
contour inner_cav  { rect center: (0mm, 0mm), size: (50mm, 30mm), corner_rad: 5mm }
contour bore_c     { circle center: (0mm, 0mm), dia: 16mm }

setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 6mm, jaw_top_z: -18mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }

  step "Helical outside profile" {
    profile_outside {
      tool: em_10
      contour: outer_rect
      z_top: 0mm
      z_bottom: -12mm
      step_down: 4mm
      lead_in: arc(rad: 3mm)
      speed: 8000 rpm
      feed: 1400 mm/min
      coolant: flood
    }
  }

  step "Helical inside rect profile" {
    profile_inside {
      tool: em_6
      contour: inner_cav
      z_top: 0mm
      z_bottom: -9mm
      step_down: 3mm
      lead_in: arc(rad: 2mm)
      speed: 10000 rpm
      feed: 1000 mm/min
      coolant: flood
    }
  }

  step "Helical circular bore profile" {
    profile_inside {
      tool: em_6
      contour: bore_c
      z_top: 0mm
      z_bottom: -9mm
      step_down: 3mm
      lead_in: arc(rad: 1.5mm)
      speed: 10000 rpm
      feed: 900 mm/min
      coolant: flood
    }
  }
}
"#;

    let res = compile_program_full(
        src,
        Some("mitsubishi_m80"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    assert!(res.ok, "compile failed:\n{}", res.validation.format_human());
    let gv = res.gcode_verification.as_ref().expect("gcode_verification");
    assert!(
        gv.ok && gv.sim_collisions_total == 0 && gv.part_gouges_total == 0,
        "verification failed (crashes={}, gouges={}): {:#?}",
        gv.sim_collisions_total,
        gv.part_gouges_total,
        gv.issues
    );

    let moves = &res.motion_plan.as_ref().unwrap().setups[0].moves;

    // Verify each of the 3 multi-depth profile steps:
    // 1) ZERO mid-depth Z retracts (rapid Z moves occur only before first cut and after final cut)
    // 2) Continuous helical Z descent on both lines and arcs (valid I/J radial consistency <= 0.005mm)
    // 3) Clean flat floor cleanup pass at z_bottom
    for &(step_idx, z_bot) in &[(1usize, -12.0f64), (2, -9.0), (3, -9.0)] {
        let step_moves: Vec<_> = moves
            .iter()
            .filter(|m| m.step_index == step_idx)
            .collect();
        let mut cur_x = 0.0f64;
        let mut cur_y = 0.0f64;
        let mut cur_z = 30.0f64;
        let mut in_cut = false;
        let mut mid_depth_retracts = 0usize;
        let mut helical_arcs = 0usize;
        let mut helical_descents = 0usize;
        let mut floor_cuts = 0usize;
        let mut max_ij_err = 0.0f64;

        for mv in &step_moves {
            let nx = mv.x.unwrap_or(cur_x);
            let ny = mv.y.unwrap_or(cur_y);
            let nz = mv.z.unwrap_or(cur_z);

            if mv.kind == "rapid" && nz > cur_z + 1e-4 && in_cut && cur_z > z_bot + 1e-3 {
                mid_depth_retracts += 1;
            }

            if matches!(mv.kind.as_str(), "linear" | "arc_cw" | "arc_ccw") {
                if nz < -1e-4 {
                    in_cut = true;
                }
                let dz = cur_z - nz;
                let dxy = (nx - cur_x).hypot(ny - cur_y);
                if dz > 1e-4 && dxy > 1e-4 {
                    helical_descents += 1;
                    if mv.kind.starts_with("arc") {
                        helical_arcs += 1;
                        let cx = cur_x + mv.i.unwrap_or(0.0);
                        let cy = cur_y + mv.j.unwrap_or(0.0);
                        let r0 = (cur_x - cx).hypot(cur_y - cy);
                        let r1 = (nx - cx).hypot(ny - cy);
                        max_ij_err = max_ij_err.max((r0 - r1).abs());
                    }
                }
                if (nz - z_bot).abs() < 1e-3 && (cur_z - z_bot).abs() < 1e-3 && dxy > 1e-4 {
                    floor_cuts += 1;
                }
            }
            cur_x = nx;
            cur_y = ny;
            cur_z = nz;
        }

        assert_eq!(
            mid_depth_retracts, 0,
            "step {step_idx} must have ZERO mid-depth Z retracts during helical ramping"
        );
        assert!(
            helical_descents >= 2,
            "step {step_idx} expected continuous helical Z descent moves, got {helical_descents}"
        );
        assert!(
            helical_arcs >= 2,
            "step {step_idx} expected helical G02/G03 arcs with Z interpolation, got {helical_arcs}"
        );
        assert!(
            max_ij_err < 0.005,
            "step {step_idx} helical arc I/J radial error {max_ij_err:.6}mm exceeds 0.005mm"
        );
        assert!(
            floor_cuts >= 2,
            "step {step_idx} expected clean flat floor cleanup pass at Z={z_bot}, got {floor_cuts} floor moves"
        );
    }

    // Compare against explicit stepped `entry: plunge`: stepped plunge emits mid-depth retracts,
    // whereas helical ramping eliminates all mid-depth retracts & re-plunges!
    let plunge_src = src.replace("step_down: 4mm", "step_down: 4mm\n      entry: plunge");
    let plunge_res = compile_program_full(
        &plunge_src,
        Some("mitsubishi_m80"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    assert!(plunge_res.ok);
    let plunge_s1_rapids = plunge_res
        .motion_plan
        .as_ref()
        .unwrap()
        .setups[0]
        .moves
        .iter()
        .filter(|m| m.step_index == 1 && m.kind == "rapid")
        .count();
    let helix_s1_rapids = moves
        .iter()
        .filter(|m| m.step_index == 1 && m.kind == "rapid")
        .count();
    assert!(
        helix_s1_rapids < plunge_s1_rapids,
        "helical ramping ({helix_s1_rapids} rapids) must eliminate mid-depth rapid retracts/repositions vs plunge ({plunge_s1_rapids} rapids)"
    );

    certify_with_lean4_if_available(src, "mitsubishi_m80");
}

#[test]
fn lead_in_starts_at_midpoint_of_longest_straight_edge_not_corner() {
    let src = r#"clearnc v1
program "Midpoint_Longest_Edge_Test" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (120mm, 70mm, 20mm) }
tools {
  tool em_10 { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 24mm, reach: 38mm, center_cutting: true }
  tool ch_10 { type: chamfer_mill,  dia: 10mm, angle: 90deg, tip_rad: 0.2mm, reach: 25mm }
}
contour asym_rect { rect center: (0mm, 0mm), size: (90mm, 40mm), corner_rad: 4mm }
contour asym_poly {
  polygon points: [
    (-35mm, -15mm),
    ( 35mm, -15mm),
    ( 20mm,  15mm),
    (-20mm,  15mm)
  ]
}

setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 5mm, jaw_top_z: -15mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }

  step "Outside profile on asymmetric rect" {
    profile_outside {
      tool: em_10
      contour: asym_rect
      z_top: 0mm
      z_bottom: -8mm
      step_down: 4mm
      lead_in: arc(rad: 3mm)
      speed: 8000 rpm
      feed: 1400 mm/min
      coolant: flood
    }
  }

  step "Outside profile on trapezoid (bottom edge 70mm is uniquely longest)" {
    profile_outside {
      tool: em_10
      contour: asym_poly
      z_top: 0mm
      z_bottom: -4mm
      step_down: 4mm
      speed: 8000 rpm
      feed: 1400 mm/min
      coolant: flood
    }
  }

  step "Edge break on asymmetric rect" {
    edge_break {
      tool: ch_10
      contour: asym_rect
      side: outside
      z_face: 0mm
      size: 0.5mm
      speed: 10000 rpm
      feed: 900 mm/min
      coolant: flood
    }
  }
}
"#;

    let res = compile_program_full(
        src,
        Some("mitsubishi_m80"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    assert!(res.ok, "compile failed:\n{}", res.validation.format_human());
    let gv = res.gcode_verification.as_ref().expect("gcode_verification");
    assert!(
        gv.ok && gv.sim_collisions_total == 0 && gv.part_gouges_total == 0,
        "verification failed: {:#?}",
        gv.issues
    );

    let moves = &res.motion_plan.as_ref().unwrap().setups[0].moves;

    // Step 1: arc lead-in ends right at the midpoint of the 90mm horizontal edge (X=0.0, Y=±25.0),
    // strictly away from corner X=±41.0.
    let s1_lead_in = moves
        .iter()
        .find(|m| m.step_index == 1 && m.meta.get("arc_lead_in").and_then(|v| v.as_bool()) == Some(true))
        .expect("step 1 arc_lead_in move");
    let lx = s1_lead_in.x.expect("lead_in x");
    let ly = s1_lead_in.y.expect("lead_in y");
    assert!(
        lx.abs() < 1e-3 && (ly.abs() - 25.0).abs() < 1e-3,
        "step 1 lead-in must land on midpoint of longest 90mm edge (0, ±25), got ({lx:.3}, {ly:.3})"
    );

    // Step 2: trapezoid's uniquely longest edge is the bottom edge (-35,-15) -> (35,-15) (length 70mm).
    // Offset outward by R=5mm -> midpoint is (0.0, -20.0), NOT a corner vertex!
    let s2_rapid_xy = moves
        .iter()
        .find(|m| m.step_index == 2 && m.kind == "rapid" && m.x.is_some() && m.y.is_some())
        .expect("step 2 rapid XY");
    let rx2 = s2_rapid_xy.x.unwrap();
    let ry2 = s2_rapid_xy.y.unwrap();
    assert!(
        rx2.abs() < 1e-3 && (ry2 - (-20.0)).abs() < 1e-3,
        "step 2 trapezoid must start at midpoint of uniquely longest bottom edge (0, -20), got ({rx2:.3}, {ry2:.3})"
    );

    // Step 3: edge_break on asym_rect (90x40) must start at midpoint of 90mm edge (X=0.0), NOT corner!
    let s3_rapid_xy = moves
        .iter()
        .find(|m| m.step_index == 3 && m.kind == "rapid" && m.x.is_some() && m.y.is_some())
        .expect("step 3 rapid XY");
    let rx3 = s3_rapid_xy.x.unwrap();
    let ry3 = s3_rapid_xy.y.unwrap();
    assert!(
        rx3.abs() < 1e-3 && ry3.abs() > 19.5,
        "step 3 edge_break must enter at midpoint of longest 90mm edge (X=0), got ({rx3:.3}, {ry3:.3})"
    );

    certify_with_lean4_if_available(src, "mitsubishi_m80");
}

#[test]
fn multi_depth_slot_uses_continuous_bidirectional_zigzag_ramping() {
    let src = r#"clearnc v1
program "Bidirectional_Zigzag_Slot_Test" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (110mm, 80mm, 22mm) }
tools {
  tool em_8 { type: flat_end_mill, dia: 8mm, flutes: 3, flute_len: 24mm, reach: 38mm, center_cutting: true }
}
contour wide_slot { slot from: (-25mm, -18mm), to: (25mm, -18mm), width: 12mm }

setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 6mm, jaw_top_z: -16mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }

  step "Multi-depth straight slot" {
    slot {
      tool: em_8
      path: line from (-30mm, 15mm) to (30mm, 15mm)
      z_top: 0mm
      z_bottom: -8mm
      step_down: 2mm
      speed: 8000 rpm
      feed: 1000 mm/min
      coolant: flood
    }
  }

  step "Multi-depth wider obround slot" {
    slot {
      tool: em_8
      contour: wide_slot
      z_top: 0mm
      z_bottom: -6mm
      step_down: 2mm
      speed: 8000 rpm
      feed: 1000 mm/min
      coolant: flood
    }
  }
}
"#;

    let res = compile_program_full(
        src,
        Some("mitsubishi_m80"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    assert!(res.ok, "compile failed:\n{}", res.validation.format_human());
    let gv = res.gcode_verification.as_ref().expect("gcode_verification");
    assert!(
        gv.ok && gv.sim_collisions_total == 0 && gv.part_gouges_total == 0,
        "verification failed: {:#?}",
        gv.issues
    );

    let moves = &res.motion_plan.as_ref().unwrap().setups[0].moves;

    // Step 1: open straight slot (-30 -> +30, Z 0 -> -8, step_down 2mm)
    // Must ramp continuously back and forth (+X, -X, +X, -X) with ZERO mid-depth retracts,
    // ZERO vertical plunges below z_top, and one flat cleanup pass at Z=-8 at full feed=1000.
    let mut cur_x = 0.0f64;
    let mut cur_z = 30.0f64;
    let mut in_cut = false;
    let mut mid_retracts = 0usize;
    let mut vertical_plunges_in_stock = 0usize;
    let mut ramp_dirs: Vec<i32> = Vec::new();
    let mut flat_floor_moves = 0usize;

    for mv in moves.iter().filter(|m| m.step_index == 1) {
        let nx = mv.x.unwrap_or(cur_x);
        let nz = mv.z.unwrap_or(cur_z);
        if mv.kind == "rapid" && nz > cur_z + 1e-4 && in_cut && cur_z > -8.0 + 1e-3 {
            mid_retracts += 1;
        }
        if mv.kind == "linear" {
            let dx = nx - cur_x;
            let dz = cur_z - nz;
            if nz < -1e-4 {
                in_cut = true;
            }
            if dz > 1e-4 && dx.abs() < 1e-4 && nz < -1e-4 {
                vertical_plunges_in_stock += 1;
            }
            if dz > 1e-4 && dx.abs() > 1.0 {
                ramp_dirs.push(if dx > 0.0 { 1 } else { -1 });
            }
            if (nz - (-8.0)).abs() < 1e-3
                && (cur_z - (-8.0)).abs() < 1e-3
                && dx.abs() > 50.0
                && mv.feed.unwrap_or(0.0) >= 999.0
            {
                flat_floor_moves += 1;
            }
        }
        cur_x = nx;
        cur_z = nz;
    }

    assert_eq!(mid_retracts, 0, "straight slot must have 0 mid-depth Z retracts");
    assert_eq!(
        vertical_plunges_in_stock, 0,
        "straight slot must have 0 vertical plunges below z_top"
    );
    assert!(
        ramp_dirs.len() >= 4,
        "expected >= 4 zigzag ramp legs for 8mm depth / 2mm step_down, got {ramp_dirs:?}"
    );
    for pair in ramp_dirs.windows(2) {
        assert_eq!(
            pair[0], -pair[1],
            "consecutive zigzag legs must alternate direction (+X / -X), got {ramp_dirs:?}"
        );
    }
    assert_eq!(
        flat_floor_moves, 1,
        "expected exactly 1 full-length flat floor cleanup pass at Z=-8mm"
    );

    // Step 2: closed wider obround slot also has 0 mid-depth retracts and flat floor pass at Z=-6
    let mut cur_z2 = 30.0f64;
    let mut in_cut2 = false;
    let mut mid_retracts2 = 0usize;
    let mut floor_moves2 = 0usize;
    for mv in moves.iter().filter(|m| m.step_index == 2) {
        let nz = mv.z.unwrap_or(cur_z2);
        if mv.kind == "rapid" && nz > cur_z2 + 1e-4 && in_cut2 && cur_z2 > -6.0 + 1e-3 {
            mid_retracts2 += 1;
        }
        if matches!(mv.kind.as_str(), "linear" | "arc_cw" | "arc_ccw") {
            if nz < -1e-4 {
                in_cut2 = true;
            }
            if (nz - (-6.0)).abs() < 1e-3 && (cur_z2 - (-6.0)).abs() < 1e-3 {
                floor_moves2 += 1;
            }
        }
        cur_z2 = nz;
    }
    assert_eq!(mid_retracts2, 0, "wider obround slot must have 0 mid-depth retracts");
    assert!(floor_moves2 >= 3, "wider obround slot must finish with flat floor lap");

    certify_with_lean4_if_available(src, "mitsubishi_m80");
}

#[test]
fn explicit_entry_plunge_and_controller_crc_and_single_pass_behave_safely_and_certify() {
    // 1. Controller CRC (`comp_mode: controller`) with helical ramping on both profile_outside
    //    and profile_inside (both arc lead-in and linear lead-in), plus explicit `entry: plunge`
    //    and `helix_ramp: false` stepped modes, plus single-pass finish profile!
    let src = r#"clearnc v1
program "CRC_Helix_And_OptOut_Test" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (120mm, 90mm, 24mm) }
tools {
  tool em_10 { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 26mm, reach: 42mm, center_cutting: true }
  tool em_6  { type: flat_end_mill, dia: 6mm,  flutes: 3, flute_len: 22mm, reach: 35mm, center_cutting: true }
}
contour outer_c { rect center: (0mm, 0mm), size: (80mm, 50mm), corner_rad: 5mm }
contour inner_c { rect center: (0mm, 0mm), size: (52mm, 32mm), corner_rad: 5mm }

setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 6mm, jaw_top_z: -18mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }

  step "Controller CRC helical outside profile with arc lead-in" {
    profile_outside {
      tool: em_10
      contour: outer_c
      z_top: 0mm
      z_bottom: -10mm
      step_down: 5mm
      comp_mode: controller
      lead_in: arc(rad: 6mm)
      speed: 8000 rpm
      feed: 1200 mm/min
      coolant: flood
    }
  }

  step "Controller CRC helical inside profile with linear lead-in" {
    profile_inside {
      tool: em_6
      contour: inner_c
      z_top: 0mm
      z_bottom: -6mm
      step_down: 3mm
      comp_mode: controller
      speed: 9000 rpm
      feed: 900 mm/min
      coolant: flood
    }
  }

  step "Explicit entry: plunge keeps stepped levels" {
    profile_outside {
      tool: em_10
      contour: outer_c
      z_top: 0mm
      z_bottom: -10mm
      step_down: 5mm
      entry: plunge
      speed: 8000 rpm
      feed: 1200 mm/min
      coolant: flood
    }
  }

  step "Explicit helix_ramp: false keeps stepped levels" {
    profile_outside {
      tool: em_10
      contour: outer_c
      z_top: 0mm
      z_bottom: -10mm
      step_down: 5mm
      helix_ramp: false
      speed: 8000 rpm
      feed: 1200 mm/min
      coolant: flood
    }
  }

  step "Single-pass finish profile stays planar (no helical ramp)" {
    profile_outside {
      tool: em_10
      contour: outer_c
      z_top: 0mm
      z_bottom: -5mm
      step_down: 5mm
      lead_in: arc(rad: 3mm)
      speed: 8000 rpm
      feed: 1200 mm/min
      coolant: flood
    }
  }
}
"#;

    let res = compile_program_full(
        src,
        Some("mitsubishi_m80"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    assert!(res.ok, "compile failed:\n{}", res.validation.format_human());
    let gv = res.gcode_verification.as_ref().expect("gcode_verification");
    assert!(
        gv.ok && gv.sim_collisions_total == 0 && gv.part_gouges_total == 0,
        "verification failed: {:#?}",
        gv.issues
    );

    let nc = gcode_text(res.gcode.as_ref().unwrap());
    // Every G41/G42/G40 block must be on a linear G01 move (never on G02/G03!)
    let mut saw_g41 = false;
    let mut saw_g40 = false;
    for line in nc.lines() {
        let t = line.trim();
        if t.starts_with('(') {
            continue;
        }
        let has_comp = t.contains("G41") || t.contains("G42") || (t.contains("G40") && !t.contains("G21"));
        if has_comp {
            assert!(
                !t.contains("G02") && !t.contains("G03"),
                "CRC G40/G41/G42 must never appear on an arc block: {t}"
            );
            if t.contains("G41") || t.contains("G42") {
                saw_g41 = true;
                assert!(t.contains("G01"), "CRC activation must be on G01 linear move: {t}");
            }
            if t.contains("G40") {
                saw_g40 = true;
            }
        }
    }
    assert!(saw_g41 && saw_g40, "expected G41/G42 activation and G40 cancel in G-code");

    let moves = &res.motion_plan.as_ref().unwrap().setups[0].moves;

    // Steps 1 & 2 (CRC helical): G41 must activate in air (Z > 0) before helical descent!
    for step_idx in [1usize, 2] {
        let crc_on = moves
            .iter()
            .find(|m| m.step_index == step_idx && m.meta.get("crc_lead_in").and_then(|v| v.as_bool()) == Some(true))
            .expect("crc_lead_in move");
        assert_eq!(crc_on.kind, "linear", "step {step_idx} CRC must activate on linear move");
        assert!(
            crc_on.z.unwrap_or(0.0) > 0.0,
            "step {step_idx} CRC must activate in air above z_top=0, got Z={:?}",
            crc_on.z
        );
    }

    // Steps 3 & 4 (explicit `entry: plunge` and `helix_ramp: false`): must have ZERO helical XY+Z moves!
    for step_idx in [3usize, 4] {
        let mut cur_x = 0.0f64;
        let mut cur_y = 0.0f64;
        let mut cur_z = 30.0f64;
        let mut helical_count = 0usize;
        for mv in moves.iter().filter(|m| m.step_index == step_idx) {
            let nx = mv.x.unwrap_or(cur_x);
            let ny = mv.y.unwrap_or(cur_y);
            let nz = mv.z.unwrap_or(cur_z);
            if matches!(mv.kind.as_str(), "linear" | "arc_cw" | "arc_ccw")
                && (cur_z - nz).abs() > 1e-4
                && (nx - cur_x).hypot(ny - cur_y) > 1e-4
            {
                helical_count += 1;
            }
            cur_x = nx;
            cur_y = ny;
            cur_z = nz;
        }
        assert_eq!(
            helical_count, 0,
            "step {step_idx} with explicit plunge / helix_ramp: false must NOT emit helical XY+Z moves"
        );
    }

    // Step 5 (single-pass finish profile): must stay planar at Z=-5mm (zero helical XY+Z moves)!
    {
        let mut cur_x = 0.0f64;
        let mut cur_y = 0.0f64;
        let mut cur_z = 30.0f64;
        let mut helical_count = 0usize;
        for mv in moves.iter().filter(|m| m.step_index == 5) {
            let nx = mv.x.unwrap_or(cur_x);
            let ny = mv.y.unwrap_or(cur_y);
            let nz = mv.z.unwrap_or(cur_z);
            if matches!(mv.kind.as_str(), "linear" | "arc_cw" | "arc_ccw")
                && (cur_z - nz).abs() > 1e-4
                && (nx - cur_x).hypot(ny - cur_y) > 1e-4
            {
                helical_count += 1;
            }
            cur_x = nx;
            cur_y = ny;
            cur_z = nz;
        }
        assert_eq!(
            helical_count, 0,
            "single-pass finish profile must remain planar with 0 helical moves"
        );
    }

    // Must certify cleanly via Lean 4 / WASM Safety Gate!
    certify_with_lean4_if_available(src, "mitsubishi_m80");
    certify_with_lean4_if_available(src, "fanuc_mill");

    // Negative validator test: non-boolean `helix_ramp` rejected cleanly
    let bad_src = src.replace("helix_ramp: false", "helix_ramp: 5mm");
    let bad_res = compile_program_full(&bad_src, Some("mitsubishi_m80"), None, None, Some(false), Some("standard"));
    assert!(!bad_res.ok, "non-boolean helix_ramp must be rejected");
    assert!(
        bad_res.validation.diagnostics.iter().any(|d| d.rule == "invalid_helix_ramp"),
        "expected invalid_helix_ramp diagnostic, got {:?}",
        bad_res.validation.diagnostics
    );
}

#[test]
fn sequential_outer_profiles_are_strictly_monotonic_inward_with_corner_clipping() {
    // Reproduces shop-floor report on 114x100 R10 SUS304 plate inside 125x104 stock with
    // sequential `leave_wall: 4.2 -> 2.8 -> 1.4 -> 0.25 -> 0.0` outer profiles:
    // 1. After Pass 1 (`leave_wall: 4.2mm`) clears to Y=60.2, subsequent passes MUST step
    //    strictly monotonically inward (`60.2 -> 58.8 -> 57.4 -> 56.25 -> 56.0`) and NEVER
    //    jump back outside to Y=64.8 / 63.4 / 62.25!
    // 2. Corner-only raw-stock protrusion on Pass 1 emits short corner-clipping arcs instead
    //    of full-perimeter empty-air laps at Y=63.2.
    let src = r#"clearnc v1
program "Monotonic_Outer_Profile_SUS304" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (125mm, 104mm, 16mm) }
tools {
  tool em_12 { pocket: 2, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 26mm, reach: 28mm, center_cutting: true, comp_mode: wear, material: coated_carbide }
}
contour outer_profile {
  rect center: (0mm, 0mm), size: (114mm, 100mm), corner_rad: 10mm
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 8mm, jaw_top_z: -8mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }

  step "Sequential radial step-in outer profile" {
    profile_outside { tool: em_12, contour: outer_profile, z_top: 0mm, z_bottom: -6.0mm, step_down: 4.8mm, leave_wall: 4.2mm,  comp_mode: wear, lead_in: arc(rad: 3mm), speed: 2150 rpm, feed: 520 mm/min, coolant: flood }
    profile_outside { tool: em_12, contour: outer_profile, z_top: 0mm, z_bottom: -6.0mm, step_down: 4.8mm, leave_wall: 2.8mm,  comp_mode: wear, lead_in: arc(rad: 3mm), speed: 2150 rpm, feed: 520 mm/min, coolant: flood }
    profile_outside { tool: em_12, contour: outer_profile, z_top: 0mm, z_bottom: -6.0mm, step_down: 4.8mm, leave_wall: 1.4mm,  comp_mode: wear, lead_in: arc(rad: 3mm), speed: 2150 rpm, feed: 520 mm/min, coolant: flood }
    profile_outside { tool: em_12, contour: outer_profile, z_top: 0mm, z_bottom: -6.0mm, step_down: 4.8mm, leave_wall: 0.25mm, comp_mode: wear, lead_in: arc(rad: 3mm), speed: 2150 rpm, feed: 520 mm/min, coolant: flood }
    profile_outside { tool: em_12, contour: outer_profile, z_top: 0mm, z_bottom: -6.0mm, step_down: 6.0mm,                     comp_mode: wear, lead_in: arc(rad: 3mm), speed: 1950 rpm, feed: 420 mm/min, coolant: flood }
  }
}
"#;

    let res = compile_program_full(src, Some("mitsubishi_m80"), None, None, Some(false), Some("standard"));
    assert!(res.ok, "Compile failed:\n{}", res.validation.format_human());
    let sim = res.simulation.as_ref().expect("simulation");
    assert_eq!(sim.collision_count, 0, "Expected 0 collisions: {:?}", sim.collisions);
    let gcv = res.gcode_verification.as_ref().expect("gcode_verify");
    assert!(
        gcv.ok && gcv.sim_collisions_total == 0 && gcv.part_gouges_total == 0,
        "Expected clean gcode_verify: {:?}",
        gcv.issues
    );

    // Inspect the top-edge Y coordinates of every full-perimeter straight cut at X=47 (top edge).
    // They MUST be strictly non-increasing: 60.2 -> 58.8 -> 57.4 -> 56.25 -> 56.0 (never jumping
    // back out to 64.8 / 63.4 / 62.25, and never running a full-perimeter air cut at Y=63.2!).
    let plan = res.motion_plan.as_ref().expect("motion_plan");
    let mut top_edge_ys: Vec<f64> = Vec::new();
    let (mut cx, mut cy) = (0.0_f64, 0.0_f64);
    for mv in &plan.setups[0].moves {
        let nx = mv.x.unwrap_or(cx);
        let ny = mv.y.unwrap_or(cy);
        if mv.kind == "linear" && (nx - 47.0).abs() < 0.05 && ny > 50.0 && (cx - 0.0).abs() < 0.05 {
            if top_edge_ys.last().is_none_or(|&prev| (prev - ny).abs() > 1e-3) {
                top_edge_ys.push(ny);
            }
        }
        cx = nx;
        cy = ny;
    }

    assert_eq!(
        top_edge_ys.len(),
        5,
        "Expected exactly 5 monotonic full-perimeter radial passes (60.2, 58.8, 57.4, 56.25, 56.0), got {top_edge_ys:?}"
    );
    let expected = [60.2, 58.8, 57.4, 56.25, 56.0];
    for (got, exp) in top_edge_ys.iter().zip(expected.iter()) {
        assert!(
            (got - exp).abs() < 0.02,
            "Expected top-edge pass at Y={exp}, got Y={got} (full sequence: {top_edge_ys:?})"
        );
    }

    // Verify Pass 1's corner-only raw-stock excess used short corner-clipping arcs (not Y=63.2 straight air cuts)
    let corner_arcs = plan.setups[0]
        .moves
        .iter()
        .filter(|m| m.kind == "arc_cw" && m.z.is_some_and(|z| z < -0.1) && m.x.is_some_and(|x| x.abs() > 55.0))
        .count();
    assert!(corner_arcs >= 4, "Expected corner-clipping arcs on Pass 1, got {corner_arcs}");

    certify_with_lean4_if_available(src, "mitsubishi_m80");
    certify_with_lean4_if_available(src, "fanuc_mill");
}
