use std::path::PathBuf;
use std::time::Instant;

use clearnc::exact_session::{
    parse_exact_frame_binary, ExactSessionOptions, ExactSimSession, EXACT_FRAME_MAGIC,
    EXACT_FRAME_VERSION, FLAG_LATHE, FLAG_STEP_DEVIATION, FLAG_WATERTIGHT,
};

fn examples_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("examples")
}

/// Real 4-setup L-bracket program exercising:
/// - Op 1 (+Z): face_mill, adaptive pocket, outer profile, 118° twist drills, 0.3mm edge_break chamfer
/// - Op 2 (-Z, flip_front_to_back): O(1) flip_z_180 carryover + back facing + counterbore pocket + 0.3mm edge_break
/// - Op 3 (+X, stand_right_up): cross-axis ExactSolid3D carryover + side drills & slot pocket
/// - Op 4 (-Y, stand_front_up): cross-axis ExactSolid3D carryover + front mounting drills
const MULTI_SETUP_L_BRACKET_4OP: &str = r#"
clearnc v1

program "L_Bracket_4Setup_Exact" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
}

stock {
  form: block
  size: (100mm, 80mm, 30mm)
}

tools {
  tool fm50    { type: face_mill,     dia: 50mm, flutes: 5, reach: 40mm }
  tool em10    { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 30mm, reach: 45mm, center_cutting: true }
  tool em6     { type: flat_end_mill, dia: 6mm,  flutes: 3, flute_len: 22mm, reach: 35mm, center_cutting: true }
  tool dr6     { type: twist_drill,   dia: 6.0mm, angle: 118deg, max_depth: 35mm }
  tool chf10   { type: chamfer_mill,  dia: 10mm, tip_dia: 0.4mm, angle: 90deg, reach: 30mm }
}

contour outer_rect {
  rect center: (0mm, 0mm), size: (94mm, 74mm), corner_rad: 4mm
}

contour main_pocket {
  rect center: (-10mm, 0mm), size: (46mm, 42mm), corner_rad: 5mm
}

contour back_pocket {
  rect center: (10mm, 0mm), size: (36mm, 28mm), corner_rad: 4mm
}

contour side_slot {
  rect center: (0mm, 0mm), size: (24mm, 14mm), corner_rad: 3mm
}

setup "Op 1 - Top (+Z)" (axis: +Z) {
  workholding {
    type:      vise
    grip_z:    5mm
    jaw_top_z: -24mm
  }
  datum {
    x_zero: stock_center
    y_zero: stock_center
    z_zero: finished_top_face
  }
  safety {
    retract_z:     30mm
    clearance_z:   2mm
    cut_direction: climb
  }

  step "Face top surface" {
    face_mill {
      tool:      fm50
      from_z:    1.5mm
      to_z:      0mm
      step_down: 1.5mm
      step_over: 65%
      speed:     4000 rpm
      feed:      1500 mm/min
      coolant:   flood
    }
  }

  step "Adaptive main pocket" {
    adaptive_pocket {
      tool:        em10
      boundary:    main_pocket
      z_top:       0mm
      z_bottom:    -8mm
      step_down:   4mm
      step_over:   25%
      leave_wall:  0.2mm
      leave_floor: 0.1mm
      speed:       8000 rpm
      feed:        2000 mm/min
      coolant:     flood
    }
    profile_inside {
      tool:      em6
      contour:   main_pocket
      z_top:     0mm
      z_bottom:  -8mm
      step_down: 8mm
      speed:     9000 rpm
      feed:      1200 mm/min
      coolant:   flood
    }
  }

  step "Drill 2x through holes" {
    drill {
      tool:    dr6
      at:      [(26mm, -20mm), (26mm, 20mm)]
      z_top:   0mm
      depth:   18mm
      peck:    6mm
      speed:   5000 rpm
      feed:    450 mm/min
      coolant: flood
    }
  }

  step "Edge break 0.3mm chamfer" {
    edge_break {
      tool:       chf10
      contour:    main_pocket
      side:       inside
      z_face:     0mm
      size:       0.3mm
      tip_offset: 0.5mm
      speed:      7000 rpm
      feed:       800 mm/min
      coolant:    flood
    }
  }
}

setup "Op 2 - Back (-Z Flip)" (axis: -Z) {
  workholding {
    type:      vise
    flip:      flip_front_to_back
    from_setup: 1
    jaw_top_z: -16mm
  }
  datum {
    x_zero: stock_center
    y_zero: stock_center
    z_zero: finished_top_face
    part_thickness: 24mm
  }
  safety {
    retract_z:     30mm
    clearance_z:   2mm
    cut_direction: climb
  }

  step "Deck back carrier" {
    face_mill {
      tool:      fm50
      from_z:    4.5mm
      to_z:      0mm
      step_down: 2.25mm
      step_over: 65%
      speed:     4000 rpm
      feed:      1500 mm/min
      coolant:   flood
    }
  }

  step "Back relief pocket" {
    pocket {
      tool:        em10
      boundary:    back_pocket
      z_top:       0mm
      z_bottom:    -5mm
      step_down:   2.5mm
      step_over:   50%
      speed:       7500 rpm
      feed:        1600 mm/min
      coolant:     flood
    }
  }

  step "Op 2 edge break 0.3mm" {
    edge_break {
      tool:       chf10
      contour:    back_pocket
      side:       inside
      z_face:     0mm
      size:       0.3mm
      tip_offset: 0.5mm
      speed:      7000 rpm
      feed:       800 mm/min
      coolant:    flood
    }
  }
}

setup "Op 3 - Right Side (+X)" (axis: +X) {
  workholding {
    type:       vise
    flip:       stand_right_up
    from_setup: 1
    jaw_top_z:  -20mm
  }
  datum {
    x_zero: stock_center
    y_zero: stock_center
    z_zero: finished_top_face
  }
  safety {
    retract_z:     30mm
    clearance_z:   2mm
    cut_direction: climb
  }

  step "Side mounting holes" {
    drill {
      tool:    dr6
      at:      [(-24mm, 0mm), (24mm, 0mm)]
      z_top:   0mm
      depth:   14mm
      peck:    5mm
      speed:   5000 rpm
      feed:    450 mm/min
      coolant: flood
    }
  }

  step "Side alignment slot" {
    pocket {
      tool:      em6
      boundary:  side_slot
      z_top:     0mm
      z_bottom:  -4mm
      step_down: 4mm
      step_over: 50%
      speed:     8500 rpm
      feed:      1200 mm/min
      coolant:   flood
    }
  }
}

setup "Op 4 - Front Side (-Y)" (axis: -Y) {
  workholding {
    type:       vise
    flip:       stand_front_up
    from_setup: 1
    jaw_top_z:  -20mm
  }
  datum {
    x_zero: stock_center
    y_zero: stock_center
    z_zero: finished_top_face
  }
  safety {
    retract_z:     30mm
    clearance_z:   2mm
    cut_direction: climb
  }

  step "Front cross-drill" {
    drill {
      tool:    dr6
      at:      [(0mm, 0mm)]
      z_top:   0mm
      depth:   14mm
      peck:    5mm
      speed:   5000 rpm
      feed:    450 mm/min
      coolant: flood
    }
  }
}
"#;

/// Helper: extract flat `[x0,y0,z0, x1,y1,z1, x2,y2,z2, ...]` triangles from a decoded frame.
fn extract_step_tris_from_frame(tri_data: &[f32], tri_count: usize, dz_offset: f32) -> Vec<f32> {
    let mut out = Vec::with_capacity(tri_count * 9);
    for ti in 0..tri_count {
        for k in 0..3 {
            let off = ti * 27 + k * 9;
            out.push(tri_data[off]);
            out.push(tri_data[off + 1]);
            out.push(tri_data[off + 2] + dz_offset);
        }
    }
    out
}

static BENCH_SERIAL_LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());

fn ci_timing_multiplier() -> f64 {
    if std::env::var_os("CI").is_some() {
        3.0
    } else {
        1.0
    }
}

#[test]
fn multi_setup_4op_l_bracket_playback_benchmarks_features_and_step_deviation() {
    let _bench_guard = BENCH_SERIAL_LOCK
        .lock()
        .unwrap_or_else(|e| e.into_inner());
    let ci_mult = ci_timing_multiplier();
    let t0 = Instant::now();
    let mut session =
        ExactSimSession::from_source(MULTI_SETUP_L_BRACKET_4OP, &ExactSessionOptions::default())
            .expect("4-setup L-bracket ExactSimSession creation");
    let create_ms = t0.elapsed().as_secs_f64() * 1000.0;
    println!("[BENCH] 4-setup L-bracket session create: {create_ms:.2} ms");
    assert_eq!(session.setup_count(), 4);
    let create_budget = 600.0 * ci_mult;
    assert!(
        create_ms < create_budget,
        "4-setup session creation exceeded {create_budget:.0}ms budget: {create_ms:.2} ms"
    );

    // 1. Validate binary header, stride layout, and non-empty watertight frames across all 4 setups
    for setup_idx in 0..4 {
        let seg_count = session.segment_count(setup_idx);
        assert!(seg_count > 0, "setup {setup_idx} should have segments");

        let b0 = session.eval_frame(setup_idx, 0, 0.0, false);
        let f0 = parse_exact_frame_binary(&b0).expect("valid frame 0 binary");
        assert_eq!(f0.magic, EXACT_FRAME_MAGIC);
        assert_eq!(f0.version, EXACT_FRAME_VERSION);
        assert_eq!(f0.feature_json_len, 0);
        assert!(f0.features.is_none());
        assert!(f0.tri_count > 0);
        assert!(f0.edge_count > 0);
        assert_eq!(f0.tri_data.len(), (f0.tri_count as usize) * 27);
        assert_eq!(f0.edge_data.len(), (f0.edge_count as usize) * 12);
        assert_ne!(f0.flags & FLAG_WATERTIGHT, 0, "setup {setup_idx} frame 0 watertight");
        assert_eq!(f0.flags & FLAG_LATHE, 0);
        assert!(f0.volume_cm3 > 10.0);

        let b_end = session.eval_frame(setup_idx, seg_count, 0.0, true);
        let f_end = parse_exact_frame_binary(&b_end).expect("valid final frame binary");
        assert_eq!(f_end.magic, EXACT_FRAME_MAGIC);
        assert!(f_end.tri_count > 0);
        assert!(f_end.feature_json_len > 0);
        assert!(f_end.features.is_some());
        assert!(
            f_end.volume_cm3 < f0.volume_cm3,
            "setup {setup_idx} should remove material: start={:.3} cm3 end={:.3} cm3",
            f0.volume_cm3,
            f_end.volume_cm3
        );
        let feats = f_end.features.as_ref().unwrap();
        assert!(!feats.planes.is_empty(), "setup {setup_idx} planes");
        assert!(!feats.edges.is_empty(), "setup {setup_idx} edges");
        if setup_idx == 0 {
            assert!(
                !feats.cylinders.is_empty(),
                "Op 1 should extract drilled bore cylinders"
            );
            assert!(
                !feats.chamfers.is_empty(),
                "Op 1 should extract 0.3mm edge_break chamfers"
            );
        }
        println!(
            "[SETUP {}] segs={} tris={} edges={} vol={:.2}->{:.2} cm3 planes={} cyls={} chamfers={}",
            setup_idx + 1,
            seg_count,
            f_end.tri_count,
            f_end.edge_count,
            f0.volume_cm3,
            f_end.volume_cm3,
            feats.planes.len(),
            feats.cylinders.len(),
            feats.chamfers.len()
        );
    }

    // 2. Verify monotonic mid-cut volume reduction across fractional playback on Op 1
    let op1_segs = session.segment_count(0);
    let mut found_decreasing_midcut = false;
    for s in 0..op1_segs {
        let fa = parse_exact_frame_binary(&session.eval_frame(0, s, 0.0, false)).unwrap();
        let fb = parse_exact_frame_binary(&session.eval_frame(0, s, 0.5, false)).unwrap();
        let fc = parse_exact_frame_binary(&session.eval_frame(0, s, 1.0, false)).unwrap();
        assert!(
            fb.volume_cm3 <= fa.volume_cm3 + 1e-3 && fc.volume_cm3 <= fb.volume_cm3 + 1e-3,
            "Volume must decrease monotonically during cut seg {s}: {:.4} -> {:.4} -> {:.4}",
            fa.volume_cm3,
            fb.volume_cm3,
            fc.volume_cm3
        );
        if fa.volume_cm3 - fc.volume_cm3 > 0.05 && fa.volume_cm3 > fb.volume_cm3 && fb.volume_cm3 > fc.volume_cm3 {
            found_decreasing_midcut = true;
            break;
        }
    }
    assert!(
        found_decreasing_midcut,
        "Expected live mid-cut fractional semicircle progression with strictly decreasing volume"
    );

    // 3. Benchmark live incremental playback frames on Op 1, Op 2 (< 3.0 ms) and Op 3, Op 4 (< 8.0 ms)
    //    (Scaled for shared CI runners; stays well under 16.6 ms 60 fps frame budget while catching O(N^2) regressions.)
    let mut bench_results = Vec::new();
    for (setup_idx, base_budget_ms) in [(0usize, 3.0f64), (1usize, 3.0f64), (2usize, 8.0f64), (3usize, 8.0f64)] {
        let budget_ms = base_budget_ms * ci_mult;
        let segs = session.segment_count(setup_idx);
        let start_seg = (segs / 3).min(segs.saturating_sub(1));
        let n_samples = 16usize.min(segs.saturating_sub(start_seg).max(1));
        // Warm cursor at start_seg
        let _ = session.eval_frame(setup_idx, start_seg, 0.0, false);

        let tb = Instant::now();
        for k in 0..n_samples {
            let s = (start_seg + k).min(segs);
            let frac = if k % 2 == 0 { 0.5 } else { 0.0 };
            let buf = session.eval_frame(setup_idx, s, frac, false);
            assert!(buf.len() >= 32);
        }
        let avg_ms = (tb.elapsed().as_secs_f64() * 1000.0) / (n_samples as f64);
        println!(
            "[BENCH] Setup {} live eval_frame avg ({n_samples} frames): {avg_ms:.3} ms (budget < {budget_ms:.1} ms)",
            setup_idx + 1
        );
        bench_results.push((setup_idx, avg_ms, budget_ms));
    }
    for (setup_idx, avg_ms, budget_ms) in bench_results {
        assert!(
            avg_ms < budget_ms,
            "Setup {} live eval_frame avg {avg_ms:.3} ms exceeded budget {budget_ms:.1} ms",
            setup_idx + 1
        );
    }

    // 4. 3D STEP Deviation Heatmap on Op 1 AND Op 3!
    for setup_idx in [0usize, 2usize] {
        let seg_end = session.segment_count(setup_idx);
        let f_ref =
            parse_exact_frame_binary(&session.eval_frame(setup_idx, seg_end, 0.0, false)).unwrap();

        // 4a. Identical STEP target -> ~100% within tolerance, ~0 gouge & ~0 excess
        let exact_step_tris = extract_step_tris_from_frame(&f_ref.tri_data, f_ref.tri_count as usize, 0.0);
        let dev_same_buf =
            session.compute_step_deviation_3d(setup_idx, seg_end, &exact_step_tris, 0.05);
        let dev_same = parse_exact_frame_binary(&dev_same_buf).unwrap();
        assert_ne!(dev_same.flags & FLAG_STEP_DEVIATION, 0);
        let s_same = dev_same.features.as_ref().expect("STEP deviation summary");
        assert!(
            s_same.within_tol_pct.unwrap_or(0.0) >= 99.0,
            "Setup {} identical STEP within_tol_pct = {:?}",
            setup_idx + 1,
            s_same.within_tol_pct
        );
        assert!(s_same.max_gouge_mm.unwrap_or(9.0) <= 0.02);
        assert!(s_same.max_excess_mm.unwrap_or(9.0) <= 0.02);

        // 4b. Shifted STEP target (+0.6mm in Z) -> detects real deviation (gouge/excess > 0.3mm)
        let shifted_tris =
            extract_step_tris_from_frame(&f_ref.tri_data, f_ref.tri_count as usize, 0.6);
        let dev_shift_buf =
            session.compute_step_deviation_3d(setup_idx, seg_end, &shifted_tris, 0.05);
        let dev_shift = parse_exact_frame_binary(&dev_shift_buf).unwrap();
        assert_ne!(dev_shift.flags & FLAG_STEP_DEVIATION, 0);
        let s_shift = dev_shift.features.as_ref().expect("shifted STEP summary");
        let max_dev = s_shift
            .max_gouge_mm
            .unwrap_or(0.0)
            .max(s_shift.max_excess_mm.unwrap_or(0.0));
        assert!(
            max_dev >= 0.35,
            "Setup {} shifted STEP should detect >= 0.35mm deviation (got {:?})",
            setup_idx + 1,
            s_shift
        );
        assert!(s_shift.within_tol_pct.unwrap_or(100.0) < 95.0);
        println!(
            "[STEP DEV Setup {}] exact_match={:.1}% | shifted_0.6mm: max_gouge={:.3}mm max_excess={:.3}mm within_tol={:.1}%",
            setup_idx + 1,
            s_same.within_tol_pct.unwrap_or(0.0),
            s_shift.max_gouge_mm.unwrap_or(0.0),
            s_shift.max_excess_mm.unwrap_or(0.0),
            s_shift.within_tol_pct.unwrap_or(0.0)
        );
    }
}

#[test]
fn lathe_exact_profile_binary_flag_and_monotonic_turning() {
    let src = std::fs::read_to_string(examples_dir().join("drive_shaft_lathe.cnc"))
        .expect("read drive_shaft_lathe.cnc");
    let mut session = ExactSimSession::from_source(&src, &ExactSessionOptions::default())
        .expect("create lathe ExactSimSession");
    assert!(session.setup_count() >= 1);
    let segs = session.segment_count(0);
    assert!(segs > 0);

    let f0 = parse_exact_frame_binary(&session.eval_frame(0, 0, 0.0, false)).unwrap();
    let fmid = parse_exact_frame_binary(&session.eval_frame(0, segs / 2, 0.5, false)).unwrap();
    let fend = parse_exact_frame_binary(&session.eval_frame(0, segs, 0.0, true)).unwrap();

    for (lbl, f) in [("start", &f0), ("mid", &fmid), ("end", &fend)] {
        assert_eq!(f.magic, EXACT_FRAME_MAGIC, "lathe {lbl} magic");
        assert_ne!(f.flags & FLAG_LATHE, 0, "lathe {lbl} FLAG_LATHE must be set");
        assert_ne!(f.flags & FLAG_WATERTIGHT, 0, "lathe {lbl} watertight");
        assert!(f.tri_count > 0, "lathe {lbl} non-empty tris");
        assert!(f.edge_count > 0, "lathe {lbl} non-empty edges");
        assert_eq!(f.tri_data.len(), (f.tri_count as usize) * 27);
        assert_eq!(f.edge_data.len(), (f.edge_count as usize) * 12);
    }
    assert!(
        fend.volume_cm3 < f0.volume_cm3,
        "Lathe turning should remove material: {:.2} -> {:.2} cm3",
        f0.volume_cm3,
        fend.volume_cm3
    );
    assert!(fend.features.is_some());
}

#[test]
fn gcode_replay_mode_and_wasm_json_session_dispatcher() {
    let mill_src = std::fs::read_to_string(examples_dir().join("sensor_bracket_mill3.cnc"))
        .expect("read sensor_bracket_mill3.cnc");

    // 1. G-Code Replay mode
    let mut gc_session = ExactSimSession::from_source(
        &mill_src,
        &ExactSessionOptions {
            controller: Some("mitsubishi_m80".into()),
            optimize_tool_changes: Some(true),
            mode: Some("gcode".into()),
            ..Default::default()
        },
    )
    .expect("create G-code replay ExactSimSession");
    assert_eq!(gc_session.setup_count(), 2);
    let end_s1 = gc_session.segment_count(0);
    let f0 = parse_exact_frame_binary(&gc_session.eval_frame(0, 0, 0.0, false)).unwrap();
    let fend = parse_exact_frame_binary(&gc_session.eval_frame(0, end_s1, 0.0, false)).unwrap();
    assert!(f0.tri_count > 0 && fend.tri_count > 0);
    assert!(fend.volume_cm3 < f0.volume_cm3);

    // 2. WASM JSON dispatcher (`create_exact_session_from_json`)
    let req_bytes = serde_json::to_vec(&serde_json::json!({
        "source": mill_src,
        "controller": "mitsubishi_m80",
        "optimize_tool_changes": true,
        "mode": "plan"
    }))
    .unwrap();
    let mut wasm_sess = clearnc::wasm::create_exact_session_from_json(&req_bytes)
        .expect("wasm create_exact_session_from_json");
    assert_eq!(wasm_sess.setup_count(), 2);
    let fb = parse_exact_frame_binary(&wasm_sess.eval_frame(1, wasm_sess.segment_count(1), 0.0, false))
        .unwrap();
    assert_eq!(fb.magic, EXACT_FRAME_MAGIC);
    assert!(fb.tri_count > 0);
}

#[test]
fn all_19_builtin_examples_create_exact_session_and_evaluate_cleanly() {
    let _bench_guard = BENCH_SERIAL_LOCK
        .lock()
        .unwrap_or_else(|e| e.into_inner());
    let mut paths: Vec<PathBuf> = std::fs::read_dir(examples_dir())
        .expect("read examples dir")
        .filter_map(|e| e.ok().map(|x| x.path()))
        .filter(|p| p.extension().and_then(|s| s.to_str()) == Some("cnc"))
        .collect();
    paths.sort();
    assert!(
        paths.len() >= 19,
        "Expected at least 19 built-in examples, found {}",
        paths.len()
    );

    for path in &paths {
        let name = path.file_name().unwrap().to_string_lossy();
        let src = std::fs::read_to_string(path).expect("read example");
        let t0 = Instant::now();
        let mut sess = ExactSimSession::from_source(&src, &ExactSessionOptions::default())
            .unwrap_or_else(|e| panic!("Failed to create ExactSimSession for {name}: {e}"));
        let init_ms = t0.elapsed().as_secs_f64() * 1000.0;
        let n_setups = sess.setup_count();
        assert!(n_setups >= 1, "{name}: must have >= 1 setup");

        for si in 0..n_setups {
            let n_segs = sess.segment_count(si);
            for (lbl, seg, frac) in [
                ("start", 0usize, 0.0f32),
                ("mid", n_segs / 2, 0.5f32),
                ("final", n_segs, 0.0f32),
            ] {
                let raw = sess.eval_frame(si, seg, frac, false);
                let frame = parse_exact_frame_binary(&raw)
                    .unwrap_or_else(|e| panic!("{name} setup {si} {lbl} decode failed: {e}"));
                assert_eq!(frame.magic, EXACT_FRAME_MAGIC);
                assert_eq!(frame.version, EXACT_FRAME_VERSION);
                assert!(
                    frame.tri_count > 0,
                    "{name} setup {si} {lbl} produced empty mesh"
                );
                assert!(
                    frame.volume_cm3 > 0.0,
                    "{name} setup {si} {lbl} produced zero volume"
                );
                assert_eq!(frame.tri_data.len(), (frame.tri_count as usize) * 27);
                assert_eq!(frame.edge_data.len(), (frame.edge_count as usize) * 12);
                if sess.flavor() == "lathe" {
                    assert_ne!(frame.flags & FLAG_LATHE, 0, "{name} missing FLAG_LATHE");
                }
            }
        }
        println!(
            "[EXAMPLE OK] {:40} flavor={:10} setups={} init={:.1}ms",
            name,
            sess.flavor(),
            n_setups,
            init_ms
        );
    }
}
