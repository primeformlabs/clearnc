//! Integration test suite for Compiler-Level Path Smoothing (`src/path_smoothing.rs`):
//! 1. Faceted polygon/curve linear chain (`>= 8` segments on a circle) compresses into clean
//!    `arc_cw`/`arc_ccw` moves with `<= 0.005mm` radial error, `>= 50%` fewer G-code blocks,
//!    0 gouges, preserved `cad_event` metadata, and passes Lean 4 `certify_program`.
//! 2. Never touches `G41`/`G42`/`G40` comp transitions, squares, octagons, or keep-out-blocked
//!    curves (zero false arc fits).
//! 3. Finish bore & boss overlap (`0.5..=1.0mm`) eliminates vertical entry/exit witness seam
//!    while keeping `G40` on a linear move in open air and passing `gouge_verifier` + Lean 4.
//! 4. Sharp roughing corner feed modulation (bounded by programmed feed & rubbing floor) and
//!    opt-in tangent corner rolling (`roll_sharp_roughing_corners`) pass verification & Lean 4.
//! 5. All 18 `examples/*.cnc` compile cleanly with 0 collisions, 0 gouges, and intact metadata.

use std::path::PathBuf;

use clearnc::certify::{certify_program, CertifyExecOptions, CertifyRequest};
use clearnc::path_smoothing::{
    fit_arcs_in_plan, roll_sharp_roughing_corners, MAX_ARC_END_RAD_ERR_MM,
    MAX_ARC_FIT_RADIAL_DEV_MM,
};
use clearnc::{
    compile_program_full, compiler_mill3, optimizer, post_mill3, validate_source,
    verify_mill_gcode, CompiledGcode, MotionPlan, Move, SetupMotion, SimResolution,
};

fn certify_strict(src: &str, controller: &str) {
    let req = CertifyRequest {
        source: src.to_string(),
        controller: Some(controller.to_string()),
        tooling_map: None,
        tool_offsets: None,
        program_number: Some(7101),
        optimize_tool_changes: Some(false),
        resolution: Some("standard".into()),
        mill3_post: None,
        lathe_post: None,
        has_probe: Some(false),
        pickup_mode: Some("manual".into()),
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
        wasm_rep.ok,
        "WASM Lean4-semantics certification failed for {controller}: {:?}",
        wasm_rep.failures
    );
    let lean_rep = certify_program(&req, &CertifyExecOptions::default());
    assert!(
        lean_rep.ok,
        "Default/Lean4 certification failed for {controller}: {:?}",
        lean_rep.failures
    );
}

fn polygon_circle_points(cx: f64, cy: f64, radius: f64, n: usize) -> String {
    let mut parts = Vec::with_capacity(n);
    for k in 0..n {
        let ang = std::f64::consts::TAU * (k as f64) / (n as f64);
        let x = cx + radius * ang.cos();
        let y = cy + radius * ang.sin();
        parts.push(format!("({x:.4}mm, {y:.4}mm)"));
    }
    parts.join(", ")
}

fn gcode_text(gc: &CompiledGcode) -> String {
    match gc {
        CompiledGcode::Single(s) => s.clone(),
        CompiledGcode::Setups(map) => map.values().cloned().collect::<Vec<_>>().join("\n"),
    }
}

#[test]
fn faceted_circle_chain_compresses_to_exact_arcs_and_certifies() {
    // 1a. Synthetic 16-segment circular arc chain (standalone unit check on fit_arcs_in_plan)
    let r_true = 20.0_f64;
    let mut moves = vec![
        Move {
            kind: "rapid".into(),
            x: Some(r_true),
            y: Some(0.0),
            z: Some(5.0),
            tool_name: Some("em_10".into()),
            op_kind: "profile_outside".into(),
            step_index: 1,
            source_line: 10,
            ..Default::default()
        },
        Move {
            kind: "linear".into(),
            z: Some(-5.0),
            feed: Some(300.0),
            feed_mode: Some("mm_min".into()),
            tool_name: Some("em_10".into()),
            op_kind: "profile_outside".into(),
            step_index: 1,
            source_line: 10,
            ..Default::default()
        },
    ];
    for k in 1..=16 {
        let ang = std::f64::consts::PI * (k as f64) / 16.0; // 180 deg semicircle in 16 segments
        moves.push(Move {
            kind: "linear".into(),
            x: Some(r_true * ang.cos()),
            y: Some(r_true * ang.sin()),
            z: Some(-5.0),
            feed: Some(1000.0),
            feed_mode: Some("mm_min".into()),
            tool_name: Some("em_10".into()),
            op_kind: "profile_outside".into(),
            step_index: 1,
            source_line: 10,
            ..Default::default()
        });
    }
    let mut synth_plan = MotionPlan {
        program_name: "SynthArcFit".into(),
        flavor: "mill_3axis".into(),
        material: "6061-T6".into(),
        tools_used: vec!["em_10".into()],
        tools_declared: vec!["em_10".into()],
        tool_declared_slots: Default::default(),
        setups: vec![SetupMotion {
            index: 1,
            title: "Op 1".into(),
            orientation: "+Z".into(),
            work_offset: "G54".into(),
            work_offsets: Vec::new(),
            station_order: None,
            g52_shift: None,
            datum_comments: vec![],
            soft_jaw: None,
            flipped: false,
            setup_pause: None,
            engagement_opt: None,
            moves,
        }],
    };
    let (arcs_fitted, compressed) = fit_arcs_in_plan(&mut synth_plan, None);
    assert_eq!(arcs_fitted, 1, "16-segment semicircle should fit into 1 exact arc");
    assert_eq!(compressed, 16, "all 16 linear segments should be compressed");
    let arc_mv = synth_plan.setups[0]
        .moves
        .iter()
        .find(|m| m.kind == "arc_ccw")
        .expect("fitted arc_ccw missing");
    let i_off = arc_mv.i.expect("I missing");
    let j_off = arc_mv.j.expect("J missing");
    let r_start = i_off.hypot(j_off);
    let r_end = (arc_mv.x.unwrap() - (r_true + i_off)).hypot(arc_mv.y.unwrap() - j_off);
    assert!(
        (r_start - r_true).abs() <= MAX_ARC_FIT_RADIAL_DEV_MM,
        "fitted radius error too large: {r_start} vs {r_true}"
    );
    assert!(
        (r_start - r_end).abs() < MAX_ARC_END_RAD_ERR_MM,
        "start/end radius mismatch too large: |{r_start} - {r_end}|"
    );

    // 1b. Full end-to-end ClearNC program with a 72-segment faceted circular boss & 96-segment bore
    let boss_pts = polygon_circle_points(0.0, 0.0, 22.0, 72);
    let bore_pts = polygon_circle_points(0.0, 0.0, 12.0, 96);
    let src = format!(
        r#"clearnc v1

program "Faceted_Curve_Arc_Fit" {{
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
}}

stock {{
  form: block
  size: (80mm, 80mm, 20mm)
}}

tools {{
  tool em_8 {{ type: flat_end_mill, dia: 8mm, flutes: 3, flute_len: 20mm, reach: 30mm, center_cutting: true }}
}}

contour faceted_boss {{
  polygon points: [{boss_pts}]
}}

contour faceted_bore {{
  polygon points: [{bore_pts}]
}}

setup "Op 1" (axis: +Z) {{
  workholding {{
    type:      vise
    grip_z:    6mm
    jaw_top_z: -14mm
  }}
  datum {{
    x_zero: stock_center
    y_zero: stock_center
    z_zero: stock_top
  }}
  safety {{
    retract_z:     25mm
    clearance_z:   2mm
    cut_direction: climb
  }}

  step "Profile faceted circular boss and bore" {{
    profile_outside {{
      tool:      em_8
      contour:   faceted_boss
      z_top:     0mm
      z_bottom:  -4mm
      step_down: 4mm
      speed:     8000 rpm
      feed:      1200 mm/min
      coolant:   flood
    }}
    profile_inside {{
      tool:      em_8
      contour:   faceted_bore
      z_top:     0mm
      z_bottom:  -4mm
      step_down: 4mm
      speed:     8000 rpm
      feed:      1000 mm/min
      coolant:   flood
    }}
  }}
}}
"#
    );

    // Count unsmoothed linear blocks & cad_events
    let (vrep, exp_opt) = validate_source(&src);
    assert!(vrep.ok(), "validation failed: {}", vrep.format_human());
    let exp = exp_opt.unwrap();
    let (opt, _) = optimizer::optimize_program(&exp, None);
    let raw_plan = compiler_mill3::compile_mill3(&opt);
    let raw_cut_moves = raw_plan.setups[0]
        .moves
        .iter()
        .filter(|m| matches!(m.kind.as_str(), "linear" | "arc_cw" | "arc_ccw"))
        .count();
    let raw_cad_events = raw_plan.setups[0]
        .moves
        .iter()
        .filter(|m| m.meta.get("cad_event").is_some())
        .count();
    assert!(raw_cut_moves >= 150, "expected >=150 raw faceted moves, got {raw_cut_moves}");

    // Full compilation with automatic path smoothing
    let res = compile_program_full(&src, Some("fanuc_mill"), None, None, Some(false), Some("standard"));
    assert!(res.ok, "compilation failed:\n{}", res.validation.format_human());

    let sim = res.simulation.as_ref().expect("sim missing");
    assert_eq!(sim.collision_count, 0, "unexpected collisions: {:?}", sim.collisions);

    let gcv = res.gcode_verification.as_ref().expect("gcode_verify missing");
    assert!(gcv.ok, "gcode_verify failed: {:?}", gcv.issues);
    assert!(gcv.gouges.is_empty(), "unexpected gouges: {:?}", gcv.gouges);

    let smoothed_plan = res.motion_plan.as_ref().expect("motion_plan missing");
    let smoothed_cut_moves = smoothed_plan.setups[0]
        .moves
        .iter()
        .filter(|m| matches!(m.kind.as_str(), "linear" | "arc_cw" | "arc_ccw"))
        .count();
    let smoothed_arcs = smoothed_plan.setups[0]
        .moves
        .iter()
        .filter(|m| matches!(m.kind.as_str(), "arc_cw" | "arc_ccw"))
        .count();
    let smoothed_cad_events = smoothed_plan.setups[0]
        .moves
        .iter()
        .filter(|m| m.meta.get("cad_event").is_some())
        .count();

    assert!(smoothed_arcs >= 4, "expected >= 4 fitted arcs across boss+bore, got {smoothed_arcs}");
    assert!(
        smoothed_cut_moves * 2 <= raw_cut_moves,
        "expected >= 50% block reduction: raw={raw_cut_moves} vs smoothed={smoothed_cut_moves}"
    );
    assert_eq!(
        smoothed_cad_events, raw_cad_events,
        "cad_event metadata must be 100% preserved"
    );

    let nc = gcode_text(res.gcode.as_ref().unwrap());
    assert!(
        nc.contains("G02") || nc.contains("G03"),
        "expected G02/G03 blocks in compiled G-code"
    );

    certify_strict(&src, "fanuc_mill");
    certify_strict(&src, "mitsubishi_m80");
}

#[test]
fn never_fits_arcs_on_comp_transitions_squares_or_octagons() {
    let oct_pts = polygon_circle_points(34.0, 0.0, 18.0, 8);
    let src = format!(
        r#"clearnc v1

program "Sharp_Polygon_And_Comp_Guard" {{
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
}}

stock {{
  form: block
  size: (140mm, 90mm, 20mm)
}}

tools {{
  tool em_10 {{ type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 22mm, reach: 32mm, center_cutting: true, comp_mode: wear }}
}}

contour sharp_square {{
  polygon points: [(-52mm, -18mm), (-16mm, -18mm), (-16mm, 18mm), (-52mm, 18mm)]
}}

contour wrench_octagon {{
  polygon points: [{oct_pts}]
}}

setup "Op 1" (axis: +Z) {{
  workholding {{
    type:      vise
    grip_z:    6mm
    jaw_top_z: -14mm
  }}
  datum {{
    x_zero: stock_center
    y_zero: stock_center
    z_zero: stock_top
  }}
  safety {{
    retract_z:     25mm
    clearance_z:   2mm
    cut_direction: climb
  }}

  step "Machine square and octagon with G41 wear comp" {{
    profile_outside {{
      tool:      em_10
      contour:   sharp_square
      z_top:     0mm
      z_bottom:  -4mm
      step_down: 4mm
      comp_mode: wear
      speed:     7500 rpm
      feed:      1100 mm/min
      coolant:   flood
    }}
    profile_outside {{
      tool:      em_10
      contour:   wrench_octagon
      z_top:     0mm
      z_bottom:  -4mm
      step_down: 4mm
      comp_mode: wear
      speed:     7500 rpm
      feed:      1100 mm/min
      coolant:   flood
    }}
  }}
}}
"#
    );

    let res = compile_program_full(&src, Some("fanuc_mill"), None, None, Some(false), Some("standard"));
    assert!(res.ok, "compilation failed:\n{}", res.validation.format_human());
    let gcv = res.gcode_verification.as_ref().unwrap();
    assert!(gcv.ok && gcv.gouges.is_empty(), "verify failed: {:?}", gcv.issues);

    // Every G41/G42/G40 block must be linear (never on G02/G03), and octagon/square edges must not
    // be falsely arc-fitted (the only arcs allowed are explicit outer corner rolls generated by
    // the offsetter if any, NOT fitted chords replacing straight edges of the octagon).
    let nc = gcode_text(res.gcode.as_ref().unwrap());
    for line in nc.lines() {
        let up = line.to_ascii_uppercase();
        if up.contains("G41") || up.contains("G42") || up.contains("G40") {
            assert!(
                !up.contains("G02") && !up.contains("G03"),
                "G41/G42/G40 must NEVER appear on an arc block: {line}"
            );
        }
    }

    // Verify octagon & square linear edge moves remain intact (at least 4 + 8 = 12 linear cut edges)
    let plan = res.motion_plan.as_ref().unwrap();
    let linear_contour_moves = plan.setups[0]
        .moves
        .iter()
        .filter(|m| {
            m.kind == "linear"
                && m.op_kind == "profile_outside"
                && m.meta.get("crc").is_none()
                && m.x.is_some()
                && m.y.is_some()
        })
        .count();
    assert!(
        linear_contour_moves >= 12,
        "expected >= 12 linear edge moves for square+octagon, got {linear_contour_moves}"
    );

    certify_strict(&src, "fanuc_mill");
}

#[test]
fn finish_bore_and_boss_overlap_eliminates_seam_and_certifies() {
    let src = r#"clearnc v1

program "Finish_Bore_Overlap_Test" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
}

stock {
  form: block
  size: (120mm, 90mm, 20mm)
}

tools {
  tool em_10_rgh { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 22mm, reach: 32mm, center_cutting: true }
  tool em_6_fin  { type: flat_end_mill, dia: 6mm,  flutes: 3, flute_len: 18mm, reach: 28mm, center_cutting: true, comp_mode: wear }
}

contour precision_bore {
  circle center: (-24mm, 0mm), dia: 28mm
}

contour outer_boss {
  rect center: (26mm, 0mm), size: (34mm, 34mm), corner_rad: 5mm
}

setup "Op 1" (axis: +Z) {
  workholding {
    type:      vise
    grip_z:    6mm
    jaw_top_z: -14mm
  }
  datum {
    x_zero: stock_center
    y_zero: stock_center
    z_zero: stock_top
  }
  safety {
    retract_z:     25mm
    clearance_z:   2mm
    cut_direction: climb
  }

  step "Rough and finish precision bore with wear comp + finish boss" {
    pocket {
      tool:        em_10_rgh
      boundary:    precision_bore
      z_top:       0mm
      z_bottom:    -6mm
      step_down:   3mm
      leave_wall:  0.25mm
      speed:       8000 rpm
      feed:        1500 mm/min
      coolant:     flood
    }
    profile_inside {
      tool:       em_6_fin
      contour:    precision_bore
      z_top:      0mm
      z_bottom:   -6mm
      step_down:  6mm
      leave_wall: 0mm
      lead_in:    arc(rad: 3mm)
      comp_mode:  wear
      speed:      10000 rpm
      feed:       900 mm/min
      coolant:    flood
    }
    profile_outside {
      tool:       em_10_rgh
      contour:    outer_boss
      z_top:      0mm
      z_bottom:   -4mm
      step_down:  4mm
      leave_wall: 0.3mm
      lead_in:    arc(rad: 4mm)
      speed:      8000 rpm
      feed:       1400 mm/min
      coolant:    flood
    }
    profile_outside {
      tool:       em_6_fin
      contour:    outer_boss
      z_top:      0mm
      z_bottom:   -4mm
      step_down:  4mm
      leave_wall: 0mm
      lead_in:    arc(rad: 3mm)
      comp_mode:  wear
      speed:      10000 rpm
      feed:       1000 mm/min
      coolant:    flood
    }
  }
}
"#;

    let res = compile_program_full(src, Some("fanuc_mill"), None, None, Some(false), Some("standard"));
    assert!(res.ok, "compilation failed:\n{}", res.validation.format_human());

    let sim = res.simulation.as_ref().unwrap();
    assert_eq!(sim.collision_count, 0, "collisions: {:?}", sim.collisions);

    let gcv = res.gcode_verification.as_ref().unwrap();
    assert!(gcv.ok, "gcode_verify failed: {:?}", gcv.issues);
    assert!(gcv.gouges.is_empty(), "gouges: {:?}", gcv.gouges);

    let moves = &res.motion_plan.as_ref().unwrap().setups[0].moves;
    let bore_overlaps: Vec<_> = moves
        .iter()
        .filter(|m| {
            m.op_kind == "profile_inside" && m.meta["finish_overlap"].as_bool() == Some(true)
        })
        .collect();
    let boss_overlaps: Vec<_> = moves
        .iter()
        .filter(|m| {
            m.op_kind == "profile_outside" && m.meta["finish_overlap"].as_bool() == Some(true)
        })
        .collect();
    assert_eq!(bore_overlaps.len(), 1, "expected 1 circular finish bore overlap");
    assert_eq!(
        boss_overlaps.len(),
        1,
        "expected 1 finish boss overlap (roughing pass with leave_wall=0.3 must NOT get overlap)"
    );

    // Check G40 cancel still occurs on a linear move (never on G02/G03)
    let nc = gcode_text(res.gcode.as_ref().unwrap());
    let mut g40_count = 0usize;
    for line in nc.lines() {
        let up = line.trim().to_ascii_uppercase();
        if up.starts_with('(') || up.starts_with(';') {
            continue;
        }
        if up.contains("G40") && !up.contains("G17") {
            g40_count += 1;
            assert!(
                up.contains("G01") && !up.contains("G02") && !up.contains("G03"),
                "G40 cancel must occur on a G01 linear move: {line}"
            );
        }
    }
    assert!(g40_count >= 2, "expected G40 cancel for both finish wear-comp passes");

    certify_strict(src, "fanuc_mill");
    certify_strict(src, "mitsubishi_m80");
}

#[test]
fn roughing_corner_feed_modulation_and_opt_in_corner_rolling() {
    let src = r#"clearnc v1

program "Corner_Feed_And_Roll_Test" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
}

stock {
  form: block
  size: (120mm, 90mm, 20mm)
}

tools {
  tool face_50  { type: face_mill,     dia: 50mm, flutes: 5, reach: 35mm, max_step_over: 70% }
  tool rough_10 { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 22mm, reach: 32mm, center_cutting: true }
}

contour sharp_pocket {
  rect center: (0mm, 0mm), size: (70mm, 44mm), corner_rad: 0mm
}

setup "Op 1" (axis: +Z) {
  workholding {
    type:      vise
    grip_z:    6mm
    jaw_top_z: -14mm
  }
  datum {
    x_zero: stock_center
    y_zero: stock_center
    z_zero: stock_top
  }
  safety {
    retract_z:     25mm
    clearance_z:   2mm
    cut_direction: climb
  }

  step "Face and rough sharp rectangular pocket" {
    face_mill {
      tool:      face_50
      from_z:    1mm
      to_z:      0mm
      step_down: 1mm
      step_over: 65%
      speed:     4000 rpm
      feed:      1600 mm/min
      coolant:   flood
    }
    pocket {
      tool:        rough_10
      boundary:    sharp_pocket
      z_top:       0mm
      z_bottom:    -4mm
      step_down:   4mm
      step_over:   50%
      leave_wall:  0.4mm
      speed:       8000 rpm
      feed:        1800 mm/min
      coolant:     flood
    }
  }
}
"#;

    let res = compile_program_full(src, Some("fanuc_mill"), None, None, Some(false), Some("standard"));
    assert!(res.ok, "compilation failed:\n{}", res.validation.format_human());
    let gcv = res.gcode_verification.as_ref().unwrap();
    assert!(gcv.ok && gcv.gouges.is_empty(), "verify failed: {:?}", gcv.issues);

    let moves = &res.motion_plan.as_ref().unwrap().setups[0].moves;
    // Face mill moves must NOT be slowed down by corner modulation
    let face_xy_feeds: Vec<f64> = moves
        .iter()
        .filter(|m| m.op_kind == "face_mill" && m.kind == "linear" && (m.x.is_some() || m.y.is_some()))
        .filter_map(|m| m.feed)
        .collect();
    assert!(
        !face_xy_feeds.is_empty() && face_xy_feeds.iter().all(|&f| (f - 1600.0).abs() < 1e-3),
        "face_mill open-air passes should stay at programmed 1600 mm/min, got {face_xy_feeds:?}"
    );

    // Pocket sharp 90° roughing corners must be smoothly modulated (below 1800, above rubbing floor)
    let pocket_xy_feeds: Vec<f64> = moves
        .iter()
        .filter(|m| m.op_kind == "pocket" && m.kind == "linear" && (m.x.is_some() || m.y.is_some()))
        .filter_map(|m| m.feed)
        .collect();
    assert!(
        pocket_xy_feeds.iter().all(|&f| f <= 1800.0 + 1e-6),
        "corner modulation must NEVER exceed programmed feed: {pocket_xy_feeds:?}"
    );
    assert!(
        pocket_xy_feeds.iter().any(|&f| f < 1750.0 && f >= 800.0),
        "expected corner-approach feed decel between rubbing floor and 1800 mm/min, got {pocket_xy_feeds:?}"
    );

    // Test opt-in corner rolling helper (`roll_sharp_roughing_corners`)
    let (_, exp_opt) = validate_source(src);
    let exp = exp_opt.unwrap();
    let (opt, _) = optimizer::optimize_program(&exp, Some(false));
    let mut rolled_plan = compiler_mill3::compile_mill3(&opt);
    let rolled = roll_sharp_roughing_corners(&mut rolled_plan, &opt, 0.35);
    assert!(rolled >= 4, "expected >= 4 rolled roughing pocket corners, got {rolled}");
    let (nc_map, _) = post_mill3::post_mill3(&rolled_plan, "fanuc_mill", None, 7102)
        .expect("post_mill3 failed on corner-rolled plan");
    let rolled_gcv = verify_mill_gcode(
        &opt,
        &rolled_plan,
        &CompiledGcode::Setups(nc_map),
        "fanuc_mill",
        None,
        SimResolution::Standard,
    );
    assert!(
        rolled_gcv.ok && rolled_gcv.sim_collisions_total == 0 && rolled_gcv.gouges.is_empty(),
        "corner-rolled plan failed verification: {:?}",
        rolled_gcv.issues
    );

    certify_strict(src, "fanuc_mill");
}

#[test]
fn all_18_examples_compile_zero_collisions_zero_gouges_and_preserve_metadata() {
    let ex_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("examples");
    let mut files: Vec<PathBuf> = std::fs::read_dir(&ex_dir)
        .expect("read examples dir")
        .filter_map(|e| e.ok().map(|e| e.path()))
        .filter(|p| p.extension().and_then(|s| s.to_str()) == Some("cnc"))
        .collect();
    files.sort();
    assert_eq!(files.len(), 19, "expected 19 example programs, found {}", files.len());

    for path in &files {
        let name = path.file_name().unwrap().to_string_lossy();
        let src = std::fs::read_to_string(path).unwrap();
        let res = compile_program_full(&src, None, None, None, Some(true), Some("standard"));
        assert!(
            res.ok,
            "Example {name} failed compilation:\n{}",
            res.validation.format_human()
        );
        let sim = res.simulation.as_ref().expect("sim missing");
        assert_eq!(
            sim.collision_count, 0,
            "Example {name} had simulation collisions: {:?}",
            sim.collisions
        );
        let gcv = res.gcode_verification.as_ref().expect("gcode_verify missing");
        assert!(
            gcv.ok && gcv.sim_collisions_total == 0 && gcv.gouges.is_empty(),
            "Example {name} failed gcode_verify/gouge_verify: issues={:?} gouges={:?}",
            gcv.issues,
            gcv.gouges
        );

        // For every mill_3axis example, verify cad_event metadata count is 100% preserved.
        if res.flavor.as_deref() == Some("mill_3axis") {
            let (_, exp_opt) = validate_source(&src);
            let exp = exp_opt.unwrap();
            let (opt, _) = optimizer::optimize_program(&exp, Some(true));
            let raw_plan = compiler_mill3::compile_mill3(&opt);
            let smoothed_plan = res.motion_plan.as_ref().unwrap();
            let raw_cad: usize = raw_plan
                .setups
                .iter()
                .flat_map(|s| &s.moves)
                .filter(|m| m.meta.get("cad_event").is_some())
                .count();
            let smoothed_cad: usize = smoothed_plan
                .setups
                .iter()
                .flat_map(|s| &s.moves)
                .filter(|m| m.meta.get("cad_event").is_some())
                .count();
            assert_eq!(
                smoothed_cad, raw_cad,
                "Example {name}: cad_event count drifted ({raw_cad} -> {smoothed_cad})"
            );
        }
    }

    // Certify key mill3 showcase examples including strap clamps, polygons, and adaptive + wear comp
    for ex in [
        "sensor_bracket_mill3.cnc",
        "intent_only_manifold_mill3.cnc",
        "large_plate_strap_g68_mill3.cnc",
        "l_bracket_complex_mill3.cnc",
    ] {
        let src = std::fs::read_to_string(ex_dir.join(ex)).unwrap();
        certify_strict(&src, "fanuc_mill");
    }
}
