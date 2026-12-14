//! Regression test suite for ClearNC v0.25.1 Exact 3D Engine fixes (R1, R2, R3, R4):
//! - R1: Prevent 2D pinch vertices in `ExactZStack` from causing `(2,2)` vertical non-manifold
//!       edges and stop `safe_subtract_solid3d` from silently erasing Setup 2/3/4 cuts.
//! - R2: Preserve distinct Z-levels during live cross-axis slicing (`!verify_manifold`) so
//!       multi-pass `face_mill` and multi-slot Z depths carve progressively move-by-move.
//! - R3: Collapse `ExactZStack::local_ramps` against actual remaining solid slab regions so
//!       Op 1 helical/ramped slots never explode to 58k tris / 1,200 ms/frame.
//! - R4: Match `SetupFrame3D` raw_top_z to `resolve_setup_volumetric_raw_top_z` on 90° side
//!       setups with `z_zero: finished_top_face` and no `face_mill` after prior `profile_outside`.

use std::collections::HashMap;
use std::f64::consts::TAU;
use std::time::Instant;

use clearnc::exact_geom2d::{mm_to_um, rect_region};
use clearnc::exact_session::{
    parse_exact_frame_binary, DecodedExactFrame, ExactSessionOptions, ExactSimSession,
    FLAG_WATERTIGHT,
};
use clearnc::exact_zstack::ExactZStack;

/// Full 4-setup corner-datum L-bracket (`x_zero: part_left, y_zero: part_rear,
/// z_zero: finished_top_face`):
/// - Op 1 (+Z): face_mill + profile_outside (R10 corners, 5mm wall trim) + 2 drills + 4 helical-entry slots
/// - Op 2 (+Y, stand_back_up): 2-pass top face_mill (2mm -> 1mm -> 0mm) + 2 multi-depth thru-slots + check_tool
/// - Op 3 (-X, stand_left_up, NO face_mill): side pocket + drills (verifies R4 Z-datum parity!)
/// - Op 4 (+X, stand_right_up, NO face_mill): side slot + drills (verifies R4 Z-datum parity!)
const CORNER_DATUM_L_BRACKET_4OP: &str = r#"
clearnc v1

program "Corner_Datum_L_Bracket_4Op_v251" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
}

stock {
  form: block
  size: (130mm, 100mm, 40mm)
}

tools {
  tool fm50  { type: face_mill,     dia: 50mm, flutes: 5, reach: 40mm }
  tool em10  { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 38mm, reach: 50mm, center_cutting: true }
  tool em6   { type: flat_end_mill, dia: 6mm,  flutes: 3, flute_len: 26mm, reach: 40mm, center_cutting: true }
  tool dr6   { type: twist_drill,   dia: 6.0mm, angle: 118deg, max_depth: 35mm }
}

contour outer_part {
  rect center: (0mm, 0mm), size: (120mm, 100mm), corner_rad: 10mm
}

contour op1_slot_1 {
  rect center: (-32mm, 22mm), size: (24mm, 12mm), corner_rad: 5.5mm
}

contour op1_slot_2 {
  rect center: (32mm, 22mm), size: (24mm, 12mm), corner_rad: 5.5mm
}

contour op1_slot_3 {
  rect center: (-32mm, -22mm), size: (24mm, 12mm), corner_rad: 5.5mm
}

contour op1_slot_4 {
  rect center: (32mm, -22mm), size: (24mm, 12mm), corner_rad: 5.5mm
}

contour op2_slot_1 {
  rect center: (-26mm, 0mm), size: (24mm, 12mm), corner_rad: 5mm
}

contour op2_slot_2 {
  rect center: (26mm, 0mm), size: (24mm, 12mm), corner_rad: 5mm
}

contour op3_pocket {
  rect center: (0mm, 0mm), size: (16mm, 34mm), corner_rad: 4mm
}

contour op4_slot {
  rect center: (0mm, 0mm), size: (16mm, 34mm), corner_rad: 4mm
}

setup "Op 1 - Top (+Z)" (axis: +Z) {
  workholding {
    type:      vise
    grip_z:    5mm
    jaw_top_z: -34mm
  }
  datum {
    work_offset: "G54"
    x_zero: part_left
    y_zero: part_rear
    z_zero: finished_top_face
  }
  safety {
    retract_z:     35mm
    clearance_z:   2mm
    cut_direction: climb
  }

  step "Face top datum" {
    face_mill {
      tool:      fm50
      from_z:    2mm
      to_z:      0mm
      step_down: 2mm
      step_over: 65%
      speed:     4000 rpm
      feed:      1600 mm/min
      coolant:   flood
    }
  }

  step "Outer R10 profile" {
    profile_outside {
      tool:      em10
      contour:   outer_part
      z_top:     0mm
      z_bottom:  -38mm
      step_down: 19mm
      speed:     8000 rpm
      feed:      1400 mm/min
      coolant:   flood
    }
  }

  step "Op 1 drills" {
    drill {
      tool:    dr6
      at:      [(0mm, 22mm), (0mm, -22mm)]
      z_top:   0mm
      depth:   20mm
      peck:    6mm
      speed:   5000 rpm
      feed:    450 mm/min
      coolant: flood
    }
  }

  step "Op 1 four helical slots" {
    pocket {
      tool:      em6
      boundary:  op1_slot_1
      z_top:     0mm
      z_bottom:  -12mm
      step_down: 4mm
      step_over: 50%
      entry:     helix(dia: 4mm, pitch: 1.5mm)
      speed:     9000 rpm
      feed:      1200 mm/min
      coolant:   flood
    }
    pocket {
      tool:      em6
      boundary:  op1_slot_2
      z_top:     0mm
      z_bottom:  -12mm
      step_down: 4mm
      step_over: 50%
      entry:     helix(dia: 4mm, pitch: 1.5mm)
      speed:     9000 rpm
      feed:      1200 mm/min
      coolant:   flood
    }
    pocket {
      tool:      em6
      boundary:  op1_slot_3
      z_top:     0mm
      z_bottom:  -12mm
      step_down: 4mm
      step_over: 50%
      entry:     helix(dia: 4mm, pitch: 1.5mm)
      speed:     9000 rpm
      feed:      1200 mm/min
      coolant:   flood
    }
    pocket {
      tool:      em6
      boundary:  op1_slot_4
      z_top:     0mm
      z_bottom:  -12mm
      step_down: 4mm
      step_over: 50%
      entry:     helix(dia: 4mm, pitch: 1.5mm)
      speed:     9000 rpm
      feed:      1200 mm/min
      coolant:   flood
    }
  }
}

setup "Op 2 - Back Face Up (+Y)" (axis: +Y) {
  workholding {
    type:       vise
    from_setup: 1
    flip:       stand_back_up
    jaw_top_z:  -65mm
  }
  datum {
    work_offset: "G55"
    x_zero: part_left
    y_zero: part_rear
    z_zero: finished_top_face
  }
  safety {
    retract_z:     35mm
    clearance_z:   2mm
    cut_direction: climb
  }

  step "Two-pass top face_mill" {
    face_mill {
      tool:      fm50
      from_z:    2mm
      to_z:      0mm
      step_down: 1mm
      step_over: 65%
      speed:     4000 rpm
      feed:      1600 mm/min
      coolant:   flood
    }
  }

  step "Two multi-depth slots" {
    pocket {
      tool:      em6
      boundary:  op2_slot_1
      z_top:     0mm
      z_bottom:  -12mm
      step_down: 4mm
      step_over: 55%
      speed:     9000 rpm
      feed:      1200 mm/min
      coolant:   flood
    }
    pocket {
      tool:      em6
      boundary:  op2_slot_2
      z_top:     0mm
      z_bottom:  -12mm
      step_down: 4mm
      step_over: 55%
      speed:     9000 rpm
      feed:      1200 mm/min
      coolant:   flood
    }
  }
}

setup "Op 3 - Left Side Up (-X)" (axis: -X) {
  workholding {
    type:       vise
    from_setup: 1
    flip:       stand_left_up
    jaw_top_z:  -85mm
  }
  datum {
    work_offset: "G56"
    x_zero: part_left
    y_zero: part_rear
    z_zero: finished_top_face
  }
  safety {
    retract_z:     35mm
    clearance_z:   2mm
    cut_direction: climb
  }

  step "Left side pocket and drills" {
    pocket {
      tool:      em6
      boundary:  op3_pocket
      z_top:     0mm
      z_bottom:  -8mm
      step_down: 4mm
      step_over: 55%
      speed:     8500 rpm
      feed:      1100 mm/min
      coolant:   flood
    }
    drill {
      tool:    dr6
      at:      [(0mm, -26mm), (0mm, 26mm)]
      z_top:   0mm
      depth:   14mm
      peck:    5mm
      speed:   5000 rpm
      feed:    450 mm/min
      coolant: flood
    }
  }
}

setup "Op 4 - Right Side Up (+X)" (axis: +X) {
  workholding {
    type:       vise
    from_setup: 1
    flip:       stand_right_up
    jaw_top_z:  -85mm
  }
  datum {
    work_offset: "G57"
    x_zero: part_left
    y_zero: part_rear
    z_zero: finished_top_face
  }
  safety {
    retract_z:     35mm
    clearance_z:   2mm
    cut_direction: climb
  }

  step "Right side slot and drills" {
    pocket {
      tool:      em6
      boundary:  op4_slot
      z_top:     0mm
      z_bottom:  -8mm
      step_down: 4mm
      step_over: 55%
      speed:     8500 rpm
      feed:      1100 mm/min
      coolant:   flood
    }
    drill {
      tool:    dr6
      at:      [(0mm, -26mm), (0mm, 26mm)]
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

#[derive(Debug, Default)]
struct FrameTopology {
    degen_tris: usize,
    boundary_edges: usize,
    inconsistent_edges: usize,
    non_manifold_edges: usize,
    min_xyz: [f64; 3],
    max_xyz: [f64; 3],
}

fn analyze_frame_topology(frame: &DecodedExactFrame) -> FrameTopology {
    let mut vert_map: HashMap<[i64; 3], u32> = HashMap::new();
    let mut edge_counts: HashMap<(u32, u32), (u32, u32)> = HashMap::new();
    let mut next_id = 0u32;
    let mut degen_tris = 0usize;
    let mut min_xyz = [f64::INFINITY; 3];
    let mut max_xyz = [f64::NEG_INFINITY; 3];

    let tc = frame.tri_count as usize;
    for ti in 0..tc {
        let mut vid = [0u32; 3];
        for k in 0..3 {
            let off = ti * 27 + k * 9;
            let x = frame.tri_data[off] as f64;
            let y = frame.tri_data[off + 1] as f64;
            let z = frame.tri_data[off + 2] as f64;
            min_xyz[0] = min_xyz[0].min(x);
            min_xyz[1] = min_xyz[1].min(y);
            min_xyz[2] = min_xyz[2].min(z);
            max_xyz[0] = max_xyz[0].max(x);
            max_xyz[1] = max_xyz[1].max(y);
            max_xyz[2] = max_xyz[2].max(z);
            let q = [
                (x * 1000.0).round() as i64,
                (y * 1000.0).round() as i64,
                (z * 1000.0).round() as i64,
            ];
            vid[k] = *vert_map.entry(q).or_insert_with(|| {
                let id = next_id;
                next_id += 1;
                id
            });
        }
        if vid[0] == vid[1] || vid[1] == vid[2] || vid[2] == vid[0] {
            degen_tris += 1;
            continue;
        }
        for (u, v) in [(vid[0], vid[1]), (vid[1], vid[2]), (vid[2], vid[0])] {
            if u < v {
                edge_counts.entry((u, v)).or_insert((0, 0)).0 += 1;
            } else {
                edge_counts.entry((v, u)).or_insert((0, 0)).1 += 1;
            }
        }
    }

    let mut boundary_edges = 0usize;
    let mut inconsistent_edges = 0usize;
    let mut non_manifold_edges = 0usize;
    for &(fwd, rev) in edge_counts.values() {
        if fwd == 1 && rev == 1 {
            continue;
        }
        if fwd + rev == 1 {
            boundary_edges += 1;
        } else if fwd + rev == 2 {
            inconsistent_edges += 1;
        } else {
            non_manifold_edges += 1;
        }
    }

    FrameTopology {
        degen_tris,
        boundary_edges,
        inconsistent_edges,
        non_manifold_edges,
        min_xyz,
        max_xyz,
    }
}

#[test]
fn v251_r1_r2_r3_r4_four_setup_corner_datum_l_bracket() {
    let ci_mult = if std::env::var_os("CI").is_some() { 3.0 } else { 1.0 };

    let t0 = Instant::now();
    let mut session =
        ExactSimSession::from_source(CORNER_DATUM_L_BRACKET_4OP, &ExactSessionOptions::default())
            .expect("4-setup corner-datum L-bracket ExactSimSession creation");
    let create_ms = t0.elapsed().as_secs_f64() * 1000.0;
    println!("[v251] 4-setup corner-datum L-bracket session create: {create_ms:.2} ms");
    assert_eq!(session.setup_count(), 4);

    // -----------------------------------------------------------------------
    // 1. R3: Op 1 helical slots stay < 8,000 tris & < 10 ms/frame!
    // -----------------------------------------------------------------------
    let op1_segs = session.segment_count(0);
    assert!(op1_segs > 20, "Op 1 should have > 20 segments, got {op1_segs}");

    let mut op1_max_tris = 0u32;
    let mut op1_max_ms = 0.0f64;
    let mut op1_total_ms = 0.0f64;
    let mut op1_samples = 0usize;
    for seg in 0..=op1_segs {
        for &frac in if seg < op1_segs { &[0.5f32, 1.0f32][..] } else { &[0.0f32][..] } {
            let ts = Instant::now();
            let bin = session.eval_frame(0, seg, frac, false);
            let dt_ms = ts.elapsed().as_secs_f64() * 1000.0;
            let frame = parse_exact_frame_binary(&bin).expect("valid Op 1 binary frame");
            op1_max_tris = op1_max_tris.max(frame.tri_count);
            op1_max_ms = op1_max_ms.max(dt_ms);
            op1_total_ms += dt_ms;
            op1_samples += 1;
        }
    }
    let op1_avg_ms = op1_total_ms / (op1_samples.max(1) as f64);
    let op1_final = parse_exact_frame_binary(&session.eval_frame(0, op1_segs, 0.0, false)).unwrap();
    let op1_topo = analyze_frame_topology(&op1_final);
    println!(
        "[v251 R3/R1] Op 1: segs={op1_segs} samples={op1_samples} max_tris={op1_max_tris} final_tris={} avg_ms={op1_avg_ms:.2} max_ms={op1_max_ms:.2} vol={:.2}cm3 topo={op1_topo:?}",
        op1_final.tri_count, op1_final.volume_cm3
    );

    assert!(
        op1_max_tris < 8_000,
        "R3 REGRESSION: Op 1 helical slots exploded to {op1_max_tris} tris (budget < 8,000)"
    );
    assert!(
        op1_avg_ms < 10.0 * ci_mult,
        "R3 REGRESSION: Op 1 avg frame time {op1_avg_ms:.2} ms exceeded 10 ms budget"
    );
    assert_eq!(op1_topo.degen_tris, 0, "Op 1 final mesh must have 0 degenerate tris");
    assert_eq!(op1_topo.boundary_edges, 0, "Op 1 final mesh must be watertight");
    assert_eq!(op1_topo.inconsistent_edges, 0, "Op 1 final mesh must have consistent winding");
    assert_eq!(
        op1_topo.non_manifold_edges, 0,
        "R1: Op 1 pinch-vertex cleanup should yield 0 non-manifold edges, got {}",
        op1_topo.non_manifold_edges
    );
    assert!(
        op1_topo.min_xyz[2] < -30.0,
        "Op 1 solid should preserve full part thickness"
    );

    // -----------------------------------------------------------------------
    // 2. R1 + R2: Setup 2 preserves Op 1 smooth R10 corners & holes, carves
    //    2-pass face_mill progressively AND carves 2 slots move-by-move without
    //    ever snapping back / erasing Setup 2!
    // -----------------------------------------------------------------------
    let op2_segs = session.segment_count(1);
    assert!(op2_segs > 10, "Op 2 should have > 10 segments, got {op2_segs}");

    let op2_f0 = parse_exact_frame_binary(&session.eval_frame(1, 0, 0.0, false)).unwrap();
    let op2_f0_topo = analyze_frame_topology(&op2_f0);
    println!(
        "[v251 R1] Op 2 start: tris={} vol={:.2}cm3 topo={op2_f0_topo:?}",
        op2_f0.tri_count, op2_f0.volume_cm3
    );
    assert_ne!(op2_f0.flags & FLAG_WATERTIGHT, 0);
    assert_eq!(op2_f0_topo.boundary_edges, 0, "Op 2 start must be watertight");
    assert_eq!(op2_f0_topo.inconsistent_edges, 0, "Op 2 start winding must be consistent");
    assert_eq!(
        op2_f0_topo.non_manifold_edges, 0,
        "Op 2 handoff must have 0 non-manifold edges"
    );
    assert!(
        (op2_f0.volume_cm3 - op1_final.volume_cm3).abs() < 2.0,
        "Op 2 initial solid ({:.2} cm3) must preserve Op 1 final solid ({:.2} cm3)",
        op2_f0.volume_cm3,
        op1_final.volume_cm3
    );

    let mut op2_vols: Vec<(usize, f32, f32, f64)> = Vec::new();
    for seg in 0..=op2_segs {
        let f = parse_exact_frame_binary(&session.eval_frame(1, seg, 0.0, false)).unwrap();
        let topo = analyze_frame_topology(&f);
        op2_vols.push((seg, 0.0, f.volume_cm3, topo.max_xyz[2]));
        if seg < op2_segs {
            let f_mid = parse_exact_frame_binary(&session.eval_frame(1, seg, 0.5, false)).unwrap();
            let topo_mid = analyze_frame_topology(&f_mid);
            op2_vols.push((seg, 0.5, f_mid.volume_cm3, topo_mid.max_xyz[2]));
        }
    }

    let op2_final = parse_exact_frame_binary(&session.eval_frame(1, op2_segs, 0.0, false)).unwrap();
    let op2_final_topo = analyze_frame_topology(&op2_final);
    let op2_removed = op2_f0.volume_cm3 - op2_final.volume_cm3;
    println!(
        "[v251 R1/R2] Op 2 end: segs={op2_segs} tris={} vol={:.2}->{:.2}cm3 (removed={op2_removed:.2}cm3) zmax={:.2}->{:.2} topo={op2_final_topo:?}",
        op2_final.tri_count,
        op2_f0.volume_cm3,
        op2_final.volume_cm3,
        op2_f0_topo.max_xyz[2],
        op2_final_topo.max_xyz[2]
    );

    // R1: Setup 2 must remove substantial volume and NOT snap back at final checkpoint!
    assert!(
        op2_removed > 8.0,
        "R1 REGRESSION: Op 2 cuts were erased! Removed only {op2_removed:.3} cm3"
    );
    assert_eq!(op2_final_topo.boundary_edges, 0, "Op 2 final mesh must be watertight");
    assert_eq!(op2_final_topo.inconsistent_edges, 0, "Op 2 final mesh winding must be consistent");

    // Check monotonic non-increasing volume (no snap-back at step checkpoint boundaries!)
    let mut min_vol_so_far = op2_f0.volume_cm3;
    for &(seg, frac, vol, _) in &op2_vols {
        assert!(
            vol <= min_vol_so_far + 0.5,
            "R1 REGRESSION: Op 2 volume snapped BACK UP at seg={seg} frac={frac}: {vol:.2} > min {min_vol_so_far:.2}"
        );
        if vol < min_vol_so_far {
            min_vol_so_far = vol;
        }
    }

    // R2a: Multi-pass top face_mill (from_z: 2mm -> 1mm -> 0mm):
    // Verify we observe distinct top face Zmax progression (~2.0 -> ~1.0 -> ~0.0) AND
    // distinct remaining volumes after Pass 1 (Z=1) vs Pass 2 (Z=0)!
    let mut vol_at_z2: Option<f32> = None;
    let mut vol_at_z1: Option<f32> = None;
    let mut vol_at_z0_start: Option<f32> = None;
    for &(_, _, vol, zmax) in &op2_vols {
        if (zmax - 2.0).abs() < 0.15 {
            vol_at_z2 = Some(vol_at_z2.map_or(vol, |prev| prev.max(vol)));
        } else if (zmax - 1.0).abs() < 0.15 {
            vol_at_z1 = Some(vol_at_z1.map_or(vol, |prev| prev.min(vol)));
        } else if zmax.abs() < 0.15 && vol_at_z0_start.is_none() {
            vol_at_z0_start = Some(vol);
        }
    }
    let (v2, v1, v0) = (
        vol_at_z2.expect("R2: must observe initial Zmax=2.0mm before Pass 1"),
        vol_at_z1.expect("R2: must observe intermediate Zmax=1.0mm after Pass 1"),
        vol_at_z0_start.expect("R2: must observe Zmax=0.0mm after Pass 2"),
    );
    println!(
        "[v251 R2] Op 2 2-pass face_mill volumes: Z=2 -> {v2:.2} cm3, Z=1 -> {v1:.2} cm3, Z=0 -> {v0:.2} cm3"
    );
    assert!(
        v2 - v1 > 2.0 && v1 - v0 > 2.0,
        "R2 REGRESSION: Op 2 2-pass face_mill must show distinct volume after Pass 1 ({v1:.2}) vs Pass 2 ({v0:.2}) from start ({v2:.2})"
    );

    // R2b: Count distinct volume drops across Op 2's slot region (after Zmax hits ~0.0)
    let first_z0_idx = op2_vols
        .iter()
        .position(|&(_, _, _, zmax)| zmax.abs() < 0.15)
        .expect("Op 2 must reach Zmax=0 after face_mill");
    let mut slot_distinct_drops = 0usize;
    let mut prev_v = op2_vols[first_z0_idx].2;
    for &(_, _, vol, _) in &op2_vols[first_z0_idx + 1..] {
        if prev_v - vol > 0.08 {
            slot_distinct_drops += 1;
            prev_v = vol;
        }
    }
    println!(
        "[v251 R2] Op 2 post-face_mill distinct slot volume drops: {slot_distinct_drops}"
    );
    assert!(
        slot_distinct_drops >= 6,
        "R2 REGRESSION: Op 2 thru-slots should carve progressively across >= 6 frames, got {slot_distinct_drops}"
    );

    // -----------------------------------------------------------------------
    // 3. R1 + R4: Setup 3 (stand_left_up, NO face_mill) & Setup 4 (stand_right_up, NO face_mill)
    //    must have exact Z-datum alignment (Zmax ~ 0.0mm, NOT shifted by Op 1's 5mm profile trim)
    //    and remove substantial volume!
    // -----------------------------------------------------------------------
    for (setup_idx, label) in [(2usize, "Op 3 (stand_left_up)"), (3usize, "Op 4 (stand_right_up)")] {
        let segs = session.segment_count(setup_idx);
        assert!(segs > 5, "{label} should have > 5 segments");
        let f0 = parse_exact_frame_binary(&session.eval_frame(setup_idx, 0, 0.0, false)).unwrap();
        let f_end =
            parse_exact_frame_binary(&session.eval_frame(setup_idx, segs, 0.0, false)).unwrap();
        let topo0 = analyze_frame_topology(&f0);
        let topo_end = analyze_frame_topology(&f_end);
        let removed = f0.volume_cm3 - f_end.volume_cm3;
        println!(
            "[v251 R1/R4] {label}: segs={segs} vol={:.2}->{:.2}cm3 (removed={removed:.2}cm3) zmax={:.2}->{:.2} topo_end={topo_end:?}",
            f0.volume_cm3, f_end.volume_cm3, topo0.max_xyz[2], topo_end.max_xyz[2]
        );

        // R4: Side setup with `z_zero: finished_top_face` and NO face_mill must align machined
        // outer wall from Op 1's `profile_outside` right at Z = 0.0 mm (NOT +5.0 mm or -5.0 mm!)
        assert!(
            topo0.max_xyz[2].abs() < 0.25,
            "R4 REGRESSION: {label} Z-datum shifted! Expected top face at Z~0.0mm, got Zmax={:.3}mm",
            topo0.max_xyz[2]
        );
        // R1: Must remove substantial volume (pocket + 2 drills > 4 cm3), NEVER erased!
        assert!(
            removed > 3.0,
            "R1 REGRESSION: {label} cuts were erased! Removed only {removed:.3} cm3"
        );
        assert_eq!(topo_end.boundary_edges, 0, "{label} final mesh must be watertight");
        assert_eq!(
            topo_end.inconsistent_edges, 0,
            "{label} final mesh winding must be consistent"
        );
    }
}

#[test]
fn v251_r3_zstack_helix_collapses_even_with_phase_shifted_multi_pass_slot() {
    // Stock 100x80x20mm -> z in [-20, 0]
    let mut stack = ExactZStack::from_box(0.0, 0.0, 100.0, 80.0, -20.0, 0.0);

    // 3 helical entry segments descending from z=0 to z=-4, then -4 to -8, then -8 to -12
    stack.subtract_helix(30.0, 40.0, 2.0, 0.0, TAU, 0.0, -4.0, 3.0, 25.0);
    assert!(
        !stack.local_ramps.is_empty(),
        "active helix should sit in local_ramps before clearing pass"
    );

    // Clear pass 1 in two separate flat moves (simulating multi-move slot clearing with shorter flute!)
    stack.subtract_region_in_z(&rect_region(24.0, 34.0, 32.0, 46.0), mm_to_um(-4.0), mm_to_um(0.0));
    stack.subtract_region_in_z(&rect_region(30.0, 34.0, 45.0, 46.0), mm_to_um(-4.0), mm_to_um(0.0));
    assert!(
        stack.local_ramps.is_empty(),
        "R3: local_ramps must collapse completely once multi-move flat passes clear the solid region"
    );

    // Deeper helical entry at z=-4 -> -8 (note: z in [-4, 0] is already empty in slabs!)
    stack.subtract_helix(30.0, 40.0, 2.0, 0.5, TAU, -4.0, -8.0, 3.0, 25.0);
    assert_eq!(stack.local_ramps.len(), 1);
    assert!(
        stack.local_ramps[0].z_hi_um <= mm_to_um(-4.0),
        "R3: helix micro-slabs should clip away already-cleared upper air above -4mm, got z_hi_um={}",
        stack.local_ramps[0].z_hi_um
    );

    // Clear pass 2 with a shorter flute_len (z_hi = -4.0 instead of 0.0!):
    stack.subtract_region_in_z(&rect_region(24.0, 34.0, 45.0, 46.0), mm_to_um(-8.0), mm_to_um(-4.0));
    assert!(
        stack.local_ramps.is_empty(),
        "R3: local_ramps must collapse even when clearing pass has cut_hi < stack_top"
    );
}

#[test]
fn v251_r4_gcode_replay_sim_mode_side_setup_z_datum_parity() {
    let opts = ExactSessionOptions {
        mode: Some("gcode".to_string()),
        ..Default::default()
    };
    let mut sim_session = ExactSimSession::from_source(CORNER_DATUM_L_BRACKET_4OP, &opts)
        .expect("4-setup corner-datum L-bracket gcode-mode ExactSimSession creation");
    assert_eq!(sim_session.setup_count(), 4);

    for (setup_idx, label) in [(2usize, "Op 3 gcode"), (3usize, "Op 4 gcode")] {
        let segs = sim_session.segment_count(setup_idx);
        let f0 = parse_exact_frame_binary(&sim_session.eval_frame(setup_idx, 0, 0.0, false)).unwrap();
        let f_end =
            parse_exact_frame_binary(&sim_session.eval_frame(setup_idx, segs, 0.0, false)).unwrap();
        let topo0 = analyze_frame_topology(&f0);
        let removed = f0.volume_cm3 - f_end.volume_cm3;
        println!(
            "[v251 R4 gcode] {label}: zmax={:.2} vol={:.2}->{:.2}cm3 (removed={removed:.2}cm3)",
            topo0.max_xyz[2], f0.volume_cm3, f_end.volume_cm3
        );
        assert!(
            topo0.max_xyz[2].abs() < 0.25,
            "R4 REGRESSION (gcode/sim mode): {label} Z-datum shifted! Zmax={:.3}mm",
            topo0.max_xyz[2]
        );
        assert!(
            removed > 3.0,
            "R1/R4 REGRESSION (gcode/sim mode): {label} removed only {removed:.3} cm3"
        );
    }
}
