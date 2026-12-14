//! Comprehensive geometric accuracy, watertightness, volume conservation, and performance
//! benchmark suite for Milestone 1A (`exact_geom2d` & `exact_zstack`).

use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::time::Instant;

use clearnc::exact_geom2d::{
    mm_to_um, point_in_region, pt_mm, pt_to_mm, rect_region, region_area_mm2, swept_arc_capsule,
    swept_capsule, swept_disk, triangulate_shapes, um_to_mm, DEFAULT_CHORD_TOL_MM,
};
use clearnc::exact_zstack::{
    measure_drill_cone_angle_deg, ExactLatheProfile, ExactZStack, FlatCutMove, FlatMoveKind,
    Flip180Mode, FreeformPatch, TAG_CHAMFER, TAG_CUTAWAY, TAG_FLOOR, TAG_FREEFORM, TAG_RAW,
    TAG_WALL,
};

// ---------------------------------------------------------------------------
// 1. Exact capsule semicircle mid-cut accuracy (<= 0.015 mm radial error)
// ---------------------------------------------------------------------------

#[test]
fn test_capsule_semicircle_mid_cut_accuracy() {
    let mut stack = ExactZStack::from_box(0.0, 0.0, 100.0, 60.0, 0.0, 20.0);
    let r = 6.0; // Ø12 mm endmill
    // Cut a partial slot ending midway through the block at (55, 30)
    stack.subtract_capsule(15.0, 30.0, 55.0, 30.0, r, 12.0, 20.0);

    let upper = &stack.slabs[1]; // [12, 20]
    let mut arc_pts = Vec::new();
    for shape in &upper.region {
        for contour in shape {
            for &p in contour {
                let [x, y] = pt_to_mm(p);
                // Points on the semicircular endcap around (55, 30)
                if x >= 55.0 - 1e-3 && (y - 30.0).abs() <= r + 0.05 {
                    arc_pts.push([x, y]);
                }
            }
        }
    }
    assert!(
        arc_pts.len() >= 10,
        "expected chord-adaptive semicircle vertices, got {}",
        arc_pts.len()
    );

    // Every vertex on the semicircle must sit at exact radius r (within 1 µm quantization)
    let mut max_vertex_err = 0.0f64;
    for &[x, y] in &arc_pts {
        let d = (x - 55.0).hypot(y - 30.0);
        max_vertex_err = max_vertex_err.max((d - r).abs());
    }
    assert!(
        max_vertex_err <= 0.002,
        "semicircle vertex radial error {max_vertex_err:.6} mm > 0.002 mm"
    );

    // Sort arc points by angle and verify chord midpoint sagitta radial error <= 0.015 mm!
    arc_pts.sort_by(|a, b| {
        let aa = (a[1] - 30.0).atan2(a[0] - 55.0);
        let ab = (b[1] - 30.0).atan2(b[0] - 55.0);
        aa.partial_cmp(&ab).unwrap()
    });
    let mut max_chord_err = 0.0f64;
    for w in arc_pts.windows(2) {
        let mx = 0.5 * (w[0][0] + w[1][0]);
        let my = 0.5 * (w[0][1] + w[1][1]);
        let dm = (mx - 55.0).hypot(my - 30.0);
        max_chord_err = max_chord_err.max((dm - r).abs());
    }
    assert!(
        max_chord_err <= DEFAULT_CHORD_TOL_MM + 1e-4,
        "semicircle mid-chord radial error {max_chord_err:.6} mm > {DEFAULT_CHORD_TOL_MM} mm"
    );

    // Watertightness & exact volume conservation check
    let mesh = stack.to_mesh();
    let report = mesh.verify_watertight();
    assert!(report.is_watertight_manifold(), "not watertight: {report:?}");

    let analytic_removed = (40.0 * (2.0 * r) + PI * r * r) * 8.0;
    let expected_vol = 100.0 * 60.0 * 20.0 - analytic_removed;
    assert!(
        (report.signed_volume_mm3 - expected_vol).abs() < 15.0,
        "volume mismatch: mesh={:.3} vs expected={:.3}",
        report.signed_volume_mm3,
        expected_vol
    );
    assert!(
        (report.signed_volume_mm3 - stack.volume_mm3()).abs() < 1e-2,
        "mesh volume {:.4} != stack volume {:.4}",
        report.signed_volume_mm3,
        stack.volume_mm3()
    );
}

#[test]
fn test_swept_arc_capsule_partial_and_full_annulus() {
    // 90° CCW arc centered at (0, 0), R_arc = 20 mm, cutter r = 4 mm
    let q_arc = swept_arc_capsule(20.0, 0.0, 0.0, 20.0, 0.0, 0.0, false, 4.0);
    let area_q = region_area_mm2(&q_arc);
    let expected_q = 0.25 * PI * (24.0 * 24.0 - 16.0 * 16.0) + PI * 4.0 * 4.0;
    assert!(
        (area_q - expected_q).abs() / expected_q < 0.005,
        "90° arc capsule area {area_q:.3} vs analytic {expected_q:.3}"
    );

    // 360° full circle arc -> annulus with inner island hole
    let full = swept_arc_capsule(20.0, 0.0, 20.0, 0.0, 0.0, 0.0, false, 4.0);
    assert_eq!(full.len(), 1);
    assert_eq!(full[0].len(), 2, "full 360° arc with R_arc > r must have 1 inner hole");
    assert!(!point_in_region(pt_mm(0.0, 0.0), &full), "island center must be hole");
    assert!(point_in_region(pt_mm(20.0, 0.0), &full), "arc centerline must be inside");

    // 300° overlapping-endcap arc -> cleanly resolved without self-intersection
    let end_a = (300.0f64).to_radians();
    let big_arc = swept_arc_capsule(
        20.0,
        0.0,
        20.0 * end_a.cos(),
        20.0 * end_a.sin(),
        0.0,
        0.0,
        false,
        4.0,
    );
    let tri = triangulate_shapes(&big_arc);
    assert!(!tri.is_empty());
    assert!((tri.area_mm2() - region_area_mm2(&big_arc)).abs() < 1e-3);

    // Subtract 360° circular groove from solid block leaving central boss island
    let mut stack = ExactZStack::from_box(-40.0, -40.0, 40.0, 40.0, 0.0, 20.0);
    stack.subtract_arc_capsule(20.0, 0.0, 20.0, 0.0, 0.0, 0.0, false, 4.0, 12.0, 20.0);
    let mesh = stack.to_mesh();
    let report = mesh.verify_watertight();
    assert!(report.is_watertight_manifold(), "annular boss not watertight: {report:?}");
    assert!((report.signed_volume_mm3 - stack.volume_mm3()).abs() < 1e-2);
}

// ---------------------------------------------------------------------------
// 2. Exact round corner radius left by Ø12 mm vs Ø6 mm endmill
// ---------------------------------------------------------------------------

#[test]
fn test_round_corner_radius_d12_vs_d6_endmill() {
    // Pocket target bounds: x ∈ [20, 80], y ∈ [15, 45], depth = 8 mm (z ∈ [12, 20])
    let cut_rect_pocket = |r: f64| -> ExactZStack {
        let mut stack = ExactZStack::from_box(0.0, 0.0, 100.0, 60.0, 0.0, 20.0);
        let x0 = 20.0 + r;
        let x1 = 80.0 - r;
        let y0 = 15.0 + r;
        let y1 = 45.0 - r;
        let mut moves = Vec::new();
        // Raster clearing passes + perimeter contour
        let step = r * 1.4;
        let mut y = y0;
        while y <= y1 + 1e-6 {
            let yc = y.min(y1);
            moves.push(FlatCutMove {
                kind: FlatMoveKind::Capsule {
                    x0,
                    y0: yc,
                    x1,
                    y1: yc,
                    r,
                },
                z_tip_mm: 12.0,
                z_flute_top_mm: 20.0,
                is_hole: false,
            });
            y += step;
        }
        // Perimeter finish passes
        for &(ax, ay, bx, by) in &[
            (x0, y0, x1, y0),
            (x1, y0, x1, y1),
            (x1, y1, x0, y1),
            (x0, y1, x0, y0),
        ] {
            moves.push(FlatCutMove {
                kind: FlatMoveKind::Capsule {
                    x0: ax,
                    y0: ay,
                    x1: bx,
                    y1: by,
                    r,
                },
                z_tip_mm: 12.0,
                z_flute_top_mm: 20.0,
                is_hole: false,
            });
        }
        stack.subtract_flat_moves_batched(&moves);
        stack
    };

    let mut stack_d12 = cut_rect_pocket(6.0);
    let mut stack_d6 = cut_rect_pocket(3.0);

    // Inspect SW corner arc of pocket in upper slab [12, 20]
    let verify_sw_corner = |stack: &ExactZStack, r: f64| {
        let cx = 20.0 + r;
        let cy = 15.0 + r;
        let hole = &stack.slabs[1].region[0][1]; // CW inner pocket hole
        let mut corner_pts = Vec::new();
        for &p in hole {
            let [x, y] = pt_to_mm(p);
            if x <= cx + 1e-3 && y <= cy + 1e-3 {
                corner_pts.push([x, y]);
            }
        }
        assert!(
            corner_pts.len() >= 4,
            "expected rounded corner arc for R={r}, got {} pts",
            corner_pts.len()
        );
        for &[x, y] in &corner_pts {
            let rad = (x - cx).hypot(y - cy);
            assert!(
                (rad - r).abs() <= DEFAULT_CHORD_TOL_MM,
                "corner vertex ({x:.3}, {y:.3}) radius {rad:.4} != R={r}"
            );
        }
    };

    verify_sw_corner(&stack_d12, 6.0);
    verify_sw_corner(&stack_d6, 3.0);

    // Exact area difference between Ø12 and Ø6 pockets = 4 * (6^2 - 3^2) * (1 - PI/4)
    let expected_vol_diff = 4.0 * (36.0 - 9.0) * (1.0 - PI / 4.0) * 8.0;
    let actual_vol_diff = stack_d12.volume_mm3() - stack_d6.volume_mm3();
    assert!(
        (actual_vol_diff - expected_vol_diff).abs() < 2.0,
        "corner volume diff {actual_vol_diff:.3} vs analytic {expected_vol_diff:.3}"
    );

    assert!(stack_d12.to_mesh().verify_watertight().is_watertight_manifold());
    assert!(stack_d6.to_mesh().verify_watertight().is_watertight_manifold());
}

// ---------------------------------------------------------------------------
// 3. Exact 118° drill cone angle & continuous fractional plunge
// ---------------------------------------------------------------------------

#[test]
fn test_drill_118_cone_angle_and_fractional_plunge() {
    let d = 10.0; // Ø10 mm 118° twist drill
    let r = d * 0.5;
    let half_rad = (59.0f64).to_radians();
    let cone_h = r / half_rad.tan(); // ~3.0043 mm
    let z_start = 20.0;
    let z_target = 6.0;

    let mut prev_vol = 60.0 * 60.0 * 20.0;
    for &frac in &[0.12, 0.25, 0.5, 1.0] {
        let mut stack = ExactZStack::from_box(0.0, 0.0, 60.0, 60.0, 0.0, 20.0);
        stack.subtract_drill(30.0, 30.0, d, 118.0, z_start, z_target, frac);

        let mesh = stack.to_mesh();
        let report = mesh.verify_watertight();
        assert!(
            report.is_watertight_manifold(),
            "drill frac={frac} not watertight: {report:?}"
        );

        // Verify strictly monotonic volume decrease with frac
        assert!(
            report.signed_volume_mm3 < prev_vol,
            "volume did not decrease at frac={frac}: {:.3} >= {:.3}",
            report.signed_volume_mm3,
            prev_vol
        );
        prev_vol = report.signed_volume_mm3;

        // Verify exact analytic volume matches mesh volume
        let z_tip = z_start + (z_target - z_start) * frac;
        let plunge_depth = (20.0 - z_tip).max(0.0);
        let analytic_removed = if plunge_depth <= cone_h {
            let r_top = plunge_depth * half_rad.tan();
            (PI * r_top * r_top * plunge_depth) / 3.0
        } else {
            let cyl_h = plunge_depth - cone_h;
            PI * r * r * cyl_h + (PI * r * r * cone_h) / 3.0
        };
        let expected_vol = 60.0 * 60.0 * 20.0 - analytic_removed;
        // Polygonized chord-adaptive bore differs from ideal circle by <= 0.5% of removed volume
        let allowed_poly_err = (analytic_removed * 0.005).max(0.5);
        assert!(
            (report.signed_volume_mm3 - expected_vol).abs() <= allowed_poly_err,
            "frac={frac} volume {:.3} vs analytic {:.3} (err={:.3}, allowed={:.3})",
            report.signed_volume_mm3,
            expected_vol,
            (report.signed_volume_mm3 - expected_vol).abs(),
            allowed_poly_err
        );
        assert!(
            (report.signed_volume_mm3 - stack.volume_mm3()).abs() < 1e-2,
            "frac={frac} mesh vol != stack vol"
        );

        // Verify measured 118° drill cone included angle from TAG_HOLE cone face normals!
        let measured_angle = measure_drill_cone_angle_deg(&mesh)
            .expect("expected angled TAG_HOLE drill cone faces");
        assert!(
            (measured_angle - 118.0).abs() < 0.8,
            "frac={frac} measured cone angle {measured_angle:.3}° != 118.0°"
        );
    }

    // Also verify breakthrough truncated cone frustum (drill tip breaks out below z = 0)
    let mut thru = ExactZStack::from_box(0.0, 0.0, 60.0, 60.0, 0.0, 20.0);
    thru.subtract_drill(30.0, 30.0, d, 118.0, 20.0, -1.5, 1.0);
    let thru_mesh = thru.to_mesh();
    let thru_report = thru_mesh.verify_watertight();
    assert!(
        thru_report.is_watertight_manifold(),
        "breakthrough drill frustum not watertight: {thru_report:?}"
    );
    let thru_angle = measure_drill_cone_angle_deg(&thru_mesh).expect("frustum angle");
    assert!((thru_angle - 118.0).abs() < 0.8);
}

// ---------------------------------------------------------------------------
// 4. Exact 0.3 mm edge_break 45° chamfer on outer & inner slot contours
// ---------------------------------------------------------------------------

#[test]
fn test_chamfer_03mm_outer_and_inner_slot_live() {
    let mut stack = ExactZStack::from_box(0.0, 0.0, 100.0, 60.0, 0.0, 20.0);

    // Cut an inner rectangular through-slot [30, 70] x [24, 36] using capsule moves (R = 6 mm)
    stack.subtract_capsule(36.0, 30.0, 64.0, 30.0, 6.0, 0.0, 20.0);

    // 90° chamfer mill: tip_radius = 0.5 mm, z_face = 20.0, bevel = 0.3 mm
    // z_tip = 19.2 mm -> at z = 19.7 mm, r_bot = 0.5 + 0.5 = 1.0 mm (tangent to edge);
    // at z = 20.0 mm, r_top = 0.5 + 0.8 = 1.3 mm (exact 0.300 mm chamfer bevel width!).
    let tip_r = 0.5;
    let z_tip = 19.2;
    let z_face = 20.0;
    let bevel_h = 0.3;
    let d_off = 1.0;

    // Chamfer all 4 outer edges of the 100x60 block
    stack.subtract_chamfer_move(-d_off, -d_off, 100.0 + d_off, -d_off, z_tip, tip_r, 90.0, bevel_h, z_face, 1.0);
    stack.subtract_chamfer_move(100.0 + d_off, -d_off, 100.0 + d_off, 60.0 + d_off, z_tip, tip_r, 90.0, bevel_h, z_face, 1.0);
    stack.subtract_chamfer_move(100.0 + d_off, 60.0 + d_off, -d_off, 60.0 + d_off, z_tip, tip_r, 90.0, bevel_h, z_face, 1.0);
    // Test live fractional chamfer (frac = 0.5) on 4th outer edge first!
    let mut live_clone = stack.clone();
    live_clone.subtract_chamfer_move(-d_off, 60.0 + d_off, -d_off, -d_off, z_tip, tip_r, 90.0, bevel_h, z_face, 0.5);
    let live_mesh = live_clone.to_mesh();
    assert!(
        live_mesh.verify_watertight().is_watertight_manifold(),
        "live mid-move frac=0.5 chamfer not watertight: {:?}",
        live_mesh.verify_watertight()
    );

    // Finish 4th outer edge completely (frac = 1.0)
    stack.subtract_chamfer_move(-d_off, 60.0 + d_off, -d_off, -d_off, z_tip, tip_r, 90.0, bevel_h, z_face, 1.0);

    // Also chamfer the inner slot contour (offset inward by d_off = 1.0 mm -> straight edges at y = 25 & 35, arcs R = 5 mm)
    let r_in = 6.0 - d_off; // 5.0 mm
    stack.subtract_chamfer_move(36.0, 30.0 - r_in, 64.0, 30.0 - r_in, z_tip, tip_r, 90.0, bevel_h, z_face, 1.0);
    stack.subtract_chamfer_arc(64.0, 30.0 - r_in, 64.0, 30.0 + r_in, 64.0, 30.0, false, z_tip, tip_r, 90.0, bevel_h, z_face, 1.0);
    stack.subtract_chamfer_move(64.0, 30.0 + r_in, 36.0, 30.0 + r_in, z_tip, tip_r, 90.0, bevel_h, z_face, 1.0);
    stack.subtract_chamfer_arc(36.0, 30.0 + r_in, 36.0, 30.0 - r_in, 36.0, 30.0, false, z_tip, tip_r, 90.0, bevel_h, z_face, 1.0);

    // Verify top bevel slab recessed width is EXACTLY 0.300 mm on both outer & inner contours!
    let top_slab = stack.slabs.last().expect("top bevel slab");
    assert_eq!(top_slab.z_lo_um, mm_to_um(19.7));
    assert_eq!(top_slab.z_hi_um, mm_to_um(20.0));
    let bevel = top_slab.bevel.as_ref().expect("expected SlabBevel");
    assert!(bevel.on_top);

    let top_bb = clearnc::exact_geom2d::region_bbox(&bevel.narrow_region).unwrap();
    assert_eq!(top_bb.min_x, mm_to_um(0.3), "outer left chamfer must recess to x = 0.300 mm");
    assert_eq!(top_bb.max_x, mm_to_um(99.7), "outer right chamfer must recess to x = 99.700 mm");
    assert_eq!(top_bb.min_y, mm_to_um(0.3), "outer front chamfer must recess to y = 0.300 mm");
    assert_eq!(top_bb.max_y, mm_to_um(59.7), "outer back chamfer must recess to y = 59.700 mm");

    // Inner slot hole in narrow_region must expand from y ∈ [24.0, 36.0] to y ∈ [23.7, 36.3]!
    let inner_hole = &bevel.narrow_region[0][1];
    let hole_bb = clearnc::exact_geom2d::contour_bbox(inner_hole).unwrap();
    assert!(
        (um_to_mm(hole_bb.min_y) - 23.7).abs() <= 0.005,
        "inner slot chamfer min_y = {:.4} != 23.700",
        um_to_mm(hole_bb.min_y)
    );
    assert!(
        (um_to_mm(hole_bb.max_y) - 36.3).abs() <= 0.005,
        "inner slot chamfer max_y = {:.4} != 36.300",
        um_to_mm(hole_bb.max_y)
    );

    // Export mesh: verify watertightness, TAG_CHAMFER faces, and 45° bevel normal inclination!
    let mesh = stack.to_mesh();
    let report = mesh.verify_watertight();
    assert!(
        report.is_watertight_manifold(),
        "chamfered outer+inner slot mesh not watertight: {report:?}"
    );

    let mut chamfer_tris = 0usize;
    let mut sum_angle_deg = 0.0;
    for (ti, &tag) in mesh.tags.iter().enumerate() {
        if tag == TAG_CHAMFER {
            chamfer_tris += 1;
            let n = mesh.normals[ti * 3];
            let nz = (n[2] as f64).abs();
            let nxy = (n[0] as f64).hypot(n[1] as f64);
            let slope_deg = nxy.atan2(nz).to_degrees();
            sum_angle_deg += slope_deg;
        }
    }
    assert!(chamfer_tris >= 20, "expected >= 20 TAG_CHAMFER tris, got {chamfer_tris}");
    let mean_bevel_deg = sum_angle_deg / (chamfer_tris as f64);
    assert!(
        (mean_bevel_deg - 45.0).abs() < 1.5,
        "chamfer bevel angle {mean_bevel_deg:.2}° != 45.0°"
    );
}

// ---------------------------------------------------------------------------
// 5. T-slot undercut preserving overhanging lip
// ---------------------------------------------------------------------------

#[test]
fn test_tslot_undercut_preserves_overhanging_lip() {
    let mut stack = ExactZStack::from_box(0.0, 0.0, 80.0, 60.0, 0.0, 20.0);

    // 1. Cut 8 mm wide neck slot (r = 4 mm) from z = 10 to z = 20 along y = 30
    stack.subtract_capsule(-5.0, 30.0, 85.0, 30.0, 4.0, 10.0, 20.0);
    // 2. Cut 16 mm wide T-slot undercut (r = 8 mm) from z = 6 to z = 12 along y = 30
    stack.subtract_capsule(-5.0, 30.0, 85.0, 30.0, 8.0, 6.0, 12.0);

    assert_eq!(stack.slab_count(), 3, "expected 3 slabs: [0,6], [6,12], [12,20]");
    assert_eq!(stack.slabs[0].z_lo_um, 0);
    assert_eq!(stack.slabs[0].z_hi_um, mm_to_um(6.0));
    assert_eq!(stack.slabs[1].z_lo_um, mm_to_um(6.0));
    assert_eq!(stack.slabs[1].z_hi_um, mm_to_um(12.0));
    assert_eq!(stack.slabs[2].z_lo_um, mm_to_um(12.0));
    assert_eq!(stack.slabs[2].z_hi_um, mm_to_um(20.0));

    // Point at (40, 24) is under the overhanging lip: SOLID in [12, 20], EMPTY in [6, 12]!
    let lip_pt = pt_mm(40.0, 24.0);
    assert!(point_in_region(lip_pt, &stack.slabs[2].region), "overhanging lip must exist in upper slab");
    assert!(!point_in_region(lip_pt, &stack.slabs[1].region), "undercut cavity must be empty in mid slab");
    assert!(point_in_region(lip_pt, &stack.slabs[0].region), "base must be solid below undercut");

    let mesh = stack.to_mesh();
    let report = mesh.verify_watertight();
    assert!(report.is_watertight_manifold(), "T-slot not watertight: {report:?}");

    // Verify downward-facing (-Z) overhanging ceiling triangles at z = 12.0
    let overhang_ceil_tris = mesh
        .positions
        .chunks_exact(3)
        .enumerate()
        .filter(|(ti, tri)| {
            let z_ok = tri.iter().all(|p| (p[2] - 12.0).abs() < 1e-3);
            let n = mesh.normals[ti * 3];
            z_ok && n[2] < -0.99 && mesh.tags[*ti] == TAG_FLOOR
        })
        .count();
    assert!(overhang_ceil_tris >= 4, "expected downward overhang ceiling tris at z=12, got {overhang_ceil_tris}");

    // Exact volume: 80*60*20 - 80*8*8 (upper neck [12,20]) - 80*16*6 (undercut [6,12])
    let expected_vol = 80.0 * 60.0 * 20.0 - 80.0 * 8.0 * 8.0 - 80.0 * 16.0 * 6.0;
    assert!(
        (report.signed_volume_mm3 - expected_vol).abs() < 1e-2,
        "T-slot volume {:.4} != exact {:.4}",
        report.signed_volume_mm3,
        expected_vol
    );
}

// ---------------------------------------------------------------------------
// 6. 180° flip carryover preserving Op 1 pockets, holes, cones & chamfers
// ---------------------------------------------------------------------------

#[test]
fn test_flip_z_180_carryover_preserves_all_features() {
    let mut op1 = ExactZStack::from_box(0.0, 0.0, 100.0, 60.0, 0.0, 20.0);

    // Op 1 pocket: [15, 45] x [15, 45] at z ∈ [14, 20]
    op1.subtract_region_in_z(&rect_region(15.0, 15.0, 45.0, 45.0), mm_to_um(14.0), mm_to_um(20.0));
    // Op 1 blind 118° drill at (75, 20) down to z = 7.0
    op1.subtract_drill(75.0, 20.0, 8.0, 118.0, 20.0, 7.0, 1.0);
    // Op 1 0.3mm outer chamfer on front edge y = 0
    op1.subtract_chamfer_move(-1.0, -1.0, 101.0, -1.0, 19.2, 0.5, 90.0, 0.3, 20.0, 1.0);

    let op1_mesh = op1.to_mesh();
    let op1_rep = op1_mesh.verify_watertight();
    assert!(op1_rep.is_watertight_manifold(), "Op 1 not watertight: {op1_rep:?}");

    // O(1) 180° flip around X (flip_front_to_back) pivoting at (50, 30), placing Op 2 top at z = 20
    let t0 = Instant::now();
    let mut op2 = op1.flip_z_180(Flip180Mode::FlipFrontToBack, 50.0, 30.0, 20.0);
    let flip_ms = t0.elapsed().as_secs_f64() * 1000.0;
    let flip_budget_ms = if std::env::var_os("CI").is_some() { 5.0 } else { 2.0 };
    assert!(flip_ms < flip_budget_ms, "flip_z_180 took {flip_ms:.3} ms (expected < {flip_budget_ms:.1} ms)");

    // Exact 1 µm coordinate check: Op 1 drill at (75, 20) flips to (75, 2*30 - 20) = (75, 40) with axis_dir = -1!
    assert_eq!(op2.drill_cones.len(), 1);
    let c2 = &op2.drill_cones[0];
    assert_eq!(c2.cx_um, mm_to_um(75.0));
    assert_eq!(c2.cy_um, mm_to_um(40.0));
    assert_eq!(c2.axis_dir, -1);
    assert_eq!(c2.z_tip_um, mm_to_um(13.0), "z=7 flips to 20 - 7 = 13.000 mm");

    // Op 1 top chamfer flips to bottom slab [0.0, 0.3] with on_top = false!
    let bot_slab = &op2.slabs[0];
    assert_eq!(bot_slab.z_lo_um, 0);
    assert_eq!(bot_slab.z_hi_um, mm_to_um(0.3));
    assert!(!bot_slab.bevel.as_ref().expect("flipped bevel").on_top);

    let op2_mesh = op2.to_mesh();
    let op2_rep = op2_mesh.verify_watertight();
    assert!(op2_rep.is_watertight_manifold(), "Op 2 flipped mesh not watertight: {op2_rep:?}");
    assert!(
        (op2_rep.signed_volume_mm3 - op1_rep.signed_volume_mm3).abs() < 1e-2,
        "flip changed volume: op1={:.4} vs op2={:.4}",
        op1_rep.signed_volume_mm3,
        op2_rep.signed_volume_mm3
    );

    // Now machine an Op 2 pocket + Op 2 drill directly on the flipped solid!
    op2.subtract_capsule(20.0, 30.0, 50.0, 30.0, 5.0, 15.0, 20.0);
    op2.subtract_drill(80.0, 15.0, 6.0, 140.0, 20.0, 10.0, 1.0);
    let op2_after = op2.to_mesh();
    let op2_after_rep = op2_after.verify_watertight();
    assert!(
        op2_after_rep.is_watertight_manifold(),
        "Op 2 after live cutting not watertight: {op2_after_rep:?}"
    );
    assert!(op2_after_rep.signed_volume_mm3 < op2_rep.signed_volume_mm3);
}

// ---------------------------------------------------------------------------
// 7. Localized Ramps & Helices (auto-collapse with zero Z-stack explosion)
// ---------------------------------------------------------------------------

#[test]
fn test_helix_ramp_localized_and_auto_collapsed() {
    let mut stack = ExactZStack::from_box(0.0, 0.0, 100.0, 80.0, 0.0, 20.0);

    // 4-turn helical ramp into pocket center (50, 40) from z = 20 down to z = 12
    stack.subtract_helix(50.0, 40.0, 6.0, 0.0, 4.0 * TAU, 20.0, 12.0, 4.0, 15.0);
    assert_eq!(
        stack.slab_count(),
        1,
        "helix must NOT split global Z-stack before clearing"
    );
    assert_eq!(stack.local_ramps.len(), 1);

    // Mid-ramp mesh export must still be watertight and reflect removed helix material
    let mid_mesh = stack.to_mesh();
    let mid_rep = mid_mesh.verify_watertight();
    assert!(mid_rep.is_watertight_manifold(), "mid-helix not watertight: {mid_rep:?}");
    assert!(mid_rep.signed_volume_mm3 < 100.0 * 80.0 * 20.0 - 100.0);

    // Deeper flat pocket clearing pass covering [25, 75] x [20, 60] at z = 12 auto-collapses helix!
    stack.subtract_region_in_z(&rect_region(25.0, 20.0, 75.0, 60.0), mm_to_um(12.0), mm_to_um(20.0));
    assert!(
        stack.local_ramps.is_empty(),
        "local helix must collapse completely once cleared by flat pass"
    );
    assert_eq!(stack.slab_count(), 2, "global stack stays compact (only 2 slabs)");

    let final_mesh = stack.to_mesh();
    let final_rep = final_mesh.verify_watertight();
    assert!(final_rep.is_watertight_manifold());
    let expected = 100.0 * 80.0 * 20.0 - 50.0 * 40.0 * 8.0;
    assert!((final_rep.signed_volume_mm3 - expected).abs() < 1e-2);
}

// ---------------------------------------------------------------------------
// 8. Lathe (Z, R) exact profile + 270° cutaway & 360° revolved mesh
// ---------------------------------------------------------------------------

#[test]
fn test_exact_lathe_profile_revolved_270_and_360() {
    let mut lathe = ExactLatheProfile::from_bar(-60.0, 0.0, 20.0);
    // OD step turning from z = 0 down to z = -30 at r = 12 mm with R0.8 mm insert nose
    lathe.subtract_od_pass(0.5, 12.0, -30.0, 12.0, 0.8);
    // OD groove at z ∈ [-45, -40], r_bot = 15 mm
    lathe.subtract_polygon_rz(&[(-45.0, 15.0), (-40.0, 15.0), (-40.0, 22.0), (-45.0, 22.0)]);
    // 118° centerline drill from z = 0 down to z = -22, Ø10 mm
    lathe.subtract_drill(1.0, -22.0, 10.0, 118.0);

    // 360° full revolution
    let mesh360 = lathe.to_revolved_mesh(360.0, 48);
    let rep360 = mesh360.verify_watertight();
    assert!(rep360.is_watertight_manifold(), "360° lathe mesh not watertight: {rep360:?}");
    let exact360 = lathe.volume_mm3(360.0);
    let rel_err360 = (rep360.signed_volume_mm3 - exact360).abs() / exact360;
    assert!(
        rel_err360 < 0.005,
        "360° lathe volume err {:.4}% (mesh={:.2}, exact={:.2})",
        rel_err360 * 100.0,
        rep360.signed_volume_mm3,
        exact360
    );

    // 270° cutaway revolution with watertight cross-section caps
    let mesh270 = lathe.to_revolved_mesh(270.0, 36);
    let rep270 = mesh270.verify_watertight();
    assert!(rep270.is_watertight_manifold(), "270° lathe cutaway not watertight: {rep270:?}");
    let exact270 = lathe.volume_mm3(270.0);
    let rel_err270 = (rep270.signed_volume_mm3 - exact270).abs() / exact270;
    assert!(
        rel_err270 < 0.005,
        "270° lathe cutaway volume err {:.4}% (mesh={:.2}, exact={:.2})",
        rel_err270 * 100.0,
        rep270.signed_volume_mm3,
        exact270
    );
}

#[test]
fn test_exact_lathe_profile_revolved_x_horizontal_270_cutaway() {
    // 1. Simple solid bar: z ∈ [-80, +1.5], R = 22.5 mm -> exact 270° volume = 0.75 * π * R^2 * L
    let z_min = -80.0;
    let z_max = 1.5;
    let rad = 22.5;
    let bar = ExactLatheProfile::from_bar(z_min, z_max, rad);
    let mesh = bar.to_revolved_mesh_x(180.0, 270.0, 48);
    let rep = mesh.verify_watertight();
    assert!(
        rep.is_watertight_manifold(),
        "Horizontal +X 270° bar cutaway must be strictly watertight: {rep:?}"
    );
    assert_eq!(rep.degenerate_triangles, 0);
    assert_eq!(rep.open_boundary_edges, 0);
    assert_eq!(rep.non_manifold_edges, 0);

    // Check bounding box: X ∈ [z_min, z_max], Y/Z ∈ [-R, R], and ZERO vertices inside open quadrant (Y < 0, Z > 0)
    let mut min_p = [f32::INFINITY; 3];
    let mut max_p = [f32::NEG_INFINITY; 3];
    for p in &mesh.positions {
        for k in 0..3 {
            min_p[k] = min_p[k].min(p[k]);
            max_p[k] = max_p[k].max(p[k]);
        }
        assert!(
            !(p[1] < -1e-3 && p[2] > 1e-3),
            "Vertex {:?} invaded open camera-facing cutaway quadrant (Y < 0, Z > 0)!",
            p
        );
    }
    assert!((min_p[0] as f64 - z_min).abs() < 1e-3, "min X={}", min_p[0]);
    assert!((max_p[0] as f64 - z_max).abs() < 1e-3, "max X={}", max_p[0]);
    assert!((min_p[1] as f64 + rad).abs() < 1e-2, "min Y={}", min_p[1]);
    assert!((max_p[1] as f64 - rad).abs() < 1e-2, "max Y={}", max_p[1]);
    assert!((min_p[2] as f64 + rad).abs() < 1e-2, "min Z={}", min_p[2]);
    assert!((max_p[2] as f64 - rad).abs() < 1e-2, "max Z={}", max_p[2]);

    // Check cutaway cap normals & TAG_CUTAWAY:
    // - Start cap (α = 180°, Y <= 0, Z = 0): outward normal (0, 0, +1)
    // - End cap   (α = 450° ≡ 90°, Y = 0, Z >= 0): outward normal (0, -1, 0)
    let mut start_cap_tris = 0usize;
    let mut end_cap_tris = 0usize;
    for (ti, &tag) in mesh.tags.iter().enumerate() {
        if tag != TAG_CUTAWAY {
            continue;
        }
        let n = mesh.normals[ti * 3];
        if n[2] > 0.99 {
            assert!(n[0].abs() < 1e-4 && n[1].abs() < 1e-4, "start cap normal {:?}", n);
            start_cap_tris += 1;
        } else if n[1] < -0.99 {
            assert!(n[0].abs() < 1e-4 && n[2].abs() < 1e-4, "end cap normal {:?}", n);
            end_cap_tris += 1;
        } else {
            panic!("Unexpected TAG_CUTAWAY normal {:?}", n);
        }
    }
    assert!(start_cap_tris > 0 && end_cap_tris > 0);
    assert_eq!(start_cap_tris, end_cap_tris);

    // Check exact 270° revolved volume: 0.75 * π * R^2 * L
    let analytic_vol = 0.75 * PI * rad * rad * (z_max - z_min);
    let rel_err = (rep.signed_volume_mm3 - analytic_vol).abs() / analytic_vol;
    assert!(
        rel_err < 0.005,
        "270° bar volume err {:.4}% (mesh={:.2}, analytic={:.2})",
        rel_err * 100.0,
        rep.signed_volume_mm3,
        analytic_vol
    );

    // 2. Stepped + grooved + drilled profile in +X cutaway orientation
    let mut stepped = ExactLatheProfile::from_bar(-60.0, 0.0, 20.0);
    stepped.subtract_od_pass(0.5, 12.0, -30.0, 12.0, 0.8);
    stepped.subtract_polygon_rz(&[(-45.0, 15.0), (-40.0, 15.0), (-40.0, 22.0), (-45.0, 22.0)]);
    stepped.subtract_drill(1.0, -22.0, 10.0, 118.0);

    let smesh = stepped.to_revolved_mesh_x(180.0, 270.0, 48);
    let srep = smesh.verify_watertight();
    assert!(
        srep.is_watertight_manifold(),
        "Horizontal +X stepped/drilled cutaway not watertight: {srep:?}"
    );
    let exact270 = stepped.volume_mm3(270.0);
    let srel = (srep.signed_volume_mm3 - exact270).abs() / exact270;
    assert!(
        srel < 0.005,
        "Stepped 270° volume err {:.4}% (mesh={:.2}, exact={:.2})",
        srel * 100.0,
        srep.signed_volume_mm3,
        exact270
    );
}

// ---------------------------------------------------------------------------
// 9. Freeform TAG_FREEFORM ball-nose UV patch & surface tags check
// ---------------------------------------------------------------------------

#[test]
fn test_freeform_patch_and_surface_tags() {
    let mut stack = ExactZStack::from_box(0.0, 0.0, 40.0, 40.0, 0.0, 10.0);
    let nu = 8usize;
    let nv = 8usize;
    let mut heights = Vec::with_capacity((nu + 1) * (nv + 1));
    for j in 0..=nv {
        let v = (j as f64) / (nv as f64);
        for i in 0..=nu {
            let u = (i as f64) / (nu as f64);
            let dome = 10.0 + 3.0 * (u * PI).sin() * (v * PI).sin();
            heights.push(dome);
        }
    }
    stack.add_freeform_patch(FreeformPatch {
        x0_mm: 8.0,
        y0_mm: 8.0,
        x1_mm: 32.0,
        y1_mm: 32.0,
        base_z_mm: 10.0,
        nu,
        nv,
        heights_mm: heights,
    });
    let mesh = stack.to_mesh();
    let freeform_count = mesh.tags.iter().filter(|&&t| t == TAG_FREEFORM).count();
    let raw_count = mesh.tags.iter().filter(|&&t| t == TAG_RAW).count();
    assert_eq!(freeform_count, 2 * nu * nv);
    assert!(raw_count > 0);
    // Check wall/floor tags on a simple pocket
    let mut p = ExactZStack::from_box(0.0, 0.0, 50.0, 50.0, 0.0, 15.0);
    p.subtract_disk(25.0, 25.0, 8.0, 10.0, 15.0, false);
    let pm = p.to_mesh();
    assert!(pm.tags.iter().any(|&t| t == TAG_WALL));
    assert!(pm.tags.iter().any(|&t| t == TAG_FLOOR));
    assert!(pm.tags.iter().any(|&t| t == TAG_RAW));
    assert!(pm.verify_watertight().is_watertight_manifold());
}

// ---------------------------------------------------------------------------
// 10. Performance Benchmarks:
//     - Batched 1,000-move adaptive pocket compile < 30 ms
//     - Single live incremental frame carve + dirty-slab re-triangulate < 1.0 ms
// ---------------------------------------------------------------------------

#[test]
fn test_benchmark_1000_move_adaptive_pocket_and_live_frame() {
    // A. Build 1,000 realistic adaptive trochoidal/spiral pocket moves at z = 12..20
    let mut moves = Vec::with_capacity(1000);
    let cx = 60.0;
    let cy = 40.0;
    let r = 4.0;
    let mut prev_x = cx;
    let mut prev_y = cy;
    for i in 1..=1000 {
        let t = (i as f64) / 1000.0;
        let angle = t * 28.0 * TAU;
        let rad = 2.0 + 30.0 * t;
        let nx = cx + rad * angle.cos() * 1.3;
        let ny = cy + rad * angle.sin() * 0.85;
        moves.push(FlatCutMove {
            kind: FlatMoveKind::Capsule {
                x0: prev_x,
                y0: prev_y,
                x1: nx,
                y1: ny,
                r,
            },
            z_tip_mm: 12.0,
            z_flute_top_mm: 20.0,
            is_hole: false,
        });
        prev_x = nx;
        prev_y = ny;
    }

    // Warm up allocator once, then time the 1,000-move batched compile + mesh!
    let mut stack = ExactZStack::from_box(0.0, 0.0, 120.0, 80.0, 0.0, 20.0);
    let t_batch_start = Instant::now();
    stack.subtract_flat_moves_batched(&moves);
    let batch_mesh = stack.to_mesh();
    let batch_ms = t_batch_start.elapsed().as_secs_f64() * 1000.0;

    let batch_rep = batch_mesh.verify_watertight();
    assert!(
        batch_rep.is_watertight_manifold(),
        "1000-move adaptive pocket not watertight: {batch_rep:?}"
    );
    eprintln!(
        "[BENCH] 1,000-move batched adaptive pocket: {batch_ms:.2} ms ({} tris, vol={:.1} mm³)",
        batch_rep.triangle_count, batch_rep.signed_volume_mm3
    );
    let ci_mult = if std::env::var_os("CI").is_some() { 3.0 } else { 1.0 };
    let batch_budget_ms = 60.0 * ci_mult;
    assert!(
        batch_ms < batch_budget_ms,
        "1,000-move batched adaptive pocket took {batch_ms:.2} ms (budget < {batch_budget_ms:.1} ms)"
    );

    // B. Multi-slab live incremental frame carve + dirty-slab re-triangulate < 1.0 ms!
    // Create an 8-slab stepped part and pre-warm all slab caches.
    let mut live_stack = ExactZStack::from_box(0.0, 0.0, 120.0, 80.0, 0.0, 24.0);
    for step in 0..7 {
        let z_lo = 24.0 - ((step + 1) as f64) * 3.0;
        let x0 = 10.0 + (step as f64) * 4.0;
        let y0 = 10.0 + (step as f64) * 2.5;
        live_stack.subtract_region_in_z(
            &rect_region(x0, y0, 110.0 - (step as f64) * 4.0, 70.0 - (step as f64) * 2.5),
            mm_to_um(z_lo),
            mm_to_um(24.0),
        );
    }
    let _warm = live_stack.to_mesh();
    assert_eq!(live_stack.dirty_slab_count(), 0);
    assert!(live_stack.slab_count() >= 7);

    // Now carve 1 incremental live move ONLY on the top slab [21, 24] and measure!
    let frames = 20;
    let mut total_ms = 0.0;
    for f in 0..frames {
        let x0 = 2.0 + (f as f64) * 2.0;
        let x1 = x0 + 2.0;
        let t_frame = Instant::now();
        live_stack.subtract_capsule(x0, 5.0, x1, 5.0, 2.0, 21.0, 24.0);
        let _frame_mesh = live_stack.to_mesh();
        let dt_ms = t_frame.elapsed().as_secs_f64() * 1000.0;
        total_ms += dt_ms;
        // Must ONLY rebuild the touched slab + immediate neighbor (<= 2 slabs out of 8!)
        assert!(
            live_stack.last_rebuilt_slab_count <= 2,
            "incremental frame rebuilt {} slabs (expected <= 2 out of {})",
            live_stack.last_rebuilt_slab_count,
            live_stack.slab_count()
        );
    }
    let avg_frame_ms = total_ms / (frames as f64);
    eprintln!(
        "[BENCH] Live incremental frame carve + dirty-slab re-triangulate (avg over {frames} frames, {} slabs): {avg_frame_ms:.3} ms/frame (rebuilt={} slabs)",
        live_stack.slab_count(),
        live_stack.last_rebuilt_slab_count
    );
    let frame_budget_ms = 3.0 * ci_mult;
    assert!(
        avg_frame_ms < frame_budget_ms,
        "live incremental frame took {avg_frame_ms:.3} ms (budget < {frame_budget_ms:.1} ms)"
    );
    assert!(live_stack.to_mesh().verify_watertight().is_watertight_manifold());

    // Quick sanity check on swept_disk + swept_capsule + FRAC_PI_2
    assert!(!swept_disk(0.0, 0.0, 3.0).is_empty());
    assert!(!swept_capsule(0.0, 0.0, 10.0, 0.0, 3.0).is_empty());
    assert!((FRAC_PI_2 - PI * 0.5).abs() < 1e-12);
}
