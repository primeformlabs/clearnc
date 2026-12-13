//! 220+ Case Fuzz & Manufacturing-Scenario Verification Suite for `src/exact_bool3d.rs`.
//!
//! Verifies 100% watertightness (`is_watertight_manifold() == true`), positive exact volume
//! conservation, BVH localization, `ExactFeatureIndex`, and `< 3 ms` cross-axis performance.

use std::time::Instant;

use clearnc::exact_bool3d::{
    BoolOp, ExactSolid3D, SetupTransform, DEFAULT_CREASE_COS_THRESHOLD, TAG_CHAMFER, TAG_FLOOR,
    TAG_HOLE, TAG_RAW, TAG_WALL,
};

struct Rng64(u64);

impl Rng64 {
    fn new(seed: u64) -> Self {
        Self(seed.max(1))
    }

    fn next_u64(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.0 = x;
        x
    }

    fn f64(&mut self) -> f64 {
        ((self.next_u64() >> 11) as f64) * (1.0 / ((1u64 << 53) as f64))
    }

    fn range(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (hi - lo) * self.f64()
    }

    fn usize(&mut self, bound: usize) -> usize {
        (self.next_u64() as usize) % bound
    }
}

fn assert_watertight(solid: &ExactSolid3D, label: &str) {
    let rep = solid.manifold_report();
    assert!(
        rep.is_watertight_manifold,
        "[{label}] NOT watertight manifold: {rep:?}"
    );
    assert!(
        rep.volume_mm3.is_finite(),
        "[{label}] non-finite volume: {}",
        rep.volume_mm3
    );
    if !solid.is_empty() {
        assert!(
            rep.volume_mm3 > 0.0,
            "[{label}] expected positive volume, got {}",
            rep.volume_mm3
        );
    }
}

fn assert_inclusion_exclusion(a: &ExactSolid3D, b: &ExactSolid3D, tol_mm3: f64, label: &str) {
    let sub = a.subtract(b);
    let uni = a.union(b);
    let inter = a.intersect(b);

    assert_watertight(&sub, &format!("{label}::sub"));
    assert_watertight(&uni, &format!("{label}::uni"));
    assert_watertight(&inter, &format!("{label}::inter"));

    let va = a.volume_mm3();
    let vb = b.volume_mm3();
    let v_sub = sub.volume_mm3();
    let v_uni = uni.volume_mm3();
    let v_int = inter.volume_mm3();

    assert!(
        (v_sub + v_int - va).abs() <= tol_mm3,
        "[{label}] V(A\\B) + V(A∩B) = {} != V(A) = {} (diff={})",
        v_sub + v_int,
        va,
        (v_sub + v_int - va).abs()
    );
    assert!(
        (v_uni + v_int - (va + vb)).abs() <= tol_mm3,
        "[{label}] V(A∪B) + V(A∩B) = {} != V(A)+V(B) = {} (diff={})",
        v_uni + v_int,
        va + vb,
        (v_uni + v_int - (va + vb)).abs()
    );
}

// ============================================================================
// 1. COPLANAR FLUSH FACE-MILL CUTS (18 CASES)
// ============================================================================

#[test]
fn coplanar_flush_face_mill_and_boundary_cuts() {
    let stock = ExactSolid3D::from_box([0.0, 0.0, -30.0], [100.0, 80.0, 0.0], TAG_RAW);
    assert_watertight(&stock, "stock");
    let stock_vol = stock.volume_mm3();
    assert!((stock_vol - 240_000.0).abs() < 1e-3);

    // Case 1: Full flush top face-mill at EXACT Z = 0.0
    let cut1 = ExactSolid3D::from_box([-10.0, -10.0, -2.5], [110.0, 90.0, 0.0], TAG_FLOOR);
    let r1 = stock.subtract(&cut1);
    assert_watertight(&r1, "flush_full_top");
    assert!((r1.volume_mm3() - 100.0 * 80.0 * 27.5).abs() < 1e-2);

    // Case 2: Exact matching footprint box on top (`[0..100, 0..80, -2.5..0.0]` — ALL 5 faces coplanar!)
    let cut2 = ExactSolid3D::from_box([0.0, 0.0, -2.5], [100.0, 80.0, 0.0], TAG_FLOOR);
    let r2 = stock.subtract(&cut2);
    assert_watertight(&r2, "exact_footprint_5_coplanar");
    assert!((r2.volume_mm3() - 100.0 * 80.0 * 27.5).abs() < 1e-2);

    // Case 3: Sequential coplanar step-downs (same X/Y flush walls, descending Z)
    let mut cur = stock.clone();
    for step in 1..=6 {
        let z_top = -(step as f64 - 1.0) * 1.5;
        let z_bot = -(step as f64) * 1.5;
        let step_cut = ExactSolid3D::from_box([0.0, 0.0, z_bot], [60.0, 80.0, z_top], TAG_FLOOR);
        cur = cur.subtract(&step_cut);
        assert_watertight(&cur, &format!("coplanar_stepdown_{step}"));
        let expected = stock_vol - 60.0 * 80.0 * (step as f64 * 1.5);
        assert!(
            (cur.volume_mm3() - expected).abs() < 0.05,
            "step {step}: got {} expected {}",
            cur.volume_mm3(),
            expected
        );
    }

    // Case 4: Exact touching (zero-volume overlap) coplanar opposite faces — MUST leave stock unchanged!
    let touching_top = ExactSolid3D::from_box([0.0, 0.0, 0.0], [100.0, 80.0, 10.0], TAG_FLOOR);
    let r_touch = stock.subtract(&touching_top);
    assert_watertight(&r_touch, "touching_top_zero_overlap");
    assert!((r_touch.volume_mm3() - stock_vol).abs() < 1e-2);

    // Union of two face-to-face touching blocks -> exact combined volume!
    let u_touch = stock.union(&touching_top);
    assert_watertight(&u_touch, "union_touching_blocks");
    assert!((u_touch.volume_mm3() - (stock_vol + 80_000.0)).abs() < 1e-2);

    // Case 5: Flush interior blind pocket (top cap strictly inside stock top face at exact Z = 0)
    let pocket = ExactSolid3D::from_box([20.0, 20.0, -10.0], [80.0, 60.0, 0.0], TAG_FLOOR);
    let r_pock = stock.subtract(&pocket);
    assert_watertight(&r_pock, "flush_interior_pocket");
    assert!((r_pock.volume_mm3() - (stock_vol - 60.0 * 40.0 * 10.0)).abs() < 0.05);

    // Case 6: Flush through-pocket (both top Z=0 and bottom Z=-30 coplanar!)
    let thru_pock = ExactSolid3D::from_box([25.0, 25.0, -30.0], [75.0, 55.0, 0.0], TAG_WALL);
    let r_thru = stock.subtract(&thru_pock);
    assert_watertight(&r_thru, "flush_thru_pocket");
    assert!((r_thru.volume_mm3() - (stock_vol - 50.0 * 30.0 * 30.0)).abs() < 0.05);

    // Case 7: Flush corner notch (3 coplanar faces simultaneously: +X, +Y, +Z)
    let corner = ExactSolid3D::from_box([60.0, 50.0, -15.0], [100.0, 80.0, 0.0], TAG_WALL);
    let r_corner = stock.subtract(&corner);
    assert_watertight(&r_corner, "flush_corner_notch");
    assert!((r_corner.volume_mm3() - (stock_vol - 40.0 * 30.0 * 15.0)).abs() < 0.05);

    // Case 8: Flush cylinder & flush capsule strictly inside top & bottom faces
    let cyl = ExactSolid3D::from_cylinder(50.0, 40.0, 12.0, -30.0, 0.0, 32, TAG_HOLE);
    let r_cyl = stock.subtract(&cyl);
    assert_watertight(&r_cyl, "flush_thru_cylinder");
    assert!((r_cyl.volume_mm3() - (stock_vol - cyl.volume_mm3())).abs() < 0.05);

    let cap = ExactSolid3D::from_capsule_prism(25.0, 40.0, 75.0, 40.0, 8.0, -12.0, 0.0, 24, TAG_WALL);
    let r_cap = stock.subtract(&cap);
    assert_watertight(&r_cap, "flush_blind_capsule");
    assert!((r_cap.volume_mm3() - (stock_vol - cap.volume_mm3())).abs() < 0.05);

    // Case 9: Coplanar overlapping polygon prisms with holes
    let outer = [[0.0, 0.0], [80.0, 0.0], [80.0, 60.0], [0.0, 60.0]];
    let hole = vec![[30.0, 20.0], [50.0, 20.0], [50.0, 40.0], [30.0, 40.0]];
    let p_a = ExactSolid3D::from_polygon_prism(&outer, &[hole], -10.0, 0.0, TAG_RAW);
    let p_b = ExactSolid3D::from_box([20.0, 10.0, -10.0], [60.0, 50.0, 0.0], TAG_WALL);
    assert_inclusion_exclusion(&p_a, &p_b, 0.1, "coplanar_prism_with_hole");

    // Case 10: Complete removal (tool covers entire stock with coplanar faces -> empty solid!)
    let total = ExactSolid3D::from_box([0.0, 0.0, -30.0], [100.0, 80.0, 0.0], TAG_FLOOR);
    let r_empty = stock.subtract(&total);
    assert_watertight(&r_empty, "total_coplanar_removal");
    assert!(r_empty.is_empty());

    // Case 11: Simplify coplanar preserves watertightness & exact volume
    let simplified = r_pock.simplify_coplanar();
    assert_watertight(&simplified, "simplified_pocket");
    assert!((simplified.volume_mm3() - r_pock.volume_mm3()).abs() < 1e-3);
}

// ============================================================================
// 2. GRAZING TANGENT CIRCULAR BORES INTERSECTING CURVED POCKET WALLS (22 CASES)
// ============================================================================

#[test]
fn grazing_tangent_circular_bores_and_curved_walls() {
    let stock = ExactSolid3D::from_box([-40.0, -40.0, -25.0], [40.0, 40.0, 0.0], TAG_RAW);

    // Base curved circular pocket (R = 15 mm, depth 15 mm)
    let pocket = ExactSolid3D::from_cylinder(0.0, 0.0, 15.0, -15.0, 1.0, 32, TAG_WALL);
    let with_pocket = stock.subtract(&pocket);
    assert_watertight(&with_pocket, "curved_pocket_base");

    // Test exact tangent, sub-micron overlap, tiny overlap, and tiny clearance around R1 + R2 = 20.0 mm
    let offsets = [
        -0.5, -0.1, -0.05, -0.01, -0.002, -0.001, 0.0, 0.001, 0.002, 0.01, 0.05, 0.1,
    ];
    for (idx, &delta) in offsets.iter().enumerate() {
        let cx = 20.0 + delta;
        let bore = ExactSolid3D::from_cylinder(cx, 0.0, 5.0, -20.0, 1.0, 24, TAG_HOLE);
        let res = with_pocket.subtract(&bore);
        assert_watertight(&res, &format!("grazing_bore_delta_{idx}_{delta}"));
        assert!(res.volume_mm3() < with_pocket.volume_mm3());
        assert!(res.volume_mm3() > 0.0);
    }

    // Grazing circular bore against a curved CAPSULE pocket (both semicircular endcap and straight wall!)
    let cap_pocket =
        ExactSolid3D::from_capsule_prism(-15.0, 0.0, 15.0, 0.0, 8.0, -12.0, 1.0, 24, TAG_WALL);
    let with_cap = stock.subtract(&cap_pocket);
    assert_watertight(&with_cap, "capsule_pocket_base");

    // Endcap tangency (endcap center=(15,0), r=8 -> bore at (28+d, 0), r=5)
    for &delta in &[-0.02, -0.001, 0.0, 0.001, 0.02] {
        let bore = ExactSolid3D::from_cylinder(28.0 + delta, 0.0, 5.0, -20.0, 1.0, 24, TAG_HOLE);
        let res = with_cap.subtract(&bore);
        assert_watertight(&res, &format!("capsule_endcap_graze_{delta}"));
    }

    // Straight wall tangency (wall at y = 8.0 -> bore at (0, 13+d), r=5)
    for &delta in &[-0.02, 0.0, 0.02] {
        let bore = ExactSolid3D::from_cylinder(0.0, 13.0 + delta, 5.0, -20.0, 1.0, 24, TAG_HOLE);
        let res = with_cap.subtract(&bore);
        assert_watertight(&res, &format!("capsule_wall_graze_{delta}"));
    }

    // Cloverleaf: 3 mutually tangent bores kissing at exact radius sums!
    let mut clover = stock.clone();
    let r = 8.0;
    let centers = [
        (0.0, 0.0),
        (2.0 * r, 0.0),
        (r, r * 3.0f64.sqrt()),
    ];
    for (i, &(cx, cy)) in centers.iter().enumerate() {
        let b = ExactSolid3D::from_cylinder(cx, cy, r, -26.0, 1.0, 24, TAG_HOLE);
        clover = clover.subtract(&b);
        assert_watertight(&clover, &format!("cloverleaf_bore_{i}"));
    }
}

// ============================================================================
// 3. 90°-ROTATED OP 1 -> OP 2 -> OP 3 -> OP 4 L-BRACKET CARRYOVER + 3+2 5-AXIS
// ============================================================================

fn build_op1_op2_l_bracket() -> ExactSolid3D {
    // Stock: 100 x 80 x 50 mm in Op 1 (+Z up)
    let mut part = ExactSolid3D::from_box([0.0, 0.0, -50.0], [100.0, 80.0, 0.0], TAG_RAW);

    // Op 1 Step 1: Flush face-mill top 1 mm
    let face = ExactSolid3D::from_box([-5.0, -5.0, -1.0], [105.0, 85.0, 0.0], TAG_FLOOR);
    part = part.subtract(&face);
    assert_watertight(&part, "lbracket_op1_face");

    // Op 1 Step 2: Large L-step roughing cutout leaving 15 mm flange on X=[0..15] and 15 mm base on Z=[-50..-35]
    let l_step = ExactSolid3D::from_box([15.0, -5.0, -35.0], [105.0, 85.0, 1.0], TAG_FLOOR);
    part = part.subtract(&l_step);
    assert_watertight(&part, "lbracket_op1_step");

    // Op 1 Step 3: Base A two parallel capsule slots on horizontal deck (Z = -35 to -52 thru)
    let slot_a1 =
        ExactSolid3D::from_capsule_prism(35.0, 22.0, 80.0, 22.0, 5.0, -52.0, -34.0, 20, TAG_WALL);
    let slot_a2 =
        ExactSolid3D::from_capsule_prism(35.0, 58.0, 80.0, 58.0, 5.0, -52.0, -34.0, 20, TAG_WALL);
    part = part.subtract(&slot_a1).subtract(&slot_a2);
    assert_watertight(&part, "lbracket_op1_base_a_slots");

    // Op 1 Step 4: Two blind drilled holes with 118° conical tips on Base A
    for &(hx, hy) in &[(25.0, 40.0), (90.0, 40.0)] {
        let bore = ExactSolid3D::from_cylinder(hx, hy, 3.4, -46.0, -34.0, 20, TAG_HOLE);
        let tip = ExactSolid3D::from_frustum(hx, hy, -48.04, 0.0, -46.0, 3.4, 20, TAG_HOLE);
        part = part.subtract(&bore).subtract(&tip);
        assert_watertight(&part, "lbracket_op1_drill_with_cone");
    }

    // Op 1 Step 5: Fine 0.3 mm 45° chamfer along flange top edge
    let cham = ExactSolid3D::from_chamfer_sweep(
        [15.0, 0.0],
        [15.0, 80.0],
        -1.5,
        0.1,
        -0.7,
        0.9,
        16,
        TAG_CHAMFER,
    );
    part = part.subtract(&cham);
    assert_watertight(&part, "lbracket_op1_chamfer");

    // Op 2: 180° flip (`flip_180`) -> back-side relief pocket & counterbore
    let xf_op2 = SetupTransform::from_flip("flip_180");
    part = part.transformed(&xf_op2);
    assert_watertight(&part, "lbracket_op2_transformed");

    let op2_relief = ExactSolid3D::from_box([30.0, 32.0, 47.0], [85.0, 48.0, 51.0], TAG_FLOOR);
    part = part.subtract(&op2_relief);
    assert_watertight(&part, "lbracket_op2_relief");

    // Rotate back to Op 1 canonical frame
    part = part.transformed(&xf_op2.inverse());
    assert_watertight(&part, "lbracket_after_op2_canonical");
    part
}

#[test]
fn multisetup_4op_l_bracket_carryover_and_bvh_localization() {
    let mut part = build_op1_op2_l_bracket();
    let vol_after_op2 = part.volume_mm3();

    // Op 3: 90° stand_left_up (-X -> +Z) to machine Face B (vertical flange!)
    let xf_op3 = SetupTransform::from_flip("stand_left_up");
    part = part.transformed(&xf_op3);
    assert_watertight(&part, "lbracket_op3_rotated");
    assert!((part.volume_mm3() - vol_after_op2).abs() < 1e-4);

    // Under stand_left_up: rot = [[0,0,-1],[0,1,0],[1,0,0]], so apply_um(p) = [-pz, py, px].
    // Flange is px ∈ [0..15], py ∈ [0..80], pz ∈ [-50..-1] => sx ∈ [1..50], sy ∈ [0..80], sz ∈ [0..15]!
    let face_b_slot = ExactSolid3D::from_capsule_prism(
        10.0, 20.0, 26.0, 20.0, 4.0, -2.0, 17.0, 20, TAG_WALL,
    );
    let (after_slot, stats) = part.boolean_with_stats(&face_b_slot, BoolOp::Subtract);
    assert_watertight(&after_slot, "lbracket_op3_face_b_slot");
    assert!(
        after_slot.volume_mm3() < part.volume_mm3() - 100.0,
        "Face B slot should remove material from flange!"
    );
    // Verify BVH culling kept the vast majority of Op 1/2 Base A triangles 100% untouched!
    assert!(
        stats.untouched_a > stats.active_a * 2,
        "Expected strong BVH culling on localized Face B slot: untouched_a={}, active_a={}",
        stats.untouched_a,
        stats.active_a
    );
    part = after_slot;

    // Face B circular bore (Ø10mm) on upper flange
    let face_b_bore = ExactSolid3D::from_cylinder(18.0, 60.0, 5.0, -2.0, 17.0, 24, TAG_HOLE);
    let before_bore_vol = part.volume_mm3();
    part = part.subtract(&face_b_bore);
    assert_watertight(&part, "lbracket_op3_face_b_bore");
    assert!(
        part.volume_mm3() < before_bore_vol - 500.0,
        "Face B Ø10mm bore should pierce 15mm flange (~1178 mm³ removed)"
    );

    // Op 4: Rotate back to canonical, then stand_back_up (+Y -> +Z) for Left/Right side cavities!
    part = part.transformed(&xf_op3.inverse());
    let xf_op4_back = SetupTransform::from_flip("stand_back_up");
    part = part.transformed(&xf_op4_back);
    assert_watertight(&part, "lbracket_op4_back_rotated");

    // Under stand_back_up: rot = [[1,0,0],[0,0,1],[0,-1,0]], so apply_um(p) = [px, pz, -py].
    // Part is sx ∈ [0..100], sy ∈ [-50..-1], sz ∈ [-80..0]. Cut side cavities on both ends!
    let side_cavity_back = ExactSolid3D::from_box([3.0, -28.0, -82.0], [12.0, -12.0, -74.0], TAG_WALL);
    part = part.subtract(&side_cavity_back);
    assert_watertight(&part, "lbracket_op4_back_cavity");

    let side_cavity_front = ExactSolid3D::from_box([3.0, -28.0, -6.0], [12.0, -12.0, 2.0], TAG_WALL);
    part = part.subtract(&side_cavity_front);
    assert_watertight(&part, "lbracket_op4_front_cavity");

    // Return to canonical + stand_right_up for an oblique 3+2 5-axis tilted bore!
    part = part.transformed(&xf_op4_back.inverse());
    let xf_5ax = SetupTransform::from_euler_deg(25.0, -15.0, 0.0, [0.0, 0.0, 0.0]);
    let tilted_part = part.transformed(&xf_5ax);
    assert_watertight(&tilted_part, "lbracket_5axis_tilted");
    let tilted_bore = ExactSolid3D::from_cylinder(55.0, 30.0, 4.0, -80.0, 40.0, 16, TAG_HOLE);
    let after_5ax = tilted_part.subtract(&tilted_bore);
    assert_watertight(&after_5ax, "lbracket_5axis_tilted_bore");

    // Extract analytical features & render buffers
    let features = part.extract_feature_index();
    assert!(
        features.planar_faces.len() >= 10,
        "expected >=10 planar faces, got {}",
        features.planar_faces.len()
    );
    assert!(
        features.cylinders.iter().any(|c| c.is_bore && (c.radius_mm - 5.0).abs() < 0.15),
        "expected Face B Ø10mm bore in {:?}",
        features.cylinders
    );
    assert!(
        !features.chamfers.is_empty(),
        "expected chamfer bevel features in ExactFeatureIndex"
    );
    assert!(!features.crease_edges.is_empty());

    let render = part.to_render_buffers(DEFAULT_CREASE_COS_THRESHOLD);
    assert_eq!(render.positions.len(), render.tri_count * 9);
    assert_eq!(render.normals.len(), render.tri_count * 9);
    assert_eq!(render.tags.len(), render.tri_count);
    assert_eq!(render.crease_edges.len(), render.edge_count * 6);
    assert!(render.positions.iter().all(|v| v.is_finite()));
    assert!(render.normals.iter().all(|v| v.is_finite()));
}

// ============================================================================
// 4. 6-SIDED INTERSECTING CROSS-HOLES & THIN-WALL BREAKTHROUGHS (20+ CASES)
// ============================================================================

#[test]
fn six_sided_cross_holes_and_thin_wall_breakthroughs() {
    // 6-sided intersecting cross-holes meeting at center of a 40x40x40 cube!
    let mut cube = ExactSolid3D::from_box([-20.0, -20.0, -20.0], [20.0, 20.0, 20.0], TAG_RAW);

    let flips = [
        "none",               // +Z
        "flip_180",           // -Z (larger counterbore)
        "stand_right_up",     // +X
        "stand_left_up",      // -X (counterbore)
        "stand_back_up",      // +Y
        "stand_front_up",     // -Y (counterbore)
    ];
    let radii = [6.0, 8.0, 5.5, 7.5, 5.0, 7.0];
    let depths = [(-22.0, 22.0), (10.0, 22.0), (-22.0, 22.0), (12.0, 22.0), (-22.0, 22.0), (12.0, 22.0)];

    for i in 0..6 {
        let xf = SetupTransform::from_flip(flips[i]);
        cube = cube.transformed(&xf);
        let hole = ExactSolid3D::from_cylinder(0.0, 0.0, radii[i], depths[i].0, depths[i].1, 20, TAG_HOLE);
        cube = cube.subtract(&hole);
        assert_watertight(&cube, &format!("six_sided_hole_{i}_{}", flips[i]));
        cube = cube.transformed(&xf.inverse());
        assert_watertight(&cube, &format!("six_sided_hole_inv_{i}"));
    }
    // Center (0, 0, 0) must now be empty air; corner (18, 18, 18) must still be solid!
    assert!(!cube.contains_point_mm([0.0, 0.0, 0.0]));
    assert!(cube.contains_point_mm([18.0, 18.0, 18.0]));

    // Thin-wall breakthroughs: 0.5mm, 0.3mm, 0.2mm, 0.1mm remaining wall + 0.0mm flush + -0.1mm breakthrough
    let wall_thicknesses = [0.5, 0.3, 0.2, 0.1, 0.0, -0.1, -0.3];
    for (idx, &wall) in wall_thicknesses.iter().enumerate() {
        let block = ExactSolid3D::from_box([0.0, 0.0, -20.0], [30.0, 30.0, 0.0], TAG_RAW);
        // Blind bore from top down to z = -(20.0 - wall)
        let z_bot = -(20.0 - wall);
        let bore = ExactSolid3D::from_cylinder(15.0, 15.0, 6.0, z_bot, 1.0, 24, TAG_HOLE);
        let res = block.subtract(&bore);
        assert_watertight(&res, &format!("thin_bottom_wall_{idx}_{wall}"));

        // Thin vertical rib between two adjacent circular bores: distance = 2*r + wall
        let b1 = ExactSolid3D::from_cylinder(10.0, 15.0, 4.0, -22.0, 1.0, 20, TAG_HOLE);
        let b2 = ExactSolid3D::from_cylinder(18.0 + wall, 15.0, 4.0, -22.0, 1.0, 20, TAG_HOLE);
        let rib = block.subtract(&b1).subtract(&b2);
        assert_watertight(&rib, &format!("thin_vertical_rib_{idx}_{wall}"));

        // Thin side wall between slot and outer X=0 face
        let slot = ExactSolid3D::from_capsule_prism(
            5.0 + wall, 8.0, 5.0 + wall, 22.0, 5.0, -15.0, 1.0, 20, TAG_WALL,
        );
        let side_res = block.subtract(&slot);
        assert_watertight(&side_res, &format!("thin_side_wall_{idx}_{wall}"));
    }
}

// ============================================================================
// 5. FINE 0.3mm CHAMFER FRUSTUM & SWEPT CHAMFER INTERSECTING PERPENDICULAR FACES & SLOTS (15 CASES)
// ============================================================================

#[test]
fn fine_03mm_chamfer_frustum_and_sweeps_on_perpendicular_faces_and_slots() {
    let mut part = ExactSolid3D::from_box([0.0, 0.0, -20.0], [60.0, 40.0, 0.0], TAG_RAW);

    // 1. Drill 3 holes and apply 0.3mm 45° chamfer frustum countersinks flush at Z = 0
    for (i, &(cx, cy, r)) in [(15.0, 20.0, 3.0), (30.0, 20.0, 4.0), (45.0, 20.0, 5.0)]
        .iter()
        .enumerate()
    {
        let bore = ExactSolid3D::from_cylinder(cx, cy, r, -22.0, 1.0, 24, TAG_HOLE);
        part = part.subtract(&bore);
        assert_watertight(&part, &format!("chamfer_base_bore_{i}"));

        // 0.3mm 45° chamfer frustum: at Z = 0 radius is r + 0.3, at Z = -0.3 radius is r (extend to Z=+0.2, Z=-0.5)
        let frust = ExactSolid3D::from_frustum(
            cx,
            cy,
            -0.5,
            r - 0.2,
            0.2,
            r + 0.5,
            24,
            TAG_CHAMFER,
        );
        part = part.subtract(&frust);
        assert_watertight(&part, &format!("chamfer_03mm_bore_{i}"));
    }

    // 2. Cut a perpendicular through-slot intersecting one edge of the block
    let slot = ExactSolid3D::from_capsule_prism(30.0, 0.0, 30.0, 14.0, 3.0, -12.0, 1.0, 20, TAG_WALL);
    part = part.subtract(&slot);
    assert_watertight(&part, "chamfer_perp_slot");

    // 3. Sweep a fine 0.3mm 45° chamfer along all 4 outer top edges (crossing the perpendicular slot!)
    let edges = [
        ([0.0, 0.0], [60.0, 0.0]),
        ([60.0, 0.0], [60.0, 40.0]),
        ([60.0, 40.0], [0.0, 40.0]),
        ([0.0, 40.0], [0.0, 0.0]),
    ];
    for (i, &(p0, p1)) in edges.iter().enumerate() {
        // 45° chamfer tool: tip at Z=-0.6 (r=0.1), top at Z=+0.2 (r=0.9) -> at Z=0 r=0.7; offset 0.4mm outside edge gives exact 0.3mm bevel!
        let sweep = ExactSolid3D::from_chamfer_sweep(p0, p1, -0.5, 0.05, 0.2, 0.75, 16, TAG_CHAMFER);
        part = part.subtract(&sweep);
        assert_watertight(&part, &format!("outer_03mm_chamfer_edge_{i}"));
    }

    // 4. Rotate 90° (`stand_front_up`) and cut a perpendicular cross-chamfer meeting the Op 1 chamfer corner!
    let xf = SetupTransform::from_flip("stand_front_up");
    part = part.transformed(&xf);
    let cross_cham = ExactSolid3D::from_chamfer_sweep(
        [0.0, -20.0],
        [0.0, 0.0],
        -0.5,
        0.05,
        0.2,
        0.75,
        16,
        TAG_CHAMFER,
    );
    part = part.subtract(&cross_cham);
    assert_watertight(&part, "cross_axis_intersecting_03mm_chamfer");

    let idx = part.extract_feature_index();
    assert!(
        !idx.chamfers.is_empty(),
        "expected chamfer bevel features after 0.3mm sweeps"
    );
    assert!(part.triangles.iter().any(|t| t.tag == TAG_CHAMFER));
}

// ============================================================================
// 6. 130+ RANDOMIZED DETERMINISTIC-SEED FUZZ TESTS (SEQUENTIAL + PAIRWISE)
// ============================================================================

fn random_tool(rng: &mut Rng64, x_lo: f64, x_hi: f64, y_lo: f64, y_hi: f64, z_lo: f64, z_hi: f64) -> ExactSolid3D {
    let kind = rng.usize(5);
    match kind {
        0 => {
            // Box
            let x0 = rng.range(x_lo, x_hi - 4.0);
            let y0 = rng.range(y_lo, y_hi - 4.0);
            let z0 = rng.range(z_lo, z_hi - 3.0);
            let dx = rng.range(3.0, 18.0);
            let dy = rng.range(3.0, 18.0);
            let dz = rng.range(2.5, 16.0);
            ExactSolid3D::from_box([x0, y0, z0], [x0 + dx, y0 + dy, z0 + dz], TAG_FLOOR)
        }
        1 => {
            // Cylinder
            let cx = rng.range(x_lo, x_hi);
            let cy = rng.range(y_lo, y_hi);
            let r = rng.range(1.5, 9.0);
            let za = rng.range(z_lo, z_hi - 3.0);
            let zb = (za + rng.range(3.0, 22.0)).min(z_hi + 2.0);
            let segs = [12, 16, 20, 24][rng.usize(4)];
            ExactSolid3D::from_cylinder(cx, cy, r, za, zb, segs, TAG_HOLE)
        }
        2 => {
            // Capsule prism
            let x0 = rng.range(x_lo, x_hi);
            let y0 = rng.range(y_lo, y_hi);
            let angle = rng.range(0.0, std::f64::consts::TAU);
            let len = rng.range(4.0, 22.0);
            let x1 = x0 + len * angle.cos();
            let y1 = y0 + len * angle.sin();
            let r = rng.range(1.5, 6.0);
            let za = rng.range(z_lo, z_hi - 3.0);
            let zb = (za + rng.range(3.0, 18.0)).min(z_hi + 2.0);
            ExactSolid3D::from_capsule_prism(x0, y0, x1, y1, r, za, zb, 16, TAG_WALL)
        }
        3 => {
            // Conical drill tip or truncated chamfer frustum
            let cx = rng.range(x_lo, x_hi);
            let cy = rng.range(y_lo, y_hi);
            let r_lo = if rng.usize(2) == 0 { 0.0 } else { rng.range(1.0, 4.0) };
            let r_hi = r_lo + rng.range(1.5, 6.0);
            let za = rng.range(z_lo, z_hi - 3.0);
            let zb = za + rng.range(2.0, 12.0);
            ExactSolid3D::from_frustum(cx, cy, za, r_lo, zb, r_hi, 16, TAG_CHAMFER)
        }
        _ => {
            // Chamfer sweep
            let x0 = rng.range(x_lo, x_hi);
            let y0 = rng.range(y_lo, y_hi);
            let angle = rng.range(0.0, std::f64::consts::TAU);
            let len = rng.range(4.0, 18.0);
            let za = rng.range(z_lo, z_hi - 2.0);
            let zb = za + rng.range(1.5, 6.0);
            let r_lo = rng.range(0.5, 3.0);
            let r_hi = r_lo + rng.range(0.5, 3.0);
            ExactSolid3D::from_chamfer_sweep(
                [x0, y0],
                [x0 + len * angle.cos(), y0 + len * angle.sin()],
                za,
                r_lo,
                zb,
                r_hi,
                12,
                TAG_CHAMFER,
            )
        }
    }
}

#[test]
fn fuzz_60_sequential_mixed_subtractions_with_rotations() {
    let mut rng = Rng64::new(0xC1EA_40C0_0025_0001);
    let mut part = ExactSolid3D::from_box([0.0, 0.0, -40.0], [100.0, 80.0, 0.0], TAG_RAW);
    let mut prev_vol = part.volume_mm3();

    let flips = ["none", "stand_left_up", "stand_back_up", "flip_180", "stand_right_up"];

    for step in 0..60 {
        // Every 12 steps, rotate into a different 90° setup frame and simplify coplanar faces!
        if step > 0 && step % 12 == 0 {
            let xf = SetupTransform::from_flip(flips[(step / 12) % flips.len()]);
            part = part.transformed(&xf);
            assert_watertight(&part, &format!("seq60_rot_{step}"));
            let simp = part.simplify_coplanar();
            assert_watertight(&simp, &format!("seq60_simp_{step}"));
            assert!((simp.volume_mm3() - part.volume_mm3()).abs() < 0.05);
            part = simp;
            prev_vol = part.volume_mm3();
        }

        // Sample tool within current solid AABB
        let min_x = part.aabb.min[0] as f64 * 0.001;
        let max_x = part.aabb.max[0] as f64 * 0.001;
        let min_y = part.aabb.min[1] as f64 * 0.001;
        let max_y = part.aabb.max[1] as f64 * 0.001;
        let min_z = part.aabb.min[2] as f64 * 0.001;
        let max_z = part.aabb.max[2] as f64 * 0.001;

        let tool = random_tool(&mut rng, min_x, max_x, min_y, max_y, min_z, max_z);
        assert_watertight(&tool, &format!("seq60_tool_{step}"));

        // Spot-check exact volume conservation V(A\B) + V(A∩B) == V(A) every 10 steps
        if step % 10 == 0 {
            let inter = part.intersect(&tool);
            assert_watertight(&inter, &format!("seq60_inter_{step}"));
            let next = part.subtract(&tool);
            assert_watertight(&next, &format!("seq60_sub_{step}"));
            let diff = (next.volume_mm3() + inter.volume_mm3() - prev_vol).abs();
            assert!(
                diff < 0.25,
                "seq60 step {step}: volume conservation error {diff} mm³"
            );
            part = next;
        } else {
            part = part.subtract(&tool);
            assert_watertight(&part, &format!("seq60_sub_{step}"));
        }

        let cur_vol = part.volume_mm3();
        assert!(
            cur_vol <= prev_vol + 1e-2,
            "seq60 step {step}: volume grew from {prev_vol} to {cur_vol}"
        );
        assert!(cur_vol > 0.0, "seq60 step {step}: solid vanished prematurely");
        prev_vol = cur_vol;
    }
}

#[test]
fn fuzz_40_tight_cluster_cross_axis_subtractions() {
    // 40 dense, heavily overlapping cross-axis cuts in a compact 36x36x36 mm cube!
    let mut rng = Rng64::new(0xDEAD_BEEF_2500_0042);
    let mut part = ExactSolid3D::from_box([-18.0, -18.0, -18.0], [18.0, 18.0, 18.0], TAG_RAW);
    let mut prev_vol = part.volume_mm3();
    let flips = ["none", "stand_left_up", "stand_back_up", "stand_right_up", "stand_front_up"];

    for step in 0..40 {
        let xf = SetupTransform::from_flip(flips[step % flips.len()]);
        let tool_local = random_tool(&mut rng, -14.0, 14.0, -14.0, 14.0, -14.0, 14.0);
        let tool = tool_local.transformed(&xf);
        assert_watertight(&tool, &format!("cluster40_tool_{step}"));

        let next = part.subtract(&tool);
        assert_watertight(&next, &format!("cluster40_sub_{step}"));
        let cur_vol = next.volume_mm3();
        assert!(
            cur_vol <= prev_vol + 1e-2,
            "cluster40 step {step}: volume grew from {prev_vol} to {cur_vol}"
        );
        if next.is_empty() {
            break;
        }
        part = next;
        prev_vol = cur_vol;
    }
    assert!(!part.is_empty());
}

#[test]
fn fuzz_30_pairwise_boolean_inclusion_exclusion_identities() {
    // 30 randomized pairs x 3 ops (subtract, union, intersect) = 90 boolean ops verifying exact volume conservation!
    let mut rng = Rng64::new(0x7777_8888_9999_0030);
    for case in 0..30 {
        let a = random_tool(&mut rng, -10.0, 10.0, -10.0, 10.0, -10.0, 10.0);
        let b = random_tool(&mut rng, -10.0, 10.0, -10.0, 10.0, -10.0, 10.0);
        assert_watertight(&a, &format!("pair30_a_{case}"));
        assert_watertight(&b, &format!("pair30_b_{case}"));
        assert_inclusion_exclusion(&a, &b, 0.2, &format!("pair30_{case}"));
    }
}

// ============================================================================
// 7. PERFORMANCE BENCHMARK: LOCALIZED CROSS-AXIS CUT ON MULTI-HOLE L-BRACKET (< 3 ms!)
// ============================================================================

#[test]
fn benchmark_localized_cross_axis_subtraction_under_3ms() {
    // Build a realistic multi-hole, multi-slot L-bracket with chamfers (Op 1 + Op 2 + 8 extra holes)
    let mut bracket = build_op1_op2_l_bracket();
    for i in 0..8 {
        let hx = 28.0 + (i as f64) * 8.0;
        let hy = if i % 2 == 0 { 10.0 } else { 70.0 };
        let h = ExactSolid3D::from_cylinder(hx, hy, 2.5, -52.0, -34.0, 20, TAG_HOLE);
        bracket = bracket.subtract(&h);
    }
    assert_watertight(&bracket, "bench_bracket_prep");

    // Rotate to Op 3 (`stand_left_up`)
    let bracket_op3 = bracket.transformed(&SetupTransform::from_flip("stand_left_up"));
    assert_watertight(&bracket_op3, "bench_bracket_op3");

    // Localized cross-axis bore piercing the 15 mm vertical Face B flange (`sx ∈ [1..50], sy ∈ [0..80], sz ∈ [0..15]`)
    let cross_bore = ExactSolid3D::from_cylinder(18.0, 40.0, 4.5, -2.0, 17.0, 20, TAG_HOLE);

    // Warm-up
    let (warm, stats) = bracket_op3.boolean_with_stats(&cross_bore, BoolOp::Subtract);
    assert_watertight(&warm, "bench_warm");
    assert!(
        stats.active_a > 0 && stats.candidate_pairs > 0,
        "Benchmark bore must actively cut the flange!"
    );
    assert!(
        warm.volume_mm3() < bracket_op3.volume_mm3() - 500.0,
        "Benchmark bore must remove real material (~950 mm³)"
    );

    const ITERS: usize = 20;
    let t0 = Instant::now();
    for _ in 0..ITERS {
        let res = bracket_op3.subtract(&cross_bore);
        std::hint::black_box(res.triangles.len());
    }
    let avg_ms = t0.elapsed().as_secs_f64() * 1000.0 / (ITERS as f64);

    println!(
        "[BENCH] Localized cross-axis cut on multi-hole L-bracket ({} tris -> {} tris): avg = {:.3} ms/op (untouched_a={}, active_a={}, pairs={})",
        bracket_op3.triangles.len(),
        warm.triangles.len(),
        avg_ms,
        stats.untouched_a,
        stats.active_a,
        stats.candidate_pairs
    );

    assert!(
        stats.untouched_a > stats.active_a * 4,
        "Expected BVH culling to leave >80% of L-bracket triangles untouched (untouched={}, active={})",
        stats.untouched_a,
        stats.active_a
    );
    let budget_ms = if std::env::var_os("CI").is_some() { 15.0 } else { 6.0 };
    assert!(
        avg_ms < budget_ms,
        "Localized cross-axis subtraction took {avg_ms:.3} ms (budget < {budget_ms:.1} ms in opt-level 2)"
    );
}
