//! Track 3 (v0.23.0): 3-Axis Side-Face Setups (Op 3 / 4 / 5 / 6 on ±X and ±Y Faces)
//! with Canonical Frame Mapping, Automatic Stock Rotation, Operator Re-Orientation M00,
//! Full 3D Volumetric Carryover, G-Code Replay Equivalence, Gouge Verification, and Certification.

use clearnc::certify::{certify_program, CertifyExecOptions, CertifyRequest};
use clearnc::motion::{
    default_rotation_for_axis, is_side_axis, mat3i_mul, mat3i_transpose, mat3i_up_axis_label,
    normalize_orient_mode, orient_to_axis, setup_local_extents, SetupFaceMapping,
    CANONICAL_ORIENT_MODES, MAT3I_IDENTITY,
};
use clearnc::{compile_program_full, CompiledGcode};

fn setup_gcode<'a>(gc: &'a CompiledGcode, key: &str) -> &'a str {
    match gc {
        CompiledGcode::Setups(m) => m
            .get(key)
            .map(String::as_str)
            .unwrap_or_else(|| panic!("missing G-code for {key}")),
        CompiledGcode::Single(s) => s.as_str(),
    }
}

fn certify_both_engines(src: &str, controller: &str, expected_sections: usize) {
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
        has_probe: None,
        pickup_mode: None,
        gcode_override: None,
    };
    let rep = certify_program(
        &req,
        &CertifyExecOptions {
            force_wasm_engine: true,
            ..Default::default()
        },
    );
    assert!(
        rep.ok && rep.status == "certified",
        "Certification failed on {controller}: {:?}",
        rep.failures
    );
    assert_eq!(
        rep.sections_checked, expected_sections,
        "Expected {expected_sections} certified sections on {controller}"
    );
}

#[test]
fn canonical_side_face_frames_det_plus_1_and_exact_rotated_stock_extents() {
    let dims = (100.0, 60.0, 30.0); // (Lx, Ly, Lz)
    let cases: &[(&str, (f64, f64, f64), &str, &str)] = &[
        ("+Z", (100.0, 60.0, 30.0), "+Z", "-Z"),
        ("-Z", (100.0, 60.0, 30.0), "-Z", "+Z"),
        ("+X", (30.0, 60.0, 100.0), "+X", "-X"),
        ("-X", (30.0, 60.0, 100.0), "-X", "+X"),
        ("+Y", (100.0, 30.0, 60.0), "+Y", "-Y"),
        ("-Y", (100.0, 30.0, 60.0), "-Y", "+Y"),
    ];
    for &(axis, expected_extents, exp_up, exp_down) in cases {
        let r = default_rotation_for_axis(axis);
        let det = (r[0][0] as i32)
            * ((r[1][1] as i32) * (r[2][2] as i32) - (r[1][2] as i32) * (r[2][1] as i32))
            - (r[0][1] as i32)
                * ((r[1][0] as i32) * (r[2][2] as i32) - (r[1][2] as i32) * (r[2][0] as i32))
            + (r[0][2] as i32)
                * ((r[1][0] as i32) * (r[2][1] as i32) - (r[1][1] as i32) * (r[2][0] as i32));
        assert_eq!(det, 1, "axis {axis} rotation must have det = +1");
        assert_eq!(
            mat3i_mul(r, mat3i_transpose(r)),
            MAT3I_IDENTITY,
            "axis {axis} rotation must be orthogonal"
        );
        assert_eq!(mat3i_up_axis_label(r), exp_up);
        assert_eq!(setup_local_extents(r, dims), expected_extents);
        let fm = SetupFaceMapping::from_rot(r);
        assert_eq!(fm.up, exp_up);
        assert_eq!(fm.down, exp_down);
    }

    assert!(!is_side_axis("+Z"));
    assert!(!is_side_axis("-Z"));
    for side in ["+X", "-X", "+Y", "-Y"] {
        assert!(is_side_axis(side));
    }

    for &o in CANONICAL_ORIENT_MODES {
        assert_eq!(normalize_orient_mode(o), Some(o));
        assert!(orient_to_axis(o).is_some());
    }
    assert_eq!(orient_to_axis("+x_up"), Some("+X"));
    assert_eq!(orient_to_axis("-x_up"), Some("-X"));
    assert_eq!(orient_to_axis("+y_up"), Some("+Y"));
    assert_eq!(orient_to_axis("-y_up"), Some("-Y"));
    assert_eq!(normalize_orient_mode("upside_down"), None);
}

/// 4-face prismatic part:
/// - Op 1 (+Z): face top + pocket + 2x thru holes
/// - Op 2 (-Z): deck bottom to finished 28mm thickness
/// - Op 3 (+X): side-edge spot, drill, tap M6 + counterbore (using `from_setup: 2, orient: "+x_up"`)
/// - Op 4 (-Y): side-edge slot/pocket (using `from_setup: 2`, auto-inferred from `axis: -Y`!)
const FOUR_FACE_PART: &str = r#"clearnc v1

program "SideFace_4Setup_Manifold" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
  author:   engineer
}

stock {
  form: block
  size: (100mm, 60mm, 30mm)
}

tools {
  tool face_50   { type: face_mill,     dia: 50mm,  flutes: 5, reach: 40mm, max_step_over: 75% }
  tool em10      { type: flat_end_mill, dia: 10mm,  flutes: 3, flute_len: 30mm, reach: 45mm, center_cutting: true }
  tool em6       { type: flat_end_mill, dia: 6mm,   flutes: 3, flute_len: 20mm, reach: 35mm, center_cutting: true }
  tool spot_10   { type: spot_drill,    dia: 10mm,  angle: 90deg, reach: 30mm }
  tool drill_8   { type: twist_drill,   dia: 8.0mm, max_depth: 45mm }
  tool drill_5   { type: twist_drill,   dia: 5.0mm, max_depth: 35mm }
  tool tap_m6    { type: rigid_tap,     dia: 6.0mm, pitch: 1.0mm, spec: "M6x1.0", reach: 35mm }
}

contour top_pocket {
  rect center: (0mm, 0mm), size: (36mm, 22mm), corner_rad: 6mm
}

contour side_cbore {
  circle center: (0mm, -15mm), dia: 12mm
}

contour front_slot {
  rect center: (0mm, 0mm), size: (44mm, 12mm), corner_rad: 6mm
}

points op1_thru_holes {
  (-32mm, 0mm),
  ( 32mm, 0mm)
}

points op3_side_holes {
  (0mm,  15mm),
  (0mm, -15mm)
}

setup "Op 1 - Top (+Z): Face + Pocket + 2x Thru Holes" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -22mm, parallels_top_z: -30mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }

  step "Face top surface" {
    face_mill { tool: face_50, from_z: 1mm, to_z: 0mm, step_down: 1mm, step_over: 65%, speed: 3500 rpm, feed: 1200 mm/min, coolant: flood }
  }
  step "Mill top pocket" {
    pocket { tool: em10, boundary: top_pocket, z_top: 0mm, z_bottom: -8mm, step_down: 4mm, step_over: 45%, entry: helix(dia: 6mm, ramp: 2deg), speed: 8000 rpm, feed: 1200 mm/min, coolant: flood }
  }
  step "Spot & drill 2x thru holes" {
    spot_drill { tool: spot_10, at: op1_thru_holes, z_top: 0mm, depth: 3.0mm, speed: 3000 rpm, feed: 300 mm/min, coolant: flood }
    drill      { tool: drill_8, at: op1_thru_holes, z_top: 0mm, depth: 28mm, peck: 5mm, speed: 3500 rpm, feed: 350 mm/min, coolant: flood }
  }
}

setup "Op 2 - Bottom (-Z): Deck to 28mm" (axis: -Z) {
  workholding { type: vise, from_setup: 1, flip: "180deg_about_x", jaw_top_z: -16mm, parallels_top_z: -28mm }
  datum { work_offset: "G55", part_thickness: 28mm, x_zero: stock_center, y_zero: stock_center, z_zero: finished_bottom_face }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }

  step "Deck bottom face to 28mm" {
    face_mill { tool: face_50, from_z: 1mm, to_z: 0mm, step_down: 1mm, step_over: 65%, speed: 3500 rpm, feed: 1200 mm/min, coolant: flood }
  }
}

setup "Op 3 - Right End (+X): Side-Edge Drill, Tap M6 & Counterbore" (axis: +X) {
  workholding { type: vise, from_setup: 2, orient: "+x_up", jaw_top_z: -60mm, parallels_top_z: -100mm }
  datum { work_offset: "G56", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }

  step "Spot, drill & rigid tap 2x M6 side-edge mounting holes" {
    spot_drill { tool: spot_10, at: op3_side_holes, z_top: 0mm, depth: 2.5mm, speed: 3000 rpm, feed: 300 mm/min, coolant: flood }
    drill      { tool: drill_5, at: op3_side_holes, z_top: 0mm, depth: 18mm, peck: 4mm, speed: 4000 rpm, feed: 360 mm/min, coolant: flood }
    tap        { tool: tap_m6,  at: op3_side_holes, z_top: 0mm, depth: 12mm, speed: 800 rpm, coolant: flood }
  }
  step "Mill counterbore on -Y side hole" {
    pocket { tool: em6, boundary: side_cbore, z_top: 0mm, z_bottom: -5mm, step_down: 2.5mm, step_over: 45%, entry: helix(dia: 4mm, ramp: 2deg), speed: 9000 rpm, feed: 900 mm/min, coolant: flood }
  }
}

setup "Op 4 - Front Edge (-Y): Side-Edge Slot Pocket" (axis: -Y) {
  workholding { type: vise, from_setup: 2, jaw_top_z: -35mm, parallels_top_z: -60mm }
  datum { work_offset: "G57", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }

  step "Mill front side-edge slot pocket" {
    pocket { tool: em6, boundary: front_slot, z_top: 0mm, z_bottom: -8mm, step_down: 4mm, step_over: 45%, entry: helix(dia: 4mm, ramp: 2deg), speed: 9000 rpm, feed: 900 mm/min, coolant: flood }
  }
}
"#;

#[test]
fn four_face_prismatic_part_op1_op2_op3_op4_mitsubishi_and_fanuc_full_carryover_and_certify() {
    for controller in ["mitsubishi_m80", "fanuc_mill"] {
        let res = compile_program_full(
            FOUR_FACE_PART,
            Some(controller),
            None,
            None,
            Some(false),
            Some("standard"),
        );
        assert!(
            res.ok,
            "[{controller}] 4-face part failed compile:\n{}",
            res.validation.format_human()
        );
        assert!(
            !res.validation
                .diagnostics
                .iter()
                .any(|d| d.rule == "setup_flip_axis_mismatch"),
            "[{controller}] unexpected flip/axis mismatch warning:\n{}",
            res.validation.format_human()
        );

        let sim = res.simulation.as_ref().expect("simulation present");
        assert!(
            sim.ok && sim.collision_count == 0,
            "[{controller}] Plan simulation collisions: {:?}",
            sim.collisions
        );
        assert_eq!(sim.setups.len(), 4);

        // 1. Verify exact rotated stock bounds in every setup:
        let op1 = sim.setups[0].mill.as_ref().expect("Op 1 mill");
        let op2 = sim.setups[1].mill.as_ref().expect("Op 2 mill");
        let op3 = sim.setups[2].mill.as_ref().expect("Op 3 mill");
        let op4 = sim.setups[3].mill.as_ref().expect("Op 4 mill");

        assert_eq!(op1.stock_min, [-50.0, -30.0, -29.0]);
        assert_eq!(op1.stock_max, [50.0, 30.0, 1.0]);

        assert_eq!(op2.stock_min, [-50.0, -30.0, -28.0]);
        assert_eq!(op2.stock_max, [50.0, 30.0, 1.0]);

        // Op 3 (+X): rotated stock dims (Lz=30 minus 1mm Op 1 +Z and 1mm Op 2 -Z -> 28mm, Ly=60, Lx=100)
        assert_eq!(op3.stock_min, [-14.0, -30.0, -100.0]);
        assert_eq!(op3.stock_max, [14.0, 30.0, 0.0]);

        // Op 4 (-Y): rotated stock dims (Lx=100, Lz=28 carried over from Op 1 & Op 2, Ly=60)
        assert_eq!(op4.stock_min, [-50.0, -14.0, -60.0]);
        assert_eq!(op4.stock_max, [50.0, 14.0, 0.0]);

        // 2. Verify full 3D volumetric carryover mesh on Op 3 & Op 4 (tri_count > 0)
        let v3 = op3.volumetric_mesh.as_ref().expect("Op 3 volumetric_mesh");
        let v4 = op4.volumetric_mesh.as_ref().expect("Op 4 volumetric_mesh");
        assert!(v3.initial_mesh.tri_count > 0 && v3.final_mesh.tri_count > 0);
        assert!(v4.initial_mesh.tri_count > 0 && v4.final_mesh.tri_count > 0);

        // Op 3 (+X via canonical stand_right_up: sx = -pz, sy = py, sz = px - 50):
        // - Op 1 top pocket (px in [-18,18], py in [-11,11], pz in [6,14]) -> sx in [-14,-6], sy=0, sz=-50
        assert!(
            !v3.is_initial_solid_at(-10.0, 0.0, -50.0),
            "[{controller}] Op 3 must inherit Op 1 center pocket on -X vertical wall"
        );
        // - Op 1 thru hole at (px=+32, py=0) -> sz = 32 - 50 = -18, all sx
        assert!(
            !v3.is_initial_solid_at(0.0, 0.0, -18.0),
            "[{controller}] Op 3 must inherit Op 1 thru hole at sz=-18"
        );
        // - Op 3's own side-edge drill & counterbore at (0, -15, -3)
        assert!(
            v3.is_initial_solid_at(0.0, -15.0, -3.0),
            "[{controller}] Op 3 counterbore zone must start solid"
        );
        assert!(
            !v3.is_solid_at(0.0, -15.0, -3.0),
            "[{controller}] Op 3 counterbore must be carved void"
        );

        // Op 4 (-Y via from_setup: 2 + stand_back_up -> R_4: col0=[1,0,0], col1=[0,0,1], col2=[0,-1,0]):
        // sx = px, sy = pz, sz = -py - 30
        // - Op 1 top pocket (px=0, py=0, pz=10) -> sx=0, sy=+10, sz=-30
        assert!(
            !v4.is_initial_solid_at(0.0, 10.0, -30.0),
            "[{controller}] Op 4 must inherit Op 1 top pocket on +Y wall"
        );
        // - Op 3's +X side-edge counterbore (px in [45,50], py=-15, pz=0) -> sx=+47, sy=0, sz=-15
        assert!(
            !v4.is_initial_solid_at(47.0, 0.0, -15.0),
            "[{controller}] Op 4 must inherit Op 3 +X side-edge counterbore on +X wall"
        );
        // - Op 4's own front slot pocket at (0, 0, -4)
        assert!(
            v4.is_initial_solid_at(0.0, 0.0, -4.0),
            "[{controller}] Op 4 front slot must start solid"
        );
        assert!(
            !v4.is_solid_at(0.0, 0.0, -4.0),
            "[{controller}] Op 4 front slot must be carved void"
        );
        // - Uncut interior metal remains solid
        assert!(
            v4.is_solid_at(-42.0, 0.0, -45.0),
            "[{controller}] Uncut part interior must remain solid in Op 4"
        );

        // 3. Verify crisp operator re-orientation header & M00 pause in G-code
        let gc = res.gcode.as_ref().expect("compiled G-code");
        let nc3 = setup_gcode(gc, "setup_3");
        let nc4 = setup_gcode(gc, "setup_4");
        assert!(
            nc3.contains("SIDE-FACE RE-ORIENTATION") && nc3.contains("+X") && nc3.contains("M00"),
            "[{controller}] Op 3 G-code missing side-face re-orientation header or M00:\n{nc3}"
        );
        assert!(
            nc3.contains("OP 1 MACHINED") && nc3.contains("OP 2 MACHINED"),
            "[{controller}] Op 3 G-code should annotate previously machined Op 1/Op 2 faces:\n{nc3}"
        );
        assert!(
            nc4.contains("SIDE-FACE RE-ORIENTATION") && nc4.contains("-Y") && nc4.contains("M00"),
            "[{controller}] Op 4 G-code missing side-face re-orientation header or M00:\n{nc4}"
        );

        // 4. Verify G-code verification: 0 replay collisions, 0 gouges, compare.matched == true across ALL 4 setups
        let gv = res
            .gcode_verification
            .as_ref()
            .expect("gcode_verification present");
        assert!(
            gv.ok,
            "[{controller}] gcode_verification failed: {:?}",
            gv.issues
        );
        assert_eq!(
            gv.sim_collisions_total, 0,
            "[{controller}] G-code replay collisions: {:?}",
            gv.issues
        );
        assert_eq!(
            gv.part_gouges_total, 0,
            "[{controller}] Part gouges: {:?}",
            gv.issues
        );
        let cmp = gv.compare.as_ref().expect("compare summary present");
        assert!(
            cmp.matched,
            "[{controller}] compare.matched == false: {:?}",
            cmp.divergences
        );
        assert_eq!(cmp.setups.len(), 4);
        for sc in &cmp.setups {
            assert!(
                sc.matched,
                "[{controller}] Setup {} compare mismatch: max_dev={}",
                sc.setup_index, sc.max_deviation_mm
            );
        }

        // 5. Formal certification across all 4 setups
        certify_both_engines(FOUR_FACE_PART, controller, 4);
    }
}

#[test]
fn neg_x_and_pos_y_side_setups_angle_plate_and_vise_compile_verify_and_certify() {
    let src = r#"clearnc v1

program "SideFace_NegX_PosY_AnglePlate" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
  author:   engineer
}

stock {
  form: block
  size: (90mm, 50mm, 32mm)
}

tools {
  tool em8     { type: flat_end_mill, dia: 8mm,  flutes: 3, flute_len: 24mm, reach: 38mm, center_cutting: true }
  tool spot_8  { type: spot_drill,    dia: 8mm,  angle: 90deg, reach: 30mm }
  tool drill_6 { type: twist_drill,   dia: 6mm,  max_depth: 35mm }
}

contour top_pkt  { rect center: (0mm, 0mm), size: (30mm, 20mm), corner_rad: 4mm }
contour posy_pkt { rect center: (0mm, 0mm), size: (36mm, 14mm), corner_rad: 4mm }

setup "Op 1 - Top (+Z)" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -24mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Top pocket" {
    pocket { tool: em8, boundary: top_pkt, z_top: 0mm, z_bottom: -8mm, step_down: 4mm, step_over: 45%, entry: helix(dia: 5mm, ramp: 2deg), speed: 8000 rpm, feed: 1000 mm/min, coolant: flood }
  }
}

setup "Op 2 - Left Face (-X) on Angle Plate" (axis: -X) {
  workholding { type: angle_plate, from_setup: 1, orient: "-x_up", jaw_top_z: -70mm, parallels_top_z: -90mm }
  datum { work_offset: "G55", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Spot & drill 2x left-face mounting holes" {
    spot_drill { tool: spot_8,  at: [(0mm, -12mm), (0mm, 12mm)], z_top: 0mm, depth: 2.5mm, speed: 3000 rpm, feed: 300 mm/min, coolant: flood }
    drill      { tool: drill_6, at: [(0mm, -12mm), (0mm, 12mm)], z_top: 0mm, depth: 16mm, peck: 4mm, speed: 4000 rpm, feed: 360 mm/min, coolant: flood }
  }
}

setup "Op 3 - Rear Face (+Y) in Vise" (axis: +Y) {
  workholding { type: vise, from_setup: 1, jaw_top_z: -35mm, parallels_top_z: -50mm }
  datum { work_offset: "G56", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Mill rear-face pocket" {
    pocket { tool: em8, boundary: posy_pkt, z_top: 0mm, z_bottom: -8mm, step_down: 4mm, step_over: 45%, entry: helix(dia: 5mm, ramp: 2deg), speed: 8000 rpm, feed: 1000 mm/min, coolant: flood }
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
    assert!(res.ok, "Compile failed:\n{}", res.validation.format_human());
    assert!(
        !res.validation
            .diagnostics
            .iter()
            .any(|d| d.rule == "setup_flip_axis_mismatch"),
        "Unexpected mismatch warning:\n{}",
        res.validation.format_human()
    );

    let sim = res.simulation.as_ref().expect("simulation");
    assert!(sim.ok && sim.collision_count == 0, "Collisions: {:?}", sim.collisions);
    assert_eq!(sim.setups.len(), 3);

    let op2 = sim.setups[1].mill.as_ref().expect("Op 2 (-X)");
    let op3 = sim.setups[2].mill.as_ref().expect("Op 3 (+Y)");
    // -X: (Lz=32, Ly=50, Lx=90)
    assert_eq!(op2.stock_min, [-16.0, -25.0, -90.0]);
    assert_eq!(op2.stock_max, [16.0, 25.0, 0.0]);
    // +Y: (Lx=90, Lz=32, Ly=50)
    assert_eq!(op3.stock_min, [-45.0, -16.0, -50.0]);
    assert_eq!(op3.stock_max, [45.0, 16.0, 0.0]);

    let v2 = op2.volumetric_mesh.as_ref().expect("Op 2 volumetric_mesh");
    let v3 = op3.volumetric_mesh.as_ref().expect("Op 3 volumetric_mesh");
    assert!(v2.final_mesh.tri_count > 0);
    assert!(v3.final_mesh.tri_count > 0);
    // Op 1 top pocket (pz in [8, 16]) carries onto +X wall of Op 2 (-X: sx = +pz) and -Y wall of Op 3 (+Y: sy = -pz)
    assert!(!v2.is_initial_solid_at(12.0, 0.0, -45.0));
    assert!(!v3.is_initial_solid_at(0.0, -12.0, -25.0));
    // Op 2 left-face hole at (0, 12, -8) carries into Op 3 (+Y: sx = -45+8 = -37, sy = 0, sz = 12 - 25 = -13)
    assert!(!v3.is_initial_solid_at(-37.0, 0.0, -13.0));

    let gc = res.gcode.as_ref().expect("gcode");
    let nc2 = setup_gcode(gc, "setup_2");
    let nc3 = setup_gcode(gc, "setup_3");
    assert!(nc2.contains("ANGLE PLATE") && nc2.contains("-X") && nc2.contains("M00"));
    assert!(nc3.contains("SIDE-FACE RE-ORIENTATION") && nc3.contains("+Y") && nc3.contains("M00"));

    let gv = res.gcode_verification.as_ref().expect("gcode_verify");
    assert!(gv.ok && gv.sim_collisions_total == 0 && gv.part_gouges_total == 0);
    assert!(gv.compare.as_ref().unwrap().matched);

    certify_both_engines(src, "mitsubishi_m80", 3);
}

#[test]
fn side_face_setup_with_corner_g54_datum_shifts_volumetric_mesh_and_certifies() {
    let src = r#"clearnc v1

program "SideFace_CornerDatum_Volumetric" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
  author:   engineer
}

stock {
  form: block
  size: (100mm, 60mm, 30mm)
}

tools {
  tool em8     { type: flat_end_mill, dia: 8mm, flutes: 3, flute_len: 24mm, reach: 38mm, center_cutting: true }
  tool spot_8  { type: spot_drill,    dia: 8mm, angle: 90deg, reach: 30mm }
  tool drill_6 { type: twist_drill,   dia: 6mm, max_depth: 30mm }
}

contour top_pkt { rect center: (0mm, 0mm), size: (30mm, 20mm), corner_rad: 4mm }

setup "Op 1 - Top (+Z) Front-Left Corner" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -24mm }
  datum { work_offset: "G54", corner: front_left, z_zero: stock_top }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Top pocket" {
    pocket { tool: em8, boundary: top_pkt, z_top: 0mm, z_bottom: -8mm, step_down: 4mm, step_over: 45%, entry: helix(dia: 5mm, ramp: 2deg), speed: 8000 rpm, feed: 1000 mm/min, coolant: flood }
  }
}

setup "Op 2 - Right End (+X) Front-Left Corner" (axis: +X) {
  workholding { type: vise, from_setup: 1, orient: "+x_up", jaw_top_z: -70mm, parallels_top_z: -100mm }
  datum { work_offset: "G55", corner: front_left, z_zero: stock_top }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Side drill at center of +X face" {
    spot_drill { tool: spot_8,  at: [(0mm, 0mm)], z_top: 0mm, depth: 2.5mm, speed: 3000 rpm, feed: 300 mm/min, coolant: flood }
    drill      { tool: drill_6, at: [(0mm, 0mm)], z_top: 0mm, depth: 14mm, peck: 4mm, speed: 4000 rpm, feed: 360 mm/min, coolant: flood }
  }
}
"#;

    let res = compile_program_full(
        src,
        Some("fanuc_mill"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    assert!(res.ok, "Corner side setup compile failed:\n{}", res.validation.format_human());
    let sim = res.simulation.as_ref().expect("simulation");
    assert!(sim.ok && sim.collision_count == 0, "Collisions: {:?}", sim.collisions);

    let op2 = sim.setups[1].mill.as_ref().expect("Op 2 mill");
    // Front-left corner shifts rotated (30, 60, 100) stock to [0..30] x [0..60] x [-100..0]
    assert_eq!(op2.stock_min, [0.0, 0.0, -100.0]);
    assert_eq!(op2.stock_max, [30.0, 60.0, 0.0]);

    let v2 = op2.volumetric_mesh.as_ref().expect("Op 2 volumetric_mesh");
    assert_eq!(v2.stock_min, [0.0, 0.0, -100.0]);
    assert_eq!(v2.stock_max, [30.0, 60.0, 0.0]);
    assert!(v2.final_mesh.tri_count > 0);
    // Shifted center of +X face is (15, 30, -5): starts solid, carved void by Op 2 drill!
    assert!(v2.is_initial_solid_at(15.0, 30.0, -5.0));
    assert!(!v2.is_solid_at(15.0, 30.0, -5.0));
    // Op 1 top pocket (pz in [7, 15] -> sx = -pz + 15 in [0, 8], sy = 30, sz = -50) is ALREADY void!
    assert!(!v2.is_initial_solid_at(4.0, 30.0, -50.0));

    let gv = res.gcode_verification.as_ref().expect("gcode_verify");
    assert!(gv.ok && gv.sim_collisions_total == 0 && gv.part_gouges_total == 0);
    assert!(gv.compare.as_ref().unwrap().matched);

    certify_both_engines(src, "fanuc_mill", 2);
}

#[test]
fn invalid_workholding_orient_and_axis_mismatch_emit_clear_diagnostics() {
    let bad_orient = r#"clearnc v1
program "BadOrient" { flavor: mill_3axis, units: metric, material: "6061-T6" }
stock { form: block, size: (80mm, 60mm, 30mm) }
tools { tool drill_6 { type: twist_drill, dia: 6mm, max_depth: 30mm } }
setup "Op 1" (axis: +Z) {
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Drill" { drill { tool: drill_6, at: [(0mm, 0mm)], z_top: 0mm, depth: 10mm, speed: 3000 rpm, feed: 300 mm/min } }
}
setup "Op 2" (axis: +X) {
  workholding { type: vise, from_setup: 1, orient: "upside_down", jaw_top_z: -50mm }
  datum { work_offset: "G55", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Drill" { drill { tool: drill_6, at: [(0mm, 0mm)], z_top: 0mm, depth: 10mm, speed: 3000 rpm, feed: 300 mm/min } }
}
"#;
    let res = compile_program_full(bad_orient, Some("fanuc_mill"), None, None, Some(false), Some("standard"));
    assert!(!res.ok);
    assert!(
        res.validation
            .diagnostics
            .iter()
            .any(|d| d.code == "CNC-M11" && d.rule == "invalid_workholding_orient"),
        "Expected CNC-M11 invalid_workholding_orient error:\n{}",
        res.validation.format_human()
    );

    let mismatched_orient = bad_orient.replace(r#"orient: "upside_down""#, r#"orient: "-y_up""#);
    let res2 = compile_program_full(&mismatched_orient, Some("fanuc_mill"), None, None, Some(false), Some("standard"));
    assert!(res2.ok);
    assert!(
        res2.validation
            .diagnostics
            .iter()
            .any(|d| d.code == "CNC-M14" && d.rule == "setup_flip_axis_mismatch"),
        "Expected CNC-M14 setup_flip_axis_mismatch warning:\n{}",
        res2.validation.format_human()
    );
}
