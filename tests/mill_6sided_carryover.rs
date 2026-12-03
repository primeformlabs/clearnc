use clearnc::compile_program_full;
use clearnc::motion::{
    flip_rotation_matrix, mat3i_mul, mat3i_transpose, mat3i_up_axis_label, CANONICAL_FLIP_MODES,
    MAT3I_IDENTITY,
};
use std::path::Path;

fn mocha_source(op3_workholding_extra: &str) -> String {
    format!(
        r#"clearnc v1

program "MOCHA-03_Slots_First_Then_SideCavities" {{
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
  author:   engineer
}}

params {{
  block_w     = 122.0mm
  block_y     = 98.0mm
  block_h     = 142.0mm
  top_alw     = 1.0mm
  bottom_alw  = 1.0mm
  hole_depth  = 18.0mm
  slot_x_off  = 40.0mm
  slot_y_r1   = 13.0mm
  slot_y_r2   = -27.0mm
  slot_len    = 15.0mm
  slot_w      = 9.0mm
  side_remove = 40.0mm
  web_depth   = 60.5mm
  rough_alw   = 0.25mm
  semi_alw    = 0.05mm
}}

stock {{
  form: block
  size: (block_w, block_y, block_h)
}}

tools {{
  tool face_63       {{ type: face_mill,     dia: 63mm,  flutes: 5, reach: 40mm, max_step_over: 75% }}
  tool spot_10       {{ type: spot_drill,    dia: 10mm,  angle: 90deg, reach: 30mm }}
  tool drill_80      {{ type: twist_drill,   dia: 8.0mm, max_depth: 40mm }}
  tool rough_12      {{ type: flat_end_mill, dia: 12mm,  flutes: 4, flute_len: 44mm, reach: 44mm, center_cutting: true }}
  tool rough_12_long {{ type: flat_end_mill, dia: 12mm,  flutes: 4, flute_len: 44mm, reach: 62mm, center_cutting: true }}
  tool finish_6      {{ type: flat_end_mill, dia: 6mm,   flutes: 4, flute_len: 44mm, reach: 44mm, center_cutting: true }}
}}

points base_slot_pilots {{
  (-slot_x_off, slot_y_r1),
  ( slot_x_off, slot_y_r1),
  (-slot_x_off, slot_y_r2),
  ( slot_x_off, slot_y_r2)
}}

contour base_slot_bl {{ rect center: (-slot_x_off, slot_y_r1), size: (slot_len, slot_w), corner_rad: slot_w / 2 }}
contour base_slot_br {{ rect center: ( slot_x_off, slot_y_r1), size: (slot_len, slot_w), corner_rad: slot_w / 2 }}
contour base_slot_fl {{ rect center: (-slot_x_off, slot_y_r2), size: (slot_len, slot_w), corner_rad: slot_w / 2 }}
contour base_slot_fr {{ rect center: ( slot_x_off, slot_y_r2), size: (slot_len, slot_w), corner_rad: slot_w / 2 }}

contour left_cavity_rough  {{ polygon points: [(-88.0mm, -68.0mm), (55.0mm, -68.0mm), (55.0mm, 33.0mm), (-88.0mm, 33.0mm)] }}
contour left_cavity_finish {{
  polygon points: [
    (-78.0mm, -58.0mm), (55.0mm, -58.0mm),
    (55.000mm, 28.000mm), (54.904mm, 28.975mm), (54.619mm, 29.913mm), (54.157mm, 30.778mm),
    (53.536mm, 31.536mm), (52.778mm, 32.157mm), (51.913mm, 32.619mm), (50.975mm, 32.904mm),
    (50.000mm, 33.000mm), (-78.0mm, 33.0mm)
  ]
}}
contour left_web_rough {{ polygon points: [(-86.000mm, -63.000mm), (52.115mm, -63.000mm), (-86.000mm, 9.559mm)] }}
contour left_web_slope {{
  polygon points: [
    (-86.000mm, 11.500mm), (-86.000mm, -47.000mm), (-85.455mm, -51.141mm), (-83.856mm, -55.000mm), (-81.314mm, -58.314mm),
    (-78.000mm, -60.856mm), (-74.141mm, -62.455mm), (-70.000mm, -63.000mm), (33.500mm, -63.000mm), (33.500mm, -49.000mm),
    (26.700mm, -49.000mm), (25.502mm, -48.854mm), (24.375mm, -48.426mm), (-68.325mm, 0.274mm), (-69.743mm, 1.385mm),
    (-70.675mm, 2.928mm), (-71.000mm, 4.700mm), (-71.000mm, 11.500mm)
  ]
}}

contour right_cavity_rough  {{ polygon points: [(88.0mm, 33.0mm), (-55.0mm, 33.0mm), (-55.0mm, -68.0mm), (88.0mm, -68.0mm)] }}
contour right_cavity_finish {{
  polygon points: [
    (78.000mm, 33.000mm), (-50.000mm, 33.000mm), (-50.975mm, 32.904mm), (-51.913mm, 32.619mm), (-52.778mm, 32.157mm),
    (-53.536mm, 31.536mm), (-54.157mm, 30.778mm), (-54.619mm, 29.913mm), (-54.904mm, 28.975mm), (-55.000mm, 28.000mm),
    (-55.000mm, -58.000mm), (78.000mm, -58.000mm)
  ]
}}
contour right_web_rough {{ polygon points: [(86.000mm, 9.559mm), (-52.115mm, -63.000mm), (86.000mm, -63.000mm)] }}
contour right_web_slope {{
  polygon points: [
    (86.000mm, -47.000mm), (86.000mm, 11.500mm), (71.000mm, 11.500mm), (71.000mm, 4.700mm), (70.675mm, 2.928mm),
    (69.743mm, 1.385mm), (68.325mm, 0.274mm), (-24.375mm, -48.426mm), (-25.502mm, -48.854mm), (-26.700mm, -49.000mm),
    (-33.500mm, -49.000mm), (-33.500mm, -63.000mm), (70.000mm, -63.000mm), (74.141mm, -62.455mm), (78.000mm, -60.856mm),
    (81.314mm, -58.314mm), (83.856mm, -55.000mm), (85.455mm, -51.141mm)
  ]
}}

setup "Op 1 - Base A (+Z) Up: 4x D8.0 Pilots + 4x 9.0x15.0 Slots (18mm)" (axis: +Z) {{
  workholding {{
    type:      vise
    jaw_top_z: -107.0mm
  }}
  datum {{
    work_offset: "G54"
    x_zero:      stock_center
    y_zero:      stock_center
    z_zero:      finished_top_face
  }}
  safety {{
    retract_z:     35mm
    clearance_z:   2mm
    cut_direction: climb
  }}
  step "Spot & drill 4x D8.0mm relief pilots (18mm deep)" {{
    spot_drill {{ tool: spot_10,  at: base_slot_pilots, z_top: 0mm, depth: 4.2mm, speed: 900 rpm, feed: 90 mm/min, coolant: flood }}
    drill      {{ tool: drill_80, at: base_slot_pilots, z_top: 0mm, depth: hole_depth, peck: 3.0mm, speed: 1100 rpm, feed: 110 mm/min, coolant: flood }}
  }}
  step "Pocket & finish 4x 9.0x15.0mm Base A slots (18mm deep)" {{
    pocket         {{ tool: finish_6, boundary: base_slot_bl, z_top: 0mm, z_bottom: -hole_depth, step_down: 2.0mm, step_over: 40%, entry: helix(dia: 2mm, ramp: 2deg), leave_wall: 0.15mm, speed: 4800 rpm, feed: 360 mm/min, coolant: flood }}
    profile_inside {{ tool: finish_6, contour:  base_slot_bl, z_top: 0mm, z_bottom: -hole_depth, step_down: 4.5mm, lead_in: arc(rad: 1.0mm), speed: 4800 rpm, feed: 320 mm/min, coolant: flood }}
    pocket         {{ tool: finish_6, boundary: base_slot_br, z_top: 0mm, z_bottom: -hole_depth, step_down: 2.0mm, step_over: 40%, entry: helix(dia: 2mm, ramp: 2deg), leave_wall: 0.15mm, speed: 4800 rpm, feed: 360 mm/min, coolant: flood }}
    profile_inside {{ tool: finish_6, contour:  base_slot_br, z_top: 0mm, z_bottom: -hole_depth, step_down: 4.5mm, lead_in: arc(rad: 1.0mm), speed: 4800 rpm, feed: 320 mm/min, coolant: flood }}
    pocket         {{ tool: finish_6, boundary: base_slot_fl, z_top: 0mm, z_bottom: -hole_depth, step_down: 2.0mm, step_over: 40%, entry: helix(dia: 2mm, ramp: 2deg), leave_wall: 0.15mm, speed: 4800 rpm, feed: 360 mm/min, coolant: flood }}
    profile_inside {{ tool: finish_6, contour:  base_slot_fl, z_top: 0mm, z_bottom: -hole_depth, step_down: 4.5mm, lead_in: arc(rad: 1.0mm), speed: 4800 rpm, feed: 320 mm/min, coolant: flood }}
    pocket         {{ tool: finish_6, boundary: base_slot_fr, z_top: 0mm, z_bottom: -hole_depth, step_down: 2.0mm, step_over: 40%, entry: helix(dia: 2mm, ramp: 2deg), leave_wall: 0.15mm, speed: 4800 rpm, feed: 360 mm/min, coolant: flood }}
    profile_inside {{ tool: finish_6, contour:  base_slot_fr, z_top: 0mm, z_bottom: -hole_depth, step_down: 4.5mm, lead_in: arc(rad: 1.0mm), speed: 4800 rpm, feed: 320 mm/min, coolant: flood }}
  }}
}}

setup "Op 2 - Stand Left (-X) Up: Face -1mm + 40mm L-Cavity + Sloped Web" (axis: -X) {{
  workholding {{
    type:       vise
    from_setup: 1
    flip:       "stand_left_up"
    jaw_top_z:  -96.0mm
  }}
  datum {{
    work_offset:    "G55"
    part_thickness: block_w - top_alw
    x_zero:         stock_center
    y_zero:         stock_center
    z_zero:         finished_top_face
  }}
  safety {{
    retract_z:     35mm
    clearance_z:   2mm
    cut_direction: climb
  }}
  step "Face Left (-1.0mm -> X_part = 0)" {{
    face_mill {{ tool: face_63, from_z: top_alw, to_z: 0mm, step_down: 1.0mm, step_over: 65%, speed: 650 rpm, feed: 280 mm/min, coolant: flood }}
  }}
  step "Rough & finish 40.0mm Left L-cavity" {{
    pocket         {{ tool: rough_12, boundary: left_cavity_rough,  z_top: 0mm, z_bottom: -side_remove, step_down: 4.0mm, step_over: 45%, entry: helix(dia: 10mm, ramp: 2deg), leave_wall: rough_alw, speed: 2800 rpm, feed: 580 mm/min, coolant: flood }}
    profile_inside {{ tool: rough_12, contour:  left_cavity_rough,  z_top: 0mm, z_bottom: -side_remove, step_down: 8.0mm, leave_wall: semi_alw, lead_in: arc(rad: 4mm), speed: 2800 rpm, feed: 480 mm/min, coolant: flood }}
    profile_inside {{ tool: finish_6, contour:  left_cavity_finish, z_top: 0mm, z_bottom: -side_remove, step_down: 4.0mm, lead_in: arc(rad: 1.5mm), speed: 4800 rpm, feed: 360 mm/min, coolant: flood }}
  }}
  step "Cut Left half of sloped center web (-40 to -60.5mm)" {{
    pocket         {{ tool: rough_12_long, boundary: left_web_rough, z_top: -side_remove, z_bottom: -web_depth, step_down: 2.0mm, step_over: 45%, entry: helix(dia: 10mm, ramp: 2deg), leave_wall: rough_alw, speed: 2800 rpm, feed: 440 mm/min, coolant: flood }}
    profile_inside {{ tool: rough_12_long, contour:  left_web_slope, z_top: -side_remove, z_bottom: -web_depth, step_down: 7.0mm, lead_in: arc(rad: 2mm), speed: 2800 rpm, feed: 440 mm/min, coolant: flood }}
  }}
}}

setup "Op 3 - Stand Right (+X) Up: Face -1mm + 40mm L-Cavity + Sloped Web" (axis: +X) {{
  workholding {{
    type:       vise
    {op3_workholding_extra}
    jaw_top_z:  -96.0mm
  }}
  datum {{
    work_offset:    "G56"
    part_thickness: block_w - bottom_alw
    x_zero:         stock_center
    y_zero:         stock_center
    z_zero:         finished_top_face
  }}
  safety {{
    retract_z:     35mm
    clearance_z:   2mm
    cut_direction: climb
  }}
  step "Face Right (-1.0mm -> X_part = 120.0mm)" {{
    face_mill {{ tool: face_63, from_z: bottom_alw, to_z: 0mm, step_down: 1.0mm, step_over: 65%, speed: 650 rpm, feed: 280 mm/min, coolant: flood }}
  }}
  step "Rough & finish 40.0mm Right L-cavity" {{
    pocket         {{ tool: rough_12, boundary: right_cavity_rough,  z_top: 0mm, z_bottom: -side_remove, step_down: 4.0mm, step_over: 45%, entry: helix(dia: 10mm, ramp: 2deg), leave_wall: rough_alw, speed: 2800 rpm, feed: 580 mm/min, coolant: flood }}
    profile_inside {{ tool: rough_12, contour:  right_cavity_rough,  z_top: 0mm, z_bottom: -side_remove, step_down: 8.0mm, leave_wall: semi_alw, lead_in: arc(rad: 4mm), speed: 2800 rpm, feed: 480 mm/min, coolant: flood }}
    profile_inside {{ tool: finish_6, contour:  right_cavity_finish, z_top: 0mm, z_bottom: -side_remove, step_down: 4.0mm, lead_in: arc(rad: 1.5mm), speed: 4800 rpm, feed: 360 mm/min, coolant: flood }}
  }}
  step "Cut Right half of sloped center web (-40 to -60.5mm)" {{
    pocket         {{ tool: rough_12_long, boundary: right_web_rough, z_top: -side_remove, z_bottom: -web_depth, step_down: 2.0mm, step_over: 45%, entry: helix(dia: 10mm, ramp: 2deg), leave_wall: rough_alw, speed: 2800 rpm, feed: 440 mm/min, coolant: flood }}
    profile_inside {{ tool: rough_12_long, contour:  right_web_slope, z_top: -side_remove, z_bottom: -web_depth, step_down: 7.0mm, lead_in: arc(rad: 2mm), speed: 2800 rpm, feed: 440 mm/min, coolant: flood }}
  }}
}}
"#
    )
}

#[test]
fn all_10_canonical_flip_matrices_are_proper_rotations_det_plus_1() {
    for &flip in CANONICAL_FLIP_MODES {
        let r = flip_rotation_matrix(flip);
        let det = (r[0][0] as i32) * ((r[1][1] as i32) * (r[2][2] as i32) - (r[1][2] as i32) * (r[2][1] as i32))
            - (r[0][1] as i32) * ((r[1][0] as i32) * (r[2][2] as i32) - (r[1][2] as i32) * (r[2][0] as i32))
            + (r[0][2] as i32) * ((r[1][0] as i32) * (r[2][1] as i32) - (r[1][1] as i32) * (r[2][0] as i32));
        assert_eq!(det, 1, "flip '{flip}' must have det = +1, got {det}");
        assert_eq!(
            mat3i_mul(r, mat3i_transpose(r)),
            MAT3I_IDENTITY,
            "flip '{flip}' must be orthogonal"
        );
    }

    let r_left = flip_rotation_matrix("stand_left_up");
    let r_right = flip_rotation_matrix("stand_right_up");
    let r_lr = flip_rotation_matrix("flip_left_to_right");
    let r_fb = flip_rotation_matrix("flip_front_to_back");
    assert_eq!(mat3i_up_axis_label(r_left), "-X");
    assert_eq!(mat3i_up_axis_label(r_right), "+X");
    assert_eq!(
        mat3i_mul(r_left, r_lr),
        r_right,
        "Op 2 (-X stand_left_up) + flip_left_to_right must equal Op 1 + stand_right_up"
    );
    assert_eq!(
        mat3i_up_axis_label(mat3i_mul(r_left, r_fb)),
        "+X",
        "Op 2 (-X stand_left_up) + flip_front_to_back must put +X up"
    );
}

#[test]
fn mocha_exact_fixture_carries_op1_holes_and_slots_into_op2_and_op3_and_warns_when_from_setup_omitted() {
    // Matches user's exact test file where `from_setup: 2` is commented out on Op 3
    let src = mocha_source(r#"flip:       "flip_front_to_back""#);
    let res = compile_program_full(&src, Some("mitsubishi_m80"), None, None, Some(false), Some("high"));
    assert!(res.ok, "mocha compile failed:\n{}", res.validation.format_human());

    // Omitting `from_setup` defaults to Op 1 (+Z), so `flip_front_to_back` yields -Z != declared +X -> clear warning!
    let mismatch_warn = res
        .validation
        .diagnostics
        .iter()
        .find(|d| d.code == "CNC-M14" && d.rule == "setup_flip_axis_mismatch")
        .expect("Expected CNC-M14 setup_flip_axis_mismatch warning when from_setup is omitted on Op 3");
    assert!(
        mismatch_warn.message.contains("from_setup: 2") && mismatch_warn.message.contains("stand_right_up"),
        "Warning should suggest both from_setup: 2 and stand_right_up, got: {}",
        mismatch_warn.message
    );

    let sim = res.simulation.as_ref().expect("simulation");
    assert!(sim.ok && sim.collision_count == 0, "unexpected collisions: {:?}", sim.collisions);
    assert_eq!(sim.setups.len(), 3);

    let op1 = sim.setups[0].mill.as_ref().expect("Op 1 mill");
    let op2 = sim.setups[1].mill.as_ref().expect("Op 2 mill");
    let op3 = sim.setups[2].mill.as_ref().expect("Op 3 mill");

    assert_eq!(op1.from_setup, None);
    assert_eq!(op2.from_setup, Some(1));
    assert_eq!(op3.from_setup, Some(1), "Omitted from_setup on Op 3 must default to Setup 1");

    let v1 = op1.volumetric_mesh.as_ref().expect("Op 1 volumetric_mesh");
    let v2 = op2.volumetric_mesh.as_ref().expect("Op 2 volumetric_mesh");
    let v3 = op3.volumetric_mesh.as_ref().expect("Op 3 volumetric_mesh");

    assert!(v1.final_mesh.tri_count > 100);
    assert!(v2.final_mesh.tri_count > 200);
    assert!(v3.final_mesh.tri_count > 200);
    assert!(v2.final_mesh.edge_count > 16);
    assert!(v3.final_mesh.edge_count > 16);

    // 1. Op 1 (+Z): all 4 Base A slots are void down to -18mm, surrounding stock stays solid
    for &(sx, sy) in &[(-40.0, 13.0), (40.0, 13.0), (-40.0, -27.0), (40.0, -27.0)] {
        assert!(
            !v1.is_solid_at(sx, sy, -9.0),
            "Op 1 slot at ({sx}, {sy}, -9) must be void"
        );
    }
    assert!(v1.is_solid_at(0.0, 0.0, -9.0), "Op 1 solid between slots must remain metal");

    // 2. Op 2 (-X via stand_left_up): Base A sits on +X (+55..+71), Wall B on Fixed Jaw +Y (+33..+49)
    // Op 1's 4 slots (x = ±40 in Op 1 -> z = -20 and -100 in Op 2, depth 18mm from +71 -> +53)
    // MUST remain void on the +X vertical wall BOTH before and after Op 2 cuts!
    for &(sy, sz) in &[(13.0, -20.0), (13.0, -100.0), (-27.0, -20.0), (-27.0, -100.0)] {
        assert!(
            !v2.is_initial_solid_at(63.0, sy, sz),
            "Op 2 initial solid must carry Op 1 slot void at (+63, {sy}, {sz})"
        );
        assert!(
            !v2.is_solid_at(63.0, sy, sz),
            "Op 2 final solid must retain Op 1 slot void at (+63, {sy}, {sz})"
        );
    }
    // Solid Base A metal between the slots stays intact
    assert!(v2.is_solid_at(63.0, -7.0, -60.0), "Base A solid metal between slots must remain solid in Op 2");
    // Op 2's 40mm Left L-cavity and sloped center web are carved out
    assert!(!v2.is_solid_at(0.0, 0.0, -20.0), "Op 2 40mm Left L-cavity must be void");
    assert!(!v2.is_solid_at(-40.0, -40.0, -50.0), "Op 2 sloped center web (-40..-60.5mm) must be void");
    // Uncut Wall B on Fixed Jaw (+Y = +33..+49) and right half stay solid in Op 2
    assert!(v2.is_solid_at(0.0, 41.0, -20.0), "Wall B (+Y) must stay solid in Op 2");
    assert!(v2.is_solid_at(0.0, 0.0, -100.0), "Uncut right side must still be solid at end of Op 2");

    // 3. Op 3 (+X): retains Op 1's 4 slots (on -X wall), Op 2's Left L-cavity & web (on underside),
    // AND Op 3's Right L-cavity & web (on top)!
    for &(sy, sz) in &[(13.0, -20.0), (13.0, -100.0), (-27.0, -20.0), (-27.0, -100.0)] {
        assert!(
            !v3.is_initial_solid_at(-63.0, sy, sz),
            "Op 3 initial solid must carry Op 1 slot void on -X wall at (-63, {sy}, {sz})"
        );
        assert!(
            !v3.is_solid_at(-63.0, sy, sz),
            "Op 3 final solid must retain Op 1 slot void on -X wall at (-63, {sy}, {sz})"
        );
    }
    // Op 2's Left L-cavity (40mm from Left -> z = -80..-120 in Op 3) is ALREADY void from Op 3 start!
    assert!(!v3.is_initial_solid_at(0.0, 0.0, -100.0), "Op 3 must inherit Op 2 Left L-cavity on underside");
    assert!(!v3.is_solid_at(0.0, 0.0, -100.0), "Op 3 must retain Op 2 Left L-cavity on underside");
    // Op 2's sloped center web (z_op2 = -50 -> z_op3 = -70, x_op2 = -40 -> x_op3 = +40)
    assert!(!v3.is_initial_solid_at(40.0, -40.0, -70.0), "Op 3 must inherit Op 2 sloped web on underside");
    // Op 3's own Right L-cavity & sloped web on top
    assert!(!v3.is_solid_at(0.0, 0.0, -20.0), "Op 3 40mm Right L-cavity must be void");
    assert!(!v3.is_solid_at(40.0, -40.0, -50.0), "Op 3 sloped center web must be void");
    // Solid structural walls (Base A between slots, Wall B, center gusset rib) remain intact!
    assert!(v3.is_solid_at(-63.0, -7.0, -60.0), "Base A structural wall must remain solid in Op 3");
    assert!(v3.is_solid_at(0.0, 41.0, -60.0), "Wall B (+Y) must remain solid in Op 3");
    assert!(v3.is_solid_at(-20.0, 10.0, -60.0), "Center gusset web must remain solid in Op 3");
}

#[test]
fn mocha_with_explicit_from_setup_2_flip_left_to_right_has_zero_mismatch_and_full_carryover() {
    let src = mocha_source(
        r#"from_setup: 2
    flip:       "flip_left_to_right""#,
    );
    let res = compile_program_full(&src, Some("mitsubishi_m80"), None, None, Some(false), Some("standard"));
    assert!(res.ok, "mocha from_setup:2 failed:\n{}", res.validation.format_human());
    assert!(
        !res.validation
            .diagnostics
            .iter()
            .any(|d| d.rule == "setup_flip_axis_mismatch"),
        "Expected ZERO flip/axis mismatch warnings when from_setup: 2 + flip_left_to_right yields +X"
    );

    let sim = res.simulation.as_ref().expect("simulation");
    assert!(sim.ok && sim.collision_count == 0, "unexpected collisions: {:?}", sim.collisions);
    let op3 = sim.setups[2].mill.as_ref().expect("Op 3 mill");
    assert_eq!(op3.from_setup, Some(2));
    let v3 = op3.volumetric_mesh.as_ref().expect("Op 3 volumetric_mesh");
    // Op 1 slots on -X wall, Op 2 cavity on underside, Op 3 cavity on top
    assert!(!v3.is_solid_at(-63.0, 13.0, -20.0));
    assert!(!v3.is_solid_at(-63.0, -27.0, -100.0));
    assert!(!v3.is_solid_at(0.0, 0.0, -100.0));
    assert!(!v3.is_solid_at(0.0, 0.0, -20.0));
    assert!(v3.is_solid_at(-63.0, -7.0, -60.0));
}

#[test]
fn mocha_with_explicit_from_setup_2_flip_front_to_back_honors_exact_composed_orientation() {
    // Rolling Op 2 (-X up, Base A at +X, Wall B at +Y) front-over-back (180° about X)
    // puts +X up, keeps Base A at +X (+55..+71!), and flips Wall B to -Y (-49..-33)!
    let src = mocha_source(
        r#"from_setup: 2
    flip:       "flip_front_to_back""#,
    );
    let res = compile_program_full(&src, Some("mitsubishi_m80"), None, None, Some(false), Some("standard"));
    assert!(res.ok, "mocha from_setup:2 flip_front_to_back failed:\n{}", res.validation.format_human());
    assert!(
        !res.validation
            .diagnostics
            .iter()
            .any(|d| d.rule == "setup_flip_axis_mismatch"),
        "from_setup: 2 (-X) + flip_front_to_back legitimately yields +X with ZERO mismatch warning"
    );

    let sim = res.simulation.as_ref().expect("simulation");
    let op3 = sim.setups[2].mill.as_ref().expect("Op 3 mill");
    assert_eq!(op3.from_setup, Some(2));
    let v3 = op3.volumetric_mesh.as_ref().expect("Op 3 volumetric_mesh");

    // In Op 3's INITIAL solid (carrying Op 1 + Op 2 via R_2 * R_flip_fb):
    // Base A (Op 1's 4 slots) MUST be on +X (+63.0) with Y inverted (-13.0 and +27.0)!
    for &(sy, sz) in &[(-13.0, -20.0), (-13.0, -100.0), (27.0, -20.0), (27.0, -100.0)] {
        assert!(
            !v3.is_initial_solid_at(63.0, sy, sz),
            "Under from_setup:2 + flip_front_to_back, Op 1 slot must sit on +X wall at (+63, {sy}, {sz})"
        );
    }
    // Op 1 Base A is NOT on -X under flip_front_to_back (the opposite wall -63 at y=-13, z=-20 is solid raw stock before Op 3 cuts)
    assert!(
        v3.is_initial_solid_at(-63.0, -13.0, -20.0),
        "Opposite -X wall must be solid initially under flip_front_to_back from Op 2"
    );
}

#[test]
fn omitted_from_setup_on_op3_defaults_to_setup_1_not_setup_2() {
    let src = r#"clearnc v1
program "ThreeSetup_DefaultFromSetup1" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
  author:   engineer
}
stock {
  form: block
  size: (100mm, 80mm, 40mm)
}
tools {
  tool em10 { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 30mm, reach: 45mm, center_cutting: true }
}
contour top_pkt  { rect center: (0mm, 15mm), size: (30mm, 20mm), corner_rad: 5mm }
contour side_pkt { rect center: (0mm, 0mm),  size: (16mm, 20mm), corner_rad: 4mm }
contour bot_pkt  { rect center: (20mm, 0mm), size: (24mm, 20mm), corner_rad: 5mm }

setup "Op 1 - Top (+Z)" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -32mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Top pocket" {
    pocket { tool: em10, boundary: top_pkt, z_top: 0mm, z_bottom: -10mm, step_down: 5mm, step_over: 45%, speed: 8000 rpm, feed: 1200 mm/min, coolant: flood }
  }
}

setup "Op 2 - Left Side (-X)" (axis: -X) {
  workholding { type: vise, from_setup: 1, flip: "stand_left_up", jaw_top_z: -80mm }
  datum { work_offset: "G55", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Side pocket" {
    pocket { tool: em10, boundary: side_pkt, z_top: 0mm, z_bottom: -12mm, step_down: 4mm, step_over: 45%, speed: 8000 rpm, feed: 1200 mm/min, coolant: flood }
  }
}

setup "Op 3 - Bottom (-Z) Omitting from_setup" (axis: -Z) {
  workholding { type: vise, flip: "flip_front_to_back", jaw_top_z: -32mm }
  datum { work_offset: "G56", part_thickness: 40mm, x_zero: stock_center, y_zero: stock_center, z_zero: finished_bottom_face }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Bottom pocket" {
    pocket { tool: em10, boundary: bot_pkt, z_top: 0mm, z_bottom: -8mm, step_down: 4mm, step_over: 45%, speed: 8000 rpm, feed: 1200 mm/min, coolant: flood }
  }
}
"#;
    let res = compile_program_full(src, Some("mitsubishi_m80"), None, None, Some(false), Some("standard"));
    assert!(res.ok, "3-setup default from_setup=1 failed:\n{}", res.validation.format_human());
    assert!(
        !res.validation
            .diagnostics
            .iter()
            .any(|d| d.rule == "setup_flip_axis_mismatch"),
        "Op 3 omitting from_setup defaults to Op 1 (+Z), so flip_front_to_back -> -Z must have ZERO mismatch warnings"
    );

    let sim = res.simulation.as_ref().expect("simulation");
    assert!(sim.ok && sim.collision_count == 0, "collisions: {:?}", sim.collisions);
    let op3 = sim.setups[2].mill.as_ref().expect("Op 3 mill");
    assert_eq!(op3.from_setup, Some(1));
    let v3 = op3.volumetric_mesh.as_ref().expect("Op 3 volumetric_mesh");
    // Op 1 top pocket at (0, +15) -> under flip_front_to_back sits on Op 3 underside at (0, -15, -35)
    assert!(!v3.is_solid_at(0.0, -15.0, -35.0), "Op 1 top pocket must be preserved on Op 3 underside");
    // Op 2 left-side pocket (px = -50..-38, py = -10..10, pz = -8..+8) -> in Op 3 (-Z, x stays): sx = -44, sy = 0, sz = -20
    assert!(!v3.is_solid_at(-44.0, 0.0, -20.0), "Op 2 left-side pocket must ALSO be preserved in Op 3");
    // Op 3 bottom pocket at (20, 0, -4)
    assert!(!v3.is_solid_at(20.0, 0.0, -4.0), "Op 3 bottom pocket must be void");
    // Solid interior stays metal
    assert!(v3.is_solid_at(0.0, 25.0, -20.0), "Uncut interior must stay solid");
}

#[test]
fn pure_two_sided_sensor_bracket_keeps_volumetric_mesh_none_with_zero_regression() {
    let p = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("examples")
        .join("sensor_bracket_mill3.cnc");
    let src = std::fs::read_to_string(&p).expect("read sensor_bracket_mill3.cnc");
    let res = compile_program_full(&src, Some("mitsubishi_m80"), None, None, Some(false), Some("high"));
    assert!(res.ok, "sensor_bracket failed:\n{}", res.validation.format_human());
    let gv = res.gcode_verification.as_ref().expect("gcode_verify");
    assert!(gv.ok && gv.part_gouges_total == 0);
    let sim = res.simulation.as_ref().expect("simulation");
    assert!(sim.ok && sim.collision_count == 0);
    assert!(
        sim.setups[0].mill.as_ref().unwrap().volumetric_mesh.is_none(),
        "Pure +Z/-Z 2-sided program must keep volumetric_mesh = None"
    );
    assert!(
        sim.setups[1].mill.as_ref().unwrap().volumetric_mesh.is_none(),
        "Pure +Z/-Z 2-sided program must keep volumetric_mesh = None"
    );
}
