//! Regression tests for multi-setup 3D volumetric & 2.5D CAD Solid profile carryover.
//!
//! Covers:
//! 1. 4-setup L-bracket (concave polygon `profile_outside` in Op 1 -> Op 2 `+Y` -> Op 3 `-X` -> Op 4 `+X`):
//!    zero floating exterior scrap slabs in Op 2/3/4 `volumetric_mesh` AND exact Z-alignment
//!    when Op 1 trimmed a face via `profile_outside` (no `face_mill` in Op 2/3/4).
//! 2. Same-side reclamp (`+Z -> +Z`): Op 1 `profile_outside`, blind & through `pocket`, and
//!    holes are 100% preserved in Op 2 `cad` (`inherited_same_side: true`) & `volumetric_mesh`.
//! 3. 3-setup chain (`Op 1 (+Z) -> Op 2 (-Z) -> Op 3 (+Z)`): Op 1 outer profile, pockets, and
//!    through-holes carry cumulatively all the way into Op 3.
//! 4. Partial-depth Op 1 `profile_outside` flipped to Op 2 (`-Z`): exact `inherited_z_split`
//!    step shoulder and zero detached lower corner scrap in both `volumetric_mesh` and heightfield.
//! 5. Polygon billet with 90° side flip: `volumetric_mesh` is populated with exact polygon
//!    contour mask and carries Op 1 cuts into Op 2.
//! 6. Multiple `profile_outside` contours (stepped tiers) in `inherited_outers` AND `z_zero: stock_top`
//!    Z-alignment without double-shifting previously faced faces.

use clearnc::compile_program_full;
use clearnc::simulate::HEIGHT_SCALE_MM;

fn decode_b64_heights(b64: &str) -> Vec<f64> {
    let mut vals = Vec::new();
    let mut buf: u32 = 0;
    let mut bits: u32 = 0;
    let mut bytes = Vec::with_capacity(b64.len() * 3 / 4);
    for ch in b64.bytes() {
        let v = match ch {
            b'A'..=b'Z' => ch - b'A',
            b'a'..=b'z' => ch - b'a' + 26,
            b'0'..=b'9' => ch - b'0' + 52,
            b'+' => 62,
            b'/' => 63,
            b'=' => break,
            _ => continue,
        };
        buf = (buf << 6) | (v as u32);
        bits += 6;
        if bits >= 8 {
            bits -= 8;
            bytes.push(((buf >> bits) & 0xff) as u8);
        }
    }
    for chunk in bytes.chunks_exact(2) {
        let q = i16::from_le_bytes([chunk[0], chunk[1]]);
        vals.push((q as f64) * HEIGHT_SCALE_MM);
    }
    vals
}

fn sample_grid(
    heights: &[f64],
    stock_min: [f64; 3],
    stock_max: [f64; 3],
    nx: usize,
    ny: usize,
    x: f64,
    y: f64,
) -> f64 {
    let dx = (stock_max[0] - stock_min[0]) / (nx as f64);
    let dy = (stock_max[1] - stock_min[1]) / (ny as f64);
    let ix = (((x - stock_min[0]) / dx).floor() as isize).clamp(0, (nx - 1) as isize) as usize;
    let iy = (((y - stock_min[1]) / dy).floor() as isize).clamp(0, (ny - 1) as isize) as usize;
    heights[iy * nx + ix]
}

#[test]
fn l_bracket_4setup_polygon_outer_profile_zero_floating_scrap_and_exact_z_alignment() {
    // Raw stock: 120(X) x 110(Y) x 60(Z) -> canonical X[-60,+60], Y[-55,+55], Z[-30,+30].
    // Op 1 (+Z): faces 2.0mm (+Z -> +28.0) and profiles concave L-bracket `l_outer` down to -35mm
    //   (canonical Z in [-7.0, +28.0]):
    //   - +Y wall trimmed from +55.0 -> +48.0 (7.0mm removed by profile_outside!)
    //   - -X wall trimmed from -60.0 -> -52.0 (8.0mm removed by profile_outside!)
    //   - +X wall trimmed from +60.0 -> +52.0 (8.0mm removed by profile_outside!)
    //   - Large concave cutout in front-right quadrant: X in [+5, +60], Y in [-55, -5]
    // Op 2 (+Y, stand_back_up, z_zero: finished_top_face, NO face_mill):
    //   Local X = +canon X, Local Y = -canon Z, Local Z = +canon Y - 48.0!
    // Op 3 (-X, stand_left_up, z_zero: finished_top_face, NO face_mill):
    //   Local Z = -canon X - 52.0 (so canon X = -52.0 sits at exact Local Z = 0.0!)
    // Op 4 (+X, stand_right_up, z_zero: finished_top_face, NO face_mill):
    //   Local Z = +canon X - 52.0 (so canon X = +52.0 sits at exact Local Z = 0.0!)
    let src = r#"
clearnc v1

program "LBracket_4Setup_VolumetricCarryover" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
  author:   engineer
}

stock {
  form: block
  size: (120mm, 110mm, 60mm)
}

tools {
  tool fm50  { pocket: 1, type: face_mill,     dia: 50mm, flutes: 5, reach: 40mm }
  tool em12  { pocket: 2, type: flat_end_mill, dia: 12mm, flutes: 3, flute_len: 42mm, reach: 50mm, center_cutting: true }
  tool dr8   { pocket: 3, type: twist_drill,   dia: 8mm,  max_depth: 35mm }
}

contour l_outer {
  polygon points: [
    (-52mm, -45mm),
    (  5mm, -45mm),
    (  5mm,  -5mm),
    ( 52mm,  -5mm),
    ( 52mm,  48mm),
    (-52mm,  48mm)
  ]
}

safety {
  retract_z:     30mm
  clearance_z:   2mm
  cut_direction: climb
}

setup "Op 1 - Top (+Z) Face + L-Bracket Outer Profile" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -42mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }

  step "Face top (-2mm)" {
    face_mill { tool: fm50, from_z: 2mm, to_z: 0mm, step_down: 2mm, step_over: 65%, speed: 3000 rpm, feed: 1000 mm/min, coolant: flood }
  }
  step "Profile concave L-bracket outer (-35mm)" {
    profile_outside { tool: em12, contour: l_outer, z_top: 0mm, z_bottom: -35mm, step_down: 7mm, speed: 5000 rpm, feed: 800 mm/min, coolant: flood }
  }
}

setup "Op 2 - Back (+Y) Side Drill (no face_mill)" (axis: +Y) {
  workholding { type: vise, from_setup: 1, flip: "stand_back_up", jaw_top_z: -75mm }
  datum { work_offset: "G55", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }

  step "Drill back face" {
    drill { tool: dr8, at: [(-20mm, -10mm)], z_top: 0mm, depth: 12mm, peck: 4mm, speed: 2400 rpm, feed: 240 mm/min, coolant: flood }
  }
}

setup "Op 3 - Left (-X) Side Drill (no face_mill)" (axis: -X) {
  workholding { type: vise, from_setup: 1, flip: "stand_left_up", jaw_top_z: -80mm }
  datum { work_offset: "G56", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }

  step "Drill left face" {
    drill { tool: dr8, at: [(10mm, 20mm)], z_top: 0mm, depth: 12mm, peck: 4mm, speed: 2400 rpm, feed: 240 mm/min, coolant: flood }
  }
}

setup "Op 4 - Right (+X) Side Drill (no face_mill)" (axis: +X) {
  workholding { type: vise, from_setup: 1, flip: "stand_right_up", jaw_top_z: -80mm }
  datum { work_offset: "G57", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }

  step "Drill right face" {
    drill { tool: dr8, at: [(-10mm, 20mm)], z_top: 0mm, depth: 12mm, peck: 4mm, speed: 2400 rpm, feed: 240 mm/min, coolant: flood }
  }
}
"#;

    let res = compile_program_full(src, Some("mitsubishi_m80"), None, None, Some(false), Some("standard"));
    assert!(res.ok, "4-setup L-bracket failed:\n{}", res.validation.format_human());
    let sim = res.simulation.as_ref().expect("simulation present");
    assert!(sim.ok && sim.collision_count == 0, "expected 0 collisions: {:?}", sim.collisions);
    assert_eq!(sim.setups.len(), 4);

    // Op 2 (+Y, stand_back_up): canon +Y=+48 -> local Z=0.0; canon +Z=+10 -> local Y=-10.0.
    let vm2 = sim.setups[1]
        .mill
        .as_ref()
        .and_then(|m| m.volumetric_mesh.as_ref())
        .expect("Op 2 volumetric_mesh present");
    // Exact Z-alignment: trimmed 7mm scrap at local Z=+3.5 (canon Y=+51.5) MUST be void,
    // while real part body just below finished face at local Z=-3.0 (canon Y=+45.0) MUST be solid!
    assert!(
        !vm2.is_initial_solid_at(-20.0, -10.0, 3.5),
        "Op 2 Z-alignment: region at Z=+3.5mm (7mm trimmed off +Y in Op 1) must be air!"
    );
    assert!(
        vm2.is_initial_solid_at(-20.0, -10.0, -3.0),
        "Op 2 Z-alignment: L-bracket body at Z=-3.0mm (canon Y=+45) must be solid!"
    );
    // Zero floating exterior scrap slab in the big front-right L-bracket cutout:
    // canon (X=+35, Y=-30, Z=+10) -> Op 2 local (X=+35, Y=-10, Z=-78)
    assert!(
        !vm2.is_initial_solid_at(35.0, -10.0, -78.0),
        "Op 2 must have ZERO floating exterior scrap in L-bracket front-right cutout!"
    );
    assert!(
        !vm2.is_initial_solid_at(-57.0, -10.0, -20.0),
        "Op 2 must have ZERO floating exterior scrap outside trimmed -X wall!"
    );
    // Real L-bracket leg at canon (X=-25, Y=-25, Z=+10) -> Op 2 local (-25, -10, -73) stays solid!
    assert!(
        vm2.is_initial_solid_at(-25.0, -10.0, -73.0),
        "Op 2 must preserve real L-bracket front-left leg!"
    );
    // Op 2 drill hole at (-20, -10) depth 12mm is carved in final grid
    assert!(
        !vm2.is_solid_at(-20.0, -10.0, -6.0),
        "Op 2 drilled hole at (-20, -10, -6) must be carved void!"
    );

    // Op 3 (-X, stand_left_up): Op 1 trimmed -X by 8.0mm (-60 -> -52 -> local Z=0.0)
    // stand_left_up: local X = +canon Z, local Y = +canon Y, local Z = -canon X - 52.0
    let vm3 = sim.setups[2]
        .mill
        .as_ref()
        .and_then(|m| m.volumetric_mesh.as_ref())
        .expect("Op 3 volumetric_mesh present");
    assert!(
        !vm3.is_initial_solid_at(10.0, 20.0, 4.0),
        "Op 3 Z-alignment: trimmed 8mm -X scrap at local Z=+4.0 must be air!"
    );
    assert!(
        vm3.is_initial_solid_at(10.0, 20.0, -3.0),
        "Op 3 Z-alignment: real part body just below finished -X face at Z=-3.0 must be solid!"
    );
    // Front-right cutout canon (X=+35, Y=-30, Z=+10) -> Op 3 local (X=+10, Y=-30, Z=-87)
    assert!(
        !vm3.is_initial_solid_at(10.0, -30.0, -87.0),
        "Op 3 must have ZERO floating exterior scrap in L-bracket cutout!"
    );

    // Op 4 (+X, stand_right_up): Op 1 trimmed +X by 8.0mm (+60 -> +52 -> local Z=0.0)
    // stand_right_up: local X = -canon Z, local Y = +canon Y, local Z = +canon X - 52.0
    let vm4 = sim.setups[3]
        .mill
        .as_ref()
        .and_then(|m| m.volumetric_mesh.as_ref())
        .expect("Op 4 volumetric_mesh present");
    assert!(
        !vm4.is_initial_solid_at(-10.0, 20.0, 4.0),
        "Op 4 Z-alignment: trimmed 8mm +X scrap at local Z=+4.0 must be air!"
    );
    assert!(
        vm4.is_initial_solid_at(-10.0, 20.0, -3.0),
        "Op 4 Z-alignment: real part body just below finished +X face at Z=-3.0 must be solid!"
    );
    // Front-right cutout canon (X=+35, Y=-30, Z=+10) -> Op 4 local (X=-10, Y=-30, Z=-17)
    assert!(
        !vm4.is_initial_solid_at(-10.0, -30.0, -17.0),
        "Op 4 must have ZERO floating exterior scrap in L-bracket cutout!"
    );
}

#[test]
fn same_side_reclamp_preserves_outer_profile_and_pocket_in_cad_and_volumetric() {
    let src = r#"
clearnc v1

program "SameSide_Reclamp_Carryover" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
  author:   engineer
}

stock {
  form: block
  size: (100mm, 80mm, 20mm)
}

tools {
  tool fm50 { pocket: 1, type: face_mill,     dia: 50mm, flutes: 4, reach: 40mm }
  tool em10 { pocket: 2, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 28mm, reach: 40mm, center_cutting: true }
  tool dr8  { pocket: 3, type: twist_drill,   dia: 8mm,  max_depth: 30mm }
}

contour outer_c { rect center: (0mm, 0mm), size: (84mm, 64mm), corner_rad: 5mm }
contour pkt_c   { rect center: (-15mm, 0mm), size: (30mm, 24mm), corner_rad: 4mm }
contour pkt2_c  { rect center: (20mm, 0mm),  size: (24mm, 24mm), corner_rad: 4mm }

safety {
  retract_z:     25mm
  clearance_z:   2mm
  cut_direction: climb
}

setup "Op 1 - Top (+Z) Outer + Pocket + Holes" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -15mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }

  step "Face top" {
    face_mill { tool: fm50, from_z: 1mm, to_z: 0mm, step_down: 1mm, step_over: 65%, speed: 3000 rpm, feed: 900 mm/min, coolant: flood }
  }
  step "Profile outer" {
    profile_outside { tool: em10, contour: outer_c, z_top: 0mm, z_bottom: -14mm, step_down: 5mm, speed: 5000 rpm, feed: 700 mm/min, coolant: flood }
  }
  step "Blind pocket" {
    pocket { tool: em10, boundary: pkt_c, z_top: 0mm, z_bottom: -8mm, step_down: 4mm, step_over: 45%, entry: helix(dia: 6mm, ramp: 2deg), speed: 5000 rpm, feed: 650 mm/min, coolant: flood }
  }
  step "Blind & through holes" {
    drill { tool: dr8, at: [(25mm, 18mm)], z_top: 0mm, depth: 8mm, peck: 4mm, speed: 2400 rpm, feed: 240 mm/min, coolant: flood }
    drill { tool: dr8, at: [(-25mm, -18mm)], z_top: 0mm, depth: 20mm, peck: 5mm, speed: 2400 rpm, feed: 240 mm/min, coolant: flood }
  }
}

setup "Op 2 - Same-Side Reclamp (+Z -> +Z)" (axis: +Z) {
  workholding { type: vise, from_setup: 1, flip: "none", jaw_top_z: -15mm }
  datum { work_offset: "G55", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }

  step "Op 2 pocket" {
    pocket { tool: em10, boundary: pkt2_c, z_top: 0mm, z_bottom: -6mm, step_down: 3mm, step_over: 45%, entry: helix(dia: 6mm, ramp: 2deg), speed: 5000 rpm, feed: 650 mm/min, coolant: flood }
  }
}
"#;

    let res = compile_program_full(src, Some("mitsubishi_m80"), None, None, Some(false), Some("standard"));
    assert!(res.ok, "same-side reclamp failed:\n{}", res.validation.format_human());
    let sim = res.simulation.as_ref().expect("simulation present");
    assert!(sim.ok && sim.collision_count == 0, "expected 0 collisions: {:?}", sim.collisions);

    let m2 = sim.setups[1].mill.as_ref().expect("Op 2 mill");
    let cad2 = m2.cad.as_ref().expect("Op 2 cad");
    assert!(cad2.inherited_same_side, "Op 2 +Z -> +Z must set inherited_same_side = true");
    assert!(cad2.inherited_outer.is_some(), "Op 2 same-side must preserve Op 1 outer_profile");
    assert_eq!(cad2.inherited_outers.len(), 1, "Op 2 must carry inherited_outers");
    assert_eq!(cad2.inherited_z_split, Some(-14.0), "Same-side inherited_z_split must equal outer z_bottom (-14.0)");
    assert_eq!(cad2.inherited_bottom_pockets.len(), 1, "Op 2 same-side must preserve Op 1 blind pocket");
    assert!((cad2.inherited_bottom_pockets[0].z_bottom - (-8.0)).abs() < 0.05);
    assert!((cad2.inherited_bottom_pockets[0].z_top - 0.0).abs() < 0.05);
    assert_eq!(cad2.inherited_through_holes.len(), 1, "Op 2 same-side must preserve through hole");
    assert_eq!(cad2.inherited_blind_holes.len(), 1, "Op 2 same-side must preserve blind hole");
    assert!((cad2.inherited_blind_holes[0].x - 25.0).abs() < 0.05);
    assert!((cad2.inherited_blind_holes[0].depth - 8.0).abs() < 0.05);

    // Volumetric 3D mesh must also be populated for +Z -> +Z and preserve Op 1 outer profile + pocket
    let vm2 = m2.volumetric_mesh.as_ref().expect("Op 2 volumetric_mesh present for same-side reclamp");
    assert!(!vm2.is_initial_solid_at(47.0, 0.0, -5.0), "Exterior outside Op 1 outer_profile must be air");
    assert!(!vm2.is_initial_solid_at(-15.0, 0.0, -4.0), "Inside Op 1 blind pocket must be air");
    assert!(vm2.is_initial_solid_at(-15.0, 0.0, -13.0), "Solid floor below Op 1 blind pocket must remain");
    assert!(vm2.is_initial_solid_at(20.0, 0.0, -3.0), "Op 2 pocket region starts solid before Op 2 cuts");
    assert!(!vm2.is_solid_at(20.0, 0.0, -3.0), "Op 2 pocket region is carved void at end of Op 2");
}

#[test]
fn three_setup_chain_preserves_op1_features_into_op3() {
    let src = r#"
clearnc v1

program "ThreeSetup_Chain_Carryover" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
  author:   engineer
}

stock {
  form: block
  size: (100mm, 80mm, 22mm)
}

tools {
  tool fm50 { pocket: 1, type: face_mill,     dia: 50mm, flutes: 4, reach: 40mm }
  tool em10 { pocket: 2, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 28mm, reach: 40mm, center_cutting: true }
  tool dr8  { pocket: 3, type: twist_drill,   dia: 8mm,  max_depth: 30mm }
}

contour outer_c { rect center: (0mm, 0mm), size: (88mm, 68mm), corner_rad: 4mm }
contour pkt1_c  { rect center: (-18mm, 0mm), size: (24mm, 20mm), corner_rad: 3mm }
contour pkt2_c  { rect center: (18mm, 0mm),  size: (20mm, 20mm), corner_rad: 3mm }

safety {
  retract_z:     25mm
  clearance_z:   2mm
  cut_direction: climb
}

setup "Op 1 - Top (+Z)" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -18mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }

  step "Face top" {
    face_mill { tool: fm50, from_z: 1mm, to_z: 0mm, step_down: 1mm, step_over: 65%, speed: 3000 rpm, feed: 900 mm/min, coolant: flood }
  }
  step "Profile outer" {
    profile_outside { tool: em10, contour: outer_c, z_top: 0mm, z_bottom: -16.5mm, step_down: 5.5mm, speed: 5000 rpm, feed: 700 mm/min, coolant: flood }
  }
  step "Op 1 pocket & through hole" {
    pocket { tool: em10, boundary: pkt1_c, z_top: 0mm, z_bottom: -5mm, step_down: 2.5mm, step_over: 45%, entry: helix(dia: 6mm, ramp: 2deg), speed: 5000 rpm, feed: 650 mm/min, coolant: flood }
    drill  { tool: dr8,  at: [(25mm, 18mm)], z_top: 0mm, depth: 18mm, peck: 5mm, speed: 2400 rpm, feed: 240 mm/min, coolant: flood }
  }
}

setup "Op 2 - Bottom (-Z)" (axis: -Z) {
  workholding { type: vise, from_setup: 1, flip: "flip_front_to_back", parallels_top_z: -16mm, jaw_top_z: -8mm }
  datum { work_offset: "G55", part_thickness: 16mm, x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }

  step "Face off carrier tab" {
    face_mill { tool: fm50, from_z: 5mm, to_z: 0mm, step_down: 2.5mm, step_over: 65%, speed: 3000 rpm, feed: 900 mm/min, coolant: flood }
  }
  step "Op 2 blind pocket" {
    pocket { tool: em10, boundary: pkt2_c, z_top: 0mm, z_bottom: -4mm, step_down: 2mm, step_over: 45%, entry: helix(dia: 6mm, ramp: 2deg), speed: 5000 rpm, feed: 650 mm/min, coolant: flood }
  }
}

setup "Op 3 - Back to Top (+Z) from Op 2" (axis: +Z) {
  workholding { type: vise, from_setup: 2, flip: "flip_front_to_back", parallels_top_z: -16mm, jaw_top_z: -8mm }
  datum { work_offset: "G56", part_thickness: 16mm, x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }

  step "Op 3 finish hole" {
    drill { tool: dr8, at: [(0mm, -18mm)], z_top: 0mm, depth: 10mm, peck: 5mm, speed: 2400 rpm, feed: 240 mm/min, coolant: flood }
  }
}
"#;

    let res = compile_program_full(src, Some("mitsubishi_m80"), None, None, Some(false), Some("standard"));
    assert!(res.ok, "3-setup chain failed:\n{}", res.validation.format_human());
    let sim = res.simulation.as_ref().expect("simulation present");
    assert!(sim.ok && sim.collision_count == 0, "expected 0 collisions: {:?}", sim.collisions);
    assert_eq!(sim.setups.len(), 3);

    let m3 = sim.setups[2].mill.as_ref().expect("Op 3 mill");
    let cad3 = m3.cad.as_ref().expect("Op 3 cad");
    // Op 1's outer profile survived Op 1 -> Op 2 -> Op 3!
    assert!(cad3.inherited_outer.is_some(), "Op 3 must preserve Op 1 outer_profile across Op 2");
    assert!(!cad3.inherited_outers.is_empty(), "Op 3 must carry inherited_outers from Op 1");
    // Op 1's through hole at (25, 18) flipped to (25, -18) in Op 2 and back to (25, 18) in Op 3!
    assert!(
        cad3.inherited_through_holes
            .iter()
            .any(|h| (h.x - 25.0).abs() < 0.2 && (h.y - 18.0).abs() < 0.2),
        "Op 3 must preserve Op 1 through hole at (25, 18), got {:?}",
        cad3.inherited_through_holes
    );
    // Op 2's blind pocket at (18, 0) flipped to Op 3's underside (`inherited_bottom_pockets`)
    assert_eq!(cad3.inherited_bottom_pockets.len(), 1, "Op 3 must carry Op 2 blind pocket on underside");
    // Op 1's blind pocket at (-18, 0) flipped back to Op 3's TOP face at segment 0!
    assert!(
        cad3.events.iter().any(|ev| matches!(ev, clearnc::simulate::CadMillEvent::Pocket { at_segment: 0, .. })),
        "Op 3 must restore Op 1 top-face blind pocket back onto Op 3 top face!"
    );

    // Volumetric mesh in Op 3 also preserves Op 1 outer silhouette, Op 1 pocket, Op 1 through hole, and Op 2 underside pocket
    let vm3 = m3.volumetric_mesh.as_ref().expect("Op 3 volumetric_mesh present");
    assert!(!vm3.is_initial_solid_at(48.0, 0.0, -8.0), "Op 3 exterior outside Op 1 outer_profile must be air");
    assert!(!vm3.is_initial_solid_at(-18.0, 0.0, -2.5), "Op 3 must preserve Op 1 top pocket cavity");
    assert!(!vm3.is_initial_solid_at(25.0, 18.0, -8.0), "Op 3 must preserve Op 1 through hole");
    assert!(!vm3.is_initial_solid_at(18.0, 0.0, -14.0), "Op 3 must preserve Op 2 underside pocket cavity");
}

#[test]
fn partial_depth_op1_outer_profile_op2_z_split_and_zero_floating_corner_scrap() {
    // Stock: 106 x 86 x 20. Op 1 faces 1mm -> 19mm. Op 1 profiles 88x68 ONLY down to -8.0mm
    // (partial depth on a 16mm finished part!).
    // Op 2 (-Z, part_thickness: 16mm): faces off 3mm carrier tab (from_z: 3mm -> 0mm).
    // Expected in Op 2:
    // - `inherited_z_split == Some(-8.0)` (exact shoulder at -16 - (-8) = -8.0, NOT 0.0!)
    // - Lower band [-16, -8] outside 88x68 is AIR (zero floating corner scrap!)
    // - Upper band [-8, 0] outside 88x68 is SOLID (unprofiled shoulder preserved!)
    let src = r#"
clearnc v1

program "PartialDepth_OuterProfile_Op2" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
  author:   engineer
}

stock {
  form: block
  size: (106mm, 86mm, 20mm)
}

tools {
  tool fm50 { pocket: 1, type: face_mill,     dia: 50mm, flutes: 4, reach: 40mm }
  tool em12 { pocket: 2, type: flat_end_mill, dia: 12mm, flutes: 3, flute_len: 28mm, reach: 40mm, center_cutting: true }
}

contour step_outer { rect center: (0mm, 0mm), size: (88mm, 68mm), corner_rad: 4mm }

safety {
  retract_z:     25mm
  clearance_z:   2mm
  cut_direction: climb
}

setup "Op 1 - Partial-Depth Outer Profile (-8mm)" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -12mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }

  step "Face top" {
    face_mill { tool: fm50, from_z: 1mm, to_z: 0mm, step_down: 1mm, step_over: 65%, speed: 3000 rpm, feed: 900 mm/min, coolant: flood }
  }
  step "Partial outer profile (-8mm)" {
    profile_outside { tool: em12, contour: step_outer, z_top: 0mm, z_bottom: -8mm, step_down: 4mm, speed: 5000 rpm, feed: 700 mm/min, coolant: flood }
  }
}

setup "Op 2 - Flipped Bottom (-Z)" (axis: -Z) {
  workholding { type: vise, from_setup: 1, flip: "flip_front_to_back", parallels_top_z: -16mm, jaw_top_z: -5mm }
  datum { work_offset: "G55", part_thickness: 16mm, x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }

  step "Face carrier tab" {
    face_mill { tool: fm50, from_z: 3mm, to_z: 0mm, step_down: 1.5mm, step_over: 65%, speed: 3000 rpm, feed: 900 mm/min, coolant: flood }
  }
}
"#;

    let res = compile_program_full(src, Some("mitsubishi_m80"), None, None, Some(false), Some("high"));
    assert!(res.ok, "partial-depth outer profile failed:\n{}", res.validation.format_human());
    let sim = res.simulation.as_ref().expect("simulation present");
    assert!(sim.ok && sim.collision_count == 0, "expected 0 collisions: {:?}", sim.collisions);

    let m2 = sim.setups[1].mill.as_ref().expect("Op 2 mill");
    let cad2 = m2.cad.as_ref().expect("Op 2 cad");
    assert!(cad2.inherited_outer.is_some());
    assert_eq!(
        cad2.inherited_z_split,
        Some(-8.0),
        "Partial-depth Op 1 outer (-8mm on 16mm part) must produce inherited_z_split = Some(-8.0), got {:?}",
        cad2.inherited_z_split
    );
    assert_eq!(cad2.inherited_outers.len(), 1);
    assert!((cad2.inherited_outers[0].z_bottom - (-16.0)).abs() < 0.05);
    assert!((cad2.inherited_outers[0].z_top - (-8.0)).abs() < 0.05);

    // 2.5D heightfield: far billet corner (51, 41) has detached lower corner scrap lifted to -8.0,
    // while upper unprofiled shoulder [-8, 0] stays solid up to Z=0.0!
    let bot_b64 = m2.bottom_z_b64.as_ref().expect("Op 2 bottom_z_b64 present");
    let bot_grid = decode_b64_heights(bot_b64);
    let final_grid = decode_b64_heights(&m2.final_z_b64);
    let corner_bot = sample_grid(&bot_grid, m2.stock_min, m2.stock_max, m2.nx, m2.ny, 51.0, 41.0);
    let corner_top = sample_grid(&final_grid, m2.stock_min, m2.stock_max, m2.nx, m2.ny, 51.0, 41.0);
    assert!(
        (corner_bot - (-8.0)).abs() < 0.2,
        "Detached lower corner scrap below Z=-8 must be cleaned (bottom_z ≈ -8.0), got {corner_bot:.2}"
    );
    assert!(
        (corner_top - 0.0).abs() < 0.1,
        "Unprofiled upper shoulder [-8, 0] must remain intact up to Z=0.0, got {corner_top:.2}"
    );
}

#[test]
fn polygon_billet_with_90deg_side_flip_populates_volumetric_mesh_and_carries_cuts() {
    // True L-shaped polygon stock (not a rectangle!) with Op 1 pocket + hole -> Op 2 (+Y) 90° side flip.
    let src = r#"
clearnc v1

program "PolygonBillet_SideFlip_Volumetric" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
  author:   engineer
}

stock {
  form: polygon
  points: [
    (-50mm, -40mm),
    ( 10mm, -40mm),
    ( 10mm,   0mm),
    ( 50mm,   0mm),
    ( 50mm,  40mm),
    (-50mm,  40mm)
  ]
  thickness: 44mm
}

tools {
  tool fm50 { pocket: 1, type: face_mill,     dia: 50mm, flutes: 5, reach: 40mm }
  tool em10 { pocket: 2, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 30mm, reach: 40mm, center_cutting: true }
  tool dr8  { pocket: 3, type: twist_drill,   dia: 8mm,  max_depth: 35mm }
}

contour top_pkt { rect center: (-20mm, 15mm), size: (24mm, 20mm), corner_rad: 3mm }

safety {
  retract_z:     30mm
  clearance_z:   2mm
  cut_direction: climb
}

setup "Op 1 - Top (+Z) Face + Pocket + Hole" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -30mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }

  step "Face top (-2mm)" {
    face_mill { tool: fm50, from_z: 2mm, to_z: 0mm, step_down: 2mm, step_over: 65%, speed: 3000 rpm, feed: 1000 mm/min, coolant: flood }
  }
  step "Pocket & through hole" {
    pocket { tool: em10, boundary: top_pkt, z_top: 0mm, z_bottom: -14mm, step_down: 5mm, step_over: 45%, entry: helix(dia: 6mm, ramp: 2deg), speed: 5000 rpm, feed: 700 mm/min, coolant: flood }
    drill  { tool: dr8,  at: [(30mm, 20mm)], z_top: 0mm, depth: 25mm, peck: 5mm, speed: 2400 rpm, feed: 240 mm/min, coolant: flood }
  }
}

setup "Op 2 - Back (+Y) 90deg Side Flip" (axis: +Y) {
  workholding { type: vise, from_setup: 1, flip: "stand_back_up", jaw_top_z: -60mm }
  datum { work_offset: "G55", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }

  step "Skim back face (-2mm)" {
    face_mill { tool: fm50, from_z: 2mm, to_z: 0mm, step_down: 2mm, step_over: 65%, speed: 3000 rpm, feed: 1000 mm/min, coolant: flood }
  }
}
"#;

    let res = compile_program_full(src, Some("mitsubishi_m80"), None, None, Some(false), Some("standard"));
    assert!(res.ok, "polygon billet 90° side flip failed:\n{}", res.validation.format_human());
    let sim = res.simulation.as_ref().expect("simulation present");
    assert!(sim.ok && sim.collision_count == 0, "expected 0 collisions: {:?}", sim.collisions);

    // Polygon billet MUST populate volumetric_mesh on Op 1 and Op 2!
    let vm1 = sim.setups[0]
        .mill
        .as_ref()
        .and_then(|m| m.volumetric_mesh.as_ref())
        .expect("Op 1 polygon billet must populate volumetric_mesh");
    // Empty quadrant of the L-shaped polygon stock (X=+35, Y=-25) starts empty!
    assert!(!vm1.is_initial_solid_at(35.0, -25.0, -10.0), "Polygon billet cutout must start void in Op 1");
    assert!(vm1.is_initial_solid_at(-20.0, -20.0, -10.0), "Polygon billet solid leg must start solid in Op 1");

    let vm2 = sim.setups[1]
        .mill
        .as_ref()
        .and_then(|m| m.volumetric_mesh.as_ref())
        .expect("Op 2 polygon billet must populate volumetric_mesh");
    // In Op 2 (stand_back_up, raw_top_z=+2.0 on 80mm Y -> sz_center = -38.0):
    // local X = canon X, local Y = -canon Z, local Z = canon Y - 38.0.
    // Polygon cutout canon (X=+35, Y=-25, Z=0) -> Op 2 local (35, 0, -63): must remain VOID!
    assert!(!vm2.is_initial_solid_at(35.0, 0.0, -63.0), "Op 2 must preserve polygon stock cutout as void");
    // Op 1 pocket at canon (X=-20, Y=+15, Z=+14 -> depth 6mm below faced Z=+20) -> Op 2 local (-20, -14, -23): VOID!
    assert!(!vm2.is_initial_solid_at(-20.0, -14.0, -23.0), "Op 2 must carry Op 1 pocket cavity into volumetric_mesh");
    // Op 1 drill at canon (X=+30, Y=+20, Z=+10) -> Op 2 local (+30, -10, -18): VOID!
    assert!(!vm2.is_initial_solid_at(30.0, -10.0, -18.0), "Op 2 must carry Op 1 drilled hole into volumetric_mesh");
    // Solid leg at canon (X=-20, Y=-20, Z=0) -> Op 2 local (-20, 0, -58): SOLID!
    assert!(vm2.is_initial_solid_at(-20.0, 0.0, -58.0), "Op 2 must preserve solid polygon leg");
}

#[test]
fn multiple_outer_profiles_and_stock_top_z_zero_alignment() {
    // 1. Multiple outer_profile tiers (full perimeter + upper stepped boss) preserved in inherited_outers
    let src_multi = r#"
clearnc v1

program "MultiTier_OuterProfiles" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
  author:   engineer
}

stock { form: block, size: (100mm, 80mm, 22mm) }

tools {
  tool fm50 { pocket: 1, type: face_mill,     dia: 50mm, flutes: 4, reach: 40mm }
  tool em10 { pocket: 2, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 28mm, reach: 40mm, center_cutting: true }
  tool dr6  { pocket: 3, type: twist_drill,   dia: 6mm,  max_depth: 25mm }
}

contour base_flange { rect center: (0mm, 0mm), size: (88mm, 68mm), corner_rad: 4mm }
contour upper_boss  { rect center: (0mm, 0mm), size: (44mm, 34mm), corner_rad: 4mm }

safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }

setup "Op 1 - Two Outer Profile Tiers" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -18mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }

  step "Face top" {
    face_mill { tool: fm50, from_z: 1mm, to_z: 0mm, step_down: 1mm, step_over: 65%, speed: 3000 rpm, feed: 900 mm/min, coolant: flood }
  }
  step "Profile base flange (-16.5mm)" {
    profile_outside { tool: em10, contour: base_flange, z_top: 0mm, z_bottom: -16.5mm, step_down: 5.5mm, speed: 5000 rpm, feed: 700 mm/min, coolant: flood }
  }
  step "Profile upper stepped boss (-5mm)" {
    profile_outside { tool: em10, contour: upper_boss, z_top: 0mm, z_bottom: -5mm, step_down: 2.5mm, speed: 5000 rpm, feed: 700 mm/min, coolant: flood }
  }
}

setup "Op 2 - Flipped Bottom (-Z)" (axis: -Z) {
  workholding { type: vise, from_setup: 1, flip: "flip_front_to_back", parallels_top_z: -16mm, jaw_top_z: -3mm }
  datum { work_offset: "G55", part_thickness: 16mm, x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }

  step "Face tab" {
    face_mill { tool: fm50, from_z: 5mm, to_z: 0mm, step_down: 2.5mm, step_over: 65%, speed: 3000 rpm, feed: 900 mm/min, coolant: flood }
  }
}

setup "Op 3 - Reclamp Bottom (-Z -> -Z) to verify 3D stepped tiers" (axis: -Z) {
  workholding { type: vise, from_setup: 2, flip: "none", parallels_top_z: -16mm, jaw_top_z: -3mm }
  datum { work_offset: "G56", part_thickness: 16mm, x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }

  step "Center drill" {
    drill { tool: dr6, at: [(0mm, 0mm)], z_top: 0mm, depth: 6mm, peck: 3mm, speed: 2400 rpm, feed: 240 mm/min, coolant: flood }
  }
}
"#;

    let res_m = compile_program_full(src_multi, Some("mitsubishi_m80"), None, None, Some(false), Some("standard"));
    assert!(res_m.ok, "multi-tier outer profiles failed:\n{}", res_m.validation.format_human());
    let sim_m = res_m.simulation.as_ref().expect("sim");
    let m2 = sim_m.setups[1].mill.as_ref().expect("Op 2 mill");
    let cad2 = m2.cad.as_ref().expect("Op 2 cad");
    assert_eq!(
        cad2.inherited_outers.len(),
        2,
        "Op 2 must carry BOTH outer_profile contours in inherited_outers, got {:?}",
        cad2.inherited_outers
    );
    let vm2 = m2.volumetric_mesh.as_ref().expect("Op 2 volumetric_mesh");
    // Upper boss (flipped onto Op 2 underside [-16, -11]) is solid at (0, 0, -13.5) and void outside boss at (34, 0, -13.5)!
    assert!(vm2.is_solid_at(0.0, 0.0, -13.5), "Upper boss core must remain solid");
    assert!(!vm2.is_solid_at(34.0, 0.0, -13.5), "Outside upper boss at Z=-13.5 must be void");
    // Base flange (flipped onto [-11, 0]) is solid at (34, 0, -5.0) and void outside flange at (47, 0, -5.0)!
    assert!(vm2.is_solid_at(34.0, 0.0, -5.0), "Base flange at (34, 0, -5) must remain solid");
    assert!(!vm2.is_solid_at(47.0, 0.0, -5.0), "Outside base flange at (47, 0, -5) must be void");

    // 2. `z_zero: stock_top` on previously faced face: must NOT erroneously shift Z by +prior_up_removed!
    let src_st = r#"
clearnc v1

program "StockTop_ZZero_NoShift" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
  author:   engineer
}

stock { form: block, size: (100mm, 80mm, 24mm) }

tools {
  tool fm50 { pocket: 1, type: face_mill,     dia: 50mm, flutes: 4, reach: 40mm }
  tool em10 { pocket: 2, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 28mm, reach: 40mm, center_cutting: true }
}

contour pkt_c { rect center: (0mm, 0mm), size: (30mm, 24mm), corner_rad: 4mm }

safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }

setup "Op 1 - Face under stock_top (0 -> -3mm)" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -16mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }

  step "Face top (-3mm)" {
    face_mill { tool: fm50, from_z: 0mm, to_z: -3mm, step_down: 1.5mm, step_over: 65%, speed: 3000 rpm, feed: 900 mm/min, coolant: flood }
  }
}

setup "Op 2 - Reclamp still using stock_top Z0 (z_top: -3mm)" (axis: +Z) {
  workholding { type: vise, from_setup: 1, flip: "none", jaw_top_z: -16mm }
  datum { work_offset: "G55", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }

  step "Pocket from -3mm to -10mm" {
    pocket { tool: em10, boundary: pkt_c, z_top: -3mm, z_bottom: -10mm, step_down: 3.5mm, step_over: 45%, entry: helix(dia: 6mm, ramp: 2deg), speed: 5000 rpm, feed: 650 mm/min, coolant: flood }
  }
}
"#;

    let res_st = compile_program_full(src_st, Some("mitsubishi_m80"), None, None, Some(false), Some("standard"));
    assert!(res_st.ok, "stock_top Z0 test failed:\n{}", res_st.validation.format_human());
    let sim_st = res_st.simulation.as_ref().expect("sim");
    assert!(sim_st.ok && sim_st.collision_count == 0, "expected 0 collisions: {:?}", sim_st.collisions);
    let vm_st2 = sim_st.setups[1]
        .mill
        .as_ref()
        .and_then(|m| m.volumetric_mesh.as_ref())
        .expect("Op 2 stock_top volumetric_mesh present");
    // Raw stock top is Z=0.0; Op 1 faced 0 -> -3mm. Under z_zero: stock_top in Op 2:
    // - Z = -1.5mm is ALREADY air (faced in Op 1), NOT shifted up to +1.5mm!
    // - Z = -4.5mm outside pocket is SOLID!
    assert!(!vm_st2.is_initial_solid_at(35.0, 25.0, -1.5), "Op 2 stock_top: Z=-1.5mm (faced in Op 1) must be air!");
    assert!(vm_st2.is_initial_solid_at(35.0, 25.0, -4.5), "Op 2 stock_top: Z=-4.5mm (below faced face) must be solid!");
    assert!(!vm_st2.is_solid_at(0.0, 0.0, -6.5), "Op 2 stock_top: pocket cavity at Z=-6.5mm must be carved void!");
}

#[test]
fn flipped_op2_carries_op1_blind_holes_open_boss_pocket_and_stock_top_z_alignment() {
    // Regression test for housing-style parts where Op 1 uses `z_zero: stock_top` and faces 0 -> -2mm:
    // - Open-sided 4-side pocket around a Ø50 central boss must emit `open_sides` and `tool_rad == Some(0.0)`
    // - Flipped Op 2 (`-Z`, stock_h=80 -> part_h=78) must map Op 1 Z via `z_flip_sum = -80` (NOT `-78`),
    //   so Op 1's `profile_outside` (`-2..-74`) lands at `[-78, -6]` with zero fake 2mm bottom flange
    // - Op 1 blind holes (central Ø47 bore, 4x Ø9.5 counterbores, 4x Ø5 drills) MUST carry into
    //   Op 2's `cad.inherited_blind_holes` at exact flipped XY & Z depths
    // - Op 3 flip back to `+Z` flips Op 1's underside blind holes back onto Op 3's top face
    let src = r#"
clearnc v1

program "Flipped_BlindHoles_And_OpenBoss" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
  author:   engineer
}

stock { form: block, size: (109mm, 109mm, 80mm) }

tools {
  tool fm63 { pocket: 1, type: face_mill,     dia: 63mm, flutes: 5, flute_len: 6mm,  reach: 80mm }
  tool em63 { pocket: 2, type: flat_end_mill, dia: 63mm, flutes: 4, flute_len: 15mm, reach: 80mm, neck_dia: 62mm, center_cutting: true }
  tool dr5  { pocket: 3, type: twist_drill,   dia: 5mm,  flutes: 2, flute_len: 52mm, reach: 60mm, max_depth: 52mm, angle: 118deg }
  tool em25 { pocket: 4, type: flat_end_mill, dia: 25mm, flutes: 4, flute_len: 55mm, reach: 55mm, center_cutting: true }
  tool em32 { pocket: 5, type: flat_end_mill, dia: 32mm, flutes: 4, flute_len: 15mm, reach: 96mm, shank_dia: 32mm, neck_dia: 31mm, center_cutting: true }
  tool em6  { pocket: 6, type: flat_end_mill, dia: 6mm,  flutes: 4, flute_len: 17mm, reach: 17mm, center_cutting: true }
  tool dr55 { pocket: 7, type: twist_drill,   dia: 5.5mm, flutes: 2, flute_len: 85mm, reach: 105mm, max_depth: 85mm, angle: 135deg }
}

contour center_pocket { rect center: (0mm, 0mm), size: (105mm, 105mm) }
contour island_1      { circle center: (0mm, 0mm), dia: 50mm }
contour outer_profile { rect center: (0mm, 0mm), size: (105mm, 105mm), corner_rad: 4mm }

points corner_pts (mirror: [x, y]) { (45mm, 45mm) }
points inner_pts  (mirror: [x, y]) { (24.75mm, 24.75mm) }

safety { retract_z: 36mm, clearance_z: 5mm, cut_direction: climb }

setup "Op 1 (+Z)" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -76mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }

  step "Face top (-2mm)" {
    face_mill { tool: fm63, from_z: 0mm, to_z: -2mm, step_down: 2mm, step_over: 65%, speed: 3000 rpm, feed: 1000 mm/min, coolant: flood }
  }
  step "Open boss pocket (-2 -> -5mm)" {
    pocket {
      tool: em63,
      boundary: center_pocket,
      z_top: -2mm,
      z_bottom: -5mm,
      open_sides: ["-x", "+x", "-y", "+y"],
      islands: [island_1],
      speed: 3000 rpm,
      feed: 1200 mm/min,
      coolant: flood
    }
  }
  step "Drill 4x D5 blind" {
    drill { tool: dr5, at: inner_pts, z_top: 0mm, depth: 21.5mm, peck: 5mm, speed: 3500 rpm, feed: 350 mm/min, coolant: flood }
  }
  step "Counterbore 4x D9.5" {
    bore { tool: em6, at: corner_pts, dia: 9.5mm, z_top: -2mm, depth: 9.5mm, speed: 5000 rpm, feed: 500 mm/min, coolant: flood }
  }
  step "Center bore D47" {
    bore { tool: em25, at: [(0mm, 0mm)], dia: 47mm, z_top: -2mm, depth: 53.15mm, speed: 3500 rpm, feed: 700 mm/min, coolant: flood }
  }
  step "Outer profile (-2 -> -74mm)" {
    profile_outside { tool: em32, contour: outer_profile, z_top: -2mm, z_bottom: -74mm, step_down: 12mm, speed: 3000 rpm, feed: 900 mm/min, coolant: flood }
  }
}

setup "Op 2 (-Z)" (axis: -Z) {
  workholding { type: vise, jaw_top_z: -52mm, from_setup: 1, flip: "flip_front_to_back" }
  datum { work_offset: "G55", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }

  step "Face carrier (-4mm)" {
    face_mill { tool: fm63, from_z: 0mm, to_z: -4mm, step_down: 2mm, step_over: 65%, speed: 3000 rpm, feed: 1000 mm/min, coolant: flood }
  }
  step "Drill 4x D5.5 breakthrough" {
    drill { tool: dr55, at: corner_pts, z_top: 0mm, depth: 69.64mm, peck: 8mm, speed: 3500 rpm, feed: 350 mm/min, coolant: flood }
  }
  step "Stepped bore D86" {
    bore { tool: em25, at: [(0mm, 0mm)], dia: 86mm, z_top: -4mm, depth: 18mm, speed: 3500 rpm, feed: 700 mm/min, coolant: flood }
  }
  step "Stepped bore D49.5 breakthrough" {
    bore { tool: em25, at: [(0mm, 0mm)], dia: 49.5mm, z_top: -4mm, depth: 20.85mm, speed: 3500 rpm, feed: 700 mm/min, coolant: flood }
  }
  step "Outer profile (-4 -> -6.5mm)" {
    profile_outside { tool: em25, contour: outer_profile, z_top: -4mm, z_bottom: -6.5mm, step_down: 2.5mm, speed: 3500 rpm, feed: 800 mm/min, coolant: flood }
  }
}
"#;

    let res = compile_program_full(src, Some("mitsubishi_m80"), None, None, Some(false), Some("standard"));
    assert!(res.ok, "flipped blind-hole carryover failed:\n{}", res.validation.format_human());
    let sim = res.simulation.as_ref().expect("sim present");
    assert!(sim.ok && sim.collision_count == 0, "expected 0 collisions: {:?}", sim.collisions);

    // Op 1 open-sided pocket must emit open_sides and zero tool_rad corner rounding
    let cad1 = sim.setups[0].mill.as_ref().and_then(|m| m.cad.as_ref()).expect("Op 1 cad");
    let pkt1 = cad1.events.iter().find_map(|e| match e {
        clearnc::simulate::CadMillEvent::Pocket { tool_rad, open_sides, .. } => Some((tool_rad, open_sides)),
        _ => None,
    }).expect("Op 1 pocket CAD event");
    assert_eq!(*pkt1.0, Some(0.0), "4-side open pocket must set tool_rad=0 so corners stay crisp");
    assert_eq!(pkt1.1.len(), 4, "4-side open pocket must carry all 4 open_sides");

    // Op 2 exact Z-flip alignment & underside blind hole carryover
    let cad2 = sim.setups[1].mill.as_ref().and_then(|m| m.cad.as_ref()).expect("Op 2 cad");
    assert!(!cad2.inherited_same_side);
    assert_eq!(cad2.inherited_z_split, Some(-6.0), "Op 1 -74mm profile must flip to Z=-6.0 (not -4.0)");
    assert_eq!(cad2.inherited_outers.len(), 1);
    assert!((cad2.inherited_outers[0].z_bottom - (-78.0)).abs() < 0.05, "Op 1 outer z_bottom must land at -78.0 (zero fake 2mm flange)");
    assert!((cad2.inherited_outers[0].z_top - (-6.0)).abs() < 0.05, "Op 1 outer z_top must land at -6.0");

    assert_eq!(cad2.inherited_bottom_pockets.len(), 1);
    assert_eq!(cad2.inherited_bottom_pockets[0].open_sides.len(), 4);
    assert!((cad2.inherited_bottom_pockets[0].z_bottom - (-78.0)).abs() < 0.05);
    assert!((cad2.inherited_bottom_pockets[0].z_top - (-75.0)).abs() < 0.05);

    assert_eq!(
        cad2.inherited_blind_holes.len(),
        9,
        "Op 2 must inherit all 9 Op 1 blind holes (1x D47, 4x D9.5, 4x D5), got {:?}",
        cad2.inherited_blind_holes
    );
    let center = cad2.inherited_blind_holes.iter().find(|h| h.x.abs() < 0.1 && h.y.abs() < 0.1).expect("center D47 bore");
    assert!((center.dia - 47.0).abs() < 0.05);
    assert!((center.z_top - (-24.85)).abs() < 0.05);
    assert!((center.depth - 53.15).abs() < 0.05);

    let corner_cnt = cad2.inherited_blind_holes.iter().filter(|h| (h.dia - 9.5).abs() < 0.05 && (h.z_top - (-68.5)).abs() < 0.05).count();
    assert_eq!(corner_cnt, 4, "expected 4x D9.5 corner counterbores reaching z_top=-68.5");
    let drill_cnt = cad2.inherited_blind_holes.iter().filter(|h| (h.dia - 5.0).abs() < 0.05 && (h.z_top - (-58.5)).abs() < 0.05).count();
    assert_eq!(drill_cnt, 4, "expected 4x D5 blind drills reaching z_top=-58.5");
}
