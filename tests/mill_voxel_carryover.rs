use clearnc::compile_program_full;
use std::path::Path;

fn decode_b64_heights(b64: &str, scale: f64) -> Vec<f64> {
    const TABLE: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut lut = [255u8; 256];
    for (i, &c) in TABLE.iter().enumerate() {
        lut[c as usize] = i as u8;
    }
    let mut bytes = Vec::with_capacity(b64.len() * 3 / 4);
    let mut acc: u32 = 0;
    let mut bits: u32 = 0;
    for &b in b64.as_bytes() {
        if b == b'=' {
            break;
        }
        let v = lut[b as usize];
        if v == 255 {
            continue;
        }
        acc = (acc << 6) | (v as u32);
        bits += 6;
        if bits >= 8 {
            bits -= 8;
            bytes.push(((acc >> bits) & 0xff) as u8);
        }
    }
    bytes
        .chunks_exact(2)
        .map(|c| (i16::from_le_bytes([c[0], c[1]]) as f64) * scale)
        .collect()
}

fn sample_grid(
    grid: &[f64],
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
    grid[iy * nx + ix]
}

fn read_example(name: &str) -> String {
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("examples").join(name);
    std::fs::read_to_string(&p).unwrap_or_else(|e| panic!("failed to read {}: {e}", p.display()))
}

#[test]
fn sensor_bracket_op2_voxel_carries_op1_pocket_boss_holes_and_outer_contour() {
    let src = read_example("sensor_bracket_mill3.cnc");
    let res = compile_program_full(&src, Some("mitsubishi_m80"), None, None, Some(false), Some("high"));
    assert!(res.ok, "sensor_bracket failed compile:\n{}", res.validation.format_human());
    let gv = res.gcode_verification.as_ref().expect("gcode_verify");
    assert!(gv.ok && gv.part_gouges_total == 0, "unexpected gouges: {:?}", gv.issues);

    let sim = res.simulation.as_ref().expect("simulation");
    assert!(sim.ok && sim.collision_count == 0, "unexpected collisions: {:?}", sim.collisions);
    assert_eq!(sim.setups.len(), 2);

    let op1_mill = sim.setups[0].mill.as_ref().expect("Op 1 mill");
    assert!(op1_mill.bottom_z_b64.is_none(), "Op 1 should have flat bottom (no bottom_z_b64)");

    let op2_mill = sim.setups[1].mill.as_ref().expect("Op 2 mill");
    let bot_b64 = op2_mill
        .bottom_z_b64
        .as_deref()
        .expect("Op 2 must emit bottom_z_b64 carrying Op 1 underside geometry");
    let init_z = decode_b64_heights(&op2_mill.initial_z_b64, op2_mill.height_scale);
    let final_z = decode_b64_heights(&op2_mill.final_z_b64, op2_mill.height_scale);
    let bot_z = decode_b64_heights(bot_b64, op2_mill.height_scale);
    let z_min = op2_mill.stock_min[2];
    assert!((z_min - (-22.0)).abs() < 0.05, "expected part_h=22mm z_min=-22, got {z_min}");

    let at = |grid: &[f64], x: f64, y: f64| {
        sample_grid(grid, op2_mill.stock_min, op2_mill.stock_max, op2_mill.nx, op2_mill.ny, x, y)
    };

    // Center boss (0, 0) protrudes full 22mm down to z_min (-22mm), top faced to 0mm
    assert!((at(&final_z, 0.0, 0.0) - 0.0).abs() < 0.1, "boss top should be Z=0");
    assert!((at(&bot_z, 0.0, 0.0) - (-22.0)).abs() < 0.1, "boss underside should reach Z=-22");

    // Op 1 main pocket (12mm deep, leaving ~10mm web) preserved on Op 2 underside at (±30, 0)
    for px in [-30.0, 30.0] {
        let zb = at(&bot_z, px, 0.0);
        let zt = at(&final_z, px, 0.0);
        assert!((zt - 0.0).abs() < 0.1, "pocket back face at ({px}, 0) should be Z=0, got {zt}");
        assert!(
            zb > -11.0 && zb < -9.5,
            "Op 1 pocket floor at ({px}, 0) must sit around Z=-10mm on Op 2 underside, got {zb}"
        );
    }

    // Op 1 blind flange holes at (±58, ±34) (drilled 18mm deep -> Z=-4mm on Op 2 underside)
    for &(hx, hy) in &[(58.0, 34.0), (-58.0, 34.0), (58.0, -34.0), (-58.0, -34.0)] {
        let zb = at(&bot_z, hx, hy);
        assert!(
            zb > -6.5 && zb < -2.0,
            "Op 1 blind flange hole at ({hx}, {hy}) must be preserved on Op 2 underside (~Z=-4mm), got {zb}"
        );
    }

    // Outer corner waste at (72, 47): carrier tab [+0.5, +5.0] before decking, true void (-22mm) after decking
    assert!((at(&init_z, 72.0, 47.0) - 5.0).abs() < 0.1, "carrier tab should start at Z=+5mm");
    assert!(at(&bot_z, 72.0, 47.0) > 0.2, "outer waste underside should be cut up into carrier tab (+0.5mm)");
    assert!(
        (at(&final_z, 72.0, 47.0) - z_min).abs() < 0.1,
        "outer corner waste must break through cleanly to void after decking"
    );
}

#[test]
fn bearing_plate_op2_voxel_carries_through_bore_relief_pockets_and_holes() {
    let src = read_example("bearing_plate_two_sided_mill3.cnc");
    let res = compile_program_full(&src, Some("mitsubishi_m80"), None, None, Some(false), Some("high"));
    assert!(res.ok, "bearing_plate failed compile:\n{}", res.validation.format_human());
    let gv = res.gcode_verification.as_ref().expect("gcode_verify");
    assert!(gv.ok && gv.part_gouges_total == 0, "unexpected gouges: {:?}", gv.issues);

    let sim = res.simulation.as_ref().expect("simulation");
    assert!(sim.ok && sim.collision_count == 0, "unexpected collisions: {:?}", sim.collisions);
    assert_eq!(sim.setups.len(), 2);

    let op2_mill = sim.setups[1].mill.as_ref().expect("Op 2 mill");
    let bot_b64 = op2_mill
        .bottom_z_b64
        .as_deref()
        .expect("Op 2 must emit bottom_z_b64");
    let init_z = decode_b64_heights(&op2_mill.initial_z_b64, op2_mill.height_scale);
    let final_z = decode_b64_heights(&op2_mill.final_z_b64, op2_mill.height_scale);
    let bot_z = decode_b64_heights(bot_b64, op2_mill.height_scale);
    let z_min = op2_mill.stock_min[2];
    assert!((z_min - (-20.0)).abs() < 0.05);

    let at = |grid: &[f64], x: f64, y: f64| {
        sample_grid(grid, op2_mill.stock_min, op2_mill.stock_max, op2_mill.nx, op2_mill.ny, x, y)
    };

    // Central Ø32mm through-bore is already void in Op 2 from segment 0 AND at end
    assert!((at(&init_z, 0.0, 0.0) - z_min).abs() < 0.1, "through-bore must be void from segment 0");
    assert!((at(&final_z, 0.0, 0.0) - z_min).abs() < 0.1, "through-bore must remain void at end");

    // Bearing seat counterbore at (20, 0): Op 2 cuts down to -7mm, full part bottom at -20mm
    assert!((at(&final_z, 20.0, 0.0) - (-7.0)).abs() < 0.2, "bearing seat at (20,0) should be Z=-7mm");
    assert!((at(&bot_z, 20.0, 0.0) - (-20.0)).abs() < 0.1, "bearing seat underside should be Z=-20mm");

    // Op 1 8mm-deep weight relief pockets at (±50, 0) -> Z=-12mm on Op 2 underside
    for px in [-50.0, 50.0] {
        let zb = at(&bot_z, px, 0.0);
        assert!(
            zb > -12.5 && zb < -11.5,
            "Op 1 weight-relief pocket at ({px}, 0) must sit at Z=-12mm on Op 2 underside, got {zb}"
        );
    }

    // Op 1 16mm-deep corner M8 holes at (±62, ±38) -> Z=-4mm on Op 2 underside
    let zb_hole = at(&bot_z, 62.0, -38.0);
    assert!(
        zb_hole > -6.0 && zb_hole < -2.0,
        "Op 1 corner M8 blind hole must be preserved on Op 2 underside (~Z=-4mm), got {zb_hole}"
    );

    // Outer trimmed corner waste at (76, 51) broken through cleanly to void
    assert!((at(&final_z, 76.0, 51.0) - z_min).abs() < 0.1);
}

#[test]
fn custom_two_sided_asymmetric_pocket_and_breakthrough_carryover() {
    let src = r#"clearnc v1
program "TwoSided_Asymmetric_Breakthrough" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
  author:   engineer
}
stock {
  form: block
  size: (100mm, 80mm, 24mm)
}
tools {
  tool face50  { type: face_mill,     dia: 50mm, flutes: 4, reach: 40mm, max_step_over: 75% }
  tool em10    { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 40mm, center_cutting: true }
  tool drill8  { type: twist_drill,   dia: 8mm,  max_depth: 30mm }
}
contour asym_pocket {
  rect center: (0mm, 18mm), size: (36mm, 20mm), corner_rad: 4mm
}
setup "Op 1 - Top Pocket" (axis: +Z) {
  workholding { type: vise, grip_z: 4mm, jaw_top_z: -21mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "Mill asymmetric 10mm blind pocket at Y=+18" {
    pocket {
      tool:      em10
      boundary:  asym_pocket
      z_top:     0mm
      z_bottom:  -10mm
      step_down: 5mm
      step_over: 45%
      speed:     8000 rpm
      feed:      1200 mm/min
      coolant:   flood
    }
  }
}
setup "Op 2 - Deck Tab & Breakthrough Drill" (axis: -Z) {
  workholding { type: vise, from_setup: 1, flip: "180deg_about_x", parallels_top_z: -20mm, jaw_top_z: -10mm }
  datum { work_offset: "G55", part_thickness: 20mm, x_zero: stock_center, y_zero: stock_center, z_zero: finished_bottom_face }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "Face off 4mm bottom stock" {
    face_mill { tool: face50, from_z: 4mm, to_z: 0mm, step_down: 2mm, step_over: 70%, speed: 4000 rpm, feed: 1500 mm/min, coolant: flood }
  }
  step "Drill into flipped Op 1 pocket at (0, -18) to break through" {
    drill { tool: drill8, at: [(0mm, -18mm)], z_top: 0mm, depth: 12mm, peck: 4mm, speed: 4000 rpm, feed: 400 mm/min, coolant: flood }
  }
}
"#;
    let res = compile_program_full(src, Some("mitsubishi_m80"), None, None, Some(false), Some("high"));
    assert!(res.ok, "custom two-sided failed:\n{}", res.validation.format_human());
    let sim = res.simulation.as_ref().expect("simulation");
    assert!(sim.ok && sim.collision_count == 0, "collisions: {:?}", sim.collisions);

    let op2_mill = sim.setups[1].mill.as_ref().expect("Op 2 mill");
    let bot_z = decode_b64_heights(
        op2_mill.bottom_z_b64.as_deref().expect("bottom_z_b64 present"),
        op2_mill.height_scale,
    );
    let final_z = decode_b64_heights(&op2_mill.final_z_b64, op2_mill.height_scale);
    let z_min = op2_mill.stock_min[2];

    let at = |grid: &[f64], x: f64, y: f64| {
        sample_grid(grid, op2_mill.stock_min, op2_mill.stock_max, op2_mill.nx, op2_mill.ny, x, y)
    };

    // Flipped pocket sits at Y=-18 (NOT Y=+18!) with bottom_z = -10.0mm
    assert!((at(&bot_z, 10.0, -18.0) - (-10.0)).abs() < 0.15, "flipped pocket at (10, -18) should have bottom_z=-10mm");
    assert!((at(&final_z, 10.0, -18.0) - 0.0).abs() < 0.1, "un-drilled pocket web at (10, -18) stays solid to Z=0");
    assert!((at(&bot_z, 10.0, 18.0) - (-20.0)).abs() < 0.1, "unflipped side (10, +18) must be full thickness Z=-20mm");

    // Drilling 12mm deep at (0, -18) crosses Op 1's pocket ceiling (-10mm) -> clean breakthrough to void!
    assert!(
        (at(&final_z, 0.0, -18.0) - z_min).abs() < 0.1,
        "drill at (0, -18) breaking into Op 1 pocket must become void ({z_min}), got {}",
        at(&final_z, 0.0, -18.0)
    );
}

#[test]
fn same_side_reclamp_carries_op1_pocket_into_op2_initial_and_final_voxels() {
    let src = r#"clearnc v1
program "SameSide_Reclamp_Carryover" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
  author:   engineer
}
stock {
  form: block
  size: (120mm, 80mm, 20mm)
}
tools {
  tool em10 { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 40mm, center_cutting: true }
}
contour left_pkt  { rect center: (-24mm, 0mm), size: (30mm, 30mm), corner_rad: 5mm }
contour right_pkt { rect center: ( 24mm, 0mm), size: (30mm, 30mm), corner_rad: 5mm }
setup "Op 1 - Left Pocket" (axis: +Z) {
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Left pocket" {
    pocket { tool: em10, boundary: left_pkt, z_top: 0mm, z_bottom: -8mm, step_down: 4mm, step_over: 45%, speed: 8000 rpm, feed: 1200 mm/min, coolant: flood }
  }
}
setup "Op 2 - Same-Side Right Pocket" (axis: +Z) {
  workholding { type: vise, from_setup: 1 }
  datum { work_offset: "G55", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Right pocket" {
    pocket { tool: em10, boundary: right_pkt, z_top: 0mm, z_bottom: -6mm, step_down: 3mm, step_over: 45%, speed: 8000 rpm, feed: 1200 mm/min, coolant: flood }
  }
}
"#;
    let res = compile_program_full(src, Some("mitsubishi_m80"), None, None, Some(false), Some("high"));
    assert!(res.ok, "same-side reclamp failed:\n{}", res.validation.format_human());
    let sim = res.simulation.as_ref().expect("simulation");
    assert!(sim.ok && sim.collision_count == 0, "collisions: {:?}", sim.collisions);

    let op2_mill = sim.setups[1].mill.as_ref().expect("Op 2 mill");
    let init_z = decode_b64_heights(&op2_mill.initial_z_b64, op2_mill.height_scale);
    let final_z = decode_b64_heights(&op2_mill.final_z_b64, op2_mill.height_scale);

    let at = |grid: &[f64], x: f64, y: f64| {
        sample_grid(grid, op2_mill.stock_min, op2_mill.stock_max, op2_mill.nx, op2_mill.ny, x, y)
    };

    // Op 1's left pocket (-8mm) is already present in Op 2's initial AND final grids!
    assert!((at(&init_z, -24.0, 0.0) - (-8.0)).abs() < 0.15, "Op 1 left pocket must start at -8mm in Op 2");
    assert!((at(&final_z, -24.0, 0.0) - (-8.0)).abs() < 0.15, "Op 1 left pocket must stay at -8mm in Op 2");
    // Op 2's right pocket starts at 0mm and finishes at -6mm
    assert!((at(&init_z, 24.0, 0.0) - 0.0).abs() < 0.1);
    assert!((at(&final_z, 24.0, 0.0) - (-6.0)).abs() < 0.15);
}
