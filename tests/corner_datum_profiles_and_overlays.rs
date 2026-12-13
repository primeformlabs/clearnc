//! Regression tests for corner-datum alignment of:
//! 1. 2D profile overlays (`SimProfileOverlay.points_xy`) on Op 1 (`stock_left`/`stock_rear`)
//!    and multi-setup Op 3 side flips (`part_right`/`part_rear`, `z_zero: finished_top_face`).
//! 2. Unused contour visibility on Setup 1 (`ExpandedSetup.index == 1`).
//! 3. Polygonal stock initial heightfield mask under corner datums.
//! 4. G-code replay gouge marker coordinates (`replay_mill3_gcode_gouges`).
//! 5. Validator `DiagnosticLocation` overlays (`CNC-M12` `holder_ring`, `CNC-M03`/`CNC-M11` `tap_cone`).

use clearnc::datum_frame::resolve_mill3_xy_datum;
use clearnc::expander::expand_program;
use clearnc::gcode_verify::verify_compiled_gcode;
use clearnc::{
    compile_program_full, parse, simulate_source, validate_source, CompiledGcode, SimResolution,
    ValidationReport,
};
use std::collections::BTreeMap;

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

#[test]
fn op1_corner_datum_shifts_profiles_and_shows_unused_contour_on_setup1() {
    // Stock 120 x 80 x 30 -> stock_left/stock_rear gives shift_x = +60, shift_y = -40
    // Machine frame stock bounds: X in [0, 120], Y in [-80, 0].
    let src = r#"clearnc v1
program "Op1_Corner_Profiles" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (120mm, 80mm, 30mm) }
tools {
  tool em10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 40mm, center_cutting: true }
}
contour main_pocket {
  rect center: (0mm, 0mm), size: (40mm, 30mm)
}
contour unused_ref {
  rect center: (10mm, -5mm), size: (20mm, 10mm)
}
setup "Op 1 - Corner G54" (axis: +Z) {
  workholding { type: vise, grip_z: 5mm, jaw_top_z: -24mm }
  datum { work_offset: "G54", x_zero: stock_left, y_zero: stock_rear, z_zero: finished_top_face }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Pocket" {
    pocket {
      tool: em10, boundary: main_pocket, z_top: 0mm, z_bottom: -8mm,
      step_down: 4mm, step_over: 45%, entry: helix(dia: 6mm, ramp: 2deg),
      speed: 6000 rpm, feed: 1000 mm/min, coolant: flood
    }
  }
}
"#;

    let (val, sim_opt, prog_opt) = simulate_source(src);
    assert!(val.ok(), "unexpected validation errors: {}", val.format_human());
    let sim = sim_opt.expect("simulation result");
    let prog = prog_opt.expect("expanded program");
    assert_eq!(sim.setups.len(), 1);

    let s1 = &sim.setups[0];
    let mill = s1.mill.as_ref().expect("mill sim data");
    let df = resolve_mill3_xy_datum(&prog, &prog.setups[0]);
    assert!((df.shift_x - 60.0).abs() < 1e-6);
    assert!((df.shift_y - (-40.0)).abs() < 1e-6);

    // 1. Active pocket contour overlay must be shifted into [40..80] x [-55..-25]
    let main_ov = s1
        .profiles
        .iter()
        .find(|p| p.name == "main_pocket")
        .expect("expected main_pocket profile overlay on setup 1");
    assert!(!main_ov.points_xy.is_empty());
    let mut ov_min_x = f64::INFINITY;
    let mut ov_max_x = f64::NEG_INFINITY;
    let mut ov_min_y = f64::INFINITY;
    let mut ov_max_y = f64::NEG_INFINITY;
    for &[x, y] in &main_ov.points_xy {
        assert!(
            x >= mill.stock_min[0] - 1e-3 && x <= mill.stock_max[0] + 1e-3,
            "overlay X={x} outside shifted stock X [{}, {}]",
            mill.stock_min[0],
            mill.stock_max[0]
        );
        assert!(
            y >= mill.stock_min[1] - 1e-3 && y <= mill.stock_max[1] + 1e-3,
            "overlay Y={y} outside shifted stock Y [{}, {}]",
            mill.stock_min[1],
            mill.stock_max[1]
        );
        ov_min_x = ov_min_x.min(x);
        ov_max_x = ov_max_x.max(x);
        ov_min_y = ov_min_y.min(y);
        ov_max_y = ov_max_y.max(y);
    }
    assert!((ov_min_x - 40.0).abs() < 0.05, "ov_min_x={ov_min_x}");
    assert!((ov_max_x - 80.0).abs() < 0.05, "ov_max_x={ov_max_x}");
    assert!((ov_min_y - (-55.0)).abs() < 0.05, "ov_min_y={ov_min_y}");
    assert!((ov_max_y - (-25.0)).abs() < 0.05, "ov_max_y={ov_max_y}");

    // Cutting toolpath bounds must sit inside the shifted overlay bounds (NOT centered at 0,0)
    let cut_segs: Vec<_> = s1
        .segments
        .iter()
        .filter(|seg| seg.kind != "rapid" && seg.to[2] < -0.5)
        .collect();
    assert!(!cut_segs.is_empty());
    let tp_min_x = cut_segs.iter().map(|s| s.to[0]).fold(f64::INFINITY, f64::min);
    let tp_max_x = cut_segs.iter().map(|s| s.to[0]).fold(f64::NEG_INFINITY, f64::max);
    let tp_min_y = cut_segs.iter().map(|s| s.to[1]).fold(f64::INFINITY, f64::min);
    let tp_max_y = cut_segs.iter().map(|s| s.to[1]).fold(f64::NEG_INFINITY, f64::max);
    assert!(tp_min_x >= ov_min_x - 0.1 && tp_max_x <= ov_max_x + 0.1);
    assert!(tp_min_y >= ov_min_y - 0.1 && tp_max_y <= ov_max_y + 0.1);

    // 2. Unused contour must appear on Setup 1 (1-based index == 1) and also be corner-shifted!
    // Internal center (10, -5) size (20, 10) -> internal [0..20] x [-10..0] -> shifted [60..80] x [-50..-40]
    let unused_ov = s1
        .profiles
        .iter()
        .find(|p| p.name == "unused_ref")
        .expect("expected unused_ref contour to be visible on Setup 1 (setup.index == 1)");
    assert!(unused_ov.used_by.is_empty());
    let u_min_x = unused_ov.points_xy.iter().map(|p| p[0]).fold(f64::INFINITY, f64::min);
    let u_max_x = unused_ov.points_xy.iter().map(|p| p[0]).fold(f64::NEG_INFINITY, f64::max);
    let u_min_y = unused_ov.points_xy.iter().map(|p| p[1]).fold(f64::INFINITY, f64::min);
    let u_max_y = unused_ov.points_xy.iter().map(|p| p[1]).fold(f64::NEG_INFINITY, f64::max);
    assert!((u_min_x - 60.0).abs() < 0.05, "u_min_x={u_min_x}");
    assert!((u_max_x - 80.0).abs() < 0.05, "u_max_x={u_max_x}");
    assert!((u_min_y - (-50.0)).abs() < 0.05, "u_min_y={u_min_y}");
    assert!((u_max_y - (-40.0)).abs() < 0.05, "u_max_y={u_max_y}");
}

#[test]
fn multi_setup_op3_sideflip_part_datum_shifts_profiles_to_machine_frame() {
    // Stock 120(X) x 100(Y) x 80(Z):
    // Op 1 (+Z): face Datum A by -2.0mm -> canonical +Z = +38.0
    // Op 2 (+Y, stand_back_up): face Datum B by -2.0mm -> canonical +Y = +48.0
    // Op 3 (-X, stand_left_up, part_right / part_rear, z_zero: finished_top_face):
    //   shift_x = -38.0, shift_y = -48.0
    //   left_l_cavity internal center (-10, -15), size (36, 40) -> internal [-28..+8] x [-35..+5]
    //   shifted overlay MUST sit at X in [-66..-30], Y in [-83..-43] (strictly negative, NOT around 0,0!)
    let src = r#"clearnc v1
program "Op3_SideFlip_Profiles" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (120mm, 100mm, 80mm) }
tools {
  tool fm50 { pocket: 1, type: face_mill, dia: 50mm, flutes: 5, flute_len: 10mm, reach: 40mm }
  tool em12 { pocket: 2, type: flat_end_mill, dia: 12mm, flutes: 3, flute_len: 30mm, reach: 45mm, center_cutting: true }
  tool dr8  { pocket: 3, type: twist_drill, dia: 8mm, max_depth: 50mm, reach: 65mm }
}
contour left_l_cavity { rect center: (-10mm, -15mm), size: (36mm, 40mm) }
contour unused_setup1_only { rect center: (0mm, 0mm), size: (10mm, 10mm) }

setup "Op 1 - Datum A (+Z)" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -50mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Face Datum A" {
    face_mill {
      tool: fm50, from_z: 2.0mm, to_z: 0mm, step_down: 1.0mm, step_over: 65%,
      speed: 3200 rpm, feed: 1100 mm/min, coolant: flood
    }
  }
}

setup "Op 2 - Datum B (+Y)" (axis: +Y) {
  workholding { type: vise, from_setup: 1, flip: "stand_back_up", jaw_top_z: -70mm }
  datum { work_offset: "G55", x_zero: stock_center, y_zero: part_front, z_zero: finished_top_face }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Face Datum B" {
    face_mill {
      tool: fm50, from_z: 2.0mm, to_z: 0mm, step_down: 1.0mm, step_over: 65%,
      speed: 3200 rpm, feed: 1100 mm/min, coolant: flood
    }
  }
}

setup "Op 3 - Left Side (-X)" (axis: -X) {
  workholding { type: vise, from_setup: 1, flip: "stand_left_up", jaw_top_z: -90mm }
  datum { work_offset: "G56", x_zero: part_right, y_zero: part_rear, z_zero: finished_top_face }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Left L-Cavity" {
    pocket {
      tool: em12, boundary: left_l_cavity, z_top: 0mm, z_bottom: -15mm,
      step_down: 5mm, step_over: 45%, entry: helix(dia: 8mm, ramp: 2deg),
      speed: 5500 rpm, feed: 900 mm/min, coolant: flood
    }
  }
}
"#;

    let (val, sim_opt, prog_opt) = simulate_source(src);
    assert!(val.ok(), "unexpected validation errors: {}", val.format_human());
    let sim = sim_opt.expect("simulation result");
    let prog = prog_opt.expect("expanded program");
    assert_eq!(sim.setups.len(), 3);

    // Unused contour appears on Setup 1, NOT on Setup 3
    assert!(sim.setups[0].profiles.iter().any(|p| p.name == "unused_setup1_only"));
    assert!(!sim.setups[2].profiles.iter().any(|p| p.name == "unused_setup1_only"));

    let s3 = &sim.setups[2];
    let mill3 = s3.mill.as_ref().expect("Op 3 mill sim data");
    let df3 = resolve_mill3_xy_datum(&prog, &prog.setups[2]);
    assert!((df3.shift_x - (-38.0)).abs() < 1e-6, "shift_x={}", df3.shift_x);
    assert!((df3.shift_y - (-48.0)).abs() < 1e-6, "shift_y={}", df3.shift_y);

    let ov = s3
        .profiles
        .iter()
        .find(|p| p.name == "left_l_cavity")
        .expect("expected left_l_cavity overlay on Op 3");
    assert!(!ov.points_xy.is_empty());

    let mut min_x = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    for &[x, y] in &ov.points_xy {
        assert!(
            x >= mill3.stock_min[0] - 1e-3 && x <= mill3.stock_max[0] + 1e-3,
            "Op 3 overlay X={x} outside shifted stock X [{}, {}]",
            mill3.stock_min[0],
            mill3.stock_max[0]
        );
        assert!(
            y >= mill3.stock_min[1] - 1e-3 && y <= mill3.stock_max[1] + 1e-3,
            "Op 3 overlay Y={y} outside shifted stock Y [{}, {}]",
            mill3.stock_min[1],
            mill3.stock_max[1]
        );
        min_x = min_x.min(x);
        max_x = max_x.max(x);
        min_y = min_y.min(y);
        max_y = max_y.max(y);
    }
    assert!((min_x - (-66.0)).abs() < 0.05, "min_x={min_x}");
    assert!((max_x - (-30.0)).abs() < 0.05, "max_x={max_x}");
    assert!((min_y - (-83.0)).abs() < 0.05, "min_y={min_y}");
    assert!((max_y - (-43.0)).abs() < 0.05, "max_y={max_y}");

    // Must match shifted toolpath XY bounds (and stay strictly away from corner origin 0,0)
    let cut_segs: Vec<_> = s3
        .segments
        .iter()
        .filter(|seg| seg.kind != "rapid" && seg.to[2] < -0.5)
        .collect();
    assert!(!cut_segs.is_empty());
    let tp_min_x = cut_segs.iter().map(|s| s.to[0]).fold(f64::INFINITY, f64::min);
    let tp_max_x = cut_segs.iter().map(|s| s.to[0]).fold(f64::NEG_INFINITY, f64::max);
    let tp_min_y = cut_segs.iter().map(|s| s.to[1]).fold(f64::INFINITY, f64::min);
    let tp_max_y = cut_segs.iter().map(|s| s.to[1]).fold(f64::NEG_INFINITY, f64::max);
    assert!(tp_min_x >= min_x - 0.1 && tp_max_x <= max_x + 0.1);
    assert!(tp_min_y >= min_y - 0.1 && tp_max_y <= max_y + 0.1);
    assert!(max_x < -20.0 && max_y < -30.0, "overlay must not sit near (0,0)");
}

#[test]
fn polygon_stock_with_corner_datum_masks_shifted_billet_with_zero_collisions() {
    // Chamfered octagon billet in internal [-60..60] x [-40..40], corner datum stock_left/stock_rear
    // shifts stock into X in [0..120], Y in [-80..0].
    let src = r#"clearnc v1
program "Polygon_Stock_Corner_Datum" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock {
  form: polygon
  points: [
    (-45mm, -40mm),
    ( 45mm, -40mm),
    ( 60mm, -25mm),
    ( 60mm,  25mm),
    ( 45mm,  40mm),
    (-45mm,  40mm),
    (-60mm,  25mm),
    (-60mm, -25mm)
  ]
  thickness: 24mm
}
tools {
  tool em10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 40mm, center_cutting: true }
}
contour center_pocket {
  rect center: (0mm, 0mm), size: (40mm, 30mm)
}
setup "Op 1 - Polygon Corner" (axis: +Z) {
  workholding { type: vise, grip_z: 5mm, jaw_top_z: -20mm }
  datum { work_offset: "G54", x_zero: stock_left, y_zero: stock_rear, z_zero: finished_top_face }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Center Pocket" {
    pocket {
      tool: em10, boundary: center_pocket, z_top: 0mm, z_bottom: -6mm,
      step_down: 3mm, step_over: 45%, entry: helix(dia: 6mm, ramp: 2deg),
      speed: 6500 rpm, feed: 1100 mm/min, coolant: flood
    }
  }
}
"#;

    let (val, sim_opt, _) = simulate_source(src);
    assert!(val.ok(), "unexpected validation errors: {}", val.format_human());
    let sim = sim_opt.expect("simulation result");
    let s1 = &sim.setups[0];
    let mill = s1.mill.as_ref().expect("mill sim data");

    assert_eq!(
        sim.collisions.len(),
        0,
        "expected 0 collisions on corner-datum polygon stock, got: {:?}",
        sim.collisions
    );
    assert!((mill.stock_min[0] - 0.0).abs() < 0.05);
    assert!((mill.stock_max[0] - 120.0).abs() < 0.05);
    assert!((mill.stock_min[1] - (-80.0)).abs() < 0.05);
    assert!((mill.stock_max[1] - 0.0).abs() < 0.05);

    // Verify shifted polygon heightfield mask:
    // - Cell near shifted stock center (60, -40) is inside the polygon -> final height cut to -6mm (not stock_min -24mm!)
    // - Cell near shifted solid flange (105, -40) is inside the polygon and uncut -> height ~0mm
    // - Cell at chamfered corner (2, -2) is outside the octagon -> masked to empty air (stock_min[2] = -24mm)
    let nx = mill.nx;
    let ny = mill.ny;
    let init_z = decode_b64_heights(&mill.initial_z_b64, mill.height_scale);
    let final_z = decode_b64_heights(&mill.final_z_b64, mill.height_scale);
    let sample_z = |grid: &[f64], wx: f64, wy: f64| -> f64 {
        let fx = (wx - mill.stock_min[0]) / (mill.stock_max[0] - mill.stock_min[0]);
        let fy = (wy - mill.stock_min[1]) / (mill.stock_max[1] - mill.stock_min[1]);
        let ix = ((fx * nx as f64).floor() as isize).clamp(0, nx as isize - 1) as usize;
        let iy = ((fy * ny as f64).floor() as isize).clamp(0, ny as isize - 1) as usize;
        grid[iy * nx + ix]
    };
    let z_init_center = sample_z(&init_z, 60.0, -40.0);
    let z_flange = sample_z(&final_z, 105.0, -40.0);
    let z_pocket = sample_z(&final_z, 60.0, -40.0);
    let z_corner_air = sample_z(&init_z, 2.0, -2.0);
    assert!(
        z_init_center > -0.5,
        "expected initial solid material at shifted center (60, -40), got z={z_init_center}"
    );
    assert!(
        z_flange > -1.0,
        "expected uncut solid material at shifted interior flange (105, -40), got z={z_flange}"
    );
    assert!(
        (z_pocket - (-6.0)).abs() < 0.5,
        "expected pocket floor ~-6.0mm at shifted center (60, -40), got z={z_pocket}"
    );
    assert!(
        z_corner_air <= mill.stock_min[2] + 0.5,
        "expected chamfered corner (2, -2) masked to empty air ({}), got z={z_corner_air}",
        mill.stock_min[2]
    );
}

#[test]
fn gouge_replay_marker_uses_corner_datum_machine_coordinates() {
    // Stock 120 x 80 x 26, stock_left/stock_rear -> shift_x = +60, shift_y = -40.
    // Pocket center (0, 0) size (80, 44) -> internal X in [-40..+40], Y in [-22..+22].
    // With 10mm tool (r=5) + leave_wall=0.25 -> max internal X center = 34.75 -> machine X = 94.75!
    let src = r#"clearnc v1
program "Corner_Gouge_Replay" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (120mm, 80mm, 26mm) }
tools {
  tool em_10 { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 26mm, reach: 42mm, center_cutting: true }
}
contour pocket_wall {
  rect center: (0mm, 0mm), size: (80mm, 44mm), corner_rad: 4mm
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 5mm, jaw_top_z: -22mm }
  datum { x_zero: stock_left, y_zero: stock_rear, z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "Rough pocket" {
    pocket {
      tool: em_10, boundary: pocket_wall, z_top: 0mm, z_bottom: -10mm,
      step_down: 5.0mm, step_over: 45%, leave_wall: 0.25mm, leave_floor: 0.15mm,
      speed: 8000 rpm, feed: 1600 mm/min, coolant: flood
    }
  }
}
"#;

    let controller = "mitsubishi_m80";
    let compiled = compile_program_full(src, Some(controller), None, None, Some(false), Some("standard"));
    assert!(compiled.ok, "baseline compile failed: {}", compiled.validation.format_human());
    let base_gv = compiled.gcode_verification.as_ref().expect("gcode_verification");
    assert!(base_gv.ok && base_gv.part_gouges_total == 0);

    let program = parse(src).expect("parse");
    let mut val = ValidationReport::default();
    let expanded = expand_program(&program, &mut val);
    let plan = compiled.motion_plan.as_ref().expect("motion_plan");
    let gcode = compiled.gcode.as_ref().expect("gcode");

    let mutate = |nc: &str| -> String {
        let mut out = Vec::new();
        let mut done = false;
        for line in nc.lines() {
            if !done && line.contains("X94.75") && !line.trim_start().starts_with('(') {
                done = true;
                let replaced = if line.contains("X94.750") {
                    line.replace("X94.750", "X97.750")
                } else {
                    line.replace("X94.75", "X97.75")
                };
                out.push(replaced);
            } else {
                out.push(line.to_string());
            }
        }
        assert!(done, "expected to find shifted X94.75 wall cut in G-code:\n{nc}");
        out.join("\n") + "\n"
    };

    let mutated = match gcode {
        CompiledGcode::Single(s) => CompiledGcode::Single(mutate(s)),
        CompiledGcode::Setups(map) => {
            let mut out = BTreeMap::new();
            for (idx, (k, v)) in map.iter().enumerate() {
                if idx == 0 {
                    out.insert(k.clone(), mutate(v));
                } else {
                    out.insert(k.clone(), v.clone());
                }
            }
            CompiledGcode::Setups(out)
        }
    };

    let report = verify_compiled_gcode(&expanded, plan, &mutated, controller, None, SimResolution::Standard);
    assert!(!report.ok);
    let wall = report
        .gouges
        .iter()
        .find(|g| g.rule == "part_gouge_pocket_wall")
        .expect("expected part_gouge_pocket_wall finding");
    assert!(
        wall.position_xyz[0] > 96.5 && wall.position_xyz[0] < 99.0,
        "expected shifted machine X (~97.75), got position_xyz={:?}",
        wall.position_xyz
    );
    assert!(
        wall.position_xyz[1] < -15.0 && wall.position_xyz[1] > -65.0,
        "expected shifted machine Y in [-62..-18], got position_xyz={:?}",
        wall.position_xyz
    );
}

#[test]
fn validator_diagnostic_locations_shift_with_corner_datum() {
    // Stock 120 x 80 x 40, stock_left/stock_rear -> shift_x = +60.0, shift_y = -40.0.
    // 1. CNC-M12 (holder_ring): narrow deep pocket at internal (10, -5) with bulky holder_dia 45mm at reach 15mm
    //    -> location must be shifted to X ~ 70.0, Y ~ -45.0!
    // 2. CNC-M03 & CNC-M11 (tap_cone): blind M8 tap at internal (15, 10) deeper than drilled pilot
    //    -> location must be shifted to X = 75.0, Y = -30.0!
    let src = r#"clearnc v1
program "Corner_Datum_Diag_Locations" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (120mm, 80mm, 40mm) }
tools {
  tool em8 {
    pocket: 1, type: flat_end_mill, dia: 8mm, flutes: 3, flute_len: 14mm, reach: 15mm,
    holder_dia: 45mm, center_cutting: true
  }
  tool dr68 {
    pocket: 2, type: twist_drill, dia: 6.8mm, max_depth: 30mm, reach: 45mm, tip_angle: 118deg
  }
  tool tap_m8 {
    pocket: 3, type: tap, dia: 8mm, pitch: 1.25mm, spec: "M8x1.25",
    lead_threads: 2.5, max_depth: 25mm, reach: 45mm
  }
}
contour tight_pocket {
  rect center: (10mm, -5mm), size: (14mm, 14mm)
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 5mm, jaw_top_z: -34mm }
  datum { work_offset: "G54", x_zero: stock_left, y_zero: stock_rear, z_zero: finished_top_face }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Deep narrow pocket (triggers CNC-M12)" {
    pocket {
      tool: em8, boundary: tight_pocket, z_top: 0mm, z_bottom: -24mm,
      step_down: 4mm, step_over: 45%, speed: 6000 rpm, feed: 800 mm/min, coolant: flood
    }
  }
  step "Shallow pilot + deep blind tap (triggers CNC-M03 & CNC-M11)" {
    drill {
      tool: dr68, at: (15mm, 10mm), z_top: 0mm, depth: 12mm, peck: 4mm,
      speed: 3200 rpm, feed: 300 mm/min, coolant: flood
    }
    tap {
      tool: tap_m8, at: (15mm, 10mm), z_top: 0mm, depth: 11.5mm, spec: "M8x1.25",
      speed: 600 rpm, coolant: flood
    }
  }
}
"#;

    let (report, _) = validate_source(src);

    let m12 = report
        .diagnostics
        .iter()
        .find(|d| d.code == "CNC-M12" && d.location.as_ref().and_then(|l| l.overlay_kind.as_deref()) == Some("holder_ring"))
        .expect("expected CNC-M12 holder_ring diagnostic");
    let m12_loc = m12.location.as_ref().unwrap();
    assert!(
        (m12_loc.x - 70.0).abs() <= 7.5 && (m12_loc.y - (-45.0)).abs() <= 7.5,
        "expected CNC-M12 holder_ring near shifted pocket (70, -45), got ({}, {})",
        m12_loc.x,
        m12_loc.y
    );

    let m03 = report
        .diagnostics
        .iter()
        .find(|d| d.code == "CNC-M03" && d.location.as_ref().and_then(|l| l.overlay_kind.as_deref()) == Some("tap_cone"))
        .expect("expected CNC-M03 tap_cone diagnostic");
    let m03_loc = m03.location.as_ref().unwrap();
    assert!(
        (m03_loc.x - 75.0).abs() < 1e-6 && (m03_loc.y - (-30.0)).abs() < 1e-6,
        "expected CNC-M03 tap_cone at shifted (75.0, -30.0), got ({}, {})",
        m03_loc.x,
        m03_loc.y
    );

    let m11 = report
        .diagnostics
        .iter()
        .find(|d| d.code == "CNC-M11" && d.location.as_ref().and_then(|l| l.overlay_kind.as_deref()) == Some("tap_cone"))
        .expect("expected CNC-M11 tap_cone diagnostic");
    let m11_loc = m11.location.as_ref().unwrap();
    assert!(
        (m11_loc.x - 75.0).abs() < 1e-6 && (m11_loc.y - (-30.0)).abs() < 1e-6,
        "expected CNC-M11 tap_cone at shifted (75.0, -30.0), got ({}, {})",
        m11_loc.x,
        m11_loc.y
    );
}
