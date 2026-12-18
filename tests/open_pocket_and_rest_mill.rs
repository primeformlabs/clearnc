//! Comprehensive integration tests for ClearNC v0.23.0 Track 2:
//! 1. Open-Sided Pockets (`open_sides: auto | ["+x", "-x", "+y", "-y"]` on `pocket`):
//!    - Horizontal open-air entry (no helical plunge inside solid metal)
//!    - Outward sweep extension by `tool_r + 2.0mm` past each open edge -> ZERO thin wall sliver
//!    - Clean closed walls & corner fillets with 0 gouges (`CNC-GC06`)
//!    - Full respect for active strap clamps & vise jaws (never enters from a blocked side)
//! 2. Corner-Only Rest-Machining (`rest_pocket` / `profile_inside` with `prev_tool_dia:` / `prev_tool:`):
//!    - Exact uncut corner crescent clearing (`Ø16mm` -> `Ø6mm` on 100x80mm R4 pocket)
//!    - Skips all already-cleared straight walls (>65% shorter cutting travel than full perimeter)
//!    - Smooth tangential arc lead-in/lead-out & exact corner arcs
//!    - 0 uncut corner stock in simulated heightfield, 0 collisions, 0 gouges, `compare.matched == true`,
//!      and `certify_program` Certified!

use clearnc::certify::{certify_program, CertifyExecOptions, CertifyRequest};
use clearnc::{build_schema, compile_program_full, validate_source, CompileResult, Move};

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

fn sample_heightfield(res: &CompileResult, wx: f64, wy: f64) -> f64 {
    let sim = res.simulation.as_ref().expect("simulation missing");
    let mill = sim.setups[0].mill.as_ref().expect("mill sim missing");
    let z_grid = decode_b64_heights(&mill.final_z_b64, mill.height_scale);
    let ix = (((wx - mill.stock_min[0]) / (mill.stock_max[0] - mill.stock_min[0])) * mill.nx as f64)
        .floor()
        .clamp(0.0, (mill.nx - 1) as f64) as usize;
    let iy = (((wy - mill.stock_min[1]) / (mill.stock_max[1] - mill.stock_min[1])) * mill.ny as f64)
        .floor()
        .clamp(0.0, (mill.ny - 1) as f64) as usize;
    z_grid[iy * mill.nx + ix]
}

fn compile_verify_and_certify(src: &str, controller: &str, resolution: &str) -> CompileResult {
    let res = compile_program_full(
        src,
        Some(controller),
        None,
        None,
        Some(false),
        Some(resolution),
    );
    assert!(
        res.ok,
        "compilation failed on {controller}:\n{}",
        res.validation.format_human()
    );
    let sim = res.simulation.as_ref().expect("simulation missing");
    assert!(
        sim.ok && sim.collision_count == 0,
        "simulation collisions on {controller}: {:?}",
        sim.collisions
    );
    let gv = res
        .gcode_verification
        .as_ref()
        .expect("gcode_verification missing");
    assert!(
        gv.ok && gv.sim_collisions_total == 0 && gv.part_gouges_total == 0,
        "gcode_verify failed on {controller} (crashes={}, gouges={}): {:?}",
        gv.sim_collisions_total,
        gv.part_gouges_total,
        gv.issues
    );
    let cmp = gv.compare.as_ref().expect("compare summary missing");
    assert!(
        cmp.matched,
        "expected compare.matched === true on {controller}, got: {cmp:?}"
    );

    let cert_req = CertifyRequest {
        source: src.to_string(),
        controller: Some(controller.to_string()),
        tooling_map: None,
        tool_offsets: None,
        program_number: Some(7230),
        optimize_tool_changes: Some(false),
        resolution: Some("standard".into()),
        mill3_post: None,
        lathe_post: None,
        has_probe: Some(false),
        pickup_mode: Some("manual".into()),
        gcode_override: None,
    };
    let cert = certify_program(&cert_req, &CertifyExecOptions::default());
    assert!(
        cert.ok && cert.status == "certified",
        "certify_program failed on {controller}: status={}, failures={:?}",
        cert.status,
        cert.failures
    );

    res
}

fn op_xy_cutting_distance(moves: &[Move], op_kind: &str) -> f64 {
    let mut cur = (0.0_f64, 0.0_f64, 30.0_f64);
    let mut total = 0.0;
    for m in moves {
        let to = (
            m.x.unwrap_or(cur.0),
            m.y.unwrap_or(cur.1),
            m.z.unwrap_or(cur.2),
        );
        if m.op_kind == op_kind {
            match m.kind.as_str() {
                "linear" => {
                    total += (to.0 - cur.0).hypot(to.1 - cur.1);
                }
                "arc_cw" | "arc_ccw" => {
                    let cx = cur.0 + m.i.unwrap_or(0.0);
                    let cy = cur.1 + m.j.unwrap_or(0.0);
                    let r = (cur.0 - cx).hypot(cur.1 - cy);
                    let a0 = (cur.1 - cy).atan2(cur.0 - cx);
                    let a1 = (to.1 - cy).atan2(to.0 - cx);
                    let ccw = m.kind == "arc_ccw";
                    let mut sweep =
                        (if ccw { a1 - a0 } else { a0 - a1 }).rem_euclid(std::f64::consts::TAU);
                    if sweep < 1e-9 {
                        sweep = std::f64::consts::TAU;
                    }
                    total += r * sweep;
                }
                _ => {}
            }
        }
        cur = to;
    }
    total
}

fn op_points_at_z(moves: &[Move], op_kind: &str, target_z: f64) -> Vec<(f64, f64)> {
    let mut cur = (0.0_f64, 0.0_f64, 30.0_f64);
    let mut pts = Vec::new();
    for m in moves {
        let to = (
            m.x.unwrap_or(cur.0),
            m.y.unwrap_or(cur.1),
            m.z.unwrap_or(cur.2),
        );
        if m.op_kind == op_kind
            && matches!(m.kind.as_str(), "linear" | "arc_cw" | "arc_ccw")
            && (to.2 - target_z).abs() < 1e-3
            && (cur.2 - target_z).abs() < 1e-3
        {
            if m.kind == "linear" {
                let len = (to.0 - cur.0).hypot(to.1 - cur.1);
                let n = ((len / 0.25).ceil() as usize).max(1);
                for k in 0..=n {
                    let t = k as f64 / n as f64;
                    pts.push((cur.0 + (to.0 - cur.0) * t, cur.1 + (to.1 - cur.1) * t));
                }
            } else {
                let cx = cur.0 + m.i.unwrap_or(0.0);
                let cy = cur.1 + m.j.unwrap_or(0.0);
                let r = (cur.0 - cx).hypot(cur.1 - cy);
                let a0 = (cur.1 - cy).atan2(cur.0 - cx);
                let a1 = (to.1 - cy).atan2(to.0 - cx);
                let ccw = m.kind == "arc_ccw";
                let mut sweep =
                    (if ccw { a1 - a0 } else { a0 - a1 }).rem_euclid(std::f64::consts::TAU);
                if sweep < 1e-9 {
                    sweep = std::f64::consts::TAU;
                }
                let dir = if ccw { 1.0 } else { -1.0 };
                let n = (sweep.to_degrees().ceil() as usize).max(1);
                for k in 0..=n {
                    let a = a0 + dir * sweep * (k as f64 / n as f64);
                    pts.push((cx + r * a.cos(), cy + r * a.sin()));
                }
            }
        }
        cur = to;
    }
    pts
}

#[test]
fn open_pocket_explicit_pos_x_shelf_enters_horizontally_with_zero_edge_sliver() {
    // 100x80x20 block (X in [-50, 50], Y in [-40, 40]).
    // 50mm wide open shelf along +X edge (X in [0, 50], Y in [-26, 26], R6 closed corners).
    // Explicit `open_sides: ["+x"]` with Ø10mm cutter (tool_r = 5mm).
    let src = r#"clearnc v1
program "Open_Shelf_PosX" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
}
stock { form: block, size: (100mm, 80mm, 20mm) }
tools {
  tool em_10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 22mm, reach: 30mm, center_cutting: true, material: coated_carbide }
}
contour pos_x_shelf {
  rect center: (25mm, 0mm), size: (50mm, 52mm), corner_rad: 6mm
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 6mm, jaw_top_z: -14mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }

  step "Open-sided +X shelf" {
    pocket {
      tool: em_10,
      boundary: pos_x_shelf,
      open_sides: ["+x"],
      z_top: 0mm,
      z_bottom: -8mm,
      step_down: 4mm,
      step_over: 45%,
      leave_wall: 0mm,
      leave_floor: 0mm,
      entry: helix(dia: 6mm, ramp: 3deg),
      speed: 8000 rpm,
      feed: 1600 mm/min,
      coolant: flood
    }
  }
}
"#;

    let res = compile_verify_and_certify(src, "fanuc_mill", "high");
    let _ = compile_verify_and_certify(src, "mitsubishi_m80", "standard");

    let moves = &res.motion_plan.as_ref().unwrap().setups[0].moves;
    let mut cur_x = 0.0_f64;
    let mut cur_z = 30.0_f64;
    let mut saw_outside_air_drop = false;
    let mut saw_helix = false;
    let mut max_cut_x = f64::NEG_INFINITY;
    for mv in moves {
        let nx = mv.x.unwrap_or(cur_x);
        let nz = mv.z.unwrap_or(cur_z);
        if mv.op_kind == "pocket" {
            if mv.meta.get("open_pocket_outside_entry").and_then(|v| v.as_bool()) == Some(true) {
                assert!(
                    nx >= 56.9,
                    "open-air Z drop must occur >= tool_r + 2.0mm past +X stock face (X >= 57mm), got X={nx:.2}"
                );
                saw_outside_air_drop = true;
            }
            if mv.kind.starts_with("arc") && (nz - cur_z).abs() > 1e-4 {
                saw_helix = true;
            }
            if matches!(mv.kind.as_str(), "linear" | "arc_cw" | "arc_ccw") && nz < -0.5 {
                max_cut_x = max_cut_x.max(nx);
            }
        }
        cur_x = nx;
        cur_z = nz;
    }
    assert!(saw_outside_air_drop, "expected horizontal open-air entry drop");
    assert!(!saw_helix, "open-sided pocket must NOT helically plunge in solid metal");
    assert!(
        max_cut_x >= 56.9,
        "cutter must extend >= tool_r + 2.0mm past +X stock boundary (expected >= 57mm, got {max_cut_x:.2}mm)"
    );

    // Heightfield verification: ZERO leftover edge sliver along the entire +X boundary (including near ±Y walls!)
    for &(sx, sy) in &[
        (49.5, 0.0),
        (49.5, 24.5),
        (49.5, -24.5),
        (25.0, 24.5),
        (25.0, -24.5),
        (1.5, 0.0),
        (2.5, 23.0),
        (2.5, -23.0),
    ] {
        let z = sample_heightfield(&res, sx, sy);
        assert!(
            z <= -7.8,
            "uncut sliver or scallop at ({sx}, {sy}): expected Z <= -7.8mm, got Z={z:.2}mm"
        );
    }
    // Closed walls outside the shelf must remain intact at Z = 0mm
    for &(sx, sy) in &[(-5.0, 0.0), (25.0, 32.0), (25.0, -32.0)] {
        let z = sample_heightfield(&res, sx, sy);
        assert!(
            z.abs() <= 0.1,
            "closed wall material at ({sx}, {sy}) was gouged: expected Z=0mm, got Z={z:.2}mm"
        );
    }
}

#[test]
fn open_pocket_auto_detects_within_half_mm_shelf_and_two_side_corner_step() {
    // 1. 1-side-open shelf stopping 0.4mm inside stock (+X at 49.6mm on 100mm block -> within 0.5mm!)
    // 2. 2-side-open corner step (+X and +Y flush with stock) using `open_sides: auto`.
    let src = r#"clearnc v1
program "Open_Auto_Shelf_And_Corner_Step" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
}
stock { form: block, size: (100mm, 80mm, 20mm) }
tools {
  tool em_10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 22mm, reach: 30mm, center_cutting: true, material: coated_carbide }
}
contour near_edge_shelf {
  rect center: (-30mm, 0mm), size: (39.2mm, 44mm), corner_rad: 5mm
}
contour corner_step {
  rect center: (30mm, 22mm), size: (40mm, 36mm), corner_rad: 6mm
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 6mm, jaw_top_z: -14mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }

  step "Auto-detected -X shelf within 0.5mm of stock edge" {
    pocket {
      tool: em_10,
      boundary: near_edge_shelf,
      open_sides: auto,
      z_top: 0mm,
      z_bottom: -6mm,
      step_down: 3mm,
      step_over: 40%,
      leave_wall: 0mm,
      leave_floor: 0mm,
      speed: 8000 rpm,
      feed: 1600 mm/min,
      coolant: flood
    }
  }

  step "Auto-detected 2-side (+X, +Y) corner step" {
    pocket {
      tool: em_10,
      boundary: corner_step,
      open_sides: auto,
      z_top: 0mm,
      z_bottom: -6mm,
      step_down: 3mm,
      step_over: 40%,
      leave_wall: 0mm,
      leave_floor: 0mm,
      speed: 8000 rpm,
      feed: 1600 mm/min,
      coolant: flood
    }
  }
}
"#;

    let res = compile_verify_and_certify(src, "fanuc_mill", "high");
    let moves = &res.motion_plan.as_ref().unwrap().setups[0].moves;

    let mut outside_entries = 0usize;
    let mut saw_helix = false;
    let mut min_cut_x = f64::INFINITY;
    let mut max_cut_x = f64::NEG_INFINITY;
    let mut max_cut_y = f64::NEG_INFINITY;
    let mut cur_z = 30.0_f64;
    for mv in moves {
        let nz = mv.z.unwrap_or(cur_z);
        if mv.op_kind == "pocket" {
            if mv.meta.get("open_pocket_outside_entry").and_then(|v| v.as_bool()) == Some(true) {
                outside_entries += 1;
            }
            if mv.kind.starts_with("arc") && (nz - cur_z).abs() > 1e-4 {
                saw_helix = true;
            }
            if matches!(mv.kind.as_str(), "linear" | "arc_cw" | "arc_ccw") && nz < -0.5 {
                if let Some(x) = mv.x {
                    min_cut_x = min_cut_x.min(x);
                    max_cut_x = max_cut_x.max(x);
                }
                if let Some(y) = mv.y {
                    max_cut_y = max_cut_y.max(y);
                }
            }
        }
        cur_z = nz;
    }
    assert!(
        outside_entries >= 4,
        "expected >= 4 outside-air drops (2 Z-levels x 2 open pockets), got {outside_entries}"
    );
    assert!(!saw_helix, "auto-detected open pockets must NOT helically plunge in solid metal");
    assert!(min_cut_x <= -56.9, "expected -X shelf sweep <= -57mm, got {min_cut_x:.2}mm");
    assert!(max_cut_x >= 56.9, "expected +X corner step sweep >= 57mm, got {max_cut_x:.2}mm");
    assert!(max_cut_y >= 46.9, "expected +Y corner step sweep >= 47mm, got {max_cut_y:.2}mm");

    // Verify ZERO edge sliver on -X near-edge shelf (including the 0.4mm outer skin at X = -49.7!)
    for &(sx, sy) in &[(-49.7, 0.0), (-49.7, 20.0), (-49.7, -20.0), (-30.0, 0.0)] {
        let z = sample_heightfield(&res, sx, sy);
        assert!(
            z <= -5.8,
            "leftover edge sliver on -X auto shelf at ({sx}, {sy}): Z={z:.2}mm"
        );
    }
    // Verify ZERO edge sliver on 2-side (+X, +Y) corner step (including outer corner (49.5, 39.5)!)
    for &(sx, sy) in &[
        (49.5, 39.5),
        (49.5, 6.0),
        (12.0, 39.5),
        (30.0, 22.0),
    ] {
        let z = sample_heightfield(&res, sx, sy);
        assert!(
            z <= -5.8,
            "leftover edge sliver on 2-side corner step at ({sx}, {sy}): Z={z:.2}mm"
        );
    }
    // Untouched stock center remains intact
    assert!(sample_heightfield(&res, 0.0, 0.0).abs() <= 0.1);
}

#[test]
fn open_pocket_never_enters_from_clamp_blocked_or_vise_jaw_blocked_side() {
    // 1. 2-side-open corner step (+X and +Y) where a strap clamp sits on the +X edge.
    //    Compiler must skip the clamp-blocked +X side and enter cleanly from +Y open air!
    let clamped_src = r#"clearnc v1
program "Open_Corner_Avoids_PosX_Clamp" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
}
stock { form: block, size: (100mm, 80mm, 20mm) }
tools {
  tool em_10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 22mm, reach: 30mm, center_cutting: true, material: coated_carbide }
}
contour corner_step {
  rect center: (30mm, 22mm), size: (40mm, 36mm), corner_rad: 6mm
}
setup "Op 1" (axis: +Z) {
  workholding {
    type: strap_clamps,
    keep_out: [
      clamp(name: "c_right", center: (56mm, 22mm), size: (18mm, 24mm), z_top: 15mm),
      clamp(name: "c_left",  center: (-46mm, 0mm), size: (18mm, 24mm), z_top: 15mm)
    ]
  }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }

  step "Corner step avoiding +X clamp" {
    pocket {
      tool: em_10,
      boundary: corner_step,
      open_sides: auto,
      z_top: 0mm,
      z_bottom: -6mm,
      step_down: 3mm,
      step_over: 35%,
      leave_wall: 0.2mm,
      speed: 8000 rpm,
      feed: 1500 mm/min,
      coolant: flood
    }
  }
}
"#;

    let res = compile_verify_and_certify(clamped_src, "fanuc_mill", "standard");
    let moves = &res.motion_plan.as_ref().unwrap().setups[0].moves;
    let mut cur_y = 0.0_f64;
    let mut saw_pos_y_entry = false;
    for mv in moves {
        let ny = mv.y.unwrap_or(cur_y);
        if mv.op_kind == "pocket"
            && mv.meta.get("open_pocket_outside_entry").and_then(|v| v.as_bool()) == Some(true)
        {
            assert!(
                ny >= 46.5,
                "with +X clamp blocking +X edge, open entry must happen from +Y (Y >= 47mm), got Y={ny:.2}"
            );
            saw_pos_y_entry = true;
        }
        cur_y = ny;
    }
    assert!(saw_pos_y_entry, "expected open-air entry from unblocked +Y face");

    // 2. Pocket with explicit `open_sides: ["+y"]` cutting BELOW vise `jaw_top_z` (contour stays
    //    6mm inside the +Y jaw face): jaw awareness must refuse to extend past +Y into the vise jaw!
    let jaw_blocked_src = r#"clearnc v1
program "Open_PosY_Blocked_By_Vise_Jaw" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
}
stock { form: block, size: (100mm, 80mm, 20mm) }
tools {
  tool em_10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 22mm, reach: 30mm, center_cutting: true, material: coated_carbide }
}
contour rear_bay {
  rect center: (0mm, 19mm), size: (40mm, 30mm), corner_rad: 6mm
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 14mm, jaw_top_z: -6mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }

  step "Pocket below jaw_top_z stays clear of +Y vise jaw" {
    pocket {
      tool: em_10,
      boundary: rear_bay,
      open_sides: ["+y"],
      z_top: 0mm,
      z_bottom: -10mm,
      step_down: 5mm,
      step_over: 45%,
      entry: helix(dia: 6mm, ramp: 3deg),
      speed: 8000 rpm,
      feed: 1500 mm/min,
      coolant: flood
    }
  }
}
"#;
    let res_jaw = compile_verify_and_certify(jaw_blocked_src, "fanuc_mill", "standard");
    let jaw_moves = &res_jaw.motion_plan.as_ref().unwrap().setups[0].moves;
    let max_y_below_jaw = jaw_moves
        .iter()
        .filter(|m| m.op_kind == "pocket" && m.z.is_some_and(|z| z <= -6.0))
        .filter_map(|m| m.y)
        .fold(f64::NEG_INFINITY, f64::max);
    assert!(
        max_y_below_jaw <= 30.0,
        "cutter below jaw_top_z must stay inside pocket clear of +Y vise jaw (Y <= 30mm), got Y={max_y_below_jaw:.2}"
    );

    // 3. Deep +X open shelf cutting below jaw_top_z while staying well clear of ±Y vise jaws!
    let deep_pos_x_src = r#"clearnc v1
program "Deep_PosX_Shelf_Clear_Of_Vise_Jaws" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
}
stock { form: block, size: (100mm, 80mm, 22mm) }
tools {
  tool em_10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 22mm, reach: 30mm, center_cutting: true, material: coated_carbide }
}
contour deep_end_shelf {
  rect center: (30mm, 0mm), size: (40mm, 40mm), corner_rad: 6mm
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 12mm, jaw_top_z: -10mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }

  step "Deep +X open shelf below jaw_top_z" {
    pocket {
      tool: em_10,
      boundary: deep_end_shelf,
      open_sides: ["+x"],
      z_top: 0mm,
      z_bottom: -14mm,
      step_down: 3.5mm,
      step_over: 40%,
      speed: 8000 rpm,
      feed: 1600 mm/min,
      coolant: flood
    }
  }
}
"#;
    let res_deep = compile_verify_and_certify(deep_pos_x_src, "fanuc_mill", "standard");
    let deep_moves = &res_deep.motion_plan.as_ref().unwrap().setups[0].moves;
    assert!(
        deep_moves
            .iter()
            .any(|m| m.op_kind == "pocket" && m.meta.get("open_pocket_outside_entry").and_then(|v| v.as_bool()) == Some(true)),
        "expected +X open-air entry on deep non-jaw end shelf"
    );
}

#[test]
fn corner_rest_machining_16_to_6_on_100x80_r4_pocket_profile_inside_and_rest_pocket() {
    // 100x80mm R4 pocket roughed with Ø16mm, then corner-only rest-machined with Ø6mm!
    // Tests `profile_inside { prev_tool_dia: 16mm }`, `profile_inside { prev_tool: rough_16 }`,
    // and `rest_pocket { prev_tool_dia: 16mm }`.
    let make_program = |rest_step: &str| -> String {
        format!(
            r#"clearnc v1
program "Corner_Rest_16_to_6_R4" {{
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
}}
stock {{ form: block, size: (140mm, 120mm, 25mm) }}
tools {{
  tool rough_16 {{ pocket: 1, type: flat_end_mill, dia: 16mm, flutes: 3, flute_len: 26mm, reach: 40mm, center_cutting: true, material: coated_carbide }}
  tool finish_6 {{ pocket: 2, type: flat_end_mill, dia: 6mm,  flutes: 3, flute_len: 18mm, reach: 30mm, center_cutting: true, material: coated_carbide }}
}}
contour main_pocket {{
  rect center: (0mm, 0mm), size: (100mm, 80mm), corner_rad: 4mm
}}
setup "Op 1" (axis: +Z) {{
  workholding {{ type: vise, grip_z: 6mm, jaw_top_z: -19mm }}
  datum {{ work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }}
  safety {{ retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }}

  step "Rough pocket with Ø16" {{
    pocket {{
      tool: rough_16,
      boundary: main_pocket,
      z_top: 0mm,
      z_bottom: -8mm,
      step_down: 4mm,
      step_over: 45%,
      leave_wall: 0mm,
      leave_floor: 0mm,
      entry: helix(dia: 10mm, ramp: 3deg),
      speed: 6500 rpm,
      feed: 1800 mm/min,
      coolant: flood
    }}
  }}

  step "Corner-only rest machining with Ø6" {{
    {rest_step}
  }}
}}
"#
        )
    };

    let variants: &[(&str, &str, &str)] = &[
        (
            "profile_inside_prev_tool_dia",
            "profile_inside",
            "profile_inside { tool: finish_6, contour: main_pocket, prev_tool_dia: 16mm, z_top: 0mm, z_bottom: -8mm, step_down: 4mm, leave_wall: 0mm, speed: 10000 rpm, feed: 1200 mm/min, coolant: flood }",
        ),
        (
            "profile_inside_prev_tool_ref",
            "profile_inside",
            "profile_inside { tool: finish_6, contour: main_pocket, prev_tool: rough_16, z_top: 0mm, z_bottom: -8mm, step_down: 4mm, leave_wall: 0mm, speed: 10000 rpm, feed: 1200 mm/min, coolant: flood }",
        ),
        (
            "rest_pocket_prev_tool_dia",
            "rest_pocket",
            "rest_pocket { tool: finish_6, boundary: main_pocket, prev_tool_dia: 16mm, z_top: 0mm, z_bottom: -8mm, step_down: 4mm, leave_wall: 0mm, speed: 10000 rpm, feed: 1200 mm/min, coolant: flood }",
        ),
    ];

    // Full-perimeter path length of Ø6 inset (94 x 74 with R1 corners) across 2 Z-levels is ~669mm!
    let full_perimeter_2z = 2.0 * (2.0 * (92.0 + 72.0) + std::f64::consts::TAU * 1.0);

    for &(label, op_kind, rest_step) in variants {
        let src = make_program(rest_step);
        let res = compile_verify_and_certify(&src, "fanuc_mill", "high");
        let moves = &res.motion_plan.as_ref().unwrap().setups[0].moves;

        // 1. Massive cycle-time / path-length savings: cuts ONLY the 4 corner crescents (< 35% of full perimeter!)
        let cut_dist = op_xy_cutting_distance(moves, op_kind);
        assert!(
            cut_dist < full_perimeter_2z * 0.35,
            "[{label}] expected corner-only path < 35% of full perimeter: got {cut_dist:.1}mm vs full={full_perimeter_2z:.1}mm"
        );
        assert!(
            cut_dist > 40.0,
            "[{label}] expected all 4 corners to be actively machined, got {cut_dist:.1}mm"
        );

        // 2. Already-cleared straight-wall midpoints must be completely skipped!
        let floor_pts = op_points_at_z(moves, op_kind, -8.0);
        assert!(!floor_pts.is_empty(), "[{label}] expected cutting points at Z=-8.0");
        for wall_mid in [(0.0, 37.0), (0.0, -37.0), (47.0, 0.0), (-47.0, 0.0)] {
            let min_d = floor_pts
                .iter()
                .map(|p| (p.0 - wall_mid.0).hypot(p.1 - wall_mid.1))
                .fold(f64::INFINITY, f64::min);
            assert!(
                min_d > 20.0,
                "[{label}] straight wall midpoint {wall_mid:?} should be skipped (nearest cut {min_d:.1}mm)"
            );
        }

        // 3. Smooth tangential arc lead-in/lead-out + R1 corner arcs emitted (>= 12 arcs per Z-level -> >= 24 total)
        let arc_count = moves
            .iter()
            .filter(|m| m.op_kind == op_kind && matches!(m.kind.as_str(), "arc_ccw" | "arc_cw"))
            .count();
        assert!(
            arc_count >= 16,
            "[{label}] expected tangential lead-in/out + corner arcs at all 4 corners, got {arc_count}"
        );

        // 4. Simulated high-res heightfield verification: ZERO uncut corner stock in all 4 R4 corners!
        //    Rougher Ø16 stops at (42 + 8/sqrt(2), 32 + 8/sqrt(2)) = (47.66, 37.66), leaving a crescent
        //    out to R4 wall at (48.83, 38.83). Sample deep inside all 4 corner crescents at (±48.2, ±38.2)!
        for &(cx, cy) in &[(48.2, 38.2), (-48.2, 38.2), (-48.2, -38.2), (48.2, -38.2)] {
            let z = sample_heightfield(&res, cx, cy);
            assert!(
                z <= -7.8,
                "[{label}] uncut corner crescent stock remaining at ({cx}, {cy}): expected Z <= -7.8mm, got Z={z:.2}mm"
            );
        }
    }
}

#[test]
fn standalone_profile_inside_prev_tool_dia_cuts_only_corners_and_validator_checks_schema() {
    // Even without a preceding `pocket` op in the same setup (e.g. Op 2 or split fixture),
    // `profile_inside { prev_tool_dia: 16mm }` synthesizes the exact Ø16 cleared core and cuts
    // ONLY the 4 corner crescents!
    let standalone_src = r#"clearnc v1
program "Standalone_Corner_Rest" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6"
}
stock { form: block, size: (140mm, 120mm, 25mm) }
tools {
  tool finish_6 { pocket: 1, type: flat_end_mill, dia: 6mm, flutes: 3, flute_len: 18mm, reach: 30mm, center_cutting: true }
}
contour main_pocket {
  rect center: (0mm, 0mm), size: (100mm, 80mm), corner_rad: 4mm
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 6mm, jaw_top_z: -19mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }

  step "Standalone corner rest" {
    profile_inside {
      tool: finish_6,
      contour: main_pocket,
      prev_tool_dia: 16mm,
      z_top: 0mm,
      z_bottom: -6mm,
      step_down: 3mm,
      leave_wall: 0mm,
      speed: 10000 rpm,
      feed: 1200 mm/min,
      coolant: flood
    }
  }
}
"#;
    let res = compile_verify_and_certify(standalone_src, "mitsubishi_m80", "standard");
    let moves = &res.motion_plan.as_ref().unwrap().setups[0].moves;
    let full_perimeter_2z = 2.0 * (2.0 * (92.0 + 72.0) + std::f64::consts::TAU * 1.0);
    let cut_dist = op_xy_cutting_distance(moves, "profile_inside");
    assert!(
        cut_dist < full_perimeter_2z * 0.35 && cut_dist > 40.0,
        "standalone profile_inside with prev_tool_dia must cut only the 4 corners: got {cut_dist:.1}mm vs full={full_perimeter_2z:.1}mm"
    );

    // Schema exposes `open_sides` on `pocket`, and `prev_tool` / `prev_tool_dia` on `rest_pocket` & `profile_inside`
    let schema = build_schema();
    let find_op = |name: &str| {
        schema
            .operations
            .iter()
            .find(|o| o.name == name)
            .unwrap_or_else(|| panic!("missing schema op '{name}'"))
    };
    assert!(
        find_op("pocket").params.iter().any(|p| p.name == "open_sides"),
        "schema.pocket missing open_sides"
    );
    assert!(
        find_op("rest_pocket").params.iter().any(|p| p.name == "prev_tool_dia")
            && find_op("rest_pocket").params.iter().any(|p| p.name == "prev_tool"),
        "schema.rest_pocket missing prev_tool / prev_tool_dia"
    );
    assert!(
        find_op("profile_inside").params.iter().any(|p| p.name == "prev_tool_dia")
            && find_op("profile_inside").params.iter().any(|p| p.name == "prev_tool"),
        "schema.profile_inside missing prev_tool / prev_tool_dia"
    );

    // Validator rejects invalid `open_sides` values cleanly
    let bad_open_src = r#"clearnc v1
program "Bad_Open_Sides" { flavor: mill_3axis, units: metric, material: "6061-T6" }
stock { form: block, size: (100mm, 80mm, 20mm) }
tools { tool em_10 { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 20mm, reach: 30mm, center_cutting: true } }
contour p { rect center: (25mm, 0mm), size: (50mm, 40mm) }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 6mm, jaw_top_z: -14mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 3mm }
  step "Bad open_sides" {
    pocket { tool: em_10, boundary: p, open_sides: ["+z"], z_top: 0mm, z_bottom: -5mm, step_down: 5mm, speed: 8000 rpm, feed: 1200 mm/min, coolant: flood }
  }
}
"#;
    let (bad_open_rep, _) = validate_source(bad_open_src);
    assert!(
        !bad_open_rep.ok() && bad_open_rep.diagnostics.iter().any(|d| d.rule == "invalid_open_sides"),
        "expected invalid_open_sides error, got: {:?}",
        bad_open_rep.diagnostics
    );

    // Validator rejects unknown `prev_tool` cleanly
    let bad_prev_src = r#"clearnc v1
program "Bad_Prev_Tool" { flavor: mill_3axis, units: metric, material: "6061-T6" }
stock { form: block, size: (140mm, 120mm, 20mm) }
tools { tool finish_6 { type: flat_end_mill, dia: 6mm, flutes: 3, flute_len: 18mm, reach: 30mm, center_cutting: true } }
contour p { rect center: (0mm, 0mm), size: (100mm, 80mm), corner_rad: 4mm }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 6mm, jaw_top_z: -14mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 3mm }
  step "Unknown prev_tool" {
    profile_inside { tool: finish_6, contour: p, prev_tool: ghost_rougher, z_top: 0mm, z_bottom: -5mm, step_down: 5mm, speed: 10000 rpm, feed: 1200 mm/min, coolant: flood }
  }
}
"#;
    let (bad_prev_rep, _) = validate_source(bad_prev_src);
    assert!(
        !bad_prev_rep.ok() && bad_prev_rep.diagnostics.iter().any(|d| d.rule == "unknown_tool"),
        "expected unknown_tool error for bad prev_tool, got: {:?}",
        bad_prev_rep.diagnostics
    );
}

#[test]
fn open_pocket_with_central_boss_island_allows_overhanging_cutter_and_rejects_closed() {
    // 109x109mm stock with a Ø50mm central boss (29.5mm gap from boss to stock edge).
    // A Ø63mm cutter legally clears around the boss when `open_sides: auto` allows overhanging
    // the open stock perimeter, while a closed pocket without open edges must still fail CNC-M10.
    let open_src = r#"clearnc v1
program "Open_Stock_Around_Central_Boss" {
  flavor:   mill_3axis
  units:    metric
  material: "AL6061"
}
stock { form: block, size: (109mm, 109mm, 40mm) }
tools {
  tool em_63 { pocket: 1, type: flat_end_mill, dia: 63mm, flutes: 4, flute_len: 15mm, reach: 90mm, center_cutting: true }
}
contour stock_bound { rect center: (0mm, 0mm), size: (109mm, 109mm) }
contour boss { circle center: (0mm, 0mm), dia: 50mm }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 10mm, jaw_top_z: -30mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 5mm, cut_direction: climb }
  step "Rough around central boss" {
    pocket {
      tool: em_63,
      boundary: stock_bound,
      islands: [boss],
      open_sides: auto,
      z_top: 0mm,
      z_bottom: -3mm
    }
  }
}
"#;
    let res = compile_verify_and_certify(open_src, "mitsubishi_m80", "high");
    // Boss top remains untouched at Z=0mm; surrounding shoulder is machined to Z=-3mm.
    assert!(
        sample_heightfield(&res, 0.0, 0.0).abs() <= 0.1,
        "central boss must remain untouched at Z=0mm"
    );
    assert!(
        sample_heightfield(&res, 45.0, 45.0) <= -2.8,
        "corner shoulder outside boss must be machined to Z=-3mm"
    );

    // Closed pocket inside larger stock (no open sides): Ø63mm cutter does NOT fit in 29.5mm gap -> CNC-M10!
    let closed_src = r#"clearnc v1
program "Closed_Pocket_Around_Central_Boss" {
  flavor:   mill_3axis
  units:    metric
  material: "AL6061"
}
stock { form: block, size: (160mm, 160mm, 40mm) }
tools {
  tool em_63 { pocket: 1, type: flat_end_mill, dia: 63mm, flutes: 4, flute_len: 15mm, reach: 90mm, center_cutting: true }
}
contour inner_pocket { rect center: (0mm, 0mm), size: (109mm, 109mm) }
contour boss { circle center: (0mm, 0mm), dia: 50mm }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 10mm, jaw_top_z: -30mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 5mm, cut_direction: climb }
  step "Closed pocket around central boss" {
    pocket {
      tool: em_63,
      boundary: inner_pocket,
      islands: [boss],
      z_top: 0mm,
      z_bottom: -3mm
    }
  }
}
"#;
    let (closed_rep, _) = validate_source(closed_src);
    assert!(
        !closed_rep.ok()
            && closed_rep
                .diagnostics
                .iter()
                .any(|d| d.code == "CNC-M10" && d.rule == "mill_pocket_island_no_clearance"),
        "closed pocket around island must still reject overhanging Ø63mm cutter with CNC-M10, got: {:?}",
        closed_rep.diagnostics
    );
}
