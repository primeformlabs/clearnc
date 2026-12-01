//! Integration tests for Issue #21 (step-by-step lathe tailstock timeline events)
//! and Issue #22 (Op 1 -> Op 2 flipped feature carryover in CAD Solid & Voxel: High).

use std::path::PathBuf;

use clearnc::compile_program_full;
use clearnc::simulate::{CadContour2D, HEIGHT_SCALE_MM};

fn read_example(name: &str) -> String {
    let p = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("examples")
        .join(name);
    std::fs::read_to_string(&p).unwrap_or_else(|e| panic!("failed reading {}: {e}", p.display()))
}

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

// ============================================================================
// ISSUE #21: Step-by-Step Lathe Tailstock Timeline Events
// ============================================================================

#[test]
fn issue21_tailstock_shaft_emits_timeline_events_and_machine_modes() {
    let src = read_example("tailstock_shaft_lathe.cnc");

    // 1. Manual tailstock machine (jyoti_dx200 -> M00 + checkpoint)
    let res_manual = compile_program_full(
        &src,
        Some("jyoti_dx200"),
        None,
        None,
        Some(true),
        Some("standard"),
    );
    assert!(
        res_manual.ok && res_manual.validation.warning_count() == 0,
        "jyoti_dx200 failed:\n{}",
        res_manual.validation.format_human()
    );
    let sim_m = res_manual.simulation.as_ref().expect("simulation present");
    assert!(sim_m.ok && sim_m.collision_count == 0);
    let setup_m = &sim_m.setups[0];
    let lathe_m = setup_m.lathe.as_ref().expect("lathe sim data");

    assert!(!lathe_m.tailstock_initial_active);
    assert!(!lathe_m.tailstock_active, "final state after retract is inactive");
    assert!((lathe_m.grip_len_mm - 28.0).abs() < 0.01);
    assert!((lathe_m.stick_out_mm - 151.5).abs() < 0.01);
    assert_eq!(lathe_m.tailstock_events.len(), 2);

    let ev_eng_m = &lathe_m.tailstock_events[0];
    let ev_ret_m = &lathe_m.tailstock_events[1];
    assert_eq!(ev_eng_m.action, "engage");
    assert_eq!(ev_eng_m.mode, "manual");
    assert_eq!(ev_eng_m.controller_code, "M00");
    assert!((ev_eng_m.center_z_mm - 8.0).abs() < 0.01);
    assert!(ev_eng_m.retracted_z_mm >= ev_eng_m.center_z_mm + 50.0);

    assert_eq!(ev_ret_m.action, "retract");
    assert_eq!(ev_ret_m.mode, "manual");
    assert_eq!(ev_ret_m.controller_code, "M00");
    assert!(ev_ret_m.segment_index > ev_eng_m.segment_index);

    // Verify exact segment alignment: engage happens AFTER center_drill and BEFORE turn_rough;
    // retract happens AFTER thread and BEFORE part_off.
    let seg_eng_m = &setup_m.segments[ev_eng_m.segment_index];
    assert_eq!(seg_eng_m.index, ev_eng_m.segment_index);
    assert_eq!(seg_eng_m.kind, "tailstock_engage");
    assert_eq!(seg_eng_m.tailstock_state.as_deref(), Some("engaged"));
    assert_eq!(seg_eng_m.tailstock_z, Some(ev_eng_m.center_z_mm));
    assert_eq!(seg_eng_m.mode.as_deref(), Some("manual"));
    assert_eq!(seg_eng_m.controller_code.as_deref(), Some("M00"));
    assert_eq!(seg_eng_m.is_checkpoint, Some(true));
    assert!(seg_eng_m.checkpoint.is_some());

    let seg_ret_m = &setup_m.segments[ev_ret_m.segment_index];
    assert_eq!(seg_ret_m.index, ev_ret_m.segment_index);
    assert_eq!(seg_ret_m.kind, "tailstock_retract");
    assert_eq!(seg_ret_m.tailstock_state.as_deref(), Some("retracted"));
    assert_eq!(seg_ret_m.tailstock_z, Some(ev_ret_m.retracted_z_mm));
    assert_eq!(seg_ret_m.mode.as_deref(), Some("manual"));
    assert_eq!(seg_ret_m.controller_code.as_deref(), Some("M00"));
    assert_eq!(seg_ret_m.is_checkpoint, Some(true));
    assert!(seg_ret_m.checkpoint.is_some());

    let center_drill_idx = setup_m
        .segments
        .iter()
        .rposition(|s| s.op_kind == "center_drill")
        .expect("center_drill segment");
    let first_turn_idx = setup_m
        .segments
        .iter()
        .position(|s| s.op_kind == "turn_rough")
        .expect("turn_rough segment");
    let first_partoff_idx = setup_m
        .segments
        .iter()
        .position(|s| s.op_kind == "part_off")
        .expect("part_off segment");
    assert!(
        ev_eng_m.segment_index > center_drill_idx && ev_eng_m.segment_index < first_turn_idx,
        "engage segment {} must fall after center_drill ({}) and before turn_rough ({})",
        ev_eng_m.segment_index,
        center_drill_idx,
        first_turn_idx
    );
    assert!(
        ev_ret_m.segment_index > first_turn_idx && ev_ret_m.segment_index < first_partoff_idx,
        "retract segment {} must fall after turning ({}) and before part_off ({})",
        ev_ret_m.segment_index,
        first_turn_idx,
        first_partoff_idx
    );

    // 2. Programmable hydraulic machine (okuma_lb3000_ex2 -> auto M56/M55, no checkpoint pause)
    let res_auto = compile_program_full(
        &src,
        Some("okuma_lb3000_ex2"),
        None,
        None,
        Some(true),
        Some("standard"),
    );
    assert!(
        res_auto.ok && res_auto.validation.warning_count() == 0,
        "okuma_lb3000_ex2 failed:\n{}",
        res_auto.validation.format_human()
    );
    let setup_a = &res_auto.simulation.as_ref().expect("sim").setups[0];
    let lathe_a = setup_a.lathe.as_ref().expect("lathe");
    assert!(!lathe_a.tailstock_initial_active);
    assert_eq!(lathe_a.tailstock_events.len(), 2);

    assert_eq!(lathe_a.tailstock_events[0].action, "engage");
    assert_eq!(lathe_a.tailstock_events[0].mode, "auto");
    assert_eq!(lathe_a.tailstock_events[0].controller_code, "M56");
    let seg_eng_a = &setup_a.segments[lathe_a.tailstock_events[0].segment_index];
    assert_eq!(seg_eng_a.kind, "tailstock_engage");
    assert_eq!(seg_eng_a.mode.as_deref(), Some("auto"));
    assert_eq!(seg_eng_a.controller_code.as_deref(), Some("M56"));
    assert_eq!(seg_eng_a.is_checkpoint, Some(false));
    assert!(seg_eng_a.checkpoint.is_none());

    assert_eq!(lathe_a.tailstock_events[1].action, "retract");
    assert_eq!(lathe_a.tailstock_events[1].mode, "auto");
    assert_eq!(lathe_a.tailstock_events[1].controller_code, "M55");
    let seg_ret_a = &setup_a.segments[lathe_a.tailstock_events[1].segment_index];
    assert_eq!(seg_ret_a.kind, "tailstock_retract");
    assert_eq!(seg_ret_a.mode.as_deref(), Some("auto"));
    assert_eq!(seg_ret_a.controller_code.as_deref(), Some("M55"));
    assert_eq!(seg_ret_a.is_checkpoint, Some(false));
}

#[test]
fn issue21_omitted_center_z_defaults_to_front_face_zero() {
    let src = r#"
clearnc v1
program "Tailstock_Default_CenterZ" {
  flavor: lathe
  units: metric
  material: "4140"
}
stock { form: round_bar, dia: 40mm, stick_out: 120mm }
tools {
  tool od_r { type: od_turn, insert: "CNMG120408", hand: right, nose_rad: 0.8mm }
  tool cd3  { type: center_drill, dia: 3.15mm, max_depth: 10mm }
}
profile shaft (side: od) {
  start dia 12mm, z 0mm
  line  dia 34mm, z 0mm
  line  dia 34mm, z -80mm
}
setup "Op 1" {
  workholding { chuck: hard_3jaw, grip_len: 25mm, jaw_face_z: -100mm }
  datum { z_zero: finished_front_face }
  safety { safe_index: (dia 150mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2500 rpm }
  step "Face" {
    face { tool: od_r, from_z: 1mm, to_z: 0mm, doc: 1mm, speed: 180 m/min, feed: 0.2 mm/rev, coolant: flood }
  }
  step "Center drill" {
    center_drill { tool: cd3, depth: 5mm, speed: 1200 rpm, feed: 0.08 mm/rev, coolant: flood }
  }
  step "Engage default center_z" {
    tailstock { action: engage }
  }
  step "Turn" {
    turn_rough { tool: od_r, profile: shaft, doc: 2mm, speed: 180 m/min, feed: 0.22 mm/rev, coolant: flood }
  }
  step "Retract" {
    tailstock { action: retract }
  }
}
"#;
    let res = compile_program_full(
        src,
        Some("syntec_22ta"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    assert!(res.ok, "compile failed:\n{}", res.validation.format_human());
    let lathe = res
        .simulation
        .as_ref()
        .expect("sim")
        .setups[0]
        .lathe
        .as_ref()
        .expect("lathe");
    assert!(!lathe.tailstock_initial_active);
    assert_eq!(lathe.tailstock_events.len(), 2);
    assert_eq!(lathe.tailstock_events[0].center_z_mm, 0.0);
    assert_eq!(lathe.tailstock_events[0].controller_code, "M21");
    assert_eq!(lathe.tailstock_events[1].controller_code, "M22");
}

// ============================================================================
// ISSUE #22: Op 1 -> Op 2 Flipped Feature Carryover (CAD Solid & Voxel: High)
// ============================================================================

const ISSUE_22_REPRO: &str = r#"
clearnc v1

program "Op2_Carryover_Repro" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
  author:   engineer
}

stock {
  form: block
  size: (106mm, 86mm, 18mm)
}

tools {
  tool face50  { type: face_mill, dia: 50mm, flutes: 4, reach: 40mm, max_step_over: 75% }
  tool drill10 { type: twist_drill, dia: 10mm, max_depth: 30mm }
  tool em8     { type: flat_end_mill, dia: 8mm, flutes: 3, flute_len: 24mm, reach: 35mm, center_cutting: true }
  tool em12    { type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 30mm, reach: 45mm, center_cutting: true }
}

contour outer {
  rect center: (0mm, 0mm), size: (100mm, 80mm), corner_rad: 8mm
}

setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 5mm, jaw_top_z: -13.5mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }

  step "Face top" {
    face_mill { tool: face50, from_z: 1mm, to_z: 0mm, step_down: 1mm, step_over: 70%, speed: 2000 rpm, feed: 500 mm/min, coolant: flood }
  }

  step "Two through holes" {
    drill { tool: drill10, at: [(-25mm, 22mm), (25mm, 22mm)], z_top: 0mm, depth: 15mm, peck: 5mm, speed: 2500 rpm, feed: 250 mm/min, coolant: flood }
  }

  step "Through slot" {
    slot { tool: em8, path: line from (-25mm, -18mm) to (25mm, -18mm), width: 8mm, z_top: 0mm, z_bottom: -12.5mm, step_down: 2.5mm, speed: 3000 rpm, feed: 200 mm/min, coolant: flood }
  }

  step "Outer profile" {
    profile_outside { tool: em12, contour: outer, z_top: 0mm, z_bottom: -12.5mm, step_down: 4.2mm, lead_in: arc(rad: 6mm), speed: 3000 rpm, feed: 400 mm/min, coolant: flood }
  }
}

setup "Op 2" (axis: -Z) {
  workholding { type: vise, from_setup: 1, flip: "180deg_about_x", parallels_top_z: -12mm, jaw_top_z: -6mm }
  datum { work_offset: "G55", x_zero: touch_center(outer), y_zero: touch_center(outer), z_zero: finished_bottom_face }
  safety { retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }

  step "Face off tab" {
    face_mill { tool: face50, from_z: 5mm, to_z: 0mm, step_down: 1.7mm, step_over: 70%, speed: 2000 rpm, feed: 500 mm/min, coolant: flood }
  }
}
"#;

#[test]
fn issue22_op2_carries_flipped_through_slot_in_cad_and_all_features_in_voxel() {
    let res = compile_program_full(
        ISSUE_22_REPRO,
        Some("mitsubishi_m80"),
        None,
        None,
        Some(false),
        Some("high"),
    );
    assert!(
        res.ok && res.validation.warning_count() == 0,
        "Issue #22 repro failed:\n{}",
        res.validation.format_human()
    );
    let gv = res.gcode_verification.as_ref().expect("gcode_verify");
    assert!(gv.ok && gv.part_gouges_total == 0, "gouges: {:?}", gv.issues);

    let sim = res.simulation.as_ref().expect("simulation");
    assert!(sim.ok && sim.collision_count == 0);
    assert_eq!(sim.setups.len(), 2);

    let op2_mill = sim.setups[1].mill.as_ref().expect("Op 2 mill sim data");
    let op2_cad = op2_mill.cad.as_ref().expect("Op 2 CAD model");

    // 1. CAD Solid carryover: outer contour, 2 flipped through holes at Y=-22, and 1 flipped through slot at Y=+18
    assert!(op2_cad.inherited_outer.is_some(), "expected inherited_outer in Op 2");
    assert_eq!(op2_cad.inherited_through_holes.len(), 2);
    for h in &op2_cad.inherited_through_holes {
        assert!((h.y - (-22.0)).abs() < 0.05, "hole should flip from +22 to -22, got {h:?}");
        assert!((h.dia - 10.0).abs() < 0.05);
    }

    assert_eq!(
        op2_cad.inherited_through_pockets.len(),
        1,
        "expected flipped through-slot in inherited_through_pockets"
    );
    let slot_pkt = &op2_cad.inherited_through_pockets[0];
    assert!((slot_pkt.z_bottom - (-12.0)).abs() < 0.05);
    assert!((slot_pkt.z_top - 0.0).abs() < 0.05);
    match &slot_pkt.boundary {
        CadContour2D::Polygon { pts } => {
            assert!(pts.len() >= 8, "slot stadium polygon should have rounded ends");
            let avg_y: f64 = pts.iter().map(|p| p[1]).sum::<f64>() / (pts.len() as f64);
            assert!(
                (avg_y - 18.0).abs() < 0.25,
                "flipped slot must sit at Y=+18mm (flipped from -18mm), got avg_y={avg_y:.2}"
            );
            let min_x = pts.iter().map(|p| p[0]).fold(f64::INFINITY, f64::min);
            let max_x = pts.iter().map(|p| p[0]).fold(f64::NEG_INFINITY, f64::max);
            assert!(min_x < -28.0 && max_x > 28.0, "slot X span should cover ~[-29, +29], got [{min_x}, {max_x}]");
        }
        other => panic!("expected Polygon boundary for through slot, got {other:?}"),
    }

    // 2. Voxel: High carryover — before facing (carrier tab intact at Z=+5), after facing (all Op 1 through features exposed!)
    assert!(op2_mill.breakthrough_z_b64.is_some(), "expected breakthrough_z_b64 on flipped Op 2");
    let init_grid = decode_b64_heights(&op2_mill.initial_z_b64);
    let final_grid = decode_b64_heights(&op2_mill.final_z_b64);
    let z_min = op2_mill.stock_min[2];
    assert!((z_min - (-12.0)).abs() < 0.05);

    // Carrier tab starts intact at Z=+5.0 at center before facing
    let z_init_center = sample_grid(&init_grid, op2_mill.stock_min, op2_mill.stock_max, op2_mill.nx, op2_mill.ny, 0.0, 0.0);
    assert!((z_init_center - 5.0).abs() < 0.05);

    // At end of Op 2 (after facing off the 5mm carrier tab down to Z=0):
    // - Solid finished part top at (0, 0) and old unflipped slot position (0, -18) stays at Z=0.0
    let z_solid_center = sample_grid(&final_grid, op2_mill.stock_min, op2_mill.stock_max, op2_mill.nx, op2_mill.ny, 0.0, 0.0);
    let z_solid_unflipped_slot = sample_grid(&final_grid, op2_mill.stock_min, op2_mill.stock_max, op2_mill.nx, op2_mill.ny, 0.0, -18.0);
    assert!((z_solid_center - 0.0).abs() < 0.05, "expected solid Z=0 at center, got {z_solid_center}");
    assert!((z_solid_unflipped_slot - 0.0).abs() < 0.05, "expected solid Z=0 at (0,-18), got {z_solid_unflipped_slot}");

    // - Flipped through holes at (-25, -22) and (25, -22) are cut all the way through to z_min (-12.0)
    let z_hole_l = sample_grid(&final_grid, op2_mill.stock_min, op2_mill.stock_max, op2_mill.nx, op2_mill.ny, -25.0, -22.0);
    let z_hole_r = sample_grid(&final_grid, op2_mill.stock_min, op2_mill.stock_max, op2_mill.nx, op2_mill.ny, 25.0, -22.0);
    assert!((z_hole_l - z_min).abs() < 0.05, "left flipped hole should be at {z_min}, got {z_hole_l}");
    assert!((z_hole_r - z_min).abs() < 0.05, "right flipped hole should be at {z_min}, got {z_hole_r}");

    // - Flipped through slot at Y=+18 (across X in [-25, +25]) is cut all the way through to z_min (-12.0)
    for sx in [-20.0, 0.0, 20.0] {
        let z_slot = sample_grid(&final_grid, op2_mill.stock_min, op2_mill.stock_max, op2_mill.nx, op2_mill.ny, sx, 18.0);
        assert!(
            (z_slot - z_min).abs() < 0.05,
            "flipped through-slot at ({sx}, +18) should be cut through to {z_min}, got {z_slot}"
        );
    }

    // - Outside the Op 1 outer profile (|X|>50 or |Y|>40, plus outside R8 corner) is trimmed away to z_min (-12.0)
    for (ox, oy) in [(52.0, 0.0), (-52.0, 0.0), (0.0, 42.0), (0.0, -42.0), (49.5, 39.5)] {
        let z_out = sample_grid(&final_grid, op2_mill.stock_min, op2_mill.stock_max, op2_mill.nx, op2_mill.ny, ox, oy);
        assert!(
            (z_out - z_min).abs() < 0.05,
            "outside outer profile at ({ox}, {oy}) should be trimmed to {z_min}, got {z_out}"
        );
    }
}

#[test]
fn issue22_two_sided_examples_remain_clean_with_zero_errors_crashes_or_gouges() {
    for ex in ["sensor_bracket_mill3.cnc", "bearing_plate_two_sided_mill3.cnc"] {
        let src = read_example(ex);
        let res = compile_program_full(
            &src,
            Some("mitsubishi_m80"),
            None,
            None,
            Some(true),
            Some("high"),
        );
        assert!(
            res.ok && res.validation.warning_count() == 0,
            "Example '{ex}' failed or warned:\n{}",
            res.validation.format_human()
        );
        let sim = res.simulation.as_ref().expect("sim");
        assert!(
            sim.ok && sim.collision_count == 0,
            "Example '{ex}' had collisions: {:?}",
            sim.collisions
        );
        let gv = res.gcode_verification.as_ref().expect("gcode_verify");
        assert!(
            gv.ok && gv.part_gouges_total == 0,
            "Example '{ex}' had gouges: {:?}",
            gv.issues
        );
        assert_eq!(sim.setups.len(), 2);
        let op2_mill = sim.setups[1].mill.as_ref().expect("Op 2 mill");
        let final_grid = decode_b64_heights(&op2_mill.final_z_b64);
        // Verify outer scrap outside outer_profile is cleanly trimmed away in Op 2 final voxel grid
        let z_edge = sample_grid(
            &final_grid,
            op2_mill.stock_min,
            op2_mill.stock_max,
            op2_mill.nx,
            op2_mill.ny,
            op2_mill.stock_max[0] - 0.5,
            0.0,
        );
        assert!(
            (z_edge - op2_mill.stock_min[2]).abs() < 0.05,
            "Example '{ex}' Op 2 outer scrap should drop to {}, got {z_edge}",
            op2_mill.stock_min[2]
        );
    }
}
