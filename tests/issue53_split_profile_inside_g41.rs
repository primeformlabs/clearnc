//! Regression tests for GitHub Issue #53 (and PR #54):
//! 1. Split `profile_inside` on multi-stage narrow slots must plunge/retract on the
//!    open-air slot centerline and activate/cancel `G41`/`G40` on non-zero XY moves
//!    (>= 0.20mm), preserving smooth tangential arc lead-in/out without wall plunges
//!    or zero-length G41/G40 blocks.
//! 2. Cross-op region-first Left/Right clustering for:
//!    - consecutive rough + finish split `face_mill` ops in the same `step` (1 crossing),
//!    - consecutive corner-peel + rough + finish split `profile_outside` ops in the same `step` (1 crossing).

use clearnc::{compile_program_full, CompiledGcode};

#[test]
fn issue53_split_profile_inside_plunges_on_centerline_with_nonzero_g41_g40() {
    let src = r#"
clearnc v1
program "Issue53_Split_Slot_G41" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}
coords { origin: (312.5mm, 60.0mm) }
stock { form: block, size: (650mm, 145mm, 25.5mm) }
tools {
  tool slot_8 { pocket: 4, type: flat_end_mill, dia: 8mm, flutes: 3, flute_len: 23mm, reach: 26mm, shank_dia: 8mm, holder_dia: 36mm, center_cutting: true, comp_mode: wear, material: coated_carbide }
}
safety {
  retract_z:     100mm
  clearance_z:   2.0mm
  cut_direction: climb
}
contour slot_thru (mirror: [y]) {
  rect center: (437.50mm, 20.00mm), size: (274.00mm, 9.10mm), corner_rad: 4.55mm
}
setup "Op 1 - Split 9.10mm Slots" (axis: +Z) {
  workholding {
    type:            strap_clamps
    clamp_clearance: 3.0mm
    blend_overlap:   4.0mm
    stages: [
      stage(
        name: "1A",
        keep_out: [
          clamp(name: "op1_edge_a", edge: "+y", at: 300mm, width: 110mm, bite: 59mm, overhang: 80mm, z_top: 23mm, mirror: [x, y])
        ]
      ),
      stage(
        name: "1B",
        keep_out: [
          clamp(name: "op1_edge_b", edge: "+y", at: 130mm, width: 120mm, bite: 26mm, overhang: 80mm, z_top: 23mm, mirror: [x, y])
        ]
      )
    ]
  }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  defaults { coolant: flood }

  step "Rough and finish split 9.10mm slots" {
    defaults { tool: slot_8, z_bottom: -20.5mm, speed: 3450 rpm }
    pocket         { boundary: slot_thru, z_top: 0mm, step_down: 3.0mm, step_over: 22%, entry: helix(dia: 0.7mm, ramp: 2deg), leave_wall: 0.12mm, comp_mode: cam, feed: 540 mm/min }
    profile_inside { contour:  slot_thru, z_top: 0mm, step_down: 10.3mm, comp_mode: wear, lead_in: arc(rad: 0.45mm), feed: 340 mm/min }
  }
}
"#;
    let res = compile_program_full(src, Some("mitsubishi_m80"), None, Some(5301), Some(false), None);
    assert!(res.ok, "Compile failed: {:#?}", res.validation.diagnostics);
    assert!(
        res.simulation.as_ref().is_some_and(|s| s.collisions.is_empty()),
        "Expected 0 simulation collisions, got: {:?}",
        res.simulation.as_ref().map(|s| &s.collisions)
    );
    assert!(
        res.gcode_verification.as_ref().is_some_and(|v| v.ok),
        "Expected G-code verification to pass"
    );

    let gcode = match res.gcode.as_ref().unwrap() {
        CompiledGcode::Setups(m) => m.get("setup_1").unwrap(),
        CompiledGcode::Single(s) => s,
    };

    // Audit every G41/G42 and G40 line:
    // 1. Both G41 and G40 MUST be emitted for split profile_inside wear comp.
    // 2. Every G41 startup and G40 cancel MUST have real non-zero XY displacement (>= 0.20mm),
    //    never a zero-length block that triggers Mitsubishi M80 P153 cutter-comp alarms.
    // 3. The plunge position immediately before G41 MUST be on the open-air slot centerline
    //    (|Y| ≈ 40.0mm), NOT on the finished wall (|Y| = 39.45 or 40.55mm).
    let mut cur_x = 0.0f64;
    let mut cur_y = 0.0f64;
    let mut g41_count = 0usize;
    let mut g40_count = 0usize;

    for (idx, raw) in gcode.lines().enumerate() {
        let ln = raw.trim();
        if ln.is_empty() || ln.starts_with('(') || ln.starts_with('%') || ln.starts_with('O') {
            continue;
        }
        let code = ln.split('(').next().unwrap_or(ln);
        // Skip header safety block (G21 G17 G40 G49 G80 G90 G94)
        if code.contains("G21") || code.contains("G49") || code.contains("G52") {
            continue;
        }
        let mut nx = cur_x;
        let mut ny = cur_y;
        for tok in code.split_whitespace() {
            if let Some(v) = tok.strip_prefix('X').and_then(|s| s.parse::<f64>().ok()) {
                nx = v;
            } else if let Some(v) = tok.strip_prefix('Y').and_then(|s| s.parse::<f64>().ok()) {
                ny = v;
            }
        }
        let xy_dist = (nx - cur_x).hypot(ny - cur_y);

        if code.contains("G41") || code.contains("G42") {
            g41_count += 1;
            assert!(
                xy_dist >= 0.20 - 1e-4,
                "Line {}: G41/G42 startup has near-zero XY displacement ({xy_dist:.4}mm) on `{ln}` (from X{cur_x:.3} Y{cur_y:.3})",
                idx + 1
            );
            assert!(
                (cur_y.abs() - 40.0).abs() <= 0.10,
                "Line {}: Split slot finish must plunge near open-air centerline |Y|=40.0mm, not on wall (got Y={cur_y:.3}) before `{ln}`",
                idx + 1
            );
        } else if code.contains("G40") {
            g40_count += 1;
            assert!(
                xy_dist >= 0.20 - 1e-4,
                "Line {}: G40 cancel has near-zero XY displacement ({xy_dist:.4}mm) on `{ln}` (from X{cur_x:.3} Y{cur_y:.3})",
                idx + 1
            );
            assert!(
                (ny.abs() - 40.0).abs() <= 0.10,
                "Line {}: Split slot finish G40 cancel must pull back to open-air centerline |Y|=40.0mm (got Y={ny:.3}) on `{ln}`",
                idx + 1
            );
        }

        cur_x = nx;
        cur_y = ny;
    }

    assert!(
        g41_count >= 4 && g41_count == g40_count,
        "Expected balanced G41/G40 wear-comp passes across Stage 1A/1B split slots, got g41={g41_count}, g40={g40_count}"
    );
}

#[test]
fn issue53_cross_op_face_mill_rough_and_finish_clusters_left_right_single_crossing() {
    let src = r#"
clearnc v1
program "Issue53_FaceMill_CrossOp_Cluster" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (650mm, 145mm, 25.5mm) }
tools {
  tool fm_50 { pocket: 1, type: face_mill, dia: 50mm, flutes: 5, flute_len: 10mm, reach: 45mm, shank_dia: 22mm, holder_dia: 50mm, material: coated_carbide }
}
safety { retract_z: 100mm, clearance_z: 2.0mm, cut_direction: climb }
setup "Op 1 - Multi-stage Face Rough + Finish" (axis: +Z) {
  workholding {
    type:            strap_clamps
    clamp_clearance: 3.0mm
    blend_overlap:   4.0mm
    stages: [
      stage(
        name: "1A",
        keep_out: [
          clamp(name: "op1_edge_a", edge: "+y", at: 300mm, width: 110mm, bite: 59mm, overhang: 80mm, z_top: 23mm, mirror: [x, y])
        ]
      ),
      stage(
        name: "1B",
        keep_out: [
          clamp(name: "op1_edge_b", edge: "+y", at: 130mm, width: 120mm, bite: 26mm, overhang: 80mm, z_top: 23mm, mirror: [x, y])
        ]
      )
    ]
  }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  defaults { coolant: flood }

  step "Face top datum to Z0" {
    defaults { tool: fm_50 }
    face_mill { from_z: 2.0mm, to_z: 0.3mm, step_down: 0.85mm, step_over: 65%, speed: 800 rpm, feed: 480 mm/min }
    face_mill { from_z: 0.3mm, to_z: 0.0mm, step_down: 0.3mm,  step_over: 65%, speed: 950 rpm, feed: 360 mm/min }
  }
}
"#;
    let res = compile_program_full(src, Some("mitsubishi_m80"), None, Some(5302), Some(false), None);
    assert!(res.ok, "Compile failed: {:#?}", res.validation.diagnostics);
    assert_eq!(res.simulation.as_ref().unwrap().collision_count, 0);
    assert!(res.gcode_verification.as_ref().is_some_and(|v| v.ok));

    let moves = &res.motion_plan.as_ref().unwrap().setups[0].moves;
    let swap_idx = moves
        .iter()
        .position(|m| m.op_kind == "clamp_swap" || m.kind == "clamp_swap")
        .expect("clamp_swap");

    // Stage 1B exposes Left (-X) and Right (+X) ends around center clamps.
    // Rough + Finish face_mill must complete one end all the way down to Z0 before
    // crossing ONCE to the opposite end (1 X-side flip, not 3!).
    let mut s1b_x_flips = 0usize;
    let mut last_x_side: Option<i8> = None;
    let mut cur_x = 0.0f64;
    let mut cur_z = 100.0f64;
    let mut reached_z0_left = false;
    let mut reached_z0_right = false;
    for m in &moves[swap_idx + 1..] {
        if let Some(x) = m.x { cur_x = x; }
        if let Some(z) = m.z { cur_z = z; }
        if m.op_kind == "face_mill" && m.kind == "linear" && cur_z <= 2.1 && cur_x.abs() > 150.0 {
            let side = if cur_x > 0.0 { 1 } else { -1 };
            if cur_z <= 0.01 {
                if side < 0 { reached_z0_left = true; } else { reached_z0_right = true; }
            }
            if let Some(prev) = last_x_side {
                if prev != side {
                    s1b_x_flips += 1;
                }
            }
            last_x_side = Some(side);
        }
    }
    assert!(reached_z0_left && reached_z0_right, "Both Stage 1B ends must finish to Z0");
    assert_eq!(
        s1b_x_flips, 1,
        "Stage 1B rough+finish face_mill must flip Left <-> Right only ONCE (got {s1b_x_flips})"
    );
}

#[test]
fn issue53_cross_op_profile_outside_corner_peel_rough_and_finish_single_crossing() {
    let src = r#"
clearnc v1
program "Issue53_ProfileOutside_CornerPeel_CrossOp" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (650mm, 145mm, 25.5mm) }
tools {
  tool em_16 { pocket: 2, type: flat_end_mill, dia: 16mm, flutes: 4, flute_len: 32mm, reach: 40mm, shank_dia: 16mm, holder_dia: 42mm, center_cutting: true, comp_mode: wear, material: coated_carbide }
}
contour outer_profile (coords: centered) {
  rect center: (0mm, 0mm), size: (625mm, 120mm), corner_rad: 20mm
}
safety { retract_z: 100mm, clearance_z: 2.0mm, cut_direction: climb }
setup "Op 1 - Corner Peel + Rough + Finish Outer Profile" (axis: +Z) {
  workholding {
    type:            strap_clamps
    clamp_clearance: 3.0mm
    blend_overlap:   4.0mm
    stages: [
      stage(
        name: "1A",
        keep_out: [
          clamp(name: "op1_edge_a", edge: "+y", at: 300mm, width: 110mm, bite: 59mm, overhang: 80mm, z_top: 23mm, mirror: [x, y])
        ]
      ),
      stage(
        name: "1B",
        keep_out: [
          clamp(name: "op1_edge_b", edge: "+y", at: 130mm, width: 120mm, bite: 26mm, overhang: 80mm, z_top: 23mm, mirror: [x, y])
        ]
      )
    ]
  }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  defaults { coolant: flood }

  step "Rough and finish outer profile with corner peels" {
    defaults { tool: em_16, contour: outer_profile, z_top: 0mm, z_bottom: -10mm, step_down: 10mm }
    profile_outside { leave_wall: 0.25mm, step_over: 25%, speed: 1800 rpm, feed: 520 mm/min }
    profile_outside { leave_wall: 0mm, comp_mode: wear, lead_in: arc(rad: 4mm), speed: 2100 rpm, feed: 420 mm/min }
  }
}
"#;
    let res = compile_program_full(src, Some("mitsubishi_m80"), None, Some(5303), Some(false), None);
    assert!(res.ok, "Compile failed: {:#?}", res.validation.diagnostics);
    assert_eq!(res.simulation.as_ref().unwrap().collision_count, 0);
    assert!(res.gcode_verification.as_ref().is_some_and(|v| v.ok));

    let moves = &res.motion_plan.as_ref().unwrap().setups[0].moves;
    let swap_idx = moves
        .iter()
        .position(|m| m.op_kind == "clamp_swap" || m.kind == "clamp_swap")
        .expect("clamp_swap");

    // Stage 1B: corner-peels + radial roughing + finish on the same end must all complete
    // before crossing ONCE to the opposite end (1 X-side flip, not 4!).
    let mut s1b_x_flips = 0usize;
    let mut last_x_side: Option<i8> = None;
    let mut cur_x = 0.0f64;
    let mut cur_z = 100.0f64;
    for m in &moves[swap_idx + 1..] {
        if let Some(x) = m.x { cur_x = x; }
        if let Some(z) = m.z { cur_z = z; }
        if m.op_kind == "profile_outside"
            && matches!(m.kind.as_str(), "linear" | "arc_cw" | "arc_ccw")
            && cur_z < -1.0
            && cur_x.abs() > 150.0
        {
            let side = if cur_x > 0.0 { 1 } else { -1 };
            if let Some(prev) = last_x_side {
                if prev != side {
                    s1b_x_flips += 1;
                }
            }
            last_x_side = Some(side);
        }
    }
    assert_eq!(
        s1b_x_flips, 1,
        "Stage 1B corner-peel + rough + finish profile_outside must flip Left <-> Right only ONCE (got {s1b_x_flips})"
    );
}
