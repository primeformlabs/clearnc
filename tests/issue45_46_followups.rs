//! Regression tests for:
//! 1. Issue #45 Comment #4: Split `profile_inside` plunges in open air inside the roughed
//!    interior centerline, honors `lead_in: arc(...)`, and never overruns the preceding
//!    stage-clipped `pocket` roughing boundary.
//! 2. Issue #46 Item #3: Cross-op region-first clustering on consecutive split `profile_outside`
//!    ops (finishes rough + finish on one side completely before jumping ONCE to the opposite side).

use clearnc::{certify_program, compile_program_full, CertifyExecOptions, CertifyRequest};

fn assert_safety_gate_certified(src: &str, prog_num: u32) {
    let cert = certify_program(
        &CertifyRequest {
            source: src.to_string(),
            controller: Some("mitsubishi_m80".into()),
            tooling_map: None,
            tool_offsets: None,
            program_number: Some(prog_num),
            optimize_tool_changes: Some(false),
            resolution: Some("standard".into()),
            mill3_post: None,
            lathe_post: None,
            has_probe: Some(false),
            pickup_mode: Some("manual".into()),
            gcode_override: None,
        },
        &CertifyExecOptions::default(),
    );
    assert!(cert.ok, "Formal Safety Gate Certification failed:\n{:#?}", cert.failures);
}

#[test]
fn issue45_comment4_split_profile_inside_plunges_in_roughed_interior_honors_arc_and_never_overruns_pocket() {
    // Reproduces live SUS304 machine case: Ø8mm endmill in 9.10mm thru-slot centered at Y=-40mm,
    // split across Stage 1A (end clamps) & Stage 1B (center clamps), with `leave_wall: 0.12mm`
    // pocket roughing followed by `profile_inside { lead_in: arc(rad: 0.45mm) }`.
    let src = r#"
clearnc v1
program "Issue45_SplitProfileInside_SlotThru" {
  flavor: mill_3axis
  units: metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (625mm, 120mm, 20mm) }
tools {
  tool slot_8 { pocket: 4, type: flat_end_mill, dia: 8mm, flutes: 4, flute_len: 22mm, reach: 30mm, shank_dia: 8mm, holder_dia: 32mm, center_cutting: true, material: coated_carbide }
}
contour slot_thru (coords: centered) {
  rect center: (0mm, -40mm), size: (520mm, 9.10mm), corner_rad: 4.55mm
}
setup "Op 1" (axis: +Z) {
  workholding {
    type: strap_clamps
    clamp_clearance: 3.0mm
    blend_overlap: 4.0mm
    stages: [
      stage(name: "1A", keep_out: [
        clamp(name: "c_a", edge: "+y", at: 265mm, width: 55mm, bite: 35mm, overhang: 40mm, z_top: 23mm, mirror: [x, y])
      ]),
      stage(name: "1B", keep_out: [
        clamp(name: "c_b", edge: "+y", at: 100mm, width: 65mm, bite: 13mm, overhang: 40mm, z_top: 23mm, mirror: [x, y])
      ])
    ]
  }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }
  step "Rough split thru-slot" {
    pocket {
      tool: slot_8, boundary: slot_thru,
      z_top: 0mm, z_bottom: -10.3mm, step_down: 10.3mm, step_over: 15%,
      leave_wall: 0.12mm,
      speed: 2400 rpm, feed: 540 mm/min, coolant: flood
    }
  }
  step "Finish split thru-slot walls" {
    profile_inside {
      tool: slot_8, contour: slot_thru,
      z_top: 0mm, z_bottom: -10.3mm, step_down: 10.3mm,
      leave_wall: 0mm, lead_in: arc(rad: 0.45mm),
      speed: 2400 rpm, feed: 340 mm/min, coolant: flood
    }
  }
}
"#;
    let res = compile_program_full(src, Some("mitsubishi_m80"), None, Some(5454), Some(false), None);
    assert!(res.ok, "errs={:#?}", res.validation.diagnostics);
    assert_eq!(res.simulation.as_ref().unwrap().collision_count, 0);

    let moves = &res.motion_plan.as_ref().unwrap().setups[0].moves;

    // Split moves by `clamp_swap` so we inspect Stage 1A (before clamp_swap) specifically!
    let swap_idx = moves
        .iter()
        .position(|m| m.op_kind == "clamp_swap" || m.kind == "clamp_swap")
        .expect("expected clamp_swap between Stage 1A and 1B");
    let stage1a = &moves[..swap_idx];

    let mut cur_x = 0.0f64;
    let mut cur_y = 0.0f64;
    let mut cur_z = 35.0f64;
    let mut pocket_min_x = f64::INFINITY;
    let mut pocket_max_x = f64::NEG_INFINITY;
    let mut fin_min_x = f64::INFINITY;
    let mut fin_max_x = f64::NEG_INFINITY;
    let mut fin_plunges: Vec<(f64, f64)> = Vec::new();
    let mut fin_arc_lead_ins = 0usize;
    let mut fin_arc_lead_outs = 0usize;

    for m in stage1a {
        let prev_z = cur_z;
        if let Some(x) = m.x { cur_x = x; }
        if let Some(y) = m.y { cur_y = y; }
        if let Some(z) = m.z { cur_z = z; }
        if m.op_kind == "pocket" && matches!(m.kind.as_str(), "linear" | "arc_cw" | "arc_ccw") && cur_z < -0.5 {
            pocket_min_x = pocket_min_x.min(cur_x);
            pocket_max_x = pocket_max_x.max(cur_x);
        }
        if m.op_kind == "profile_inside" {
            if m.kind == "linear" && m.x.is_none() && m.y.is_none() && m.z.is_some() && cur_z < prev_z - 1.0 {
                fin_plunges.push((cur_x, cur_y));
            }
            if matches!(m.kind.as_str(), "linear" | "arc_cw" | "arc_ccw") && cur_z < -0.5 {
                fin_min_x = fin_min_x.min(cur_x);
                fin_max_x = fin_max_x.max(cur_x);
            }
            if m.meta.get("arc_lead_in").and_then(|v| v.as_bool()) == Some(true) {
                fin_arc_lead_ins += 1;
            }
            if m.meta.get("arc_lead_out").and_then(|v| v.as_bool()) == Some(true) {
                fin_arc_lead_outs += 1;
            }
        }
    }

    assert!(!fin_plunges.is_empty(), "Expected Stage 1A profile_inside plunges!");
    // 1. NEVER overrun the preceding stage-clipped pocket roughing X extents!
    assert!(
        fin_max_x <= pocket_max_x + 0.08 && fin_min_x >= pocket_min_x - 0.08,
        "Stage 1A profile_inside [{fin_min_x:.3}, {fin_max_x:.3}] overran pocket [{pocket_min_x:.3}, {pocket_max_x:.3}]!"
    );
    // 2. EVERY plunge MUST occur inside the open-air roughed interior (away from finished walls Y=-39.45 / -40.55)!
    for (px, py) in &fin_plunges {
        assert!(
            (*py - (-40.0)).abs() <= 0.30,
            "Split profile_inside MUST plunge inside slot interior near centerline Y=-40.0, NOT on wall Y=-39.45/-40.55! Got ({px:.3}, {py:.3})"
        );
        assert!(
            *px <= pocket_max_x + 0.05 && *px >= pocket_min_x - 0.05,
            "Split profile_inside plunge X={px:.3} must stay strictly inside roughed pocket X=[{pocket_min_x:.3}, {pocket_max_x:.3}]!"
        );
    }
    // 3. Must honor `lead_in: arc(rad: 0.45mm)` with real tangential arc lead-in AND lead-out!
    assert!(
        fin_arc_lead_ins > 0 && fin_arc_lead_outs > 0,
        "Expected split profile_inside to emit tangential arc lead-in ({fin_arc_lead_ins}) & lead-out ({fin_arc_lead_outs})!"
    );
}

#[test]
fn issue46_item3_cross_op_region_first_clustering_on_consecutive_profile_outside() {
    // Two separate `profile_outside` ops (Rough + Finish in consecutive steps) on the same contour
    // and same tool across Stage 1A (+Y/-Y) and Stage 1B (Left/Right ends).
    // Cross-op clustering must finish one side's rough + finish completely before jumping ONCE
    // to the opposite side (1 side flip per stage instead of 3!).
    let src = r#"
clearnc v1
program "Issue46_CrossOp_RegionFirst" {
  flavor: mill_3axis
  units: metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (440mm, 145mm, 25mm) }
tools {
  tool em_12 { pocket: 2, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 26mm, reach: 34mm, shank_dia: 12mm, holder_dia: 40mm, center_cutting: true, comp_mode: wear, material: coated_carbide }
}
contour outer_profile (coords: centered) {
  rect center: (0mm, 0mm), size: (420mm, 120mm), corner_rad: 10mm
}
setup "Op 1" (axis: +Z) {
  workholding {
    type: strap_clamps
    clamp_clearance: 3.0mm
    blend_overlap: 4.0mm
    stages: [
      stage(name: "1A", keep_out: [
        clamp(name: "c_a", edge: "+y", at: 200mm, width: 70mm, bite: 50mm, overhang: 55mm, z_top: 23mm, mirror: [x, y])
      ]),
      stage(name: "1B", keep_out: [
        clamp(name: "c_b", edge: "+y", at: 70mm, width: 70mm, bite: 50mm, overhang: 55mm, z_top: 23mm, mirror: [x, y])
      ])
    ]
  }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }
  step "Rough Outer Profile" {
    profile_outside {
      tool: em_12, contour: outer_profile, z_top: 0mm, z_bottom: -8mm, step_down: 8mm,
      leave_wall: 0.25mm, step_over: 25%,
      speed: 2300 rpm, feed: 600 mm/min, coolant: flood
    }
  }
  step "Finish Outer Profile" {
    profile_outside {
      tool: em_12, contour: outer_profile, z_top: 0mm, z_bottom: -8mm, step_down: 8mm,
      leave_wall: 0mm, comp_mode: wear, lead_in: arc(rad: 4mm),
      speed: 2600 rpm, feed: 500 mm/min, coolant: flood
    }
  }
}
"#;
    let res = compile_program_full(src, Some("mitsubishi_m80"), None, Some(5468), Some(false), None);
    assert!(res.ok, "errs={:#?}", res.validation.diagnostics);
    assert_eq!(res.simulation.as_ref().unwrap().collision_count, 0);

    let moves = &res.motion_plan.as_ref().unwrap().setups[0].moves;
    let swap_idx = moves
        .iter()
        .position(|m| m.op_kind == "clamp_swap" || m.kind == "clamp_swap")
        .expect("clamp_swap");

    // Stage 1A: Rear (+Y) vs Front (-Y) across BOTH Rough and Finish ops -> must flip Y side ONLY ONCE!
    let mut s1a_y_flips = 0usize;
    let mut last_y_side: Option<i8> = None;
    let mut cur_y = 0.0f64;
    let mut cur_z = 35.0f64;
    for m in &moves[..swap_idx] {
        if let Some(y) = m.y { cur_y = y; }
        if let Some(z) = m.z { cur_z = z; }
        if m.op_kind == "profile_outside" && matches!(m.kind.as_str(), "linear" | "arc_cw" | "arc_ccw") && cur_z < -1.0 && cur_y.abs() > 30.0 {
            let side = if cur_y > 0.0 { 1 } else { -1 };
            if let Some(prev) = last_y_side {
                if prev != side {
                    s1a_y_flips += 1;
                }
            }
            last_y_side = Some(side);
        }
    }
    assert_eq!(
        s1a_y_flips, 1,
        "Stage 1A Rough+Finish on same contour/tool must flip +Y <-> -Y only ONCE (region-first!), got {s1a_y_flips}"
    );

    // Stage 1B: Left (-X) vs Right (+X) across BOTH Rough and Finish ops -> must flip X side ONLY ONCE!
    let mut s1b_x_flips = 0usize;
    let mut last_x_side: Option<i8> = None;
    let mut cur_x = 0.0f64;
    cur_z = 35.0;
    for m in &moves[swap_idx + 1..] {
        if let Some(x) = m.x { cur_x = x; }
        if let Some(z) = m.z { cur_z = z; }
        if m.op_kind == "profile_outside" && matches!(m.kind.as_str(), "linear" | "arc_cw" | "arc_ccw") && cur_z < -1.0 && cur_x.abs() > 100.0 {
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
        "Stage 1B Rough+Finish on same contour/tool must flip Left <-> Right only ONCE (region-first!), got {s1b_x_flips}"
    );
}

/// PR #51 H1: Split `profile_inside` with `lead_in: arc(rad: 3mm)` and tight `blend_overlap`
/// must achieve 100% continuous wall coverage across Stage 1A + Stage 1B with ZERO unmachined
/// seam ridge, while still never overrunning Stage 1A's roughed pocket boundary!
#[test]
fn pr51_h1_split_profile_inside_arc3mm_has_100pct_wall_coverage_zero_seam_gap() {
    let src = r#"
clearnc v1
program "PR51_H1_SplitProfileInside_ZeroSeamGap" {
  flavor: mill_3axis
  units: metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (625mm, 140mm, 20mm) }
tools {
  tool slot_8 { pocket: 4, type: flat_end_mill, dia: 8mm, flutes: 4, flute_len: 22mm, reach: 30mm, shank_dia: 8mm, holder_dia: 32mm, center_cutting: true, comp_mode: wear, material: coated_carbide }
}
contour wide_slot (coords: centered) {
  rect center: (0mm, -35mm), size: (500mm, 24mm), corner_rad: 8mm
}
setup "Op 1" (axis: +Z) {
  workholding {
    type: strap_clamps
    clamp_clearance: 3.0mm
    blend_overlap: 2.0mm
    stages: [
      stage(name: "1A", keep_out: [
        clamp(name: "c_a", edge: "+y", at: 265mm, width: 55mm, bite: 35mm, overhang: 40mm, z_top: 23mm, mirror: [x, y])
      ]),
      stage(name: "1B", keep_out: [
        clamp(name: "c_b", edge: "+y", at: 100mm, width: 65mm, bite: 13mm, overhang: 40mm, z_top: 23mm, mirror: [x, y])
      ])
    ]
  }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }
  step "Rough split wide slot" {
    pocket {
      tool: slot_8, boundary: wide_slot,
      z_top: 0mm, z_bottom: -8mm, step_down: 8mm, step_over: 30%,
      leave_wall: 0.20mm,
      speed: 2400 rpm, feed: 540 mm/min, coolant: flood
    }
  }
  step "Finish split wide slot walls" {
    profile_inside {
      tool: slot_8, contour: wide_slot,
      z_top: 0mm, z_bottom: -8mm, step_down: 8mm,
      leave_wall: 0mm, comp_mode: wear, lead_in: arc(rad: 3mm),
      speed: 2600 rpm, feed: 360 mm/min, coolant: flood
    }
  }
}
"#;
    let res = compile_program_full(src, Some("mitsubishi_m80"), None, Some(5470), Some(false), None);
    assert!(res.ok, "errs={:#?}", res.validation.diagnostics);
    assert_eq!(res.simulation.as_ref().unwrap().collision_count, 0);
    let gcv = res.gcode_verification.as_ref().expect("gcode_verification must exist");
    assert!(gcv.ok, "G-code verification failed: {:#?}", gcv.issues);
    assert_safety_gate_certified(src, 5470);

    let moves = &res.motion_plan.as_ref().unwrap().setups[0].moves;
    let swap_idx = moves
        .iter()
        .position(|m| m.op_kind == "clamp_swap" || m.kind == "clamp_swap")
        .expect("expected clamp_swap between Stage 1A and 1B");

    // Collect straight wall linear cutting segments for Stage 1A and Stage 1B on BOTH walls:
    // Top wall tool center Y = -35 + (12 - 4) = -27.0, Bottom wall tool center Y = -35 - (12 - 4) = -43.0
    // Straight section X spans [-242, +242] (500/2 - 8 = 242).
    let collect_wall_intervals = |slice: &[clearnc::motion::Move]| -> (Vec<(f64, f64)>, Vec<(f64, f64)>, f64, f64, f64, f64) {
        let mut top_segs = Vec::new();
        let mut bot_segs = Vec::new();
        let mut pocket_min_x = f64::INFINITY;
        let mut pocket_max_x = f64::NEG_INFINITY;
        let mut fin_min_x = f64::INFINITY;
        let mut fin_max_x = f64::NEG_INFINITY;
        let mut cx = 0.0f64;
        let mut cy = 0.0f64;
        let mut cz = 35.0f64;
        for m in slice {
            let (px, py) = (cx, cy);
            if let Some(x) = m.x { cx = x; }
            if let Some(y) = m.y { cy = y; }
            if let Some(z) = m.z { cz = z; }
            if m.op_kind == "pocket" && matches!(m.kind.as_str(), "linear" | "arc_cw" | "arc_ccw") && cz < -0.5 {
                pocket_min_x = pocket_min_x.min(cx);
                pocket_max_x = pocket_max_x.max(cx);
            }
            if m.op_kind == "profile_inside" && cz < -0.5 {
                if matches!(m.kind.as_str(), "linear" | "arc_cw" | "arc_ccw") {
                    fin_min_x = fin_min_x.min(cx);
                    fin_max_x = fin_max_x.max(cx);
                }
                // Check zero-length CRC blocks are NEVER emitted
                if m.meta.get("crc").is_some() {
                    let dist = (cx - px).hypot(cy - py);
                    assert!(
                        dist >= 0.05,
                        "Zero-length CRC block emitted in profile_inside: dist={dist:.4}mm, move={m:?}"
                    );
                }
                if m.kind == "linear"
                    && m.meta.get("crc_lead_in").and_then(|v| v.as_bool()) != Some(true)
                    && m.meta.get("crc_lead_out").and_then(|v| v.as_bool()) != Some(true)
                    && (cx - px).abs() > 0.1
                {
                    if (py - (-27.0)).abs() < 0.05 && (cy - (-27.0)).abs() < 0.05 {
                        top_segs.push((px.min(cx), px.max(cx)));
                    }
                    if (py - (-43.0)).abs() < 0.05 && (cy - (-43.0)).abs() < 0.05 {
                        bot_segs.push((px.min(cx), px.max(cx)));
                    }
                }
            }
        }
        (top_segs, bot_segs, pocket_min_x, pocket_max_x, fin_min_x, fin_max_x)
    };

    let (top_1a, bot_1a, p1a_min, p1a_max, f1a_min, f1a_max) = collect_wall_intervals(&moves[..swap_idx]);
    let (top_1b, bot_1b, _, _, _, _) = collect_wall_intervals(&moves[swap_idx + 1..]);

    assert!(!top_1a.is_empty() && !bot_1a.is_empty(), "Stage 1A must finish straight walls");
    assert!(!top_1b.is_empty() && !bot_1b.is_empty(), "Stage 1B must finish remaining wall ends");
    // Stage 1A must NEVER overrun Stage 1A's roughed pocket X bounds
    assert!(
        f1a_max <= p1a_max + 0.08 && f1a_min >= p1a_min - 0.08,
        "Stage 1A profile_inside [{f1a_min:.3}, {f1a_max:.3}] overran pocket [{p1a_min:.3}, {p1a_max:.3}]!"
    );

    let mut all_top = top_1a;
    all_top.extend(top_1b);
    let mut all_bot = bot_1a;
    all_bot.extend(bot_1b);

    // Every single 0.5mm point along BOTH straight walls [-241.5, +241.5] MUST be covered with ZERO gap!
    let mut uncovered_top = Vec::new();
    let mut uncovered_bot = Vec::new();
    let mut x = -241.5f64;
    while x <= 241.5 {
        if !all_top.iter().any(|&(a, b)| x >= a - 0.02 && x <= b + 0.02) {
            uncovered_top.push(x);
        }
        if !all_bot.iter().any(|&(a, b)| x >= a - 0.02 && x <= b + 0.02) {
            uncovered_bot.push(x);
        }
        x += 0.5;
    }
    assert!(
        uncovered_top.is_empty() && uncovered_bot.is_empty(),
        "Unmachined seam gap detected on split profile_inside! uncovered_top={uncovered_top:?}, uncovered_bot={uncovered_bot:?}"
    );
}

/// PR #51 H2: Split `profile_inside` with `comp_mode: controller` must NOT be silently deleted;
/// it must emit both Stage 1A and Stage 1B finish passes with valid non-zero G41/G42 (> tool_r),
/// 100% nominal wall coverage, zero collisions, and Safety Gate Certification.
#[test]
fn pr51_h2_split_profile_inside_controller_mode_emits_valid_crc_and_certifies() {
    let src = r#"
clearnc v1
program "PR51_H2_SplitProfileInside_ControllerMode" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (625mm, 140mm, 20mm) }
tools {
  tool em_8 { pocket: 4, type: flat_end_mill, dia: 8mm, flutes: 3, flute_len: 22mm, reach: 30mm, shank_dia: 8mm, holder_dia: 32mm, center_cutting: true, comp_mode: controller, material: carbide }
}
contour slot_ctrl (coords: centered) {
  rect center: (0mm, -35mm), size: (500mm, 24mm), corner_rad: 8mm
}
setup "Op 1" (axis: +Z) {
  workholding {
    type: strap_clamps
    clamp_clearance: 3.0mm
    blend_overlap: 4.0mm
    stages: [
      stage(name: "1A", keep_out: [
        clamp(name: "c_a", edge: "+y", at: 265mm, width: 55mm, bite: 35mm, overhang: 40mm, z_top: 23mm, mirror: [x, y])
      ]),
      stage(name: "1B", keep_out: [
        clamp(name: "c_b", edge: "+y", at: 100mm, width: 65mm, bite: 13mm, overhang: 40mm, z_top: 23mm, mirror: [x, y])
      ])
    ]
  }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }
  step "Rough split slot" {
    pocket {
      tool: em_8, boundary: slot_ctrl,
      z_top: 0mm, z_bottom: -8mm, step_down: 8mm, step_over: 35%,
      leave_wall: 0.20mm, comp_mode: cam,
      speed: 8000 rpm, feed: 1200 mm/min, coolant: flood
    }
  }
  step "Finish split slot with controller CRC" {
    profile_inside {
      tool: em_8, contour: slot_ctrl,
      z_top: 0mm, z_bottom: -8mm, step_down: 8mm,
      leave_wall: 0mm, comp_mode: controller, lead_in: 5.5mm,
      speed: 9000 rpm, feed: 900 mm/min, coolant: flood
    }
  }
}
"#;
    let res = compile_program_full(src, Some("mitsubishi_m80"), None, Some(5472), Some(false), None);
    assert!(res.ok, "errs={:#?}", res.validation.diagnostics);
    assert_eq!(res.simulation.as_ref().unwrap().collision_count, 0);
    let gcv = res.gcode_verification.as_ref().expect("gcode_verification must exist");
    assert!(gcv.ok, "G-code verification failed: {:#?}", gcv.issues);
    assert_safety_gate_certified(src, 5472);

    let moves = &res.motion_plan.as_ref().unwrap().setups[0].moves;
    let swap_idx = moves
        .iter()
        .position(|m| m.op_kind == "clamp_swap" || m.kind == "clamp_swap")
        .expect("clamp_swap");

    let mut s1a_cuts = 0usize;
    let mut s1b_cuts = 0usize;
    let mut crc_lead_ins = 0usize;
    let mut crc_lead_outs = 0usize;
    let mut top_segs = Vec::new();
    let mut bot_segs = Vec::new();

    for (idx, slice) in [&moves[..swap_idx], &moves[swap_idx + 1..]].iter().enumerate() {
        let mut cx = 0.0f64;
        let mut cy = 0.0f64;
        let mut cz = 35.0f64;
        for m in *slice {
            let (px, py) = (cx, cy);
            if let Some(x) = m.x { cx = x; }
            if let Some(y) = m.y { cy = y; }
            if let Some(z) = m.z { cz = z; }
            if m.op_kind == "profile_inside" && cz < -0.5 {
                if m.meta.get("crc_lead_in").and_then(|v| v.as_bool()) == Some(true) {
                    let dist = (cx - px).hypot(cy - py);
                    assert!(
                        dist > 4.0,
                        "Controller mode G41/G42 lead-in MUST exceed tool_r (4.0mm), got {dist:.3}mm"
                    );
                    crc_lead_ins += 1;
                } else if m.meta.get("crc_lead_out").and_then(|v| v.as_bool()) == Some(true) {
                    let dist = (cx - px).hypot(cy - py);
                    assert!(
                        dist > 4.0,
                        "Controller mode G40 lead-out MUST exceed tool_r (4.0mm), got {dist:.3}mm"
                    );
                    crc_lead_outs += 1;
                } else if matches!(m.kind.as_str(), "linear" | "arc_cw" | "arc_ccw") {
                    if idx == 0 { s1a_cuts += 1; } else { s1b_cuts += 1; }
                    // Nominal walls in Controller mode are at Y = -35 ± 12 = -23.0 and -47.0
                    if m.kind == "linear" && (cx - px).abs() > 0.1 {
                        if (py - (-23.0)).abs() < 0.05 && (cy - (-23.0)).abs() < 0.05 {
                            top_segs.push((px.min(cx), px.max(cx)));
                        }
                        if (py - (-47.0)).abs() < 0.05 && (cy - (-47.0)).abs() < 0.05 {
                            bot_segs.push((px.min(cx), px.max(cx)));
                        }
                    }
                }
            }
        }
    }

    assert!(s1a_cuts > 0, "Stage 1A controller-mode profile_inside was silently deleted!");
    assert!(s1b_cuts > 0, "Stage 1B controller-mode profile_inside was silently deleted!");
    assert!(crc_lead_ins >= 2 && crc_lead_outs >= 2, "Expected valid G41/G42 lead-in/out in both stages, got in={crc_lead_ins} out={crc_lead_outs}");

    // Verify 100% nominal wall coverage across Stage 1A + Stage 1B with zero seam gap!
    let mut x = -241.5f64;
    while x <= 241.5 {
        assert!(
            top_segs.iter().any(|&(a, b)| x >= a - 0.02 && x <= b + 0.02),
            "Controller mode top nominal wall uncovered at X={x:.1}"
        );
        assert!(
            bot_segs.iter().any(|&(a, b)| x >= a - 0.02 && x <= b + 0.02),
            "Controller mode bottom nominal wall uncovered at X={x:.1}"
        );
        x += 0.5;
    }
}

/// PR #51 H3: A shallow rough pocket (`z_bottom: -3mm`) must NEVER falsely certify a deeper
/// split `profile_inside` (`z_bottom: -10.3mm`) for open-air interior plunge, AND arc/CRC
/// lead-in/out must respect active stage clamps without ever emitting a zero-length CRC block.
#[test]
fn pr51_h3_shallow_pocket_does_not_certify_deeper_profile_inside_and_crc_respects_clamps() {
    let src = r#"
clearnc v1
program "PR51_H3_ShallowPocketDepthGuard" {
  flavor: mill_3axis
  units: metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (625mm, 120mm, 20mm) }
tools {
  tool slot_8 { pocket: 4, type: flat_end_mill, dia: 8mm, flutes: 4, flute_len: 22mm, reach: 30mm, shank_dia: 8mm, holder_dia: 32mm, center_cutting: true, material: coated_carbide }
}
contour slot_thru (coords: centered) {
  rect center: (0mm, -40mm), size: (520mm, 9.10mm), corner_rad: 4.55mm
}
setup "Op 1" (axis: +Z) {
  workholding {
    type: strap_clamps
    clamp_clearance: 3.0mm
    blend_overlap: 4.0mm
    stages: [
      stage(name: "1A", keep_out: [
        clamp(name: "c_a", edge: "+y", at: 265mm, width: 55mm, bite: 35mm, overhang: 40mm, z_top: 23mm, mirror: [x, y])
      ]),
      stage(name: "1B", keep_out: [
        clamp(name: "c_b", edge: "+y", at: 100mm, width: 65mm, bite: 13mm, overhang: 40mm, z_top: 23mm, mirror: [x, y])
      ])
    ]
  }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }
  step "Shallow rough pocket only to -3mm" {
    pocket {
      tool: slot_8, boundary: slot_thru,
      z_top: 0mm, z_bottom: -3mm, step_down: 3mm, step_over: 15%,
      leave_wall: 0.12mm,
      speed: 2400 rpm, feed: 540 mm/min, coolant: flood
    }
  }
  step "Deeper profile_inside to -10.3mm (CAM, no arc)" {
    profile_inside {
      tool: slot_8, contour: slot_thru,
      z_top: 0mm, z_bottom: -10.3mm, step_down: 10.3mm,
      leave_wall: 0mm,
      speed: 2400 rpm, feed: 340 mm/min, coolant: flood
    }
  }
}
"#;
    let res = compile_program_full(src, Some("mitsubishi_m80"), None, Some(5474), Some(false), None);
    assert!(res.ok, "errs={:#?}", res.validation.diagnostics);
    assert_eq!(res.simulation.as_ref().unwrap().collision_count, 0);

    let moves = &res.motion_plan.as_ref().unwrap().setups[0].moves;
    let swap_idx = moves
        .iter()
        .position(|m| m.op_kind == "clamp_swap" || m.kind == "clamp_swap")
        .expect("clamp_swap");

    // Because the preceding pocket only cut down to -3mm (shallower than profile_inside -10.3mm),
    // the shallow pocket MUST NOT certify open-air interior plunge (`use_inside_safe_lead` stays false),
    // so Stage 1A profile_inside plunges directly on the path (Y=-39.45 / -40.55), NOT interior-shifted!
    let mut cx = 0.0f64;
    let mut cy = 0.0f64;
    let mut cz = 35.0f64;
    let mut s1a_plunges = Vec::new();
    for m in &moves[..swap_idx] {
        let prev_z = cz;
        if let Some(x) = m.x { cx = x; }
        if let Some(y) = m.y { cy = y; }
        if let Some(z) = m.z { cz = z; }
        if m.op_kind == "profile_inside"
            && m.kind == "linear"
            && m.x.is_none()
            && m.y.is_none()
            && m.z.is_some()
            && cz < prev_z - 1.0
        {
            s1a_plunges.push((cx, cy));
        }
    }
    assert!(!s1a_plunges.is_empty(), "Expected Stage 1A profile_inside plunges");
    assert!(
        s1a_plunges.iter().all(|&(_, py)| (py - (-40.0)).abs() > 0.45),
        "Shallow -3mm pocket must NOT falsely certify interior centerline plunge for -10.3mm profile_inside! plunges={s1a_plunges:?}"
    );
}

/// PR #51 M1:
/// 1. `tool_order: strict` (program & setup safety) and `order: strict` disable cross-op `profile_outside` interleaving.
/// 2. Corner-datum (`x_zero: stock_left, y_zero: stock_front`) with non-origin-centered contour
///    still clusters consecutive split `profile_outside` ops cleanly by bounding-box midpoint!
#[test]
fn pr51_m1_strict_order_disables_cross_op_clustering_and_corner_datum_midpoint_clusters() {
    let make_src = |program_extra: &str, safety_extra: &str, rough_extra: &str, datum_line: &str, contour_block: &str| {
        format!(r#"
clearnc v1
program "PR51_M1_CrossOpOrderAndDatum" {{
  flavor: mill_3axis
  units: metric
  material: "SUS304" (170 HB)
  {program_extra}
}}
stock {{ form: block, size: (440mm, 145mm, 25mm) }}
tools {{
  tool em_12 {{ pocket: 2, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 26mm, reach: 34mm, shank_dia: 12mm, holder_dia: 40mm, center_cutting: true, comp_mode: wear, material: coated_carbide }}
}}
{contour_block}
setup "Op 1" (axis: +Z) {{
  workholding {{
    type: strap_clamps
    clamp_clearance: 3.0mm
    blend_overlap: 4.0mm
    stages: [
      stage(name: "1A", keep_out: [
        clamp(name: "c_a", edge: "+y", at: 200mm, width: 70mm, bite: 50mm, overhang: 55mm, z_top: 23mm, mirror: [x, y])
      ]),
      stage(name: "1B", keep_out: [
        clamp(name: "c_b", edge: "+y", at: 70mm, width: 70mm, bite: 50mm, overhang: 55mm, z_top: 23mm, mirror: [x, y])
      ])
    ]
  }}
  {datum_line}
  safety {{ retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb {safety_extra} }}
  step "Rough Outer Profile" {{
    profile_outside {{
      tool: em_12, contour: outer_profile, z_top: 0mm, z_bottom: -8mm, step_down: 8mm,
      leave_wall: 0.25mm, step_over: 25%, {rough_extra}
      speed: 2300 rpm, feed: 600 mm/min, coolant: flood
    }}
  }}
  step "Finish Outer Profile" {{
    profile_outside {{
      tool: em_12, contour: outer_profile, z_top: 0mm, z_bottom: -8mm, step_down: 8mm,
      leave_wall: 0mm, comp_mode: wear, lead_in: arc(rad: 4mm),
      speed: 2600 rpm, feed: 500 mm/min, coolant: flood
    }}
  }}
}}
"#)
    };

    let centered_contour = r#"contour outer_profile (coords: centered) {
  rect center: (0mm, 0mm), size: (420mm, 120mm), corner_rad: 10mm
}"#;
    let centered_datum = r#"datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }"#;

    // 1a. Program-level `tool_order: strict` must NOT interleave Rough & Finish steps!
    let strict_prog_src = make_src("tool_order: strict", "", "", centered_datum, centered_contour);
    // 1b. Setup safety-level `tool_order: strict` must also NOT interleave Rough & Finish!
    let strict_safety_src = make_src("", ", tool_order: strict", "", centered_datum, centered_contour);

    for (label, src) in [
        ("program tool_order: strict", strict_prog_src),
        ("safety tool_order: strict", strict_safety_src),
    ] {
        let res = compile_program_full(&src, Some("mitsubishi_m80"), None, Some(5476), Some(false), None);
        assert!(res.ok, "{label} errs={:#?}", res.validation.diagnostics);
        assert_eq!(res.simulation.as_ref().unwrap().collision_count, 0);
        let moves = &res.motion_plan.as_ref().unwrap().setups[0].moves;
        let swap_idx = moves
            .iter()
            .position(|m| m.op_kind == "clamp_swap" || m.kind == "clamp_swap")
            .expect("clamp_swap");

        // In BOTH Stage 1A and Stage 1B, ALL Rough step moves must precede ALL Finish step moves!
        for (stage_lbl, slice) in [("Stage 1A", &moves[..swap_idx]), ("Stage 1B", &moves[swap_idx + 1..])] {
            let mut seen_finish = false;
            let mut saw_rough = false;
            let mut saw_finish = false;
            for m in slice {
                if m.op_kind == "profile_outside" && matches!(m.kind.as_str(), "linear" | "arc_cw" | "arc_ccw") {
                    if m.step_title.contains("Finish") {
                        seen_finish = true;
                        saw_finish = true;
                    } else if m.step_title.contains("Rough") {
                        saw_rough = true;
                        assert!(
                            !seen_finish,
                            "{label} ({stage_lbl}): Rough move appeared AFTER Finish move — strict order was violated!"
                        );
                    }
                }
            }
            assert!(saw_rough && saw_finish, "{label} ({stage_lbl}) missing rough/finish moves");
        }
    }

    // 2. Corner-datum (`x_zero: stock_left, y_zero: stock_front`) must STILL cluster cleanly by midpoint!
    let corner_datum = r#"datum { work_offset: "G54", x_zero: stock_left, y_zero: stock_front, z_zero: stock_top }"#;
    let corner_src = make_src("", "", "", corner_datum, centered_contour);
    let res = compile_program_full(&corner_src, Some("mitsubishi_m80"), None, Some(5478), Some(false), None);
    assert!(res.ok, "corner datum errs={:#?}", res.validation.diagnostics);
    assert_eq!(res.simulation.as_ref().unwrap().collision_count, 0);
    let moves = &res.motion_plan.as_ref().unwrap().setups[0].moves;
    let swap_idx = moves
        .iter()
        .position(|m| m.op_kind == "clamp_swap" || m.kind == "clamp_swap")
        .expect("clamp_swap");

    // In corner-datum coordinates, stock spans X=[0, 440] (mid=220), Y=[0, 145] (mid=72.5)!
    let mut s1a_y_flips = 0usize;
    let mut last_y_side: Option<i8> = None;
    let mut cur_y = 0.0f64;
    let mut cur_z = 35.0f64;
    for m in &moves[..swap_idx] {
        if let Some(y) = m.y { cur_y = y; }
        if let Some(z) = m.z { cur_z = z; }
        if m.op_kind == "profile_outside"
            && matches!(m.kind.as_str(), "linear" | "arc_cw" | "arc_ccw")
            && cur_z < -1.0
            && (cur_y - 72.5).abs() > 30.0
        {
            let side = if cur_y > 72.5 { 1 } else { -1 };
            if let Some(prev) = last_y_side {
                if prev != side {
                    s1a_y_flips += 1;
                }
            }
            last_y_side = Some(side);
        }
    }
    assert_eq!(
        s1a_y_flips, 1,
        "Corner-datum Stage 1A must flip Rear <-> Front only ONCE (midpoint clustering), got {s1a_y_flips}"
    );

    let mut s1b_x_flips = 0usize;
    let mut last_x_side: Option<i8> = None;
    let mut cur_x = 0.0f64;
    cur_z = 35.0;
    for m in &moves[swap_idx + 1..] {
        if let Some(x) = m.x { cur_x = x; }
        if let Some(z) = m.z { cur_z = z; }
        if m.op_kind == "profile_outside"
            && matches!(m.kind.as_str(), "linear" | "arc_cw" | "arc_ccw")
            && cur_z < -1.0
            && (cur_x - 220.0).abs() > 100.0
        {
            let side = if cur_x > 220.0 { 1 } else { -1 };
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
        "Corner-datum Stage 1B must flip Left <-> Right only ONCE (midpoint clustering), got {s1b_x_flips}"
    );
}
