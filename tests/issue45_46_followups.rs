//! Regression tests for:
//! 1. Issue #45 Comment #4: Split `profile_inside` plunges in open air inside the roughed
//!    interior centerline, honors `lead_in: arc(...)`, and never overruns the preceding
//!    stage-clipped `pocket` roughing boundary.
//! 2. Issue #46 Item #3: Cross-op region-first clustering on consecutive split `profile_outside`
//!    ops (finishes rough + finish on one side completely before jumping ONCE to the opposite side).

use clearnc::compile_program_full;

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
