//! Regression tests for GitHub Issue #41:
//! Profile-aware `face_mill` optimization (trim unused width & length scrap margins
//! with safe open-air entry, Pass 1 slot-feed derating, net cycle-time gate,
//! heavy-ap work-hardening guardrail, and uncut outer rim protection for `profile_outside`).

use clearnc::{compile_program_full, CompileResult};

struct FaceMillMetrics {
    cut_ys: Vec<f64>,
    min_cut_x: f64,
    max_cut_x: f64,
    plunge_xys: Vec<(f64, f64)>,
    min_cut_feed: f64,
}

fn inspect_face_mill_moves(res: &CompileResult) -> FaceMillMetrics {
    let plan = res.motion_plan.as_ref().expect("motion_plan");
    let mut cur_x = 0.0f64;
    let mut cur_y = 0.0f64;
    let mut cur_z = 50.0f64;
    let mut cut_ys: Vec<f64> = Vec::new();
    let mut min_cut_x = f64::INFINITY;
    let mut max_cut_x = f64::NEG_INFINITY;
    let mut plunge_xys: Vec<(f64, f64)> = Vec::new();
    let mut min_cut_feed = f64::INFINITY;

    for m in &plan.setups[0].moves {
        let prev_x = cur_x;
        let prev_y = cur_y;
        let prev_z = cur_z;
        if let Some(x) = m.x {
            cur_x = x;
        }
        if let Some(y) = m.y {
            cur_y = y;
        }
        if let Some(z) = m.z {
            cur_z = z;
        }
        if m.op_kind != "face_mill" {
            continue;
        }
        if m.kind == "linear"
            && m.x.is_none()
            && m.y.is_none()
            && m.z.is_some()
            && cur_z < prev_z - 1e-3
        {
            plunge_xys.push((cur_x, cur_y));
        }
        if m.kind == "linear" && (cur_x - prev_x).abs() > 20.0 && (cur_y - prev_y).abs() < 1e-2 {
            if !cut_ys.iter().any(|y| (*y - cur_y).abs() < 0.25) {
                cut_ys.push(cur_y);
            }
            min_cut_x = min_cut_x.min(prev_x.min(cur_x));
            max_cut_x = max_cut_x.max(prev_x.max(cur_x));
            if let Some(f) = m.feed {
                min_cut_feed = min_cut_feed.min(f);
            }
        }
    }
    FaceMillMetrics {
        cut_ys,
        min_cut_x,
        max_cut_x,
        plunge_xys,
        min_cut_feed,
    }
}

#[test]
fn issue41_width_scrap_trims_face_passes_derates_pass1_and_protects_profile_outside() {
    let make_src = |trim_setting: &str| {
        format!(
            r#"
clearnc v1
program "Issue41_WidthTrim" {{
  flavor: mill_3axis
  units: metric
  material: "SUS304" (170 HB)
}}
stock {{ form: block, size: (440mm, 140mm, 28mm) }}
tools {{
  tool fm_50 {{ pocket: 1, type: face_mill, dia: 50mm, flutes: 4, reach: 40mm, max_step_over: 70%, material: indexable_carbide }}
  tool em_12 {{ pocket: 2, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 28mm, reach: 36mm, center_cutting: true, material: coated_carbide }}
}}
contour part_outer (coords: centered) {{
  rect center: (0mm, 0mm), size: (424mm, 100mm), corner_rad: 8mm
}}
setup "Op 1" (axis: +Z) {{
  workholding {{ type: vise, grip_z: 8mm, jaw_top_z: -28mm }}
  datum {{ work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }}
  safety {{ retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }}
  step "Face Top 2.5mm" {{
    face_mill {{
      tool: fm_50, from_z: 2.5mm, to_z: 0mm, step_down: 0.5mm, step_over: 65%,
      trim_to_profile: {trim_setting},
      speed: 600 rpm, feed: 500 mm/min, coolant: flood
    }}
  }}
  step "Rough Outer Profile" {{
    profile_outside {{
      tool: em_12, contour: part_outer, z_top: 0mm, z_bottom: -18mm, step_down: 7mm,
      leave_wall: 0.25mm, step_over: 25%,
      speed: 2300 rpm, feed: 600 mm/min, coolant: flood
    }}
  }}
}}
"#
        )
    };

    let full_res = compile_program_full(&make_src("false"), Some("mitsubishi_m80"), None, Some(5411), Some(false), None);
    assert!(full_res.ok, "full errs={:#?}", full_res.validation.diagnostics);
    let auto_res = compile_program_full(&make_src("auto"), Some("mitsubishi_m80"), None, Some(5411), Some(false), None);
    assert!(auto_res.ok, "auto errs={:#?}", auto_res.validation.diagnostics);

    let full_m = inspect_face_mill_moves(&full_res);
    let auto_m = inspect_face_mill_moves(&auto_res);
    assert!(
        auto_m.cut_ys.len() < full_m.cut_ys.len(),
        "Expected auto width trim to reduce Y passes ({} -> {}), auto_ys={:?}, full_ys={:?}",
        full_m.cut_ys.len(),
        auto_m.cut_ys.len(),
        auto_m.cut_ys,
        full_m.cut_ys
    );
    // Pass 1 in SUS304 (100% ae slot inside uncut outer rim) must derate feed from 500 to 350 mm/min (70%).
    assert!(
        (auto_m.min_cut_feed - 350.0).abs() < 1.0,
        "Expected Pass 1 slot-entry feed derating (350 mm/min) in SUS304, got min_cut_feed={}",
        auto_m.min_cut_feed
    );
    // Every face_mill plunge must stay in 100% open air outside raw stock (|X| >= 220 + 25 + 2.5 = 247.5).
    assert!(!auto_m.plunge_xys.is_empty());
    for (px, py) in &auto_m.plunge_xys {
        assert!(
            px.abs() >= 245.0 || py.abs() >= 95.0,
            "Face mill must NEVER vertical-plunge inside raw stock! Got plunge at ({px}, {py})"
        );
    }
    // Overall cycle time must improve with ZERO collisions!
    assert_eq!(auto_res.simulation.as_ref().unwrap().collision_count, 0);
    let full_t = full_res.estimated_cycle_seconds.unwrap();
    let auto_t = auto_res.estimated_cycle_seconds.unwrap();
    assert!(
        auto_t < full_t,
        "Expected profile-aware face_mill to reduce total cycle time: auto={auto_t:.1}s vs full={full_t:.1}s"
    );
}

#[test]
fn issue41_both_width_and_length_scrap_uses_nearest_open_air_entry_never_plunges_in_stock() {
    let make_src = |trim_setting: &str| {
        format!(
            r#"
clearnc v1
program "Issue41_WidthAndLengthTrim" {{
  flavor: mill_3axis
  units: metric
  material: "Aluminum 6061-T6"
}}
stock {{ form: block, size: (440mm, 140mm, 25mm) }}
tools {{
  tool fm_50 {{ pocket: 1, type: face_mill, dia: 50mm, flutes: 4, reach: 40mm, max_step_over: 70%, material: indexable_carbide }}
  tool em_16 {{ pocket: 2, type: flat_end_mill, dia: 16mm, flutes: 3, flute_len: 30mm, reach: 38mm, center_cutting: true, material: coated_carbide }}
}}
contour part_outer (coords: centered) {{
  rect center: (0mm, 0mm), size: (300mm, 100mm), corner_rad: 8mm
}}
setup "Op 1" (axis: +Z) {{
  workholding {{ type: vise, grip_z: 8mm, jaw_top_z: -25mm }}
  datum {{ work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }}
  safety {{ retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }}
  step "Face Top 3mm" {{
    face_mill {{
      tool: fm_50, from_z: 3.0mm, to_z: 0mm, step_down: 0.5mm, step_over: 65%,
      trim_to_profile: {trim_setting}, trim_margin: 2mm,
      speed: 3200 rpm, feed: 1500 mm/min, coolant: flood
    }}
  }}
  step "Rough Outer Profile" {{
    profile_outside {{
      tool: em_16, contour: part_outer, z_top: 0mm, z_bottom: -15mm, step_down: 10mm,
      leave_wall: 0.2mm, step_over: 40%,
      speed: 6000 rpm, feed: 1800 mm/min, coolant: flood
    }}
  }}
}}
"#
        )
    };

    let full_res = compile_program_full(&make_src("false"), Some("mitsubishi_m80"), None, Some(5412), Some(false), None);
    assert!(full_res.ok, "full errs={:#?}", full_res.validation.diagnostics);
    let auto_res = compile_program_full(&make_src("auto"), Some("mitsubishi_m80"), None, Some(5412), Some(false), None);
    assert!(auto_res.ok, "auto errs={:#?}", auto_res.validation.diagnostics);

    let full_m = inspect_face_mill_moves(&full_res);
    let auto_m = inspect_face_mill_moves(&auto_res);
    // Both width (Y pass count) AND length (X stroke) must shrink substantially!
    assert!(
        auto_m.cut_ys.len() < full_m.cut_ys.len(),
        "Expected fewer Y passes: {} vs {}",
        auto_m.cut_ys.len(),
        full_m.cut_ys.len()
    );
    assert!(
        (auto_m.max_cut_x - auto_m.min_cut_x) < (full_m.max_cut_x - full_m.min_cut_x) - 80.0,
        "Expected trimmed X stroke to save >80mm/pass: auto=[{:.1}, {:.1}] vs full=[{:.1}, {:.1}]",
        auto_m.min_cut_x,
        auto_m.max_cut_x,
        full_m.min_cut_x,
        full_m.max_cut_x
    );
    // Every vertical Z plunge MUST happen strictly in open air outside raw stock!
    assert!(!auto_m.plunge_xys.is_empty());
    for (px, py) in &auto_m.plunge_xys {
        let in_open_air = px.abs() >= 220.0 + 25.0 + 2.0 || py.abs() >= 70.0 + 25.0 + 2.0;
        assert!(
            in_open_air,
            "Non-center-cutting face mill MUST plunge strictly outside raw stock! Got plunge at ({px}, {py})"
        );
    }
    // Nearest edge for (-153, +29) on 440x140 stock is +Y (+97.5), NOT -X (-247.5)
    assert!(
        auto_m.plunge_xys.iter().all(|(_, py)| *py >= 95.0),
        "Expected nearest open-air entry from +Y edge (Y >= 95), got plunges={:?}",
        auto_m.plunge_xys
    );
    assert_eq!(auto_res.simulation.as_ref().unwrap().collision_count, 0);
}

#[test]
fn issue41_small_margins_stay_full_stock_and_heavy_stainless_avoids_slot_trim() {
    // 1. Small margins (3mm/side) must stay full-stock under `auto`
    let small_margin_src = |trim_setting: &str| {
        format!(
            r#"
clearnc v1
program "Issue41_SmallMargin" {{
  flavor: mill_3axis
  units: metric
  material: "Aluminum 6061-T6"
}}
stock {{ form: block, size: (200mm, 120mm, 20mm) }}
tools {{
  tool fm_50 {{ pocket: 1, type: face_mill, dia: 50mm, flutes: 4, reach: 40mm, max_step_over: 70%, material: indexable_carbide }}
  tool em_12 {{ pocket: 2, type: flat_end_mill, dia: 12mm, flutes: 3, flute_len: 26mm, reach: 34mm, center_cutting: true, material: coated_carbide }}
}}
contour part_outer (coords: centered) {{
  rect center: (0mm, 0mm), size: (194mm, 114mm), corner_rad: 5mm
}}
setup "Op 1" (axis: +Z) {{
  workholding {{ type: vise, grip_z: 8mm, jaw_top_z: -20mm }}
  datum {{ work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }}
  safety {{ retract_z: 30mm, clearance_z: 2.0mm, cut_direction: climb }}
  step "Face" {{
    face_mill {{
      tool: fm_50, from_z: 1.0mm, to_z: 0mm, step_down: 0.5mm, step_over: 65%,
      trim_to_profile: {trim_setting},
      speed: 3000 rpm, feed: 1400 mm/min, coolant: flood
    }}
  }}
  step "Profile" {{
    profile_outside {{
      tool: em_12, contour: part_outer, z_top: 0mm, z_bottom: -10mm, step_down: 5mm,
      speed: 6000 rpm, feed: 1500 mm/min, coolant: flood
    }}
  }}
}}
"#
        )
    };
    let r_auto = compile_program_full(&small_margin_src("auto"), Some("mitsubishi_m80"), None, Some(5413), Some(false), None);
    let r_off = compile_program_full(&small_margin_src("false"), Some("mitsubishi_m80"), None, Some(5413), Some(false), None);
    assert!(r_auto.ok && r_off.ok);
    let m_auto = inspect_face_mill_moves(&r_auto);
    let m_off = inspect_face_mill_moves(&r_off);
    assert_eq!(m_auto.cut_ys, m_off.cut_ys, "Small 3mm margins must leave face_mill completely full-stock!");

    // 2. Heavy-ap (> 1.25mm) SUS304 must NOT activate 100%-ae slot cross-trimming under `auto`
    let heavy_ss_src = r#"
clearnc v1
program "Issue41_HeavyStainlessGuard" {
  flavor: mill_3axis
  units: metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (440mm, 140mm, 28mm) }
tools {
  tool fm_50 { pocket: 1, type: face_mill, dia: 50mm, flutes: 4, reach: 40mm, max_step_over: 70%, material: indexable_carbide }
  tool em_12 { pocket: 2, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 28mm, reach: 36mm, center_cutting: true, material: coated_carbide }
}
contour part_outer (coords: centered) {
  rect center: (0mm, 0mm), size: (424mm, 100mm), corner_rad: 8mm
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 8mm, jaw_top_z: -28mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }
  step "Heavy 2mm ap face in SUS304" {
    face_mill {
      tool: fm_50, from_z: 2.0mm, to_z: 0mm, step_down: 2.0mm, step_over: 65%,
      trim_to_profile: auto,
      speed: 550 rpm, feed: 350 mm/min, coolant: flood
    }
  }
  step "Profile" {
    profile_outside {
      tool: em_12, contour: part_outer, z_top: 0mm, z_bottom: -15mm, step_down: 5mm,
      speed: 2300 rpm, feed: 600 mm/min, coolant: flood
    }
  }
}
"#;
    let r_ss = compile_program_full(heavy_ss_src, Some("mitsubishi_m80"), None, Some(5414), Some(false), None);
    assert!(r_ss.ok, "errs={:#?}", r_ss.validation.diagnostics);
    let m_ss = inspect_face_mill_moves(&r_ss);
    let max_y_ss = m_ss.cut_ys.iter().copied().fold(0.0f64, |a, b| a.max(b.abs()));
    assert!(
        max_y_ss >= 50.0,
        "Heavy-ap SUS304 under auto must NOT slot-trim outer Y edge; max |Y|={max_y_ss:.1}, ys={:?}",
        m_ss.cut_ys
    );
}

#[test]
fn issue41_multistage_and_net_cycle_time_gate_work_cleanly() {
    let make_src = |trim_setting: &str, prof_z_bot: f64| {
        format!(
            r#"
clearnc v1
program "Issue41_MultiStageFaceTrim" {{
  flavor: mill_3axis
  units: metric
  material: "Aluminum 6061-T6"
}}
stock {{ form: block, size: (440mm, 145mm, 25mm) }}
tools {{
  tool fm_50 {{ pocket: 1, type: face_mill, dia: 50mm, flutes: 4, reach: 40mm, max_step_over: 70%, material: indexable_carbide }}
  tool em_12 {{ pocket: 2, type: flat_end_mill, dia: 12mm, flutes: 3, flute_len: 28mm, reach: 36mm, center_cutting: true, material: coated_carbide }}
}}
contour part_outer (coords: centered) {{
  rect center: (0mm, 0mm), size: (416mm, 100mm), corner_rad: 8mm
}}
setup "Op 1" (axis: +Z) {{
  workholding {{
    type: strap_clamps
    clamp_clearance: 3.0mm
    blend_overlap: 4.0mm
    stages: [
      stage(name: "1A", keep_out: [
        clamp(name: "c_a", edge: "+y", at: 190mm, width: 60mm, bite: 45mm, overhang: 50mm, z_top: 23mm, mirror: [x, y])
      ]),
      stage(name: "1B", keep_out: [
        clamp(name: "c_b", edge: "+y", at: 65mm, width: 60mm, bite: 45mm, overhang: 50mm, z_top: 23mm, mirror: [x, y])
      ])
    ]
  }}
  datum {{ work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }}
  safety {{ retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }}
  step "Face Top 2mm" {{
    face_mill {{
      tool: fm_50, from_z: 2.0mm, to_z: 0mm, step_down: 0.5mm, step_over: 65%,
      trim_to_profile: {trim_setting},
      speed: 3000 rpm, feed: 1400 mm/min, coolant: flood
    }}
  }}
  step "Outer Profile" {{
    profile_outside {{
      tool: em_12, contour: part_outer, z_top: 0mm, z_bottom: {prof_z_bot}mm, step_down: 6mm,
      leave_wall: 0.2mm, step_over: 30%,
      speed: 6000 rpm, feed: 1600 mm/min, coolant: flood
    }}
  }}
}}
"#
        )
    };
    // Case A: z_bottom = -10mm @ step_down 6mm -> raising z_top 0 -> +2mm keeps 2 Z-levels (extra_z == 0)!
    // Multi-stage auto trim activates, cuts fewer Y passes, has 0 collisions, and reduces cycle time!
    let r_full = compile_program_full(&make_src("false", -10.0), Some("mitsubishi_m80"), None, Some(5415), Some(false), None);
    let r_auto = compile_program_full(&make_src("auto", -10.0), Some("mitsubishi_m80"), None, Some(5415), Some(false), None);
    assert!(r_full.ok, "full errs={:#?}", r_full.validation.diagnostics);
    assert!(r_auto.ok, "auto errs={:#?}", r_auto.validation.diagnostics);
    assert_eq!(r_auto.simulation.as_ref().unwrap().collision_count, 0);
    assert!(
        r_auto.estimated_cycle_seconds.unwrap() < r_full.estimated_cycle_seconds.unwrap(),
        "Expected multi-stage auto trim (extra_z == 0) to reduce cycle time: auto={:?} vs full={:?}",
        r_auto.estimated_cycle_seconds,
        r_full.estimated_cycle_seconds
    );

    // Case B: z_bottom = -12mm @ step_down 6mm -> raising z_top 0 -> +2mm would force 3rd Z-level on profile_outside
    // whose cost exceeds the fast Aluminum facing savings. Net cycle-time gate must NOT make setup slower!
    let r_pen_full = compile_program_full(&make_src("false", -12.0), Some("mitsubishi_m80"), None, Some(5416), Some(false), None);
    let r_pen_auto = compile_program_full(&make_src("auto", -12.0), Some("mitsubishi_m80"), None, Some(5416), Some(false), None);
    assert!(r_pen_full.ok && r_pen_auto.ok);
    assert!(
        r_pen_auto.estimated_cycle_seconds.unwrap() <= r_pen_full.estimated_cycle_seconds.unwrap() + 1e-3,
        "Net cycle-time gate must prevent auto trim when profile_outside extra Z-level costs more than facing saves! auto={:?} vs full={:?}",
        r_pen_auto.estimated_cycle_seconds,
        r_pen_full.estimated_cycle_seconds
    );
}
