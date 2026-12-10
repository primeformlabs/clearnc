use clearnc::{compile_program_full, diagnostics::Severity, wasm::compile_json as wasm_compile_json, CompiledGcode};
use serde_json::json;

/// Regression tests for the SUS304 4mm endmill slot-breakage root causes:
/// 1. Closed-contour centroid double-counting pulling pocket helical entry ~4mm off-center.
/// 2. Pre-drilled pilot-hole-aware pocket entry snapping.
/// 3. Rounded-rect/slot nearest-point linking (eliminating ~35mm full-slot solid-stock link moves).
/// 4. Center-out trochoidal peeling (ae <= 25% D) for narrow work-hardening slots.
/// 5. Full-slot opening-pass feed derating + internal concave-arc inverse-radius feed scaling.
/// 6. Process Health & Validator evaluating closed pockets at peak 100% full-slot engagement,
///    coupling step_down with full-slot + L/D, and flagging slender/small 4-flute SUS304 pocketing.
/// 7. Studio/WASM Mill3PostOptions default `flip_arcs_on_neg_z == false` so Op 2 (-Z) does not
///    invert 90-deg exterior corner arcs into 270-deg part-crashing sweeps.

const SUS304_SLOT_PROGRAM: &str = r#"clearnc v1
program "SUS304_Slot_Regression" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (125mm, 104mm, 16mm) }
tools {
  tool em_12    { pocket: 2, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 26mm, reach: 28mm, center_cutting: true, comp_mode: wear, material: coated_carbide }
  tool drill_65 { pocket: 3, type: twist_drill,   dia: 6.5mm, max_depth: 15mm, depth_ref: full_dia, material: hss_co }
  tool em_4     { pocket: 4, type: flat_end_mill, dia: 4mm,  flutes: 4, flute_len: 15mm, reach: 18mm, center_cutting: true, comp_mode: wear, material: coated_carbide }
}
contour outer_profile { rect center: (0mm, 0mm), size: (114mm, 100mm), corner_rad: 10mm }
contour left_slot     { rect center: (-45mm, 0mm), size: (9.10mm, 80mm), corner_rad: 4.55mm }
contour hole_1        { circle center: (0mm, 35mm), dia: 6.6mm }

setup "Op 1 - CSK Side" (axis: +Z) {
  workholding { type: vise, grip_z: 7.5mm, jaw_top_z: -8.5mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }

  step "Pre-drill slot center pilot" {
    drill { tool: drill_65, at: [(-45mm, 0mm)], z_top: -0.5mm, depth: 12.5mm, depth_ref: full_dia, peck: 1.2mm, speed: 500 rpm, feed: 52 mm/min, coolant: flood }
  }

  step "Finish bore hole" {
    profile_inside { tool: em_4, contour: hole_1, z_top: -0.5mm, z_bottom: -13.0mm, step_down: 2.0mm, comp_mode: wear, lead_in: arc(rad: 0.5mm), speed: 4650 rpm, feed: 220 mm/min, coolant: flood }
  }

  step "Rough left slot with em_4" {
    pocket { tool: em_4, boundary: left_slot, z_top: -0.5mm, z_bottom: -13.0mm, step_down: 0.7mm, step_over: 35%, entry: helix(dia: 2.4mm, ramp: 2deg), leave_wall: 0.25mm, comp_mode: cam, speed: 4650 rpm, feed: 380 mm/min, coolant: flood }
  }
}

setup "Op 2 - Flipped -Z" (axis: -Z) {
  workholding { type: vise, from_setup: 1, flip: "180deg_about_x", parallels_top_z: -12mm, jaw_top_z: -7mm }
  datum { work_offset: "G55", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 6.5mm, cut_direction: climb }

  step "Outer profile Op 2" {
    profile_outside { tool: em_12, contour: outer_profile, z_top: 0mm, z_bottom: -4.0mm, step_down: 2.0mm, leave_wall: 0.25mm, comp_mode: wear, lead_in: arc(rad: 3mm), speed: 1850 rpm, feed: 440 mm/min, coolant: flood }
  }
}
"#;

#[test]
fn sus304_narrow_slot_enters_at_exact_center_uses_trochoidal_peel_scales_concave_arcs_and_warns() {
    let res = compile_program_full(
        SUS304_SLOT_PROGRAM,
        Some("mitsubishi_m80"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    assert!(res.ok, "compile failed:\n{}", res.validation.format_human());

    // 1. Validation warnings must catch slender L/D + 100% pocket opening + small 4-flute chip packing
    let warn_rules: Vec<&str> = res
        .validation
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Warning)
        .map(|d| d.rule.as_str())
        .collect();
    assert!(
        warn_rules.contains(&"mill_pocket_slender_full_slot_load"),
        "expected mill_pocket_slender_full_slot_load warning, got {:?}",
        warn_rules
    );
    assert!(
        warn_rules.contains(&"mill_slender_tool_deflection"),
        "expected mill_slender_tool_deflection warning, got {:?}",
        warn_rules
    );
    assert!(
        warn_rules.contains(&"mill_small_4flute_chip_packing"),
        "expected mill_small_4flute_chip_packing warning, got {:?}",
        warn_rules
    );

    // 2. Zero simulation collisions and zero G-code/gouge errors
    let gv = res
        .gcode_verification
        .as_ref()
        .expect("gcode_verification missing");
    assert!(
        gv.ok && gv.sim_collisions_total == 0 && gv.part_gouges_total == 0,
        "verification failed (crashes={}, gouges={}): {:?}",
        gv.sim_collisions_total,
        gv.part_gouges_total,
        gv.issues
    );

    // 3. Helix center must be dead-center at (-45.0, 0.0), NOT shifted to Y=-4.039
    let s1 = &res.motion_plan.as_ref().unwrap().setups[0];
    let mut cur_z = 30.0f64;
    let mut helix_centers = Vec::new();
    let mut pocket_peel_arcs = 0usize;
    let mut max_concave_arc_feed = 0.0f64;
    for mv in &s1.moves {
        let next_z = mv.z.unwrap_or(cur_z);
        if mv.op_kind == "pocket" && mv.kind.starts_with("arc") {
            let x = mv.x.unwrap_or(0.0);
            let y = mv.y.unwrap_or(0.0);
            let cx = x + mv.i.unwrap_or(0.0);
            let cy = y + mv.j.unwrap_or(0.0);
            if (next_z - cur_z).abs() > 1e-6 {
                helix_centers.push((cx, cy));
            } else {
                pocket_peel_arcs += 1;
                if let Some(f) = mv.feed {
                    max_concave_arc_feed = max_concave_arc_feed.max(f);
                }
            }
        }
        cur_z = next_z;
    }
    assert!(!helix_centers.is_empty(), "expected helical entry moves");
    for &(cx, cy) in &helix_centers {
        assert!(
            (cx - (-45.0)).abs() < 0.01 && cy.abs() < 0.01,
            "helix center must be exact (-45.0, 0.0), got ({cx:.3}, {cy:.3})"
        );
    }
    // Trochoidal peel produces many semicircular peel arcs with concave-arc scaled feed (<= 215 mm/min vs 380 mm/min)
    assert!(
        pocket_peel_arcs >= 100,
        "expected trochoidal peel arcs in SUS304 narrow slot, got only {pocket_peel_arcs}"
    );
    assert!(
        max_concave_arc_feed < 260.0,
        "concave arc feedrate must be inverse-radius scaled well below 380 mm/min, got {max_concave_arc_feed}"
    );

    // 4. Internal bore profile_inside must also scale concave arc feedrate (R1.3 / (R1.3 + R2.0) * 220 ≈ 86.7)
    let bore_arc_feeds: Vec<f64> = s1
        .moves
        .iter()
        .filter(|m| m.op_kind == "profile_inside" && m.kind == "arc_ccw" && m.meta.get("arc_lead_in").is_none() && m.meta.get("arc_lead_out").is_none())
        .filter_map(|m| m.feed)
        .collect();
    assert!(!bore_arc_feeds.is_empty(), "expected bore arcs");
    for f in &bore_arc_feeds {
        assert!(
            *f < 110.0,
            "Ø6.6mm bore with Ø4mm tool must scale concave arc feed (~86.7 mm/min), got {f}"
        );
    }

    // 5. Process Health recognizes the narrow SUS304 slot uses 25% D trochoidal peeling
    // (cutting radial deflection ~4x vs 100% full-width slotting)
    let health = res.process_health.as_ref().expect("process_health missing");
    let pocket_h = health
        .ops
        .iter()
        .find(|o| o.op_kind == "pocket")
        .expect("pocket health op");
    assert!(
        pocket_h.deflection_um > 2.0 && pocket_h.deflection_um < 10.0,
        "expected trochoidal 25% D peeling deflection (~4.6 µm) for Ø4mm SUS304 narrow slot, got {} µm",
        pocket_h.deflection_um
    );
}

#[test]
fn pocket_snaps_helix_to_off_center_drilled_pilot_and_links_to_nearest_ring_point() {
    let src = r#"clearnc v1
program "Pilot_Snap_And_Nearest_Link" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6"
}
stock { form: block, size: (120mm, 80mm, 20mm) }
tools {
  tool d8  { pocket: 1, type: twist_drill,   dia: 8mm, max_depth: 25mm, depth_ref: full_dia, material: coated_carbide }
  tool em6 { pocket: 2, type: flat_end_mill, dia: 6mm, flutes: 3, flute_len: 18mm, reach: 24mm, center_cutting: true, material: coated_carbide }
}
contour slot_p { rect center: (0mm, 0mm), size: (70mm, 14mm), corner_rad: 7mm }

setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 6mm, jaw_top_z: -14mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }

  step "Pre-drill off-center pilot inside slot" {
    drill { tool: d8, at: [(15mm, 0mm)], z_top: 0mm, depth: 8mm, depth_ref: full_dia, peck: 3mm, speed: 3000 rpm, feed: 300 mm/min, coolant: flood }
  }

  step "Pocket slot" {
    pocket { tool: em6, boundary: slot_p, z_top: 0mm, z_bottom: -6mm, step_down: 3mm, step_over: 35%, entry: helix(dia: 3mm, ramp: 2deg), leave_wall: 0.25mm, speed: 9000 rpm, feed: 1200 mm/min, coolant: flood }
  }
}
"#;

    let res = compile_program_full(src, Some("mitsubishi_m80"), None, None, Some(false), Some("standard"));
    assert!(res.ok, "compile failed:\n{}", res.validation.format_human());
    let gv = res.gcode_verification.as_ref().expect("gcode_verification");
    assert!(gv.ok && gv.sim_collisions_total == 0 && gv.part_gouges_total == 0);

    let moves = &res.motion_plan.as_ref().unwrap().setups[0].moves;
    // 1. Open pilot wider than cutter (Ø8mm > Ø6mm) direct-drops at (15.0, 0.0) without redundant
    //    helical air-turns, then links to the nearest inner-ring point (< 6mm) at derated opening feed.
    let mut cur_z = 30.0f64;
    let mut cur_xy = (0.0f64, 0.0f64);
    let mut saw_direct_pilot_drop = false;
    let mut saw_post_drop_link = false;
    let mut last_was_direct_drop = false;
    for mv in moves {
        let next_z = mv.z.unwrap_or(cur_z);
        if mv.op_kind == "pocket" {
            if mv.kind.starts_with("arc") && (next_z - cur_z).abs() > 1e-6 {
                panic!("Ø8mm open pilot for Ø6mm cutter should direct-drop without solid-stock helical turns");
            }
            if mv.kind == "linear"
                && mv.x.is_none()
                && mv.y.is_none()
                && next_z < cur_z - 1e-3
                && (cur_xy.0 - 15.0).abs() < 0.01
                && cur_xy.1.abs() < 0.01
            {
                saw_direct_pilot_drop = true;
                last_was_direct_drop = true;
            } else if last_was_direct_drop && mv.kind == "linear" && (mv.x.is_some() || mv.y.is_some()) {
                let nx = mv.x.unwrap_or(cur_xy.0);
                let ny = mv.y.unwrap_or(cur_xy.1);
                let link_len = (nx - cur_xy.0).hypot(ny - cur_xy.1);
                assert!(
                    link_len < 6.0,
                    "post-pilot link to inner ring must go to nearest point (< 6mm), not plow across slot (got {link_len:.2}mm)"
                );
                let f = mv.feed.unwrap_or(1200.0);
                assert!(
                    f < 1100.0,
                    "expected full-slot opening-ring feed derating below 1200 mm/min, got {f}"
                );
                saw_post_drop_link = true;
                last_was_direct_drop = false;
            }
        }
        cur_xy = (mv.x.unwrap_or(cur_xy.0), mv.y.unwrap_or(cur_xy.1));
        cur_z = next_z;
    }
    assert!(saw_direct_pilot_drop, "expected direct open-pilot drop at (15.0, 0.0)");
    assert!(saw_post_drop_link, "expected short nearest-point link after open-pilot drop");

    // 2. Narrower pre-drilled pilot (Ø5mm < Ø6mm cutter, >= 0.5*D) must still snap helix to (15.0, 0.0)
    //    and link to nearest point (< 6mm) at derated opening-ring feed.
    let narrow_src = src.replace("dia: 8mm", "dia: 5mm");
    let res2 = compile_program_full(&narrow_src, Some("mitsubishi_m80"), None, None, Some(false), Some("standard"));
    assert!(res2.ok, "narrow pilot compile failed:\n{}", res2.validation.format_human());
    let gv2 = res2.gcode_verification.as_ref().expect("gcode_verification");
    assert!(gv2.ok && gv2.sim_collisions_total == 0 && gv2.part_gouges_total == 0);

    let moves2 = &res2.motion_plan.as_ref().unwrap().setups[0].moves;
    let mut cur_z = 30.0f64;
    let mut cur_xy = (0.0f64, 0.0f64);
    let mut saw_pilot_helix = false;
    let mut saw_post_helix_link = false;
    let mut last_was_helix_floor = false;
    for mv in moves2 {
        let next_z = mv.z.unwrap_or(cur_z);
        if mv.op_kind == "pocket" {
            if mv.kind.starts_with("arc") && (next_z - cur_z).abs() > 1e-6 {
                let x = mv.x.unwrap_or(cur_xy.0);
                let y = mv.y.unwrap_or(cur_xy.1);
                let cx = x + mv.i.unwrap_or(0.0);
                let cy = y + mv.j.unwrap_or(0.0);
                assert!(
                    (cx - 15.0).abs() < 0.01 && cy.abs() < 0.01,
                    "helix must snap to pre-drilled pilot at (15.0, 0.0), got ({cx:.3}, {cy:.3})"
                );
                saw_pilot_helix = true;
                last_was_helix_floor = false;
            } else if mv.kind.starts_with("arc") && saw_pilot_helix && !saw_post_helix_link {
                last_was_helix_floor = true;
            } else if last_was_helix_floor && mv.kind == "linear" {
                let nx = mv.x.unwrap_or(cur_xy.0);
                let ny = mv.y.unwrap_or(cur_xy.1);
                let link_len = (nx - cur_xy.0).hypot(ny - cur_xy.1);
                assert!(
                    link_len < 6.0,
                    "post-helix link to inner ring must go to nearest point (< 6mm), not plow across slot (got {link_len:.2}mm)"
                );
                let f = mv.feed.unwrap_or(1200.0);
                assert!(
                    f < 1100.0,
                    "expected full-slot opening-ring feed derating below 1200 mm/min, got {f}"
                );
                saw_post_helix_link = true;
                last_was_helix_floor = false;
            }
        }
        cur_xy = (mv.x.unwrap_or(cur_xy.0), mv.y.unwrap_or(cur_xy.1));
        cur_z = next_z;
    }
    assert!(saw_pilot_helix, "expected helix snapped to pre-drilled Ø5mm pilot");
    assert!(saw_post_helix_link, "expected short nearest-point link after helix");
}

#[test]
fn studio_wasm_export_does_not_invert_arcs_on_flipped_neg_z_setup() {
    let req = json!({
        "source": SUS304_SLOT_PROGRAM,
        "controller": "mitsubishi_m80",
        "pickup_mode": "manual",
        "strict": false
    });
    let out_bytes = wasm_compile_json(req.to_string().as_bytes()).expect("wasm compile ok");
    let out: serde_json::Value = serde_json::from_slice(&out_bytes).expect("valid wasm json");
    assert_eq!(out["ok"], json!(true), "wasm compile failed: {out}");

    let s2_nc = out["gcode"]["setup_2"]
        .as_str()
        .or_else(|| out["gcode"]["setups"]["setup_2"].as_str())
        .expect("setup_2 gcode missing");

    // In Op 2 (-Z) climb-milled outer profile, exterior corners go CW (G02), NOT inverted G03!
    assert!(
        s2_nc.contains("G02 X-72.25 Y-40. I0. J25.25")
            || s2_nc.contains("G02 X-69.25 Y-40. I0. J22.25")
            || s2_nc.contains("G02 X63.25 Y40. I0. J-16.25"),
        "Op 2 (-Z) Studio WASM export must emit CW G02 exterior corner arcs, got:\n{s2_nc}"
    );
    assert!(
        !s2_nc.contains("G03 X-72.25 Y-40. I0. J25.25")
            && !s2_nc.contains("G03 X63.25 Y40. I0. J-16.25"),
        "Op 2 (-Z) Studio WASM export must NOT invert exterior corner arcs into 270-deg G03 sweeps!\n{s2_nc}"
    );

    // Also verify CLI and WASM produce identical G-code for setup_2
    let cli = compile_program_full(
        SUS304_SLOT_PROGRAM,
        Some("mitsubishi_m80"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    let Some(CompiledGcode::Setups(map)) = cli.gcode else {
        panic!("expected setups gcode");
    };
    assert_eq!(
        s2_nc, map["setup_2"],
        "Studio WASM and CLI must emit identical Setup 2 G-code"
    );
}

#[test]
fn issue32_tight_internal_slot_lead_in_never_gouges_opposite_wall() {
    // Exact reproduction of GitHub Issue #32:
    // Ø8mm end mill in a 9.10mm wide slot (only 0.70mm total centerline gap with 0.20mm leave_wall)
    // using `lead_in: arc(rad: 0.2mm)` (CAM), `lead_in: arc(rad: 0.35mm)` (wear), AND ultra-tight
    // linear lead-in fallback (only 0.20mm total gap) must stay strictly inside the walls with 0 gouges.
    let src = r#"clearnc v1
program "Issue32_Tight_Internal_LeadIn" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (125mm, 104mm, 16mm) }
tools {
  tool em_8 { pocket: 4, type: flat_end_mill, dia: 8mm, flutes: 4, flute_len: 20mm, reach: 24mm, center_cutting: true, comp_mode: wear, material: coated_carbide }
}
contour left_slot  { rect center: (-45mm, 0mm), size: (9.10mm, 80mm), corner_rad: 4.55mm }
contour right_slot { rect center: ( 45mm, 0mm), size: (9.10mm, 80mm), corner_rad: 4.55mm }

setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 7.5mm, jaw_top_z: -8.5mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }

  step "Rough & finish tight 9.10mm slots with Ø8mm end mill" {
    profile_inside { tool: em_8, contour: left_slot,  z_top: -0.5mm, z_bottom: -3.5mm, step_down: 1.5mm, leave_wall: 0.20mm, comp_mode: cam,  lead_in: arc(rad: 0.2mm),  speed: 2500 rpm, feed: 220 mm/min, coolant: flood }
    profile_inside { tool: em_8, contour: left_slot,  z_top: -0.5mm, z_bottom: -3.5mm, step_down: 3.0mm,                     comp_mode: wear, lead_in: arc(rad: 0.35mm), speed: 2600 rpm, feed: 240 mm/min, coolant: flood }
    profile_inside { tool: em_8, contour: right_slot, z_top: -0.5mm, z_bottom: -3.5mm, step_down: 1.5mm, leave_wall: 0.45mm, comp_mode: wear,                           speed: 2500 rpm, feed: 220 mm/min, coolant: flood }
  }
}
"#;

    let res = compile_program_full(
        src,
        Some("mitsubishi_m80"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    assert!(res.ok, "Issue #32 compile failed:\n{}", res.validation.format_human());
    let gv = res
        .gcode_verification
        .as_ref()
        .expect("gcode_verification missing");
    assert!(
        gv.ok && gv.sim_collisions_total == 0 && gv.part_gouges_total == 0,
        "Issue #32 tight slot lead-in caused crash/gouge (crashes={}, gouges={}): {:?}",
        gv.sim_collisions_total,
        gv.part_gouges_total,
        gv.issues
    );

    // Verify WASM Safety Gate certification passes cleanly too
    let cert_req = json!({
        "source": src,
        "controller": "mitsubishi_m80",
        "pickup_mode": "manual",
        "strict": false
    });
    let cert_bytes = clearnc::wasm::certify_json(cert_req.to_string().as_bytes()).expect("wasm certify");
    let cert: serde_json::Value = serde_json::from_slice(&cert_bytes).expect("valid certify json");
    assert_eq!(
        cert["ok"],
        json!(true),
        "Issue #32 program must certify cleanly with zero gouges: {cert}"
    );
    assert_eq!(
        cert["status"],
        json!("certified"),
        "Issue #32 program must have certified status: {cert}"
    );
}

#[test]
fn hem_trochoidal_6mm_full_flute_slot_and_post_pocket_finish_pass_with_zero_warnings() {
    let src = r#"clearnc v1
program "HEM_Trochoidal_6mm_SUS304" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (125mm, 104mm, 16mm) }
tools {
  tool drill_85 { pocket: 8, type: twist_drill,   dia: 8.5mm, max_depth: 20mm, depth_ref: full_dia, material: hss_co }
  tool em_6     { pocket: 5, type: flat_end_mill, dia: 6mm,   flutes: 4, flute_len: 14mm, reach: 16mm, center_cutting: true, comp_mode: wear, material: coated_carbide }
}
contour left_slot { rect center: (-45mm, 0mm), size: (9.10mm, 80mm), corner_rad: 4.55mm }

setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 7.5mm, jaw_top_z: -8.5mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }

  step "Drill pilot" {
    drill { tool: drill_85, at: [(-45mm, 0mm)], z_top: -0.5mm, depth: 12.3mm, depth_ref: full_dia, peck: 1.7mm, speed: 390 rpm, feed: 42 mm/min, coolant: flood }
  }

  step "Full-flute 10% D HEM rough & 0.25mm finish" {
    pocket         { tool: em_6, boundary: left_slot, z_top: -0.5mm, z_bottom: -13.0mm, step_down: 12.5mm, step_over: 10%, entry: helix(dia: 2.0mm, ramp: 2deg), leave_wall: 0.25mm, comp_mode: cam,  speed: 3300 rpm, feed: 450 mm/min, coolant: flood }
    profile_inside { tool: em_6, contour:  left_slot, z_top: -0.5mm, z_bottom: -13.0mm, step_down: 12.5mm,                                                         comp_mode: wear, lead_in: arc(rad: 0.8mm), speed: 3400 rpm, feed: 360 mm/min, coolant: flood }
  }
}
"#;

    let res = compile_program_full(
        src,
        Some("mitsubishi_m80"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    assert!(res.ok, "HEM compile failed:\n{}", res.validation.format_human());
    let warns: Vec<_> = res
        .validation
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Warning)
        .collect();
    assert!(
        warns.is_empty(),
        "True 10% D HEM trochoidal pocket + 0.25mm post-pocket finish must have 0 warnings, got: {warns:?}"
    );
    let gv = res
        .gcode_verification
        .as_ref()
        .expect("gcode_verification missing");
    assert!(
        gv.ok && gv.sim_collisions_total == 0 && gv.part_gouges_total == 0,
        "HEM program verification failed: {:?}",
        gv.issues
    );

    // Process Health must allow full-flute step_down on low-ae HEM & finish skim
    let health = res.process_health.as_ref().expect("process_health missing");
    let pocket_h = health.ops.iter().find(|o| o.op_kind == "pocket").expect("pocket health");
    let finish_h = health.ops.iter().find(|o| o.op_kind == "profile_inside").expect("finish health");
    assert_eq!(
        pocket_h.doc.as_ref().unwrap().status,
        "optimal",
        "10% D HEM pocket step_down=12.5mm on 14mm flute should be optimal, got {:?}",
        pocket_h.doc
    );
    assert_eq!(
        finish_h.doc.as_ref().unwrap().status,
        "optimal",
        "0.25mm post-pocket finish step_down=12.5mm on 14mm flute should be optimal, got {:?}",
        finish_h.doc
    );

    // Negative check: virgin profile_inside (no prior pocket) at step_down=10.5mm into solid SUS304 MUST still warn!
    let virgin_src = src.replace(
        "pocket         { tool: em_6, boundary: left_slot, z_top: -0.5mm, z_bottom: -13.0mm, step_down: 12.5mm, step_over: 10%, entry: helix(dia: 2.0mm, ramp: 2deg), leave_wall: 0.25mm, comp_mode: cam,  speed: 3300 rpm, feed: 450 mm/min, coolant: flood }\n",
        "",
    );
    let virgin_res = compile_program_full(
        &virgin_src,
        Some("mitsubishi_m80"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    assert!(
        virgin_res
            .validation
            .diagnostics
            .iter()
            .any(|d| d.rule == "mill_coupled_load_excessive"),
        "Virgin full-depth profile_inside into solid SUS304 without prior pocket MUST still emit mill_coupled_load_excessive"
    );
}

#[test]
fn small_endmill_honors_sub_1mm_stepover_and_annular_groove_derates_opening_ring() {
    let src = r#"clearnc v1
program "Small_Tool_Stepover_And_Annular_Derate" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (60mm, 60mm, 12mm) }
tools {
  tool em_2 { pocket: 1, type: flat_end_mill, dia: 2mm, flutes: 4, flute_len: 6mm, reach: 8mm, center_cutting: true, material: coated_carbide }
  tool em_4 { pocket: 2, type: flat_end_mill, dia: 4mm, flutes: 4, flute_len: 12mm, reach: 16mm, center_cutting: true, material: coated_carbide }
}
contour small_pkt { circle center: (-14mm, 0mm), dia: 8mm }
contour ann_outer { circle center: ( 14mm, 0mm), dia: 26mm }
contour ann_inner { circle center: ( 14mm, 0mm), dia: 12mm }

setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 5mm, jaw_top_z: -7mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }

  step "Small Ø2mm pocket at 25% (0.5mm) stepover" {
    pocket { tool: em_2, boundary: small_pkt, z_top: 0mm, z_bottom: -1.0mm, step_down: 0.5mm, step_over: 25%, entry: helix(dia: 1.2mm, ramp: 2deg), speed: 9000 rpm, feed: 360 mm/min, coolant: flood }
  }

  step "Annular O-ring groove with full-slot opening derate" {
    pocket { tool: em_4, boundary: ann_outer, islands: [ann_inner], z_top: 0mm, z_bottom: -1.0mm, step_down: 0.5mm, step_over: 35%, entry: ramp(angle: 2deg), speed: 4600 rpm, feed: 360 mm/min, coolant: flood }
  }
}
"#;

    let res = compile_program_full(
        src,
        Some("mitsubishi_m80"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    assert!(res.ok, "compile failed:\n{}", res.validation.format_human());
    let gv = res
        .gcode_verification
        .as_ref()
        .expect("gcode_verification missing");
    assert!(
        gv.ok && gv.sim_collisions_total == 0 && gv.part_gouges_total == 0,
        "verification failed: {:?}",
        gv.issues
    );

    let moves = &res.motion_plan.as_ref().unwrap().setups[0].moves;
    // 1. Small Ø2mm circular pocket at 25% stepover = 0.50mm (max_half = 3.0mm)
    //    must generate multiple concentric rings spaced ~0.5mm apart (NOT clamped to 1.0mm -> > 4 rings).
    let mut small_radii: Vec<f64> = Vec::new();
    for mv in moves {
        if mv.op_kind == "pocket"
            && mv.kind.starts_with("arc")
            && mv.z.is_some_and(|z| (z - (-0.5)).abs() < 0.01)
        {
            if let (Some(x), Some(y)) = (mv.x, mv.y) {
                if x < 0.0 {
                    let r = (x - (-14.0)).hypot(y);
                    if small_radii.iter().all(|&er| (er - r).abs() > 0.05) {
                        small_radii.push(r);
                    }
                }
            }
        }
    }
    small_radii.sort_by(|a, b| a.total_cmp(b));
    assert!(
        small_radii.len() >= 5,
        "Ø2mm tool at 25% (0.5mm) stepover in Ø8mm pocket must not be clamped to 1.0mm; radii={small_radii:?}"
    );
    for pair in small_radii.windows(2) {
        let dr = pair[1] - pair[0];
        assert!(
            dr <= 0.65,
            "ring radial step {dr:.3}mm exceeded programmed 0.50mm stepover (radii={small_radii:?})"
        );
    }

    // 2. Annular groove opening ring (innermost radius) must derate feed below nominal 360 mm/min,
    //    while outer widening rings cut at nominal 360 mm/min.
    let mut ann_inner_feeds: Vec<f64> = Vec::new();
    let mut ann_outer_feeds: Vec<f64> = Vec::new();
    for mv in moves {
        if mv.op_kind == "pocket"
            && mv.kind.starts_with("arc")
            && mv.z.is_some_and(|z| (z - (-0.5)).abs() < 0.01)
        {
            if let (Some(x), Some(y), Some(f)) = (mv.x, mv.y, mv.feed) {
                if x > 0.0 {
                    let r = (x - 14.0).hypot(y);
                    if r < 8.5 {
                        ann_inner_feeds.push(f);
                    } else if r > 10.0 {
                        ann_outer_feeds.push(f);
                    }
                }
            }
        }
    }
    assert!(!ann_inner_feeds.is_empty() && !ann_outer_feeds.is_empty());
    assert!(
        ann_inner_feeds.iter().all(|&f| f < 340.0),
        "annular opening ring must derate feed below 360 mm/min, got {ann_inner_feeds:?}"
    );
    assert!(
        ann_outer_feeds.iter().all(|&f| (f - 360.0).abs() < 1.0),
        "annular widening ring must run at nominal 360 mm/min, got {ann_outer_feeds:?}"
    );

    // 3. Certifies cleanly via Lean 4 / Safety Gate
    let cert_bytes = clearnc::wasm::certify_json(
        json!({
            "source": src,
            "controller": "mitsubishi_m80",
            "pickup_mode": "manual",
            "strict": false
        })
        .to_string()
        .as_bytes(),
    )
    .expect("wasm certify");
    let cert: serde_json::Value = serde_json::from_slice(&cert_bytes).expect("valid certify json");
    assert_eq!(cert["ok"], json!(true), "program must certify cleanly: {cert}");
}


