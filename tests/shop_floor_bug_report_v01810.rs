//! Comprehensive end-to-end verification for all 11 items in the SUS304 Mitsubishi M80
//! shop-floor bug report (`v0.18.10`):
//! 1. Tool `material` substrate & `coolant_type` + SUS304/HSS-Co Vc & peck validation
//! 2. Elimination of post-`check_tool` (`M01`) rapid plunge + duplicate `G28 Z0.` + `M05` on tool changes
//! 3. Native `G98 G83` peck drilling (and `G98 G81`) with `G80`
//! 4. Multi-turn helical pocket entry obeying programmed `ramp:` angle
//! 5. True climb one-way `face_mill` with Pass 1 `ae <= step_over`
//! 6. Multi-pass radial roughing on oversized `profile_outside` walls & corners
//! 7. Coupled `(ap, ae, L/D)` cutting envelope & min-DOC facing plowing guard
//! 8. Twist drill `angle` + computed spot diameter vs drill diameter & angle warnings
//! 9. Tool stickout (`L/D`) and vise shallow `grip_z` overhang warnings
//! 10. True tangential `G02`/`G03` arc lead-in and lead-out
//! 11. Grouped bolt-circle canned cycles & deduplicated modal `S`/`M03`/`M08`

use clearnc::{compile_program_full, validate_source, CompiledGcode, Severity};

fn gcode_text(gc: &CompiledGcode) -> String {
    match gc {
        CompiledGcode::Single(s) => s.clone(),
        CompiledGcode::Setups(m) => {
            let mut ks: Vec<_> = m.keys().collect();
            ks.sort();
            ks.into_iter().map(|k| m[k].as_str()).collect::<Vec<_>>().join("\n\n")
        }
    }
}

#[test]
fn wave1_and_wave3_m80_toolpaths_and_post_safety_verified() {
    let src = r#"clearnc v1
program "SUS304_Shop_Verified" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
  author:   engineer
}
stock { form: block, size: (125mm, 104mm, 16mm) }
tools {
  tool face_63  { pocket: 1, type: face_mill,     dia: 63mm,  flutes: 5, reach: 40mm, material: indexable_carbide, coolant_type: external, max_step_over: 75% }
  tool em_12    { pocket: 2, type: flat_end_mill, dia: 12mm,  flutes: 4, flute_len: 26mm, reach: 28mm, material: coated_carbide, coolant_type: external, center_cutting: true, comp_mode: wear }
  tool drill_60 { pocket: 3, type: twist_drill,   dia: 6.0mm, angle: 135deg, material: hss_co, coolant_type: external, max_depth: 40mm, depth_ref: full_dia }
  tool em_6     { pocket: 6, type: flat_end_mill, dia: 6mm,   flutes: 4, flute_len: 14mm, reach: 16mm, material: coated_carbide, coolant_type: external, center_cutting: true, comp_mode: wear }
}
contour outer_profile { rect center: (0mm, 0mm), size: (114mm, 100mm), corner_rad: 10mm }
contour left_slot     { rect center: (-40mm, 0mm), size: (9.05mm, 40mm), corner_rad: 4.525mm }

setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 8.5mm, jaw_top_z: -8.5mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }

  step "Face Top (One-Way Climb)" {
    face_mill { tool: face_63, from_z: 0mm, to_z: -0.5mm, step_down: 0.5mm, step_over: 60%, pattern: one_way, speed: 480 rpm, feed: 320 mm/min, coolant: flood }
  }

  step "Outer Profile Multi-Pass Rough + Arc Lead-In Finish" {
    profile_outside { tool: em_12, contour: outer_profile, z_top: -0.5mm, z_bottom: -7.0mm, step_down: 3.25mm, leave_wall: 0.25mm, comp_mode: wear, lead_in: arc(rad: 6mm), speed: 1850 rpm, feed: 450 mm/min, coolant: flood }
    profile_outside { tool: em_12, contour: outer_profile, z_top: -0.5mm, z_bottom: -7.0mm, step_down: 3.25mm, comp_mode: wear, lead_in: arc(rad: 6mm), speed: 1850 rpm, feed: 450 mm/min, coolant: flood }
    check_tool { tool: em_12, mode: breakage }
  }

  step "Drill 6x Bolt Circle (Native G98 G83)" {
    apply bolt_circle(center: (0mm, 0mm), dia: 60mm, count: 6, start_angle: 90deg) {
      drill { tool: drill_60, at: [(0mm, 0mm)], z_top: -0.5mm, depth: 12.5mm, depth_ref: full_dia, peck: 1.5mm, speed: 800 rpm, feed: 75 mm/min, coolant: flood }
    }
    check_tool { tool: drill_60, mode: breakage }
  }

  step "Helical Ramp Pocket (2deg Multi-Turn)" {
    pocket { tool: em_6, boundary: left_slot, z_top: -0.5mm, z_bottom: -2.5mm, step_down: 1.0mm, step_over: 35%, entry: helix(dia: 2.4mm, ramp: 2deg), leave_wall: 0.25mm, comp_mode: cam, speed: 3600 rpm, feed: 360 mm/min, coolant: flood }
  }
}
"#;

    let res = compile_program_full(
        src,
        Some("mitsubishi_m80"),
        None,
        Some(4101),
        Some(false),
        Some("standard"),
    );
    assert!(
        res.ok,
        "Clean SUS304 program must compile cleanly:\n{}",
        res.validation.format_human()
    );
    assert_eq!(
        res.validation.warning_count(),
        0,
        "Clean SUS304 program with verified shop params should emit 0 warnings:\n{}",
        res.validation.format_human()
    );
    assert_eq!(
        res.simulation.as_ref().unwrap().collision_count,
        0,
        "Expected 0 simulation collisions: {:?}",
        res.simulation.as_ref().unwrap().collisions
    );
    let gv = res.gcode_verification.as_ref().unwrap();
    assert!(gv.ok && gv.sim_collisions_total == 0, "G-code verify failed: {:?}", gv.issues);

    let nc = gcode_text(res.gcode.as_ref().unwrap());
    let lines: Vec<&str> = nc.lines().collect();

    // Bug 2: After M01 (check_tool), must go straight to Txx M06 with NO `G00 Z30.` plunge
    // and NO duplicate `G91 G28 Z0.`! Also normal tool change T01 -> T02 must emit M05!
    let m01_idx = lines.iter().position(|l| l.starts_with("M01")).expect("must emit M01");
    let next_tc_idx = lines[m01_idx + 1..]
        .iter()
        .position(|l| l.contains("M06"))
        .map(|off| m01_idx + 1 + off)
        .expect("must have M06 after M01");
    let between_m01_and_m06 = &lines[m01_idx + 1..next_tc_idx];
    assert!(
        !between_m01_and_m06.iter().any(|l| l.contains("Z30.")),
        "Bug 2 regression: found rapid plunge Z30. between M01 and M06: {between_m01_and_m06:?}"
    );
    assert!(
        !between_m01_and_m06.iter().any(|l| l.contains("G28")),
        "Bug 2 regression: found duplicate G28 between M01 and M06: {between_m01_and_m06:?}"
    );
    let t02_idx = lines.iter().position(|l| l.starts_with("T02 M06")).expect("must have T02 M06");
    let before_t02 = &lines[t02_idx.saturating_sub(6)..t02_idx];
    assert!(
        before_t02.iter().any(|l| l.trim() == "M05"),
        "Bug 2 regression: missing M05 before normal tool change T02 M06: {before_t02:?}"
    );

    // Bug 3 & Bug 11: Native G98 G83 with 135-deg full_dia depth (-0.5 - 12.5 - 3/tan(67.5deg) = -14.243)
    // and grouped bolt-circle modal XY lines with ONE S800 M03 and ONE G83...G80!
    assert!(nc.contains("G98 G83 "), "Bug 3: expected native G98 G83 peck cycle:\n{nc}");
    assert!(nc.contains("Q1.5"), "Bug 3: expected Q1.5 peck increment:\n{nc}");
    assert!(nc.contains("Z-14.243"), "Bug 8: 135deg drill full_dia depth should be Z-14.243:\n{nc}");
    assert!(nc.contains("G80"), "Bug 3: expected G80 cancel:\n{nc}");
    assert_eq!(
        lines.iter().filter(|l| l.trim() == "S800 M03").count(),
        1,
        "Bug 11: bolt_circle should emit S800 M03 only once:\n{nc}"
    );
    assert_eq!(
        lines.iter().filter(|l| l.starts_with("G98 G83")).count(),
        1,
        "Bug 11: 6x bolt_circle holes must group into a single G98 G83 cycle:\n{nc}"
    );

    // Bug 4: Multi-turn helical entry at <= 2deg ramp angle (dia 2.4mm -> pitch <= 0.264mm/rev -> >= 5 turns per 1mm step!)
    let moves = &res.motion_plan.as_ref().unwrap().setups[0].moves;
    let mut cur_z = 30.0f64;
    let mut helical_turns = 0usize;
    for mv in moves {
        let nz = mv.z.unwrap_or(cur_z);
        if mv.op_kind == "pocket" && mv.kind == "arc_ccw" && (cur_z - nz) > 1e-4 {
            let hr = mv.i.unwrap_or(0.0).hypot(mv.j.unwrap_or(0.0));
            let circ = 2.0 * std::f64::consts::PI * hr;
            let actual_ramp_deg = ((cur_z - nz) / circ).atan().to_degrees();
            assert!(
                actual_ramp_deg <= 2.15,
                "Bug 4 regression: helical ramp angle {actual_ramp_deg:.2}deg exceeded programmed 2deg!"
            );
            helical_turns += 1;
        }
        cur_z = nz;
    }
    assert!(
        helical_turns >= 8,
        "Bug 4: expected multi-turn helical ramp (>= 8 turns across 2 Z steps), got {helical_turns}"
    );

    // Bug 5: One-way climb face_mill passes (all cutting passes move in +X, Y steps downward from +Y, Pass 1 ae <= 60% D = 37.8mm)
    let face_cuts: Vec<_> = moves
        .iter()
        .filter(|m| m.op_kind == "face_mill" && m.kind == "linear" && m.x.is_some())
        .collect();
    assert!(face_cuts.len() >= 3, "Expected >= 3 climb facing passes, got {}", face_cuts.len());
    for fc in &face_cuts {
        assert!(fc.x.unwrap() > 0.0, "Bug 5: climb face_mill pass must cut in +X, got x={:?}", fc.x);
    }
    let first_face_y = face_cuts[0].y.unwrap();
    let pass1_ae = (52.0 - (first_face_y - 31.5)).max(0.0);
    assert!(
        pass1_ae <= 63.0 * 0.60 + 0.1,
        "Bug 5: Pass 1 radial engagement {pass1_ae:.2}mm exceeded 60% of Ø63mm (37.8mm)!"
    );

    // Bug 6: Multi-pass radial roughing on oversized outer profile (9.35mm corner stock in SUS304 -> >= 3 radial passes!)
    let rough_passes_z1 = moves
        .iter()
        .filter(|m| {
            m.op_kind == "profile_outside"
                && m.kind == "linear"
                && m.z.is_some_and(|z| z >= -3.75 - 1e-4 && z < -0.5 - 1e-4)
        })
        .count();
    assert!(
        rough_passes_z1 >= 12,
        "Bug 6: expected multi-pass radial outer roughing in SUS304, got only {rough_passes_z1} moves on Z pass 1"
    );

    // Bug 10: Tangential G03 arc lead-in and lead-out on wear-compensated profile_outside
    assert!(
        moves.iter().any(|m| m.meta["arc_lead_in"].as_bool() == Some(true) && m.kind.starts_with("arc")),
        "Bug 10: expected tangential arc_lead_in move when `lead_in: arc(rad: 6mm)` is specified"
    );
    assert!(
        moves.iter().any(|m| m.meta["arc_lead_out"].as_bool() == Some(true) && m.kind.starts_with("arc")),
        "Bug 10: expected tangential arc_lead_out move when `lead_in: arc(rad: 6mm)` is specified"
    );
}

#[test]
fn wave2_validator_catches_all_sus304_shop_hazards() {
    let bad_src = r#"clearnc v1
program "SUS304_Hazards" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (125mm, 104mm, 16mm) }
tools {
  tool face_63  { pocket: 1, type: face_mill,     dia: 63mm,  flutes: 5, reach: 40mm, material: indexable_carbide, coolant_type: external }
  tool em_12    { pocket: 2, type: flat_end_mill, dia: 12mm,  flutes: 4, flute_len: 44mm, reach: 44mm, material: carbide, coolant_type: external, center_cutting: true }
  tool spot_10  { pocket: 5, type: spot_drill,    dia: 10mm,  angle: 90deg, material: hss_co, reach: 30mm }
  tool drill_60 { pocket: 3, type: twist_drill,   dia: 6.0mm, angle: 118deg, material: hss_co, coolant_type: external, max_depth: 40mm }
}
contour outer_profile { rect center: (0mm, 0mm), size: (114mm, 100mm), corner_rad: 10mm }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 7.5mm, jaw_top_z: -8.5mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }

  step "Thin Fast Face on Shallow Grip" {
    face_mill { tool: face_63, from_z: 0mm, to_z: -0.25mm, step_down: 0.25mm, step_over: 65%, speed: 760 rpm, feed: 500 mm/min, coolant: flood }
  }
  step "Deep Coupled Load + Long Stickout" {
    profile_outside { tool: em_12, contour: outer_profile, z_top: -0.5mm, z_bottom: -7.0mm, step_down: 12.6mm, leave_wall: 0.25mm, speed: 3000 rpm, feed: 720 mm/min, coolant: flood }
  }
  step "Oversized Spot + Burning HSS-Co Drill + Deep Peck" {
    spot_drill { tool: spot_10,  at: [(0mm, 35mm)], z_top: -0.5mm, depth: 3.0mm, speed: 1830 rpm, feed: 300 mm/min, coolant: flood }
    drill      { tool: drill_60, at: [(0mm, 35mm)], z_top: -0.5mm, depth: 12.5mm, peck: 12.7mm, speed: 3050 rpm, feed: 300 mm/min, coolant: flood }
  }
}
"#;
    let (rep, _) = validate_source(bad_src);
    for expected_rule in [
        "mill_surface_speed_too_high",
        "face_mill_min_doc_plowing",
        "mill_vise_shallow_grip_overhang",
        "mill_coupled_load_excessive",
        "mill_tool_stickout_excessive",
        "mill_drill_peck_too_deep",
        "spot_dia_exceeds_drill_dia",
        "spot_angle_sharper_than_drill",
    ] {
        assert!(
            rep.diagnostics.iter().any(|d| d.severity == Severity::Warning && d.rule == expected_rule),
            "Expected CNC-M14 warning rule '{expected_rule}', got:\n{}",
            rep.format_human()
        );
    }
}
