//! First-principles closed-loop physics regression suite for `MOCHA03_v2_Op1` (`SUS304`, `170 HB`)
//! on the `VM11` (`mitsubishi_m80` + `SJ-V15-01ZT` 3-zone spindle envelope):
//! 1. Original `spot_drill { tool: spot_6, depth: 3.0mm }` (`Ø6.0 × 120°`, `h_cone = 1.73mm`) is
//!    rejected with a blocking `CNC-M16` (`spot_drill_depth_exceeds_cone`) error before G-code runs.
//! 2. Forcing `pocket { step_down: 7.5mm, step_over: 15%, feed: 364mm/min }` on the `9.10 × 15.0 mm`
//!    `SUS304` slot with a single `Ø8.0` pilot hole triggers `CNC-SIM05` (`risk_tier: "high"`) AND
//!    `stress_utilization_pct > 200%` (plus `in_bue_zone = true` at 70% F/S override).
//! 3. With `spot_6` depth set to `Auto` (or `<= 1.2mm`) and `slot_8` on `Auto`
//!    (`pocket { boundary: base_slot_rl, entry: plunge, leave_wall: 0.12mm }`), ClearNC compiles with
//!    `0 errors, 0 high-risk, 0 collisions`, subdivides `ap <= 2.15mm` (`8–10` passes), applies zero
//!    bogus `1.40x` RCT boost, keeps `Vc >= 50 m/min`, and maintains `stress_utilization_pct <= 100%`.

use std::f64::consts::PI;

use clearnc::{
    compile_program_full,
    diagnostics::Severity,
    expander::EvalVal,
    validate_source_for_controller,
};

const MOCHA03_V2_OP1_BASE: &str = r#"clearnc v1

program "MOCHA03_v2_Op1_BaseA_127_G54" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
  author:   engineer
}

params {
  stock_x   = 92.0mm
  stock_y   = 114.0mm
  stock_h   = 128.0mm
  back_alw  = 2.00mm
  base_alw  = 1.00mm
  part_x    = 90.0mm
  part_y    = 114.0mm
  front_alw = stock_x - part_x - back_alw

  slot_w    = 9.10mm
  slot_d    = 15.0mm
  slot_len  = 15.0mm
  slot_y1   = -17.0mm
  slot_y2   = -97.0mm
  slot_x1   = stock_x - back_alw - 35.0mm
  slot_x2   = stock_x - back_alw - 75.0mm
  wall_alw  = 0.25mm

  fin_b_x     = stock_x / 2 - back_alw
  fin_front_x = fin_b_x - part_x
  fin_left_y  = stock_y / 2
  fin_right_y = -stock_y / 2
}

stock {
  form:         block
  size:         (stock_x, stock_y, stock_h)
  pre_machined: [front, rear]
}

tools {
  referenced: false
  tool face_63  { pocket: 1, type: face_mill,     dia: 63mm,  flutes: 5, reach: 45mm, holder_dia: 63mm, max_step_over: 60%, material: indexable_carbide }
  tool rough_12 { pocket: 2, type: flat_end_mill, dia: 12mm,  flutes: 4, flute_len: 35mm, reach: 50mm, shank_dia: 12mm, holder_dia: 40mm, center_cutting: true, comp_mode: wear, material: coated_carbide }
  tool slot_8   { pocket: 4, type: flat_end_mill, dia: 8mm,   flutes: 3, flute_len: 23mm, reach: 26mm, shank_dia: 8mm,  holder_dia: 36mm, center_cutting: true, comp_mode: wear, material: coated_carbide }
  tool spot_6   { pocket: 6, type: spot_drill,    dia: 6mm,   angle: 120deg, reach: 30mm, shank_dia: 10mm, holder_dia: 36mm, material: coated_carbide }
  tool drill_80 { pocket: 3, type: twist_drill,   dia: 8.0mm, angle: 118deg, max_depth: 35mm, reach: 42mm, shank_dia: 8.0mm, holder_dia: 36mm, depth_ref: full_dia, material: hss }
  tool csk_10   { pocket: 7, type: chamfer_mill,  dia: 10mm,  angle: 90deg, tip_rad: 0.0mm, reach: 32mm, shank_dia: 10mm, holder_dia: 36mm, material: coated_carbide }
}

safety {
  retract_z:     50mm
  clearance_z:   2.0mm
  cut_direction: climb
  optional_stop: true
}

contour base_a_outer {
  start (fin_b_x,            fin_left_y)
  line  (fin_b_x,            fin_right_y)
  line  (fin_front_x + 10mm, fin_right_y)
  arc   (fin_front_x,        fin_right_y + 10mm) rad: 10mm cw
  line  (fin_front_x,        fin_left_y - 10mm)
  arc   (fin_front_x + 10mm, fin_left_y)         rad: 10mm cw
  line  (fin_b_x,            fin_left_y)
}

points base_slot_pilots {
  (-stock_x / 2 + slot_x1, stock_y / 2 + slot_y1),
  (-stock_x / 2 + slot_x2, stock_y / 2 + slot_y1),
  (-stock_x / 2 + slot_x2, stock_y / 2 + slot_y2),
  (-stock_x / 2 + slot_x1, stock_y / 2 + slot_y2)
}

contour base_slot_rl { rect center: (-stock_x / 2 + slot_x1, stock_y / 2 + slot_y1), size: (slot_w, slot_len), corner_rad: slot_w / 2 }
contour base_slot_fl { rect center: (-stock_x / 2 + slot_x2, stock_y / 2 + slot_y1), size: (slot_w, slot_len), corner_rad: slot_w / 2 }
contour base_slot_fr { rect center: (-stock_x / 2 + slot_x2, stock_y / 2 + slot_y2), size: (slot_w, slot_len), corner_rad: slot_w / 2 }
contour base_slot_rr { rect center: (-stock_x / 2 + slot_x1, stock_y / 2 + slot_y2), size: (slot_w, slot_len), corner_rad: slot_w / 2 }

setup "Op 1 - Base Face A UP (90x114, Back B on Right +X, 4x Slot F)" (axis: +Z) {
  workholding {
    type:      vise
    jaw_top_z: -105.0mm
  }

  datum {
    work_offset: "G54"
    x_zero:      stock_left
    y_zero:      stock_rear
    z_zero:      finished_top_face
  }

  defaults { coolant: flood }

  step "Face 1.0mm off Base A (+1.00 -> Z0.00)" {
    defaults { tool: face_63, step_over: 60%, speed: 350 rpm, feed: 210 mm/min }
    face_mill { from_z: base_alw, to_z: 0mm, step_down: 0.2mm }
  }

  step "Profile Base A (90 x 114, 2x R10) to Z-17.0 (clears 15mm foot)" {
    defaults { tool: rough_12, z_top: 0mm, z_bottom: -17.0mm, step_down: 8.5mm }
    profile_outside { contour: base_a_outer, leave_wall: 1.1mm }
    profile_outside { contour: base_a_outer, leave_wall: wall_alw }
    profile_outside { contour: base_a_outer }
    check_tool      { mode: length_and_radius }
  }

  step "Spot & drill 4x Ø8.0mm Base A slot pilots (15mm deep)" {
    spot_drill { tool: spot_6,   at: base_slot_pilots, z_top: 0mm }
    drill      { tool: drill_80, at: base_slot_pilots, z_top: 0mm, depth: slot_d, depth_ref: full_dia, peck_mode: full_retract }
    check_tool { tool: drill_80, mode: breakage }
  }

  step "Mill 4x 9.10x15.0mm Slot F thru-slots (X=35 & 75mm from B, Y=-17 & -97)" {
    defaults { tool: slot_8, z_top: 0mm, z_bottom: -slot_d }
    pocket         { boundary: base_slot_rl, entry: plunge, leave_wall: 0.12mm }
    profile_inside { contour:  base_slot_rl }
    pocket         { boundary: base_slot_fl, entry: plunge, leave_wall: 0.12mm }
    profile_inside { contour:  base_slot_fl }
    pocket         { boundary: base_slot_fr, entry: plunge, leave_wall: 0.12mm }
    profile_inside { contour:  base_slot_fr }
    pocket         { boundary: base_slot_rr, entry: plunge, leave_wall: 0.12mm }
    profile_inside { contour:  base_slot_rr }
    check_tool     { mode: breakage }
  }

  step "Break Base A outer & slot sharp edges (0.3mm)" {
    defaults { tool: csk_10, z_face: 0mm, tip_offset: 0.5mm, size: 0.3mm }
    edge_break { contour: base_a_outer, side: outside }
    edge_break { contour: base_slot_rl, side: inside }
    edge_break { contour: base_slot_fl, side: inside }
    edge_break { contour: base_slot_fr, side: inside }
    edge_break { contour: base_slot_rr, side: inside }
  }
}
"#;

#[test]
fn mocha03_v2_op1_spot_drill_3mm_rejected_with_cnc_m16_before_gcode_emission() {
    let broken_src = if MOCHA03_V2_OP1_BASE.contains("depth: 3.0mm") {
        MOCHA03_V2_OP1_BASE.to_string()
    } else {
        MOCHA03_V2_OP1_BASE.replace(
            "spot_drill { tool: spot_6,   at: base_slot_pilots, z_top: 0mm }",
            "spot_drill { tool: spot_6,   at: base_slot_pilots, z_top: 0mm, depth: 3.0mm }",
        )
    };
    let res = compile_program_full(
        &broken_src,
        Some("mitsubishi_m80"),
        None,
        Some(1271),
        Some(false),
        Some("fast"),
    );

    assert!(
        !res.ok && res.gcode.is_none(),
        "MOCHA03_v2_Op1 with spot_6 depth=3.0mm (> h_cone=1.73mm) MUST be rejected before G-code emission!"
    );

    let m16 = res
        .validation
        .diagnostics
        .iter()
        .find(|d| {
            d.severity == Severity::Error
                && d.code == "CNC-M16"
                && d.rule == "spot_drill_depth_exceeds_cone"
        })
        .unwrap_or_else(|| {
            panic!(
                "Expected blocking CNC-M16 spot_drill_depth_exceeds_cone error, got:\n{}",
                res.validation.format_human()
            )
        });

    assert!(
        m16.message.contains("1.73mm") && m16.message.contains("3.00mm"),
        "Expected exact h_cone=1.73mm vs depth=3.00mm in message, got: {}",
        m16.message
    );
    let hint = m16.hint.as_deref().unwrap_or("");
    assert!(
        hint.contains("1.73mm") && hint.contains("1.52mm"),
        "Expected h_cone=1.73mm and recommended depth <= 1.52mm in hint, got: {hint}"
    );
}

#[test]
fn forced_false_hem_7_5mm_364f_on_narrow_sus304_slot_triggers_cnc_sim05_and_over_200pct_stress() {
    // Fix spot_6 depth to safe 0.88mm, then force the catastrophic open-loop HEM parameters
    // (`step_down: 7.5mm, step_over: 15%, feed: 364 mm/min`) on the 9.10 x 15.0 mm SUS304 slot.
    let forced_src = r#"clearnc v1
program "MOCHA03_Forced_False_HEM" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (92mm, 114mm, 40mm) }
tools {
  tool spot_6   { pocket: 6, type: spot_drill,    dia: 6mm,   angle: 120deg, reach: 30mm, shank_dia: 10mm, holder_dia: 36mm, material: coated_carbide }
  tool drill_80 { pocket: 3, type: twist_drill,   dia: 8.0mm, angle: 118deg, max_depth: 35mm, reach: 42mm, shank_dia: 8.0mm, holder_dia: 36mm, depth_ref: full_dia, material: hss }
  tool slot_8   { pocket: 4, type: flat_end_mill, dia: 8mm,   flutes: 3, flute_len: 23mm, reach: 26mm, shank_dia: 8mm, holder_dia: 36mm, center_cutting: true, comp_mode: wear, material: coated_carbide }
}
safety { retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }
contour base_slot_rl { rect center: (9.0mm, 40.0mm), size: (9.10mm, 15.0mm), corner_rad: 4.55mm }

setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -25.0mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  defaults { coolant: flood }

  step "Spot & drill single central Ø8.0 pilot" {
    spot_drill { tool: spot_6,   at: [(9.0mm, 40.0mm)], z_top: 0mm, depth: 0.88mm }
    drill      { tool: drill_80, at: [(9.0mm, 40.0mm)], z_top: 0mm, depth: 15.0mm, depth_ref: full_dia, peck_mode: full_retract }
  }

  step "Forced 7.5mm / 15% / F364 narrow SUS304 slot" {
    pocket {
      tool: slot_8
      boundary: base_slot_rl
      z_top: 0mm
      z_bottom: -15.0mm
      step_down: 7.5mm
      step_over: 15%
      speed: 2200 rpm
      feed: 364 mm/min
      entry: plunge
      leave_wall: 0.12mm
    }
  }
}
"#;

    let res = compile_program_full(
        forced_src,
        Some("mitsubishi_m80"),
        None,
        Some(1272),
        Some(false),
        Some("standard"),
    );

    let sim05 = res
        .validation
        .diagnostics
        .iter()
        .find(|d| d.code == "CNC-SIM05")
        .unwrap_or_else(|| {
            panic!(
                "Forced low-ae HEM on narrow 9.10x15.0mm slot with single Ø8.0 pilot MUST trigger CNC-SIM05! Diagnostics:\n{}",
                res.validation.format_human()
            )
        });
    assert_eq!(
        sim05.risk_tier.as_deref(),
        Some("high"),
        "CNC-SIM05 must carry risk_tier == 'high', got {:?}",
        sim05.risk_tier
    );

    let health = res.process_health.as_ref().expect("process_health");
    let pocket_h = health
        .ops
        .iter()
        .find(|o| o.op_kind == "pocket" && o.tool_name == "slot_8")
        .expect("slot_8 pocket ProcessHealthOp");

    let stress_pct = pocket_h
        .stress_utilization_pct
        .expect("stress_utilization_pct populated");
    let stress_mpa = pocket_h
        .von_mises_stress_mpa
        .expect("von_mises_stress_mpa populated");
    let peak_force = pocket_h.peak_force_n.expect("peak_force_n populated");

    assert!(
        stress_pct > 200.0,
        "Expected stress_utilization_pct > 200% on forced 7.5mm/F364 full-slot breakout, got {stress_pct:.1}% ({stress_mpa:.1} MPa)"
    );
    assert!(
        stress_mpa > 2500.0 && peak_force > 1000.0,
        "Expected high von Mises stress (>2500 MPa) and peak force (>1000 N), got {stress_mpa:.1} MPa / {peak_force:.1} N"
    );
    assert_eq!(
        pocket_h.overall_status, "risk",
        "Process health must flag overall_status == 'risk' when stress_utilization_pct > 200%"
    );

    // Also verify Slot 2 operator override (70% F + 70% S -> S1540, F255) flags in_bue_zone = true!
    let bue_src = forced_src
        .replace("speed: 2200 rpm", "speed: 1540 rpm")
        .replace("feed: 364 mm/min", "feed: 255 mm/min");
    let bue_res = compile_program_full(
        &bue_src,
        Some("mitsubishi_m80"),
        None,
        Some(1273),
        Some(false),
        Some("fast"),
    );
    let bue_pocket = bue_res
        .process_health
        .as_ref()
        .unwrap()
        .ops
        .iter()
        .find(|o| o.op_kind == "pocket" && o.tool_name == "slot_8")
        .unwrap();
    assert!(
        bue_pocket.in_bue_zone,
        "70% spindle override (S1540 -> Vc=38.7 m/min < 45 m/min) must flag in_bue_zone = true"
    );
    assert!(
        bue_pocket.stress_utilization_pct.unwrap_or(0.0) > stress_pct,
        "BUE cold-welding amplification at 70% F/S must push stress even higher than 100% F/S"
    );
}

#[test]
fn mocha03_v2_op1_auto_spot_and_auto_slot8_compile_clean_with_safe_subdivided_passes_and_zero_bogus_rct() {
    // Take MOCHA03_v2_Op1, switch `spot_6` depth from `3.0mm` to `Auto` (omitted), and let `slot_8`
    // run on `Auto` (both with step default `speed: 2200 rpm` and with 100% Auto speed).
    let auto_full = MOCHA03_V2_OP1_BASE
        .replace(
            "spot_drill { tool: spot_6,   at: base_slot_pilots, z_top: 0mm, depth: 3.0mm }",
            "spot_drill { tool: spot_6,   at: base_slot_pilots, z_top: 0mm }",
        )
        .replace(
            "defaults { tool: slot_8, z_top: 0mm, z_bottom: -slot_d, speed: 2200 rpm }",
            "defaults { tool: slot_8, z_top: 0mm, z_bottom: -slot_d }",
        );
    let auto_with_step_rpm = auto_full.replace(
        "defaults { tool: slot_8, z_top: 0mm, z_bottom: -slot_d }",
        "defaults { tool: slot_8, z_top: 0mm, z_bottom: -slot_d, speed: 2200 rpm }",
    );

    for (label, src) in [
        ("MOCHA03_Auto_StepS2200", &auto_with_step_rpm),
        ("MOCHA03_Full_Auto", &auto_full),
    ] {
        let res = compile_program_full(
            src,
            Some("mitsubishi_m80"),
            None,
            Some(1274),
            Some(false),
            Some("standard"),
        );

        assert!(
            res.ok && res.validation.error_count() == 0,
            "{label}: expected 0 compilation errors, got:\n{}",
            res.validation.format_human()
        );

        let high_risk: Vec<_> = res
            .validation
            .diagnostics
            .iter()
            .filter(|d| d.risk_tier.as_deref() == Some("high"))
            .collect();
        assert!(
            high_risk.is_empty(),
            "{label}: expected 0 high-risk warnings (including 0 CNC-SIM05), got: {high_risk:#?}"
        );

        let sim = res.simulation.as_ref().expect("simulation");
        assert_eq!(
            sim.collision_count, 0,
            "{label}: expected 0 simulation collisions"
        );
        let gv = res.gcode_verification.as_ref().expect("gcode_verification");
        assert!(
            gv.ok && gv.sim_collisions_total == 0 && gv.part_gouges_total == 0,
            "{label}: post-G-code verification failed: {:?}",
            gv.issues
        );

        // Check expanded program auto-derived spot_6 depth & feed and slot_8 step_down, speed, feed
        let (_, exp_opt) = validate_source_for_controller(src, Some("mitsubishi_m80"));
        let exp = exp_opt.expect("expanded program");

        let spot_op = exp.setups[0]
            .steps
            .iter()
            .flat_map(|s| &s.ops)
            .find(|o| o.kind == "spot_drill")
            .expect("spot_drill op");
        let spot_dep = spot_op
            .fields
            .get("depth")
            .and_then(EvalVal::as_qty)
            .expect("auto spot depth")
            .value;
        assert!(
            spot_dep >= 0.70 && spot_dep <= 1.20,
            "{label}: Auto spot_6 depth for Ø8.0 drill must be a safe web-relief dimple (~0.88mm <= 1.20mm), got {spot_dep:.2}mm"
        );
        let spot_rpm = spot_op.fields.get("speed").and_then(EvalVal::as_qty).unwrap().value;
        let spot_feed = spot_op.fields.get("feed").and_then(EvalVal::as_qty).unwrap().value;
        let spot_fpr = spot_feed / spot_rpm;
        assert!(
            spot_fpr <= 0.058,
            "{label}: carbide spot_drill fpr in SUS304 must be derated (~0.55x twist-drill fpr, <= 0.058 mm/rev), got {spot_fpr:.4} mm/rev"
        );

        let pocket_op = exp.setups[0]
            .steps
            .iter()
            .flat_map(|s| &s.ops)
            .find(|o| o.kind == "pocket")
            .expect("slot_8 pocket op");
        let ap_mm = pocket_op
            .fields
            .get("step_down")
            .and_then(EvalVal::as_qty)
            .expect("auto step_down")
            .value;
        let passes = (15.0 / ap_mm).ceil() as u32;
        assert!(
            ap_mm <= 2.15 && (8..=10).contains(&passes),
            "{label}: expected ap <= 2.15 mm (8–10 passes of 15.0mm), got ap={ap_mm:.2}mm ({passes} passes)"
        );

        let rpm = pocket_op.fields.get("speed").and_then(EvalVal::as_qty).unwrap().value;
        let vc = PI * 8.0 * rpm / 1000.0;
        assert!(
            vc >= 50.0,
            "{label}: expected Vc >= 50 m/min comfortably above 45 m/min SUS304 BUE floor, got Vc={vc:.2} m/min (S{rpm:.0})"
        );

        let nom_feed = pocket_op.fields.get("feed").and_then(EvalVal::as_qty).unwrap().value;
        assert!(
            (175.0..=245.0).contains(&nom_feed),
            "{label}: expected unboosted safe slotting feed ~180–235 mm/min (NEVER 364.1), got F{nom_feed:.1}"
        );

        // Verify motion plan cutting moves for slot_8 pocket have NO bogus 1.40x RCT boost!
        let plan = res.motion_plan.as_ref().expect("motion_plan");
        let max_pocket_cut_feed = plan.setups[0]
            .moves
            .iter()
            .filter(|m| {
                m.op_kind == "pocket"
                    && matches!(m.kind.as_str(), "linear" | "arc_cw" | "arc_ccw")
                    && m.meta.get("micro_lift").and_then(|v| v.as_bool()) != Some(true)
                    && m.meta.get("micro_lift_reentry").and_then(|v| v.as_bool()) != Some(true)
                    && m.z.is_none_or(|z| z < -0.05)
            })
            .filter_map(|m| m.feed)
            .fold(0.0_f64, f64::max);
        assert!(
            max_pocket_cut_feed <= nom_feed + 1.0 && max_pocket_cut_feed < 260.0,
            "{label}: motion-plan cutting feed ({max_pocket_cut_feed:.1} mm/min) must have zero bogus 1.40x RCT boost over nominal F{nom_feed:.1}!"
        );

        // Verify ProcessHealthOp core stress <= 100% and !in_bue_zone across all 4 Slot F pockets
        let health = res.process_health.as_ref().expect("process_health");
        let slot_pockets: Vec<_> = health
            .ops
            .iter()
            .filter(|o| o.op_kind == "pocket" && o.tool_name == "slot_8")
            .collect();
        assert_eq!(slot_pockets.len(), 4, "{label}: expected 4 Slot F pocket ops");
        for ph_op in slot_pockets {
            let spct = ph_op.stress_utilization_pct.expect("stress_utilization_pct");
            assert!(
                spct > 25.0 && spct <= 100.0,
                "{label}: expected stress_utilization_pct <= 100%, got {spct:.1}% ({:?} MPa)",
                ph_op.von_mises_stress_mpa
            );
            assert!(!ph_op.in_bue_zone, "{label}: must not operate in BUE zone");
            assert_ne!(
                ph_op.overall_status, "risk",
                "{label}: auto-derived slot_8 pocket must never be risk: {}",
                ph_op.summary_note
            );
        }
    }
}

#[test]
fn flood_only_machine_never_auto_assigns_through_spindle_coolant() {
    let src = r#"clearnc v1
program "Flood_Only_VM11_TSC_Guard" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (100mm, 80mm, 30mm) }
tools {
  tool em_tsc { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 4, flute_len: 22mm, reach: 28mm, center_cutting: true, coolant_type: through_spindle, material: coated_carbide }
}
contour pkt { rect center: (0mm, 0mm), size: (40mm, 30mm), corner_rad: 6mm }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -20mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "Pocket on flood-only VM11" {
    pocket { tool: em_tsc, boundary: pkt, z_top: 0mm, z_bottom: -10mm }
  }
}
"#;

    let (rep, exp_opt) = validate_source_for_controller(src, Some("mitsubishi_m80"));
    assert!(rep.ok(), "unexpected errors:\n{}", rep.format_human());
    let exp = exp_opt.unwrap();
    let op = &exp.setups[0].steps[0].ops[0];
    assert_eq!(
        op.fields.get("coolant").and_then(EvalVal::as_str),
        Some("flood"),
        "Flood-only mitsubishi_m80 (VM11) must NEVER auto-assign through_spindle coolant!"
    );
}

#[test]
fn mocha03_em6_short_slot_auto_uses_trochoidal_peel_zero_sim05_and_under_85pct_stress() {
    let src = r#"clearnc v1
program "MOCHA03_EM6_ShortSlot_Auto" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (92mm, 114mm, 127mm), pre_machined: [top, left, front, rear] }
tools {
  referenced: false
  tool spot_6   { pocket: 6, type: spot_drill,    dia: 6mm,  flutes: 2, angle: 90deg,  reach: 30mm, shank_dia: 6mm,  holder_dia: 32mm, material: coated_carbide }
  tool drill_80 { pocket: 3, type: twist_drill,   dia: 8mm,  angle: 118deg, max_depth: 35mm, reach: 42mm, shank_dia: 8mm, holder_dia: 36mm, depth_ref: full_dia, material: hss }
  tool em_6     { pocket: 5, type: flat_end_mill, dia: 6mm,  flutes: 3, flute_len: 22mm, reach: 26mm, shank_dia: 6mm, holder_dia: 32mm, center_cutting: true, comp_mode: wear, material: coated_carbide }
}
safety { retract_z: 50mm, clearance_z: 2mm, cut_direction: climb }
points p1 { (9mm, 40mm) }
contour slot_f { rect center: (9mm, 40mm), size: (9.10mm, 15.0mm), corner_rad: 4.55mm }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -105mm }
  datum { work_offset: "G54", x_zero: stock_left, y_zero: stock_rear, z_zero: finished_top_face }
  defaults { coolant: flood }
  step "Spot, drill, mill short slot F with Ø6mm em_6 Auto" {
    spot_drill     { tool: spot_6,   at: p1, z_top: 0mm }
    drill          { tool: drill_80, at: p1, z_top: 0mm, depth: 15mm, depth_ref: full_dia, peck_mode: full_retract }
    pocket         { tool: em_6, boundary: slot_f, z_top: 0mm, z_bottom: -15mm, entry: plunge, leave_wall: 0.12mm }
    profile_inside { tool: em_6, contour:  slot_f, z_top: 0mm, z_bottom: -15mm }
  }
}
"#;
    let res = compile_program_full(
        src,
        Some("mitsubishi_m80"),
        None,
        Some(1274),
        Some(false),
        Some("standard"),
    );
    assert!(res.ok, "Expected clean compile:\n{:?}", res.validation.diagnostics);
    let sim05: Vec<_> = res
        .validation
        .diagnostics
        .iter()
        .filter(|d| d.code == "CNC-SIM05")
        .collect();
    assert!(
        sim05.is_empty(),
        "Short 9.10x15.0mm slot with Ø6mm em_6 Auto must use true trochoidal peel with ZERO CNC-SIM05 spikes, got: {sim05:?}"
    );
    let ph = res.process_health.expect("process_health");
    let pkt = ph
        .ops
        .iter()
        .find(|o| o.op_kind == "pocket" && o.tool_name == "em_6")
        .expect("em_6 pocket health");
    let spct = pkt.stress_utilization_pct.expect("stress_utilization_pct");
    assert!(
        spct <= 85.0,
        "em_6 Auto in SUS304 must stay <= 85% of allowable stress, got {spct:.1}%"
    );
    assert!(!pkt.in_bue_zone, "em_6 must not operate in BUE zone");
}

#[test]
fn spot_drill_90deg_full_cone_depth_3mm_triggers_near_full_cone_warning() {
    let src = r#"clearnc v1
program "Spot90_FullCone_Guard" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (100mm, 80mm, 30mm) }
tools {
  tool spot_6 { pocket: 6, type: spot_drill, dia: 6mm, flutes: 2, angle: 90deg, reach: 30mm, shank_dia: 6mm, holder_dia: 32mm, material: coated_carbide }
}
points pts { (0mm, 0mm) }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -20mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "Spot 3.0mm deep on Ø6x90deg (100% of h_cone=3.00mm)" {
    spot_drill { tool: spot_6, at: pts, z_top: 0mm, depth: 3.0mm }
  }
}
"#;
    let (rep, _) = validate_source_for_controller(src, Some("mitsubishi_m80"));
    assert!(
        rep.diagnostics.iter().any(|d| d.code == "CNC-M16" && d.rule == "spot_drill_near_full_cone"),
        "Expected CNC-M16 spot_drill_near_full_cone warning for depth=3.0mm on Ø6x90deg, got:\n{}",
        rep.format_human()
    );
}

#[test]
fn process_health_emits_validated_override_envelope_for_sus304_and_tap() {
    let src = r#"clearnc v1
program "Override_Envelope_Check" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (100mm, 100mm, 40mm), pre_machined: [top, left, front, rear] }
tools {
  referenced: false
  tool em_6   { pocket: 5, type: flat_end_mill, dia: 6mm,  flutes: 3, flute_len: 22mm, reach: 26mm, shank_dia: 6mm, holder_dia: 32mm, center_cutting: true, comp_mode: wear, material: coated_carbide }
  tool spot_6 { pocket: 6, type: spot_drill,    dia: 6mm,  flutes: 2, angle: 90deg, reach: 30mm, shank_dia: 6mm, holder_dia: 32mm, material: coated_carbide }
  tool tap_m8 { pocket: 8, type: tap,           dia: 8mm,  spec: "M8x1.25", reach: 35mm, material: hss }
}
safety { retract_z: 50mm, clearance_z: 2mm, cut_direction: climb }
contour slot_f { rect center: (0mm, 0mm), size: (9.10mm, 15.0mm), corner_rad: 4.55mm }
points tap_pt { (25mm, 25mm) }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -30mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  defaults { coolant: flood }
  step "Slot F with Ø6mm em_6" {
    pocket { tool: em_6, boundary: slot_f, z_top: 0mm, z_bottom: -15mm, entry: helix, step_over: 10%, step_down: 2.5mm, feed: 200 mm/min, leave_wall: 0.12mm }
  }
  step "Spot Ø6x90deg in SUS304" {
    spot_drill { tool: spot_6, at: tap_pt, z_top: 0mm }
  }
  step "Tap M8x1.25" {
    tap { tool: tap_m8, at: tap_pt, z_top: 0mm, depth: 12mm }
  }
}
"#;
    let res = compile_program_full(src, Some("mitsubishi_m80"), None, Some(1275), Some(false), Some("fast"));
    let ph = res.process_health.expect("process_health");
    let em_op = ph.ops.iter().find(|o| o.tool_name == "em_6").expect("em_6 op");
    let ov = em_op.override_envelope.as_ref().expect("em_6 override_envelope");
    assert!(!ov.locked_100);
    assert_eq!(ov.rapid_prove_out_pct, 25);
    assert!(ov.forbid_joint_spindle_drop, "SUS304 carbide must forbid joint Feed+Spindle drop");
    assert!(ov.bue_floor_vc_m_min.unwrap_or(0.0) >= 40.0, "SUS304 carbide BUE floor must be populated");
    assert!(ov.spindle_min_pct >= 65 && ov.spindle_min_pct <= 95, "spindle_min_pct={}", ov.spindle_min_pct);
    assert!(ov.feed_min_pct >= 50 && ov.feed_min_pct < 100, "feed_min_pct={}", ov.feed_min_pct);
    assert!(ov.feed_max_pct >= 100 && ov.feed_max_pct <= 150, "feed_max_pct={}", ov.feed_max_pct);
    assert_eq!(ov.spindle_safer_pct, 100);
    assert!(ov.do_not_do.contains("BUE"), "do_not_do must warn about BUE: {}", ov.do_not_do);

    let spot_op = ph.ops.iter().find(|o| o.tool_name == "spot_6").expect("spot_6 op");
    let spot_ov = spot_op.override_envelope.as_ref().expect("spot_6 override_envelope");
    assert!(!spot_ov.locked_100);
    assert!(
        spot_ov.bue_floor_vc_m_min.is_none(),
        "spot_drill must NOT apply peripheral-milling 45 m/min BUE floor (would flag Auto Vc 35.2 as DANGER)"
    );
    assert!(spot_ov.spindle_min_pct < 100, "spot_drill spindle_min_pct should allow safe margin, got {}", spot_ov.spindle_min_pct);
    assert!(spot_ov.do_not_do.contains("spot cone"), "spot_drill should use cone-tip do_not_do: {}", spot_ov.do_not_do);

    let tap_op = ph.ops.iter().find(|o| o.tool_name == "tap_m8").expect("tap_m8 op");
    let tap_ov = tap_op.override_envelope.as_ref().expect("tap override_envelope");
    assert!(tap_ov.locked_100, "tap must be locked at 100%");
    assert_eq!((tap_ov.feed_min_pct, tap_ov.feed_max_pct), (100, 100));
    assert_eq!((tap_ov.spindle_min_pct, tap_ov.spindle_max_pct), (100, 100));
}
