//! Phase 2: Mill-Turn Tool & Workpiece Referencing integration test suite.
//!
//! Covers:
//! 1. Explicit tool `mounting` (`static_main`, `static_sub`, `axial`, `radial`, `sub_axial`, `b_axis`,
//!    plus backward-compatible `inverted`/`upright`) & `CNC-MT15` missing `gauge_len` warning on `b_axis`.
//! 2. `sub_spindle_offset` dual-spindle B-axis turning: automatic `B180.` flip, secondary offset register
//!    (`T0112` Mazak, `T120112` Okuma, `D2` Siemens), and mirrored tip orientation.
//! 3. `part_transfer` referencing: `sub_work_offset`, `c_phase_sync` (`auto` ON with Op 2 milling vs
//!    `auto` OFF with concentric back-turning, plus forced `true`/`false`), and `seat_mode: shoulder_seat`.
//! 4. `locate_datum` C-axis flat/cross-hole clocking + post-transfer sub-spindle Z-face probing in both
//!    `probe` and `manual` modes across Mazak/Fanuc (`G65 P9811`/`P9822`), Okuma (`CALL OO10`/`OO18`),
//!    and Siemens (`CYCLE978`/`CYCLE998`), plus `datum { c_zero: ... }`.
//! 5. `bar_stop` and pre-transfer `check_tool` breakage checks across controllers (`probe` & `manual`).
//! 6. Phase 1 turning referencing propagated into `mill_turn`: `ref_edge` on `groove`, `part_off`, and
//!    `part_transfer`'s `part_off_tool`; `depth_ref` on centerline & live-tool `drill`; `comp_mode` on
//!    `turn_finish`/`bore_finish` (with educational error for `wear`) and `profile_outside`/`profile_inside`.
//! 7. Operator Mill-Turn Referencing Contract header on Phase 2 programs & 0 header impact on legacy programs.

use clearnc::compiler_mill3::PickupMode;
use clearnc::compiler_millturn::compile_millturn_with_options;
use clearnc::expander::expand_program;
use clearnc::machines::{
    CertificationTier, ControllerDialect, CustomMachineHooks, HeadstockSide, MachineKinematics,
    MachineOptions, MachineProfile, RigidTapStyle, SafeHomeStyle, ToolMounting, TurretPosition,
};
use clearnc::post_millturn::post_millturn_for_machine;
use clearnc::{compile_program_with_pickup_mode, parse, CompiledGcode};

fn flatten_gcode(gc: &CompiledGcode) -> String {
    match gc {
        CompiledGcode::Single(s) => s.clone(),
        CompiledGcode::Setups(map) => map.values().cloned().collect::<Vec<_>>().join("\n"),
    }
}

fn siemens_millturn_profile() -> MachineProfile {
    MachineProfile {
        id: "dmg_ctx_beta_1250_tc_840d".into(),
        name: "DMG MORI CTX beta 1250 TC (SINUMERIK 840D sl)".into(),
        manufacturer: "DMG MORI".into(),
        model: "CTX beta 1250 TC".into(),
        controller_display: "Siemens SINUMERIK 840D sl".into(),
        flavor: "mill_turn".into(),
        default: false,
        dialect: ControllerDialect::Siemens840d,
        file_extension: ".mpf".into(),
        certification: CertificationTier::SpecVerified,
        certification_label: CertificationTier::SpecVerified.label().into(),
        summary: "Test Siemens 840D mill-turn profile.".into(),
        kinematics: MachineKinematics {
            archetype: "integrex_mill_turn_bc".into(),
            x_travel_mm: 550.0,
            y_travel_mm: 200.0,
            z_travel_mm: 1300.0,
            a_limits_deg: None,
            b_limits_deg: Some([-30.0, 210.0]),
            c_limits_deg: Some([-360.0, 360.0]),
            max_spindle_rpm: 12000,
            taper: "HSK-A63".into(),
            has_sub_spindle: true,
            clearance_sphere_rad_mm: Some(150.0),
            tool_capacity: Some(48),
            chuck_size_mm: Some(254.0),
            rapid_xyz_m_min: None,
        },
        options: MachineOptions {
            emit_g52_reset: false,
            prestage_next_tool: false,
            smoothing_on: None,
            smoothing_off: None,
            tsc_on_mcode: Some("M07".into()),
            tsc_off_mcode: Some("M09".into()),
            rigid_tap_style: RigidTapStyle::SiemensCycle84,
            rotary_unclamp_mcode: None,
            rotary_clamp_mcode: None,
            c_axis_unclamp_mcode: None,
            c_axis_clamp_mcode: None,
            work_plane_code: Some("CYCLE800".into()),
            rtcp_code: Some("TRAORI".into()),
            header_controller_label: Some("DMG MORI CTX BETA 1250 TC SINUMERIK 840D".into()),
            emit_siemens_native_cycles: true,
            remap_rotary_to_limits: false,
            safe_home_style: SafeHomeStyle::SiemensSupaZ0,
            use_concurrent_atc: false,
            headstock_side: HeadstockSide::Left,
            turret_position: TurretPosition::RearSlant,
            default_tool_mounting: ToolMounting::Inverted,
            ..MachineOptions::default()
        },
        hooks: CustomMachineHooks::default(),
    }
}

fn post_siemens(src: &str, mode: PickupMode) -> String {
    let ast = parse(src).expect("parse siemens test program");
    let mut rep = clearnc::diagnostics::ValidationReport::default();
    let exp = expand_program(&ast, &mut rep);
    assert!(rep.ok(), "expand errors: {:?}", rep.diagnostics);
    let plan = compile_millturn_with_options(&exp, mode);
    let machine = siemens_millturn_profile();
    let (map, _) = post_millturn_for_machine(&plan, &machine, &machine.id, None, 6001);
    map.values().cloned().collect::<Vec<_>>().join("\n")
}

fn compile_mt(src: &str, ctrl: &str, pickup_mode: Option<&str>) -> clearnc::CompileResult {
    compile_program_with_pickup_mode(
        src,
        Some(ctrl),
        None,
        None,
        Some(false),
        Some("standard"),
        Some(pickup_mode == Some("probe")),
        pickup_mode,
    )
}

#[test]
fn b_axis_tool_mounting_gauge_len_warning_and_sub_spindle_offset_flip() {
    // 1. B-axis tool WITHOUT gauge_len on a tilted work_plane emits CNC-MT15 warning
    let src_warn = r#"
clearnc v1
program "MT_BAxis_Warn" {
  flavor:   mill_turn
  units:    metric
  material: "4140 Alloy Steel"
}
machine {
  kinematics:      integrex_mill_turn_bc
  b_limits:        -30deg..210deg
  c_limits:        -360deg..360deg
  has_sub_spindle: true
}
stock { form: round_bar, dia: 50mm, stick_out: 100mm }
tools {
  tool od_b   { type: od_turn, insert: "DNMG150404", nose_rad: 0.4mm, hand: right, mounting: b_axis, sub_spindle_offset: 12, gauge_len: 145mm }
  tool cutoff { type: part_off, width: 3mm, max_dia: 60mm, mounting: static_main }
  tool em10   { type: flat_end_mill, dia: 10mm, flutes: 4, flute_len: 20mm, reach: 35mm, mounting: b_axis, center_cutting: true }
}
contour flat_c0 {
  rect center: (0mm, 0mm), size: (12mm, 24mm), corner_rad: 2mm
}
setup "Op1 + Op2 Dual-Spindle B-Axis" {
  workholding { main_chuck: hard_3jaw, grip_len: 25mm, jaw_face_z: -90mm, sub_spindle: true, sub_jaw_face_z: 120mm }
  datum { work_offset: G54, c_zero: arbitrary }
  safety { safe_index: (dia 150mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, retract_z: 25mm, max_spindle: 3000 rpm, jaw_margin: 3mm }

  step "Front Face" {
    face { tool: od_b, from_z: 1mm, to_z: 0mm, doc: 1mm, speed: 200 m/min, feed: 0.2 mm/rev, coolant: flood }
  }
  step "Radial Flat" {
    work_plane "Flat_C0" (tilt_b: 90deg, rotate_c: 0deg, origin: (25mm, 0mm, -35mm)) {
      pocket { tool: em10, boundary: flat_c0, z_top: 0mm, z_bottom: -2mm, step_down: 2mm, step_over: 60%, speed: 4000 rpm, feed: 600 mm/min, coolant: flood }
    }
  }
  step "Transfer" {
    part_transfer { sub_grip_len: 20mm, sync_rpm: 800 rpm, part_off_tool: cutoff, at_z: -70mm, speed: 110 m/min, feed: 0.08 mm/rev, coolant: flood }
  }
  step "Back Face With Same B-Axis Tool" {
    back_face { tool: od_b, from_z: -70mm, to_z: -69mm, doc: 1mm, speed: 200 m/min, feed: 0.14 mm/rev, coolant: flood }
  }
}
"#;

    // Mazak INTEGREX: compiles cleanly with CNC-MT15 warning on em10 (missing gauge_len),
    // emits T0112 secondary offset + G00 B180. flip on sub-spindle, and Referencing Contract header!
    let res_mazak = compile_mt(src_warn, "mazak_integrex_i200st", Some("manual"));
    assert!(
        res_mazak.ok,
        "Mazak compile failed:\nval={:?}\nver={:?}",
        res_mazak.validation.diagnostics,
        res_mazak.gcode_verification
    );
    assert!(
        res_mazak.validation.diagnostics.iter().any(|d| d.code == "CNC-MT15" && d.rule == "millturn_b_axis_missing_gauge_len"),
        "Expected CNC-MT15 warning for b_axis tool without gauge_len, got: {:?}",
        res_mazak.validation.diagnostics
    );
    let nc_mazak = flatten_gcode(res_mazak.gcode.as_ref().unwrap());
    assert!(nc_mazak.contains("T0101 (OD_B)"), "Expected main-spindle primary offset T0101:\n{nc_mazak}");
    assert!(nc_mazak.contains("T0112 (OD_B SUB-SPINDLE OFFSET)"), "Expected sub-spindle secondary offset T0112:\n{nc_mazak}");
    assert!(nc_mazak.contains("G00 B180. (B-AXIS SUB-SPINDLE FLIP)"), "Expected B180 flip on sub-spindle:\n{nc_mazak}");
    assert!(nc_mazak.contains("MILL-TURN REFERENCING CONTRACT"), "Expected referencing summary header:\n{nc_mazak}");
    assert!(nc_mazak.contains("MOUNT=B_AXIS") && nc_mazak.contains("GAUGE=145.0MM") && nc_mazak.contains("SUB_OFF=12"), "Expected B-axis tool contract in header:\n{nc_mazak}");

    // Check mirrored tip orientation on sub-spindle tool_change move in MotionPlan
    let plan = res_mazak.motion_plan.as_ref().unwrap();
    let sub_tc = plan.setups[0]
        .moves
        .iter()
        .find(|m| m.kind == "tool_change" && m.meta["spindle"].as_str() == Some("sub") && m.tool_name.as_deref() == Some("od_b"))
        .expect("sub-spindle od_b tool_change");
    assert_eq!(sub_tc.meta["mirrored_for_sub"].as_bool(), Some(true));
    assert_eq!(sub_tc.meta["eff_tip_direction"].as_i64(), Some(4), "Right-hand Tip 3 must mirror to Tip 4 on sub-spindle");

    // Okuma MULTUS: compiles & verifies cleanly with 6-digit secondary offset T120112 + G00 B180.
    let res_okuma = compile_mt(src_warn, "okuma_multus_u3000", Some("manual"));
    assert!(
        res_okuma.ok,
        "Okuma compile failed:\nval={:?}\nver={:?}",
        res_okuma.validation.diagnostics,
        res_okuma.gcode_verification
    );
    let nc_okuma = flatten_gcode(res_okuma.gcode.as_ref().unwrap());
    assert!(nc_okuma.contains("T120112 (OD_B SUB-SPINDLE OFFSET)"), "Expected Okuma secondary offset T120112:\n{nc_okuma}");
    assert!(nc_okuma.contains("G00 B180. (B-AXIS SUB-SPINDLE FLIP)"), "Expected Okuma B180 flip:\n{nc_okuma}");

    // Siemens 840D: emits D2 / D12 secondary offset edge + G00 B180.
    let src_siemens = src_warn.replace("sub_spindle_offset: 12", "sub_spindle_offset: 2");
    let nc_siemens = post_siemens(&src_siemens, PickupMode::Manual);
    assert!(nc_siemens.contains("\nD2\n"), "Expected Siemens secondary offset D2:\n{nc_siemens}");
    assert!(nc_siemens.contains("G00 B180. ; B-AXIS SUB-SPINDLE FLIP"), "Expected Siemens B180 flip:\n{nc_siemens}");
    assert!(nc_siemens.contains("SUB_OFF=D2"), "Expected Siemens header SUB_OFF=D2:\n{nc_siemens}");

    // Adding gauge_len to em10 clears CNC-MT15 warning!
    let src_clean = src_warn.replace("mounting: b_axis, center_cutting: true", "mounting: b_axis, gauge_len: 120mm, center_cutting: true");
    let res_clean = compile_mt(&src_clean, "mazak_integrex_i200st", Some("manual"));
    assert!(res_clean.ok);
    assert!(
        !res_clean.validation.diagnostics.iter().any(|d| d.code == "CNC-MT15"),
        "CNC-MT15 should clear when gauge_len is declared: {:?}",
        res_clean.validation.diagnostics
    );

    // Invalid mounting is rejected cleanly
    let src_bad_mount = src_clean.replace("mounting: static_main", "mounting: sideways");
    let res_bad = compile_mt(&src_bad_mount, "mazak_integrex_i200st", Some("manual"));
    assert!(!res_bad.ok);
    assert!(res_bad.validation.diagnostics.iter().any(|d| d.rule == "invalid_tool_mounting"));
}

#[test]
fn part_transfer_sub_work_offset_c_phase_sync_auto_and_shoulder_seat() {
    let base_src = |op2_extra: &str, seat_mode: &str| {
        format!(
            r#"
clearnc v1
program "MT_Transfer_Policy" {{
  flavor:   mill_turn
  units:    metric
  material: "4140 Alloy Steel"
}}
machine {{
  kinematics:      integrex_mill_turn_bc
  b_limits:        -30deg..210deg
  c_limits:        -360deg..360deg
  has_sub_spindle: true
}}
stock {{ form: round_bar, dia: 50mm, stick_out: 100mm }}
tools {{
  tool od_fin {{ type: od_turn, insert: "DNMG150404", nose_rad: 0.4mm, hand: right, mounting: static_main }}
  tool cutoff {{ type: part_off, width: 3mm, max_dia: 60mm, mounting: static_main }}
  tool em8    {{ type: flat_end_mill, dia: 8mm, flutes: 4, flute_len: 18mm, reach: 30mm, mounting: sub_axial, center_cutting: true }}
}}
contour rear_flat {{
  rect center: (0mm, 0mm), size: (10mm, 20mm), corner_rad: 1.5mm
}}
setup "Transfer Policy Test" {{
  workholding {{ main_chuck: hard_3jaw, grip_len: 25mm, jaw_face_z: -90mm, sub_spindle: true, sub_jaw_face_z: 120mm }}
  datum {{ work_offset: G54, c_zero: keyway }}
  safety {{ safe_index: (dia 150mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, retract_z: 25mm, max_spindle: 3000 rpm, jaw_margin: 3mm }}

  step "Face" {{
    face {{ tool: od_fin, from_z: 1mm, to_z: 0mm, doc: 1mm, speed: 200 m/min, feed: 0.18 mm/rev, coolant: flood }}
  }}
  step "Transfer" {{
    part_transfer {{
      sub_grip_len:    20mm
      sync_rpm:        800 rpm
      part_off_tool:   cutoff
      at_z:            -70mm
      sub_work_offset: "G56"
      c_phase_sync:    auto
      seat_mode:       {seat_mode}
      speed:           110 m/min
      feed:            0.08 mm/rev
      coolant:         flood
    }}
  }}
  step "Op 2" {{
    back_face {{ tool: od_fin, from_z: -70mm, to_z: -69mm, doc: 1mm, speed: 200 m/min, feed: 0.14 mm/rev, coolant: flood }}
    {op2_extra}
  }}
}}
"#
        )
    };

    // Case A: Op 2 HAS C/B-axis milling -> c_phase_sync: auto resolves ON, shoulder_seat emits G31/G22/FXS, sub_work_offset G56!
    let op2_mill = r#"
    work_plane "Sub_Flat_C0" (tilt_b: 180deg, rotate_c: 0deg, origin: (0mm, 0mm, -69mm)) {
      pocket { tool: em8, boundary: rear_flat, z_top: 0mm, z_bottom: -2mm, step_down: 2mm, step_over: 60%, speed: 4500 rpm, feed: 550 mm/min, coolant: flood }
    }
    "#;
    let src_on = base_src(op2_mill, "shoulder_seat");

    let res_mazak_on = compile_mt(&src_on, "mazak_integrex_i200st", Some("manual"));
    assert!(res_mazak_on.ok, "Mazak auto-ON failed: {:?} {:?}", res_mazak_on.validation.diagnostics, res_mazak_on.gcode_verification);
    let nc_m_on = flatten_gcode(res_mazak_on.gcode.as_ref().unwrap());
    assert!(nc_m_on.contains("M513 (LOCK C1-C2 PHASE SYNC)"), "Expected Mazak C-phase lock M513:\n{nc_m_on}");
    assert!(nc_m_on.contains("G31 W-20. F200. (TORQUE-SKIP SHOULDER SEAT ADVANCE)"), "Expected Mazak shoulder_seat G31:\n{nc_m_on}");
    assert!(nc_m_on.contains("G56 (SWITCH TO SUB-SPINDLE OP 2 WORK OFFSET)"), "Expected sub_work_offset G56:\n{nc_m_on}");
    assert!(nc_m_on.contains("C-PHASE SYNC: ON") && nc_m_on.contains("SEAT: SHOULDER_SEAT"), "Expected header contract:\n{nc_m_on}");

    let res_okuma_on = compile_mt(&src_on, "okuma_multus_u3000", Some("manual"));
    assert!(res_okuma_on.ok, "Okuma auto-ON failed: {:?} {:?}", res_okuma_on.validation.diagnostics, res_okuma_on.gcode_verification);
    let nc_o_on = flatten_gcode(res_okuma_on.gcode.as_ref().unwrap());
    assert!(nc_o_on.contains("M189 (LOCK C1-C2 PHASE SYNC)"), "Expected Okuma C-phase lock M189:\n{nc_o_on}");
    assert!(nc_o_on.contains("G22 W-20. D5. L1. F200. (TORQUE-LIMIT SHOULDER SEAT ADVANCE)"), "Expected Okuma shoulder_seat G22:\n{nc_o_on}");
    assert!(nc_o_on.contains("G15 H3 (SUB-SPINDLE WORK COORDINATE SYSTEM 3)"), "Expected Okuma G15 H3 for G56:\n{nc_o_on}");

    let nc_s_on = post_siemens(&src_on, PickupMode::Manual);
    assert!(nc_s_on.contains("COUPON(S2,S1,0)"), "Expected Siemens phase-locked COUPON(S2,S1,0):\n{nc_s_on}");
    assert!(nc_s_on.contains("FXS[Z2]=1 FXST[Z2]=25"), "Expected Siemens torque-limit shoulder seat:\n{nc_s_on}");
    assert!(nc_s_on.contains("G56 ; SWITCH TO SUB-SPINDLE OP 2 WORK OFFSET"), "Expected Siemens G56:\n{nc_s_on}");

    // Case B: Pure concentric Op 2 back-turning (no Op 2 milling) -> c_phase_sync: auto resolves OFF!
    let src_off = base_src("", "grip_len");
    let res_mazak_off = compile_mt(&src_off, "mazak_integrex_i200st", Some("manual"));
    assert!(res_mazak_off.ok, "Mazak auto-OFF failed: {:?}", res_mazak_off.validation.diagnostics);
    let nc_m_off = flatten_gcode(res_mazak_off.gcode.as_ref().unwrap());
    assert!(nc_m_off.contains("SPEED SYNC ONLY - C-PHASE SYNC SKIPPED"), "Expected Mazak C-phase sync skipped:\n{nc_m_off}");
    assert!(!nc_m_off.contains("M513"), "Must not emit M513 C-phase lock for concentric Op 2:\n{nc_m_off}");
    assert!(nc_m_off.contains("C-PHASE SYNC: OFF"), "Expected header C-PHASE SYNC: OFF:\n{nc_m_off}");

    let nc_s_off = post_siemens(&src_off, PickupMode::Manual);
    assert!(nc_s_off.contains("COUPON(S2,S1) ; SPEED SYNC ONLY"), "Expected Siemens speed-only COUPON:\n{nc_s_off}");
    assert!(!nc_s_off.contains("COUPON(S2,S1,0)"), "Must not emit phase-locked COUPON(S2,S1,0) for concentric Op 2:\n{nc_s_off}");
}

#[test]
fn locate_datum_c_axis_clocking_and_sub_spindle_z_probe_and_manual_modes() {
    let src = r#"
clearnc v1
program "MT_Locate_Datum" {
  flavor:   mill_turn
  units:    metric
  material: "6061-T6 Aluminum"
}
machine {
  kinematics:      integrex_mill_turn_bc
  b_limits:        -30deg..210deg
  c_limits:        -360deg..360deg
  has_sub_spindle: true
}
stock { form: hex_bar, across_flats: 40mm, stick_out: 100mm }
tools {
  tool probe3d { type: touch_probe, dia: 6mm, reach: 45mm, mounting: b_axis, gauge_len: 130mm }
  tool od_fin  { type: od_turn, insert: "DNMG150404", nose_rad: 0.4mm, hand: right, mounting: static_main }
  tool cutoff  { type: part_off, width: 3mm, max_dia: 60mm, mounting: static_main }
}
setup "Hex Clocking & Sub-Spindle Z Probe" {
  workholding { main_chuck: collet_hex, grip_len: 25mm, jaw_face_z: -90mm, sub_spindle: true, sub_jaw_face_z: 120mm }
  datum { work_offset: G54, c_zero: hex_flat }
  safety { safe_index: (dia 150mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, retract_z: 25mm, max_spindle: 3000 rpm, jaw_margin: 3mm }

  step "Clock C0 on Hex Flat" {
    locate_datum {
      work_offset:   "G54"
      c:             flat(at_z: -15mm, at_dia: 40mm, expected_c: 0deg, tol: 1deg)
      probe_tool:    probe3d
      manual_method: indicate_hex_flat
      manual_note:   "Clock hex flat to C0 before Op 1"
    }
  }
  step "Face & Transfer" {
    face { tool: od_fin, from_z: 1mm, to_z: 0mm, doc: 1mm, speed: 240 m/min, feed: 0.18 mm/rev, coolant: flood }
    part_transfer { sub_grip_len: 20mm, sync_rpm: 800 rpm, part_off_tool: cutoff, at_z: -70mm, sub_work_offset: "G55", c_phase_sync: false, speed: 120 m/min, feed: 0.08 mm/rev, coolant: flood }
  }
  step "Locate Sub-Spindle Back Face" {
    locate_datum {
      work_offset:   "G55"
      z:             front_face(expected_z: -70mm, tol: 0.5mm)
      probe_tool:    probe3d
      manual_method: touch_face
      manual_note:   "Verify sub-spindle Z0 on parted face"
    }
    back_face { tool: od_fin, from_z: -70mm, to_z: -69mm, doc: 1mm, speed: 240 m/min, feed: 0.14 mm/rev, coolant: flood }
  }
}
"#;

    // 1. Probe mode on Mazak: G65 P9822 (C-axis flat) + G65 P9811 (sub-spindle Z face)
    let res_m_probe = compile_mt(src, "mazak_integrex_i200st", Some("probe"));
    assert!(res_m_probe.ok, "Mazak probe mode failed: {:?} {:?}", res_m_probe.validation.diagnostics, res_m_probe.gcode_verification);
    let nc_m_probe = flatten_gcode(res_m_probe.gcode.as_ref().unwrap());
    assert!(nc_m_probe.contains("G65 P9822 Z-15. C0. H1. S54"), "Expected Mazak C-axis rotary probe G65 P9822:\n{nc_m_probe}");
    assert!(nc_m_probe.contains("G65 P9811 Z-70. H0.5 S55"), "Expected Mazak sub-spindle Z probe G65 P9811:\n{nc_m_probe}");
    assert!(nc_m_probe.contains("C0=HEX FLAT"), "Expected C0=HEX FLAT in header:\n{nc_m_probe}");

    // 2. Manual mode on Mazak: M00 checkpoints (no G65 probing)
    let res_m_man = compile_mt(src, "mazak_integrex_i200st", Some("manual"));
    assert!(res_m_man.ok, "Mazak manual mode failed: {:?} {:?}", res_m_man.validation.diagnostics, res_m_man.gcode_verification);
    let nc_m_man = flatten_gcode(res_m_man.gcode.as_ref().unwrap());
    assert!(nc_m_man.contains("M00 (MANUAL LOCATE G54: CLOCK HEX FLAT TO C0"), "Expected manual M00 C-clocking stop:\n{nc_m_man}");
    assert!(nc_m_man.contains("M00 (MANUAL LOCATE G55: VERIFY SUB-SPINDLE Z0"), "Expected manual M00 sub-spindle Z stop:\n{nc_m_man}");
    assert!(!nc_m_man.contains("G65 P9822") && !nc_m_man.contains("G65 P9811"), "Manual mode must not emit G65 probing:\n{nc_m_man}");

    // 3. Probe mode on Okuma MULTUS: CALL OO18 (C-axis) + CALL OO10 (Z face)
    let res_o_probe = compile_mt(src, "okuma_multus_u3000", Some("probe"));
    assert!(res_o_probe.ok, "Okuma probe mode failed: {:?} {:?}", res_o_probe.validation.diagnostics, res_o_probe.gcode_verification);
    let nc_o_probe = flatten_gcode(res_o_probe.gcode.as_ref().unwrap());
    assert!(nc_o_probe.contains("CALL OO18 PMOD=1 PZ=-15. PC=0. PTOL=1."), "Expected Okuma C-axis probe CALL OO18:\n{nc_o_probe}");
    assert!(nc_o_probe.contains("CALL OO10 PMOD=1 PZ=-70. PTOL=0.5"), "Expected Okuma Z probe CALL OO10:\n{nc_o_probe}");

    // 4. Probe & Manual modes on Siemens 840D: CYCLE998 + CYCLE978, and M00 in manual
    let nc_s_probe = post_siemens(src, PickupMode::Probe);
    assert!(nc_s_probe.contains("CYCLE998("), "Expected Siemens rotary probe CYCLE998:\n{nc_s_probe}");
    assert!(nc_s_probe.contains("CYCLE978("), "Expected Siemens Z probe CYCLE978:\n{nc_s_probe}");
    let nc_s_man = post_siemens(src, PickupMode::Manual);
    assert!(nc_s_man.contains("M00 ; MANUAL LOCATE G54:"), "Expected Siemens manual M00:\n{nc_s_man}");
    assert!(!nc_s_man.contains("CYCLE998") && !nc_s_man.contains("CYCLE978"));

    // 5. Invalid c_zero triggers CNC-MT14 error
    let src_bad_c0 = src.replace("c_zero: hex_flat", "c_zero: magic_angle");
    let res_bad = compile_mt(&src_bad_c0, "mazak_integrex_i200st", Some("manual"));
    assert!(!res_bad.ok);
    assert!(res_bad.validation.diagnostics.iter().any(|d| d.code == "CNC-MT14" && d.rule == "invalid_millturn_c_zero"));
}

#[test]
fn bar_stop_check_tool_ref_edge_depth_ref_and_comp_mode_on_millturn() {
    let src = r#"
clearnc v1
program "MT_Phase1_Propagation" {
  flavor:   mill_turn
  units:    metric
  material: "4140 Alloy Steel"
}
machine {
  kinematics:      integrex_mill_turn_bc
  b_limits:        -30deg..210deg
  c_limits:        -360deg..360deg
  has_sub_spindle: true
}
stock { form: round_bar, dia: 50mm, stick_out: 105mm }
tools {
  tool stop1    { type: bar_stop, mounting: static_main }
  tool od_rough { type: od_turn, insert: "CNMG120408", nose_rad: 0.8mm, hand: right, mounting: static_main }
  tool od_fin   { type: od_turn, insert: "DNMG150404", nose_rad: 0.4mm, hand: right, mounting: static_main }
  tool grv3     { type: od_groove, width: 3mm, max_depth: 10mm, ref_edge: back_edge, mounting: static_main }
  tool cutoff   { type: part_off, width: 3mm, max_dia: 60mm, ref_edge: center, mounting: static_main }
  tool d10      { type: twist_drill, dia: 10mm, angle: 118deg, flute_len: 40mm, reach: 50mm, max_depth: 40mm, depth_ref: full_dia, mounting: axial }
  tool d6_cross { type: twist_drill, dia: 6mm, angle: 118deg, flute_len: 30mm, reach: 42mm, max_depth: 30mm, depth_ref: full_dia, mounting: b_axis, gauge_len: 125mm }
  tool em8      { type: flat_end_mill, dia: 8mm, flutes: 4, flute_len: 20mm, reach: 35mm, mounting: b_axis, gauge_len: 120mm, center_cutting: true }
}
profile shaft_od (side: od) {
  start dia 0mm,  z 0mm
  line  dia 40mm, z 0mm
  line  dia 40mm, z -60mm
}
contour flat_profile {
  rect center: (0mm, 0mm), size: (14mm, 24mm), corner_rad: 2mm
}
setup "Full Mill-Turn Referencing" {
  workholding { main_chuck: hard_3jaw, grip_len: 25mm, jaw_face_z: -95mm, sub_spindle: true, sub_jaw_face_z: 120mm }
  datum { work_offset: G54, c_zero: cross_hole }
  safety { safe_index: (dia 150mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, retract_z: 25mm, max_spindle: 3000 rpm, jaw_margin: 3mm, cut_direction: climb }

  step "Bar Stop Pull" {
    bar_stop { tool: stop1, z: 1mm, dia: 0mm, feed: 250 mm/min, pause_note: "Pull 50mm bar to stop & clamp" }
  }
  step "Face & Turn with Controller TNRC" {
    face        { tool: od_rough, from_z: 1mm, to_z: 0mm, doc: 1mm, speed: 180 m/min, feed: 0.22 mm/rev, coolant: flood }
    turn_rough  { tool: od_rough, profile: shaft_od, doc: 2.5mm, leave_dia: 0.5mm, leave_z: 0.15mm, speed: 180 m/min, feed: 0.25 mm/rev, coolant: flood }
    turn_finish { tool: od_fin, profile: shaft_od, comp_mode: controller, speed: 220 m/min, feed: 0.12 mm/rev, coolant: flood }
  }
  step "Back-Edge Groove" {
    groove { tool: grv3, z_start: -30mm, width: 3mm, to_dia: dia 34mm, peck: 1.5mm, speed: 110 m/min, feed: 0.08 mm/rev, coolant: flood }
  }
  step "Centerline Full-Dia Drill" {
    drill { tool: d10, depth: 20mm, peck: 5mm, speed: 1200 rpm, feed: 0.15 mm/rev, coolant: through_spindle }
  }
  step "B90 Cross-Drill + Milling Wear Comp + Breakage Check" {
    work_plane "Cross_Hole_C0" (tilt_b: 90deg, rotate_c: 0deg, origin: (20mm, 0mm, -45mm)) {
      drill { tool: d6_cross, at: [(0mm, 0mm)], z_top: 0mm, depth: 12mm, peck: 4mm, speed: 3200 rpm, feed: 280 mm/min, coolant: through_spindle }
    }
    work_plane "Side_Profile_C180" (tilt_b: 90deg, rotate_c: 180deg, origin: (-20mm, 0mm, -45mm)) {
      profile_outside { tool: em8, contour: flat_profile, z_top: 0mm, z_bottom: -2mm, step_down: 2mm, comp_mode: wear, speed: 4500 rpm, feed: 600 mm/min, coolant: flood }
    }
    check_tool { tool: d6_cross, mode: breakage, tol: 0.1mm }
  }
  step "Transfer with Center-Referenced Part-Off Blade" {
    part_transfer {
      sub_grip_len:  18mm
      sync_rpm:      800 rpm
      part_off_tool: cutoff
      at_z:          -75mm
      speed:         110 m/min
      feed:          0.08 mm/rev
      coolant:       flood
    }
  }
}
"#;

    // Mazak INTEGREX in probe mode:
    let res_m = compile_mt(src, "mazak_integrex_i200st", Some("probe"));
    assert!(
        res_m.ok,
        "Mazak full Phase 2 compile failed:\nval={:?}\nver={:?}",
        res_m.validation.diagnostics,
        res_m.gcode_verification
    );
    let nc_m = flatten_gcode(res_m.gcode.as_ref().unwrap());
    // bar_stop M00
    assert!(nc_m.contains("M00 (PULL 50MM BAR TO STOP"), "Expected bar_stop M00:\n{nc_m}");
    // controller TNRC on turn_finish (G42 ... G40)
    assert!(nc_m.contains("G42 G01") && nc_m.contains("G40 G01"), "Expected controller TNRC G42/G40 on turn_finish:\n{nc_m}");
    // ref_edge: back_edge on groove (z_start=-30mm, width=3mm -> programmed Z-33.)
    assert!(nc_m.contains("Z-33."), "Expected back_edge shifted groove Z-33.:\n{nc_m}");
    // depth_ref: full_dia on centerline d10 (10mm 118deg cone = 3.004mm -> Z-23.004)
    assert!(nc_m.contains("Z-23.004"), "Expected full_dia centerline drill Z-23.004:\n{nc_m}");
    // depth_ref: full_dia on live-tool d6_cross (6mm 118deg cone = 1.803mm -> Z-13.803)
    assert!(nc_m.contains("Z-13.803"), "Expected full_dia cross-drill Z-13.803:\n{nc_m}");
    // comp_mode: wear on milling profile_outside (em8 is 8th declared tool -> G41 D08 G01 ... G40 G01)
    assert!(nc_m.contains("G41 D08 G01 X-11."), "Expected milling wear comp G41 D08 G01:\n{nc_m}");
    assert!(nc_m.contains("G40 G01 X-13."), "Expected milling wear comp cancel G40 G01:\n{nc_m}");
    // pre-transfer check_tool in probe mode -> G65 P9858 (d6_cross is 7th declared tool -> T7)
    assert!(nc_m.contains("G65 P9858 T7 H0.1"), "Expected tool-setter G65 P9858 for d6_cross:\n{nc_m}");
    // part_transfer part_off_tool with ref_edge: center (at_z=-75mm, width=3mm -> programmed Z-76.5)
    assert!(nc_m.contains("Z-76.5"), "Expected center-referenced part_transfer Z-76.5:\n{nc_m}");
    // Referencing contract header checks
    assert!(nc_m.contains("REF_EDGE=BACK EDGE W=3.00MM"));
    assert!(nc_m.contains("REF_EDGE=CENTER W=3.00MM"));
    assert!(nc_m.contains("DEPTH_REF=FULL_DIA"));
    assert!(nc_m.contains("COMP=WEAR"));

    // Manual mode emits M01 for check_tool instead of G65 P9858
    let res_m_man = compile_mt(src, "mazak_integrex_i200st", Some("manual"));
    assert!(res_m_man.ok);
    let nc_m_man = flatten_gcode(res_m_man.gcode.as_ref().unwrap());
    assert!(nc_m_man.contains("M01 (OPERATOR CHECK: INSPECT TOOL 'D6_CROSS' FOR BREAKAGE)"));
    assert!(!nc_m_man.contains("G65 P9858"));

    // Okuma MULTUS in probe mode: CALL OO30 + full G-code verification passes!
    let res_o = compile_mt(src, "okuma_multus_u3000", Some("probe"));
    assert!(
        res_o.ok,
        "Okuma full Phase 2 compile failed:\nval={:?}\nver={:?}",
        res_o.validation.diagnostics,
        res_o.gcode_verification
    );
    let nc_o = flatten_gcode(res_o.gcode.as_ref().unwrap());
    assert!(nc_o.contains("CALL OO30 PT=7 PMOD=1 PTOL=0.1"), "Expected Okuma tool-setter CALL OO30:\n{nc_o}");

    // Siemens 840D in probe mode: CYCLE982 (d6_cross is 7th declared tool -> T7)
    let nc_s = post_siemens(src, PickupMode::Probe);
    assert!(nc_s.contains("CYCLE982(100,10000,7,1,0.1,0,0,0)"), "Expected Siemens tool-setter CYCLE982:\n{nc_s}");

    // comp_mode: controller on milling profile_outside also compiles & verifies with 0 gouges!
    let src_mill_ctrl = src.replace("comp_mode: wear", "comp_mode: controller");
    let res_mill_ctrl = compile_mt(&src_mill_ctrl, "mazak_integrex_i200st", Some("manual"));
    assert!(
        res_mill_ctrl.ok,
        "Milling comp_mode: controller failed:\nval={:?}\nver={:?}",
        res_mill_ctrl.validation.diagnostics,
        res_mill_ctrl.gcode_verification
    );

    // Educational error if comp_mode: wear is used on a turning pass!
    let src_bad_wear = src.replace("comp_mode: controller", "comp_mode: wear");
    let res_bad_wear = compile_mt(&src_bad_wear, "mazak_integrex_i200st", Some("manual"));
    assert!(!res_bad_wear.ok);
    assert!(
        res_bad_wear.validation.diagnostics.iter().any(|d| d.code == "CNC-L27" && d.rule == "lathe_comp_mode_wear_unsupported"),
        "Expected educational CNC-L27 error for comp_mode: wear on turn_finish, got: {:?}",
        res_bad_wear.validation.diagnostics
    );
}

#[test]
fn legacy_millturn_example_has_no_referencing_header_impact() {
    let path = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("examples")
        .join("drive_hub_integrex_i200st.cnc");
    let src = std::fs::read_to_string(path).expect("read drive_hub_integrex_i200st.cnc");
    let res = compile_mt(&src, "mazak_integrex_i200st", Some("manual"));
    assert!(res.ok, "Legacy example failed: {:?}", res.validation.diagnostics);
    let nc = flatten_gcode(res.gcode.as_ref().unwrap());
    assert!(
        !nc.contains("MILL-TURN REFERENCING CONTRACT"),
        "Legacy mill-turn program must NOT emit Phase 2 referencing header!"
    );
}
