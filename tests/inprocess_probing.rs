use std::collections::HashMap;

use clearnc::certify::{certify_program, CertifyExecOptions, CertifyRequest};
use clearnc::diagnostics::Severity;
use clearnc::motion::{CompileOptions, ToolSlot};
use clearnc::{
    compile_program_with_config_and_pickup, compile_program_with_pickup_mode, validate_source,
    CompiledGcode,
};

fn gcode_text(gc: &CompiledGcode) -> String {
    match gc {
        CompiledGcode::Single(s) => s.clone(),
        CompiledGcode::Setups(m) => m.values().cloned().collect::<Vec<_>>().join("\n"),
    }
}

fn certify_source(source: &str, controller: &str, pickup_mode: &str, has_probe: bool) {
    let req = CertifyRequest {
        source: source.to_string(),
        controller: Some(controller.to_string()),
        tooling_map: None,
        tool_offsets: None,
        program_number: Some(4101),
        optimize_tool_changes: Some(false),
        resolution: Some("standard".into()),
        mill3_post: None,
        lathe_post: None,
        has_probe: Some(has_probe),
        pickup_mode: Some(pickup_mode.to_string()),
        gcode_override: None,
    };
    let wasm_rep = certify_program(
        &req,
        &CertifyExecOptions {
            force_wasm_engine: true,
            ..Default::default()
        },
    );
    assert!(
        wasm_rep.ok,
        "WASM certification failed for {controller} ({pickup_mode}): {:?}",
        wasm_rep.failures
    );
    // Also certify via default engine (Lean 4 when binary is installed, else WASM)
    let def_rep = certify_program(&req, &CertifyExecOptions::default());
    assert!(
        def_rep.ok,
        "Default certification failed for {controller} ({pickup_mode}): {:?}",
        def_rep.failures
    );
}

#[test]
fn inline_verify_size_on_profile_inside_bore_probe_and_manual_modes() {
    let src = r#"clearnc v1
program "Inline_Bore_Probe_Loop" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (100mm, 80mm, 25mm) }
tools {
  tool probe3d { pocket: 1, type: touch_probe, tip_dia: 6mm, reach: 50mm }
  tool em_10   { pocket: 5, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 22mm, reach: 35mm, comp_mode: wear }
}
contour main_bore { circle center: (0mm, 0mm), dia: 30mm }

setup "Op 1 - Precision Bore" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -18mm }
  datum { work_offset: "G54", x_zero: center, y_zero: center, z_zero: top_of_part }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }

  step "Rough & Finish Bore with Inline verify_size" {
    pocket {
      tool: em_10, boundary: main_bore,
      z_top: 0mm, z_bottom: -8mm, step_down: 4mm, step_over: 45%,
      entry: helix(dia: 12mm, ramp: 3deg), leave_wall: 0.25mm, leave_floor: 0mm,
      speed: 8000 rpm, feed: 1200 mm/min, coolant: flood
    }
    profile_inside {
      tool: em_10, contour: main_bore,
      z_top: 0mm, z_bottom: -8mm, step_down: 8mm, leave_wall: 0mm,
      comp_mode: wear,
      verify_size: { tol: 0.015mm, max_adjust: 0.05mm, recut: true },
      speed: 8000 rpm, feed: 900 mm/min, coolant: flood
    }
  }
}
"#;

    // 1. Probe mode on Fanuc / Mitsubishi M80 / Haas / Mazak
    for ctrl in ["fanuc_mill", "mitsubishi_m80", "haas_vf2ss", "mazak_matrix_nexus2"] {
        let res = compile_program_with_pickup_mode(
            src,
            Some(ctrl),
            None,
            Some(4001),
            Some(false),
            Some("standard"),
            Some(true),
            Some("probe"),
        );
        assert!(
            res.ok,
            "inline bore probe mode failed on {ctrl}:\n{}\ngv={:?}",
            res.validation.format_human(),
            res.gcode_verification.as_ref().map(|g| &g.issues)
        );
        let nc = gcode_text(res.gcode.as_ref().unwrap());
        assert!(nc.contains("G65 P9832"), "{ctrl} missing probe-on:\n{nc}");
        assert!(nc.contains("G65 P9810"), "{ctrl} missing protected move:\n{nc}");
        assert!(nc.contains("G65 P9814 D30."), "{ctrl} missing bore probe cycle:\n{nc}");
        assert!(nc.contains("G65 P9833"), "{ctrl} missing probe-off:\n{nc}");
        assert!(nc.contains("#188=[#138-30.]"), "{ctrl} missing size error calc:\n{nc}");
        assert!(
            nc.contains("IF [ABS[#188] GT 0.05] THEN #3000=101"),
            "{ctrl} missing max_adjust safety alarm:\n{nc}"
        );
        assert!(
            nc.contains("IF [ABS[#188] LE 0.015] GOTO 9010"),
            "{ctrl} missing in-tolerance skip jump:\n{nc}"
        );
        assert!(
            nc.contains("#102=[#188/2.]"),
            "{ctrl} internal bore must use +#188/2 radius wear delta:\n{nc}"
        );
        assert!(
            nc.contains("G91 G10 L13 P5 R#102"),
            "{ctrl} missing incremental D05 wear register update:\n{nc}"
        );
        assert!(nc.contains("N9010"), "{ctrl} missing loop end label N9010:\n{nc}");
        // Recut branch must switch back to em_10 (T05) and run G41 D05 spring pass
        assert!(
            nc.matches("G01 G41 D05").count() >= 2,
            "{ctrl} expected initial finish + conditional spring pass G41 D05:\n{nc}"
        );
        assert_eq!(res.simulation.as_ref().unwrap().collision_count, 0);
        assert!(res.gcode_verification.as_ref().unwrap().gouges.is_empty());

        certify_source(src, ctrl, "probe", true);
    }

    // 2. Siemens 828D native probe mode + formal certification
    let res_siem = compile_program_with_pickup_mode(
        src,
        Some("siemens_828d_mill"),
        None,
        Some(4002),
        Some(false),
        Some("standard"),
        Some(true),
        Some("probe"),
    );
    assert!(
        res_siem.ok,
        "inline bore probe mode failed on siemens_828d_mill:\n{}\ngv={:?}",
        res_siem.validation.format_human(),
        res_siem.gcode_verification.as_ref().map(|g| &g.issues)
    );
    let nc_siem = gcode_text(res_siem.gcode.as_ref().unwrap());
    assert!(nc_siem.contains("G00 Z-4."), "Siemens internal bore must descend to probe z_depth (-4mm):\n{nc_siem}");
    assert!(nc_siem.contains("CYCLE977(101,0,1,30.,10.,0.05,0,0,0,0,0,1)"), "Siemens missing CYCLE977 bore:\n{nc_siem}");
    assert!(nc_siem.contains("IF ABS(_OVR[16])>0.05 SETAL(65001)"), "Siemens missing SETAL clamp:\n{nc_siem}");
    assert!(nc_siem.contains("IF ABS(_OVR[16])<=0.015 GOTOF N9010"), "Siemens missing GOTOF skip:\n{nc_siem}");
    assert!(nc_siem.contains("$TC_DP12[5,1]=$TC_DP12[5,1]+(_OVR[16]/2.)"), "Siemens missing $TC_DP12 update:\n{nc_siem}");
    assert!(nc_siem.contains("N9010 ; END IN-PROCESS PROBE LOOP"), "Siemens missing N9010:\n{nc_siem}");
    assert!(!nc_siem.contains("G65"), "Siemens must never emit Renishaw G65:\n{nc_siem}");
    assert_eq!(res_siem.simulation.as_ref().unwrap().collision_count, 0);
    certify_source(src, "siemens_828d_mill", "probe", true);

    // 3. Okuma OSP-M native probe mode
    let res_okuma = compile_program_with_pickup_mode(
        src,
        Some("okuma_genos_m560v"),
        None,
        Some(4003),
        Some(false),
        Some("standard"),
        Some(true),
        Some("probe"),
    );
    assert!(
        res_okuma.ok,
        "inline bore probe mode failed on okuma_genos_m560v:\n{}\ngv={:?}",
        res_okuma.validation.format_human(),
        res_okuma.gcode_verification.as_ref().map(|g| &g.issues)
    );
    let nc_okuma = gcode_text(res_okuma.gcode.as_ref().unwrap());
    assert!(nc_okuma.contains("CALL OO10 PMOD=1 PDI=30."), "Okuma missing CALL OO10 bore:\n{nc_okuma}");
    assert!(nc_okuma.contains("VTOFD[5]=VTOFD[5]+[[VSZOD-30.]/2.]"), "Okuma missing VTOFD update:\n{nc_okuma}");
    assert!(nc_okuma.contains("IF [ABS[VSZOD-30.] LE 0.05] N9011"), "Okuma missing alarm guard jump:\n{nc_okuma}");
    assert!(nc_okuma.contains("VUACM[1]='SIZE ERR EXCEEDS MAX_ADJUST'"), "Okuma missing alarm msg:\n{nc_okuma}");
    assert!(nc_okuma.contains("VDOUT[992]=1"), "Okuma missing VDOUT[992]=1 halt alarm:\n{nc_okuma}");

    // 4. Manual / Guided shop mode (zero broken macro calls, structured M00 + D05 sign guidance!)
    for ctrl in ["fanuc_mill", "mitsubishi_m80", "haas_vf2ss", "siemens_828d_mill"] {
        let res_m = compile_program_with_pickup_mode(
            src,
            Some(ctrl),
            None,
            Some(4004),
            Some(false),
            Some("standard"),
            Some(false),
            Some("manual"),
        );
        assert!(
            res_m.ok,
            "inline bore manual mode failed on {ctrl}:\n{}\ngv={:?}",
            res_m.validation.format_human(),
            res_m.gcode_verification.as_ref().map(|g| &g.issues)
        );
        let nc_m = gcode_text(res_m.gcode.as_ref().unwrap());
        assert!(nc_m.contains("M00"), "{ctrl} manual mode must emit M00 stop:\n{nc_m}");
        assert!(nc_m.contains("NOMINAL: 30.000MM"), "{ctrl} manual mode missing nominal:\n{nc_m}");
        assert!(nc_m.contains("TOL: +/-0.015MM"), "{ctrl} manual mode missing tolerance:\n{nc_m}");
        assert!(
            nc_m.contains("+0.020MM UNDERSIZE -> ADJUST"),
            "{ctrl} manual mode missing internal sign guidance:\n{nc_m}"
        );
        assert!(
            !nc_m.contains("G65") && !nc_m.contains("#3000") && !nc_m.contains("CYCLE977"),
            "{ctrl} manual mode must NOT emit broken probe macros:\n{nc_m}"
        );
        assert_eq!(res_m.simulation.as_ref().unwrap().collision_count, 0);
        assert!(res_m.gcode_verification.as_ref().unwrap().gouges.is_empty());
        certify_source(src, ctrl, "manual", false);
    }
}

#[test]
fn explicit_probe_adjust_slot_and_boss_with_decoupled_d_offset() {
    let src = r#"clearnc v1
program "Explicit_Slot_And_Boss_Probe_Adjust" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (120mm, 90mm, 25mm) }
tools {
  tool probe3d { type: touch_probe, tip_dia: 6mm, reach: 50mm }
  tool em_6    { type: flat_end_mill, dia: 6mm, flutes: 3, flute_len: 18mm, reach: 30mm, comp_mode: wear }
  tool em_10   { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 22mm, reach: 35mm, comp_mode: wear }
}
contour left_slot { rect center: (-25mm, 0mm), size: (14mm, 40mm), corner_rad: 3.5mm }
contour center_boss { circle center: (25mm, 0mm), dia: 24mm }

setup "Op 1 - Slot & Boss" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -18mm }
  datum { work_offset: "G54", x_zero: center, y_zero: center, z_zero: top_of_part }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }

  step "Cut & Probe Left Slot" {
    pocket {
      tool: em_6, boundary: left_slot,
      z_top: 0mm, z_bottom: -8mm, step_down: 4mm, step_over: 45%,
      entry: helix(dia: 6.5mm, ramp: 3deg), leave_wall: 0mm, leave_floor: 0mm,
      comp_mode: wear,
      speed: 9000 rpm, feed: 900 mm/min, coolant: flood
    }
    probe_adjust {
      contour: left_slot,
      tool: em_6,
      z_depth: -4mm,
      tol: 0.015mm,
      max_adjust: 0.05mm,
      recut: true
    }
  }

  step "Cut & Probe External Boss" {
    profile_outside {
      tool: em_10, contour: center_boss,
      z_top: 0mm, z_bottom: -8mm, step_down: 4mm, leave_wall: 0mm,
      comp_mode: wear,
      speed: 8000 rpm, feed: 1000 mm/min, coolant: flood
    }
    probe_adjust {
      contour: center_boss,
      tool: em_10,
      z_depth: -4mm,
      tol: 0.015mm,
      max_adjust: 0.06mm,
      recut: true
    }
    // Subsequent cut with em_10 MUST force a clean tool change after conditional probe branch!
    profile_outside {
      tool: em_10, contour: center_boss,
      z_top: 0mm, z_bottom: -8mm, step_down: 8mm, leave_wall: 0mm,
      comp_mode: wear,
      speed: 8000 rpm, feed: 800 mm/min, coolant: flood
    }
  }
}
"#;

    // Decoupled D offset (em_6 -> T5 H5 D25, em_10 -> T6 H6 D26)
    let mut tmap = HashMap::new();
    tmap.insert("probe3d".to_string(), ToolSlot::simple(1));
    tmap.insert("em_6".to_string(), ToolSlot::new(5, Some(5), Some(25)));
    tmap.insert("em_10".to_string(), ToolSlot::new(6, Some(6), Some(26)));

    let opts = CompileOptions {
        controller: Some("mitsubishi_m80".into()),
        tooling_map: Some(tmap.clone()),
        program_number: Some(4105),
        optimize_tool_changes: Some(true),
        resolution: Some("standard".into()),
        ..Default::default()
    };

    let res = compile_program_with_config_and_pickup(src, &opts, Some(true), Some("probe"));
    assert!(
        res.ok,
        "explicit slot+boss probe_adjust failed:\n{}\ngv={:?}",
        res.validation.format_human(),
        res.gcode_verification.as_ref().map(|g| &g.issues)
    );
    let nc = gcode_text(res.gcode.as_ref().unwrap());
    // 1. Slot (14mm x 40mm -> probes narrow X=14mm via P9812 X14.)
    assert!(nc.contains("G65 P9812 X14."), "Missing P9812 slot X width probe:\n{nc}");
    assert!(nc.contains("#102=[#188/2.]"), "Slot must use positive +#188/2 internal sign:\n{nc}");
    assert!(nc.contains("G91 G10 L13 P25 R#102"), "Slot must adjust decoupled D25:\n{nc}");
    assert!(nc.contains("N9010"), "Missing first loop label N9010:\n{nc}");

    // 2. Boss (D=24mm external -> stays at Z2., passes Z-4. on P9814 D24. Z-4., negative wear sign -#188/2)
    assert!(nc.contains("G65 P9810 Z2."), "Boss must stay safely above feature before P9814:\n{nc}");
    assert!(nc.contains("G65 P9814 D24. Z-4."), "Boss must emit P9814 D24. Z-4. external cycle:\n{nc}");
    assert!(nc.contains("#102=[-#188/2.]"), "External boss must use -#188/2 wear sign:\n{nc}");
    assert!(nc.contains("G91 G10 L13 P26 R#102"), "Boss must adjust decoupled D26:\n{nc}");
    assert!(nc.contains("N9020"), "Missing second loop label N9020:\n{nc}");

    // 3. After N9020, the subsequent em_10 profile_outside MUST emit an explicit T06 M06 (never spin probe!)
    let after_n9020 = nc.split("N9020").nth(1).expect("expected text after N9020");
    assert!(
        after_n9020.contains("T06 M06"),
        "Subsequent cut after conditional probe loop must force explicit T06 M06:\n{after_n9020}"
    );
    assert_eq!(res.simulation.as_ref().unwrap().collision_count, 0);
    assert!(res.gcode_verification.as_ref().unwrap().gouges.is_empty());

    // Manual mode check for external boss sign guidance
    let res_m = compile_program_with_config_and_pickup(src, &opts, Some(false), Some("manual"));
    assert!(
        res_m.ok,
        "explicit slot+boss manual mode failed:\n{}\ngv={:?}",
        res_m.validation.format_human(),
        res_m.gcode_verification.as_ref().map(|g| &g.issues)
    );
    let nc_m = gcode_text(res_m.gcode.as_ref().unwrap());
    assert!(
        nc_m.contains("SIGN GUIDE INTERNAL: +0.020MM UNDERSIZE -> ADJUST D25 BY -0.010MM"),
        "Missing internal D25 sign guidance:\n{nc_m}"
    );
    assert!(
        nc_m.contains("SIGN GUIDE EXTERNAL: +0.020MM OVERSIZE -> ADJUST D26 BY -0.010MM"),
        "Missing external D26 sign guidance:\n{nc_m}"
    );
    assert!(!nc_m.contains("G65"), "Manual mode must not emit G65:\n{nc_m}");

    // Siemens 828D external boss + internal slot check (internal descends to Z-4., external passes _ID=-6.)
    let res_siem_sb = compile_program_with_pickup_mode(
        src,
        Some("siemens_828d_mill"),
        None,
        Some(4106),
        Some(false),
        Some("standard"),
        Some(true),
        Some("probe"),
    );
    assert!(
        res_siem_sb.ok,
        "Siemens slot+boss probe_adjust failed:\n{}\ngv={:?}",
        res_siem_sb.validation.format_human(),
        res_siem_sb.gcode_verification.as_ref().map(|g| &g.issues)
    );
    let nc_siem_sb = gcode_text(res_siem_sb.gcode.as_ref().unwrap());
    assert!(
        nc_siem_sb.contains("CYCLE977(103,0,1,14.,10.,0.05,0,0,0,0,0,1)"),
        "Siemens internal slot missing CYCLE977(103,...):\n{nc_siem_sb}"
    );
    assert!(
        nc_siem_sb.contains("CYCLE977(102,0,1,24.,10.,0.06,0,-6.,0,0,0,1)"),
        "Siemens external boss must pass non-zero infeed depth _ID=-6.:\n{nc_siem_sb}"
    );
    certify_source(src, "siemens_828d_mill", "probe", true);
}

#[test]
fn inline_in_process_probe_bool_shorthand_and_recut_false() {
    let src = r#"clearnc v1
program "Shorthand_And_No_Recut" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (100mm, 80mm, 25mm) }
tools {
  tool probe3d { pocket: 1, type: touch_probe, tip_dia: 6mm, reach: 50mm }
  tool em_8    { pocket: 3, type: flat_end_mill, dia: 8mm, flutes: 3, flute_len: 20mm, reach: 35mm, comp_mode: wear }
}
contour pkt_a { rect center: (-20mm, 0mm), size: (24mm, 24mm), corner_rad: 5mm }
contour bore_b { circle center: (25mm, 0mm), dia: 20mm }

setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -18mm }
  datum { work_offset: "G54", x_zero: center, y_zero: center, z_zero: top_of_part }
  safety { retract_z: 25mm, clearance_z: 2mm }

  step "Pocket with in_process_probe: true" {
    pocket {
      tool: em_8, boundary: pkt_a,
      z_top: 0mm, z_bottom: -6mm, step_down: 3mm, step_over: 45%,
      entry: helix(dia: 10mm, ramp: 3deg), leave_wall: 0mm, leave_floor: 0mm,
      comp_mode: wear,
      in_process_probe: true,
      speed: 8000 rpm, feed: 1000 mm/min, coolant: flood
    }
  }
  step "Bore with verify_size recut: false (measure + update wear for next part only)" {
    profile_inside {
      tool: em_8, contour: bore_b,
      z_top: 0mm, z_bottom: -6mm, step_down: 6mm, leave_wall: 0mm,
      comp_mode: wear,
      in_process_probe: { tol: 0.01mm, max_adjust: 0.04mm, recut: false },
      speed: 8000 rpm, feed: 900 mm/min, coolant: flood
    }
  }
}
"#;

    let res = compile_program_with_pickup_mode(
        src,
        Some("fanuc_mill"),
        None,
        Some(4201),
        Some(false),
        Some("standard"),
        Some(true),
        Some("probe"),
    );
    assert!(
        res.ok,
        "shorthand / recut:false failed:\n{}\ngv={:?}",
        res.validation.format_human(),
        res.gcode_verification.as_ref().map(|g| &g.issues)
    );
    let nc = gcode_text(res.gcode.as_ref().unwrap());
    assert!(nc.contains("G65 P9812 X24."), "Missing pocket P9812:\n{nc}");
    assert!(nc.contains("G65 P9814 D20."), "Missing bore P9814:\n{nc}");
    assert!(nc.contains("IF [ABS[#188] GT 0.04] THEN #3000=101"), "Missing 0.04 max_adjust:\n{nc}");
    // Second loop (recut: false) must NOT have OVERSIZE INTERNAL - SKIP SPRING RECUT
    let loop2 = nc.split("N9010").nth(1).expect("expected second loop after N9010");
    assert!(
        !loop2.contains("SKIP SPRING RECUT"),
        "recut: false must not emit spring recut branch:\n{loop2}"
    );
    certify_source(src, "fanuc_mill", "probe", true);
}

#[test]
fn validator_rejects_cam_comp_mode_bad_tol_max_adjust_and_vise_jaw_depth() {
    // 1. Inline verify_size with comp_mode: cam (default) -> CNC-M17 error
    let cam_inline = r#"clearnc v1
program "Bad_Inline_Cam" { flavor: mill_3axis, units: metric, material: "6061-T6" }
stock { form: block, size: (80mm, 60mm, 20mm) }
tools {
  tool em_10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 20mm, reach: 30mm }
}
contour bore_c { circle center: (0mm, 0mm), dia: 24mm }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -16mm }
  datum { work_offset: "G54", x_zero: center, y_zero: center, z_zero: top_of_part }
  safety { retract_z: 20mm, clearance_z: 2mm }
  step "Bad Cam Verify" {
    profile_inside {
      tool: em_10, contour: bore_c, z_top: 0mm, z_bottom: -6mm, step_down: 6mm,
      comp_mode: cam,
      verify_size: { tol: 0.015mm, max_adjust: 0.05mm, recut: true },
      speed: 8000 rpm, feed: 900 mm/min, coolant: flood
    }
  }
}
"#;
    let (rep_cam, _) = validate_source(cam_inline);
    assert!(
        rep_cam.diagnostics.iter().any(|d| d.severity == Severity::Error
            && d.code == "CNC-M17"
            && d.rule == "probe_adjust_requires_crc_comp_mode"),
        "Expected CNC-M17 probe_adjust_requires_crc_comp_mode, got:\n{}",
        rep_cam.format_human()
    );

    // 2. Explicit probe_adjust with comp_mode: cam, tol <= 0, max_adjust < tol, z_depth below jaw_top_z & parallels
    let bad_explicit = r#"clearnc v1
program "Bad_Explicit_Probe_Adjust" { flavor: mill_3axis, units: metric, material: "6061-T6" }
stock { form: block, size: (80mm, 60mm, 25mm) }
tools {
  tool em_10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 20mm, reach: 30mm }
  tool em_8  { pocket: 2, type: flat_end_mill, dia: 8mm, flutes: 3, flute_len: 20mm, reach: 30mm, comp_mode: wear }
}
contour slot_c { rect center: (0mm, 0mm), size: (14mm, 36mm), corner_rad: 4mm }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -10mm, parallels_top_z: -15mm }
  datum { work_offset: "G54", x_zero: center, y_zero: center, z_zero: top_of_part }
  safety { retract_z: 20mm, clearance_z: 2mm }
  step "Bad Explicit Cases" {
    probe_adjust { contour: slot_c, tool: em_10, z_depth: -4mm, tol: 0.015mm, max_adjust: 0.05mm }
    probe_adjust { contour: slot_c, tool: em_8, z_depth: -4mm, tol: 0mm, max_adjust: 0.05mm }
    probe_adjust { contour: slot_c, tool: em_8, z_depth: -4mm, tol: 0.05mm, max_adjust: 0.02mm }
    probe_adjust { contour: slot_c, tool: em_8, z_depth: -12mm, tol: 0.015mm, max_adjust: 0.05mm }
    probe_adjust { contour: slot_c, tool: em_8, z_depth: -16mm, tol: 0.015mm, max_adjust: 0.05mm }
  }
}
"#;
    let (rep_bad, _) = validate_source(bad_explicit);
    for expected_rule in [
        "probe_adjust_requires_crc_comp_mode",
        "probe_adjust_invalid_tol",
        "probe_adjust_max_adjust_lt_tol",
        "probe_adjust_below_vise_jaw",
        "probe_adjust_below_parallels",
    ] {
        assert!(
            rep_bad.diagnostics.iter().any(|d| d.severity == Severity::Error
                && d.code == "CNC-M17"
                && d.rule == expected_rule),
            "Expected CNC-M17 {expected_rule}, got:\n{}",
            rep_bad.format_human()
        );
    }
}
