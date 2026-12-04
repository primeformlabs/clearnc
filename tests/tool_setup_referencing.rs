//! Integration tests for companion One-Time Tool Setup G-code (`referenced: false`).

use clearnc::{compile_program_full, compile_program_with_pickup_mode, validate_source};

#[test]
fn lathe_unreferenced_tools_emit_companion_one_time_setup_program_across_all_dialects() {
    let src = r#"
program "Unref_Lathe_Test" {
  flavor: lathe
  units: metric
  material: "6061-T6"
}
stock { form: round_bar, dia: dia 40mm, length: 90mm, stick_out: 65mm }
tools {
  referenced: false
  tool od_r   { type: od_turn, insert: "CNMG120408", nose_rad: 0.8mm, hand: right }
  tool od_f   { type: od_turn, insert: "DNMG150404", nose_rad: 0.4mm, hand: right, referenced: true }
  tool d10    { type: twist_drill, dia: 10mm, angle: 118deg, max_depth: 40mm, depth_ref: full_dia }
  tool cutoff { type: part_off, width: 3.0mm, max_dia: 50mm, ref_edge: back_edge }
}
profile od_p (side: od) {
  start dia 36mm, z 0mm
  line dia 36mm, z -20mm
}
setup "Op 1" {
  workholding { chuck: hard_3jaw, grip_len: 25mm, jaw_face_z: -65mm }
  datum { work_offset: "G54" }
  safety { safe_index: (dia 140mm, z 40mm), max_spindle: 3000 rpm, jaw_margin: 3mm }
  step "Face" { face { tool: od_r, from_z: 1.0mm, to_z: 0mm, doc: 1.0mm, speed: 200 m/min, feed: 0.2 mm/rev, coolant: flood } }
  step "Rough" { turn_rough { tool: od_r, profile: od_p, doc: 1.5mm, leave_dia: 0.4mm, leave_z: 0.1mm, speed: 200 m/min, feed: 0.2 mm/rev, coolant: flood } }
  step "Finish" { turn_finish { tool: od_f, profile: od_p, speed: 240 m/min, feed: 0.1 mm/rev, coolant: flood } }
  step "Drill" { drill { tool: d10, depth: 15mm, speed: 1500 rpm, feed: 0.15 mm/rev, coolant: flood } }
  step "Part Off" { part_off { tool: cutoff, at_z: -20mm, speed: 120 m/min, feed: 0.08 mm/rev, coolant: flood } }
}
"#;

    for (ctrl, hdr_sig, home_sig, end_sig, forbid_paren) in [
        ("syntec_22ta", "O6001", "G28 U0.", "M30", false),
        ("fanuc_lathe", "O6001", "G28 U0.", "M30", false),
        ("haas_st20", "O06001", "G28 U0.", "M30", false),
        ("siemens_828d_lathe", "; UNREF_LATHE_TEST_TOOL_SETUP.MPF", "SUPA G00 X300. Z300. D0", "M30", true),
        ("okuma_lb3000_ex2", "OTOOL", "G00 X300. Z300.", "M02", false),
    ] {
        let res = compile_program_full(src, Some(ctrl), None, Some(5001), Some(false), Some("standard"));
        assert!(res.ok, "ctrl={ctrl} failed:\n{}", res.validation.format_human());
        let gcv = res.gcode_verification.as_ref().expect("gcode verify");
        assert!(gcv.ok, "ctrl={ctrl} gcode verify failed: {:?}", gcv.issues);

        let setup_nc = res
            .tool_setup_gcode
            .as_deref()
            .unwrap_or_else(|| panic!("ctrl={ctrl} expected tool_setup_gcode to be generated"));

        assert!(setup_nc.contains(hdr_sig), "ctrl={ctrl} missing header '{hdr_sig}':\n{setup_nc}");
        assert!(setup_nc.contains(home_sig), "ctrl={ctrl} missing safe home '{home_sig}':\n{setup_nc}");
        assert!(setup_nc.contains(end_sig), "ctrl={ctrl} missing program end '{end_sig}':\n{setup_nc}");
        assert!(setup_nc.contains("UNREFERENCED TOOLS TO TEACH: 3 OF 4 USED TOOLS"), "ctrl={ctrl} wrong unreferenced count:\n{setup_nc}");
        // od_f was explicitly marked referenced: true, so it must NOT appear in the setup program
        assert!(!setup_nc.contains("OD_F"), "ctrl={ctrl} must skip referenced: true tool od_f:\n{setup_nc}");
        // Tool-specific automatically inferred procedures
        assert!(
            setup_nc.contains("OD_R")
                && setup_nc.contains("RETRACT X ONLY - DO NOT MOVE Z")
                && setup_nc.contains("RETRACT Z ONLY - DO NOT MOVE X")
                && setup_nc.contains("CAM G40 MODE -> SET R=0.00"),
            "ctrl={ctrl} missing OD turn skim-cut + CAM G40 R=0 instructions:\n{setup_nc}"
        );
        assert!(
            setup_nc.contains("D10")
                && setup_nc.contains("NO OD TOUCH NEEDED - TURRET BORE IS ON SPINDLE CENTERLINE")
                && setup_nc.contains("ALWAYS TOUCH DRILL TIP"),
            "ctrl={ctrl} missing centerline drill instruction:\n{setup_nc}"
        );
        assert!(
            setup_nc.contains("CUTOFF") && setup_nc.contains("BACK EDGE OF 3.00MM BLADE"),
            "ctrl={ctrl} missing back_edge blade instruction:\n{setup_nc}"
        );
        assert_eq!(setup_nc.matches("M00").count(), 3, "ctrl={ctrl} expected 3 M00 stops (one per unreferenced tool):\n{setup_nc}");
        if forbid_paren {
            assert!(!setup_nc.contains('(') && !setup_nc.contains(')'), "Siemens setup program must never contain parentheses:\n{setup_nc}");
        }
    }

    // In Probe mode, the same unreferenced tools automatically emit controller tool-setter cycles
    let res_probe = compile_program_with_pickup_mode(
        src,
        Some("syntec_22ta"),
        None,
        Some(5001),
        Some(false),
        Some("standard"),
        Some(true),
        Some("probe"),
    );
    assert!(res_probe.ok, "probe mode failed:\n{}", res_probe.validation.format_human());
    let setup_probe = res_probe.tool_setup_gcode.as_deref().expect("probe setup gcode");
    assert!(setup_probe.contains("AUTO TOOL-SETTER PRESET"), "expected auto tool-setter mode:\n{setup_probe}");
    assert_eq!(setup_probe.matches("G65 P9858").count(), 3, "expected 3 tool-setter macro calls:\n{setup_probe}");
    assert!(!setup_probe.contains("M00"), "auto tool-setter mode should not emit manual M00:\n{setup_probe}");
}

#[test]
fn mill3_unreferenced_tools_emit_companion_setup_program_with_length_and_comp_guidance() {
    let src = r#"
program "Unref_Mill_Test" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (80mm, 60mm, 20mm) }
tools {
  tool fm   { type: face_mill, dia: 40mm, flutes: 4, flute_len: 10mm, reach: 30mm }
  tool em10 { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 35mm, center_cutting: true, comp_mode: wear, referenced: false }
  tool bm6  { type: ball_end_mill, dia: 6mm, flutes: 2, flute_len: 15mm, reach: 30mm, center_cutting: true, length_ref: ball_center, referenced: false }
}
contour outer { rect center: (0mm, 0mm), size: (60mm, 40mm), corner_rad: 5mm }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -12mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top }
  safety { retract_z: 25mm, clearance_z: 5mm }
  step "Face" { face_mill { tool: fm, from_z: 1.0mm, to_z: 0mm, step_down: 1.0mm, step_over: 70%, speed: 3000 rpm, feed: 900 mm/min, coolant: flood } }
  step "Profile" { profile_outside { tool: em10, contour: outer, z_bottom: -8mm, step_down: 4mm, speed: 6000 rpm, feed: 800 mm/min, coolant: flood } }
  step "Ball Groove" { profile_outside { tool: bm6, contour: outer, z_bottom: -2mm, step_down: 2mm, speed: 8000 rpm, feed: 600 mm/min, coolant: flood } }
}
"#;

    for (ctrl, tool_sig, home_sig, end_sig) in [
        ("mitsubishi_m80", "T2 M06", "G91 G28 Z0.", "M30"),
        ("haas_vf2ss", "T2 M06", "G91 G28 Z0.", "M30"),
        ("brother_speedio_s700xd1", "G100 T2", "G91 G28 Z0.", "M30"),
        ("siemens_828d_mill", "T2 D1 M6", "SUPA G00 Z0. D0", "M30"),
        ("okuma_genos_m560v", "T2 M06", "G30 P1", "M02"),
    ] {
        let res = compile_program_full(src, Some(ctrl), None, Some(1001), Some(false), Some("standard"));
        assert!(res.ok, "mill ctrl={ctrl} failed:\n{}", res.validation.format_human());
        let setup_nc = res
            .tool_setup_gcode
            .as_deref()
            .unwrap_or_else(|| panic!("mill ctrl={ctrl} missing tool_setup_gcode"));
        assert!(setup_nc.contains(tool_sig), "mill ctrl={ctrl} missing '{tool_sig}':\n{setup_nc}");
        assert!(setup_nc.contains(home_sig), "mill ctrl={ctrl} missing '{home_sig}':\n{setup_nc}");
        assert!(setup_nc.contains(end_sig), "mill ctrl={ctrl} missing '{end_sig}':\n{setup_nc}");
        assert!(!setup_nc.contains("FM"), "mill ctrl={ctrl} must skip already-referenced fm:\n{setup_nc}");
        assert!(setup_nc.contains("WEAR OFFSET"), "mill ctrl={ctrl} missing wear offset note:\n{setup_nc}");
        assert!(setup_nc.contains("BALL CENTER"), "mill ctrl={ctrl} missing ball_center touch-off note:\n{setup_nc}");
        assert_eq!(setup_nc.matches("M00").count(), 2, "mill ctrl={ctrl} expected 2 M00 stops:\n{setup_nc}");
    }
}

#[test]
fn referenced_tools_emit_no_setup_program_and_invalid_referenced_value_is_rejected() {
    // 1. Default programs emit tool_setup_gcode = None
    let default_src = std::fs::read_to_string("examples/hb401_threaded_body_id_lathe.cnc").expect("read example");
    let res = compile_program_full(&default_src, Some("syntec_22ta"), None, Some(5001), Some(false), Some("standard"));
    assert!(res.ok, "default example failed:\n{}", res.validation.format_human());
    assert!(res.tool_setup_gcode.is_none(), "already-referenced programs must not emit tool_setup_gcode");

    // 2. Non-boolean referenced triggers CNC-T12
    let bad_src = r#"
program "Bad_Ref_Flag" { flavor: lathe, units: metric, material: "6061-T6" }
stock { form: round_bar, dia: dia 30mm, length: 60mm, stick_out: 40mm }
tools {
  tool od_r { type: od_turn, nose_rad: 0.4mm, referenced: "manual" }
}
setup "Op 1" {
  workholding { chuck: hard_3jaw, grip_len: 20mm, jaw_face_z: -40mm }
  datum { work_offset: "G54" }
  safety { safe_index: (dia 100mm, z 30mm), max_spindle: 3000 rpm }
  step "Face" { face { tool: od_r, from_z: 0.5mm, to_z: 0mm, doc: 0.5mm, speed: 200 m/min, feed: 0.15 mm/rev, coolant: flood } }
}
"#;
    let (rep, _) = validate_source(bad_src);
    assert!(
        rep.diagnostics.iter().any(|d| d.code == "CNC-T12" && d.rule == "invalid_tool_referenced"),
        "expected CNC-T12 invalid_tool_referenced, got:\n{}",
        rep.format_human()
    );
}
