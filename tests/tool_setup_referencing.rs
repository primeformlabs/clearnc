//! Integration tests for companion One-Time Tool Setup G-code (`referenced: false`).

use std::collections::HashMap;
use clearnc::{
    compile_program_full, compile_program_with_config, compile_program_with_config_and_pickup,
    compile_program_with_pickup_mode, validate_source, CompileOptions, ToolSetupOptions,
};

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

    // All 5 lathe controller families now emit full semi-auto skim-cut setup cycles with
    // dialect-native headers, safe home, offset cancellation, feed modes, and incremental motion.
    for (ctrl, hdr_sig, home_sig, tool_sig, face_sig, retract_sig, od_sig, end_sig, forbid_paren) in [
        (
            "syntec_22ta",
            "O6001",
            "G28 U0.",
            "T0100 (OD_R - OFFSET 00 CANCELLED FOR SAFE SETUP)",
            "G01 U-45.600 F0.12 (CONTROLLED FACE SKIM PASS)",
            "G01 U71.600 F0.50 (RETRACT X ONLY +15MM RADIAL - Z LOCKED)",
            "G01 W-12.000 F0.12 (CONTROLLED 10.0MM OD SKIM PASS)",
            "M30",
            false,
        ),
        (
            "fanuc_lathe",
            "O6001",
            "G28 U0.",
            "T0100 (OD_R - OFFSET 00 CANCELLED FOR SAFE SETUP)",
            "G01 U-45.600 F0.12 (CONTROLLED FACE SKIM PASS)",
            "G01 U71.600 F0.50 (RETRACT X ONLY +15MM RADIAL - Z LOCKED)",
            "G01 W-12.000 F0.12 (CONTROLLED 10.0MM OD SKIM PASS)",
            "M30",
            false,
        ),
        (
            "haas_st20",
            "O06001",
            "G53 G00 X0.",
            "T0100 (OD_R - OFFSET 00 CANCELLED FOR SAFE SETUP)",
            "G01 U-45.600 F0.12 (CONTROLLED FACE SKIM PASS)",
            "G01 U71.600 F0.50 (RETRACT X ONLY +15MM RADIAL - Z LOCKED)",
            "G01 W-12.000 F0.12 (CONTROLLED 10.0MM OD SKIM PASS)",
            "M30",
            false,
        ),
        (
            "siemens_828d_lathe",
            "%_N_UNREF_LATHE_TEST_TOOL_SETUP_MPF",
            "SUPA G00 X220. Z300. D0",
            "T1 D0 ; OD_R - OFFSET D0 CANCELLED FOR SAFE SETUP",
            "G01 X=IC(-45.600) F0.12 ; CONTROLLED FACE SKIM PASS",
            "G01 X=IC(71.600) F0.50 ; RETRACT X ONLY +15MM RADIAL - Z LOCKED",
            "G01 Z=IC(-12.000) F0.12 ; CONTROLLED 10.0MM OD SKIM PASS",
            "M30",
            true,
        ),
        (
            "okuma_lb3000_ex2",
            "OTOOL",
            "G00 X260. Z300.",
            "T000100 (OD_R - OFFSET 00 CANCELLED FOR SAFE SETUP)",
            "G91\nG01 X-45.600 F0.12 (CONTROLLED FACE SKIM PASS)\nG90",
            "G91\nG01 X71.600 F0.50 (RETRACT X ONLY +15MM RADIAL - Z LOCKED)\nG90",
            "G91\nG01 Z-12.000 F0.12 (CONTROLLED 10.0MM OD SKIM PASS)\nG90",
            "M02",
            false,
        ),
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
        assert!(setup_nc.contains(tool_sig), "ctrl={ctrl} missing offset-cancel tool call '{tool_sig}':\n{setup_nc}");
        assert!(setup_nc.contains(face_sig), "ctrl={ctrl} missing face skim '{face_sig}':\n{setup_nc}");
        assert!(setup_nc.contains(retract_sig), "ctrl={ctrl} missing X-only retract '{retract_sig}':\n{setup_nc}");
        assert!(setup_nc.contains(od_sig), "ctrl={ctrl} missing OD skim '{od_sig}':\n{setup_nc}");
        assert!(setup_nc.contains(end_sig), "ctrl={ctrl} missing program end '{end_sig}':\n{setup_nc}");
        assert!(setup_nc.contains("SEMI-AUTO SKIM-CUT SETUP CYCLE - NATIVE MEASURE"), "ctrl={ctrl} missing auto-skim header:\n{setup_nc}");
        assert!(setup_nc.contains("UNREFERENCED TOOLS TO TEACH: 3 OF 4 USED TOOLS"), "ctrl={ctrl} wrong unreferenced count:\n{setup_nc}");
        assert!(setup_nc.contains("MANUAL ABSOLUTE = ON"), "ctrl={ctrl} missing MANUAL ABSOLUTE reminder:\n{setup_nc}");
        assert!(setup_nc.contains("OFFSET SAFETY:"), "ctrl={ctrl} missing offset highlight safety reminder:\n{setup_nc}");
        assert!(!setup_nc.contains("G96"), "ctrl={ctrl} setup skim must never use G96 CSS:\n{setup_nc}");
        // od_f was explicitly marked referenced: true, so it must NOT appear in the setup program
        assert!(!setup_nc.contains("OD_F"), "ctrl={ctrl} must skip referenced: true tool od_f:\n{setup_nc}");
        assert!(setup_nc.contains("CAM G40 MODE TO SET R=0.00"), "ctrl={ctrl} missing CAM G40 R=0 note:\n{setup_nc}");
        assert!(
            setup_nc.contains("D10")
                && setup_nc.contains("NO OD TOUCH NEEDED - TURRET BORE IS ON SPINDLE CENTERLINE")
                && setup_nc.contains("ALWAYS TOUCH DRILL TIP"),
            "ctrl={ctrl} missing centerline drill instruction:\n{setup_nc}"
        );
        assert!(
            setup_nc.contains("CUTOFF")
                && setup_nc.contains("PROTECT THIN BLADE")
                && setup_nc.contains("BACK EDGE OF 3.00MM BLADE"),
            "ctrl={ctrl} missing back_edge blade instruction:\n{setup_nc}"
        );
        // 3 M00 pauses for Tool 1 (position kiss, Z0 measure, X measure) + 1 for drill + 1 for cutoff = 5
        assert_eq!(setup_nc.matches("M00").count(), 5, "ctrl={ctrl} expected 5 M00 stops:\n{setup_nc}");
        if ctrl == "haas_st20" {
            assert!(setup_nc.contains("G53 G00 Z0."), "Haas must use G53 G00 Z0.:\n{setup_nc}");
            assert!(!setup_nc.contains("G28 U0."), "Haas must not use G28 U0.:\n{setup_nc}");
        }
        if ctrl == "siemens_828d_lathe" {
            assert!(setup_nc.contains("LIMS=1000") && setup_nc.contains("G97 S1000 M3"), "Siemens must use LIMS= and M3:\n{setup_nc}");
            assert!(setup_nc.contains("G94") && setup_nc.contains("G95"), "Siemens must use G94/G95:\n{setup_nc}");
            assert!(!setup_nc.contains("G98") && !setup_nc.contains("G99"), "Siemens must not use G98/G99:\n{setup_nc}");
        }
        if ctrl == "okuma_lb3000_ex2" {
            assert!(setup_nc.contains("G94") && setup_nc.contains("G95"), "Okuma must use G94/G95:\n{setup_nc}");
            assert_eq!(setup_nc.matches("\nG91\n").count(), setup_nc.matches("\nG90\n").count(), "Okuma G91/G90 must be balanced:\n{setup_nc}");
        }
        if forbid_paren {
            // Siemens must never contain parenthetical comments (only IC(...) expression parens)
            for line in setup_nc.lines() {
                let stripped = line.split(';').next().unwrap_or("");
                let without_ic = stripped.replace("=IC(", "=IC_OPEN_");
                assert!(!without_ic.contains('('), "Siemens setup program must never contain parenthetical comments: {line}");
                if let Some(comment) = line.split(';').nth(1) {
                    assert!(!comment.contains('(') && !comment.contains(')'), "Siemens comment must not contain parens: {line}");
                }
            }
        }
    }

    // In Probe mode, dialects distinguish lathe tool-setter arm macros from milling Renishaw macros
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
    assert_eq!(setup_probe.matches("G65 P9011").count(), 3, "lathe probe mode must emit lathe arm macro G65 P9011:\n{setup_probe}");
    assert!(!setup_probe.contains("G65 P9858"), "lathe probe mode must NOT emit milling macro G65 P9858:\n{setup_probe}");
    assert!(!setup_probe.contains("M00"), "auto tool-setter mode should not emit manual M00:\n{setup_probe}");

    // Haas NGC lathe probe mode uses ATP arm M104/M105
    let res_haas_probe = compile_program_with_pickup_mode(
        src,
        Some("haas_st20"),
        None,
        Some(5001),
        Some(false),
        Some("standard"),
        Some(true),
        Some("probe"),
    );
    assert!(res_haas_probe.ok);
    let haas_probe = res_haas_probe.tool_setup_gcode.as_deref().expect("haas probe setup");
    assert_eq!(haas_probe.matches("M104").count(), 3, "Haas lathe probe must extend ATP arm M104:\n{haas_probe}");
    assert_eq!(haas_probe.matches("M105").count(), 3, "Haas lathe probe must retract ATP arm M105:\n{haas_probe}");
    assert!(!haas_probe.contains("G65 P9858"), "Haas lathe probe must not emit milling G65 P9858:\n{haas_probe}");

    // Siemens lathe probe mode uses tool-type-aware non-zero CYCLE982 parameters
    let res_siemens_probe = compile_program_with_pickup_mode(
        src,
        Some("siemens_828d_lathe"),
        None,
        Some(5001),
        Some(false),
        Some("standard"),
        Some(true),
        Some("probe"),
    );
    assert!(res_siemens_probe.ok);
    let siemens_probe = res_siemens_probe.tool_setup_gcode.as_deref().expect("siemens probe setup");
    assert!(!siemens_probe.contains("CYCLE982(1,1,1,0,0,0,0,0,0,0)"), "Siemens must not emit all-zero CYCLE982:\n{siemens_probe}");
    assert!(siemens_probe.contains("CYCLE982(1,1,1,0,1,10,2,0,0,0)"), "Siemens OD turning must emit MVAR=1:\n{siemens_probe}");
    assert!(siemens_probe.contains("CYCLE982(2,1,1,0,1,10,2,0,0,0)"), "Siemens drill must emit MVAR=2:\n{siemens_probe}");
    assert!(siemens_probe.contains("CYCLE982(101,1,1,0,1,10,2,0,0,0)"), "Siemens part_off must emit MVAR=101:\n{siemens_probe}");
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

#[test]
fn syntec_auto_skim_sequences_tools_safely_preserves_z0_on_second_od_and_skims_id_bore() {
    // Declare tools intentionally out-of-order: thread, id_bore, drill, od_f, od_r
    let src = r#"
program "Syntec_Full_Setup_Seq" {
  flavor: lathe
  units: metric
  material: "316L Stainless"
}
stock { form: round_bar, dia: dia 50mm, length: 95mm, stick_out: 70mm }
tools {
  referenced: false
  tool thr   { type: od_thread, nose_rad: 0.2mm, hand: right }
  tool id_b  { type: id_bore, insert: "CCMT09T304", nose_rad: 0.4mm, min_bore: 14mm, max_reach: 35mm, hand: right }
  tool d16   { type: twist_drill, dia: 16mm, angle: 118deg, max_depth: 45mm, depth_ref: full_dia }
  tool od_f  { type: od_turn, insert: "DNMG150404", nose_rad: 0.4mm, hand: right }
  tool od_r  { type: od_turn, insert: "CNMG120408", nose_rad: 0.8mm, hand: right }
}
profile od_p (side: od) {
  start dia 44mm, z 0mm
  line dia 44mm, z -30mm
}
profile id_p (side: id) {
  start dia 20mm, z 0mm
  line dia 20mm, z -20mm
}
setup "Op 1" {
  workholding { chuck: hard_3jaw, grip_len: 25mm, jaw_face_z: -70mm }
  datum { work_offset: "G54", z_zero: finished_front_face }
  safety { safe_index: (dia 150mm, z 40mm), max_spindle: 2800 rpm, jaw_margin: 3mm }
  step "Face & Rough OD" {
    face { tool: od_r, from_z: 1.0mm, to_z: 0mm, doc: 1.0mm, speed: 120 m/min, feed: 0.18 mm/rev, coolant: flood }
    turn_rough { tool: od_r, profile: od_p, doc: 1.5mm, leave_dia: 0.4mm, leave_z: 0.1mm, speed: 120 m/min, feed: 0.18 mm/rev, coolant: flood }
  }
  step "Finish OD" {
    turn_finish { tool: od_f, profile: od_p, speed: 140 m/min, feed: 0.10 mm/rev, coolant: flood }
  }
  step "Drill & Bore" {
    drill { tool: d16, depth: 25mm, speed: 600 rpm, feed: 0.10 mm/rev, coolant: flood }
    bore_rough { tool: id_b, profile: id_p, doc: 1.0mm, leave_dia: 0.2mm, leave_z: 0.05mm, speed: 100 m/min, feed: 0.12 mm/rev, coolant: flood }
  }
  step "Thread" {
    thread { tool: thr, side: od, spec: "M44x1.5", z_start: 0mm, z_end: -18mm, speed: 500 rpm, coolant: flood }
  }
}
"#;
    let res = compile_program_full(src, Some("syntec_22ta"), None, Some(5010), Some(false), Some("standard"));
    assert!(res.ok, "failed:\n{}", res.validation.format_human());
    let setup_nc = res.tool_setup_gcode.as_deref().expect("syntec setup gcode");

    // 1. Smart sequencing: OD_R (1st) -> OD_F (2nd) -> D16 (3rd, before ID_B) -> ID_B (4th) -> THR (5th, last)
    //    AND every tool keeps its EXACT top-level declaration index:
    //    thr=T01, id_b=T02, d16=T03, od_f=T04, od_r=T05 in BOTH setup AND production G-code!
    let p_od_r = setup_nc.find("TOOL 1/5: OD_R - TYPE: OD_TURN, STATION T05, OFFSET 05").expect("OD_R should be setup step 1 with station T05");
    let p_od_f = setup_nc.find("TOOL 2/5: OD_F - TYPE: OD_TURN, STATION T04, OFFSET 04").expect("OD_F should be setup step 2 with station T04");
    let p_d16 = setup_nc.find("TOOL 3/5: D16 - TYPE: TWIST_DRILL, STATION T03, OFFSET 03").expect("D16 should be setup step 3 with station T03");
    let p_id_b = setup_nc.find("TOOL 4/5: ID_B - TYPE: ID_BORE, STATION T02, OFFSET 02").expect("ID_B should be setup step 4 with station T02");
    let p_thr = setup_nc.find("TOOL 5/5: THR - TYPE: OD_THREAD, STATION T01, OFFSET 01").expect("THR should be setup step 5 with station T01");
    assert!(p_od_r < p_od_f && p_od_f < p_d16 && p_d16 < p_id_b && p_id_b < p_thr);
    assert!(setup_nc.contains("T0500 (OD_R - OFFSET 00 CANCELLED FOR SAFE SETUP)"));
    assert!(setup_nc.contains("T0400 (OD_F - OFFSET 00 CANCELLED FOR SAFE SETUP)"));
    assert!(setup_nc.contains("T0300 (D16 - OFFSET 00 CANCELLED FOR SAFE SETUP)"));
    assert!(setup_nc.contains("T0200 (ID_B - OFFSET 00 CANCELLED FOR SAFE SETUP)"));
    assert!(setup_nc.contains("T0100 (THR - OFFSET 00 CANCELLED FOR SAFE SETUP)"));
    let prod_nc = match res.gcode.as_ref().unwrap() {
        clearnc::CompiledGcode::Single(s) => s.clone(),
        clearnc::CompiledGcode::Setups(m) => m.values().cloned().collect::<Vec<_>>().join("\n"),
    };
    assert!(prod_nc.contains("T0505 (OD_R)"), "production G-code must use T0505 for 5th-declared OD_R:\n{prod_nc}");
    assert!(prod_nc.contains("T0404 (OD_F)"), "production G-code must use T0404 for 4th-declared OD_F:\n{prod_nc}");
    assert!(prod_nc.contains("T0303 (D16)"), "production G-code must use T0303 for 3rd-declared D16:\n{prod_nc}");
    assert!(prod_nc.contains("T0202 (ID_B)"), "production G-code must use T0202 for 2nd-declared ID_B:\n{prod_nc}");
    assert!(prod_nc.contains("T0101 (THR)"), "production G-code must use T0101 for 1st-declared THR:\n{prod_nc}");

    // 2. 316L stainless on Ø50mm scales RPM safely to keep dry Vc <= 65 m/min (410 RPM -> Vc=64.4), F0.10, 0.40mm radial DOC
    assert!(setup_nc.contains("G50 S410") && setup_nc.contains("G97 S410 M03"), "expected 316L Ø50 safe S410 M03:\n{setup_nc}");
    assert!(setup_nc.contains("F0.10 (CONTROLLED FACE SKIM PASS)"), "expected 316L F0.10 face skim:\n{setup_nc}");

    // 3. Only ONE face skim in the entire setup program (Tool 2 OD_F must NOT re-face Z0!)
    assert_eq!(
        setup_nc.matches("CONTROLLED FACE SKIM PASS").count(),
        1,
        "only Tool 1 may face-skim Z0:\n{setup_nc}"
    );
    let od_f_block = &setup_nc[p_od_f..p_d16];
    assert!(od_f_block.contains("DO NOT RE-FACE"), "OD_F must preserve Tool 1 Z0:\n{od_f_block}");
    assert!(od_f_block.contains("CONTROLLED 10.0MM OD SKIM PASS"), "OD_F must run OD-only auto skim:\n{od_f_block}");

    // 4. ID boring bar splits radial relief (-U) and axial retract (+W5) before spindle start,
    //    then feeds outward (+U) in free air, bores W-15, and retracts Z only (+W40)
    let id_b_block = &setup_nc[p_id_b..p_thr];
    assert!(
        id_b_block.contains("PILOT HOLE MUST ALREADY BE DRILLED")
            && id_b_block.contains("MIN DIA 14.0MM, MIN DEPTH 16.0MM"),
        "missing pilot hole dia+depth precondition:\n{id_b_block}"
    );
    assert!(id_b_block.contains("FRONT BORE MOUTH EDGE"), "missing mouth-edge positioning prompt:\n{id_b_block}");
    let p_rad_rel = id_b_block.find("G01 U-1.000 F200.").expect("missing split radial relief U-1.000");
    let p_ax_ret = id_b_block.find("G01 W5.000 F200.").expect("missing split axial retract W5.000");
    assert!(p_rad_rel < p_ax_ret, "radial relief U-1.000 must precede axial retract W5.000:\n{id_b_block}");
    assert!(id_b_block.contains("G01 U1.600 F0.25"), "ID bore must feed outward (+U) 0.30mm radial DOC:\n{id_b_block}");
    assert!(id_b_block.contains("G01 W-15.000 F0.10 (CONTROLLED 10.0MM ID BORE SKIM PASS)"), "missing ID bore skim W-15.000:\n{id_b_block}");
    assert!(id_b_block.contains("G01 W40.000 F0.50 (RETRACT Z ONLY +30MM CLEAR - X LOCKED)"), "missing ID Z-only retract:\n{id_b_block}");

    // 5. Threading tool stays strictly static (never starts spindle or emits G01)
    let thr_block = &setup_nc[p_thr..];
    assert!(thr_block.contains("PROTECT 60 DEG TIP"), "threading must stay static:\n{thr_block}");
    assert!(!thr_block.contains("G97") && !thr_block.contains("G01"), "threading must never spin or feed:\n{thr_block}");

    // 6. Strict incremental safety invariant: zero absolute X/Z approach or G00/G96 in motion lines
    for line in setup_nc.lines() {
        let code = line.split('(').next().unwrap_or("").trim();
        assert!(!code.contains("G96"), "setup program must never emit G96 CSS: {line}");
        assert!(!code.contains("G00"), "setup program must never emit G00 rapid toward stock: {line}");
        if code.starts_with("G01") {
            assert!(
                !code.contains('X') && !code.contains('Z'),
                "auto-skim motion must be strictly incremental U/W, never absolute X/Z: {line}"
            );
        }
    }
}

#[test]
fn syntec_auto_skim_edge_cases_jaw_stop_hex_bar_short_stickout_left_hand_and_upright_spindle() {
    // 1. Jaw-stop Z0 + Hex bar + Upright tool mounting (flips spindle to M04!)
    let src_hex_jaw = r#"
program "Syntec_Hex_JawStop" {
  flavor: lathe
  units: metric
  material: "6061-T6"
}
machine { turret: rear_slant, tool_mounting: upright }
stock { form: hex_bar, across_flats: 32mm, length: 80mm, stick_out: 55mm }
tools {
  referenced: false
  tool od_r { type: od_turn, insert: "CNMG120408", nose_rad: 0.8mm, hand: left }
}
profile od_p (side: od) {
  start dia 30mm, z 80mm
  line dia 30mm, z 60mm
}
setup "Op 1" {
  workholding { chuck: hard_3jaw, grip_len: 25mm, jaw_face_z: 25mm }
  datum { work_offset: "G54", z_zero: jaw_stop }
  safety { safe_index: (dia 140mm, z 100mm), max_spindle: 2500 rpm, jaw_margin: 3mm }
  step "Rough" {
    turn_rough { tool: od_r, profile: od_p, doc: 1.0mm, speed: 180 m/min, feed: 0.15 mm/rev, coolant: flood }
  }
}
"#;
    let res_hj = compile_program_full(src_hex_jaw, Some("syntec_22ta"), None, Some(5020), Some(false), Some("standard"));
    assert!(res_hj.ok, "hex/jaw_stop failed:\n{}", res_hj.validation.format_human());
    let nc_hj = res_hj.tool_setup_gcode.as_deref().expect("setup gcode");
    assert!(nc_hj.contains("HEX BAR: ROTATE CHUCK BY HAND TO HIGH CORNER"), "missing hex corner prompt:\n{nc_hj}");
    assert!(nc_hj.contains("CHUCK JAW STOP BACK FACE Z0"), "missing jaw_stop Z0 prompt:\n{nc_hj}");
    assert!(!nc_hj.contains("CONTROLLED FACE SKIM PASS"), "jaw_stop Z0 must skip face skim:\n{nc_hj}");
    assert!(nc_hj.contains("G50 S600") && nc_hj.contains("G97 S600 M04"), "hex bar + upright mounting must cap S600 and use M04:\n{nc_hj}");
    assert!(nc_hj.contains("CONTROLLED 10.0MM OD SKIM PASS"), "should still run OD auto-skim:\n{nc_hj}");

    // 2. Short stick-out (18mm with 15mm setup jaw margin -> < 6mm available -> automatic static fallback)
    let src_short = r#"
program "Syntec_Short_Stickout" {
  flavor: lathe
  units: metric
  material: "1018 Steel"
}
stock { form: round_bar, dia: dia 40mm, length: 40mm, stick_out: 18mm }
tools {
  referenced: false
  tool od_r { type: od_turn, insert: "CNMG120408", nose_rad: 0.8mm, hand: right }
}
setup "Op 1" {
  workholding { chuck: hard_3jaw, grip_len: 20mm, jaw_face_z: -18mm }
  datum { work_offset: "G54", z_zero: finished_front_face }
  safety { safe_index: (dia 140mm, z 40mm), max_spindle: 2500 rpm, jaw_margin: 2mm }
  step "Face" {
    face { tool: od_r, from_z: 0.5mm, to_z: 0mm, doc: 0.5mm, speed: 150 m/min, feed: 0.15 mm/rev, coolant: flood }
  }
}
"#;
    let res_short = compile_program_full(src_short, Some("syntec_22ta"), None, Some(5021), Some(false), Some("standard"));
    assert!(res_short.ok, "short stickout failed:\n{}", res_short.validation.format_human());
    let nc_short = res_short.tool_setup_gcode.as_deref().expect("setup gcode");
    assert!(nc_short.contains("AUTO-SKIM SKIPPED: SHORT STICK-OUT"), "must fall back on short stick-out:\n{nc_short}");
    assert!(!nc_short.contains("G01"), "static fallback must emit zero G01 cutting motion:\n{nc_short}");

    // 3. Left-hand OD tool on RearSlant+Inverted (effective hand Left -> back-turning -> static fallback)
    let src_lh = r#"
program "Syntec_LeftHand_Fallback" {
  flavor: lathe
  units: metric
  material: "6061-T6"
}
stock { form: round_bar, dia: dia 40mm, length: 80mm, stick_out: 60mm }
tools {
  referenced: false
  tool od_lh { type: od_turn, insert: "CNMG120408", nose_rad: 0.8mm, hand: left }
}
setup "Op 1" {
  workholding { chuck: hard_3jaw, grip_len: 20mm, jaw_face_z: -60mm }
  datum { work_offset: "G54", z_zero: finished_front_face }
  safety { safe_index: (dia 140mm, z 40mm), max_spindle: 2500 rpm, jaw_margin: 3mm }
  step "Face" {
    face { tool: od_lh, from_z: 0.5mm, to_z: 0mm, doc: 0.5mm, speed: 200 m/min, feed: 0.15 mm/rev, coolant: flood }
  }
}
"#;
    let res_lh = compile_program_full(src_lh, Some("syntec_22ta"), None, Some(5022), Some(false), Some("standard"));
    assert!(res_lh.ok, "left-hand fallback failed:\n{}", res_lh.validation.format_human());
    let nc_lh = res_lh.tool_setup_gcode.as_deref().expect("setup gcode");
    assert!(nc_lh.contains("AUTO-SKIM SKIPPED: LEFT-HAND OR NEUTRAL OD TOOL"), "left-hand tool must fall back to static:\n{nc_lh}");
    assert!(!nc_lh.contains("G01"), "left-hand fallback must emit zero G01 cutting motion:\n{nc_lh}");
}

#[test]
fn declared_tool_order_governs_t_numbers_even_when_executed_out_of_order_or_with_unused_tools() {
    // Declare 6 tools A..F, use E (5th) first, B (2nd) second, C (3rd) third; leave A, D, F unused!
    // Must assign E=T05, B=T02, C=T03 in BOTH production G-code and companion setup G-code.
    let lathe_src = r#"
program "Declared_Order_Lathe" {
  flavor: lathe
  units: metric
  material: "6061-T6"
}
stock { form: round_bar, dia: dia 40mm, length: 90mm, stick_out: 65mm }
tools {
  referenced: false
  tool tool_a { type: od_groove,   width: 3.0mm, max_depth: 8mm }
  tool tool_b { type: twist_drill, dia: 10mm, angle: 118deg, max_depth: 40mm }
  tool tool_c { type: part_off,    width: 3.0mm, max_dia: 50mm }
  tool tool_d { type: od_thread,   nose_rad: 0.2mm }
  tool tool_e { type: od_turn,     insert: "CNMG120408", nose_rad: 0.8mm, hand: right }
  tool tool_f { type: od_turn,     insert: "DNMG150404", nose_rad: 0.4mm, hand: right }
}
profile od_p (side: od) {
  start dia 36mm, z 0mm
  line dia 36mm, z -20mm
}
setup "Op 1" {
  workholding { chuck: hard_3jaw, grip_len: 25mm, jaw_face_z: -65mm }
  datum { work_offset: "G54" }
  safety { safe_index: (dia 140mm, z 40mm), max_spindle: 3000 rpm, jaw_margin: 3mm }
  step "Use E then B then C" {
    face { tool: tool_e, from_z: 1.0mm, to_z: 0mm, doc: 1.0mm, speed: 200 m/min, feed: 0.2 mm/rev, coolant: flood }
    turn_rough { tool: tool_e, profile: od_p, doc: 1.5mm, speed: 200 m/min, feed: 0.2 mm/rev, coolant: flood }
    drill { tool: tool_b, depth: 15mm, speed: 1500 rpm, feed: 0.15 mm/rev, coolant: flood }
    part_off { tool: tool_c, at_z: -20mm, speed: 120 m/min, feed: 0.08 mm/rev, coolant: flood }
  }
}
"#;
    let res = compile_program_full(lathe_src, Some("syntec_22ta"), None, Some(5030), Some(false), Some("standard"));
    assert!(res.ok, "lathe failed:\n{}", res.validation.format_human());
    assert!(res.gcode_verification.as_ref().unwrap().ok);
    let prod = match res.gcode.as_ref().unwrap() {
        clearnc::CompiledGcode::Single(s) => s.clone(),
        clearnc::CompiledGcode::Setups(m) => m.values().cloned().collect::<Vec<_>>().join("\n"),
    };
    let setup = res.tool_setup_gcode.as_deref().expect("setup gcode");

    assert!(prod.contains("T0505 (TOOL_E)"), "5th declared tool_e must be T0505:\n{prod}");
    assert!(prod.contains("T0202 (TOOL_B)"), "2nd declared tool_b must be T0202:\n{prod}");
    assert!(prod.contains("T0303 (TOOL_C)"), "3rd declared tool_c must be T0303:\n{prod}");
    assert!(!prod.contains("T0101"), "unused 1st tool_a must not make tool_e become T0101:\n{prod}");

    assert!(setup.contains("T0500 (TOOL_E") && setup.contains("STATION T05, OFFSET 05"), "setup must assign T05 to tool_e:\n{setup}");
    assert!(setup.contains("T0200 (TOOL_B") && setup.contains("STATION T02, OFFSET 02"), "setup must assign T02 to tool_b:\n{setup}");
    assert!(setup.contains("T0300 (TOOL_C") && setup.contains("STATION T03, OFFSET 03"), "setup must assign T03 to tool_c:\n{setup}");
    assert!(!setup.contains("T0100"), "unused 1st tool_a must not appear as T0100 in setup:\n{setup}");

    // Same contract on 3-Axis Mill: declare 5 tools, execute 5th first then 2nd then 3rd!
    let mill_src = r#"
program "Declared_Order_Mill3" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (80mm, 60mm, 20mm) }
tools {
  referenced: false
  tool t_unused1 { type: ball_end_mill, dia: 6mm, flutes: 2, flute_len: 15mm, reach: 30mm, center_cutting: true }
  tool t_em10    { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 35mm, center_cutting: true }
  tool t_d6      { type: twist_drill,   dia: 6mm,  flute_len: 30mm, reach: 40mm, max_depth: 25mm }
  tool t_unused4 { type: chamfer_mill,  dia: 8mm,  flute_len: 10mm, reach: 25mm }
  tool t_fm      { type: face_mill,     dia: 40mm, flutes: 4, flute_len: 10mm, reach: 30mm }
}
contour outer { rect center: (0mm, 0mm), size: (60mm, 40mm), corner_rad: 5mm }
points holes { (-15mm, 0mm), (15mm, 0mm) }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -12mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top }
  safety { retract_z: 25mm, clearance_z: 5mm }
  step "Use 5th then 2nd then 3rd" {
    face_mill { tool: t_fm, from_z: 1.0mm, to_z: 0mm, step_down: 1.0mm, step_over: 70%, speed: 3000 rpm, feed: 900 mm/min, coolant: flood }
    profile_outside { tool: t_em10, contour: outer, z_bottom: -6mm, step_down: 3mm, speed: 6000 rpm, feed: 800 mm/min, coolant: flood }
    drill { tool: t_d6, at: holes, depth: 10mm, speed: 4000 rpm, feed: 400 mm/min, coolant: flood }
  }
}
"#;
    let mres = compile_program_full(mill_src, Some("mitsubishi_m80"), None, Some(1030), Some(false), Some("standard"));
    assert!(mres.ok, "mill3 failed:\n{}", mres.validation.format_human());
    assert!(mres.gcode_verification.as_ref().unwrap().ok);
    let mprod = match mres.gcode.as_ref().unwrap() {
        clearnc::CompiledGcode::Single(s) => s.clone(),
        clearnc::CompiledGcode::Setups(m) => m.values().cloned().collect::<Vec<_>>().join("\n"),
    };
    let msetup = mres.tool_setup_gcode.as_deref().expect("mill setup gcode");

    assert!(mprod.contains("T05 M06") && mprod.contains("G43 H05"), "5th declared t_fm must be T05/H05:\n{mprod}");
    assert!(mprod.contains("T02 M06") && mprod.contains("G43 H02"), "2nd declared t_em10 must be T02/H02:\n{mprod}");
    assert!(mprod.contains("T03 M06") && mprod.contains("G43 H03"), "3rd declared t_d6 must be T03/H03:\n{mprod}");
    assert!(!mprod.contains("T01 M06"), "unused 1st tool must not make t_fm become T01:\n{mprod}");

    assert!(msetup.contains("T5 M06 (T_FM)") && msetup.contains("H05"), "mill setup must assign T5/H05 to t_fm:\n{msetup}");
    assert!(msetup.contains("T2 M06 (T_EM10)") && msetup.contains("H02"), "mill setup must assign T2/H02 to t_em10:\n{msetup}");
    assert!(msetup.contains("T3 M06 (T_D6)") && msetup.contains("H03"), "mill setup must assign T3/H03 to t_d6:\n{msetup}");
}

#[test]
fn explicit_tool_station_pocket_index_and_offset_match_loaded_machine_locations_and_validate() {
    // 1. Lathe: tools loaded on turret at stations 8, 3, and 11 (with decoupled offset 21 on T11),
    //    plus an unnumbered tool that must skip claimed numbers without colliding!
    let lathe_src = r#"
program "Loaded_Turret_Stations" {
  flavor: lathe
  units: metric
  material: "6061-T6"
}
stock { form: round_bar, dia: dia 40mm, length: 90mm, stick_out: 65mm }
tools {
  referenced: false
  tool cutoff { station: 11, offset: 21, type: part_off,    width: 3.0mm, max_dia: 50mm }
  tool d10    { index: 3,               type: twist_drill, dia: 10mm, angle: 118deg, max_depth: 40mm }
  tool od_r   { station: 8,             type: od_turn,     insert: "CNMG120408", nose_rad: 0.8mm, hand: right }
}
profile od_p (side: od) {
  start dia 36mm, z 0mm
  line dia 36mm, z -20mm
}
setup "Op 1" {
  workholding { chuck: hard_3jaw, grip_len: 25mm, jaw_face_z: -65mm }
  datum { work_offset: "G54" }
  safety { safe_index: (dia 140mm, z 40mm), max_spindle: 3000 rpm, jaw_margin: 3mm }
  step "Machine" {
    face { tool: od_r, from_z: 1.0mm, to_z: 0mm, doc: 1.0mm, speed: 200 m/min, feed: 0.2 mm/rev, coolant: flood }
    turn_rough { tool: od_r, profile: od_p, doc: 1.5mm, speed: 200 m/min, feed: 0.2 mm/rev, coolant: flood }
    drill { tool: d10, depth: 15mm, speed: 1500 rpm, feed: 0.15 mm/rev, coolant: flood }
    part_off { tool: cutoff, at_z: -20mm, speed: 120 m/min, feed: 0.08 mm/rev, coolant: flood }
  }
}
"#;
    let res = compile_program_full(lathe_src, Some("syntec_22ta"), None, Some(5040), Some(false), Some("standard"));
    assert!(res.ok, "explicit lathe stations failed:\n{}", res.validation.format_human());
    assert!(res.gcode_verification.as_ref().unwrap().ok);
    let prod = match res.gcode.as_ref().unwrap() {
        clearnc::CompiledGcode::Single(s) => s.clone(),
        clearnc::CompiledGcode::Setups(m) => m.values().cloned().collect::<Vec<_>>().join("\n"),
    };
    let setup = res.tool_setup_gcode.as_deref().expect("setup gcode");

    assert!(prod.contains("T0808 (OD_R)"), "expected T0808 for station: 8 od_r:\n{prod}");
    assert!(prod.contains("T0303 (D10)"), "expected T0303 for index: 3 d10:\n{prod}");
    assert!(prod.contains("T1121 (CUTOFF)"), "expected T1121 for station: 11 offset: 21 cutoff:\n{prod}");

    // Syntec setup sequences OD_R first, yet MUST preserve station T08 / T03 / T11 (offset 21)!
    assert!(setup.contains("TOOL 1/3: OD_R - TYPE: OD_TURN, STATION T08, OFFSET 08") && setup.contains("T0800 (OD_R"), "setup OD_R must keep T08:\n{setup}");
    assert!(setup.contains("TOOL 2/3: D10 - TYPE: TWIST_DRILL, STATION T03, OFFSET 03") && setup.contains("T0300 (D10"), "setup D10 must keep T03:\n{setup}");
    assert!(setup.contains("TOOL 3/3: CUTOFF - TYPE: PART_OFF, STATION T11, OFFSET 21") && setup.contains("T1100 (CUTOFF"), "setup CUTOFF must keep T11/21:\n{setup}");

    // 2. Mill: mix of explicit pocket/index and auto-numbered tool (auto skips claimed pocket 2!)
    let mill_src = r#"
program "Loaded_Mill_Pockets" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (80mm, 60mm, 20mm) }
tools {
  referenced: false
  tool fm   { pocket: 2,  type: face_mill,     dia: 40mm, flutes: 4, flute_len: 10mm, reach: 30mm }
  tool em10 {             type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 35mm, center_cutting: true }
  tool d6   { tool_number: 14, h_offset: 24, type: twist_drill, dia: 6mm, flute_len: 30mm, reach: 40mm, max_depth: 25mm }
}
contour outer { rect center: (0mm, 0mm), size: (60mm, 40mm), corner_rad: 5mm }
points holes { (-15mm, 0mm), (15mm, 0mm) }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -12mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top }
  safety { retract_z: 25mm, clearance_z: 5mm }
  step "Cut" {
    face_mill { tool: fm, from_z: 1.0mm, to_z: 0mm, step_down: 1.0mm, step_over: 70%, speed: 3000 rpm, feed: 900 mm/min, coolant: flood }
    profile_outside { tool: em10, contour: outer, z_bottom: -6mm, step_down: 3mm, speed: 6000 rpm, feed: 800 mm/min, coolant: flood }
    drill { tool: d6, at: holes, depth: 10mm, speed: 4000 rpm, feed: 400 mm/min, coolant: flood }
  }
}
"#;
    let mres = compile_program_full(mill_src, Some("mitsubishi_m80"), None, Some(1040), Some(false), Some("standard"));
    assert!(mres.ok, "explicit mill pockets failed:\n{}", mres.validation.format_human());
    assert!(mres.gcode_verification.as_ref().unwrap().ok);
    let mprod = match mres.gcode.as_ref().unwrap() {
        clearnc::CompiledGcode::Single(s) => s.clone(),
        clearnc::CompiledGcode::Setups(m) => m.values().cloned().collect::<Vec<_>>().join("\n"),
    };
    let msetup = mres.tool_setup_gcode.as_deref().expect("mill setup gcode");
    assert!(mprod.contains("T02 M06 (FM)") && mprod.contains("G43 H02"), "fm must be T02/H02:\n{mprod}");
    // em10 is 2nd declared, but pocket 2 is already claimed by fm -> auto-assigns free pocket 1!
    assert!(mprod.contains("T01 M06 (EM10)") && mprod.contains("G43 H01"), "auto em10 must avoid claimed T02 and take T01:\n{mprod}");
    assert!(mprod.contains("T14 M06 (D6)") && mprod.contains("G43 H24"), "d6 must be T14/H24:\n{mprod}");
    assert!(msetup.contains("T14 M06 (D6)") && msetup.contains("H24"), "mill setup must match T14/H24:\n{msetup}");

    // 3. Validation CNC-T13 catches duplicate station, conflicting aliases, and invalid numbers
    let bad_stations = r#"
program "Bad_Tool_Stations" { flavor: lathe, units: metric, material: "6061-T6" }
stock { form: round_bar, dia: dia 40mm, length: 80mm, stick_out: 50mm }
tools {
  tool a { station: 5, type: od_turn, nose_rad: 0.8mm }
  tool b { station: 5, type: od_turn, nose_rad: 0.4mm }
  tool c { station: 3, pocket: 4, type: twist_drill, dia: 10mm }
  tool d { station: 0, type: part_off, width: 3mm }
}
setup "Op 1" {
  workholding { chuck: hard_3jaw, grip_len: 20mm, jaw_face_z: -50mm }
  datum { work_offset: "G54" }
  safety { safe_index: (dia 140mm, z 40mm), max_spindle: 2500 rpm }
  step "Face" { face { tool: a, from_z: 0.5mm, to_z: 0mm, doc: 0.5mm, speed: 200 m/min, feed: 0.15 mm/rev, coolant: flood } }
}
"#;
    let (rep, _) = validate_source(bad_stations);
    assert!(rep.diagnostics.iter().any(|d| d.code == "CNC-T13" && d.rule == "duplicate_tool_station"), "missing duplicate_tool_station:\n{}", rep.format_human());
    assert!(rep.diagnostics.iter().any(|d| d.code == "CNC-T13" && d.rule == "conflicting_tool_number"), "missing conflicting_tool_number:\n{}", rep.format_human());
    assert!(rep.diagnostics.iter().any(|d| d.code == "CNC-T13" && d.rule == "invalid_tool_number"), "missing invalid_tool_number:\n{}", rep.format_human());
}

#[test]
fn m80_bug_report_g43_combines_with_z_after_xy_and_explicit_pockets_beat_default_crib_and_catch_duplicates() {
    use std::collections::HashMap;
    use clearnc::{compile_program_with_config, CompileOptions, ToolSlot};

    // Bug 1 + Bug 2A: M80 program with spot_10 (pocket 5), em_4 (pocket 4), em_6 (pocket 6)
    // compiled while a background Tool Crib tries to map em_6 -> T04 H04 D04 (default EM-6 pocket 4).
    let src = r#"
program "M80_Bug_Report_Repro" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (100mm, 100mm, 20mm) }
tools {
  tool em_4    { pocket: 4, type: flat_end_mill, dia: 4mm, flutes: 3, flute_len: 12mm, reach: 20mm, center_cutting: true, comp_mode: wear }
  tool spot_10 { pocket: 5, type: spot_drill,    dia: 10mm, flute_len: 20mm, reach: 30mm }
  tool em_6    { pocket: 6, type: flat_end_mill, dia: 6mm, flutes: 3, flute_len: 16mm, reach: 25mm, center_cutting: true, comp_mode: wear }
}
contour p4 { rect center: (-20mm, 0mm), size: (20mm, 20mm), corner_rad: 3mm }
contour p6 { rect center: (20mm, 0mm),  size: (24mm, 24mm), corner_rad: 4mm }
points hole_pt { (0mm, 35mm) }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -12mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 3mm }
  step "Spot" {
    spot_drill { tool: spot_10, at: hole_pt, depth: 2.0mm, speed: 1830 rpm, feed: 200 mm/min, coolant: flood }
  }
  step "Profile EM4" {
    profile_inside { tool: em_4, contour: p4, z_bottom: -4mm, step_down: 2mm, speed: 8000 rpm, feed: 600 mm/min, coolant: flood }
  }
  step "Profile EM6" {
    profile_inside { tool: em_6, contour: p6, z_bottom: -4mm, step_down: 2mm, speed: 7000 rpm, feed: 700 mm/min, coolant: flood }
  }
}
"#;
    let mut crib_map: HashMap<String, ToolSlot> = HashMap::new();
    // Simulate Studio's default Tool Crib matching em_6 -> EM-6 (pocket 4)!
    crib_map.insert("em_6".into(), ToolSlot::simple(4));

    let mut opts = CompileOptions::default();
    opts.controller = Some("mitsubishi_m80".into());
    opts.tooling_map = Some(crib_map);
    opts.optimize_tool_changes = Some(false);
    let res = compile_program_with_config(src, &opts);
    assert!(res.ok, "M80 repro compile failed:\n{}", res.validation.format_human());
    assert!(res.gcode_verification.as_ref().unwrap().ok, "gcode verify failed: {:?}", res.gcode_verification);

    let nc = match res.gcode.as_ref().unwrap() {
        clearnc::CompiledGcode::Single(s) => s.clone(),
        clearnc::CompiledGcode::Setups(m) => m.values().cloned().collect::<Vec<_>>().join("\n"),
    };

    // Bug 1 check: exact M80-safe sequence (XY first, then combined G00 G43 H05 Z30., then M08)
    assert!(
        nc.contains("T05 M06 (SPOT_10)\nS1830 M03\nG00 X0. Y35.\nG00 G43 H05 Z30.\nM08"),
        "Expected M80-safe XY-first + combined G00 G43 H05 Z30. sequence:\n{nc}"
    );
    // Never any standalone G43 H.. line without Z!
    for line in nc.lines() {
        let code = line.split('(').next().unwrap_or("").trim();
        if code.contains("G43") {
            assert!(code.contains('Z'), "Found unsafe standalone G43 without Z: {line}");
        }
    }

    // Bug 2A check: explicit pocket: 6 on em_6 MUST beat background crib T04 -> T04 for em_4, T06 for em_6!
    assert!(nc.contains("T04 M06 (EM_4)") && nc.contains("G00 G43 H04 Z30.") && nc.contains("G41 D04"), "em_4 must keep T04/H04/D04:\n{nc}");
    assert!(nc.contains("T06 M06 (EM_6)") && nc.contains("G00 G43 H06 Z30.") && nc.contains("G41 D06"), "em_6 explicit pocket 6 must win over crib T04:\n{nc}");

    // Bug 2B check: if tools have NO explicit pocket in source and external tooling_map maps BOTH em_4 and em_6 to T04,
    // final resolved validation MUST reject with CNC-T13 duplicate_tool_station!
    let unnumbered_src = src.replace("pocket: 4, ", "").replace("pocket: 6, ", "");
    let mut colliding_crib: HashMap<String, ToolSlot> = HashMap::new();
    colliding_crib.insert("em_4".into(), ToolSlot::simple(4));
    colliding_crib.insert("em_6".into(), ToolSlot::simple(4));
    let mut bad_opts = CompileOptions::default();
    bad_opts.controller = Some("mitsubishi_m80".into());
    bad_opts.tooling_map = Some(colliding_crib);
    bad_opts.optimize_tool_changes = Some(false);
    let bad_res = compile_program_with_config(&unnumbered_src, &bad_opts);
    assert!(!bad_res.ok, "Colliding tooling_map T04 for em_4 & em_6 MUST fail with CNC-T13!");
    assert!(
        bad_res.validation.diagnostics.iter().any(|d| d.code == "CNC-T13" && d.rule == "duplicate_tool_station"),
        "Expected CNC-T13 duplicate_tool_station, got:\n{}",
        bad_res.validation.format_human()
    );
}


#[test]
fn od_face_skim_crosses_centerline_for_40_50_100_solid_and_tubular_stock_with_exact_x_cancellation() {
    // Helper: parse incremental diameter delta (U, X=IC(..), or G91 X..) from every G01 line up to OD skim
    fn extract_x_deltas_until_od_skim(nc: &str) -> Vec<f64> {
        let mut out = Vec::new();
        let mut in_g91 = false;
        for line in nc.lines() {
            if line.contains("OD SKIM PASS") {
                break;
            }
            let code = if line.contains("=IC(") {
                line.split(';').next().unwrap_or("").trim()
            } else {
                line.split('(').next().unwrap_or("").split(';').next().unwrap_or("").trim()
            };
            if code == "G91" {
                in_g91 = true;
                continue;
            }
            if code == "G90" {
                in_g91 = false;
                continue;
            }
            if !code.starts_with("G01") {
                continue;
            }
            for tok in code.split_whitespace() {
                if let Some(rest) = tok.strip_prefix("U") {
                    if let Ok(v) = rest.parse::<f64>() {
                        out.push(v);
                    }
                } else if let Some(rest) = tok.strip_prefix("X=IC(").and_then(|s| s.strip_suffix(')')) {
                    if let Ok(v) = rest.parse::<f64>() {
                        out.push(v);
                    }
                } else if in_g91 {
                    if let Some(rest) = tok.strip_prefix('X') {
                        if let Ok(v) = rest.parse::<f64>() {
                            out.push(v);
                        }
                    }
                }
            }
        }
        out
    }

    // 1. Solid bars: Ø40 (R0.8), Ø50 (R0.4), Ø100 (R0.8) across Syntec, Siemens, and Okuma
    for (dia, nr, mat, max_vc) in [
        (40.0, 0.8, "6061-T6", 150.0),
        (50.0, 0.4, "1018 Steel", 90.0),
        (100.0, 0.8, "316L Stainless", 65.0),
    ] {
        let src = format!(
            r#"
program "Face_Centerline_D{dia:.0}" {{
  flavor: lathe
  units: metric
  material: "{mat}"
}}
stock {{ form: round_bar, dia: dia {dia:.1}mm, length: 90mm, stick_out: 65mm }}
tools {{
  referenced: false
  tool od_r {{ type: od_turn, insert: "CNMG120408", nose_rad: {nr:.2}mm, hand: right }}
}}
setup "Op 1" {{
  workholding {{ chuck: hard_3jaw, grip_len: 25mm, jaw_face_z: -65mm }}
  datum {{ work_offset: "G54" }}
  safety {{ safe_index: (dia 220mm, z 40mm), max_spindle: 3000 rpm, jaw_margin: 3mm }}
  step "Face" {{ face {{ tool: od_r, from_z: 1.0mm, to_z: 0mm, doc: 1.0mm, speed: 120 m/min, feed: 0.15 mm/rev, coolant: flood }} }}
}}
"#
        );
        let expected_od_dia_doc = if mat.contains("316") { 0.8_f64 } else { 1.0_f64 };
        let expected_past_center = (2.0_f64 * nr).clamp(1.0, 2.4);

        for ctrl in ["syntec_22ta", "siemens_828d_lathe", "okuma_lb3000_ex2"] {
            let res = compile_program_full(&src, Some(ctrl), None, Some(5100), Some(false), Some("standard"));
            assert!(res.ok, "dia={dia} ctrl={ctrl} failed:\n{}", res.validation.format_human());
            let nc = res.tool_setup_gcode.as_deref().expect("setup gcode");
            let deltas = extract_x_deltas_until_od_skim(nc);
            // Expect 5 X moves: +4.0 back-off, -(4+D+past), +(D+past+30), -26.0, -(4+od_dia_doc)
            assert_eq!(deltas.len(), 5, "dia={dia} ctrl={ctrl} expected 5 X deltas, got {deltas:?}:\n{nc}");
            let x_after_face = dia + deltas[0] + deltas[1];
            assert!(
                x_after_face < 0.0 && (x_after_face + expected_past_center).abs() < 1e-3,
                "dia={dia} ctrl={ctrl} face skim must cross past X0 to -{expected_past_center:.2}, got X={x_after_face:.3}"
            );
            let net_x: f64 = deltas.iter().sum();
            assert!(
                (net_x + expected_od_dia_doc).abs() < 1e-3,
                "dia={dia} ctrl={ctrl} X cancellation into OD skim failed: net_x={net_x:.4} vs -{expected_od_dia_doc:.4}"
            );
            // Verify RPM scales safely with stock diameter to respect dry Vc cap and <= 1200 RPM
            let g97_rpm: f64 = nc
                .lines()
                .find_map(|l| {
                    let code = l.split('(').next().unwrap_or("").split(';').next().unwrap_or("");
                    if code.contains("G97") {
                        code.split_whitespace()
                            .find_map(|w| w.strip_prefix('S').and_then(|n| n.parse::<f64>().ok()))
                    } else {
                        None
                    }
                })
                .expect("G97 S word");
            let vc = std::f64::consts::PI * dia * g97_rpm / 1000.0;
            assert!(
                g97_rpm <= 1200.0 && vc <= max_vc + 0.5,
                "dia={dia} mat={mat} ctrl={ctrl}: RPM={g97_rpm} gives Vc={vc:.1} > cap {max_vc}"
            );
        }
    }

    // 2. Tubular / pre-bored stock: OD 60mm, pre_bore 24mm -> stops at X = 22.0 (1mm past bore wall), X cancels cleanly!
    let tube_src = r#"
program "Face_Tube_D60_ID24" {
  flavor: lathe
  units: metric
  material: "1018 Steel"
}
stock { form: round_bar, dia: dia 60mm, pre_bore: dia 24mm, length: 90mm, stick_out: 65mm }
tools {
  referenced: false
  tool od_r { type: od_turn, insert: "CNMG120408", nose_rad: 0.8mm, hand: right }
}
setup "Op 1" {
  workholding { chuck: hard_3jaw, grip_len: 25mm, jaw_face_z: -65mm }
  datum { work_offset: "G54" }
  safety { safe_index: (dia 160mm, z 40mm), max_spindle: 3000 rpm, jaw_margin: 3mm }
  step "Face" { face { tool: od_r, from_z: 1.0mm, to_z: 0mm, doc: 1.0mm, speed: 150 m/min, feed: 0.15 mm/rev, coolant: flood } }
}
"#;
    let tres = compile_program_full(tube_src, Some("fanuc_lathe"), None, Some(5105), Some(false), Some("standard"));
    assert!(tres.ok, "tube failed:\n{}", tres.validation.format_human());
    let tnc = tres.tool_setup_gcode.as_deref().expect("tube setup gcode");
    assert!(tnc.contains("TUBE / PRE-BORED BAR OD 60.00MM / ID 24.00MM"), "missing tube stock header:\n{tnc}");
    let tdeltas = extract_x_deltas_until_od_skim(tnc);
    assert_eq!(tdeltas.len(), 5, "expected 5 X deltas on tube:\n{tnc}");
    let x_after_tube_face = 60.0 + tdeltas[0] + tdeltas[1];
    assert!(
        (x_after_tube_face - 22.0).abs() < 1e-3,
        "tubular face skim should stop at X=22.0 (ID-2mm), got X={x_after_tube_face:.3}"
    );
    let tube_net_x: f64 = tdeltas.iter().sum();
    assert!(
        (tube_net_x + 1.0).abs() < 1e-3,
        "tubular X cancellation into OD skim failed: net_x={tube_net_x:.4}"
    );
}

#[test]
fn id_boring_auto_skim_splits_radial_and_axial_relief_across_dialects_and_distinguishes_tubular_stock() {
    let tube_bore_src = r#"
program "Tube_ID_Bore_Skim" {
  flavor: lathe
  units: metric
  material: "6061-T6"
}
stock { form: round_bar, dia: dia 50mm, pre_bore: dia 20mm, length: 90mm, stick_out: 65mm }
tools {
  referenced: false
  tool id_b { type: id_bore, insert: "CCMT09T304", nose_rad: 0.4mm, min_bore: 14mm, max_reach: 35mm, hand: right }
}
profile id_p (side: id) {
  start dia 24mm, z 0mm
  line dia 24mm, z -20mm
}
setup "Op 1" {
  workholding { chuck: hard_3jaw, grip_len: 25mm, jaw_face_z: -65mm }
  datum { work_offset: "G54" }
  safety { safe_index: (dia 150mm, z 40mm), max_spindle: 3000 rpm, jaw_margin: 3mm }
  step "Bore" { bore_rough { tool: id_b, profile: id_p, doc: 1.0mm, speed: 160 m/min, feed: 0.12 mm/rev, coolant: flood } }
}
"#;

    for (ctrl, rad_sig, ax_sig, doc_sig, bore_sig) in [
        (
            "haas_st20",
            "G01 U-1.000 F200.",
            "G01 W5.000 F200.",
            "G01 U1.600 F0.25",
            "G01 W-15.000 F0.10",
        ),
        (
            "siemens_828d_lathe",
            "G01 X=IC(-1.000) F200.",
            "G01 Z=IC(5.000) F200.",
            "G01 X=IC(1.600) F0.25",
            "G01 Z=IC(-15.000) F0.10",
        ),
        (
            "okuma_lb3000_ex2",
            "G91\nG01 X-1.000 F200.",
            "G91\nG01 Z5.000 F200.",
            "G91\nG01 X1.600 F0.25",
            "G91\nG01 Z-15.000 F0.10",
        ),
    ] {
        let res = compile_program_full(tube_bore_src, Some(ctrl), None, Some(5110), Some(false), Some("standard"));
        assert!(res.ok, "ctrl={ctrl} failed:\n{}", res.validation.format_human());
        let nc = res.tool_setup_gcode.as_deref().expect("id bore setup");
        assert!(
            nc.contains("TUBULAR / PRE-BORED STOCK") && nc.contains("MIN DEPTH 16.0MM"),
            "ctrl={ctrl} must distinguish tubular stock & state min depth:\n{nc}"
        );
        let p_rad = nc.find(rad_sig).unwrap_or_else(|| panic!("ctrl={ctrl} missing radial relief '{rad_sig}':\n{nc}"));
        let p_ax = nc.find(ax_sig).unwrap_or_else(|| panic!("ctrl={ctrl} missing axial retract '{ax_sig}':\n{nc}"));
        let p_doc = nc.find(doc_sig).unwrap_or_else(|| panic!("ctrl={ctrl} missing outward DOC '{doc_sig}':\n{nc}"));
        let p_bore = nc.find(bore_sig).unwrap_or_else(|| panic!("ctrl={ctrl} missing bore pass '{bore_sig}':\n{nc}"));
        assert!(p_rad < p_ax && p_ax < p_doc && p_doc < p_bore, "ctrl={ctrl} wrong ID bore sequence:\n{nc}");
    }
}

#[test]
fn lathe_face_groove_u_drill_and_indexable_drill_stay_in_lathe_branch_and_sequence_properly() {
    let src = r#"
program "Lathe_Extra_Tool_Types" {
  flavor: lathe
  units: metric
  material: "6061-T6"
}
stock { form: round_bar, dia: dia 60mm, length: 90mm, stick_out: 65mm }
tools {
  referenced: false
  tool fg3    { type: face_groove,     width: 3.0mm, max_depth: 12mm, ref_edge: back_edge }
  tool u20    { type: u_drill,         dia: 20mm, max_depth: 45mm }
  tool idr16  { type: indexable_drill, dia: 16mm, max_depth: 40mm }
  tool od_r   { type: od_turn,         insert: "CNMG120408", nose_rad: 0.8mm, hand: right }
}
setup "Op 1" {
  workholding { chuck: hard_3jaw, grip_len: 25mm, jaw_face_z: -65mm }
  datum { work_offset: "G54" }
  safety { safe_index: (dia 160mm, z 40mm), max_spindle: 3000 rpm, jaw_margin: 3mm }
  step "Face" { face { tool: od_r, from_z: 1.0mm, to_z: 0mm, doc: 1.0mm, speed: 200 m/min, feed: 0.2 mm/rev, coolant: flood } }
  step "Drills" {
    drill { tool: idr16, depth: 20mm, speed: 1200 rpm, feed: 0.10 mm/rev, coolant: flood }
    drill { tool: u20, depth: 15mm, speed: 1200 rpm, feed: 0.10 mm/rev, coolant: flood }
  }
  step "Face Groove" {
    groove { tool: fg3, side: face, to_dia: 40mm, z_start: 0mm, z_end: -4mm, speed: 120 m/min, feed: 0.08 mm/rev, coolant: flood }
  }
}
"#;
    let res = compile_program_full(src, Some("fanuc_lathe"), None, Some(5120), Some(false), Some("standard"));
    assert!(res.ok, "extra lathe tool types failed:\n{}", res.validation.format_human());
    let nc = res.tool_setup_gcode.as_deref().expect("setup gcode");

    // Must NEVER fall through to 3-axis milling branch
    assert!(!nc.contains("STOCK TOP"), "lathe tool fell through to milling STOCK TOP:\n{nc}");
    assert!(!nc.contains("GAUGE BLOCK"), "lathe tool fell through to milling GAUGE BLOCK:\n{nc}");
    assert!(!nc.contains("Z LENGTH H"), "lathe tool fell through to milling Z LENGTH H:\n{nc}");

    // Smart sequencing: OD_R (prio 0) -> U20 & IDR16 (prio 2) -> FG3 (prio 4)
    let p_od = nc.find("OD_R - TYPE: OD_TURN").expect("OD_R");
    let p_u = nc.find("U20 - TYPE: U_DRILL").expect("U20");
    let p_idr = nc.find("IDR16 - TYPE: INDEXABLE_DRILL").expect("IDR16");
    let p_fg = nc.find("FG3 - TYPE: FACE_GROOVE").expect("FG3");
    assert!(p_od < p_u && p_od < p_idr && p_u < p_fg && p_idr < p_fg, "wrong sequencing:\n{nc}");

    // u_drill & indexable_drill: centerline X=0.000, front insert tip, NO twist-drill point-cone note
    let drills_slice = &nc[p_u.min(p_idr)..p_fg];
    assert!(drills_slice.contains("SET X=0.000"), "missing centerline X=0.000:\n{drills_slice}");
    assert!(drills_slice.contains("TOUCH FRONT INSERT TIP"), "missing front insert tip note:\n{drills_slice}");
    assert!(!drills_slice.contains("POINT CONE"), "u_drill/indexable_drill must not emit twist-drill point-cone note:\n{drills_slice}");

    // face_groove: static spindle-off referencing width & ref_edge
    let fg_slice = &nc[p_fg..];
    assert!(fg_slice.contains("PROTECT FACE GROOVE BLADE"), "missing face_groove static safety:\n{fg_slice}");
    assert!(fg_slice.contains("BACK EDGE OF 3.00MM FACE GROOVE BLADE"), "missing width/ref_edge:\n{fg_slice}");
    assert!(!fg_slice.contains("G97") && !fg_slice.contains("G01"), "face_groove must stay static:\n{fg_slice}");
}

#[test]
fn millturn_mazak_integrex_and_okuma_multus_emit_proper_homes_and_tool_calls() {
    let hub_src = std::fs::read_to_string("examples/drive_hub_integrex_i200st.cnc").expect("read drive_hub example");
    let mut opts = CompileOptions::default();
    opts.tool_setup.include_all_tools = true;

    // 1. Mazak Integrex i-200ST: G91 G28 X0. Z0. + G90 (NEVER G28 W0.), T{st:02} M06
    opts.controller = Some("mazak_integrex_i200st".into());
    let res_mazak = compile_program_with_config(&hub_src, &opts);
    assert!(res_mazak.ok, "mazak failed:\n{}", res_mazak.validation.format_human());
    let nc_mazak = res_mazak.tool_setup_gcode.as_deref().expect("mazak setup gcode");
    assert!(nc_mazak.contains("G91 G28 X0. Z0.\nG90"), "Mazak Integrex must emit G91 G28 X0. Z0. + G90:\n{nc_mazak}");
    assert!(!nc_mazak.contains("G28 W0."), "Mazak Integrex must NEVER emit G28 W0. (sub-spindle axis!):\n{nc_mazak}");
    assert!(nc_mazak.contains("T01 M06 (OD_ROUGH)"), "Mazak Integrex must use Txx M06:\n{nc_mazak}");
    assert!(nc_mazak.contains("T06 M06 (EM10)"), "Mazak Integrex live mill tool must use Txx M06:\n{nc_mazak}");

    // 2. Okuma Multus U3000: turning tools use 6-digit T00{st:02}00, live milling tools use G53 + T{st:02} M06
    opts.controller = Some("okuma_multus_u3000".into());
    let res_okuma = compile_program_with_config(&hub_src, &opts);
    assert!(res_okuma.ok, "okuma multus failed:\n{}", res_okuma.validation.format_human());
    let nc_okuma = res_okuma.tool_setup_gcode.as_deref().expect("okuma multus setup gcode");
    assert!(nc_okuma.contains("G30 P1"), "Okuma Multus must use G30 P1 safe home:\n{nc_okuma}");
    assert!(nc_okuma.contains("T000100 (OD_ROUGH"), "Okuma Multus turning tool must use 6-digit T000100:\n{nc_okuma}");
    assert!(nc_okuma.contains("G53 (CANCEL TOOL LENGTH OFFSET)\nT06 M06 (EM10)"), "Okuma Multus live mill tool must use G53 + T06 M06:\n{nc_okuma}");
    assert!(nc_okuma.contains("M02"), "Okuma Multus must end with M02:\n{nc_okuma}");
}

#[test]
fn tool_setup_options_precedence_wasm_api_tailstock_and_multisetup_notes() {
    // Source with 3 tools: od_r (no referenced field), od_f (explicit referenced: true), d10 (explicit referenced: false)
    let src = r#"
program "Precedence_Check" {
  flavor: lathe
  units: metric
  material: "6061-T6"
}
stock { form: round_bar, dia: dia 40mm, length: 90mm, stick_out: 65mm }
tools {
  tool od_r { type: od_turn, insert: "CNMG120408", nose_rad: 0.8mm, hand: right }
  tool od_f { type: od_turn, insert: "DNMG150404", nose_rad: 0.4mm, hand: right, referenced: true }
  tool d10  { type: twist_drill, dia: 10mm, angle: 118deg, max_depth: 40mm, referenced: false }
}
profile od_p (side: od) {
  start dia 36mm, z 0mm
  line dia 36mm, z -20mm
}
setup "Op 1" {
  workholding { chuck: hard_3jaw, grip_len: 25mm, jaw_face_z: -65mm }
  datum { work_offset: "G54" }
  safety { safe_index: (dia 140mm, z 40mm), max_spindle: 3000 rpm, jaw_margin: 3mm }
  step "Rough" {
    face { tool: od_r, from_z: 1.0mm, to_z: 0mm, doc: 1.0mm, speed: 200 m/min, feed: 0.2 mm/rev, coolant: flood }
    turn_rough { tool: od_r, profile: od_p, doc: 1.5mm, leave_dia: 0.4mm, leave_z: 0.1mm, speed: 200 m/min, feed: 0.2 mm/rev, coolant: flood }
    turn_finish { tool: od_f, profile: od_p, speed: 240 m/min, feed: 0.1 mm/rev, coolant: flood }
    drill { tool: d10, depth: 15mm, speed: 1500 rpm, feed: 0.15 mm/rev, coolant: flood }
  }
}
"#;

    // Case A: default (include_all_tools: false) -> ONLY d10 (explicit referenced: false)
    let mut opts = CompileOptions {
        controller: Some("syntec_22ta".into()),
        ..Default::default()
    };
    let res_a = compile_program_with_config(src, &opts);
    assert!(res_a.ok);
    let nc_a = res_a.tool_setup_gcode.as_deref().expect("case A");
    assert!(nc_a.contains("UNREFERENCED TOOLS TO TEACH: 1 OF 3 USED TOOLS"));
    assert!(nc_a.contains("D10") && !nc_a.contains("OD_R") && !nc_a.contains("OD_F"));

    // Case B: include_all_tools: true -> includes od_r (undeclared) + d10 (false), still skips od_f (explicit true)
    opts.tool_setup.include_all_tools = true;
    let res_b = compile_program_with_config(src, &opts);
    assert!(res_b.ok);
    let nc_b = res_b.tool_setup_gcode.as_deref().expect("case B");
    assert!(nc_b.contains("UNREFERENCED TOOLS TO TEACH: 2 OF 3 USED TOOLS"));
    assert!(nc_b.contains("OD_R") && nc_b.contains("D10") && !nc_b.contains("OD_F"));

    // Case C: tool_referenced_overrides wins over BOTH source referenced and include_all_tools:
    // skip d10 (true) and force-include od_f (false)
    let mut ov = HashMap::new();
    ov.insert("d10".to_string(), true);
    ov.insert("od_f".to_string(), false);
    opts.tool_setup = ToolSetupOptions {
        include_all_tools: true,
        tool_referenced_overrides: ov,
        ..Default::default()
    };
    let res_c = compile_program_with_config(src, &opts);
    assert!(res_c.ok);
    let nc_c = res_c.tool_setup_gcode.as_deref().expect("case C");
    assert!(nc_c.contains("UNREFERENCED TOOLS TO TEACH: 2 OF 3 USED TOOLS"));
    assert!(nc_c.contains("OD_R") && nc_c.contains("OD_F") && !nc_c.contains("D10"));

    // Case D: skipping all tools via overrides returns tool_setup_gcode = None
    let mut skip_all = HashMap::new();
    skip_all.insert("od_r".to_string(), true);
    skip_all.insert("od_f".to_string(), true);
    skip_all.insert("d10".to_string(), true);
    opts.tool_setup = ToolSetupOptions {
        include_all_tools: true,
        tool_referenced_overrides: skip_all,
        ..Default::default()
    };
    let res_d = compile_program_with_config(src, &opts);
    assert!(res_d.ok);
    assert!(res_d.tool_setup_gcode.is_none(), "skipping all tools must yield None");

    // Case E: Existing unannotated lathe example with include_all_tools = true generates setup without editing .cnc!
    let drive_shaft = std::fs::read_to_string("examples/drive_shaft_lathe.cnc").expect("read drive_shaft_lathe");
    let res_default = compile_program_full(&drive_shaft, Some("fanuc_lathe"), None, Some(5001), Some(false), Some("standard"));
    assert!(res_default.ok && res_default.tool_setup_gcode.is_none(), "backward compat: default must be None");
    let mut ds_opts = CompileOptions {
        controller: Some("fanuc_lathe".into()),
        tool_setup: ToolSetupOptions {
            include_all_tools: true,
            tool_referenced_overrides: HashMap::new(),
            ..Default::default()
        },
        ..Default::default()
    };
    let res_all = compile_program_with_config(&drive_shaft, &ds_opts);
    assert!(res_all.ok);
    let ds_nc = res_all.tool_setup_gcode.as_deref().expect("drive_shaft include_all_tools");
    assert!(ds_nc.contains("SEMI-AUTO SKIM-CUT SETUP CYCLE - NATIVE MEASURE"));

    // Case F: Tailstock safety reminder on tailstock_shaft_lathe.cnc
    let tail_src = std::fs::read_to_string("examples/tailstock_shaft_lathe.cnc").expect("read tailstock example");
    ds_opts.controller = Some("syntec_22ta".into());
    let res_tail = compile_program_with_config(&tail_src, &ds_opts);
    assert!(res_tail.ok);
    let tail_nc = res_tail.tool_setup_gcode.as_deref().expect("tailstock setup");
    assert!(
        tail_nc.contains("TAILSTOCK SAFETY: CONFIRM TAILSTOCK QUILL IS FULLY RETRACTED"),
        "expected tailstock safety note:\n{tail_nc}"
    );

    // Case G: Multi-setup work offset / datum note on 2-setup mill example
    let multi_src = std::fs::read_to_string("examples/sensor_bracket_mill3.cnc").expect("read multi-setup example");
    let m_opts = CompileOptions {
        controller: Some("mitsubishi_m80".into()),
        tool_setup: ToolSetupOptions {
            include_all_tools: true,
            tool_referenced_overrides: HashMap::new(),
            ..Default::default()
        },
        ..Default::default()
    };
    let res_multi = compile_program_with_config_and_pickup(&multi_src, &m_opts, None, None);
    assert!(res_multi.ok);
    let multi_nc = res_multi.tool_setup_gcode.as_deref().expect("multi-setup tool setup");
    assert!(
        multi_nc.contains("MULTI-SETUP PROGRAM: 2 SETUPS") && multi_nc.contains("MULTI-SETUP DATUM NOTE:"),
        "expected multi-setup work offset notes:\n{multi_nc}"
    );

    // Case H: Siemens milling Probe mode emits non-zero tool-type-aware CYCLE971
    let res_m_probe = compile_program_with_config_and_pickup(
        &multi_src,
        &CompileOptions {
            controller: Some("siemens_828d_mill".into()),
            tool_setup: ToolSetupOptions {
                include_all_tools: true,
                tool_referenced_overrides: HashMap::new(),
                ..Default::default()
            },
            ..Default::default()
        },
        Some(true),
        Some("probe"),
    );
    assert!(res_m_probe.ok);
    let m_probe_nc = res_m_probe.tool_setup_gcode.as_deref().expect("siemens mill probe");
    assert!(!m_probe_nc.contains("CYCLE971(1,1,1,0,0,0,0,0)"), "must not emit all-zero CYCLE971:\n{m_probe_nc}");
    assert!(m_probe_nc.contains("CYCLE971(2,1,1,1,10,2,1,0)"), "end/face mill must emit MVAR=2 length+radius:\n{m_probe_nc}");
    assert!(m_probe_nc.contains("CYCLE971(1,1,1,1,10,2,1,0)"), "drill/chamfer must emit MVAR=1 length:\n{m_probe_nc}");
}
