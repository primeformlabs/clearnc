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

    // Non-Syntec dialects retain the manual guided checklist contract
    for (ctrl, hdr_sig, home_sig, end_sig, forbid_paren) in [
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

    // Syntec 22TA emits Phase 1 Semi-Auto Skim-Cut Setup Cycle for OD turning + static touch-off for drill/part-off
    {
        let res = compile_program_full(src, Some("syntec_22ta"), None, Some(5001), Some(false), Some("standard"));
        assert!(res.ok, "syntec_22ta failed:\n{}", res.validation.format_human());
        assert!(res.gcode_verification.as_ref().expect("gcode verify").ok);
        let setup_nc = res.tool_setup_gcode.as_deref().expect("syntec tool_setup_gcode");
        assert!(setup_nc.contains("O6001"), "missing O6001:\n{setup_nc}");
        assert!(setup_nc.contains("SEMI-AUTO SKIM-CUT SETUP CYCLE - NATIVE MEASURE"), "missing auto-skim header:\n{setup_nc}");
        assert!(setup_nc.contains("UNREFERENCED TOOLS TO TEACH: 3 OF 4 USED TOOLS"), "wrong count:\n{setup_nc}");
        assert!(!setup_nc.contains("OD_F"), "must skip referenced: true od_f:\n{setup_nc}");
        assert!(!setup_nc.contains("G96"), "setup skim must never use G96 CSS:\n{setup_nc}");
        assert!(setup_nc.contains("T0100 (OD_R - OFFSET 00 CANCELLED FOR SAFE SETUP)"), "must cancel stale offset:\n{setup_nc}");
        assert!(setup_nc.contains("G50 S1000") && setup_nc.contains("G97 S1000 M03"), "expected 6061-T6 fixed S1000 M03:\n{setup_nc}");
        assert!(setup_nc.contains("G01 U-44.000 F0.12 (CONTROLLED FACE SKIM PASS)"), "expected face skim:\n{setup_nc}");
        assert!(setup_nc.contains("G01 U70.000 F0.50 (RETRACT X ONLY +15MM RADIAL - Z LOCKED AT SKIMMED FACE)"), "expected X-only retract:\n{setup_nc}");
        assert!(setup_nc.contains("G01 W-12.000 F0.12 (CONTROLLED 10.0MM OD SKIM PASS)"), "expected OD skim:\n{setup_nc}");
        assert!(setup_nc.contains("G01 W40.000 F0.50 (RETRACT Z ONLY +30MM CLEAR - X LOCKED AT SKIMMED OD)"), "expected Z-only retract:\n{setup_nc}");
        assert!(setup_nc.contains("CAM G40 MODE -> SET R=0.00"), "missing CAM G40 R=0 note:\n{setup_nc}");
        assert!(setup_nc.contains("PROTECT THIN BLADE") && setup_nc.contains("BACK EDGE OF 3.00MM BLADE"), "part_off must stay static:\n{setup_nc}");
        assert!(setup_nc.contains("NO OD TOUCH NEEDED - TURRET BORE IS ON SPINDLE CENTERLINE"), "drill must stay static:\n{setup_nc}");
        // 3 M00 pauses for Tool 1 (position kiss, Z0 measure, X measure) + 1 for drill + 1 for cutoff = 5
        assert_eq!(setup_nc.matches("M00").count(), 5, "expected 5 M00 pauses:\n{setup_nc}");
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
    let p_od_r = setup_nc.find("TOOL 1/5: OD_R").expect("OD_R should be Tool 1");
    let p_od_f = setup_nc.find("TOOL 2/5: OD_F").expect("OD_F should be Tool 2");
    let p_d16 = setup_nc.find("TOOL 3/5: D16").expect("D16 should be Tool 3");
    let p_id_b = setup_nc.find("TOOL 4/5: ID_B").expect("ID_B should be Tool 4");
    let p_thr = setup_nc.find("TOOL 5/5: THR").expect("THR should be Tool 5");
    assert!(p_od_r < p_od_f && p_od_f < p_d16 && p_d16 < p_id_b && p_id_b < p_thr);

    // 2. 316L stainless uses conservative S600 F0.10 and 0.40mm radial DOC (0.80mm dia)
    assert!(setup_nc.contains("G50 S600") && setup_nc.contains("G97 S600 M03"), "expected 316L S600 M03:\n{setup_nc}");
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

    // 4. ID boring bar runs automated outward (+U) ID skim and retracts Z only (+W)
    let id_b_block = &setup_nc[p_id_b..p_thr];
    assert!(id_b_block.contains("PILOT HOLE MUST ALREADY BE DRILLED"), "missing pilot hole precondition:\n{id_b_block}");
    assert!(id_b_block.contains("G01 U-1.000 W2.000 F200."), "ID bore must relieve inward (-U) before spindle start:\n{id_b_block}");
    assert!(id_b_block.contains("G01 U1.600 F0.25"), "ID bore must feed outward (+U) 0.30mm radial DOC:\n{id_b_block}");
    assert!(id_b_block.contains("G01 W-12.000 F0.10 (CONTROLLED 10.0MM ID BORE SKIM PASS)"), "missing ID bore skim:\n{id_b_block}");
    assert!(id_b_block.contains("G01 W40.000 F0.50 (RETRACT Z ONLY +30MM CLEAR OF BORE - X LOCKED AT SKIMMED ID)"), "missing ID Z-only retract:\n{id_b_block}");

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
