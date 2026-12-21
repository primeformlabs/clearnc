//! Independent verification tests for companion One-Time Tool Setup G-code (`verify_tool_setup_gcode`).
//!
//! Covers:
//! - Clean pass on representative valid setup programs across all 5 lathe dialects
//!   (`syntec_22ta`, `fanuc_lathe`, `haas_st20`, `siemens_828d_lathe`, `okuma_lb3000_ex2`),
//!   Mill-Turn (`mazak_integrex_i200st`, `okuma_multus_u3000`), and 3-axis milling.
//! - Defect-injection tests catching every single one of the 10 hard safety invariants
//!   with accurate `program_key == "tool_setup"`, `rule`, `code`, `severity`, and 1-based `gcode_line`.

use std::collections::HashMap;
use std::path::PathBuf;

use clearnc::compiler_mill3::PickupMode;
use clearnc::diagnostics::Severity;
use clearnc::expander::ExpandedProgram;
use clearnc::gcode_verify::{verify_tool_setup_gcode, verify_tool_setup_gcode_with_tooling};
use clearnc::machines::{self, MachineProfile};
use clearnc::motion::{MotionPlan, ToolSlot, ToolingMap};
use clearnc::{
    compile_program_full, compile_program_with_config, compile_program_with_pickup_mode,
    validate_source, CompileOptions, ToolSetupOptions,
};

const LATHE_UNREF_SRC: &str = r#"
program "Verify_Lathe_Setup" {
  flavor: lathe
  units: metric
  material: "6061-T6"
}
stock { form: round_bar, dia: dia 40mm, length: 90mm, stick_out: 65mm }
tools {
  referenced: false
  tool od_r   { type: od_turn, insert: "CNMG120408", nose_rad: 0.8mm, hand: right }
  tool od_f   { type: od_turn, insert: "DNMG150404", nose_rad: 0.4mm, hand: right }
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

const MILL3_UNREF_SRC: &str = r#"
program "Verify_Mill3_Setup" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (80mm, 60mm, 20mm) }
tools {
  referenced: false
  tool fm   { type: face_mill, dia: 40mm, flutes: 4, flute_len: 10mm, reach: 30mm }
  tool em10 { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 35mm, center_cutting: true, comp_mode: wear }
  tool bm6  { type: ball_end_mill, dia: 6mm, flutes: 2, flute_len: 15mm, reach: 30mm, center_cutting: true, length_ref: ball_center }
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

fn build_lathe_context(ctrl: &str) -> (ExpandedProgram, MotionPlan, MachineProfile, String) {
    let (_, exp_opt) = validate_source(LATHE_UNREF_SRC);
    let exp = exp_opt.expect("valid lathe source");
    let machine = machines::resolve_machine(ctrl).expect("lathe machine");
    let res = compile_program_full(
        LATHE_UNREF_SRC,
        Some(ctrl),
        None,
        Some(5001),
        Some(false),
        Some("standard"),
    );
    assert!(res.ok, "compile failed for {ctrl}:\n{}", res.validation.format_human());
    let plan = res.motion_plan.expect("motion plan");
    let setup_nc = res.tool_setup_gcode.expect("tool_setup_gcode");
    (exp, plan, machine, setup_nc)
}

fn build_mill3_context(ctrl: &str) -> (ExpandedProgram, MotionPlan, MachineProfile, String) {
    let (_, exp_opt) = validate_source(MILL3_UNREF_SRC);
    let exp = exp_opt.expect("valid mill3 source");
    let machine = machines::resolve_machine(ctrl).expect("mill3 machine");
    let res = compile_program_full(
        MILL3_UNREF_SRC,
        Some(ctrl),
        None,
        Some(1001),
        Some(false),
        Some("standard"),
    );
    assert!(res.ok, "compile failed for {ctrl}:\n{}", res.validation.format_human());
    let plan = res.motion_plan.expect("motion plan");
    let setup_nc = res.tool_setup_gcode.expect("tool_setup_gcode");
    (exp, plan, machine, setup_nc)
}

fn build_millturn_context(ctrl: &str) -> (ExpandedProgram, MotionPlan, MachineProfile) {
    let p = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("examples")
        .join("drive_hub_integrex_i200st.cnc");
    let src = std::fs::read_to_string(p).expect("read millturn example");
    let (_, exp_opt) = validate_source(&src);
    let exp = exp_opt.expect("valid millturn source");
    let machine = machines::resolve_machine(ctrl).expect("millturn machine");
    let plan = clearnc::compiler_millturn::compile_millturn_with_options(&exp, PickupMode::Manual);
    (exp, plan, machine)
}

#[test]
fn clean_pass_generated_setup_programs_across_all_five_lathe_dialects_and_probe_mode() {
    for ctrl in [
        "syntec_22ta",
        "fanuc_lathe",
        "haas_st20",
        "siemens_828d_lathe",
        "okuma_lb3000_ex2",
    ] {
        let (prog, plan, machine, setup_nc) = build_lathe_context(ctrl);
        let (summary, issues) = verify_tool_setup_gcode(&setup_nc, &prog, &plan, &machine);
        assert!(
            summary.ok && issues.is_empty(),
            "ctrl={ctrl} generated setup program failed verification: {issues:#?}\nNC:\n{setup_nc}"
        );
        assert_eq!(summary.program_key, "tool_setup");
        assert_eq!(summary.kind, "tool_setup");
        assert_eq!(summary.modal_errors, 0);
        assert!(summary.total_lines > 10);
        assert!(summary.replayed_moves > 0);
        assert!(summary.matched);

        // Probe / auto tool-setter mode must also verify cleanly across every lathe dialect.
        let res_probe = compile_program_with_pickup_mode(
            LATHE_UNREF_SRC,
            Some(ctrl),
            None,
            Some(5001),
            Some(false),
            Some("standard"),
            Some(true),
            Some("probe"),
        );
        assert!(res_probe.ok, "probe compile failed for {ctrl}");
        let probe_nc = res_probe.tool_setup_gcode.expect("probe tool_setup_gcode");
        let (p_sum, p_iss) = verify_tool_setup_gcode(&probe_nc, &prog, &plan, &machine);
        assert!(
            p_sum.ok && p_iss.is_empty(),
            "ctrl={ctrl} probe setup program failed verification: {p_iss:#?}\nNC:\n{probe_nc}"
        );
    }
}

#[test]
fn clean_pass_auto_skim_representative_programs_for_all_five_lathe_dialects() {
    // 1. Syntec 22TA (already auto-skim from generator)
    {
        let (prog, plan, machine, setup_nc) = build_lathe_context("syntec_22ta");
        let (sum, iss) = verify_tool_setup_gcode(&setup_nc, &prog, &plan, &machine);
        assert!(sum.ok && iss.is_empty(), "syntec auto-skim failed: {iss:#?}");
    }

    // 2. Fanuc ISO Lathe auto-skim
    {
        let (prog, plan, machine, _) = build_lathe_context("fanuc_lathe");
        let fanuc_nc = "\
%
O6001 (VERIFY_LATHE_SETUP TOOL SETUP)
G21 G40 G99 G18
M05
M09
G28 U0.
G28 W0.
T0100 (OD_R - OFFSET 00 CANCELLED FOR SAFE SETUP)
M00 (KISS BAR CORNER WITH T01 OD_R TO CYCLE START)
G98
G01 U4.000 W2.000 F200. (BACK-OFF CLEAR)
G50 S1000
G97 S1000 M03 (FIXED SAFE SETUP RPM)
G99
G01 W-2.500 F0.25
G01 U-45.600 F0.12
G01 U71.600 F0.50
M05
M00 (Z0 MEASURE IN OFFSET 01)
G98
G01 U10.000 F200.
G99
M05
M09
G28 U0.
G28 W0.
M30
%
";
        let (sum, iss) = verify_tool_setup_gcode(fanuc_nc, &prog, &plan, &machine);
        assert!(sum.ok && iss.is_empty(), "fanuc auto-skim failed: {iss:#?}");
    }

    // 3. Haas NGC ST-20 auto-skim with G53 G00 machine-home retracts
    {
        let (prog, plan, machine, _) = build_lathe_context("haas_st20");
        let haas_nc = "\
%
O06001 (VERIFY_LATHE_SETUP TOOL SETUP)
G21 G18 G40 G80 G99
M05
M09
G53 G00 X0.
G53 G00 Z0.
T0100 (OD_R - OFFSET 00 CANCELLED FOR SAFE SETUP)
M00 (KISS BAR CORNER WITH T01 OD_R TO CYCLE START)
G98
G01 U4.000 W2.000 F200.
G50 S1000
G97 S1000 M03
G99
G01 W-2.500 F0.25
G01 U-45.600 F0.12
G01 U71.600 F0.50
M05
M00 (Z0 MEASURE IN OFFSET 01)
M05
M09
G53 G00 X0.
G53 G00 Z0.
M30
%
";
        let (sum, iss) = verify_tool_setup_gcode(haas_nc, &prog, &plan, &machine);
        assert!(sum.ok && iss.is_empty(), "haas auto-skim failed: {iss:#?}");
    }

    // 4. Siemens SINUMERIK 828D auto-skim with SUPA G00, X=IC(..)/Z=IC(..), LIMS=, T1 D0, ';' comments
    {
        let (prog, plan, machine, _) = build_lathe_context("siemens_828d_lathe");
        let siemens_nc = "\
%_N_VERIFY_LATHE_SETUP_TOOL_SETUP_MPF
; CLEARNC ONE-TIME TOOL SETUP PROGRAM - SIEMENS 828D
G18 G40 G90 G71 G95 DIAMON
M05
M09
SUPA G00 X220. Z550. D0
T1 D0 ; OD_R
M00 ; KISS BAR CORNER WITH T01 OD_R -> CYCLE START
G94
G01 X=IC(4.000) Z=IC(2.000) F200. ; GENTLE BACK-OFF CLEAR
LIMS=1000
G97 S1000 M3 ; FIXED SAFE SETUP RPM
G95
G01 Z=IC(-2.500) F0.25 ; FEED TO FACE SKIM DEPTH
G01 X=IC(-45.600) F0.12 ; CONTROLLED FACE SKIM PASS
G01 X=IC(71.600) F0.50 ; RETRACT X ONLY
M05
M00 ; Z0 FACE SKIM DONE - MEASURE IN OFFSET 01
G94
G01 X=IC(10.000) F200. ; CLEAR OD BEFORE SAFE HOME
G95
M05
M09
SUPA G00 X220. Z550. D0
M30
";
        let (sum, iss) = verify_tool_setup_gcode(siemens_nc, &prog, &plan, &machine);
        assert!(sum.ok && iss.is_empty(), "siemens auto-skim failed: {iss:#?}");
    }

    // 5. Okuma OSP-L LB3000 EX II auto-skim with G00 X260. Z300., T000100, G94/G95, balanced G91..G90, M02
    {
        let (prog, plan, machine, _) = build_lathe_context("okuma_lb3000_ex2");
        let okuma_nc = "\
OTOOL
(CLEARNC ONE-TIME TOOL SETUP PROGRAM - OKUMA LB3000 EX II)
G18 G40 G90 G95
M05
M09
G00 X260. Z300.
T000100 (OD_R)
M00 (KISS BAR CORNER WITH T01 OD_R TO CYCLE START)
G94
G91
G01 X4.000 Z2.000 F200. (GENTLE BACK-OFF)
G90
G50 S1000
G97 S1000 M03 (FIXED SAFE SETUP RPM)
G95
G91
G01 Z-2.500 F0.25
G01 X-45.600 F0.12
G01 X71.600 F0.50
G90
M05
M00 (Z0 FACE SKIM DONE - MEASURE IN OFFSET 01)
G94
G91
G01 X10.000 F200.
G90
G95
M05
M09
G00 X260. Z300.
M02
";
        let (sum, iss) = verify_tool_setup_gcode(okuma_nc, &prog, &plan, &machine);
        assert!(sum.ok && iss.is_empty(), "okuma auto-skim failed: {iss:#?}");
    }
}

#[test]
fn clean_pass_mill3_and_millturn_setup_programs() {
    // 3-Axis Milling across all 6 controller dialects
    for ctrl in [
        "mitsubishi_m80",
        "fanuc_mill",
        "haas_vf2ss",
        "brother_speedio_s700xd1",
        "siemens_828d_mill",
        "okuma_genos_m560v",
    ] {
        let (prog, plan, machine, setup_nc) = build_mill3_context(ctrl);
        let (sum, iss) = verify_tool_setup_gcode(&setup_nc, &prog, &plan, &machine);
        assert!(
            sum.ok && iss.is_empty(),
            "mill3 ctrl={ctrl} failed verification: {iss:#?}\nNC:\n{setup_nc}"
        );
        assert_eq!(sum.program_key, "tool_setup");
        assert!(sum.replayed_moves > 0);
    }

    // Mill-Turn: Mazak INTEGREX i-200ST (G91 G28 X0. Z0. + G90, T01 M06, NO G28 W0.)
    {
        let (prog, plan, machine) = build_millturn_context("mazak_integrex_i200st");
        let mazak_nc = "\
%
O6001 (DRIVE_HUB_INTEGREX TOOL SETUP)
G21 G40 G99 G18
M05
M09
G91 G28 X0. Z0.
G90
T01 M06 (OD_ROUGH)
M00 (TOUCH OFF T01 OD_ROUGH TO PRESS CYCLE START)
M05
M09
G91 G28 X0. Z0.
G90
T06 M06 (EM10)
M00 (TOUCH OFF T06 EM10 TO PRESS CYCLE START)
M05
M09
G91 G28 X0. Z0.
G90
M30
%
";
        let (sum, iss) = verify_tool_setup_gcode(mazak_nc, &prog, &plan, &machine);
        assert!(sum.ok && iss.is_empty(), "mazak mill-turn failed: {iss:#?}");
    }

    // Mill-Turn: Okuma MULTUS U3000 (turning T000100 + live milling T06 M06 + G53 + G30 P1 + M02)
    {
        let (prog, plan, machine) = build_millturn_context("okuma_multus_u3000");
        let multus_nc = "\
OTOOL
(CLEARNC ONE-TIME TOOL SETUP - OKUMA MULTUS U3000)
G18 G40 G90 G95
M05
M09
G00 X300. Z300.
T000100 (OD_ROUGH)
M00 (TOUCH OFF T01 OD_ROUGH TO PRESS CYCLE START)
M05
M09
G30 P1
G53
T06 M06 (EM10)
M00 (TOUCH OFF T06 EM10 TO PRESS CYCLE START)
M05
M09
G30 P1
M02
";
        let (sum, iss) = verify_tool_setup_gcode(multus_nc, &prog, &plan, &machine);
        assert!(sum.ok && iss.is_empty(), "okuma multus failed: {iss:#?}");
    }
}

#[test]
fn defect_01_catches_g96_css_in_iso_and_siemens() {
    let (prog, plan, syntec, setup_nc) = build_lathe_context("syntec_22ta");
    let bad_iso = setup_nc.replacen("G97 S1000 M03", "G96 S180 M03", 1);
    let (sum, iss) = verify_tool_setup_gcode(&bad_iso, &prog, &plan, &syntec);
    assert!(!sum.ok);
    assert!(
        iss.iter()
            .any(|i| i.code == "CNC-GC02" && i.rule == "tool_setup_forbidden_g96_css" && i.program_key == "tool_setup" && i.gcode_line > 0),
        "expected tool_setup_forbidden_g96_css, got: {iss:#?}"
    );

    let siemens = machines::resolve_machine("siemens_828d_lathe").unwrap();
    let bad_siemens = "\
%_N_BAD_CSS_MPF
G18 G40 G90 G71 G95 DIAMON
M05
SUPA G00 X220. Z550. D0
T1 D0
LIMS=1000
G96 S180 M3
M05
M30
";
    let (sum_s, iss_s) = verify_tool_setup_gcode(bad_siemens, &prog, &plan, &siemens);
    assert!(!sum_s.ok);
    assert!(
        iss_s.iter().any(|i| i.rule == "tool_setup_forbidden_g96_css" && i.gcode_line == 7),
        "expected G96 caught at line 7, got: {iss_s:#?}"
    );
}

#[test]
fn defect_02_catches_g00_workpiece_rapid_including_modal_g00_and_okuma_approach() {
    let (prog, plan, syntec, setup_nc) = build_lathe_context("syntec_22ta");
    let bad_rapid = setup_nc.replacen("G98\n", "G00 X42.000 Z2.000\nG98\n", 1);
    let (sum, iss) = verify_tool_setup_gcode(&bad_rapid, &prog, &plan, &syntec);
    assert!(!sum.ok);
    assert!(
        iss.iter().any(|i| i.rule == "tool_setup_forbidden_g00_rapid"),
        "expected tool_setup_forbidden_g00_rapid, got: {iss:#?}"
    );

    // Modal G00 leak after Haas G53 G00 X0.
    let haas = machines::resolve_machine("haas_st20").unwrap();
    let modal_leak = "\
%
O06001 (MODAL G00 LEAK)
G21 G18 G40 G80 G99
M05
G53 G00 X0.
X42.000 Z2.000
M30
%
";
    let (sum_h, iss_h) = verify_tool_setup_gcode(modal_leak, &prog, &plan, &haas);
    assert!(!sum_h.ok);
    assert!(
        iss_h.iter().any(|i| i.rule == "tool_setup_forbidden_g00_rapid" && i.gcode_line == 6),
        "expected modal G00 workpiece rapid caught at line 6, got: {iss_h:#?}"
    );

    // Okuma workpiece rapid near stock (X42. Z2.) MUST fail while safe home (X260. Z300.) passes
    let okuma = machines::resolve_machine("okuma_lb3000_ex2").unwrap();
    let okuma_bad = "\
OTOOL
G18 G40 G90 G95
M05
G00 X260. Z300.
T000100
G00 X42. Z2.
M02
";
    let (sum_o, iss_o) = verify_tool_setup_gcode(okuma_bad, &prog, &plan, &okuma);
    assert!(!sum_o.ok);
    assert!(
        iss_o.iter().any(|i| i.rule == "tool_setup_forbidden_g00_rapid" && i.gcode_line == 6),
        "expected Okuma workpiece rapid caught at line 6, got: {iss_o:#?}"
    );
}

#[test]
fn defect_03_catches_absolute_x_z_g01_moves_across_iso_siemens_and_okuma() {
    let (prog, plan, syntec, setup_nc) = build_lathe_context("syntec_22ta");

    // ISO absolute X on G01 (replace the Pillar 2.1 face-skim inward cut `G01 U-45.600 F0.12`)
    let bad_abs_x = setup_nc.replacen("G01 U-45.600 F0.12", "G01 X-2.000 F0.12", 1);
    assert_ne!(bad_abs_x, setup_nc, "expected face-skim G01 U-45.600 F0.12 in setup_nc");
    let (sum_x, iss_x) = verify_tool_setup_gcode(&bad_abs_x, &prog, &plan, &syntec);
    assert!(!sum_x.ok);
    assert!(
        iss_x.iter().any(|i| i.rule == "tool_setup_absolute_g01_move"),
        "expected absolute X G01 caught, got: {iss_x:#?}"
    );

    // ISO absolute Z on G01
    let bad_abs_z = setup_nc.replacen("G01 W-12.000 F0.12", "G01 Z-10.000 F0.12", 1);
    let (sum_z, iss_z) = verify_tool_setup_gcode(&bad_abs_z, &prog, &plan, &syntec);
    assert!(!sum_z.ok);
    assert!(
        iss_z.iter().any(|i| i.rule == "tool_setup_absolute_g01_move"),
        "expected absolute Z G01 caught, got: {iss_z:#?}"
    );

    // Siemens explicit X=AC(...) and bare X on G01
    let siemens = machines::resolve_machine("siemens_828d_lathe").unwrap();
    let bad_siemens = "\
%_N_ABS_SIEMENS_MPF
G18 G40 G90 G71 G95 DIAMON
M05
SUPA G00 X220. Z550. D0
T1 D0
G94
G01 X=AC(40.000) F200.
G01 Z-5.000 F200.
M30
";
    let (sum_s, iss_s) = verify_tool_setup_gcode(bad_siemens, &prog, &plan, &siemens);
    assert!(!sum_s.ok);
    let abs_lines: Vec<usize> = iss_s
        .iter()
        .filter(|i| i.rule == "tool_setup_absolute_g01_move")
        .map(|i| i.gcode_line)
        .collect();
    assert_eq!(abs_lines, vec![7, 8], "expected lines 7 & 8 flagged, got: {iss_s:#?}");

    // Okuma G01 X.. outside G91 (in G90 mode)
    let okuma = machines::resolve_machine("okuma_lb3000_ex2").unwrap();
    let bad_okuma = "\
OTOOL
G18 G40 G90 G95
M05
G00 X260. Z300.
T000100
G94
G01 X4.000 Z2.000 F200.
M02
";
    let (sum_o, iss_o) = verify_tool_setup_gcode(bad_okuma, &prog, &plan, &okuma);
    assert!(!sum_o.ok);
    assert!(
        iss_o.iter().any(|i| i.rule == "tool_setup_absolute_g01_move" && i.gcode_line == 7),
        "expected Okuma G01 outside G91 caught at line 7, got: {iss_o:#?}"
    );
}

#[test]
fn defect_04_catches_missing_m05_before_m00_and_before_tool_change() {
    let (prog, plan, syntec, setup_nc) = build_lathe_context("syntec_22ta");

    // 4a. Missing M05 before M00
    let no_m05_m00 = setup_nc.replacen(
        "M05\nM00 (Z0 FACE SKIM DONE",
        "M00 (Z0 FACE SKIM DONE",
        1,
    );
    let (sum1, iss1) = verify_tool_setup_gcode(&no_m05_m00, &prog, &plan, &syntec);
    assert!(!sum1.ok);
    assert!(
        iss1.iter().any(|i| i.rule == "tool_setup_spindle_on_at_m00"),
        "expected tool_setup_spindle_on_at_m00, got: {iss1:#?}"
    );

    // 4b. Missing M05 before tool change / turret index
    let no_m05_tc = "\
%
O6001 (SPINDLE ON AT TOOL CHANGE)
G21 G40 G99 G18
M05
G28 U0.
G28 W0.
T0100
G50 S800
G97 S800 M03
G99
G01 U-4.000 F0.12
T0200
M05
M30
%
";
    let (sum2, iss2) = verify_tool_setup_gcode(no_m05_tc, &prog, &plan, &syntec);
    assert!(!sum2.ok);
    assert!(
        iss2.iter().any(|i| i.rule == "tool_setup_spindle_on_at_tool_change" && i.gcode_line == 12),
        "expected tool_setup_spindle_on_at_tool_change at line 12, got: {iss2:#?}"
    );
}

#[test]
fn defect_05_catches_feed_mode_interlock_violations_spindle_off_and_spindle_on() {
    let (prog, plan, syntec, setup_nc) = build_lathe_context("syntec_22ta");

    // 5a. G99 active during spindle-off G01 (remove G98 so header G99 remains active)
    let g99_spindle_off = setup_nc.replacen(
        "G98\nG01 U4.000 W2.000 F200.",
        "G99\nG01 U4.000 W2.000 F200.",
        1,
    );
    let (sum1, iss1) = verify_tool_setup_gcode(&g99_spindle_off, &prog, &plan, &syntec);
    assert!(!sum1.ok);
    assert!(
        iss1.iter().any(|i| i.rule == "tool_setup_feed_mode_spindle_off"),
        "expected tool_setup_feed_mode_spindle_off, got: {iss1:#?}"
    );

    // 5b. G98 active during spindle-on G01 (replace G99 with G98 before skim pass)
    let g98_spindle_on = setup_nc.replacen(
        "G99\nG01 W-2.500 F0.25",
        "G98\nG01 W-2.500 F0.25",
        1,
    );
    let (sum2, iss2) = verify_tool_setup_gcode(&g98_spindle_on, &prog, &plan, &syntec);
    assert!(!sum2.ok);
    assert!(
        iss2.iter().any(|i| i.rule == "tool_setup_feed_mode_spindle_on"),
        "expected tool_setup_feed_mode_spindle_on, got: {iss2:#?}"
    );

    // 5c. Siemens G95 active while spindle off, and G94 active while spindle on
    let siemens = machines::resolve_machine("siemens_828d_lathe").unwrap();
    let bad_siemens_feed = "\
%_N_FEED_INTERLOCK_MPF
G18 G40 G90 G71 G95 DIAMON
M05
SUPA G00 X220. Z550. D0
T1 D0
G01 X=IC(4.000) F200.
LIMS=800
G97 S800 M3
G94
G01 Z=IC(-2.500) F0.25
M05
M30
";
    let (sum3, iss3) = verify_tool_setup_gcode(bad_siemens_feed, &prog, &plan, &siemens);
    assert!(!sum3.ok);
    assert!(
        iss3.iter().any(|i| i.rule == "tool_setup_feed_mode_spindle_off" && i.gcode_line == 6),
        "expected spindle-off feed error at line 6, got: {iss3:#?}"
    );
    assert!(
        iss3.iter().any(|i| i.rule == "tool_setup_feed_mode_spindle_on" && i.gcode_line == 10),
        "expected spindle-on feed error at line 10, got: {iss3:#?}"
    );
}

#[test]
fn defect_06_catches_rpm_exceeding_1200_or_machine_max() {
    let (prog, plan, syntec, setup_nc) = build_lathe_context("syntec_22ta");

    // 6a. Programmed S1500 > 1200 RPM
    let high_s = setup_nc.replacen("G97 S1000 M03", "G97 S1500 M03", 1);
    let (sum1, iss1) = verify_tool_setup_gcode(&high_s, &prog, &plan, &syntec);
    assert!(!sum1.ok);
    assert!(
        iss1.iter().any(|i| i.rule == "tool_setup_rpm_exceeds_ceiling"),
        "expected RPM ceiling violation for G97 S1500, got: {iss1:#?}"
    );

    // 6b. G50 S2500 > 1200 RPM
    let high_g50 = setup_nc.replacen("G50 S1000", "G50 S2500", 1);
    let (sum2, iss2) = verify_tool_setup_gcode(&high_g50, &prog, &plan, &syntec);
    assert!(!sum2.ok);
    assert!(
        iss2.iter().any(|i| i.rule == "tool_setup_rpm_exceeds_ceiling"),
        "expected RPM ceiling violation for G50 S2500, got: {iss2:#?}"
    );

    // 6c. Siemens LIMS=1800 > 1200 RPM
    let siemens = machines::resolve_machine("siemens_828d_lathe").unwrap();
    let high_lims = "\
%_N_HIGH_LIMS_MPF
G18 G40 G90 G71 G95 DIAMON
M05
SUPA G00 X220. Z550. D0
T1 D0
LIMS=1800
G97 S1000 M3
M05
M30
";
    let (sum3, iss3) = verify_tool_setup_gcode(high_lims, &prog, &plan, &siemens);
    assert!(!sum3.ok);
    assert!(
        iss3.iter().any(|i| i.rule == "tool_setup_rpm_exceeds_ceiling" && i.gcode_line == 6),
        "expected LIMS=1800 caught at line 6, got: {iss3:#?}"
    );

    // 6d. Machine with max_spindle_rpm < 1200 (e.g., 900 RPM heavy chucking lathe)
    let mut low_rpm_machine = syntec.clone();
    low_rpm_machine.kinematics.max_spindle_rpm = 900;
    let (sum4, iss4) = verify_tool_setup_gcode(&setup_nc, &prog, &plan, &low_rpm_machine);
    assert!(!sum4.ok);
    assert!(
        iss4.iter().any(|i| i.rule == "tool_setup_rpm_exceeds_ceiling"),
        "expected machine max_spindle_rpm=900 violation on S1000, got: {iss4:#?}"
    );
}

#[test]
fn defect_07_catches_unbalanced_g91_across_m00_safe_home_tool_change_and_end() {
    let (prog, plan, okuma, _) = build_lathe_context("okuma_lb3000_ex2");

    // 7a. Unbalanced G91 across M00 and M02
    let bad_okuma = "\
OTOOL
G18 G40 G90 G95
M05
G00 X260. Z300.
T000100
G94
G91
G01 X4.000 Z2.000 F200.
M00 (FORGOT G90 BEFORE M00)
G00 X260. Z300.
M02
";
    let (sum1, iss1) = verify_tool_setup_gcode(bad_okuma, &prog, &plan, &okuma);
    assert!(!sum1.ok);
    let g91_lines: Vec<usize> = iss1
        .iter()
        .filter(|i| i.rule == "tool_setup_unbalanced_g91")
        .map(|i| i.gcode_line)
        .collect();
    assert!(
        g91_lines.contains(&9) && g91_lines.contains(&11),
        "expected unbalanced G91 flagged at M00 (line 9) and M02 (line 11), got: {iss1:#?}"
    );

    // 7b. Missing G90 after mill G91 G28 Z0. before tool change
    let (mprog, mplan, m_machine, m_nc) = build_mill3_context("mitsubishi_m80");
    let bad_mill = m_nc.replacen("G91 G28 Z0.\nG90\n", "G91 G28 Z0.\n", 1);
    let (sum2, iss2) = verify_tool_setup_gcode(&bad_mill, &mprog, &mplan, &m_machine);
    assert!(!sum2.ok);
    assert!(
        iss2.iter().any(|i| i.rule == "tool_setup_unbalanced_g91"),
        "expected missing G90 after G91 G28 Z0. caught, got: {iss2:#?}"
    );
}

#[test]
fn defect_08_catches_siemens_parentheses_and_missing_program_end() {
    let (prog, plan, siemens, setup_nc) = build_lathe_context("siemens_828d_lathe");

    // 8a. Siemens parenthetical comment
    let bad_paren = setup_nc.replacen("; CLEARNC", "(CLEARNC PAREN VIOLATION)", 1);
    let (sum1, iss1) = verify_tool_setup_gcode(&bad_paren, &prog, &plan, &siemens);
    assert!(!sum1.ok);
    assert!(
        iss1.iter()
            .any(|i| i.code == "CNC-GC01" && i.rule == "tool_setup_siemens_parentheses"),
        "expected tool_setup_siemens_parentheses, got: {iss1:#?}"
    );

    // 8b. Siemens M00 with parenthetical comment
    let bad_m00_paren = "\
%_N_BAD_PAREN_MPF
G18 G40 G90 G71 G95 DIAMON
M05
SUPA G00 X220. Z550. D0
T1 D0
M00 (ILLEGAL SIEMENS PAREN)
M30
";
    let (sum2, iss2) = verify_tool_setup_gcode(bad_m00_paren, &prog, &plan, &siemens);
    assert!(!sum2.ok);
    assert!(
        iss2.iter()
            .any(|i| i.rule == "tool_setup_siemens_parentheses" && i.gcode_line == 6),
        "expected Siemens paren violation at line 6, got: {iss2:#?}"
    );

    // 8c. Missing M30 / M02 on all dialects
    let (_, _, syntec, syntec_nc) = build_lathe_context("syntec_22ta");
    let no_m30 = syntec_nc.replace("M30\n", "");
    let (sum3, iss3) = verify_tool_setup_gcode(&no_m30, &prog, &plan, &syntec);
    assert!(!sum3.ok);
    assert!(
        iss3.iter()
            .any(|i| i.code == "CNC-GC01" && i.rule == "tool_setup_missing_program_end"),
        "expected tool_setup_missing_program_end, got: {iss3:#?}"
    );

    let (_, _, okuma, okuma_nc) = build_lathe_context("okuma_lb3000_ex2");
    let no_m02 = okuma_nc.replace("M02\n", "");
    let (sum4, iss4) = verify_tool_setup_gcode(&no_m02, &prog, &plan, &okuma);
    assert!(!sum4.ok);
    assert!(
        iss4.iter().any(|i| i.rule == "tool_setup_missing_program_end"),
        "expected missing M02 caught on Okuma, got: {iss4:#?}"
    );
}

#[test]
fn defect_09_catches_tool_slot_mismatch_and_honors_custom_tooling_map() {
    let (prog, plan, syntec, setup_nc) = build_lathe_context("syntec_22ta");

    // 9a. Unknown station T9900 (4-digit ISO)
    let bad_iso = setup_nc.replacen("T0100", "T9900", 1);
    let (sum1, iss1) = verify_tool_setup_gcode(&bad_iso, &prog, &plan, &syntec);
    assert!(!sum1.ok);
    assert!(
        iss1.iter().any(|i| i.rule == "tool_setup_tool_slot_mismatch"),
        "expected T9900 caught, got: {iss1:#?}"
    );

    // 9b. Valid station 01, mismatched non-zero offset T0109
    let bad_off = setup_nc.replacen("T0100", "T0109", 1);
    let (sum2, iss2) = verify_tool_setup_gcode(&bad_off, &prog, &plan, &syntec);
    assert!(!sum2.ok);
    assert!(
        iss2.iter().any(|i| i.rule == "tool_setup_tool_slot_mismatch"),
        "expected T0109 offset mismatch caught, got: {iss2:#?}"
    );

    // 9c. Unknown Okuma 6-digit station T009900
    let okuma = machines::resolve_machine("okuma_lb3000_ex2").unwrap();
    let bad_okuma = "\
OTOOL
G18 G40 G90 G95
M05
G00 X260. Z300.
T009900 (PHANTOM)
M00 (STOP)
M02
";
    let (sum3, iss3) = verify_tool_setup_gcode(bad_okuma, &prog, &plan, &okuma);
    assert!(!sum3.ok);
    assert!(
        iss3.iter().any(|i| i.rule == "tool_setup_tool_slot_mismatch" && i.gcode_line == 5),
        "expected Okuma T009900 caught at line 5, got: {iss3:#?}"
    );

    // 9d. Unknown Siemens station T99 D0
    let siemens = machines::resolve_machine("siemens_828d_lathe").unwrap();
    let bad_siemens = "\
%_N_BAD_TOOL_MPF
G18 G40 G90 G71 G95 DIAMON
M05
SUPA G00 X220. Z550. D0
T99 D0
M00 ; STOP
M30
";
    let (sum4, iss4) = verify_tool_setup_gcode(bad_siemens, &prog, &plan, &siemens);
    assert!(!sum4.ok);
    assert!(
        iss4.iter().any(|i| i.rule == "tool_setup_tool_slot_mismatch" && i.gcode_line == 5),
        "expected Siemens T99 caught at line 5, got: {iss4:#?}"
    );

    // 9e. Unknown Mill pocket T99 M06
    let (mprog, mplan, m_machine, m_nc) = build_mill3_context("mitsubishi_m80");
    let bad_mill = m_nc.replacen("T1 M06", "T99 M06", 1);
    let (sum5, iss5) = verify_tool_setup_gcode(&bad_mill, &mprog, &mplan, &m_machine);
    assert!(!sum5.ok);
    assert!(
        iss5.iter().any(|i| i.rule == "tool_setup_tool_slot_mismatch"),
        "expected Mill T99 M06 caught, got: {iss5:#?}"
    );

    // 9f. Custom ToolingMap overrides station numbers cleanly
    let mut custom_map: ToolingMap = HashMap::new();
    custom_map.insert("od_r".into(), ToolSlot::new(7, Some(17), Some(17)));
    custom_map.insert("od_f".into(), ToolSlot::simple(8));
    custom_map.insert("d10".into(), ToolSlot::simple(9));
    custom_map.insert("cutoff".into(), ToolSlot::simple(10));
    let custom_nc = "\
%
O6001 (CUSTOM TOOL CRIB SETUP)
G21 G40 G99 G18
M05
G28 U0.
G28 W0.
T0700 (OD_R)
M00 (STOP)
T0717 (OD_R WITH OFFSET 17)
M00 (STOP)
M30
%
";
    let (sum_ok, iss_ok) =
        verify_tool_setup_gcode_with_tooling(custom_nc, &prog, &plan, &syntec, Some(&custom_map));
    assert!(sum_ok.ok && iss_ok.is_empty(), "expected custom ToolingMap pass, got: {iss_ok:#?}");

    // Original T0100 is no longer a resolved slot under custom_map -> must be rejected
    let (sum_bad, iss_bad) =
        verify_tool_setup_gcode_with_tooling(&setup_nc, &prog, &plan, &syntec, Some(&custom_map));
    assert!(!sum_bad.ok);
    assert!(
        iss_bad.iter().any(|i| i.rule == "tool_setup_tool_slot_mismatch"),
        "expected T0100 rejected under custom ToolingMap, got: {iss_bad:#?}"
    );
}

#[test]
fn defect_10_catches_mazak_integrex_g28_w0_while_permitting_lathe_g28_w0() {
    let (prog, plan, mazak) = build_millturn_context("mazak_integrex_i200st");
    let bad_mazak = "\
%
O6001 (MAZAK G28 W0 DEFECT)
G21 G40 G99 G18
M05
M09
G28 U0.
G28 W0.
T01 M06 (OD_ROUGH)
M00 (STOP)
M30
%
";
    let (sum, iss) = verify_tool_setup_gcode(bad_mazak, &prog, &plan, &mazak);
    assert!(!sum.ok);
    assert!(
        iss.iter()
            .any(|i| i.code == "CNC-GC02" && i.rule == "tool_setup_mazak_g28_w0" && i.gcode_line == 7),
        "expected Mazak G28 W0. caught at line 7, got: {iss:#?}"
    );

    // Verify 2-axis Fanuc/Syntec lathe G28 W0. is NOT rejected
    let (lprog, lplan, fanuc, l_nc) = build_lathe_context("fanuc_lathe");
    assert!(l_nc.contains("G28 W0."));
    let (lsum, liss) = verify_tool_setup_gcode(&l_nc, &lprog, &lplan, &fanuc);
    assert!(lsum.ok && liss.is_empty(), "2-axis lathe G28 W0. must pass: {liss:#?}");
}

#[test]
fn merge_program_result_updates_gcode_verification_report_accurately() {
    let res = compile_program_full(
        LATHE_UNREF_SRC,
        Some("syntec_22ta"),
        None,
        Some(5001),
        Some(false),
        Some("standard"),
    );
    assert!(res.ok);
    let (_, exp_opt) = validate_source(LATHE_UNREF_SRC);
    let prog = exp_opt.unwrap();
    let plan = res.motion_plan.unwrap();
    let machine = machines::resolve_machine("syntec_22ta").unwrap();
    let setup_nc = res.tool_setup_gcode.unwrap();
    let mut report = res.gcode_verification.unwrap();
    let initial_programs = report.programs_checked;

    // 1. Merging a clean tool_setup verification keeps report.ok == true
    let (ok_sum, ok_iss) = verify_tool_setup_gcode(&setup_nc, &prog, &plan, &machine);
    let mut ok_report = report.clone();
    ok_report.merge_program_result(ok_sum, ok_iss);
    assert!(ok_report.ok);
    assert_eq!(ok_report.programs_checked, initial_programs + 1);
    assert!(ok_report.programs.iter().any(|p| p.program_key == "tool_setup" && p.ok));
    assert_eq!(ok_report.error_count, 0);

    // 2. Merging a defective tool_setup flips report.ok to false and exposes exact issue
    let bad_nc = setup_nc.replacen("G97 S1000 M03", "G96 S180 M03", 1);
    let (bad_sum, bad_iss) = verify_tool_setup_gcode(&bad_nc, &prog, &plan, &machine);
    assert_eq!(bad_iss[0].severity, Severity::Error);
    report.merge_program_result(bad_sum, bad_iss);
    assert!(!report.ok);
    assert_eq!(report.error_count, 1);
    assert!(report.programs.iter().any(|p| p.program_key == "tool_setup" && !p.ok));
    assert!(report.issues.iter().any(|i| i.program_key == "tool_setup" && i.rule == "tool_setup_forbidden_g96_css"));
}

#[test]
fn end_to_end_compile_with_options_verifies_tool_setup_across_all_dialects() {
    // Strip `referenced: false` from sources so tool_setup_gcode is triggered purely via
    // `ToolSetupOptions { include_all_tools: true, .. }` (always-on Studio / --tool-setup path).
    let lathe_src = LATHE_UNREF_SRC.replace("referenced: false", "");
    let mill3_src = MILL3_UNREF_SRC.replace("referenced: false", "");
    let millturn_src = std::fs::read_to_string(
        PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("examples")
            .join("drive_hub_integrex_i200st.cnc"),
    )
    .expect("read millturn example");

    let run_e2e = |label: &str, src: &str, ctrl: &str| {
        let mut opts = CompileOptions::default();
        opts.controller = Some(ctrl.to_string());
        opts.resolution = Some("standard".to_string());
        opts.tool_setup = ToolSetupOptions {
            include_all_tools: true,
            tool_referenced_overrides: HashMap::new(),
            ..Default::default()
        };
        let res = compile_program_with_config(src, &opts);
        assert!(
            res.ok,
            "[{label} / {ctrl}] compile_with_options failed:\n{}\ngv={:#?}",
            res.validation.format_human(),
            res.gcode_verification
        );
        let ts_nc = res
            .tool_setup_gcode
            .as_deref()
            .unwrap_or_else(|| panic!("[{label} / {ctrl}] expected Some(tool_setup_gcode)"));
        assert!(!ts_nc.trim().is_empty(), "[{label} / {ctrl}] empty tool_setup_gcode");

        let gv = res
            .gcode_verification
            .as_ref()
            .unwrap_or_else(|| panic!("[{label} / {ctrl}] expected gcode_verification"));
        assert!(
            gv.ok && gv.error_count == 0,
            "[{label} / {ctrl}] gcode_verification not ok: {:#?}\nTS NC:\n{ts_nc}",
            gv.issues
        );
        let ts_prog = gv
            .programs
            .iter()
            .find(|p| p.program_key == "tool_setup")
            .unwrap_or_else(|| {
                panic!(
                    "[{label} / {ctrl}] expected program_key == \"tool_setup\" in gv.programs: {:#?}",
                    gv.programs
                )
            });
        assert!(
            ts_prog.ok && ts_prog.modal_errors == 0,
            "[{label} / {ctrl}] tool_setup summary not ok: {ts_prog:#?}\nTS NC:\n{ts_nc}"
        );
        assert!(
            !gv.issues.iter().any(|i| i.program_key == "tool_setup"),
            "[{label} / {ctrl}] unexpected tool_setup issues: {:#?}\nTS NC:\n{ts_nc}",
            gv.issues
        );
    };

    // All 5 lathe controller families
    for ctrl in [
        "syntec_22ta",
        "fanuc_lathe",
        "haas_st20",
        "siemens_828d_lathe",
        "okuma_lb3000_ex2",
    ] {
        run_e2e("lathe", &lathe_src, ctrl);
    }

    // Mill-Turn (Mazak Integrex & Okuma Multus)
    for ctrl in ["mazak_integrex_i200st", "okuma_multus_u3000"] {
        run_e2e("mill_turn", &millturn_src, ctrl);
    }

    // 3-axis milling
    for ctrl in [
        "mitsubishi_m80",
        "fanuc_mill",
        "haas_vf2ss",
        "siemens_828d_mill",
        "okuma_genos_m560v",
    ] {
        run_e2e("mill_3axis", &mill3_src, ctrl);
    }
}
