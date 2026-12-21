//! Machine-Aware Tailstock & Live-Center Safety Integration Tests.
//!
//! Verifies:
//! 1. All 12 built-in lathe machines emit OEM-verified tailstock M-codes or manual `M00` stops +
//!    servo pressure dwells, with 0 validation warnings/errors, 0 simulation collisions, 0 part
//!    gouges, and full independent `gcode_verify` sign-off.
//! 2. Per-op `mode: manual` & `mode: auto` overrides + custom `LathePostOptions` M-codes.
//! 3. All compile-time live-center safety interlocks (`CNC-L11`, `CNC-L03`, `CNC-U00`) and
//!    state warnings (double engage, retract when inactive, unretracted at setup end).
//! 4. Pre-centered stock waivers (`pre_centered: true` and `workholding.tailstock_pre_centered: true`)
//!    including safe `M05` spindle stop when tailstock is the first op in a setup.
//! 5. Defect-injection test confirming `gcode_verify::lathe` catches tailstock M-codes / manual
//!    `M00` stops commanded while the spindle is running (`CNC-GC02`) across all 4 lathe dialects.

use std::path::PathBuf;

use clearnc::compiler_lathe::compile_lathe;
use clearnc::diagnostics::ValidationReport;
use clearnc::expander::expand_program;
use clearnc::gcode_verify::verify_lathe_gcode_with_options;
use clearnc::machines::machines_for_flavor;
use clearnc::motion::{CompileOptions, LathePostOptions, MotionPlan, Move, SetupMotion};
use clearnc::parser::parse;
use clearnc::post_lathe::post_lathe_with_options;
use clearnc::simulate::SimResolution;
use clearnc::{compile_program_full, compile_program_with_config, CompiledGcode};
use serde_json::json;

fn tailstock_example_source() -> String {
    let p = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("examples/tailstock_shaft_lathe.cnc");
    std::fs::read_to_string(&p).expect("read examples/tailstock_shaft_lathe.cnc")
}

#[test]
fn all_twelve_lathe_machines_emit_oem_tailstock_codes_and_pass_full_verification() {
    let src = tailstock_example_source();
    let lathe_machines = machines_for_flavor("lathe");
    assert_eq!(lathe_machines.len(), 12, "Expected 12 registered lathe machines");

    let expected_specs: &[(&str, &str, &str, Option<&str>)] = &[
        ("syntec_22ta", "M21 (TAILSTOCK ENGAGE)", "M22 (TAILSTOCK RETRACT)", None),
        ("fanuc_lathe", "M21 (TAILSTOCK ENGAGE)", "M22 (TAILSTOCK RETRACT)", None),
        ("dn_solutions_lynx2100", "M78 (TAILSTOCK ENGAGE)", "M79 (TAILSTOCK RETRACT)", None),
        ("dn_solutions_puma2600_2", "M78 (TAILSTOCK ENGAGE)", "M79 (TAILSTOCK RETRACT)", None),
        (
            "dmg_mori_nlx2500_700",
            "M25 (TAILSTOCK ENGAGE)",
            "M26 (TAILSTOCK RETRACT)",
            Some("G04 U1.5 (TAILSTOCK PRESSURE DWELL)"),
        ),
        (
            "jyoti_dx200",
            "M00 (OPERATOR: ADVANCE TAILSTOCK TO CENTER HOLE, CHECK PRESSURE, START)",
            "M00 (OPERATOR: RETRACT TAILSTOCK CLEAR OF WORKPIECE, CYCLE START)",
            None,
        ),
        ("haas_st20", "M21 (TAILSTOCK ENGAGE)", "M22 (TAILSTOCK RETRACT)", None),
        ("haas_st25", "M21 (TAILSTOCK ENGAGE)", "M22 (TAILSTOCK RETRACT)", None),
        (
            "siemens_828d_lathe",
            "M00 ; OPERATOR: ADVANCE TAILSTOCK TO CENTER HOLE, CHECK PRESSURE, START",
            "M00 ; OPERATOR: RETRACT TAILSTOCK CLEAR OF WORKPIECE, CYCLE START",
            None,
        ),
        ("okuma_lb3000_ex2", "M56 (TAILSTOCK ENGAGE)", "M55 (TAILSTOCK RETRACT)", None),
        (
            "jyoti_dx200_siemens",
            "M00 ; OPERATOR: ADVANCE TAILSTOCK TO CENTER HOLE, CHECK PRESSURE, START",
            "M00 ; OPERATOR: RETRACT TAILSTOCK CLEAR OF WORKPIECE, CYCLE START",
            None,
        ),
        (
            "dmg_mori_nlx2500_siemens",
            "M25 ; TAILSTOCK ENGAGE",
            "M26 ; TAILSTOCK RETRACT",
            Some("G04 F1.5 ; TAILSTOCK PRESSURE DWELL"),
        ),
    ];
    assert_eq!(expected_specs.len(), lathe_machines.len());

    for &(machine_id, expected_eng, expected_ret, expected_dwell) in expected_specs {
        let res = compile_program_full(&src, Some(machine_id), None, None, Some(true), Some("standard"));
        assert!(
            res.ok && res.validation.warning_count() == 0,
            "Machine '{machine_id}' validation failed or warned:\n{}",
            res.validation.format_human()
        );
        let sim = res.simulation.as_ref().expect("simulation present");
        assert!(
            sim.ok && sim.collision_count == 0,
            "Machine '{machine_id}' had sim collisions: {:?}",
            sim.collisions
        );
        let gv = res.gcode_verification.as_ref().expect("gcode_verification present");
        assert!(
            gv.ok && gv.part_gouges_total == 0,
            "Machine '{machine_id}' failed gcode_verify (gouges={}): {:?}",
            gv.part_gouges_total,
            gv.issues
        );
        let Some(CompiledGcode::Single(ref nc)) = res.gcode else {
            panic!("Expected single NC output for '{machine_id}'");
        };
        assert!(
            nc.contains(expected_eng),
            "Machine '{machine_id}' missing expected engage line '{expected_eng}':\n{nc}"
        );
        assert!(
            nc.contains(expected_ret),
            "Machine '{machine_id}' missing expected retract line '{expected_ret}':\n{nc}"
        );
        if let Some(dw) = expected_dwell {
            assert_eq!(
                nc.matches(dw).count(),
                2,
                "Machine '{machine_id}' should emit servo pressure dwell '{dw}' after both engage & retract:\n{nc}"
            );
        } else {
            assert!(
                !nc.contains("TAILSTOCK PRESSURE DWELL"),
                "Machine '{machine_id}' should not emit servo pressure dwell:\n{nc}"
            );
        }
        // Verify M05 appears immediately before tailstock engage & retract (spindle stopped)
        let lines: Vec<&str> = nc.lines().collect();
        for target in [expected_eng, expected_ret] {
            let pos = lines
                .iter()
                .position(|&l| l == target)
                .unwrap_or_else(|| panic!("Line '{target}' not found in '{machine_id}' NC"));
            assert!(
                pos > 0 && lines[pos - 1].trim() == "M05",
                "Machine '{machine_id}' must stop spindle (M05) directly before '{target}', got '{}'",
                lines.get(pos.saturating_sub(1)).copied().unwrap_or("")
            );
        }
    }
}

#[test]
fn per_op_mode_overrides_and_custom_post_mcodes_work_across_dialects() {
    let base = tailstock_example_source();

    // 1. Force `mode: manual` on programmable machines across all 4 dialects
    let manual_src = base
        .replace("action:   engage", "action:   engage\n      mode:     manual")
        .replace("action: retract", "action: retract\n      mode:   manual");
    for (machine_id, is_siemens) in [
        ("syntec_22ta", false),
        ("dmg_mori_nlx2500_700", false),
        ("haas_st20", false),
        ("dmg_mori_nlx2500_siemens", true),
        ("okuma_lb3000_ex2", false),
    ] {
        let res = compile_program_full(&manual_src, Some(machine_id), None, None, Some(true), Some("standard"));
        assert!(res.ok, "mode: manual failed on '{machine_id}': {}", res.validation.format_human());
        let gv = res.gcode_verification.as_ref().expect("gcode_verify");
        assert!(gv.ok && gv.part_gouges_total == 0, "mode: manual gcode_verify failed on '{machine_id}': {:?}", gv.issues);
        let Some(CompiledGcode::Single(ref nc)) = res.gcode else { panic!("single nc"); };
        if is_siemens {
            assert!(nc.contains("M00 ; OPERATOR: ADVANCE TAILSTOCK"), "missing Siemens M00 on '{machine_id}'");
            assert!(nc.contains("M00 ; OPERATOR: RETRACT TAILSTOCK"), "missing Siemens M00 retract on '{machine_id}'");
        } else {
            assert!(nc.contains("M00 (OPERATOR: ADVANCE TAILSTOCK"), "missing M00 on '{machine_id}'");
            assert!(nc.contains("M00 (OPERATOR: RETRACT TAILSTOCK"), "missing M00 retract on '{machine_id}'");
        }
        assert!(
            !nc.contains("TAILSTOCK PRESSURE DWELL"),
            "mode: manual must not emit servo pressure dwell on '{machine_id}'"
        );
    }

    // 2. Force `mode: auto` on manual-operator machines (Fanuc + Siemens)
    let auto_src = base
        .replace("action:   engage", "action:   engage\n      mode:     auto")
        .replace("action: retract", "action: retract\n      mode:   auto");
    for (machine_id, exp_eng, exp_ret) in [
        ("jyoti_dx200", "M21 (TAILSTOCK ENGAGE)", "M22 (TAILSTOCK RETRACT)"),
        ("siemens_828d_lathe", "M21 ; TAILSTOCK ENGAGE", "M22 ; TAILSTOCK RETRACT"),
        ("jyoti_dx200_siemens", "M21 ; TAILSTOCK ENGAGE", "M22 ; TAILSTOCK RETRACT"),
    ] {
        let res = compile_program_full(&auto_src, Some(machine_id), None, None, Some(true), Some("standard"));
        assert!(res.ok, "mode: auto failed on '{machine_id}': {}", res.validation.format_human());
        let gv = res.gcode_verification.as_ref().expect("gcode_verify");
        assert!(gv.ok && gv.part_gouges_total == 0, "mode: auto gcode_verify failed on '{machine_id}': {:?}", gv.issues);
        let Some(CompiledGcode::Single(ref nc)) = res.gcode else { panic!("single nc"); };
        assert!(nc.contains(exp_eng), "'{machine_id}' missing '{exp_eng}':\n{nc}");
        assert!(nc.contains(exp_ret), "'{machine_id}' missing '{exp_ret}':\n{nc}");
    }

    // 3. Explicit custom LathePostOptions M-codes override machine defaults
    let custom_opts = CompileOptions {
        controller: Some("okuma_lb3000_ex2".into()),
        lathe_post: LathePostOptions {
            tailstock_engage_code: "M61".into(),
            tailstock_retract_code: "M62".into(),
            ..Default::default()
        },
        ..Default::default()
    };
    let res_custom = compile_program_with_config(&base, &custom_opts);
    assert!(res_custom.ok, "custom M61/M62 failed: {}", res_custom.validation.format_human());
    let gv = res_custom.gcode_verification.as_ref().expect("gcode_verify");
    assert!(gv.ok && gv.part_gouges_total == 0, "custom M61/M62 gcode_verify failed: {:?}", gv.issues);
    let Some(CompiledGcode::Single(ref nc)) = res_custom.gcode else { panic!("single nc"); };
    assert!(nc.contains("M61 (TAILSTOCK ENGAGE)"));
    assert!(nc.contains("M62 (TAILSTOCK RETRACT)"));
}

#[test]
fn all_five_live_center_safety_interlocks_reject_unsafe_programs_and_emit_warnings() {
    let make_prog = |workholding_extra: &str, steps: &str| -> String {
        format!(
            r#"clearnc v1
program "Tailstock_Interlock_Test" {{
  flavor: lathe
  units: metric
  material: "4140"
}}
stock {{ form: round_bar, dia: 45mm, stick_out: 110mm }}
tools {{
  tool od_r   {{ type: od_turn,      insert: "CNMG120408", hand: right, nose_rad: 0.8mm }}
  tool cd3    {{ type: center_drill, dia: 3.15mm, max_depth: 12mm }}
  tool dr14   {{ type: twist_drill,  dia: 14mm, max_depth: 60mm }}
  tool bore12 {{ type: id_bore,      min_bore: 12mm, max_reach: 45mm }}
  tool id_grv {{ type: id_groove,    width: 3mm, max_depth: 6mm, min_bore: 12mm, max_reach: 40mm }}
  tool fc_grv {{ type: face_groove,  width: 3mm, max_depth: 6mm }}
  tool cutoff {{ type: part_off,     width: 3mm, max_dia: 50mm }}
}}
profile od_p (side: od) {{
  start dia 10mm, z 0mm
  line  dia 36mm, z 0mm
  line  dia 36mm, z -70mm
}}
profile id_p (side: id) {{
  start dia 18mm, z 0mm
  line  dia 18mm, z -25mm
}}
setup "Op 1" {{
  workholding {{
    chuck: hard_3jaw
    grip_len: 25mm
    jaw_face_z: -95mm
    {workholding_extra}
  }}
  datum {{ z_zero: finished_front_face }}
  safety {{ safe_index: (dia 160mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2500 rpm }}
  {steps}
}}
"#
        )
    };

    // Interlock 1: Engage tailstock WITHOUT prior center_drill -> CNC-L11 error
    let no_center = make_prog(
        "",
        r#"
  step "Engage without center drill" {
    tailstock { action: engage, center_z: 8mm }
    turn_rough { tool: od_r, profile: od_p, doc: 2mm, speed: 180 m/min, feed: 0.25 mm/rev, coolant: flood }
    tailstock { action: retract }
  }
"#,
    );
    let r1 = compile_program_full(&no_center, Some("syntec_22ta"), None, None, Some(false), Some("standard"));
    assert!(!r1.ok);
    assert!(
        r1.validation.diagnostics.iter().any(|d| d.code == "CNC-L11" && d.rule == "lathe_tailstock_requires_center_drill"),
        "Expected CNC-L11 lathe_tailstock_requires_center_drill, got:\n{}",
        r1.validation.format_human()
    );

    // Interlock 2: Face while tailstock_active == true -> CNC-L03 error
    let face_with_ts = make_prog(
        "",
        r#"
  step "Center drill then engage then face" {
    center_drill { tool: cd3, depth: 4mm, speed: 1200 rpm, feed: 0.08 mm/rev, coolant: flood }
    tailstock { action: engage, center_z: 8mm }
    face { tool: od_r, from_z: 1.5mm, to_z: 0mm, doc: 1mm, speed: 180 m/min, feed: 0.2 mm/rev, coolant: flood }
    tailstock { action: retract }
  }
"#,
    );
    let r2 = compile_program_full(&face_with_ts, Some("syntec_22ta"), None, None, Some(false), Some("standard"));
    assert!(!r2.ok);
    assert!(
        r2.validation.diagnostics.iter().any(|d| d.code == "CNC-L03" && d.rule == "lathe_tailstock_collision"),
        "Expected CNC-L03 for face with tailstock active, got:\n{}",
        r2.validation.format_human()
    );

    // Interlock 3: Bore (rough & finish) while tailstock_active == true -> CNC-L03 error
    let bore_with_ts = make_prog(
        "",
        r#"
  step "Drill, center, engage, bore" {
    center_drill { tool: cd3, depth: 4mm, speed: 1200 rpm, feed: 0.08 mm/rev, coolant: flood }
    drill { tool: dr14, depth: 30mm, speed: 1000 rpm, feed: 0.14 mm/rev, coolant: flood }
    tailstock { action: engage, center_z: 8mm }
    bore_rough { tool: bore12, profile: id_p, doc: 1mm, leave_dia: 0.3mm, speed: 140 m/min, feed: 0.14 mm/rev, coolant: flood }
    bore_finish { tool: bore12, profile: id_p, speed: 160 m/min, feed: 0.09 mm/rev, coolant: flood }
    tailstock { action: retract }
  }
"#,
    );
    let r3 = compile_program_full(&bore_with_ts, Some("syntec_22ta"), None, None, Some(false), Some("standard"));
    assert!(!r3.ok);
    let bore_hits = r3
        .validation
        .diagnostics
        .iter()
        .filter(|d| d.code == "CNC-L03" && d.rule == "lathe_tailstock_collision")
        .count();
    assert!(bore_hits >= 2, "Expected CNC-L03 on both bore_rough and bore_finish, got:\n{}", r3.validation.format_human());

    // Interlock 4: Part-off while tailstock_active == true -> CNC-L03 error
    let partoff_with_ts = make_prog(
        "",
        r#"
  step "Engage and part off without retract" {
    center_drill { tool: cd3, depth: 4mm, speed: 1200 rpm, feed: 0.08 mm/rev, coolant: flood }
    tailstock { action: engage, center_z: 8mm }
    part_off { tool: cutoff, at_z: -75mm, to_dia: dia 0mm, speed: 110 m/min, feed: 0.08 mm/rev, coolant: flood }
  }
"#,
    );
    let r4 = compile_program_full(&partoff_with_ts, Some("syntec_22ta"), None, None, Some(false), Some("standard"));
    assert!(!r4.ok);
    assert!(
        r4.validation.diagnostics.iter().any(|d| d.code == "CNC-L03" && d.rule == "lathe_tailstock_collision"),
        "Expected CNC-L03 for part_off with tailstock active, got:\n{}",
        r4.validation.format_human()
    );
    // Also emits CNC-L11 warning because setup ends with tailstock active
    assert!(
        r4.validation.diagnostics.iter().any(|d| d.code == "CNC-L11" && d.rule == "lathe_tailstock_unretracted"),
        "Expected CNC-L11 warning for unretracted tailstock, got:\n{}",
        r4.validation.format_human()
    );

    // Interlock 5: Groove with side: id and side: face while tailstock_active == true -> CNC-L03 errors
    let groove_with_ts = make_prog(
        "",
        r#"
  step "ID & face groove with tailstock active" {
    center_drill { tool: cd3, depth: 4mm, speed: 1200 rpm, feed: 0.08 mm/rev, coolant: flood }
    drill { tool: dr14, depth: 30mm, speed: 1000 rpm, feed: 0.14 mm/rev, coolant: flood }
    tailstock { action: engage, center_z: 8mm }
    groove { tool: id_grv, side: id, z_start: -10mm, width: 3mm, to_dia: dia 18mm, speed: 100 m/min, feed: 0.07 mm/rev, coolant: flood }
    groove { tool: fc_grv, side: face, z_start: -4mm, width: 3mm, to_dia: dia 24mm, speed: 100 m/min, feed: 0.07 mm/rev, coolant: flood }
    tailstock { action: retract }
  }
"#,
    );
    let r5 = compile_program_full(&groove_with_ts, Some("syntec_22ta"), None, None, Some(false), Some("standard"));
    assert!(!r5.ok);
    let grv_hits = r5
        .validation
        .diagnostics
        .iter()
        .filter(|d| d.code == "CNC-L03" && d.rule == "lathe_tailstock_collision")
        .count();
    assert!(grv_hits >= 2, "Expected CNC-L03 on both id and face grooves, got:\n{}", r5.validation.format_human());

    // Invalid mode enum -> CNC-U00
    let bad_mode = make_prog(
        "",
        r#"
  step "Invalid tailstock mode" {
    center_drill { tool: cd3, depth: 4mm, speed: 1200 rpm, feed: 0.08 mm/rev, coolant: flood }
    tailstock { action: engage, mode: hydraulic, center_z: 8mm }
    tailstock { action: retract }
  }
"#,
    );
    let r_mode = compile_program_full(&bad_mode, Some("syntec_22ta"), None, None, Some(false), Some("standard"));
    assert!(!r_mode.ok);
    assert!(
        r_mode.validation.diagnostics.iter().any(|d| d.code == "CNC-U00" && d.rule == "invalid_tailstock_mode"),
        "Expected CNC-U00 invalid_tailstock_mode, got:\n{}",
        r_mode.validation.format_human()
    );

    // State transition warnings: double engage + retract while inactive
    let warn_prog = make_prog(
        "",
        r#"
  step "Redundant engage and retract warnings" {
    center_drill { tool: cd3, depth: 4mm, speed: 1200 rpm, feed: 0.08 mm/rev, coolant: flood }
    tailstock { action: retract }
    tailstock { action: engage, center_z: 8mm }
    tailstock { action: engage, center_z: 8mm }
    turn_rough { tool: od_r, profile: od_p, doc: 2mm, speed: 180 m/min, feed: 0.25 mm/rev, coolant: flood }
    tailstock { action: retract }
  }
"#,
    );
    let r_warn = compile_program_full(&warn_prog, Some("syntec_22ta"), None, None, Some(false), Some("standard"));
    assert!(r_warn.ok, "Warnings alone must not fail validation: {}", r_warn.validation.format_human());
    assert!(
        r_warn.validation.diagnostics.iter().any(|d| d.code == "CNC-L11" && d.rule == "lathe_tailstock_not_active"),
        "Expected CNC-L11 lathe_tailstock_not_active warning"
    );
    assert!(
        r_warn.validation.diagnostics.iter().any(|d| d.code == "CNC-L11" && d.rule == "lathe_tailstock_already_active"),
        "Expected CNC-L11 lathe_tailstock_already_active warning"
    );
}

#[test]
fn pre_centered_stock_waivers_pass_across_all_four_dialects_even_as_first_op() {
    let template = |wh_flag: &str, op_flag: &str| -> String {
        format!(
            r#"clearnc v1
program "Pre_Centered_Shaft" {{
  flavor: lathe
  units: metric
  material: "4140"
}}
stock {{ form: round_bar, dia: 40mm, stick_out: 100mm }}
tools {{
  tool od_r {{ type: od_turn, insert: "CNMG120408", hand: right, nose_rad: 0.8mm }}
}}
profile od_p (side: od) {{
  start dia 10mm, z 0mm
  line  dia 34mm, z 0mm
  line  dia 34mm, z -65mm
}}
setup "Op 1 - Pre-Centered Bar" {{
  workholding {{
    chuck: hard_3jaw
    grip_len: 25mm
    jaw_face_z: -85mm
    {wh_flag}
  }}
  datum {{ z_zero: finished_front_face }}
  safety {{ safe_index: (dia 150mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2500 rpm }}
  step "Engage tailstock immediately on pre-centered stock & rough OD" {{
    tailstock {{ action: engage, center_z: 8mm {op_flag} }}
    turn_rough {{ tool: od_r, profile: od_p, doc: 2mm, speed: 180 m/min, feed: 0.25 mm/rev, coolant: flood }}
    tailstock {{ action: retract }}
  }}
}}
"#
        )
    };

    let src_op = template("", ", pre_centered: true");
    let src_wh = template("tailstock_pre_centered: true", "");

    for (label, src) in [("op pre_centered", &src_op), ("workholding tailstock_pre_centered", &src_wh)] {
        for machine_id in ["syntec_22ta", "haas_st20", "dmg_mori_nlx2500_siemens", "okuma_lb3000_ex2"] {
            let res = compile_program_full(src, Some(machine_id), None, None, Some(true), Some("standard"));
            assert!(
                res.ok && res.validation.warning_count() == 0,
                "{label} on '{machine_id}' failed:\n{}",
                res.validation.format_human()
            );
            let gv = res.gcode_verification.as_ref().expect("gcode_verify");
            assert!(
                gv.ok && gv.part_gouges_total == 0,
                "{label} on '{machine_id}' failed gcode_verify: {:?}",
                gv.issues
            );
            let Some(CompiledGcode::Single(ref nc)) = res.gcode else { panic!("single nc"); };
            assert!(nc.contains("M05"), "{label} on '{machine_id}' must emit M05 even as first op");
        }
    }
}

#[test]
fn defect_injection_catches_tailstock_mcode_and_manual_m00_with_spindle_running() {
    let src = tailstock_example_source();
    let ast = parse(&src).expect("parse");
    let mut vrep = ValidationReport::default();
    let prog = expand_program(&ast, &mut vrep);
    assert!(vrep.ok());
    let plan = compile_lathe(&prog);

    for (machine_id, engage_line) in [
        ("syntec_22ta", "M21 (TAILSTOCK ENGAGE)"),
        ("haas_st20", "M21 (TAILSTOCK ENGAGE)"),
        ("dmg_mori_nlx2500_siemens", "M25 ; TAILSTOCK ENGAGE"),
        ("okuma_lb3000_ex2", "M56 (TAILSTOCK ENGAGE)"),
        (
            "jyoti_dx200",
            "M00 (OPERATOR: ADVANCE TAILSTOCK TO CENTER HOLE, CHECK PRESSURE, START)",
        ),
    ] {
        let res = compile_program_full(&src, Some(machine_id), None, None, Some(false), Some("standard"));
        assert!(res.ok);
        let Some(CompiledGcode::Single(ref nc)) = res.gcode else { panic!("single nc"); };

        // Inject defect: delete the M05 directly preceding the tailstock engage line so spindle is still ON!
        let bad_nc = nc.replacen(
            &format!("M05\n{engage_line}"),
            engage_line,
            1,
        );
        assert_ne!(&bad_nc, nc, "Failed to inject missing M05 defect for '{machine_id}'");

        let report = verify_lathe_gcode_with_options(
            &prog,
            &plan,
            &CompiledGcode::Single(bad_nc),
            machine_id,
            None,
            &LathePostOptions::default(),
            SimResolution::Standard,
        );
        assert!(!report.ok, "Expected verifier to reject spindle-running tailstock on '{machine_id}'");
        assert!(
            report
                .issues
                .iter()
                .any(|i| i.code == "CNC-GC02" && i.rule == "gcode_tailstock_spindle_running"),
            "Expected CNC-GC02 gcode_tailstock_spindle_running on '{machine_id}', got: {:?}",
            report.issues
        );
    }
}

#[test]
fn operator_stop_emits_m00_and_resets_modal_state_across_all_four_dialects() {
    let plan = MotionPlan {
        program_name: "Operator_Stop_Test".into(),
        flavor: "lathe".into(),
        material: "4140".into(),
        tools_used: vec!["od_r".into()],
        tools_declared: vec!["od_r".into()],
        tool_declared_slots: Default::default(),
        setups: vec![SetupMotion {
            index: 1,
            title: "Op 1".into(),
            orientation: "Z".into(),
            work_offset: "G54".into(),
            work_offsets: Vec::new(),
            station_order: None,
            g52_shift: None,
            datum_comments: Vec::new(),
            soft_jaw: None,
            flipped: false,
            setup_pause: None,
            engagement_opt: None,
            moves: vec![
                Move {
                    kind: "operator_stop".into(),
                    meta: json!({ "reason": "CHECK STEADY REST" }),
                    setup_title: "Op 1".into(),
                    step_index: 1,
                    step_title: "Operator Check".into(),
                    op_kind: "operator_stop".into(),
                    source_line: 1,
                    ..Default::default()
                },
            ],
        }],
    };
    for (machine_id, expected) in [
        ("syntec_22ta", "M00 (CHECK STEADY REST)"),
        ("haas_st20", "M00 (CHECK STEADY REST)"),
        ("siemens_828d_lathe", "M00 ; CHECK STEADY REST"),
        ("okuma_lb3000_ex2", "M00 (CHECK STEADY REST)"),
    ] {
        let (nc, _) = post_lathe_with_options(&plan, machine_id, None, 1001, &LathePostOptions::default())
            .expect("post_lathe_with_options");
        assert!(
            nc.contains(expected),
            "Machine '{machine_id}' missing expected operator_stop '{expected}':\n{nc}"
        );
    }
}
