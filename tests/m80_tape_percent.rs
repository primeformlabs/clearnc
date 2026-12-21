//! Regression tests for Mitsubishi M80/M80V `P36` EOR `%` prevention and `include_tape_percent` override.
//!
//! On Mitsubishi M80/M80V controllers, `%` is the End-Of-Record (EOR) marker.
//! Loading a `.NC` file into controller memory (`M01:\PRG2\USER\`) with `%` on Line 1 causes `P36`
//! ("EOR has been read during tape and memory mode"). Therefore `MitsubishiM80` defaults to
//! `include_tape_percent = false` (starting directly at `O1001 (...)`), while still allowing
//! `include_tape_percent: Some(true)` for legacy RS-232 serial/tape transfers.

use clearnc::{
    compile_program_full, compile_program_with_config, CompileOptions, Mill3PostOptions,
    Mill5PostOptions, ToolSetupOptions, CompiledGcode,
};

fn setup1_nc(gc: &CompiledGcode) -> &str {
    match gc {
        CompiledGcode::Single(s) => s,
        CompiledGcode::Setups(m) => m.get("setup_1").map(String::as_str).unwrap_or(""),
    }
}

const MILL3_SAMPLE: &str = r#"clearnc v1
program "M80_No_Percent" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (80mm, 60mm, 20mm) }
tools {
  referenced: false
  tool em10 { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 40mm, center_cutting: true }
}
setup "Op1" (axis: +Z) {
  workholding { type: vise, grip_z: 5mm, jaw_top_z: -15mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 35mm, clearance_z: 2mm, cut_direction: climb }
  step "Face" {
    face_mill { tool: em10, from_z: 0mm, to_z: -1mm, step_down: 1mm, speed: 4000 rpm, feed: 600 mm/min }
  }
}
"#;

const MILL5_SAMPLE: &str = r#"clearnc v1
program "M80_5X_No_Percent" {
  flavor: mill_5axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (80mm, 60mm, 30mm) }
tools {
  tool em10 { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 40mm, center_cutting: true }
}
setup "Op1" (axis: +Z) {
  workholding { type: vise, grip_z: 5mm, jaw_top_z: -20mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 40mm, clearance_z: 2mm, cut_direction: climb }
  step "Top Face" {
    work_plane "Top" (origin: (0mm, 0mm, 0mm), tilt_a: 0deg, rotate_c: 0deg) {
      face_mill { tool: em10, from_z: 0mm, to_z: -1mm, step_down: 1mm, speed: 4000 rpm, feed: 600 mm/min }
    }
  }
}
"#;

#[test]
fn mitsubishi_m80_omits_tape_percent_by_default_across_mill3_mill5_and_tool_setup() {
    // 1. 3-axis Mitsubishi M80 default: Line 1 starts with O1001, no % wrapper
    let res3 = compile_program_full(
        MILL3_SAMPLE,
        Some("mitsubishi_m80"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    assert!(res3.ok, "mill3 m80 failed:\n{}", res3.validation.format_human());
    let nc3 = setup1_nc(res3.gcode.as_ref().unwrap());
    let first3 = nc3.lines().next().unwrap_or("");
    let last3 = nc3.lines().last().unwrap_or("");
    assert!(
        first3.starts_with("O1001 "),
        "M80 Line 1 must start directly with O1001 (no leading % to avoid P36), got: {first3:?}"
    );
    assert_eq!(last3, "M30", "M80 last line must be M30 (no trailing %), got: {last3:?}");

    // Companion tool setup G-code must also omit leading/trailing %
    let ts = res3.tool_setup_gcode.as_deref().expect("tool_setup_gcode");
    let ts_first = ts.lines().next().unwrap_or("");
    let ts_last = ts.lines().last().unwrap_or("");
    assert!(
        ts_first.starts_with("O"),
        "M80 tool_setup Line 1 must start directly with O-number, got: {ts_first:?}"
    );
    assert_eq!(ts_last, "M30", "M80 tool_setup last line must be M30, got: {ts_last:?}");

    // 2. 5-axis Mitsubishi M80 default: Line 1 starts with O1001, no % wrapper
    let res5 = compile_program_full(
        MILL5_SAMPLE,
        Some("mitsubishi_m80_5axis"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    assert!(res5.ok, "mill5 m80 failed:\n{}", res5.validation.format_human());
    let nc5 = setup1_nc(res5.gcode.as_ref().unwrap());
    let first5 = nc5.lines().next().unwrap_or("");
    let last5 = nc5.lines().last().unwrap_or("");
    assert!(
        first5.starts_with("O5001 "),
        "M80 5-axis Line 1 must start directly with O5001 (no leading % to avoid P36), got: {first5:?}"
    );
    assert_eq!(last5, "M30", "M80 5-axis last line must be M30, got: {last5:?}");
}

#[test]
fn include_tape_percent_override_enables_rs232_wrapper_on_m80_and_disables_on_fanuc() {
    // 1. Explicit include_tape_percent = Some(true) on M80 (3-axis, 5-axis, tool_setup)
    let m80_on = CompileOptions {
        controller: Some("mitsubishi_m80".into()),
        mill3_post: Mill3PostOptions {
            include_tape_percent: Some(true),
            ..Default::default()
        },
        tool_setup: ToolSetupOptions {
            include_tape_percent: Some(true),
            ..Default::default()
        },
        ..Default::default()
    };
    let r3 = compile_program_with_config(MILL3_SAMPLE, &m80_on);
    assert!(r3.ok, "m80 tape-on failed:\n{}", r3.validation.format_human());
    let nc3 = setup1_nc(r3.gcode.as_ref().unwrap());
    assert_eq!(nc3.lines().next().unwrap_or(""), "%");
    assert_eq!(nc3.lines().last().unwrap_or(""), "%");
    let ts3 = r3.tool_setup_gcode.as_deref().unwrap();
    assert_eq!(ts3.lines().next().unwrap_or(""), "%");
    assert_eq!(ts3.lines().last().unwrap_or(""), "%");

    let m80_5_on = CompileOptions {
        controller: Some("mitsubishi_m80_5axis".into()),
        mill5_post: Mill5PostOptions {
            include_tape_percent: Some(true),
            ..Default::default()
        },
        ..Default::default()
    };
    let r5 = compile_program_with_config(MILL5_SAMPLE, &m80_5_on);
    assert!(r5.ok, "m80_5axis tape-on failed:\n{}", r5.validation.format_human());
    let nc5 = setup1_nc(r5.gcode.as_ref().unwrap());
    assert_eq!(nc5.lines().next().unwrap_or(""), "%");
    assert_eq!(nc5.lines().last().unwrap_or(""), "%");

    // 2. Fanuc still defaults to % ON, and Some(false) cleanly omits it
    let fanuc_default = compile_program_full(
        MILL3_SAMPLE,
        Some("fanuc_mill"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    assert!(fanuc_default.ok);
    let nc_f_def = setup1_nc(fanuc_default.gcode.as_ref().unwrap());
    assert_eq!(nc_f_def.lines().next().unwrap_or(""), "%");
    assert_eq!(nc_f_def.lines().last().unwrap_or(""), "%");

    let fanuc_off = CompileOptions {
        controller: Some("fanuc_mill".into()),
        mill3_post: Mill3PostOptions {
            include_tape_percent: Some(false),
            ..Default::default()
        },
        ..Default::default()
    };
    let r_f_off = compile_program_with_config(MILL3_SAMPLE, &fanuc_off);
    assert!(r_f_off.ok);
    let nc_f_off = setup1_nc(r_f_off.gcode.as_ref().unwrap());
    assert!(nc_f_off.lines().next().unwrap_or("").starts_with("O1001 "));
    assert_eq!(nc_f_off.lines().last().unwrap_or(""), "M30");
}
