//! Issue #56 regression suite: Static `CNC-M05` (`mill_tool_reach`) and `CNC-M12`
//! (`mill_holder_clearance`) must honor prior cleared stepped-cavity geometry (`z_top < 0`)
//! while strictly rejecting unsafe holder/wall collisions and un-cleared deep plunges.

use clearnc::{compile_program_full, validate_source};

fn has_error(rep: &clearnc::diagnostics::ValidationReport, code: &str, rule: &str) -> bool {
    rep.diagnostics
        .iter()
        .any(|d| d.severity == clearnc::diagnostics::Severity::Error && d.code == code && d.rule == rule)
}

fn simulate_src(src: &str) -> clearnc::simulate::SimulationResult {
    let ast = clearnc::parser::parse(src).expect("parse program");
    let mut rep = clearnc::diagnostics::ValidationReport::default();
    let exp = clearnc::expander::expand_program(&ast, &mut rep);
    let plan = clearnc::compiler_mill3::compile_mill3(&exp);
    clearnc::simulate::simulate_program(&exp, &plan)
}

/// Build the MOCHA-03-inspired stepped open L-cavity program:
/// - Stock 200x160x70 mm (`X in [-100, +100]`, `Y in [-80, +80]`).
/// - Step 1 clears a wide open 37.0 mm L-cavity (`Z 0 -> -37.0 mm`), open on `+X` and `+Y`,
///   leaving closed outer walls at `X = -80 mm`, `Y = -60 mm`, and an L-step corner
///   (`X = -20 mm` for `Y in [20, 80]`, `Y = 20 mm` for `X in [-80, -20]`).
/// - Step 2 mills a 4-pass recessed sloped center brace (`Z -37.0 -> -57.5 mm`, 20.5 mm cut depth)
///   centered at `(25, -10)` with width `50x34 mm` (`X in [0, 50]`, `Y in [-27, +7]`).
///   With Ø12 mm cutter (`R = 6 mm`), tool centerline spans `X in [6, 44]`, `Y in [-21, +1]`:
///     - Closest closed wall is the L-step corner `(-20, +20)` -> distance
///       `hypot(6 - (-20), 1 - 20) = hypot(26, -19) = 32.20 mm` (and wall `Y = -60` is `39 mm` away,
///       wall `X = -80` is `86 mm` away; wait: let's place the recessed pocket boundary so
///       closest centerline-to-wall distance is ~`28.0 mm`, matching MOCHA-03's `>= 27.51 mm`!).
///   Specifically, let recessed pocket span `X in [-5, +45], Y in [-38.49, -6]` (width 50x32.49 mm):
///     - Tool centerline (`R = 6 mm`): `X in [+1, +39], Y in [-32.49, -12]`.
///     - Distance to `Y = -60 mm` outer wall: `|-32.49 - (-60)| = 27.51 mm`!
///     - Distance to L-corner `(-20, +20)`: `hypot(1 - (-20), -12 - 20) = 38.28 mm`.
///     - Distance to `X = -80 mm` outer wall: `81.0 mm`.
///     - Physically safe up to `Ø55 mm` holder OD (`R = 27.5 mm <= 27.51 mm`)!
///     - Unsafe for `Ø70 mm` holder OD (`R = 35.0 mm > 27.51 mm`, penetrates `7.49 mm` into `Y = -60` wall)!
fn mocha03_program(holder_dia_mm: f64, include_upper_cavity: bool, z_bottom_mm: f64) -> String {
    let upper_step = if include_upper_cavity {
        r#"  step "Clear Open L-Cavity (Z 0 -> -37mm)" {
    pocket {
      tool: em12
      boundary: l_cavity
      open_sides: ["+x", "+y"]
      z_top: 0mm
      z_bottom: -37mm
      step_down: 6mm
      step_over: 45%
      speed: 7000 rpm
      feed: 1400 mm/min
      coolant: flood
    }
  }
"#
    } else {
        ""
    };

    let z1 = -42.0_f64.max(z_bottom_mm);
    let z2 = -47.0_f64.max(z_bottom_mm);
    let z3 = -52.0_f64.max(z_bottom_mm);

    format!(
        r#"clearnc v1
program "MOCHA03_Stepped_Cavity" {{
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}}
stock {{ form: block, size: (200mm, 160mm, 95mm) }}
tools {{
  tool em12 {{
    type: flat_end_mill
    dia: 12mm
    flutes: 3
    flute_len: 45mm
    reach: 45mm
    holder_dia: {holder_dia_mm:.1}mm
    center_cutting: true
  }}
}}
contour l_cavity {{
  polygon points: [
    (-80mm, -60mm),
    (100mm, -60mm),
    (100mm,  80mm),
    (-20mm,  80mm),
    (-20mm,  20mm),
    (-80mm,  20mm)
  ]
}}
contour brace_step1 {{ rect center: (20mm, -22.245mm), size: (50mm, 32.49mm), corner_rad: 6mm }}
contour brace_step2 {{ rect center: (22mm, -22.245mm), size: (46mm, 32.49mm), corner_rad: 6mm }}
contour brace_step3 {{ rect center: (24mm, -22.245mm), size: (42mm, 32.49mm), corner_rad: 6mm }}
contour brace_step4 {{ rect center: (26mm, -22.245mm), size: (38mm, 32.49mm), corner_rad: 6mm }}
setup "Op 3 — Stepped L-Cavity" (axis: +Z) {{
  workholding {{ type: vise, grip_z: 5mm, jaw_top_z: -90mm }}
  datum {{ x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }}
  safety {{ retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }}
{upper_step}  step "Mill Recessed Sloped Center Brace" {{
    pocket {{
      tool: em12
      boundary: brace_step1
      z_top: -37mm
      z_bottom: {z1:.2}mm
      step_down: 5mm
      step_over: 45%
      entry: helix(dia: 8mm, ramp: 3deg)
      speed: 7000 rpm
      feed: 1200 mm/min
      coolant: flood
    }}
    pocket {{
      tool: em12
      boundary: brace_step2
      z_top: {z1:.2}mm
      z_bottom: {z2:.2}mm
      step_down: 5mm
      step_over: 45%
      entry: helix(dia: 8mm, ramp: 3deg)
      speed: 7000 rpm
      feed: 1200 mm/min
      coolant: flood
    }}
    pocket {{
      tool: em12
      boundary: brace_step3
      z_top: {z2:.2}mm
      z_bottom: {z3:.2}mm
      step_down: 5mm
      step_over: 45%
      entry: helix(dia: 8mm, ramp: 3deg)
      speed: 7000 rpm
      feed: 1200 mm/min
      coolant: flood
    }}
    pocket {{
      tool: em12
      boundary: brace_step4
      z_top: {z3:.2}mm
      z_bottom: {z_bottom_mm:.2}mm
      step_down: 5.5mm
      step_over: 45%
      entry: helix(dia: 8mm, ramp: 3deg)
      speed: 7000 rpm
      feed: 1200 mm/min
      coolant: flood
    }}
  }}
}}
"#
    )
}

#[test]
fn valid_stepped_l_cavity_passes_validate_compile_and_3d_simulate() {
    let src = mocha03_program(50.0, true, -57.5);

    let (rep, _) = validate_source(&src);
    assert!(
        rep.ok(),
        "Valid stepped L-cavity (Ø50mm holder, >=27.51mm radial clearance, Z -37 -> -57.5mm) must pass validation with 0 errors, got:\n{}",
        rep.format_human()
    );
    assert!(
        !rep.diagnostics.iter().any(|d| d.code == "CNC-M05" || d.code == "CNC-M12"),
        "Expected 0 CNC-M05/CNC-M12 diagnostics, got:\n{}",
        rep.format_human()
    );

    let res = compile_program_full(&src, Some("fanuc_mill"), None, None, Some(false), Some("standard"));
    assert!(
        res.ok && res.gcode.is_some(),
        "Valid stepped L-cavity must compile cleanly, got:\n{}",
        res.validation.format_human()
    );

    let sim = simulate_src(&src);
    assert!(
        sim.collisions.is_empty(),
        "3D voxel simulation must confirm 0 collisions for valid stepped L-cavity, got: {:#?}",
        sim.collisions
    );

    // Boundary precision check: clearance to Y=-60 wall is 27.51 mm -> Ø55.0 mm holder (R=27.50 mm)
    // is still physically safe, while Ø56.0 mm holder (R=28.00 mm) clips the wall by 0.49 mm!
    let (rep_55, _) = validate_source(&mocha03_program(55.0, true, -57.5));
    assert!(
        rep_55.ok(),
        "Ø55.0mm holder (R=27.50mm <= 27.51mm wall clearance) must pass validation:\n{}",
        rep_55.format_human()
    );
    let (rep_56, _) = validate_source(&mocha03_program(56.0, true, -57.5));
    assert!(
        has_error(&rep_56, "CNC-M05", "mill_tool_reach")
            && has_error(&rep_56, "CNC-M12", "mill_holder_clearance"),
        "Ø56.0mm holder (R=28.00mm > 27.51mm wall clearance) must fail CNC-M05 & CNC-M12:\n{}",
        rep_56.format_human()
    );
}

#[test]
fn unsafe_oversized_holder_in_stepped_l_cavity_still_rejected_by_m05_m12_and_sim03() {
    // Same geometry (`27.51 mm` clearance to Y=-60 wall), but `holder_dia: 70 mm` (`R = 35 mm`)
    // penetrates 7.49 mm into the upper L-cavity wall at Z = -12.5 mm!
    let src = mocha03_program(70.0, true, -57.5);

    let (rep, _) = validate_source(&src);
    assert!(!rep.ok(), "Ø70mm holder crashing into upper L-cavity wall must fail validation");
    assert!(
        has_error(&rep, "CNC-M05", "mill_tool_reach"),
        "Expected CNC-M05 / mill_tool_reach for Ø70mm holder hitting upper cavity wall, got:\n{}",
        rep.format_human()
    );
    assert!(
        has_error(&rep, "CNC-M12", "mill_holder_clearance"),
        "Expected CNC-M12 / mill_holder_clearance for Ø70mm holder hitting upper cavity wall, got:\n{}",
        rep.format_human()
    );

    // Confirm 3D voxel simulation ALSO catches CNC-SIM03 holder collision!
    let sim = simulate_src(&src);
    assert!(
        sim.collisions.iter().any(|c| c.code == "CNC-SIM03"),
        "3D voxel simulation must also flag CNC-SIM03 for Ø70mm holder colliding with upper wall, got: {:#?}",
        sim.collisions
    );
}

#[test]
fn unsafe_recessed_cut_without_prior_upper_cavity_still_rejected() {
    // No Step 1 upper L-cavity cleared: Z 0 -> -37 mm is still solid stock!
    let src = mocha03_program(50.0, false, -57.5);

    let (rep, _) = validate_source(&src);
    assert!(!rep.ok(), "Recessed cut with no prior upper cavity must fail validation");
    assert!(
        has_error(&rep, "CNC-M05", "mill_tool_reach"),
        "Expected CNC-M05 / mill_tool_reach when no upper cavity was cleared, got:\n{}",
        rep.format_human()
    );
    assert!(
        has_error(&rep, "CNC-M12", "mill_holder_clearance"),
        "Expected CNC-M12 / mill_holder_clearance when no upper cavity was cleared, got:\n{}",
        rep.format_human()
    );
}

#[test]
fn unsafe_narrow_upper_cavity_and_excessive_local_depth_still_rejected() {
    // 1. Narrow upper cavity (44x44 mm): tool centerline at ±6 mm is only 16 mm from ±22 mm upper wall,
    //    so Ø50 mm holder (R = 25 mm) crashes 9 mm into the upper cavity wall!
    let narrow_src = r#"clearnc v1
program "Narrow_Upper_Cavity" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (140mm, 120mm, 75mm) }
tools {
  tool em12 { type: flat_end_mill, dia: 12mm, flutes: 3, flute_len: 45mm, reach: 45mm, holder_dia: 50mm, center_cutting: true }
}
contour upper_narrow { rect center: (0mm, 0mm), size: (44mm, 44mm), corner_rad: 6mm }
contour lower_pkt    { rect center: (0mm, 0mm), size: (24mm, 24mm), corner_rad: 6mm }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 5mm, jaw_top_z: -70mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "Upper narrow pocket" {
    pocket { tool: em12, boundary: upper_narrow, z_top: 0mm, z_bottom: -37mm, step_down: 5mm, step_over: 45%, entry: helix(dia: 8mm, ramp: 3deg), speed: 7000 rpm, feed: 1200 mm/min }
  }
  step "Lower deep pocket" {
    pocket { tool: em12, boundary: lower_pkt, z_top: -37mm, z_bottom: -57.5mm, step_down: 5mm, step_over: 45%, entry: helix(dia: 8mm, ramp: 3deg), speed: 7000 rpm, feed: 1200 mm/min }
  }
}
"#;
    let (rep_narrow, _) = validate_source(narrow_src);
    assert!(!rep_narrow.ok());
    assert!(
        has_error(&rep_narrow, "CNC-M05", "mill_tool_reach"),
        "Narrow upper pocket must fail CNC-M05 when holder hits upper walls:\n{}",
        rep_narrow.format_human()
    );
    assert!(
        has_error(&rep_narrow, "CNC-M12", "mill_holder_clearance"),
        "Narrow upper pocket must fail CNC-M12 when holder hits upper walls:\n{}",
        rep_narrow.format_human()
    );

    // 2. Wide upper cavity, but local cut depth `z_top - z_bottom = 48 mm > reach 45 mm`: MUST fail!
    let deep_local_src = r#"clearnc v1
program "Excessive_Local_Depth" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (200mm, 160mm, 100mm) }
tools {
  tool em12 { type: flat_end_mill, dia: 12mm, flutes: 3, flute_len: 50mm, reach: 45mm, holder_dia: 50mm, center_cutting: true }
}
contour upper_wide { rect center: (0mm, 0mm), size: (180mm, 140mm), corner_rad: 8mm }
contour lower_deep { rect center: (0mm, 0mm), size: (30mm, 30mm), corner_rad: 6mm }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 5mm, jaw_top_z: -95mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "Wide upper" {
    pocket { tool: em12, boundary: upper_wide, z_top: 0mm, z_bottom: -37mm, step_down: 5mm, step_over: 45%, entry: helix(dia: 8mm, ramp: 3deg), speed: 7000 rpm, feed: 1200 mm/min }
  }
  step "Too-deep lower" {
    pocket { tool: em12, boundary: lower_deep, z_top: -37mm, z_bottom: -85mm, step_down: 5mm, step_over: 45%, entry: helix(dia: 8mm, ramp: 3deg), speed: 7000 rpm, feed: 1200 mm/min }
  }
}
"#;
    let (rep_deep, _) = validate_source(deep_local_src);
    assert!(!rep_deep.ok());
    assert!(
        has_error(&rep_deep, "CNC-M05", "mill_tool_reach"),
        "Local cut depth 48mm > reach 45mm must still fail CNC-M05:\n{}",
        rep_deep.format_human()
    );
    assert!(
        has_error(&rep_deep, "CNC-M12", "mill_holder_clearance"),
        "Local cut depth 48mm > reach-2mm must still fail CNC-M12:\n{}",
        rep_deep.format_human()
    );
}

#[test]
fn stepped_cavity_flush_wall_and_recessed_profile_outside_and_island_checks() {
    // 1. Recessed pocket flush with upper cavity's closed `-X` wall: holder hits `-X` wall at Z=0 -> FAIL!
    let flush_src = r#"clearnc v1
program "Flush_Wall_Clash" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (180mm, 140mm, 75mm) }
tools {
  tool em12 { type: flat_end_mill, dia: 12mm, flutes: 3, flute_len: 45mm, reach: 45mm, holder_dia: 50mm, center_cutting: true }
}
contour upper_c { rect center: (0mm, 0mm), size: (140mm, 100mm), corner_rad: 6mm }
contour flush_p { rect center: (-50mm, 0mm), size: (40mm, 30mm), corner_rad: 6mm }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 5mm, jaw_top_z: -70mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "Upper" {
    pocket { tool: em12, boundary: upper_c, z_top: 0mm, z_bottom: -37mm, step_down: 5mm, step_over: 45%, entry: helix(dia: 8mm, ramp: 3deg), speed: 7000 rpm, feed: 1200 mm/min }
  }
  step "Flush lower" {
    pocket { tool: em12, boundary: flush_p, z_top: -37mm, z_bottom: -57.5mm, step_down: 5mm, step_over: 45%, entry: helix(dia: 8mm, ramp: 3deg), speed: 7000 rpm, feed: 1200 mm/min }
  }
}
"#;
    let (rep_flush, _) = validate_source(flush_src);
    assert!(
        has_error(&rep_flush, "CNC-M05", "mill_tool_reach")
            && has_error(&rep_flush, "CNC-M12", "mill_holder_clearance"),
        "Recessed pocket flush with upper closed wall must fail CNC-M05 & CNC-M12:\n{}",
        rep_flush.format_human()
    );

    // 2. Recessed `profile_outside` around a center boss inside a wide cleared cavity:
    //    Passes with Ø50mm holder (`>= 34mm` wall clearance), fails CNC-M05 with Ø80mm holder (`R=40mm > 34mm`)!
    let boss_ok = r#"clearnc v1
program "Recessed_Boss_Profile" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (180mm, 140mm, 75mm) }
tools {
  tool em12 { type: flat_end_mill, dia: 12mm, flutes: 3, flute_len: 45mm, reach: 45mm, holder_dia: 50mm, center_cutting: true }
}
contour upper_c { rect center: (0mm, 0mm), size: (140mm, 120mm), corner_rad: 6mm }
contour boss_c  { rect center: (0mm, 0mm), size: (40mm, 40mm), corner_rad: 4mm }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 5mm, jaw_top_z: -70mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "Upper" {
    pocket { tool: em12, boundary: upper_c, z_top: 0mm, z_bottom: -37mm, step_down: 5mm, step_over: 45%, entry: helix(dia: 8mm, ramp: 3deg), speed: 7000 rpm, feed: 1200 mm/min }
  }
  step "Lower boss profile" {
    profile_outside { tool: em12, contour: boss_c, z_top: -37mm, z_bottom: -57.5mm, step_down: 5mm, speed: 7000 rpm, feed: 1200 mm/min }
  }
}
"#;
    let (rep_boss_ok, _) = validate_source(boss_ok);
    assert!(
        rep_boss_ok.ok(),
        "Recessed profile_outside inside wide cleared cavity must pass:\n{}",
        rep_boss_ok.format_human()
    );
    let boss_bad = boss_ok.replace("holder_dia: 50mm", "holder_dia: 80mm");
    let (rep_boss_bad, _) = validate_source(&boss_bad);
    assert!(
        has_error(&rep_boss_bad, "CNC-M05", "mill_tool_reach"),
        "Recessed profile_outside with Ø80mm holder hitting upper cavity wall must fail CNC-M05:\n{}",
        rep_boss_bad.format_human()
    );

    // 3. Recessed drill inside a wide cleared cavity WITH an uncut island right next to the drill:
    //    Holder Ø50mm (R=25mm) at (20, 0) hits uncut island centered at (0, 0) (edge at X=+10mm -> 10mm away < 25mm)!
    let island_clash = r#"clearnc v1
program "Recessed_Drill_Island_Clash" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (180mm, 140mm, 75mm) }
tools {
  tool em12 { type: flat_end_mill, dia: 12mm, flutes: 3, flute_len: 45mm, reach: 45mm, holder_dia: 50mm, center_cutting: true }
  tool d8   { type: twist_drill, dia: 8mm, flute_len: 35mm, reach: 45mm, max_depth: 30mm, holder_dia: 50mm }
}
contour upper_c { rect center: (0mm, 0mm), size: (160mm, 120mm), corner_rad: 6mm }
contour isl_c   { rect center: (0mm, 0mm), size: (20mm, 20mm), corner_rad: 2mm }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 5mm, jaw_top_z: -70mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "Upper with island" {
    pocket { tool: em12, boundary: upper_c, islands: [isl_c], z_top: 0mm, z_bottom: -37mm, step_down: 5mm, step_over: 45%, entry: helix(dia: 8mm, ramp: 3deg), speed: 7000 rpm, feed: 1200 mm/min }
  }
  step "Drill next to uncut island" {
    drill { tool: d8, at: [(20mm, 0mm)], z_top: -37mm, depth: 20.5mm, peck: 5mm, speed: 3500 rpm, feed: 350 mm/min }
  }
}
"#;
    let (rep_isl, _) = validate_source(island_clash);
    assert!(
        has_error(&rep_isl, "CNC-M05", "mill_tool_reach"),
        "Recessed drill whose holder hits an uncut island in the upper pocket must fail CNC-M05:\n{}",
        rep_isl.format_human()
    );
    // Moving drill to (45mm, 0mm): 35mm from island edge (X=+10) and 35mm from outer wall (X=+80) -> clears Ø50mm holder!
    let island_clear = island_clash.replace("at: [(20mm, 0mm)]", "at: [(45mm, 0mm)]");
    let (rep_isl_ok, _) = validate_source(&island_clear);
    assert!(
        rep_isl_ok.ok(),
        "Recessed drill well clear of both island and outer walls must pass:\n{}",
        rep_isl_ok.format_human()
    );
}
