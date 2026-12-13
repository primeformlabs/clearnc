use clearnc::compile_program_full;
use clearnc::diagnostics::Severity;

fn assert_close(actual: f64, expected: f64, tol: f64, label: &str) {
    assert!(
        (actual - expected).abs() <= tol,
        "{label}: expected {expected:.3} +/- {tol:.3}, got {actual:.3}"
    );
}

/// 4-setup MOCHA03-style L-bracket reproducing Rajesh's Setup 4 split-between-jaws failure
/// (`trim_front_full_depth == false`) vs the clean trimmed L-bracket (`trim_front_full_depth == true`).
///
/// - When `trim_front_full_depth == false`:
///   * Op 1 only trims `front_alw = 22.2mm` down to `-42.2mm`, leaving a solid 22.2mm front scrap block
///     from `Op 4 X = 42.2mm` to `142mm`.
///   * Op 3 (`stand_left_up`) mills the left cavity down to `-38mm` (clearing the bottom above Op 4's
///     parallels while leaving the center web / connecting neck + upper front scrap block at `Op 4 Z ∈ [-76, 0]`).
///   * Entering Op 4 (`stand_right_up`, `parallels_top_z: -part_x`, `jaw_top_z: -60mm`), the front jaw
///     clamps onto that leftover front scrap block at `Y = -112.2mm` while the rear jaw clamps Datum B at `Y = 0mm`.
///   * Op 4's cavity/web cut mills through the connecting neck, **splitting the workpiece between the vise jaws**!
///     -> MUST FAIL validation with blocking `CNC-SIM07` (and `CNC-SIM09` for the unsupported front parallel!).
///
/// - When `clear_jaw_zone_in_op3 == true` (the real shop-floor fix!):
///   * Op 3 (`stand_left_up`) mills `op3_left_cavity` all the way past the Op 4 `jaw_top_z = -60mm` plane
///     (down to `-58.0mm`), turning the entire lower portion of the front billet excess into chips BEFORE Op 4!
///   * Entering Op 4 (`stand_right_up`), the jaw clamping zone `Z ∈ [-114, -60]` has ZERO front scrap block:
///     the front jaw closes flush onto Base A at `Y = -34.9mm`, the rear jaw sits flush on Datum B at `Y = +55.1mm`,
///     both parallels sit directly under real bottom metal, Op 4 mills `right_cavity` cleanly ABOVE `jaw_top_z`
///     (keeping the clamping load path continuous), and an off-center spacer-block advisory (`CNC-SIM06` warning)
///     is emitted for the single-leg Base A clamp.
fn mocha03_four_setup_l_bracket(clear_jaw_zone_in_op3: bool) -> String {
    let op3_cav_z = if clear_jaw_zone_in_op3 {
        "-58.0mm"
    } else {
        "-42.0mm"
    };
    let op4_cav_z = if clear_jaw_zone_in_op3 {
        "-54.0mm"
    } else {
        "-58.0mm"
    };
    let op4_web_step = if clear_jaw_zone_in_op3 {
        ""
    } else {
        r#"
  step "Cut through connecting neck between L-bracket and front scrap block" {
    pocket {
      tool: rough_12,
      boundary: op4_split_neck,
      z_top: -40.0mm,
      z_bottom: -74.0mm,
      step_down: 5.0mm,
      step_over: 45%,
      entry: ramp(angle: 3deg),
      speed: 4500 rpm,
      feed: 1100 mm/min
    }
  }
"#
    };
    format!(
        r#"clearnc v1

program "MOCHA03_Setup4_WorkholdingIntegrity" {{
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
  author:   engineer
}}

params {{
  stock_x   = 114.5mm
  stock_y   = 114.2mm
  stock_h   = 152.0mm

  left_alw  = 0.15mm
  right_alw = 0.35mm
  back_alw  = 2.00mm
  base_alw  = 10.00mm

  part_x    = 114.0mm
  part_y    = 90.0mm
  part_h    = 142.0mm

  front_alw    = stock_y - part_y - back_alw
  part_left_x  = -stock_x / 2 + left_alw
  part_right_x = part_left_x + part_x
  face_a_z     = stock_h / 2 - base_alw
  face_b_y     = stock_y / 2 - back_alw
  front_y      = face_b_y - part_y
  top_z        = face_a_z - part_h
}}

stock {{
  form: block
  size: (stock_x, stock_y, stock_h)
}}

tools {{
  tool face_63  {{ pocket: 1, type: face_mill,     dia: 63mm, flutes: 5, reach: 50mm, holder_dia: 63mm, max_step_over: 60% }}
  tool rough_12 {{ pocket: 2, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 80mm, reach: 90mm, shank_dia: 12mm, holder_dia: 40mm, center_cutting: true }}
}}

safety {{
  retract_z:     50mm
  clearance_z:   2.0mm
  cut_direction: climb
}}

contour base_a_front_trim {{
  rect center: (0mm, front_y - front_alw / 2 - 4mm), size: (stock_x + 8mm, front_alw + 8mm)
}}

contour base_a_outer {{
  rect center: ((part_left_x + part_right_x) / 2, (front_y + face_b_y) / 2), size: (part_x, part_y), corner_rad: 5mm
}}

contour face_b_outer {{
  rect center: ((part_left_x + part_right_x) / 2, (-face_a_z - top_z) / 2), size: (part_x, part_h), corner_rad: 5mm
}}

// Op 3 (-X up, stock_center): Base A is at +X (X in [+45, +71]), Datum B is at +Y (Y in [+33, +55]).
// Left L-cavity clears X in [-76, +45], Y in [-62, +33] (leaving Base A flange 26mm thick & Datum B wall 22mm thick).
contour op3_left_cavity {{
  rect center: (-15.5mm, -14.5mm), size: (121.0mm, 95.0mm), corner_rad: 6mm
}}

// Op 4 (+X up, stock_center): Base A is at -X (X in [-71, -45]), Datum B is at +Y (Y in [+33, +55]).
// Right L-cavity clears X in [-45, +76], Y in [-62, +33] ABOVE jaw_top_z (clearing the upper front excess to chips cleanly).
contour op4_right_cavity {{
  rect center: (15.5mm, -14.5mm), size: (121.0mm, 95.0mm), corner_rad: 6mm
}}

// In the broken Setup 4 case, cutting through the connecting neck at Y in [-38, -22], X in [-45, +76]
// down to Z = -74mm (through the center web into Op 3's cavity) severs the leftover front scrap block
// (Y in [-57.1, -34.9]) from the L-bracket (Y in [-34.9, +55.1]) while clamped between the jaws!
contour op4_split_neck {{
  rect center: (15.5mm, -30.0mm), size: (121.0mm, 18.0mm), corner_rad: 4mm
}}

setup "Op 1 - Base Face A (+Z)" (axis: +Z) {{
  workholding {{
    type: strap_clamps
    keep_out: [
      clamp(name: "rear_l", x: (-45mm, -25mm), y: (35mm, 57mm), z_top: 16mm),
      clamp(name: "rear_r", x: (25mm, 45mm),   y: (35mm, 57mm), z_top: 16mm)
    ]
  }}
  datum {{
    work_offset: "G54"
    x_zero: stock_left
    y_zero: stock_rear
    z_zero: finished_top_face
  }}
  defaults {{ coolant: flood }}

  step "Face Base A and trim front excess" {{
    face_mill       {{ tool: rough_12, from_z: base_alw, to_z: 0.8mm, step_down: 2.3mm, step_over: 60%, speed: 3500 rpm, feed: 900 mm/min }}
    pocket          {{ tool: rough_12, boundary: base_a_front_trim, z_top: 0.8mm, z_bottom: -42.2mm, step_down: 8.0mm, step_over: 45%, entry: ramp(angle: 3deg), speed: 4500 rpm, feed: 1200 mm/min }}
    profile_outside {{ tool: rough_12, contour: base_a_outer, z_top: 0.8mm, z_bottom: -36.0mm, step_down: 6.0mm, datum_tag: "D_BASE_PERIM", speed: 4500 rpm, feed: 900 mm/min }}
    face_mill       {{ tool: face_63, from_z: 0.8mm, to_z: 0.0mm, step_down: 0.8mm, step_over: 60%, speed: 1200 rpm, feed: 450 mm/min }}
  }}
}}

setup "Op 2 - Back Face B (+Y)" (axis: +Y) {{
  workholding {{
    type:       vise
    from_setup: 1
    flip:       "stand_back_up"
    jaw_top_z:  -45.0mm
  }}
  datum {{
    work_offset:    "G55"
    xy_from_datum:  "D_BASE_PERIM"
    part_thickness: stock_y - back_alw
    x_zero:         part_left
    y_zero:         part_front
    z_zero:         finished_top_face
  }}
  defaults {{ coolant: flood }}

  step "Face Datum B" {{
    face_mill       {{ tool: face_63, from_z: back_alw, to_z: 0.0mm, step_down: 1.0mm, step_over: 60%, speed: 1200 rpm, feed: 450 mm/min }}
    profile_outside {{ tool: rough_12, contour: face_b_outer, z_top: 0.0mm, z_bottom: -15.0mm, step_down: 5.0mm, datum_tag: "D_FACE_B_PERIM", speed: 4500 rpm, feed: 900 mm/min }}
  }}
}}

setup "Op 3 - Left Side (-X)" (axis: -X) {{
  workholding {{
    type:            vise
    from_setup:      1
    flip:            "stand_left_up"
    parallels_top_z: -part_x
    jaw_top_z:       -60.0mm
  }}
  datum {{
    work_offset:    "G56"
    part_thickness: stock_x - left_alw
    x_zero:         stock_center
    y_zero:         stock_center
    z_zero:         finished_top_face
  }}
  defaults {{ coolant: flood }}

  step "Face Left and rough left L-cavity" {{
    face_mill {{ tool: rough_12, from_z: left_alw, to_z: 0.0mm, step_down: 0.5mm, step_over: 60%, speed: 4500 rpm, feed: 900 mm/min }}
    pocket    {{ tool: rough_12, boundary: op3_left_cavity, z_top: 0.0mm, z_bottom: {op3_cav_z}, step_down: 7.0mm, step_over: 45%, entry: ramp(angle: 3deg), speed: 4500 rpm, feed: 1100 mm/min }}
  }}
}}

setup "Op 4 - Right Side (+X)" (axis: +X) {{
  workholding {{
    type:            vise
    from_setup:      1
    flip:            "stand_right_up"
    parallels_top_z: -part_x
    jaw_top_z:       -60.0mm
  }}
  datum {{
    work_offset:    "G57"
    part_thickness: part_x
    x_zero:         stock_center
    y_zero:         stock_center
    z_zero:         finished_top_face
  }}
  defaults {{ coolant: flood }}

  step "Face Right and rough right L-cavity" {{
    face_mill {{ tool: rough_12, from_z: right_alw, to_z: 0.0mm, step_down: 0.5mm, step_over: 60%, speed: 4500 rpm, feed: 900 mm/min }}
    pocket    {{ tool: rough_12, boundary: op4_right_cavity, z_top: 0.0mm, z_bottom: {op4_cav_z}, step_down: 7.0mm, step_over: 45%, entry: ramp(angle: 3deg), speed: 4500 rpm, feed: 1100 mm/min }}
  }}
  {op4_web_step}
}}
"#
    )
}

#[test]
fn mocha03_setup4_split_between_jaws_fails_validation_with_cnc_sim07_and_cnc_sim09() {
    let src = mocha03_four_setup_l_bracket(false);
    let compiled = compile_program_full(
        &src,
        Some("mitsubishi_m80"),
        None,
        None,
        Some(false),
        Some("standard"),
    );

    assert!(
        !compiled.ok,
        "Setup 4 splitting workpiece between vise jaws MUST FAIL validation!"
    );

    let sim07 = compiled
        .validation
        .diagnostics
        .iter()
        .find(|d| d.code == "CNC-SIM07" && d.severity == Severity::Error);
    assert!(
        sim07.is_some(),
        "Expected blocking CNC-SIM07 Error for Setup 4 mid-cut part split, got diagnostics:\n{}",
        compiled.validation.format_human()
    );
    let sim07 = sim07.unwrap();
    assert_eq!(sim07.rule, "sim_workpiece_split_in_vise");
    assert_eq!(sim07.setup_index, Some(4));
    assert!(
        sim07.message.contains("connecting neck") || sim07.message.contains("Step 2"),
        "CNC-SIM07 message should name the offending step: {}",
        sim07.message
    );

    // Because Op 3 cleared the bottom 42mm underneath the front scrap block (Z = -114..-72mm),
    // the front parallel under Y = -57.1mm also sits in empty air -> CNC-SIM09 Error!
    let sim09 = compiled
        .validation
        .diagnostics
        .iter()
        .find(|d| d.code == "CNC-SIM09" && d.severity == Severity::Error && d.setup_index == Some(4));
    assert!(
        sim09.is_some(),
        "Expected blocking CNC-SIM09 Error for floating front parallel on Setup 4, got diagnostics:\n{}",
        compiled.validation.format_human()
    );
}

#[test]
fn valid_trimmed_l_bracket_setup4_passes_with_closed_jaws_seated_parallels_and_racking_advisory() {
    let src = mocha03_four_setup_l_bracket(true);
    let compiled = compile_program_full(
        &src,
        Some("mitsubishi_m80"),
        None,
        None,
        Some(false),
        Some("standard"),
    );

    assert!(
        compiled.ok,
        "Valid trimmed L-bracket Setup 4 should PASS validation:\n{}",
        compiled.validation.format_human()
    );
    let sim = compiled.simulation.as_ref().expect("simulation present");
    assert_eq!(
        sim.collision_count, 0,
        "Valid trimmed L-bracket must have 0 blocking collisions, got: {:?}",
        sim.collisions
    );

    let m4 = sim.setups[3].mill.as_ref().expect("Op 4 mill sim");
    // In stock_center frame: stock_min[1] = -57.1mm, trimmed Base A front = -34.9mm, faced Datum B rear = +55.1mm.
    let fy = m4.front_jaw_y_mm.expect("Op 4 front_jaw_y_mm exported");
    let ry = m4.rear_jaw_y_mm.expect("Op 4 rear_jaw_y_mm exported");
    assert_close(fy, -34.9, 1.5, "Op 4 closed front_jaw_y_mm on Base A");
    assert_close(ry, 55.1, 0.5, "Op 4 closed rear_jaw_y_mm on Datum B");

    // Parallels must seat directly under real bottom solid metal (~-34.9mm and +55.1mm), NOT floating at -57.1mm!
    let pf = m4
        .front_parallel_y_mm
        .expect("Op 4 front_parallel_y_mm exported");
    let pr = m4
        .rear_parallel_y_mm
        .expect("Op 4 rear_parallel_y_mm exported");
    assert_close(pf, -34.9, 1.8, "Op 4 seated front_parallel_y_mm");
    assert_close(pr, 55.1, 0.5, "Op 4 seated rear_parallel_y_mm");

    // Off-center single-leg Base A clamp (X in [-71, -45] out of [-71, +71]) must be recognized
    // as real solid grip (NOT zero grip!) AND emit the spacer-block jaw-racking advisory!
    let racking = m4
        .warnings
        .iter()
        .find(|w| w.code == "CNC-SIM06" && w.kind == "off_center_vise_grip");
    assert!(
        racking.is_some(),
        "Expected off-center single-leg L-bracket spacer-block advisory on Op 4, got warnings: {:?}",
        m4.warnings
    );
    assert!(
        racking.unwrap().message.contains("spacer block")
            && racking.unwrap().message.contains("racking"),
        "Unexpected off-center racking message: {}",
        racking.unwrap().message
    );
}

#[test]
fn zero_jaw_grip_air_clamping_fails_validation_with_cnc_sim06_error() {
    // 1. jaw_top_z <= parallels_top_z -> 0.0mm nominal grip height -> blocking CNC-SIM06 Error!
    let src_below = r#"clearnc v1
program "ZeroGrip_JawBelowParallels" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
}
stock { form: block, size: (100mm, 80mm, 40mm) }
tools {
  tool fm50 { pocket: 1, type: face_mill, dia: 50mm, flutes: 5, reach: 40mm }
}
safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }

setup "Op 1 - Top" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -30mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  step "Face top" {
    face_mill { tool: fm50, from_z: 0mm, to_z: -1mm, step_down: 1mm, step_over: 60%, speed: 3000 rpm, feed: 900 mm/min }
  }
}

setup "Op 2 - Bottom with zero grip" (axis: -Z) {
  workholding {
    type: vise
    from_setup: 1
    flip: "flip_front_to_back"
    parallels_top_z: -39mm
    jaw_top_z: -39.0mm
  }
  datum { work_offset: "G55", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  step "Face bottom" {
    face_mill { tool: fm50, from_z: 0mm, to_z: -1mm, step_down: 1mm, step_over: 60%, speed: 3000 rpm, feed: 900 mm/min }
  }
}
"#;
    let res_below = compile_program_full(
        src_below,
        Some("fanuc_mill"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    assert!(
        !res_below.ok,
        "0.0mm vise jaw height above parallels MUST FAIL validation!"
    );
    assert!(
        res_below
            .validation
            .diagnostics
            .iter()
            .any(|d| d.code == "CNC-SIM06"
                && d.severity == Severity::Error
                && d.rule == "sim_zero_vise_grip"),
        "Expected blocking CNC-SIM06 sim_zero_vise_grip error, got:\n{}",
        res_below.validation.format_human()
    );

    // 2. Prior setup mills entire bottom strip away inside jaw_top_z band -> 0% solid contact -> blocking CNC-SIM06 Error!
    let src_air = r#"clearnc v1
program "ZeroGrip_ClampingAir" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
}
stock { form: block, size: (100mm, 80mm, 40mm) }
tools {
  tool fm50 { pocket: 1, type: face_mill, dia: 50mm, flutes: 5, reach: 40mm }
  tool em12 { pocket: 2, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 35mm, reach: 45mm, center_cutting: true }
}
safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }

contour full_top_pocket {
  rect center: (0mm, 0mm), size: (110mm, 90mm)
}

setup "Op 1 - Mill away entire top 15mm via pocket" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -32mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  step "Mill top 15mm to air" {
    pocket { tool: em12, boundary: full_top_pocket, z_top: 0mm, z_bottom: -15mm, step_down: 5mm, step_over: 50%, entry: ramp(angle: 3deg), speed: 4500 rpm, feed: 1200 mm/min }
  }
}

setup "Op 2 - Flipped with jaws only in the 15mm air void" (axis: -Z) {
  workholding {
    type: vise
    from_setup: 1
    flip: "flip_front_to_back"
    jaw_top_z: -30.0mm
  }
  datum { work_offset: "G55", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  step "Skim back" {
    face_mill { tool: fm50, from_z: 0mm, to_z: -1mm, step_down: 1mm, step_over: 60%, speed: 3000 rpm, feed: 900 mm/min }
  }
}
"#;
    let res_air = compile_program_full(
        src_air,
        Some("fanuc_mill"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    assert!(
        !res_air.ok,
        "Vise jaws clamping into 100% open air MUST FAIL validation!"
    );
    assert!(
        res_air
            .validation
            .diagnostics
            .iter()
            .any(|d| d.code == "CNC-SIM06"
                && d.severity == Severity::Error
                && d.rule == "sim_zero_vise_grip"),
        "Expected blocking CNC-SIM06 sim_zero_vise_grip error for air clamping, got:\n{}",
        res_air.validation.format_human()
    );
}

#[test]
fn unsupported_floating_parallel_over_deep_cavity_fails_with_cnc_sim09() {
    // Op 1 mills a deep 25mm notch across the entire front (-Y) edge (Y in [-40, -15]),
    // leaving an upper lip at Z in [-40, -25] on the flipped Op 2... wait:
    // On Op 2 (flip_front_to_back, axis -Z): Op 1's top face (Z=0) rests on Op 2's parallels (Z=-40mm).
    // Op 1 cut away Y in [+15, +40] (which flips to front Y in [-40, -15] on Op 2!) down to Z=-15mm,
    // so in Op 2 the bottom 15mm above the front parallel (Z in [-40, -25], Y in [-40, -15]) is 100% OPEN AIR,
    // while the upper portion (Z in [-25, -18]) still touches the front jaw at Y = -40mm!
    let src = r#"clearnc v1
program "UnsupportedFloatingParallel" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
}
stock { form: block, size: (100mm, 80mm, 40mm) }
tools {
  tool fm50 { pocket: 1, type: face_mill, dia: 50mm, flutes: 5, reach: 45mm }
  tool em12 { pocket: 2, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 35mm, reach: 45mm, center_cutting: true }
}
safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }

contour op1_rear_step {
  rect center: (0mm, 27.5mm), size: (110mm, 29mm)
}

setup "Op 1 - Cut 15mm deep step along +Y wall" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -22mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  step "Cut rear step" {
    pocket { tool: em12, boundary: op1_rear_step, z_top: 0mm, z_bottom: -15mm, step_down: 5mm, step_over: 45%, entry: ramp(angle: 3deg), speed: 4500 rpm, feed: 1100 mm/min }
  }
}

setup "Op 2 - Flipped onto parallels with front parallel under 15mm open air" (axis: -Z) {
  workholding {
    type: vise
    from_setup: 1
    flip: "flip_front_to_back"
    parallels_top_z: -40.0mm
    jaw_top_z: -18.0mm
  }
  datum { work_offset: "G55", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  step "Face back" {
    face_mill { tool: fm50, from_z: 0mm, to_z: -1mm, step_down: 1mm, step_over: 60%, speed: 3000 rpm, feed: 900 mm/min }
  }
}
"#;
    let compiled = compile_program_full(
        src,
        Some("fanuc_mill"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    assert!(
        !compiled.ok,
        "Floating/unsupported front parallel over 15mm open-air undercut MUST FAIL validation!"
    );
    let sim09 = compiled
        .validation
        .diagnostics
        .iter()
        .find(|d| d.code == "CNC-SIM09" && d.severity == Severity::Error);
    assert!(
        sim09.is_some(),
        "Expected blocking CNC-SIM09 Error for unsupported parallel, got:\n{}",
        compiled.validation.format_human()
    );
    assert_eq!(sim09.unwrap().rule, "sim_unsupported_parallel");
    assert!(
        sim09.unwrap().message.contains("Front (-Y) parallel"),
        "Unexpected CNC-SIM09 message: {}",
        sim09.unwrap().message
    );
}

#[test]
fn chunky_parted_off_loose_scrap_slug_emits_cnc_sim08_warning() {
    // 3-setup program (volumetric block active) where Op 1 is on strap clamps and trepans
    // a 36x36mm rectangular contour ALL the way through a 20mm plate with a 6mm end mill,
    // leaving a chunky ~12 cm³ (24x24x20mm) free-floating solid slug inside the cutout!
    let src = r#"clearnc v1
program "ChunkyLooseSlug_Trepan" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
}
stock { form: block, size: (120mm, 100mm, 20mm) }
tools {
  tool em6  { pocket: 1, type: flat_end_mill, dia: 6mm, flutes: 3, flute_len: 26mm, reach: 35mm, center_cutting: true }
  tool fm50 { pocket: 2, type: face_mill, dia: 50mm, flutes: 5, reach: 40mm }
}
safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }

contour trepan_window {
  rect center: (0mm, 0mm), size: (36mm, 36mm), corner_rad: 4mm
}

setup "Op 1 - Trepan through window leaving chunky interior slug" (axis: +Z) {
  workholding {
    type: strap_clamps
    keep_out: [
      clamp(name: "left",  x: (-62mm, -42mm), y: (-15mm, 15mm), z_top: 14mm),
      clamp(name: "right", x: (42mm, 62mm),   y: (-15mm, 15mm), z_top: 14mm)
    ]
  }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  step "Trepan 36x36mm through-window without pocketing interior" {
    profile_inside {
      tool: em6,
      contour: trepan_window,
      z_top: 0mm,
      z_bottom: -20.5mm,
      step_down: 5.0mm,
      lead_in: arc(rad: 1.5mm),
      speed: 8000 rpm,
      feed: 1200 mm/min
    }
  }
}

setup "Op 2 - Side skim (-X)" (axis: -X) {
  workholding {
    type: vise
    from_setup: 1
    flip: "stand_left_up"
    jaw_top_z: -70mm
  }
  datum { work_offset: "G55", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  step "Skim side" {
    face_mill { tool: fm50, from_z: 0mm, to_z: -0.5mm, step_down: 0.5mm, step_over: 60%, speed: 3000 rpm, feed: 900 mm/min }
  }
}
"#;
    let compiled = compile_program_full(
        src,
        Some("fanuc_mill"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    assert!(
        compiled.ok,
        "Loose scrap slug should emit a Warning (not block compilation):\n{}",
        compiled.validation.format_human()
    );
    let sim08 = compiled
        .validation
        .diagnostics
        .iter()
        .find(|d| d.code == "CNC-SIM08" && d.severity == Severity::Warning);
    assert!(
        sim08.is_some(),
        "Expected CNC-SIM08 Warning for chunky parted-off loose scrap slug, got:\n{}",
        compiled.validation.format_human()
    );
    let sim08 = sim08.unwrap();
    assert_eq!(sim08.rule, "sim_loose_scrap_slug");
    assert_eq!(sim08.setup_index, Some(1));
    assert!(
        sim08.message.contains("loose solid scrap slug") && sim08.message.contains("cm³"),
        "Unexpected CNC-SIM08 message: {}",
        sim08.message
    );
}
