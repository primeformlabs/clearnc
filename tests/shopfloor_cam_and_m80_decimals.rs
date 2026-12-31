//! Regression tests for the 4 shop-floor CAM & Mitsubishi M80 safety fixes:
//! 1. Polygon / sloped stock open-air plunge margin (`>= tool_radius + clearance` outside
//!    `stock { form: polygon }` sloped edges, with zero plunges onto sloped front/corner stock
//!    and `CNC-M16` warning when an open pocket has no unobstructed air plunge position).
//! 2. Face-mill final leftover Z-sliver work-hardening guard (`CNC-M14` `face_mill_min_doc_plowing`)
//!    and `gentle_skim: true` / `worn_insert: true` overrides.
//! 3. Auto-disabling redundant `helix_ramp` on `profile_inside` / `profile_outside` walls
//!    already roughed to depth by a preceding `pocket` or roughing `profile_*` pass.
//! 4. Trailing decimal enforcement on all `X/Y/Z/A/B/C/U/V/W/I/J/K/R/F` G-code words and
//!    `ComplianceViolationKind::MissingCoordinateDecimal` (`CNC-GC12`) hardware compliance gate.

use clearnc::adaptive_mill::stock_polygon_outside_clearance;
use clearnc::diagnostics::Severity;
use clearnc::machines::ControllerDialect;
use clearnc::{
    audit_gcode_controller_compliance, compile_program_full, verify_compiled_gcode,
    validate_source, CompiledGcode, ComplianceViolationKind, SimResolution,
};

#[test]
fn sloped_polygon_stock_open_pocket_keeps_all_plunges_clear_of_sloped_edge() {
    // MOCHA-03 Op 3 sawed trapezoid (`stock { form: polygon }`):
    // Even when `left_cavity` is drawn directly along the sawed diagonal edge `(-36, -90) -> (-127, -35)`
    // (zero manual `clr_out` offset!), every vertical plunge into `z < 0` MUST stay >= `tool_radius`
    // (`6.0mm`) outside the actual polygon stock and clear 100% of the cavity cleanly!
    let src = r#"clearnc v1
program "MOCHA03_Sloped_Polygon_Open_Pocket" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}
stock {
  form:         polygon
  points:       [(-127.0mm, 0.0mm), (0.0mm, 0.0mm), (0.0mm, -90.0mm), (-36.0mm, -90.0mm), (-127.0mm, -35.0mm)]
  thickness:    114.0mm
  pre_machined: [left, right, rear, bottom]
}
tools {
  referenced: false
  tool rough_12 { pocket: 2, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 37mm, reach: 50mm, shank_dia: 12mm, holder_dia: 40mm, center_cutting: true, comp_mode: wear, material: coated_carbide }
}
safety {
  retract_z:     50mm
  clearance_z:   2.0mm
  cut_direction: climb
}
contour left_cavity {
  start (-127.0mm, -15.0mm)
  line  ( -15.0mm, -15.0mm)
  line  ( -15.0mm, -90.0mm)
  line  ( -36.0mm, -90.0mm)
  line  (-127.0mm, -35.0mm)
  line  (-127.0mm, -15.0mm)
}
setup "Op 3 (G56)" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -80.0mm }
  datum { work_offset: "G56", x_zero: stock_right, y_zero: stock_rear, z_zero: stock_top }
  defaults { coolant: flood }
  step "Rough & finish 37mm L-cavity" {
    defaults { tool: rough_12, z_top: 0mm, z_bottom: -37.0mm }
    pocket         { boundary: left_cavity, step_down: 12.4mm, leave_wall: 0.25mm }
    profile_inside { contour:  left_cavity, step_down: 12.4mm, lead_in: arc(rad: 3.0mm) }
  }
}
"#;

    let res = compile_program_full(
        src,
        Some("mitsubishi_m80"),
        None,
        Some(1001),
        Some(false),
        Some("standard"),
    );
    assert!(
        res.ok,
        "Sloped polygon open pocket must compile cleanly:\n{}",
        res.validation.format_human()
    );
    assert!(
        !res.validation
            .diagnostics
            .iter()
            .any(|d| d.code == "CNC-M16"),
        "Unobstructed sloped polygon open pocket must emit 0 CNC-M16 plunge warnings: {:?}",
        res.validation.diagnostics
    );
    let sim = res.simulation.as_ref().expect("simulation");
    assert_eq!(sim.collision_count, 0, "Expected 0 collisions: {:?}", sim.collisions);
    let gv = res.gcode_verification.as_ref().expect("gcode_verification");
    assert!(
        gv.ok && gv.sim_collisions_total == 0 && gv.part_gouges_total == 0,
        "Expected clean G-code verification: {:?}",
        gv.issues
    );

    let stock_poly = [
        (-127.0, 0.0),
        (0.0, 0.0),
        (0.0, -90.0),
        (-36.0, -90.0),
        (-127.0, -35.0),
    ];
    let plan = res.motion_plan.as_ref().expect("motion_plan");
    let mut cur_x = 0.0_f64;
    let mut cur_y = 0.0_f64;
    let mut cur_z = 50.0_f64;
    let mut pocket_plunge_count = 0usize;

    for mv in &plan.setups[0].moves {
        let nx = mv.x.unwrap_or(cur_x);
        let ny = mv.y.unwrap_or(cur_y);
        let nz = mv.z.unwrap_or(cur_z);
        // Check EVERY vertical axial plunge (rapid or linear) descending below Z=0 (`nz < -0.5`
        // and `nz < cur_z - 0.5`) during the open `pocket` operation across all 3 Z-levels!
        if mv.op_kind == "pocket"
            && matches!(mv.kind.as_str(), "linear" | "rapid")
            && (nx - cur_x).hypot(ny - cur_y) < 1e-3
            && nz < cur_z - 0.5
            && nz < -0.5
        {
            pocket_plunge_count += 1;
            let out_clr = stock_polygon_outside_clearance((nx, ny), &stock_poly);
            assert!(
                out_clr >= 6.0 - 0.15,
                "Open-pocket plunge at ({nx:.3}, {ny:.3}) to Z={nz:.2} intersected or grazed sloped polygon stock! outside_clearance={out_clr:.3}mm (< tool_radius 6.0mm)"
            );
        }
        cur_x = nx;
        cur_y = ny;
        cur_z = nz;
    }
    assert!(
        pocket_plunge_count >= 3,
        "Expected open-air entry/peel plunges on 3 Z-levels, got {pocket_plunge_count}"
    );
}

#[test]
fn face_mill_warns_on_leftover_final_z_sliver_and_honors_gentle_skim_and_worn_insert_overrides() {
    // 2.70mm total facing stock with 1.20mm step_down produces Z passes [1.50, 0.30, 0.00] —
    // primary step_down (1.20mm) >= R0.8mm, but the 0.30mm final leftover pass rubs in SUS304!
    let make_src = |extra_op_fields: &str, extra_tool_fields: &str| {
        format!(
            r#"clearnc v1
program "FaceMill_Leftover_Sliver_Guard" {{
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}}
stock {{ form: block, size: (140mm, 100mm, 25mm) }}
tools {{
  tool face_63 {{ pocket: 1, type: face_mill, dia: 63mm, flutes: 5, reach: 45mm, corner_rad: 0.8mm, lead_angle: 90deg, material: indexable_carbide{extra_tool_fields} }}
}}
setup "Op 1" (axis: +Z) {{
  workholding {{ type: vise, grip_z: 8mm, jaw_top_z: -14mm }}
  datum {{ work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }}
  safety {{ retract_z: 35mm, clearance_z: 2mm, cut_direction: climb }}
  step "Face 2.70mm" {{
    face_mill {{ tool: face_63, from_z: 2.70mm, to_z: 0mm, step_down: 1.20mm, speed: 430 rpm{extra_op_fields}, coolant: flood }}
  }}
}}
"#
        )
    };

    // 1. Default: must catch the 0.30mm leftover final Z-sliver pass with CNC-M14!
    let (rep_sliver, _) = validate_source(&make_src(", feed: 220 mm/min", ""));
    assert!(rep_sliver.ok(), "Unexpected errors:\n{}", rep_sliver.format_human());
    let diag = rep_sliver
        .diagnostics
        .iter()
        .find(|d| d.severity == Severity::Warning && d.code == "CNC-M14" && d.rule == "face_mill_min_doc_plowing")
        .unwrap_or_else(|| {
            panic!(
                "Expected CNC-M14 face_mill_min_doc_plowing on 0.30mm final leftover Z-pass, got:\n{}",
                rep_sliver.format_human()
            )
        });
    assert!(
        diag.message.contains("0.30") && diag.message.contains("final leftover"),
        "Expected warning message to highlight 0.30mm final leftover Z-pass, got: {}",
        diag.message
    );

    // 2. Adding `equal_z_steps: true` balances 2.70mm into 3 × 0.90mm (>= 0.80mm) -> 0 warnings!
    let (rep_eq, _) = validate_source(&make_src(", feed: 220 mm/min, equal_z_steps: true", ""));
    assert!(rep_eq.ok());
    assert!(
        !rep_eq.diagnostics.iter().any(|d| d.rule == "face_mill_min_doc_plowing"),
        "equal_z_steps: true (3 x 0.90mm) must eliminate CNC-M14 plowing warning, got: {:?}",
        rep_eq.diagnostics
    );

    // 3. Explicit `gentle_skim: true` on `face_mill` suppresses CNC-M14 cleanly
    let (rep_gentle, _) = validate_source(&make_src(", gentle_skim: true", ""));
    assert!(rep_gentle.ok(), "gentle_skim must validate cleanly:\n{}", rep_gentle.format_human());
    assert!(
        !rep_gentle.diagnostics.iter().any(|d| d.rule == "face_mill_min_doc_plowing"),
        "gentle_skim: true must suppress CNC-M14 plowing warning, got: {:?}",
        rep_gentle.diagnostics
    );

    // 4. `worn_insert: true` on `tool` also suppresses CNC-M14 and gently derates auto feed
    let res_normal = compile_program_full(&make_src("", ""), Some("mitsubishi_m80"), None, None, Some(false), None);
    let res_worn = compile_program_full(&make_src("", ", worn_insert: true"), Some("mitsubishi_m80"), None, None, Some(false), None);
    assert!(res_worn.ok, "worn_insert on tool must compile cleanly:\n{}", res_worn.validation.format_human());
    assert!(
        !res_worn.validation.diagnostics.iter().any(|d| d.rule == "face_mill_min_doc_plowing"),
        "worn_insert: true on tool must suppress CNC-M14 plowing warning"
    );
    let max_cut_feed = |r: &clearnc::CompileResult| -> f64 {
        r.motion_plan
            .as_ref()
            .unwrap()
            .setups[0]
            .moves
            .iter()
            .filter(|m| m.op_kind == "face_mill" && m.kind == "linear" && (m.x.is_some() || m.y.is_some()))
            .filter_map(|m| m.feed)
            .fold(0.0_f64, f64::max)
    };
    assert!(
        max_cut_feed(&res_worn) < max_cut_feed(&res_normal) - 1.0,
        "worn_insert: true should gently derate auto face_mill feed (worn={} vs normal={})",
        max_cut_feed(&res_worn),
        max_cut_feed(&res_normal)
    );
}

#[test]
fn profile_inside_and_outside_skip_redundant_helix_after_roughing_unless_explicit() {
    let src = r#"clearnc v1
program "Skip_Redundant_Helix_On_Roughed_Walls" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (110mm, 80mm, 24mm) }
tools {
  tool em_10 { pocket: 2, type: flat_end_mill, dia: 10mm, flutes: 4, flute_len: 26mm, reach: 38mm, center_cutting: true, material: coated_carbide }
  tool em_6  { pocket: 5, type: flat_end_mill, dia: 6mm,  flutes: 4, flute_len: 20mm, reach: 30mm, center_cutting: true, material: coated_carbide }
}
contour outer_wall { rect center: (0mm, 0mm), size: (96mm, 66mm), corner_rad: 6mm }
contour inner_slot { rect center: (0mm, 0mm), size: (44mm, 20mm), corner_rad: 4mm }

setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 6mm, jaw_top_z: -18mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }

  step "Rough pocket & outer profile" {
    pocket          { tool: em_10, boundary: inner_slot, z_top: 0mm, z_bottom: -12mm, step_down: 4mm, leave_wall: 0.25mm }
    profile_outside { tool: em_10, contour:  outer_wall, z_top: 0mm, z_bottom: -12mm, step_down: 6mm, leave_wall: 0.25mm }
  }

  step "Finish inner_slot (should auto-skip helix)" {
    profile_inside  { tool: em_6, contour: inner_slot, z_top: 0mm, z_bottom: -12mm, step_down: 4mm, lead_in: arc(rad: 2mm) }
  }

  step "Finish outer_wall (should auto-skip helix)" {
    profile_outside { tool: em_10, contour: outer_wall, z_top: 0mm, z_bottom: -12mm, step_down: 6mm, lead_in: arc(rad: 3mm) }
  }

  step "Explicit helix_ramp: true still honors helical finish" {
    profile_inside  { tool: em_6, contour: inner_slot, z_top: 0mm, z_bottom: -12mm, step_down: 4mm, helix_ramp: true, lead_in: arc(rad: 2mm) }
  }
}
"#;

    let res = compile_program_full(
        src,
        Some("mitsubishi_m80"),
        None,
        Some(1002),
        Some(false),
        Some("standard"),
    );
    assert!(res.ok, "Compile failed:\n{}", res.validation.format_human());
    let moves = &res.motion_plan.as_ref().unwrap().setups[0].moves;

    let count_helical_moves_in_step = |target_step: usize| -> usize {
        let mut cx = 0.0_f64;
        let mut cy = 0.0_f64;
        let mut cz = 30.0_f64;
        let mut count = 0usize;
        for mv in &res.motion_plan.as_ref().unwrap().setups[0].moves {
            let nx = mv.x.unwrap_or(cx);
            let ny = mv.y.unwrap_or(cy);
            let nz = mv.z.unwrap_or(cz);
            if mv.step_index == target_step
                && matches!(mv.kind.as_str(), "linear" | "arc_cw" | "arc_ccw")
                && (cz - nz).abs() > 1e-4
                && (nx - cx).hypot(ny - cy) > 1e-4
            {
                count += 1;
            }
            cx = nx;
            cy = ny;
            cz = nz;
        }
        count
    };

    assert_eq!(
        count_helical_moves_in_step(2),
        0,
        "Finish profile_inside after pocket must auto-skip redundant helical ramps (step 2 moves: {:?})",
        moves.iter().filter(|m| m.step_index == 2).collect::<Vec<_>>()
    );
    assert_eq!(
        count_helical_moves_in_step(3),
        0,
        "Finish profile_outside after rough profile_outside must auto-skip redundant helical ramps"
    );
    assert!(
        count_helical_moves_in_step(4) >= 4,
        "Explicit `helix_ramp: true` must still emit helical ramping moves"
    );
}

#[test]
fn mitsubishi_m80_enforces_trailing_decimals_and_rejects_dotless_micron_coords() {
    // 1. Direct compliance audit catches dotless X/Y/Z/I/J/K/R/F words while allowing
    //    M80 `,R1` rigid tap option, `G05.1 Q1` AICC, `P1000` ms dwell, `S1840`, `T02`, `H02`, `D02`, and `#101` macros!
    let valid_m80 = [
        "O1001 (M80 DECIMAL CHECK)",
        "G21 G17 G40 G49 G80 G90 G94",
        "G52 X0. Y0. Z0.",
        "G05.1 Q1",
        "T02 M06",
        "S1840 M03",
        "G00 G43 H02 Z50.",
        "G00 X-106. Y0.",
        "G01 Z-12.4 F430.",
        "G02 X-100. Y-6. I6. J0. F400.",
        "G04 P500",
        "G99 G84 Z-15. R2. F1.25 ,R1 S600 ,S600",
        "G68 X0. Y0. R#189",
        "G10 L2 P1 X#101 Y#102",
        "G05.1 Q0",
        "M30",
    ]
    .join("\n");
    let clean_issues = audit_gcode_controller_compliance(&valid_m80, ControllerDialect::MitsubishiM80);
    assert!(
        clean_issues.is_empty(),
        "Valid M80 G-code with trailing decimals must have 0 issues, got: {clean_issues:?}"
    );

    let bad_m80 = [
        "O1001",
        "G00 X0 Y-106",
        "G01 Z-12 F400",
        "G02 X10. Y20. I5 J0.",
        "G98 G81 X10. Y20. Z-15. R2 F250.",
    ]
    .join("\n");
    let issues = audit_gcode_controller_compliance(&bad_m80, ControllerDialect::MitsubishiM80);
    let missing: Vec<_> = issues
        .iter()
        .filter(|i| i.kind == ComplianceViolationKind::MissingCoordinateDecimal)
        .collect();
    assert_eq!(
        missing.len(),
        6,
        "Expected 6 dotless words (X0, Y-106, Z-12, F400, I5, R2) flagged, got: {missing:?}"
    );

    // 2. End-to-end `verify_compiled_gcode` rejects tampered M80 output missing a trailing `.` (`CNC-GC12`)
    let src = r#"clearnc v1
program "M80_Verify_Decimal" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (240mm, 120mm, 20mm) }
tools {
  tool dr8 { pocket: 1, type: twist_drill, dia: 8mm, max_depth: 30mm }
}
points h { (-106mm, 0mm) }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 6mm, jaw_top_z: -14mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "Drill" {
    drill { tool: dr8, at: h, z_top: 0mm, depth: 5mm, speed: 4000 rpm, feed: 300 mm/min }
  }
}
"#;
    let res = compile_program_full(src, Some("mitsubishi_m80"), None, Some(1001), Some(false), None);
    assert!(res.ok, "Compile failed:\n{}", res.validation.format_human());
    let CompiledGcode::Setups(mut map) = res.gcode.clone().unwrap() else {
        panic!("expected setup map");
    };
    assert!(
        map["setup_1"].contains("X-106."),
        "Post-processor must emit trailing decimal 'X-106.', got:\n{}",
        map["setup_1"]
    );
    map.insert(
        "setup_1".into(),
        map["setup_1"].replace("X-106.", "X-106"),
    );
    let (_, exp_opt) = validate_source(src);
    let exp = exp_opt.unwrap();
    let gv = verify_compiled_gcode(
        &exp,
        res.motion_plan.as_ref().unwrap(),
        &CompiledGcode::Setups(map),
        "mitsubishi_m80",
        None,
        SimResolution::Standard,
    );
    assert!(
        !gv.ok && gv.issues.iter().any(|i| i.code == "CNC-GC12" && i.message.contains("X-106")),
        "verify_compiled_gcode MUST reject dotless 'X-106' on Mitsubishi M80 with CNC-GC12, got: {:?}",
        gv.issues
    );
}
