use std::collections::HashMap;

use clearnc::diagnostics::Severity;
use clearnc::motion::{CompileOptions, ToolSlot};
use clearnc::{
    compile_program_full, compile_program_with_config, compile_program_with_pickup_mode,
    validate_source, CompiledGcode,
};

fn gcode_text(gc: &CompiledGcode) -> String {
    match gc {
        CompiledGcode::Single(s) => s.clone(),
        CompiledGcode::Setups(m) => m.values().cloned().collect::<Vec<_>>().join("\n"),
    }
}

#[test]
fn mill3_comp_mode_wear_and_controller_across_controllers_with_zero_gouges() {
    let make_src = |comp_mode: &str, cut_dir: &str| {
        format!(
            r#"clearnc v1
program "Mill3_CRC_Test" {{
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}}
stock {{ form: block, size: (100mm, 80mm, 25mm) }}
tools {{
  tool end10 {{ type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 22mm, reach: 35mm, gauge_len: 95mm }}
}}
contour outer_box {{ rect center: (0mm, 0mm), size: (80mm, 60mm), corner_rad: 5mm }}
contour inner_pkt {{ rect center: (0mm, 0mm), size: (50mm, 36mm), corner_rad: 6mm }}

setup "Op 1 - Top" (axis: +Z) {{
  workholding {{ type: vise, jaw_top_z: -18mm }}
  datum {{ work_offset: "G54", x_zero: center, y_zero: center, z_zero: top_of_part }}
  safety {{ retract_z: 25mm, clearance_z: 2mm, cut_direction: {cut_dir} }}

  step "Finish Outside Contour" {{
    profile_outside {{
      tool: end10, contour: outer_box,
      z_top: 0mm, z_bottom: -8mm, step_down: 4mm, leave_wall: 0mm,
      comp_mode: {comp_mode},
      speed: 8000 rpm, feed: 1200 mm/min, coolant: flood
    }}
  }}
  step "Pocket with CRC Finish Wall" {{
    pocket {{
      tool: end10, boundary: inner_pkt,
      z_top: 0mm, z_bottom: -6mm, step_down: 3mm, step_over: 50%,
      entry: plunge, leave_wall: 0mm, leave_floor: 0mm,
      comp_mode: {comp_mode},
      speed: 8000 rpm, feed: 1200 mm/min, coolant: flood
    }}
  }}
  step "Finish Inside Wall" {{
    profile_inside {{
      tool: end10, contour: inner_pkt,
      z_top: 0mm, z_bottom: -6mm, step_down: 6mm, leave_wall: 0mm,
      comp_mode: {comp_mode},
      speed: 8000 rpm, feed: 1000 mm/min, coolant: flood
    }}
  }}
}}
"#
        )
    };

    // Test wear + controller across Fanuc, Mitsubishi, Siemens, Okuma, Haas (plus decoupled D offset!)
    let mut tmap = HashMap::new();
    tmap.insert("end10".to_string(), ToolSlot::new(1, Some(1), Some(21)));

    for (mode, cut_dir, expected_crc) in [
        ("wear", "climb", "G41"),
        ("wear", "conventional", "G42"),
        ("controller", "climb", "G41"),
        ("controller", "conventional", "G42"),
    ] {
        let src = make_src(mode, cut_dir);
        for ctrl in [
            "fanuc_mill",
            "mitsubishi_m80",
            "siemens_828d_mill",
            "okuma_genos_m560v",
            "haas_vf2ss",
        ] {
            let opts = CompileOptions {
                controller: Some(ctrl.into()),
                tooling_map: Some(tmap.clone()),
                program_number: Some(3101),
                optimize_tool_changes: Some(false),
                resolution: Some("standard".into()),
                ..Default::default()
            };
            let res = compile_program_with_config(&src, &opts);
            assert!(
                res.ok,
                "mode={mode} dir={cut_dir} ctrl={ctrl} failed:\n{}\ngcode_verify={:?}",
                res.validation.format_human(),
                res.gcode_verification.as_ref().map(|g| &g.issues)
            );
            let nc = gcode_text(res.gcode.as_ref().unwrap());
            let gv = res.gcode_verification.as_ref().unwrap();
            assert!(gv.ok, "gcode_verify failed for {mode}/{cut_dir}/{ctrl}: {:?}", gv.issues);
            assert!(
                gv.gouges.is_empty(),
                "Unexpected part gouges for {mode}/{cut_dir}/{ctrl}: {:?}",
                gv.gouges
            );
            let sim = res.simulation.as_ref().unwrap();
            assert_eq!(
                sim.collision_count, 0,
                "Unexpected sim collisions for {mode}/{cut_dir}/{ctrl}: {:?}",
                sim.collisions
            );

            if ctrl == "siemens_828d_mill" {
                assert!(
                    nc.contains(&format!("G01 {expected_crc} X")),
                    "Siemens must emit G01 {expected_crc} without D word:\n{nc}"
                );
            } else {
                assert!(
                    nc.contains(&format!("G01 {expected_crc} D21 ")),
                    "{ctrl} must emit G01 {expected_crc} D21 (decoupled D offset):\n{nc}"
                );
            }
            assert!(
                nc.contains("G01 G40 "),
                "{ctrl} must emit G01 G40 lead-out:\n{nc}"
            );

            // Verify Referencing Summary Header
            assert!(nc.contains("REF: DATUM G54"), "{ctrl} missing datum referencing header:\n{nc}");
            assert!(nc.contains("GAUGE LEN: 95.0MM"), "{ctrl} missing gauge_len in header:\n{nc}");
            if mode == "wear" {
                assert!(nc.contains("WEAR "), "{ctrl} missing WEAR header:\n{nc}");
                // Outer 80x60 rect in wear mode is pre-compensated by R=5 -> X45. / X-45., Y35. / Y-35.
                assert!(nc.contains("X45.") || nc.contains("Y35."), "wear mode must keep pre-compensated coords:\n{nc}");
            } else {
                assert!(nc.contains("CTRL "), "{ctrl} missing CTRL header:\n{nc}");
                assert!(nc.contains("SET R=5.00"), "{ctrl} missing SET R=5.00 in header:\n{nc}");
                // Outer 80x60 rect in controller mode is nominal -> X40. / X-40., Y30. / Y-30.
                assert!(nc.contains("X40.") && nc.contains("Y30."), "controller mode must emit nominal outer contour coords:\n{nc}");
            }
        }
    }
}

#[test]
fn mill3_and_mill5_drill_depth_ref_full_dia_vs_tip() {
    let make_mill3 = |dref_clause: &str| {
        format!(
            r#"clearnc v1
program "Drill_Depth_Ref_Mill3" {{
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}}
stock {{ form: block, size: (60mm, 60mm, 30mm) }}
tools {{
  tool spot8  {{ type: spot_drill, dia: 8mm, angle: 90deg }}
  tool drill10 {{ type: twist_drill, dia: 10mm, angle: 118deg, max_depth: 25mm, reach: 35mm }}
}}
setup "Op 1" (axis: +Z) {{
  workholding {{ type: vise, jaw_top_z: -24mm }}
  datum {{ work_offset: "G54", x_zero: center, y_zero: center, z_zero: top_of_part }}
  safety {{ retract_z: 20mm, clearance_z: 2mm }}
  step "Spot & Drill" {{
    spot_drill {{ tool: spot8, at: [(0mm, 0mm)], z_top: 0mm, depth: 2mm, speed: 3000 rpm, feed: 250 mm/min, coolant: flood }}
    drill {{ tool: drill10, at: [(0mm, 0mm)], z_top: 0mm, depth: 12mm, {dref_clause} peck: 4mm, speed: 2400 rpm, feed: 260 mm/min, coolant: flood }}
  }}
}}
"#
        )
    };

    // Tip mode: exact Z-12.
    let res_tip = compile_program_full(&make_mill3("depth_ref: tip,"), Some("fanuc_mill"), None, Some(3201), Some(false), Some("standard"));
    assert!(res_tip.ok, "tip drill failed:\n{}", res_tip.validation.format_human());
    let nc_tip = gcode_text(res_tip.gcode.as_ref().unwrap());
    assert!(nc_tip.contains("Z-12."), "depth_ref: tip must drill to Z-12.:\n{nc_tip}");
    assert!(nc_tip.contains("DEPTH REF: TIP DEPTH"), "header must mention TIP DEPTH:\n{nc_tip}");

    // Full-dia mode: adds 118° cone = 5 / tan(59°) = 3.0043mm -> Z-15.004
    let res_full = compile_program_full(&make_mill3("depth_ref: full_dia,"), Some("fanuc_mill"), None, Some(3202), Some(false), Some("standard"));
    assert!(res_full.ok, "full_dia drill failed:\n{}", res_full.validation.format_human());
    let nc_full = gcode_text(res_full.gcode.as_ref().unwrap());
    assert!(nc_full.contains("Z-15.004"), "depth_ref: full_dia must add cone height (~3.004mm -> Z-15.004):\n{nc_full}");
    assert!(nc_full.contains("DEPTH REF: FULL DIA DEPTH"), "header must mention FULL DIA DEPTH:\n{nc_full}");

    // 5-axis tool-level depth_ref: full_dia on a tilted work plane
    let mill5_src = r#"clearnc v1
program "Drill_Depth_Ref_Mill5" {
  flavor: mill_5axis
  units: metric
  material: "6061-T6"
}
machine { kinematics: trunnion_ac, a_limits: -110deg..110deg, c_limits: -360deg..360deg, clearance_sphere_rad: 110mm }
stock { form: block, size: (60mm, 60mm, 40mm) }
tools {
  tool drill10 { type: twist_drill, dia: 10mm, angle: 118deg, max_depth: 25mm, reach: 45mm, depth_ref: full_dia }
}
setup "Op 1" {
  workholding { type: five_axis_vise, riser_height: 60mm }
  datum { work_offset: "G54", anchor: work_offset, x_zero: center, y_zero: center, z_zero: top_of_part }
  safety { retract_z: 30mm, clearance_z: 2mm, clearance_sphere_rad: 110mm }
  step "Angled Drill" {
    work_plane "Side_Face" (origin: (0mm, 30mm, -20mm), tilt_a: -90deg, rotate_c: 0deg) {
      drill { tool: drill10, at: [(0mm, 0mm)], z_top: 0mm, depth: 10mm, peck: 4mm, speed: 2400 rpm, feed: 240 mm/min, coolant: flood }
    }
  }
}
"#;
    let res5 = compile_program_full(mill5_src, Some("fanuc_5axis"), None, Some(5201), Some(false), Some("standard"));
    assert!(res5.ok, "5-axis full_dia drill failed:\n{}", res5.validation.format_human());
    let nc5 = gcode_text(res5.gcode.as_ref().unwrap());
    assert!(nc5.contains("Z-13.004"), "5-axis full_dia drill should reach Z-13.004:\n{nc5}");
    assert!(nc5.contains("DEPTH REF: FULL DIA DEPTH"), "5-axis header must show FULL DIA DEPTH:\n{nc5}");
}

#[test]
fn ball_end_length_ref_ball_center_shifts_z_and_simulates_cleanly() {
    let src_mill3 = r#"clearnc v1
program "Ball_Center_Mill3" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (80mm, 60mm, 25mm) }
tools {
  tool ball10 { type: ball_end_mill, dia: 10mm, flutes: 2, flute_len: 18mm, reach: 35mm, length_ref: ball_center }
}
contour pocket_c { rect center: (0mm, 0mm), size: (40mm, 30mm), corner_rad: 6mm }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -18mm }
  datum { work_offset: "G54", x_zero: center, y_zero: center, z_zero: top_of_part }
  safety { retract_z: 25mm, clearance_z: 2mm }
  step "Ball Finish Pass" {
    profile_inside {
      tool: ball10, contour: pocket_c,
      z_top: 0mm, z_bottom: -6mm, step_down: 3mm,
      speed: 10000 rpm, feed: 1200 mm/min, coolant: flood
    }
  }
}
"#;
    let res = compile_program_full(src_mill3, Some("fanuc_mill"), None, Some(3301), Some(false), Some("standard"));
    assert!(
        res.ok,
        "ball_center mill3 failed:\n{}\ngv={:?}",
        res.validation.format_human(),
        res.gcode_verification.as_ref().map(|g| &g.issues)
    );
    let nc = gcode_text(res.gcode.as_ref().unwrap());
    // Physical z_bottom = -6mm, ball radius = +5mm -> programmed Z = -1mm, retract_z 25mm -> Z30.
    assert!(nc.contains("Z-1."), "ball_center must shift z_bottom -6mm by +5mm to Z-1.:\n{nc}");
    assert!(nc.contains("Z30."), "ball_center must shift retract_z 25mm by +5mm to Z30.:\n{nc}");
    assert!(nc.contains("TOUCH OFF AT BALL CENTER"), "header must warn TOUCH OFF AT BALL CENTER:\n{nc}");
    assert_eq!(res.simulation.as_ref().unwrap().collision_count, 0);
    assert!(res.gcode_verification.as_ref().unwrap().gouges.is_empty());

    // 5-axis simultaneous sampled_5axis with length_ref: ball_center
    let src_mill5 = r#"clearnc v1
program "Ball_Center_Mill5_RTCP" {
  flavor: mill_5axis
  units: metric
  material: "6061-T6"
}
machine { kinematics: trunnion_ac, a_limits: -110deg..110deg, c_limits: -360deg..360deg, clearance_sphere_rad: 110mm }
stock { form: block, size: (70mm, 70mm, 30mm) }
tools {
  tool ball8 { type: ball_end_mill, dia: 8mm, flutes: 2, flute_len: 16mm, reach: 40mm, length_ref: ball_center }
}
setup "Op 1" {
  workholding { type: five_axis_vise, riser_height: 50mm }
  datum { work_offset: "G54", anchor: trunnion_center, x_zero: center, y_zero: center, z_zero: top_of_part }
  safety { retract_z: 25mm, clearance_z: 2mm, clearance_sphere_rad: 110mm }
  step "5-Axis Ball Swarf" {
    sampled_5axis {
      tool: ball8, rtcp: true, feed_mode: mm_min, speed: 10000 rpm, feed: 800 mm/min, coolant: flood,
      moves: [
        rapid(x: -15mm, y: 0mm, z: 10mm, a: 0deg, c: 0deg),
        line(x: -15mm, y: 0mm, z: -2mm, a: 0deg, c: 0deg),
        line(x: 15mm, y: 0mm, z: -2mm, a: 0deg, c: 0deg)
      ]
    }
  }
}
"#;
    let res5 = compile_program_full(src_mill5, Some("fanuc_5axis"), None, Some(5301), Some(false), Some("standard"));
    assert!(res5.ok, "ball_center mill5 RTCP failed:\n{}", res5.validation.format_human());
    let nc5 = gcode_text(res5.gcode.as_ref().unwrap());
    // Ball R=4mm along (0,0,1): physical Z=-2mm -> programmed Z2., Z=10mm -> Z14.
    assert!(nc5.contains("Z2."), "5-axis ball_center RTCP should shift Z=-2 by +4 to Z2.:\n{nc5}");
    assert!(nc5.contains("TOUCH OFF AT BALL CENTER"), "5-axis RTCP header must warn ball center:\n{nc5}");
    assert_eq!(res5.simulation.as_ref().unwrap().collision_count, 0);
}

#[test]
fn check_tool_probe_and_manual_modes_on_mill3_and_mill5_across_controllers() {
    let mill3_src = r#"clearnc v1
program "Check_Tool_Mill3" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (80mm, 60mm, 20mm) }
tools {
  tool spot8  { type: spot_drill, dia: 8mm, angle: 90deg }
  tool drill5 { type: twist_drill, dia: 5mm, angle: 118deg, max_depth: 20mm, reach: 30mm }
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -16mm }
  datum { work_offset: "G54", x_zero: center, y_zero: center, z_zero: top_of_part }
  safety { retract_z: 20mm, clearance_z: 2mm }
  step "Drill Holes" {
    spot_drill { tool: spot8, at: [(-15mm, 0mm), (15mm, 0mm)], z_top: 0mm, depth: 2mm, speed: 3500 rpm, feed: 300 mm/min, coolant: flood }
    drill { tool: drill5, at: [(-15mm, 0mm), (15mm, 0mm)], z_top: 0mm, depth: 12mm, peck: 4mm, speed: 3000 rpm, feed: 280 mm/min, coolant: flood }
    check_tool { tool: drill5, mode: breakage, tol: 0.15mm }
  }
}
"#;
    for (ctrl, probe_expected) in [
        ("fanuc_mill", "G65 P9858 T2 H2"),
        ("mitsubishi_m80", "G65 P9858 T2 H2"),
        ("haas_vf2ss", "G65 P9858 T2 H2"),
        ("siemens_828d_mill", "CYCLE982"),
        ("okuma_genos_m560v", "CALL OO30 PT=2 PH=2"),
    ] {
        let res_p = compile_program_with_pickup_mode(
            mill3_src,
            Some(ctrl),
            None,
            Some(3401),
            Some(true),
            Some("standard"),
            Some(true),
            Some("probe"),
        );
        assert!(
            res_p.ok,
            "mill3 check_tool probe failed on {ctrl}:\n{}\ngv={:?}",
            res_p.validation.format_human(),
            res_p.gcode_verification.as_ref().map(|g| &g.issues)
        );
        let nc_p = gcode_text(res_p.gcode.as_ref().unwrap());
        assert!(nc_p.contains(probe_expected), "{ctrl} probe mode must emit '{probe_expected}':\n{nc_p}");
        assert_eq!(res_p.simulation.as_ref().unwrap().collision_count, 0);

        let res_m = compile_program_with_pickup_mode(
            mill3_src,
            Some(ctrl),
            None,
            Some(3402),
            Some(true),
            Some("standard"),
            Some(false),
            Some("manual"),
        );
        assert!(
            res_m.ok,
            "mill3 check_tool manual failed on {ctrl}:\n{}\ngv={:?}",
            res_m.validation.format_human(),
            res_m.gcode_verification.as_ref().map(|g| &g.issues)
        );
        let nc_m = gcode_text(res_m.gcode.as_ref().unwrap());
        assert!(nc_m.contains("M01"), "{ctrl} manual check_tool must emit M01:\n{nc_m}");
        assert!(nc_m.contains("OPERATOR CHECK: INSPECT TOOL"), "{ctrl} missing M01 comment:\n{nc_m}");
        assert_eq!(res_m.simulation.as_ref().unwrap().collision_count, 0);
    }

    // 5-axis check_tool across Fanuc, Siemens, Okuma, Haas
    let mill5_src = r#"clearnc v1
program "Check_Tool_Mill5" {
  flavor: mill_5axis
  units: metric
  material: "6061-T6"
}
machine { kinematics: trunnion_ac, a_limits: -110deg..110deg, c_limits: -360deg..360deg, clearance_sphere_rad: 110mm }
stock { form: block, size: (60mm, 60mm, 35mm) }
tools {
  tool drill6 { type: twist_drill, dia: 6mm, angle: 118deg, max_depth: 22mm, reach: 40mm }
}
setup "Op 1" {
  workholding { type: five_axis_vise, riser_height: 75mm }
  datum { work_offset: "G54", anchor: trunnion_center, x_zero: center, y_zero: center, z_zero: top_of_part }
  safety { retract_z: 25mm, clearance_z: 2mm, clearance_sphere_rad: 110mm }
  step "Drill & Check" {
    work_plane "Side_Face" (origin: (0mm, 30mm, -15mm), tilt_a: -90deg, rotate_c: 0deg) {
      drill { tool: drill6, at: [(0mm, 0mm)], z_top: 0mm, depth: 10mm, peck: 4mm, speed: 3000 rpm, feed: 240 mm/min, coolant: flood }
    }
    check_tool { tool: drill6, mode: length, tol: 0.05mm }
  }
}
"#;
    for (ctrl, probe_expected) in [
        ("fanuc_5axis", "G65 P9858 T1 H1"),
        ("siemens_840d", "CYCLE982"),
        ("okuma_mu5000v", "CALL OO30 PT=1 PH=1"),
        ("haas_umc750", "G65 P9858 T1 H1"),
    ] {
        let res_p = compile_program_with_pickup_mode(
            mill5_src,
            Some(ctrl),
            None,
            Some(5401),
            Some(false),
            Some("standard"),
            Some(true),
            Some("probe"),
        );
        assert!(
            res_p.ok,
            "mill5 check_tool probe failed on {ctrl}:\n{}\ngv={:?}",
            res_p.validation.format_human(),
            res_p.gcode_verification.as_ref().map(|g| &g.issues)
        );
        let nc_p = gcode_text(res_p.gcode.as_ref().unwrap());
        assert!(nc_p.contains(probe_expected), "{ctrl} 5-axis check_tool must emit '{probe_expected}':\n{nc_p}");
        assert!(nc_p.contains("ANCHOR: TRUNNION CENTER"), "{ctrl} missing trunnion_center header:\n{nc_p}");
        assert!(nc_p.contains("RISER HEIGHT: 75.0MM"), "{ctrl} missing riser height in header:\n{nc_p}");

        let res_m = compile_program_with_pickup_mode(
            mill5_src,
            Some(ctrl),
            None,
            Some(5402),
            Some(false),
            Some("standard"),
            Some(false),
            Some("manual"),
        );
        assert!(res_m.ok, "mill5 check_tool manual failed on {ctrl}:\n{}", res_m.validation.format_human());
        let nc_m = gcode_text(res_m.gcode.as_ref().unwrap());
        assert!(nc_m.contains("M01"), "{ctrl} 5-axis manual check_tool must emit M01:\n{nc_m}");
    }
}

#[test]
fn mill5_tilted_plane_locate_datum_preserves_work_plane_and_simulates_cleanly() {
    let src = r#"clearnc v1
program "Mill5_Tilted_Locate_Datum" {
  flavor: mill_5axis
  units: metric
  material: "6061-T6"
}
machine { kinematics: trunnion_ac, a_limits: -110deg..110deg, c_limits: -360deg..360deg, clearance_sphere_rad: 110mm }
stock { form: block, size: (70mm, 70mm, 40mm) }
tools {
  tool probe3d { type: touch_probe, tip_dia: 6mm, reach: 50mm }
  tool end10   { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 20mm, reach: 40mm }
}
contour side_pkt { rect center: (0mm, 0mm), size: (30mm, 24mm), corner_rad: 5mm }
setup "Op 1 - 5-Axis Trunnion" {
  workholding { type: five_axis_vise, riser_height: 85mm }
  datum { work_offset: "G54", anchor: trunnion_center, x_zero: center, y_zero: center, z_zero: top_of_part }
  safety { retract_z: 25mm, clearance_z: 2mm, clearance_sphere_rad: 110mm }
  step "Tilted Face Verify & Cut" {
    work_plane "Side_Face_90" (origin: (0mm, 35mm, -20mm), tilt_a: -90deg, rotate_c: 0deg) {
      locate_datum {
        work_offset: "G54"
        probe_tool: probe3d
        xy: bore(dia: 20mm)
        z: surface(z: 0mm)
        tol: 0.1mm
        manual_method: "coaxial_indicator"
      }
      pocket {
        tool: end10, boundary: side_pkt,
        z_top: 0mm, z_bottom: -5mm, step_down: 2.5mm, step_over: 50%,
        entry: plunge, comp_mode: wear,
        speed: 8000 rpm, feed: 1000 mm/min, coolant: flood
      }
    }
  }
}
"#;

    // Probe mode on Fanuc, Siemens, Okuma
    for (ctrl, expected_probe) in [
        ("fanuc_5axis", "G65 P9814"),
        ("siemens_840d", "CYCLE977"),
        ("okuma_mu5000v", "CALL OO10"),
    ] {
        let res = compile_program_with_pickup_mode(
            src,
            Some(ctrl),
            None,
            Some(5501),
            Some(false),
            Some("standard"),
            Some(true),
            Some("probe"),
        );
        assert!(
            res.ok,
            "tilted locate_datum probe failed on {ctrl}:\n{}\ngv={:?}",
            res.validation.format_human(),
            res.gcode_verification.as_ref().map(|g| &g.issues)
        );
        let nc = gcode_text(res.gcode.as_ref().unwrap());
        assert!(nc.contains(expected_probe), "{ctrl} missing tilted probe '{expected_probe}':\n{nc}");
        assert!(nc.contains("ANCHOR: TRUNNION CENTER"), "{ctrl} missing datum anchor header:\n{nc}");
        assert!(nc.contains("RISER HEIGHT: 85.0MM"), "{ctrl} missing riser height:\n{nc}");
        assert!(nc.contains("G41"), "{ctrl} missing 5-axis wear G41:\n{nc}");
        assert!(nc.contains("G40"), "{ctrl} missing 5-axis wear G40:\n{nc}");
        assert_eq!(res.simulation.as_ref().unwrap().collision_count, 0);
    }

    // Manual mode on Fanuc 5-axis: emits M00 inside active G68.2 without prematurely cancelling G68.2!
    let res_m = compile_program_with_pickup_mode(
        src,
        Some("fanuc_5axis"),
        None,
        Some(5502),
        Some(false),
        Some("standard"),
        Some(false),
        Some("manual"),
    );
    assert!(
        res_m.ok,
        "tilted locate_datum manual failed:\n{}\ngv={:?}",
        res_m.validation.format_human(),
        res_m.gcode_verification.as_ref().map(|g| &g.issues)
    );
    let nc_m = gcode_text(res_m.gcode.as_ref().unwrap());
    let g68_pos = nc_m.find("G68.2").expect("must emit G68.2");
    let m00_pos = nc_m.find("M00").expect("must emit M00 verification pause");
    assert!(m00_pos > g68_pos, "manual tilted locate_datum M00 must run inside active G68.2:\n{nc_m}");
    assert_eq!(res_m.simulation.as_ref().unwrap().collision_count, 0);
}

#[test]
fn locate_datum_manual_method_presets_compile_cleanly() {
    for preset in [
        "edge_finder",
        "vise_stop",
        "coaxial_indicator",
        "parallel_z_touch",
        "wiggler",
        "zero_point_fixture",
    ] {
        let src = format!(
            r#"clearnc v1
program "Manual_Method_Preset" {{
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}}
stock {{ form: block, size: (80mm, 60mm, 20mm) }}
tools {{
  tool end10 {{ type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 20mm, reach: 30mm }}
}}
contour pkt {{ rect center: (0mm, 0mm), size: (30mm, 20mm), corner_rad: 5mm }}
setup "Op 1" (axis: +Z) {{
  workholding {{ type: vise, jaw_top_z: -16mm }}
  datum {{ work_offset: "G54", x_zero: center, y_zero: center, z_zero: top_of_part }}
  safety {{ retract_z: 20mm, clearance_z: 2mm }}
  step "Locate Datum" {{
    locate_datum {{
      work_offset: "G54"
      xy: corner(x_edge: left, y_edge: back)
      rotation: fixed_jaw()
      z: surface(z: 0mm)
      manual_method: "{preset}"
    }}
  }}
  step "Cut" {{
    pocket {{ tool: end10, boundary: pkt, z_top: 0mm, z_bottom: -5mm, step_down: 5mm, step_over: 50%, entry: plunge, speed: 6000 rpm, feed: 900 mm/min, coolant: flood }}
  }}
}}
"#
        );
        let res = compile_program_with_pickup_mode(
            &src,
            Some("mitsubishi_m80"),
            None,
            Some(3601),
            Some(false),
            Some("standard"),
            Some(false),
            Some("manual"),
        );
        assert!(res.ok, "preset '{preset}' failed:\n{}", res.validation.format_human());
        let nc = gcode_text(res.gcode.as_ref().unwrap());
        assert!(nc.contains("M00"), "preset '{preset}' must emit M00:\n{nc}");
    }
}

#[test]
fn phase3_validation_diagnostics_cnc_m15_m16_5x14() {
    // 1. CNC-M15: invalid comp_mode + unsafe controller lead_in <= R
    let bad_crc_src = r#"clearnc v1
program "Bad_CRC" { flavor: mill_3axis, units: metric, material: "6061-T6" }
stock { form: block, size: (80mm, 60mm, 20mm) }
tools {
  tool end10 { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 20mm, reach: 30mm, comp_mode: bogus_mode }
  tool end12 { type: flat_end_mill, dia: 12mm, flutes: 3, flute_len: 20mm, reach: 30mm }
}
contour box_c { rect center: (0mm, 0mm), size: (60mm, 40mm) }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -16mm }
  datum { work_offset: "G54", x_zero: center, y_zero: center, z_zero: top_of_part }
  safety { retract_z: 20mm, clearance_z: 2mm }
  step "Bad Lead In" {
    profile_outside {
      tool: end12, contour: box_c, z_top: 0mm, z_bottom: -5mm, step_down: 5mm,
      comp_mode: controller, lead_in: 4mm,
      speed: 6000 rpm, feed: 900 mm/min, coolant: flood
    }
  }
}
"#;
    let (rep_crc, _) = validate_source(bad_crc_src);
    assert!(
        rep_crc.diagnostics.iter().any(|d| d.severity == Severity::Error && d.code == "CNC-M15" && d.rule == "invalid_comp_mode"),
        "Expected CNC-M15 invalid_comp_mode, got:\n{}",
        rep_crc.format_human()
    );
    assert!(
        rep_crc.diagnostics.iter().any(|d| d.severity == Severity::Error && d.code == "CNC-M15" && d.rule == "controller_crc_lead_in_too_small"),
        "Expected CNC-M15 controller_crc_lead_in_too_small, got:\n{}",
        rep_crc.format_human()
    );

    // 2. CNC-M16: invalid length_ref + ball_center warning on non-ball tool + invalid drill depth_ref
    let bad_len_src = r#"clearnc v1
program "Bad_Length_Ref" { flavor: mill_3axis, units: metric, material: "6061-T6" }
stock { form: block, size: (80mm, 60mm, 20mm) }
tools {
  tool flat_bad  { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 20mm, reach: 30mm, length_ref: invalid_ref }
  tool flat_warn { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 20mm, reach: 30mm, length_ref: ball_center }
  tool drill8    { type: twist_drill, dia: 8mm, angle: 118deg, max_depth: 20mm, reach: 30mm }
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -16mm }
  datum { work_offset: "G54", x_zero: center, y_zero: center, z_zero: top_of_part, anchor: trunnion_center }
  safety { retract_z: 20mm, clearance_z: 2mm }
  step "Bad Drill Depth Ref" {
    drill { tool: drill8, at: [(0mm, 0mm)], z_top: 0mm, depth: 10mm, depth_ref: wrong_ref, speed: 2400 rpm, feed: 240 mm/min, coolant: flood }
  }
}
"#;
    let (rep_len, _) = validate_source(bad_len_src);
    assert!(
        rep_len.diagnostics.iter().any(|d| d.severity == Severity::Error && d.code == "CNC-M16" && d.rule == "invalid_length_ref"),
        "Expected CNC-M16 invalid_length_ref, got:\n{}",
        rep_len.format_human()
    );
    assert!(
        rep_len.diagnostics.iter().any(|d| d.severity == Severity::Warning && d.code == "CNC-M16" && d.rule == "length_ref_on_non_ball_tool"),
        "Expected CNC-M16 length_ref_on_non_ball_tool warning, got:\n{}",
        rep_len.format_human()
    );
    assert!(
        rep_len.diagnostics.iter().any(|d| d.severity == Severity::Error && d.code == "CNC-M16" && d.rule == "invalid_depth_ref"),
        "Expected CNC-M16 invalid_depth_ref, got:\n{}",
        rep_len.format_human()
    );
    assert!(
        rep_len.diagnostics.iter().any(|d| d.severity == Severity::Warning && d.code == "CNC-5X14" && d.rule == "datum_anchor_outside_mill5"),
        "Expected CNC-5X14 datum_anchor_outside_mill5 warning, got:\n{}",
        rep_len.format_human()
    );

    // 3. CNC-5X14: invalid datum.anchor on mill_5axis
    let bad_anchor_src = r#"clearnc v1
program "Bad_Anchor" { flavor: mill_5axis, units: metric, material: "6061-T6" }
machine { kinematics: trunnion_ac, a_limits: -110deg..110deg, c_limits: -360deg..360deg, clearance_sphere_rad: 110mm }
stock { form: block, size: (60mm, 60mm, 30mm) }
tools {
  tool end10 { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 20mm, reach: 35mm }
}
setup "Op 1" {
  workholding { type: five_axis_vise }
  datum { work_offset: "G54", anchor: spindle_nose, x_zero: center, y_zero: center, z_zero: top_of_part }
  safety { retract_z: 25mm, clearance_z: 2mm, clearance_sphere_rad: 110mm }
  step "Empty" { dwell { seconds: 0.5 } }
}
"#;
    let (rep_anc, _) = validate_source(bad_anchor_src);
    assert!(
        rep_anc.diagnostics.iter().any(|d| d.severity == Severity::Error && d.code == "CNC-5X14" && d.rule == "invalid_datum_anchor"),
        "Expected CNC-5X14 invalid_datum_anchor, got:\n{}",
        rep_anc.format_human()
    );
}
