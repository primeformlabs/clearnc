//! Issue #52 Pillar 2 — Inline Voxel Cutting Physics (`CNC-SIM04` & `CNC-SIM05`),
//! Single-Pass Part-vs-Target Dimensional Audit, Stepped `holder_stages` vs. Live Stock Walls,
//! and Closed-Loop Final-`.nc` `G41`/`G42`/`G40` & `G98`/`G99` Verification Tests.

use std::collections::BTreeMap;
use std::fs;
use std::path::Path;

use clearnc::compiler_mill3::compile_mill3;
use clearnc::diagnostics::ValidationReport;
use clearnc::expander::expand_program;
use clearnc::gcode_verify::verify_mill_gcode;
use clearnc::motion::Move;
use clearnc::parser::parse;
use clearnc::simulate::{simulate_program, SimResolution};
use clearnc::{compile_program_full, CompiledGcode};

fn expand_and_plan(src: &str) -> (clearnc::expander::ExpandedProgram, clearnc::motion::MotionPlan) {
    let ast = parse(src).expect("parse failed");
    let mut rep = ValidationReport::default();
    let prog = expand_program(&ast, &mut rep);
    let plan = compile_mill3(&prog);
    (prog, plan)
}

#[test]
fn sim04_catches_non_center_cutting_face_mill_vertical_plunge_and_allows_safe_entries() {
    let src = r#"
clearnc v1
program "Issue52_SIM04_Plunge" {
  flavor: mill_3axis
  units: metric
  material: "1045 Steel" (180 HB)
}
stock { form: block, size: (100mm, 80mm, 20mm) }
tools {
  tool fm_50 { pocket: 1, type: face_mill, dia: 50mm, flutes: 5, reach: 40mm, material: indexable_carbide }
  tool em_10 { pocket: 2, type: flat_end_mill, dia: 10mm, flutes: 4, flute_len: 22mm, reach: 30mm, center_cutting: true, material: coated_carbide }
}
contour pkt {
  rect center: (0mm, 0mm), size: (40mm, 30mm), corner_rad: 6mm
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 6mm, jaw_top_z: -14mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Face top" {
    face_mill { tool: fm_50, from_z: 1.0mm, to_z: 0.0mm, step_down: 1.0mm, speed: 1200 rpm, feed: 500 mm/min, coolant: flood }
  }
  step "Center-cutting helical pocket" {
    pocket { tool: em_10, boundary: pkt, z_top: 0mm, z_bottom: -4mm, step_down: 2mm, step_over: 50%, speed: 3000 rpm, feed: 600 mm/min, coolant: flood }
  }
}
"#;
    let (prog, plan) = expand_and_plan(src);

    // 1. Valid program: open-air face mill lead-in + center-cutting helical pocket => ZERO CNC-SIM04
    let clean_sim = simulate_program(&prog, &plan);
    assert!(
        !clean_sim.collisions.iter().any(|c| c.code == "CNC-SIM04"),
        "Valid open-air face mill and center-cutting pocket must not trigger CNC-SIM04, got: {:#?}",
        clean_sim.collisions
    );

    // 2. Inject a vertical G01 plunge of non-center-cutting face_mill straight into uncut solid steel at (0, 0)
    let mut bad_plan = plan.clone();
    let bad_moves = vec![
        Move {
            kind: "tool_change".into(),
            tool_name: Some("fm_50".into()),
            step_index: 1,
            step_title: "Illegal face mill plunge".into(),
            op_kind: "face_mill".into(),
            source_line: 100,
            ..Default::default()
        },
        Move {
            kind: "rapid".into(),
            x: Some(0.0),
            y: Some(0.0),
            z: Some(5.0),
            tool_name: Some("fm_50".into()),
            step_index: 1,
            step_title: "Illegal face mill plunge".into(),
            op_kind: "rapid".into(),
            source_line: 101,
            ..Default::default()
        },
        Move {
            kind: "linear".into(),
            x: Some(0.0),
            y: Some(0.0),
            z: Some(-2.0),
            feed: Some(200.0),
            tool_name: Some("fm_50".into()),
            step_index: 1,
            step_title: "Illegal face mill plunge".into(),
            op_kind: "face_mill".into(),
            source_line: 102,
            ..Default::default()
        },
    ];
    bad_plan.setups[0].moves = bad_moves;

    let bad_sim = simulate_program(&prog, &bad_plan);
    let sim04 = bad_sim
        .collisions
        .iter()
        .find(|c| c.code == "CNC-SIM04")
        .expect("Expected CNC-SIM04 illegal axial plunge when face_mill plunges vertically into solid steel");
    assert_eq!(sim04.kind, "illegal_axial_plunge");
    assert!(!bad_sim.ok);

    let mut report = ValidationReport::default();
    bad_sim.append_diagnostics(&mut report);
    assert!(
        report
            .diagnostics
            .iter()
            .any(|d| d.code == "CNC-SIM04" && d.rule == "sim_illegal_axial_plunge"),
        "append_diagnostics must surface CNC-SIM04 as Error diagnostic"
    );

    // 3. Same vertical plunge in open air outside the stock (X = -90mm off 100mm block) => ZERO CNC-SIM04
    let mut air_plan = bad_plan.clone();
    air_plan.setups[0].moves[1].x = Some(-90.0);
    air_plan.setups[0].moves[2].x = Some(-90.0);
    let air_sim = simulate_program(&prog, &air_plan);
    assert!(
        !air_sim.collisions.iter().any(|c| c.code == "CNC-SIM04"),
        "Open-air vertical plunge outside stock must NOT trigger CNC-SIM04, got: {:#?}",
        air_sim.collisions
    );
}

#[test]
fn sim05_catches_unplanned_engagement_spike_and_passes_nominal_machining() {
    let src = r#"
clearnc v1
program "Issue52_SIM05_EngagementSpike" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (120mm, 80mm, 20mm) }
tools {
  tool em_10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 35mm, center_cutting: true, material: carbide }
}
contour pocket_big {
  rect center: (0mm, 0mm), size: (80mm, 50mm), corner_rad: 6mm
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 6mm, jaw_top_z: -14mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Nominal pocket roughing" {
    pocket {
      tool: em_10, boundary: pocket_big,
      z_top: 0mm, z_bottom: -6.0mm, step_down: 1.5mm, step_over: 45%,
      speed: 8000 rpm, feed: 1200 mm/min, coolant: flood
    }
  }
}
"#;
    let (prog, plan) = expand_and_plan(src);

    // 1. Nominal pocket roughing: zero CNC-SIM05 warnings and zero collisions
    let clean_sim = simulate_program(&prog, &plan);
    assert!(clean_sim.collisions.is_empty(), "Expected 0 collisions, got: {:#?}", clean_sim.collisions);
    assert!(
        clean_sim.all_warnings().is_empty(),
        "Nominal pocket roughing must not emit CNC-SIM05 warnings, got: {:#?}",
        clean_sim.all_warnings()
    );

    // 2. Drop the upper roughing passes (keep only the final Z=-6.0mm level) so the cutter slams
    //    into uncut 6.0mm-deep solid material instead of planned 1.5mm step_down (4x planned ap!)
    let mut spike_plan = plan.clone();
    let step_idx = 1usize;
    let op_line = prog.setups[0].steps[0].ops[0].span.line;
    spike_plan.setups[0].moves = vec![
        Move {
            kind: "tool_change".into(),
            tool_name: Some("em_10".into()),
            step_index: step_idx,
            step_title: "Nominal pocket roughing".into(),
            op_kind: "pocket".into(),
            source_line: op_line,
            ..Default::default()
        },
        Move {
            kind: "rapid".into(),
            x: Some(-30.0),
            y: Some(0.0),
            z: Some(5.0),
            tool_name: Some("em_10".into()),
            step_index: step_idx,
            step_title: "Nominal pocket roughing".into(),
            op_kind: "rapid".into(),
            source_line: op_line,
            ..Default::default()
        },
        Move {
            kind: "linear".into(),
            x: Some(-30.0),
            y: Some(0.0),
            z: Some(-6.0),
            feed: Some(300.0),
            tool_name: Some("em_10".into()),
            step_index: step_idx,
            step_title: "Nominal pocket roughing".into(),
            op_kind: "pocket".into(),
            source_line: op_line,
            ..Default::default()
        },
        Move {
            kind: "linear".into(),
            x: Some(30.0),
            y: Some(0.0),
            z: Some(-6.0),
            feed: Some(1200.0),
            tool_name: Some("em_10".into()),
            step_index: step_idx,
            step_title: "Nominal pocket roughing".into(),
            op_kind: "pocket".into(),
            source_line: op_line,
            ..Default::default()
        },
    ];

    let spike_sim = simulate_program(&prog, &spike_plan);
    // CNC-SIM05 is a diagnostic warning (does not break collisions == 0)
    assert!(spike_sim.collisions.is_empty());
    let warnings = spike_sim.all_warnings();
    assert!(
        warnings.iter().any(|w| w.code == "CNC-SIM05" && w.kind == "unplanned_engagement_spike"),
        "Expected CNC-SIM05 unplanned engagement spike warning when hitting 6mm uncut step vs 1.5mm planned step_down, got: {:#?}",
        warnings
    );

    let mut report = ValidationReport::default();
    spike_sim.append_diagnostics(&mut report);
    assert!(
        report
            .diagnostics
            .iter()
            .any(|d| d.code == "CNC-SIM05" && d.rule == "sim_unplanned_engagement_spike"),
        "append_diagnostics must emit CNC-SIM05 warning"
    );
}

#[test]
fn dimensional_audit_catches_unmachined_ridge_and_floor_gouge() {
    let src = r#"
clearnc v1
program "Issue52_DimAudit" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (100mm, 80mm, 20mm) }
tools {
  tool fm_50 { pocket: 1, type: face_mill, dia: 50mm, flutes: 4, reach: 40mm, material: carbide }
  tool em_10 { pocket: 2, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 22mm, reach: 30mm, center_cutting: true, material: carbide }
}
contour pkt {
  rect center: (0mm, 0mm), size: (50mm, 40mm), corner_rad: 6mm
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 6mm, jaw_top_z: -14mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Face top to Z0" {
    face_mill { tool: fm_50, from_z: 1.0mm, to_z: 0.0mm, step_down: 1.0mm, speed: 3000 rpm, feed: 900 mm/min, coolant: flood }
  }
  step "Mill 6mm pocket" {
    pocket { tool: em_10, boundary: pkt, z_top: 0mm, z_bottom: -6.0mm, step_down: 3.0mm, step_over: 50%, speed: 8000 rpm, feed: 1200 mm/min, coolant: flood }
  }
}
"#;
    let (prog, plan) = expand_and_plan(src);

    // 1. Clean program: zero ridges and zero floor gouges
    let clean_sim = simulate_program(&prog, &plan);
    let clean_audit = &clean_sim.setups[0].mill.as_ref().unwrap().dimensional_audit;
    assert!(
        clean_audit.unmachined_ridges.is_empty() && clean_audit.floor_gouges.is_empty(),
        "Valid part must have zero dimensional audit findings, got: {:#?}",
        clean_audit
    );

    // 2. Deliberate 0.20mm unmachined ridge on pocket floor (raise final pocket pass Z from -6.0 to -5.80)
    let mut ridge_plan = plan.clone();
    for mv in &mut ridge_plan.setups[0].moves {
        if mv.op_kind == "pocket" {
            if let Some(z) = mv.z {
                if (z - (-6.0)).abs() < 0.05 {
                    mv.z = Some(-5.80);
                }
            }
        }
    }
    let ridge_sim = simulate_program(&prog, &ridge_plan);
    let ridge_audit = &ridge_sim.setups[0].mill.as_ref().unwrap().dimensional_audit;
    assert!(
        ridge_audit
            .unmachined_ridges
            .iter()
            .any(|f| f.feature_kind == "pocket" && f.deviation_mm >= 0.15),
        "Expected unmachined_ridge >= 0.15mm on pocket floor, got: {:#?}",
        ridge_audit
    );

    // 3. Deliberate 0.15mm floor gouge inside pocket (inject a cut to Z = -6.15mm inside pocket center)
    let mut gouge_plan = plan.clone();
    gouge_plan.setups[0].moves.push(Move {
        kind: "linear".into(),
        x: Some(-10.0),
        y: Some(0.0),
        z: Some(-6.15),
        feed: Some(500.0),
        tool_name: Some("em_10".into()),
        step_index: 2,
        step_title: "Mill 6mm pocket".into(),
        op_kind: "pocket".into(),
        source_line: 20,
        ..Default::default()
    });
    gouge_plan.setups[0].moves.push(Move {
        kind: "linear".into(),
        x: Some(10.0),
        y: Some(0.0),
        z: Some(-6.15),
        feed: Some(500.0),
        tool_name: Some("em_10".into()),
        step_index: 2,
        step_title: "Mill 6mm pocket".into(),
        op_kind: "pocket".into(),
        source_line: 20,
        ..Default::default()
    });
    let gouge_sim = simulate_program(&prog, &gouge_plan);
    let gouge_audit = &gouge_sim.setups[0].mill.as_ref().unwrap().dimensional_audit;
    assert!(
        gouge_audit
            .floor_gouges
            .iter()
            .any(|f| f.feature_kind == "pocket" && f.deviation_mm >= 0.10),
        "Expected floor_gouge >= 0.10mm on pocket floor, got: {:#?}",
        gouge_audit
    );
}

#[test]
fn stepped_holder_stages_catches_collet_nut_hitting_tall_pocket_wall_and_passes_safe_stickout() {
    let make_src = |stages_str: &str| {
        format!(
            r#"
clearnc v1
program "Issue52_SteppedHolder_StockWall" {{
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}}
stock {{ form: block, size: (100mm, 80mm, 30mm) }}
tools {{
  tool em_8 {{
    pocket: 1, type: flat_end_mill, dia: 8mm, flutes: 3,
    flute_len: 18mm, reach: 28mm, shank_dia: 8mm,
    holder_stages: {stages_str},
    center_cutting: true, material: carbide
  }}
}}
contour deep_pocket {{
  rect center: (0mm, 0mm), size: (22mm, 22mm), corner_rad: 4.5mm
}}
setup "Op 1" (axis: +Z) {{
  workholding {{ type: vise, grip_z: 8mm, jaw_top_z: -22mm }}
  datum {{ work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }}
  safety {{ retract_z: 35mm, clearance_z: 2mm, cut_direction: climb }}
  step "Mill 15mm deep narrow pocket" {{
    pocket {{
      tool: em_8, boundary: deep_pocket,
      z_top: 0mm, z_bottom: -15.0mm, step_down: 3.0mm, step_over: 50%,
      speed: 8000 rpm, feed: 1000 mm/min, coolant: flood
    }}
  }}
}}
"#
        )
    };

    // 1. Short stickout: Ø32mm collet nut starts at Z+10mm from tip -> at Z=-15mm, nut bottom is Z=-5mm < 0mm stock wall!
    let (bad_prog, bad_plan) = expand_and_plan(&make_src("[(32mm, 10mm), (50mm, 24mm)]"));
    let bad_sim = simulate_program(&bad_prog, &bad_plan);
    let hit = bad_sim
        .collisions
        .iter()
        .find(|c| c.code == "CNC-SIM03" && c.message.contains("Stepped tool holder"))
        .expect("Expected CNC-SIM03 stepped holder collision against tall pocket wall");
    assert_eq!(hit.kind, "shank_or_clearance_collision");

    // 2. Safe stickout: Ø32mm collet nut starts at Z+20mm from tip -> at Z=-15mm, nut bottom is Z=+5mm > 0mm stock wall!
    let (ok_prog, ok_plan) = expand_and_plan(&make_src("[(32mm, 20mm), (50mm, 34mm)]"));
    let ok_sim = simulate_program(&ok_prog, &ok_plan);
    assert!(
        ok_sim.collisions.is_empty(),
        "Safe holder stickout must have zero collisions, got: {:#?}",
        ok_sim.collisions
    );
}

#[test]
fn closed_loop_nc_g99_low_plane_hop_catches_clamp_crash_while_g98_clears_safely() {
    let src = r#"
clearnc v1
program "Issue52_G98_G99_Verify" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (120mm, 60mm, 20mm) }
tools {
  tool d8 { pocket: 1, type: twist_drill, dia: 8mm, angle: 118deg, max_depth: 35mm, reach: 45mm, material: hss }
}
setup "Op 1" (axis: +Z) {
  workholding {
    type: strap_clamps
    keep_out: [
      clamp(name: "center_clamp", center: (0mm, 0mm), size: (24mm, 40mm), z_top: 15mm)
    ]
  }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 25mm, clearance_z: 2mm }
  step "Drill two holes spanning center clamp" {
    drill { tool: d8, locations: [(-35mm, 0mm), (35mm, 0mm)], z_top: 0mm, depth: 10mm, speed: 2000 rpm, feed: 250 mm/min, coolant: flood }
  }
}
"#;
    let (prog, plan) = expand_and_plan(src);

    // 1. Unsafe G99 .nc program: hops at R=2mm from X-35 to X+35 right through center_clamp (Z_top=15mm)!
    let unsafe_g99_nc = "\
O1001 (UNSAFE G99 CLAMP HOP)
G00 G17 G21 G40 G49 G80 G90 G94
T01 M06
G54
S2000 M03
G00 X-35. Y0.
G00 G43 H01 Z25.
G99 G81 Z-10. R2. F250.
X35. Y0.
G80
G00 Z25.
M05
G91 G28 Z0.
G90
M30
";
    let mut nc_map = BTreeMap::new();
    nc_map.insert("setup_1".to_string(), unsafe_g99_nc.to_string());
    let bad_rep = verify_mill_gcode(
        &prog,
        &plan,
        &CompiledGcode::Setups(nc_map),
        "mitsubishi_m80",
        None,
        SimResolution::Standard,
    );
    assert!(
        bad_rep.sim_collisions_total > 0
            && bad_rep
                .issues
                .iter()
                .any(|i| i.code == "CNC-GC05" && i.message.contains("CNC-SIM02")),
        "G99 R2. hop across center_clamp (Z_top=15mm) must trigger CNC-SIM02/CNC-GC05, got issues: {:#?}",
        bad_rep.issues
    );

    // 2. Safe G98 .nc program: retracts to initial Z=25mm before hopping from X-35 to X+35 => clears center_clamp!
    let safe_g98_nc = unsafe_g99_nc.replace("G99 G81", "G98 G81");
    let mut ok_map = BTreeMap::new();
    ok_map.insert("setup_1".to_string(), safe_g98_nc);
    let ok_rep = verify_mill_gcode(
        &prog,
        &plan,
        &CompiledGcode::Setups(ok_map),
        "mitsubishi_m80",
        None,
        SimResolution::Standard,
    );
    assert_eq!(
        ok_rep.sim_collisions_total, 0,
        "G98 initial-Z (25mm) hop across center_clamp (15mm) must be collision-free, got: {:#?}",
        ok_rep.issues
    );

    // 3. Per-hole modal G99 -> G98 switching: G99 on hole 1 -> hole 2 (both left of clamp),
    //    then G98 on hole 2 so hop to hole 3 (right of clamp) clears at Z=25mm!
    let mixed_safe_nc = "\
O1002 (SAFE MIXED G99/G98)
G00 G17 G21 G40 G49 G80 G90 G94
T01 M06
G54
S2000 M03
G00 X-45. Y0.
G00 G43 H01 Z25.
G99 G81 Z-10. R2. F250.
G98 X-30. Y0.
X35. Y0.
G80
G00 Z25.
M05
G91 G28 Z0.
G90
M30
";
    let mut mix_map = BTreeMap::new();
    mix_map.insert("setup_1".to_string(), mixed_safe_nc.to_string());
    let mix_rep = verify_mill_gcode(
        &prog,
        &plan,
        &CompiledGcode::Setups(mix_map),
        "mitsubishi_m80",
        None,
        SimResolution::Standard,
    );
    assert_eq!(
        mix_rep.sim_collisions_total, 0,
        "Mixed G99 (local) -> G98 (over clamp) must clear clamp with 0 collisions, got: {:#?}",
        mix_rep.issues
    );
}

#[test]
fn closed_loop_nc_g41_g42_g40_applies_tool_radius_offset_on_lines_and_arcs() {
    // A 40x40 boss centered at (0,0) (walls at X=±20, Y=±20) machined with a Ø10mm end mill (R=5mm)
    // using controller G41 D01. Compensated cutter center runs along X=±25, Y=±25 (outer periphery reaches X=±30).
    // A clamp sits at X=[28, 42] (clear of uncompensated X=20+5=25, but HIT by compensated X=25+5=30!).
    let make_prog = |clamp_cx: f64| {
        let src = format!(
            r#"
clearnc v1
program "Issue52_G41_Replay" {{
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}}
stock {{ form: block, size: (100mm, 100mm, 20mm) }}
tools {{
  tool em_10 {{ pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 22mm, reach: 35mm, center_cutting: true, material: carbide }}
}}
contour boss {{
  rect center: (0mm, 0mm), size: (40mm, 40mm), corner_rad: 0mm
}}
setup "Op 1" (axis: +Z) {{
  workholding {{
    type: strap_clamps
    keep_out: [
      clamp(name: "right_clamp", center: ({clamp_cx:.1}mm, 0mm), size: (14mm, 30mm), z_top: 10mm)
    ]
  }}
  datum {{ work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }}
  safety {{ retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }}
  step "Boss contour" {{
    profile_outside {{ tool: em_10, contour: boss, z_top: 0mm, z_bottom: -5mm, step_down: 5mm, speed: 6000 rpm, feed: 800 mm/min, coolant: flood }}
  }}
}}
"#
        );
        expand_and_plan(&src)
    };

    // Programmed contour ON part edge (X=±20, Y=±20) with G41 D01 (controller cutter-radius comp, R=5mm)
    // CW travel around boss => G41 (left) offsets OUTWARD to X=±25, Y=±25!
    let g41_boss_nc = "\
O2001 (G41 CONTROLLER COMP BOSS)
(REF T01 EM_10: LENGTH REF: TIP | CTRL G41 D01: SET R=5.00)
G00 G17 G21 G40 G49 G80 G90 G94
T01 M06
G54
S6000 M03
G00 X-35. Y-35.
G00 G43 H01 Z25.
G00 Z2.
G01 Z-5. F300.
G01 G41 D01 X-20. Y-20. F800.
G01 X-20. Y20.
G01 X20. Y20.
G01 X20. Y-20.
G01 X-20. Y-20.
G01 G40 X-35. Y-35.
G00 Z25.
M05
G91 G28 Z0.
G90
M30
";

    // 1. Clamp at X=35 (left edge X=28): uncompensated path (X=20 -> edge 25) would MISS it,
    //    but compensated G41 path (X=25 -> outer cutter edge 30) HITS X=28 => caught as CNC-SIM02/CNC-GC05!
    let (hit_prog, hit_plan) = make_prog(35.0);
    let mut hit_map = BTreeMap::new();
    hit_map.insert("setup_1".to_string(), g41_boss_nc.to_string());
    let hit_rep = verify_mill_gcode(
        &hit_prog,
        &hit_plan,
        &CompiledGcode::Setups(hit_map),
        "mitsubishi_m80",
        None,
        SimResolution::Standard,
    );
    assert!(
        hit_rep.sim_collisions_total > 0
            && hit_rep
                .issues
                .iter()
                .any(|i| i.code == "CNC-GC05" && i.message.contains("CNC-SIM02")),
        "Compensated G41 contour must offset cutter center to X=+25mm (cutter edge X=+30mm) and catch clamp at X=28mm, got: {:#?}",
        hit_rep.issues
    );

    // 2. Move clamp safely out to X=45 (left edge X=38 > 30): zero collisions AND verify compensated segment coords!
    let (ok_prog, ok_plan) = make_prog(45.0);
    let mut ok_map = BTreeMap::new();
    ok_map.insert("setup_1".to_string(), g41_boss_nc.to_string());
    let ok_rep = verify_mill_gcode(
        &ok_prog,
        &ok_plan,
        &CompiledGcode::Setups(ok_map),
        "mitsubishi_m80",
        None,
        SimResolution::Standard,
    );
    assert_eq!(
        ok_rep.sim_collisions_total, 0,
        "Safe clamp at X=45mm should have zero collisions, got: {:#?}",
        ok_rep.issues
    );
    let gsim = ok_rep.gcode_simulation.as_ref().expect("gcode_simulation present");
    let segs = &gsim.setups[0].segments;
    // Verify the compensated contour actually ran along X=+25.0 (right wall) and Y=+25.0 (top wall)
    let has_right_offset_wall = segs
        .iter()
        .any(|s| s.kind == "cut" && (s.from[0] - 25.0).abs() < 0.05 && (s.to[0] - 25.0).abs() < 0.05);
    let has_top_offset_wall = segs
        .iter()
        .any(|s| s.kind == "cut" && (s.from[1] - 25.0).abs() < 0.05 && (s.to[1] - 25.0).abs() < 0.05);
    assert!(
        has_right_offset_wall && has_top_offset_wall,
        "Expected G41 compensated cutter center along X=+25mm and Y=+25mm, got segments: {:#?}",
        segs.iter().filter(|s| s.kind == "cut").map(|s| (s.from, s.to)).collect::<Vec<_>>()
    );

    // 3. G41 circular arc (G03 CCW circle R=20mm with Ø10mm tool R=5mm) => compensated cutter path runs at R=15mm!
    let g41_arc_nc = "\
O2002 (G41 CIRCULAR POCKET ARC)
(REF T01 EM_10: LENGTH REF: TIP | CTRL G41 D01: SET R=5.00)
G00 G17 G21 G40 G49 G80 G90 G94
T01 M06
G54
S6000 M03
G00 X0. Y0.
G00 G43 H01 Z25.
G00 Z2.
G01 Z-5. F300.
G01 G41 D01 X20. Y0. F800.
G03 X20. Y0. I-20. J0.
G01 G40 X0. Y0.
G00 Z25.
M05
G91 G28 Z0.
G90
M30
";
    let mut arc_map = BTreeMap::new();
    arc_map.insert("setup_1".to_string(), g41_arc_nc.to_string());
    let arc_rep = verify_mill_gcode(
        &ok_prog,
        &ok_plan,
        &CompiledGcode::Setups(arc_map),
        "mitsubishi_m80",
        None,
        SimResolution::Standard,
    );
    let arc_segs = &arc_rep.gcode_simulation.as_ref().unwrap().setups[0].segments;
    let comp_arc = arc_segs
        .iter()
        .find(|s| s.kind == "arc_ccw")
        .expect("Expected compensated CCW arc segment");
    let comp_r = (comp_arc.from[0] - comp_arc.arc_center.unwrap()[0])
        .hypot(comp_arc.from[1] - comp_arc.arc_center.unwrap()[1]);
    assert!(
        (comp_r - 15.0).abs() < 0.1,
        "Expected G41 CCW R=20mm arc with R=5mm cutter to run at compensated R=15.0mm, got R={comp_r:.3}mm"
    );
}

#[test]
fn all_19_shipped_examples_have_zero_sim04_sim05_and_dimensional_audit_false_positives() {
    let examples_dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("examples");
    let mut cnc_files: Vec<_> = fs::read_dir(&examples_dir)
        .expect("read examples/")
        .filter_map(|e| e.ok().map(|e| e.path()))
        .filter(|p| p.extension().and_then(|s| s.to_str()) == Some("cnc"))
        .collect();
    cnc_files.sort();
    assert_eq!(
        cnc_files.len(),
        19,
        "Expected 19 shipped .cnc examples, found {}",
        cnc_files.len()
    );

    let mut failures: Vec<String> = Vec::new();
    for path in &cnc_files {
        let name = path.file_name().unwrap().to_string_lossy();
        let src = fs::read_to_string(path).expect("read example");
        let res = compile_program_full(&src, None, None, None, Some(false), None);
        if !res.ok {
            failures.push(format!(
                "[{name}] compile failed:\n{:#?}",
                res.validation.diagnostics
            ));
            continue;
        }
        if let Some(sim) = res.simulation.as_ref() {
            let sim04: Vec<_> = sim.collisions.iter().filter(|c| c.code == "CNC-SIM04").collect();
            if !sim04.is_empty() {
                failures.push(format!("[{name}] CNC-SIM04: {:#?}", sim04));
            }
            let sim03: Vec<_> = sim.collisions.iter().filter(|c| c.code == "CNC-SIM03").collect();
            if !sim03.is_empty() {
                failures.push(format!("[{name}] CNC-SIM03: {:#?}", sim03));
            }
            let sim05 = sim.all_warnings();
            if !sim05.is_empty() {
                failures.push(format!("[{name}] CNC-SIM05: {:#?}", sim05));
            }
            let dim = sim.all_dimensional_findings();
            if !dim.is_empty() {
                failures.push(format!("[{name}] dimensional_audit: {:#?}", dim));
            }
        }
    }
    assert!(
        failures.is_empty(),
        "False positives across 19 shipped examples:\n{}",
        failures.join("\n---\n")
    );
}
