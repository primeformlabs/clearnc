use std::fs;
use std::path::Path;

use clearnc::compiler_mill5::compile_mill5;
use clearnc::compiler_millturn::compile_millturn;
use clearnc::diagnostics::ValidationReport;
use clearnc::expander::expand_program;
use clearnc::machines::machines_for_flavor;
use clearnc::motion::Move;
use clearnc::parser::parse;
use clearnc::simulate::simulate_program;
use clearnc::compile_program_full;

fn expand_and_plan_mill5(
    src: &str,
) -> (
    clearnc::expander::ExpandedProgram,
    clearnc::motion::MotionPlan,
) {
    let ast = parse(src).expect("parse mill5 failed");
    let mut rep = ValidationReport::default();
    let prog = expand_program(&ast, &mut rep);
    assert_eq!(
        rep.error_count(),
        0,
        "expand errors:\n{}",
        rep.format_human()
    );
    let plan = compile_mill5(&prog);
    (prog, plan)
}

fn expand_and_plan_millturn(
    src: &str,
) -> (
    clearnc::expander::ExpandedProgram,
    clearnc::motion::MotionPlan,
) {
    let ast = parse(src).expect("parse millturn failed");
    let mut rep = ValidationReport::default();
    let prog = expand_program(&ast, &mut rep);
    assert_eq!(
        rep.error_count(),
        0,
        "expand errors:\n{}",
        rep.format_human()
    );
    let plan = compile_millturn(&prog);
    (prog, plan)
}

#[test]
fn mill5_sim04_catches_injected_illegal_axial_plunge_on_tilted_3plus2_plane() {
    let src = r#"
clearnc v1
program "Mill5_SIM04_Plunge" {
  flavor: mill_5axis
  units: metric
  material: "1045 Steel" (180 HB)
}
machine {
  kinematics: trunnion_ac
  a_limits: -120deg..120deg
  c_limits: -360deg..360deg
  clearance_sphere_rad: 130mm
}
stock { form: block, size: (90mm, 76mm, 62mm) }
tools {
  tool fm40 { type: face_mill, dia: 40mm, flutes: 4, flute_len: 12mm, reach: 38mm, holder_dia: 42mm, holder_len: 42mm }
  tool em10 { type: flat_end_mill, dia: 10mm, flutes: 4, flute_len: 22mm, reach: 38mm, holder_dia: 32mm, holder_len: 42mm, center_cutting: true }
}
contour front_pocket {
  rect center: (0mm, 0mm), size: (36mm, 28mm), corner_rad: 6mm
}
setup "Op 1" (axis: +Z) {
  workholding { type: five_axis_vise, grip_z: -52mm, vise_top_z: -52mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 2mm, clearance_sphere_rad: 130mm, cut_direction: climb }
  step "Top clean face mill" {
    face_mill { tool: fm40, from_z: 0.5mm, to_z: 0.0mm, step_down: 0.5mm, speed: 1500 rpm, feed: 500 mm/min, coolant: flood }
  }
  step "Front 3+2 tilted pocket" {
    work_plane "Front (-Y)" (tilt_a: 90deg, rotate_c: 0deg, origin: (0mm, -38mm, -24mm)) {
      pocket { tool: em10, boundary: front_pocket, z_top: 0mm, z_bottom: -4mm, step_down: 2mm, entry: helix, speed: 5000 rpm, feed: 800 mm/min, coolant: flood }
    }
  }
}
"#;
    let (prog, plan) = expand_and_plan_mill5(src);

    // 1. Baseline clean program: zero SIM04/SIM05
    let clean_sim = simulate_program(&prog, &plan);
    assert!(
        !clean_sim
            .collisions
            .iter()
            .any(|c| matches!(c.code.as_str(), "CNC-SIM04" | "CNC-SIM05")),
        "Clean 5-axis program must not emit CNC-SIM04/05, got: {:#?}",
        clean_sim.collisions
    );

    // 2. Inject an axial plunge along -w = +Y into the front (-Y) face at (0, -38, -24) with non-CC face_mill
    let mut bad_plan = plan.clone();
    bad_plan.setups[0].moves = vec![
        Move {
            kind: "tool_change".into(),
            tool_name: Some("fm40".into()),
            step_index: 2,
            step_title: "Illegal tilted axial plunge".into(),
            op_kind: "face_mill".into(),
            source_line: 100,
            ..Default::default()
        },
        Move {
            kind: "work_plane_on".into(),
            a: Some(90.0),
            b: Some(0.0),
            c: Some(0.0),
            tx: Some(0.0),
            ty: Some(-1.0),
            tz: Some(0.0),
            work_plane: Some("Front (-Y)".into()),
            step_index: 2,
            step_title: "Illegal tilted axial plunge".into(),
            op_kind: "work_plane".into(),
            source_line: 101,
            ..Default::default()
        },
        Move {
            kind: "rapid".into(),
            x: Some(0.0),
            y: Some(-44.0),
            z: Some(-24.0),
            a: Some(90.0),
            b: Some(0.0),
            c: Some(0.0),
            tx: Some(0.0),
            ty: Some(-1.0),
            tz: Some(0.0),
            tool_name: Some("fm40".into()),
            step_index: 2,
            step_title: "Illegal tilted axial plunge".into(),
            op_kind: "rapid".into(),
            source_line: 102,
            ..Default::default()
        },
        Move {
            kind: "linear".into(),
            x: Some(0.0),
            y: Some(-34.0),
            z: Some(-24.0),
            a: Some(90.0),
            b: Some(0.0),
            c: Some(0.0),
            tx: Some(0.0),
            ty: Some(-1.0),
            tz: Some(0.0),
            feed: Some(250.0),
            tool_name: Some("fm40".into()),
            step_index: 2,
            step_title: "Illegal tilted axial plunge".into(),
            op_kind: "face_mill".into(),
            source_line: 103,
            ..Default::default()
        },
    ];

    let bad_sim = simulate_program(&prog, &bad_plan);
    let sim04 = bad_sim
        .collisions
        .iter()
        .find(|c| c.code == "CNC-SIM04")
        .expect("Expected CNC-SIM04 on tilted 3+2 axial plunge into solid stock");
    assert_eq!(sim04.kind, "illegal_axial_plunge");
    assert!(!bad_sim.ok);

    let mut report = ValidationReport::default();
    bad_sim.append_diagnostics(&mut report);
    assert!(
        report
            .diagnostics
            .iter()
            .any(|d| d.code == "CNC-SIM04" && d.rule == "sim_illegal_axial_plunge"),
        "append_diagnostics must emit CNC-SIM04"
    );

    // 3. Same axial plunge in open air outside stock (X = -100mm) => ZERO CNC-SIM04
    let mut air_plan = bad_plan.clone();
    air_plan.setups[0].moves[2].x = Some(-100.0);
    air_plan.setups[0].moves[3].x = Some(-100.0);
    let air_sim = simulate_program(&prog, &air_plan);
    assert!(
        !air_sim.collisions.iter().any(|c| c.code == "CNC-SIM04"),
        "Open-air tilted plunge outside stock must NOT trigger CNC-SIM04, got: {:#?}",
        air_sim.collisions
    );

    // 4. Simultaneous RTCP move must NOT be flagged by 3+2 CNC-SIM04
    let mut rtcp_plan = bad_plan.clone();
    rtcp_plan.setups[0].moves[1].kind = "rtcp_on".into();
    let rtcp_sim = simulate_program(&prog, &rtcp_plan);
    assert!(
        !rtcp_sim.collisions.iter().any(|c| c.code == "CNC-SIM04"),
        "Simultaneous RTCP move must NOT trigger 3+2 CNC-SIM04, got: {:#?}",
        rtcp_sim.collisions
    );
}

#[test]
fn mill5_sim05_catches_injected_unplanned_engagement_spike_on_3plus2_plane() {
    let src = r#"
clearnc v1
program "Mill5_SIM05_Spike" {
  flavor: mill_5axis
  units: metric
  material: "6061-T6" (95 HB)
}
machine {
  kinematics: trunnion_ac
  a_limits: -120deg..120deg
  c_limits: -360deg..360deg
  clearance_sphere_rad: 135mm
}
stock { form: block, size: (110mm, 80mm, 60mm) }
tools {
  tool em10 { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 42mm, holder_dia: 32mm, holder_len: 42mm, center_cutting: true }
}
contour front_pocket {
  rect center: (0mm, 0mm), size: (60mm, 34mm), corner_rad: 6mm
}
setup "Op 1" (axis: +Z) {
  workholding { type: five_axis_vise, grip_z: -50mm, vise_top_z: -50mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 2mm, clearance_sphere_rad: 135mm, cut_direction: climb }
  step "Front 3+2 nominal pocket" {
    work_plane "Front (-Y)" (tilt_a: 90deg, rotate_c: 0deg, origin: (0mm, -40mm, -22mm)) {
      pocket {
        tool: em10, boundary: front_pocket,
        z_top: 0mm, z_bottom: -6.0mm, step_down: 1.5mm, step_over: 45%,
        entry: helix, speed: 8000 rpm, feed: 1200 mm/min, coolant: flood
      }
    }
  }
}
"#;
    let (prog, plan) = expand_and_plan_mill5(src);

    let clean_sim = simulate_program(&prog, &plan);
    assert!(
        clean_sim.collisions.is_empty(),
        "Nominal 5-axis 3+2 pocket must have 0 collisions/spikes, got: {:#?}",
        clean_sim.collisions
    );

    // Drop upper roughing passes so em10 slams 6.0mm deep into uncut -Y face vs 1.5mm planned step_down
    let op_line = prog.setups[0].steps[0].ops[0].span.line;
    let mut spike_plan = plan.clone();
    spike_plan.setups[0].moves = vec![
        Move {
            kind: "tool_change".into(),
            tool_name: Some("em10".into()),
            step_index: 1,
            step_title: "Front 3+2 nominal pocket".into(),
            op_kind: "pocket".into(),
            source_line: op_line,
            ..Default::default()
        },
        Move {
            kind: "work_plane_on".into(),
            a: Some(90.0),
            b: Some(0.0),
            c: Some(0.0),
            tx: Some(0.0),
            ty: Some(-1.0),
            tz: Some(0.0),
            work_plane: Some("Front (-Y)".into()),
            step_index: 1,
            step_title: "Front 3+2 nominal pocket".into(),
            op_kind: "work_plane".into(),
            source_line: op_line,
            ..Default::default()
        },
        Move {
            kind: "rapid".into(),
            x: Some(-24.0),
            y: Some(-44.0),
            z: Some(-22.0),
            a: Some(90.0),
            b: Some(0.0),
            c: Some(0.0),
            tx: Some(0.0),
            ty: Some(-1.0),
            tz: Some(0.0),
            tool_name: Some("em10".into()),
            step_index: 1,
            step_title: "Front 3+2 nominal pocket".into(),
            op_kind: "rapid".into(),
            source_line: op_line,
            ..Default::default()
        },
        Move {
            kind: "linear".into(),
            x: Some(-24.0),
            y: Some(-34.0),
            z: Some(-22.0),
            a: Some(90.0),
            b: Some(0.0),
            c: Some(0.0),
            tx: Some(0.0),
            ty: Some(-1.0),
            tz: Some(0.0),
            feed: Some(300.0),
            tool_name: Some("em10".into()),
            step_index: 1,
            step_title: "Front 3+2 nominal pocket".into(),
            op_kind: "pocket".into(),
            source_line: op_line,
            ..Default::default()
        },
        Move {
            kind: "linear".into(),
            x: Some(24.0),
            y: Some(-34.0),
            z: Some(-22.0),
            a: Some(90.0),
            b: Some(0.0),
            c: Some(0.0),
            tx: Some(0.0),
            ty: Some(-1.0),
            tz: Some(0.0),
            feed: Some(1200.0),
            tool_name: Some("em10".into()),
            step_index: 1,
            step_title: "Front 3+2 nominal pocket".into(),
            op_kind: "pocket".into(),
            source_line: op_line,
            ..Default::default()
        },
    ];

    let spike_sim = simulate_program(&prog, &spike_plan);
    let sim05 = spike_sim
        .collisions
        .iter()
        .find(|c| c.code == "CNC-SIM05")
        .expect("Expected CNC-SIM05 engagement spike on 5-axis 3+2 pocket with skipped roughing passes");
    assert_eq!(sim05.kind, "unplanned_engagement_spike");
    assert!(!spike_sim.ok);
}

#[test]
fn millturn_sim04_and_sim05_catch_injected_plunge_and_engagement_spike_in_live_milling() {
    let src = r#"
clearnc v1
program "MillTurn_SIM04_SIM05" {
  flavor: mill_turn
  units: metric
  material: "4140 Alloy Steel" (28 HRC)
}
machine {
  kinematics: integrex_mill_turn_bc
  b_limits: -30deg..210deg
  c_limits: -360deg..360deg
  clearance_sphere_rad: 150mm
}
stock { form: round_bar, dia: 50mm, stick_out: 100mm }
tools {
  tool em10_nocc { type: flat_end_mill, dia: 10mm, flutes: 4, flute_len: 22mm, reach: 38mm, holder_dia: 32mm, holder_len: 42mm, center_cutting: false }
  tool em10_cc   { type: flat_end_mill, dia: 10mm, flutes: 4, flute_len: 22mm, reach: 38mm, holder_dia: 32mm, holder_len: 42mm, center_cutting: true }
}
contour radial_pocket {
  rect center: (0mm, 0mm), size: (14mm, 34mm), corner_rad: 3mm
}
setup "Op 1" {
  workholding { main_chuck: hard_3jaw, grip_len: 25mm, jaw_face_z: -95mm }
  datum { work_offset: G54 }
  safety { safe_index: (dia 150mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, retract_z: 25mm, max_spindle: 3000 rpm, jaw_margin: 3mm, cut_direction: climb }
  step "B90 Radial Live-Milling Pocket" {
    work_plane "Radial_Flat_C0" (tilt_b: 90deg, rotate_c: 0deg, origin: (25mm, 0mm, -45mm)) {
      pocket {
        tool: em10_cc, boundary: radial_pocket,
        z_top: 0mm, z_bottom: -6.0mm, step_down: 1.5mm, step_over: 45%,
        speed: 4200 rpm, feed: 700 mm/min, coolant: flood
      }
    }
  }
}
"#;
    let (prog, plan) = expand_and_plan_millturn(src);

    // 1. Clean baseline: zero SIM04/SIM05
    let clean_sim = simulate_program(&prog, &plan);
    assert!(
        !clean_sim
            .collisions
            .iter()
            .any(|c| matches!(c.code.as_str(), "CNC-SIM04" | "CNC-SIM05")),
        "Clean mill-turn live-milling must not emit CNC-SIM04/05, got: {:#?}",
        clean_sim.collisions
    );

    // 2. Positive SIM04: non-center-cutting live end mill plunging radially (-X) into 50mm OD bar at (25, 0, -45)
    let mut plunge_plan = plan.clone();
    plunge_plan.setups[0].moves = vec![
        Move {
            kind: "mode_mill".into(),
            step_index: 1,
            step_title: "Illegal radial plunge".into(),
            op_kind: "mode_mill".into(),
            meta: serde_json::json!({ "mt_mode": "mill", "spindle": "main" }),
            source_line: 99,
            ..Default::default()
        },
        Move {
            kind: "tool_change".into(),
            tool_name: Some("em10_nocc".into()),
            step_index: 1,
            step_title: "Illegal radial plunge".into(),
            op_kind: "pocket".into(),
            meta: serde_json::json!({ "mt_mode": "mill", "spindle": "main" }),
            source_line: 100,
            ..Default::default()
        },
        Move {
            kind: "work_plane_on".into(),
            a: Some(0.0),
            b: Some(90.0),
            c: Some(0.0),
            tx: Some(1.0),
            ty: Some(0.0),
            tz: Some(0.0),
            work_plane: Some("Radial_Flat_C0".into()),
            step_index: 1,
            step_title: "Illegal radial plunge".into(),
            op_kind: "work_plane".into(),
            meta: serde_json::json!({ "mt_mode": "mill", "spindle": "main" }),
            source_line: 101,
            ..Default::default()
        },
        Move {
            kind: "rapid".into(),
            x: Some(30.0),
            y: Some(0.0),
            z: Some(-45.0),
            b: Some(90.0),
            c: Some(0.0),
            tx: Some(1.0),
            ty: Some(0.0),
            tz: Some(0.0),
            tool_name: Some("em10_nocc".into()),
            step_index: 1,
            step_title: "Illegal radial plunge".into(),
            op_kind: "rapid".into(),
            meta: serde_json::json!({ "mt_mode": "mill", "spindle": "main" }),
            source_line: 102,
            ..Default::default()
        },
        Move {
            kind: "linear".into(),
            x: Some(20.0),
            y: Some(0.0),
            z: Some(-45.0),
            b: Some(90.0),
            c: Some(0.0),
            tx: Some(1.0),
            ty: Some(0.0),
            tz: Some(0.0),
            feed: Some(250.0),
            tool_name: Some("em10_nocc".into()),
            step_index: 1,
            step_title: "Illegal radial plunge".into(),
            op_kind: "pocket".into(),
            meta: serde_json::json!({ "mt_mode": "mill", "spindle": "main" }),
            source_line: 103,
            ..Default::default()
        },
    ];
    let plunge_sim = simulate_program(&prog, &plunge_plan);
    let sim04 = plunge_sim
        .collisions
        .iter()
        .find(|c| c.code == "CNC-SIM04")
        .expect("Expected CNC-SIM04 on mill-turn B90 live-milling radial axial plunge");
    assert_eq!(sim04.kind, "illegal_axial_plunge");

    // Open-air plunge in front of the bar (Z = +40mm) must NOT trigger CNC-SIM04
    let mut air_plan = plunge_plan.clone();
    air_plan.setups[0].moves[3].z = Some(40.0);
    air_plan.setups[0].moves[4].z = Some(40.0);
    let air_sim = simulate_program(&prog, &air_plan);
    assert!(
        !air_sim.collisions.iter().any(|c| c.code == "CNC-SIM04"),
        "Open-air mill-turn plunge must NOT trigger CNC-SIM04, got: {:#?}",
        air_sim.collisions
    );

    // 3. Positive SIM05: drop upper roughing passes so em10_cc cuts 6.0mm deep along Z vs 1.5mm planned step_down
    let op_line = prog.setups[0].steps[0].ops[0].span.line;
    let mut spike_plan = plan.clone();
    spike_plan.setups[0].moves = vec![
        Move {
            kind: "mode_mill".into(),
            step_index: 1,
            step_title: "B90 Radial Live-Milling Pocket".into(),
            op_kind: "mode_mill".into(),
            meta: serde_json::json!({ "mt_mode": "mill", "spindle": "main" }),
            source_line: op_line,
            ..Default::default()
        },
        Move {
            kind: "tool_change".into(),
            tool_name: Some("em10_cc".into()),
            step_index: 1,
            step_title: "B90 Radial Live-Milling Pocket".into(),
            op_kind: "pocket".into(),
            meta: serde_json::json!({ "mt_mode": "mill", "spindle": "main" }),
            source_line: op_line,
            ..Default::default()
        },
        Move {
            kind: "work_plane_on".into(),
            a: Some(0.0),
            b: Some(90.0),
            c: Some(0.0),
            tx: Some(1.0),
            ty: Some(0.0),
            tz: Some(0.0),
            work_plane: Some("Radial_Flat_C0".into()),
            step_index: 1,
            step_title: "B90 Radial Live-Milling Pocket".into(),
            op_kind: "work_plane".into(),
            meta: serde_json::json!({ "mt_mode": "mill", "spindle": "main" }),
            source_line: op_line,
            ..Default::default()
        },
        Move {
            kind: "rapid".into(),
            x: Some(30.0),
            y: Some(0.0),
            z: Some(-58.0),
            b: Some(90.0),
            c: Some(0.0),
            tx: Some(1.0),
            ty: Some(0.0),
            tz: Some(0.0),
            tool_name: Some("em10_cc".into()),
            step_index: 1,
            step_title: "B90 Radial Live-Milling Pocket".into(),
            op_kind: "rapid".into(),
            meta: serde_json::json!({ "mt_mode": "mill", "spindle": "main" }),
            source_line: op_line,
            ..Default::default()
        },
        Move {
            kind: "linear".into(),
            x: Some(19.0),
            y: Some(0.0),
            z: Some(-58.0),
            b: Some(90.0),
            c: Some(0.0),
            tx: Some(1.0),
            ty: Some(0.0),
            tz: Some(0.0),
            feed: Some(250.0),
            tool_name: Some("em10_cc".into()),
            step_index: 1,
            step_title: "B90 Radial Live-Milling Pocket".into(),
            op_kind: "pocket".into(),
            meta: serde_json::json!({ "mt_mode": "mill", "spindle": "main" }),
            source_line: op_line,
            ..Default::default()
        },
        Move {
            kind: "linear".into(),
            x: Some(19.0),
            y: Some(0.0),
            z: Some(-32.0),
            b: Some(90.0),
            c: Some(0.0),
            tx: Some(1.0),
            ty: Some(0.0),
            tz: Some(0.0),
            feed: Some(700.0),
            tool_name: Some("em10_cc".into()),
            step_index: 1,
            step_title: "B90 Radial Live-Milling Pocket".into(),
            op_kind: "pocket".into(),
            meta: serde_json::json!({ "mt_mode": "mill", "spindle": "main" }),
            source_line: op_line,
            ..Default::default()
        },
    ];

    let spike_sim = simulate_program(&prog, &spike_plan);
    let sim05 = spike_sim
        .collisions
        .iter()
        .find(|c| c.code == "CNC-SIM05")
        .expect("Expected CNC-SIM05 engagement spike in mill-turn live-milling when skipping roughing passes");
    assert_eq!(sim05.kind, "unplanned_engagement_spike");
}

#[test]
fn all_examples_and_mill5_millturn_machines_have_zero_sim04_sim05_false_positives() {
    let examples_dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("examples");
    let mut cnc_files: Vec<_> = fs::read_dir(&examples_dir)
        .expect("read examples/")
        .filter_map(|e| e.ok().map(|e| e.path()))
        .filter(|p| p.extension().and_then(|s| s.to_str()) == Some("cnc"))
        .collect();
    cnc_files.sort();
    assert!(!cnc_files.is_empty(), "Expected .cnc files in examples/");

    let mut failures = Vec::new();
    for path in &cnc_files {
        let name = path.file_name().unwrap().to_string_lossy();
        let src = fs::read_to_string(path).expect("read example");
        let res = compile_program_full(&src, None, None, None, Some(false), None);
        if !res.ok {
            failures.push(format!("[{name}] compile failed:\n{}", res.validation.format_human()));
            continue;
        }
        if let Some(sim) = res.simulation.as_ref() {
            let sim0405: Vec<_> = sim
                .collisions
                .iter()
                .chain(sim.all_warnings().into_iter())
                .filter(|c| matches!(c.code.as_str(), "CNC-SIM04" | "CNC-SIM05"))
                .collect();
            if !sim0405.is_empty() {
                failures.push(format!("[{name}] SIM04/05: {sim0405:#?}"));
            }
        }
    }

    // Sweep 5-axis examples across all built-in mill_5axis machines with verify_gcode=true
    let mill5_examples = [
        ("manifold_5sided_mill5", include_str!("../../examples/manifold_5sided_mill5.cnc")),
        ("aerospace_rib_head_table_mill5", include_str!("../../examples/aerospace_rib_head_table_mill5.cnc")),
        ("impeller_hub_tube_mill5", include_str!("../../examples/impeller_hub_tube_mill5.cnc")),
    ];
    for m in machines_for_flavor("mill_5axis") {
        for (ex_name, src) in mill5_examples {
            let res = compile_program_full(src, Some(&m.id), None, None, Some(true), Some("standard"));
            if !res.ok {
                failures.push(format!("[mill5:{}:{}] compile failed: {}", m.id, ex_name, res.validation.format_human()));
            }
            if let Some(sim) = res.simulation.as_ref() {
                let sim0405: Vec<_> = sim
                    .collisions
                    .iter()
                    .filter(|c| matches!(c.code.as_str(), "CNC-SIM04" | "CNC-SIM05"))
                    .collect();
                if !sim0405.is_empty() {
                    failures.push(format!("[mill5:{}:{}] SIM04/05: {sim0405:#?}", m.id, ex_name));
                }
            }
        }
    }

    // Sweep mill-turn example across all built-in mill_turn machines with verify_gcode=true
    let mt_src = include_str!("../../examples/drive_hub_integrex_i200st.cnc");
    for m in machines_for_flavor("mill_turn") {
        let res = compile_program_full(mt_src, Some(&m.id), None, None, Some(true), Some("standard"));
        if !res.ok {
            failures.push(format!("[mill_turn:{}] compile failed: {}", m.id, res.validation.format_human()));
        }
        if let Some(sim) = res.simulation.as_ref() {
            let sim0405: Vec<_> = sim
                .collisions
                .iter()
                .filter(|c| matches!(c.code.as_str(), "CNC-SIM04" | "CNC-SIM05"))
                .collect();
            if !sim0405.is_empty() {
                failures.push(format!("[mill_turn:{}] SIM04/05: {sim0405:#?}", m.id));
            }
        }
    }

    assert!(
        failures.is_empty(),
        "SIM04/SIM05 false positives or compile failures:\n{}",
        failures.join("\n---\n")
    );
}
