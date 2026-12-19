use clearnc::compiler_lathe::compile_lathe;
use clearnc::expander::expand_program;
use clearnc::motion::Move;
use clearnc::simulate::simulate_program;
use clearnc::{compile_program_full, parse, ValidationReport};

fn expand(src: &str) -> clearnc::expander::ExpandedProgram {
    let ast = parse(src).expect("parse source");
    let mut val = ValidationReport::default();
    let exp = expand_program(&ast, &mut val);
    assert!(val.ok(), "source expanded with errors: {}", val.format_human());
    exp
}

// =============================================================================
// 1. Lathe Inline CNC-SIM04: Non-Plunging Insert Radial & Back-Flank Dives
// =============================================================================

#[test]
fn lathe_sim04_catches_injected_od_radial_plunge_and_back_flank_dive() {
    let src = include_str!("../examples/drive_shaft_lathe.cnc");
    let expanded = expand(src);
    let base_plan = compile_lathe(&expanded);

    // 1a. Strict radial plunge into solid 45mm bar at Z=-20mm with non-plunging `od_finish`
    // (VNMG160404, nose_rad=0.4mm -> safe threshold 0.90mm; plunge removes 7.5mm radially).
    let mut radial_plan = base_plan.clone();
    let setup = &mut radial_plan.setups[0];
    setup.moves.clear();
    setup.moves.push(Move {
        kind: "tool_change".into(),
        tool_name: Some("od_finish".into()),
        step_index: 1,
        step_title: "Injected OD radial plunge".into(),
        op_kind: "turn_finish".into(),
        source_line: 901,
        ..Default::default()
    });
    setup.moves.push(Move {
        kind: "rapid".into(),
        dia: Some(50.0),
        z: Some(-20.0),
        tool_name: Some("od_finish".into()),
        step_index: 1,
        step_title: "Injected OD radial plunge".into(),
        op_kind: "turn_finish".into(),
        source_line: 902,
        ..Default::default()
    });
    setup.moves.push(Move {
        kind: "linear".into(),
        dia: Some(30.0),
        z: Some(-20.0),
        feed: Some(0.15),
        tool_name: Some("od_finish".into()),
        step_index: 1,
        step_title: "Injected OD radial plunge".into(),
        op_kind: "turn_finish".into(),
        source_line: 903,
        ..Default::default()
    });

    let radial_sim = simulate_program(&expanded, &radial_plan);
    let hit = radial_sim
        .collisions
        .iter()
        .find(|c| c.code == "CNC-SIM04")
        .expect("expected CNC-SIM04 on strict radial OD plunge into solid bar");
    assert_eq!(hit.kind, "illegal_axial_plunge");
    assert!(
        hit.message.contains("Illegal radial plunge"),
        "unexpected CNC-SIM04 message: {}",
        hit.message
    );

    let mut report = ValidationReport::default();
    radial_sim.append_diagnostics(&mut report);
    assert!(
        report
            .diagnostics
            .iter()
            .any(|d| d.code == "CNC-SIM04" && d.rule == "sim_illegal_axial_plunge"),
        "append_diagnostics must surface lathe CNC-SIM04: {:#?}",
        report.diagnostics
    );

    // 1b. Steep back-flank axial dive with `od_rough` (CNMG120408, 5deg trailing clearance)
    // diving inward 7mm radially over 4mm axially (~60deg > 5deg trailing clearance).
    let mut dive_plan = base_plan.clone();
    let setup = &mut dive_plan.setups[0];
    setup.moves.clear();
    setup.moves.push(Move {
        kind: "tool_change".into(),
        tool_name: Some("od_rough".into()),
        step_index: 1,
        step_title: "Injected back-flank dive".into(),
        op_kind: "turn_finish".into(),
        source_line: 910,
        ..Default::default()
    });
    setup.moves.push(Move {
        kind: "rapid".into(),
        dia: Some(46.0),
        z: Some(-10.0),
        tool_name: Some("od_rough".into()),
        step_index: 1,
        step_title: "Injected back-flank dive".into(),
        op_kind: "turn_finish".into(),
        source_line: 911,
        ..Default::default()
    });
    setup.moves.push(Move {
        kind: "linear".into(),
        dia: Some(31.0),
        z: Some(-14.0),
        feed: Some(0.20),
        tool_name: Some("od_rough".into()),
        step_index: 1,
        step_title: "Injected back-flank dive".into(),
        op_kind: "turn_finish".into(),
        source_line: 912,
        ..Default::default()
    });

    let dive_sim = simulate_program(&expanded, &dive_plan);
    let dive_hit = dive_sim
        .collisions
        .iter()
        .find(|c| c.code == "CNC-SIM04")
        .expect("expected CNC-SIM04 on steep back-flank dive beyond insert clearance angle");
    assert!(
        dive_hit.message.contains("back-flank plunge"),
        "unexpected back-flank CNC-SIM04 message: {}",
        dive_hit.message
    );

    // 1c. Backward axial dive (+Z) into uncut solid stock with right-hand `od_rough`.
    let mut back_plan = base_plan.clone();
    let setup = &mut back_plan.setups[0];
    setup.moves.clear();
    setup.moves.push(Move {
        kind: "tool_change".into(),
        tool_name: Some("od_rough".into()),
        step_index: 1,
        step_title: "Injected backward dive".into(),
        op_kind: "turn_finish".into(),
        source_line: 920,
        ..Default::default()
    });
    setup.moves.push(Move {
        kind: "rapid".into(),
        dia: Some(48.0),
        z: Some(-30.0),
        tool_name: Some("od_rough".into()),
        step_index: 1,
        step_title: "Injected backward dive".into(),
        op_kind: "turn_finish".into(),
        source_line: 921,
        ..Default::default()
    });
    setup.moves.push(Move {
        kind: "linear".into(),
        dia: Some(36.0),
        z: Some(-18.0),
        feed: Some(0.20),
        tool_name: Some("od_rough".into()),
        step_index: 1,
        step_title: "Injected backward dive".into(),
        op_kind: "turn_finish".into(),
        source_line: 922,
        ..Default::default()
    });

    let back_sim = simulate_program(&expanded, &back_plan);
    let back_hit = back_sim
        .collisions
        .iter()
        .find(|c| c.code == "CNC-SIM04")
        .expect("expected CNC-SIM04 on backward (+Z) axial dive into uncut stock");
    assert!(
        back_hit.message.contains("backward axial dive"),
        "unexpected backward CNC-SIM04 message: {}",
        back_hit.message
    );

    // 1d. Control: same strict radial plunge with a dedicated grooving blade (`od_groove`) is ALLOWED!
    let mut groove_plan = base_plan;
    let setup = &mut groove_plan.setups[0];
    setup.moves.clear();
    setup.moves.push(Move {
        kind: "tool_change".into(),
        tool_name: Some("od_groove".into()),
        step_index: 1,
        step_title: "Legitimate groove plunge".into(),
        op_kind: "groove".into(),
        source_line: 930,
        ..Default::default()
    });
    setup.moves.push(Move {
        kind: "rapid".into(),
        dia: Some(50.0),
        z: Some(-20.0),
        tool_name: Some("od_groove".into()),
        step_index: 1,
        step_title: "Legitimate groove plunge".into(),
        op_kind: "groove".into(),
        source_line: 931,
        ..Default::default()
    });
    setup.moves.push(Move {
        kind: "linear".into(),
        dia: Some(34.0),
        z: Some(-20.0),
        feed: Some(0.08),
        tool_name: Some("od_groove".into()),
        step_index: 1,
        step_title: "Legitimate groove plunge".into(),
        op_kind: "groove".into(),
        source_line: 932,
        ..Default::default()
    });

    let groove_sim = simulate_program(&expanded, &groove_plan);
    assert!(
        !groove_sim.collisions.iter().any(|c| c.code == "CNC-SIM04"),
        "Grooving insert must NOT trigger CNC-SIM04, got: {:#?}",
        groove_sim.collisions
    );
}

#[test]
fn lathe_sim04_catches_injected_id_boring_bar_radial_plunge() {
    let src = include_str!("../examples/hb401_threaded_body_id_lathe.cnc");
    let expanded = expand(src);
    let mut plan = compile_lathe(&expanded);

    // Keep the pilot drill so we have a real Ø18mm bore, then inject an illegal outward radial
    // plunge with `bore_bar` (`id_bore`, nose_rad=0.4mm) from Ø17mm -> Ø28mm at Z=-20mm!
    let setup = &mut plan.setups[0];
    let drill_end = setup
        .moves
        .iter()
        .position(|m| m.kind == "cycle_peck" || m.kind == "cycle_drill")
        .expect("hb401 must have a pilot drill cycle");
    setup.moves.truncate(drill_end + 1);
    setup.moves.push(Move {
        kind: "tool_change".into(),
        tool_name: Some("bore_bar".into()),
        step_index: 9,
        step_title: "Injected ID radial plunge".into(),
        op_kind: "bore_finish".into(),
        source_line: 950,
        ..Default::default()
    });
    setup.moves.push(Move {
        kind: "rapid".into(),
        dia: Some(17.0),
        z: Some(2.0),
        tool_name: Some("bore_bar".into()),
        step_index: 9,
        step_title: "Injected ID radial plunge".into(),
        op_kind: "bore_finish".into(),
        source_line: 951,
        ..Default::default()
    });
    setup.moves.push(Move {
        kind: "rapid".into(),
        dia: Some(17.0),
        z: Some(-20.0),
        tool_name: Some("bore_bar".into()),
        step_index: 9,
        step_title: "Injected ID radial plunge".into(),
        op_kind: "bore_finish".into(),
        source_line: 952,
        ..Default::default()
    });
    setup.moves.push(Move {
        kind: "linear".into(),
        dia: Some(28.0),
        z: Some(-20.0),
        feed: Some(0.10),
        tool_name: Some("bore_bar".into()),
        step_index: 9,
        step_title: "Injected ID radial plunge".into(),
        op_kind: "bore_finish".into(),
        source_line: 953,
        ..Default::default()
    });

    let sim = simulate_program(&expanded, &plan);
    let hit = sim
        .collisions
        .iter()
        .find(|c| c.code == "CNC-SIM04")
        .expect("expected CNC-SIM04 on outward radial ID boring bar plunge");
    assert_eq!(hit.kind, "illegal_axial_plunge");
    assert!(
        hit.message.contains("ID boring"),
        "expected ID boring label in CNC-SIM04 message: {}",
        hit.message
    );
}

#[test]
fn lathe_sim04_zero_false_positives_across_all_shipped_lathe_examples() {
    let examples: &[(&str, &str)] = &[
        ("drive_shaft_lathe.cnc", include_str!("../examples/drive_shaft_lathe.cnc")),
        (
            "hb401_threaded_body_id_lathe.cnc",
            include_str!("../examples/hb401_threaded_body_id_lathe.cnc"),
        ),
        (
            "intent_only_shaft_lathe.cnc",
            include_str!("../examples/intent_only_shaft_lathe.cnc"),
        ),
        (
            "tailstock_shaft_lathe.cnc",
            include_str!("../examples/tailstock_shaft_lathe.cnc"),
        ),
    ];

    for &(name, src) in examples {
        let res = compile_program_full(
            src,
            Some("syntec_22ta"),
            None,
            Some(1001),
            Some(false),
            Some("standard"),
        );
        assert!(
            res.ok,
            "Shipped lathe example '{name}' failed to compile: {:#?}",
            res.validation.diagnostics
        );
        let sim = res.simulation.as_ref().expect("simulation must exist");
        let sim04: Vec<_> = sim
            .collisions
            .iter()
            .filter(|c| c.code == "CNC-SIM04")
            .collect();
        assert!(
            sim04.is_empty(),
            "Shipped lathe example '{name}' emitted false-positive CNC-SIM04: {sim04:#?}"
        );
    }
}

