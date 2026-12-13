//! Regression tests for turning compiler safety fixes uncovered during Lean 4 formal verification
//! (`proofs/ClearNCProofs/TurningGeometry.lean`).

use std::collections::HashMap;

use clearnc::compiler_lathe::compile_lathe;
use clearnc::diagnostics::SourceSpan;
use clearnc::expander::{
    EvalVal, EvaluatedProfile, EvaluatedProfileSeg, ExpandedOp, ExpandedProgram, ExpandedSetup,
    ExpandedStep, Transform2D,
};
use clearnc::units::{Dimension, Quantity};
use clearnc::{compile_program, compile_program_full};

fn qty(val: f64, dim: Dimension) -> EvalVal {
    EvalVal::Qty(Quantity::new(val, dim))
}

fn seg(kind: &str, dia_mm: f64, z_mm: f64) -> EvaluatedProfileSeg {
    EvaluatedProfileSeg {
        kind: kind.to_string(),
        dia_mm,
        z_mm,
        radius_mm: None,
        chamfer_mm: None,
        fillet_mm: None,
        direction: None,
    }
}

/// Finding #1a (`src/compiler_lathe.rs:1641-1658`):
/// Coarse thread with small `first_pass`/`min_pass` requiring > 40 passes must reach full root
/// depth monotonically rather than breaking at `n > 40` and plunging the remainder on the first
/// spring pass.
#[test]
fn coarse_thread_reaches_root_depth_monotonically_without_spring_plunge() {
    let src = r#"
        clearnc v1
        program "Coarse_Thread_Pass_Schedule" {
          flavor:   lathe
          units:    metric
          material: "4140 Alloy Steel"
        }
        stock { form: round_bar, dia: 40mm, stick_out: 80mm }
        tools {
          tool od_rough  { type: od_turn,   insert: "CNMG120408", hand: right, nose_rad: 0.8mm }
          tool od_thread { type: od_thread, form: "ISO_60", pitch_range: 1.0mm..5.0mm }
        }
        profile shaft (side: od) {
          start dia 36mm, z 0mm
          line  dia 36mm, z -50mm
          line  dia 40mm, z -50mm
          line  dia 40mm, z -65mm
        }
        setup "Op 1" {
          workholding { chuck: hard_3jaw, grip_len: 15mm, jaw_face_z: -70mm }
          datum { z_zero: finished_front_face }
          safety { safe_index: (dia 120mm, z 10mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2000 rpm }
          step "Turn OD" {
            turn_rough { tool: od_rough, profile: shaft, doc: 2mm, leave_dia: 0mm, leave_z: 0mm, speed: 150 m/min, feed: 0.2 mm/rev, coolant: flood }
          }
          step "Coarse M36x4 Thread" {
            thread {
              tool: od_thread
              side: od
              spec: "M36x4.0"
              z_start: 0mm
              z_end: -40mm
              first_pass: 0.05mm
              min_pass: 0.02mm
              spring_passes: 2
              speed: 400 rpm
              coolant: flood
            }
          }
        }
    "#;
    let res = compile_program(src, Some("syntec_22ta"), None, None);
    assert!(res.ok, "{}", res.validation.format_human());
    let plan = res.motion_plan.as_ref().expect("motion plan");
    let thread_mv = plan.setups[0]
        .moves
        .iter()
        .find(|m| m.kind == "cycle_thread")
        .expect("cycle_thread move present");
    let tdepth = thread_mv.meta["thread_depth_mm"].as_f64().unwrap();
    let depths: Vec<f64> = thread_mv.meta["pass_depths_mm"]
        .as_array()
        .unwrap()
        .iter()
        .map(|v| v.as_f64().unwrap())
        .collect();

    // Must require well over 40 passes (0.6134 * 4.0 = 2.454mm at 0.02mm min_pass -> > 110 passes).
    assert!(
        depths.len() > 100,
        "Expected > 100 progressive passes for M36x4.0 at 0.02mm min_pass, got {}",
        depths.len()
    );
    // Every pass must be monotonically non-decreasing and bounded by tdepth.
    let mut prev = 0.0f64;
    for (idx, &d) in depths.iter().enumerate() {
        assert!(d >= prev - 1e-6, "Pass {idx} regressed: {d} < {prev}");
        assert!(d <= tdepth + 1e-3, "Pass {idx} overcut root depth: {d} > {tdepth}");
        let step = d - prev;
        assert!(
            step <= 0.055,
            "Pass {idx} jumped by {step:.3}mm (prev={prev:.3}, cur={d:.3}) — unsafe plunge!"
        );
        prev = d;
    }
    // Last 3 entries = final cutting pass + 2 spring passes, all at full tdepth (zero spring plunge).
    let n = depths.len();
    assert!((depths[n - 3] - tdepth).abs() <= 0.002);
    assert!((depths[n - 2] - tdepth).abs() <= 0.002);
    assert!((depths[n - 1] - tdepth).abs() <= 0.002);
}

/// Finding #1b (`src/compiler_lathe.rs:1661-1665`):
/// Micro internal thread (`minor <= 1.0mm`) must keep its rapid clearance `start_dia` strictly
/// inside `(0, minor)` instead of clamping up to `1.0mm` into the thread wall.
#[test]
fn micro_id_thread_start_dia_stays_strictly_inside_minor_diameter() {
    let mut thread_fields = HashMap::new();
    thread_fields.insert("tool".into(), EvalVal::Ident("micro_id_thr".into()));
    thread_fields.insert("side".into(), EvalVal::Ident("id".into()));
    thread_fields.insert("spec".into(), EvalVal::Str("M1.0x0.25".into()));
    thread_fields.insert("z_start".into(), qty(0.0, Dimension::Length));
    thread_fields.insert("z_end".into(), qty(-3.0, Dimension::Length));
    thread_fields.insert("speed".into(), qty(1200.0, Dimension::SpindleSpeed));

    let mut tool_fields = HashMap::new();
    tool_fields.insert("type".into(), EvalVal::Ident("id_thread".into()));

    let mut tools = HashMap::new();
    tools.insert("micro_id_thr".into(), tool_fields);

    let mut safety = HashMap::new();
    safety.insert("clearance_rad".into(), qty(2.0, Dimension::Length));
    safety.insert("clearance_z".into(), qty(2.0, Dimension::Length));

    let mut stock = HashMap::new();
    stock.insert("dia".into(), qty(10.0, Dimension::Diameter));
    stock.insert("stick_out".into(), qty(20.0, Dimension::Length));

    let prog = ExpandedProgram {
        spec_version: "1".into(),
        name: "MicroIdThread".into(),
        flavor: "lathe".into(),
        units: "metric".into(),
        material: "360 Brass".into(),
        hardness_hb: None,
        author: "test".into(),
        tool_order: None,
        params: HashMap::new(),
        machine: HashMap::new(),
        stock,
        tools,
        tools_declared: vec!["micro_id_thr".into()],
        tool_declared_slots: HashMap::new(),
        profiles: HashMap::new(),
        contours: HashMap::new(),
        points: HashMap::new(),
        setups: vec![ExpandedSetup {
            index: 0,
            title: "Op 1".into(),
            orientation: "+Z".into(),
            workholding: HashMap::new(),
            datum: HashMap::new(),
            safety,
            steps: vec![ExpandedStep {
                index: 0,
                title: "Micro ID Thread".into(),
                order: None,
                already_done: false,
                ops: vec![ExpandedOp {
                    kind: "thread".into(),
                    fields: thread_fields,
                    setup_title: "Op 1".into(),
                    step_title: "Micro ID Thread".into(),
                    step_index: 0,
                    op_index: 0,
                    transform: Transform2D::default(),
                    work_plane: None,
                    macro_trace: Vec::new(),
                    span: SourceSpan::default(),
                }],
                span: SourceSpan::default(),
            }],
            span: SourceSpan::default(),
        }],
    };

    let plan = compile_lathe(&prog);
    let moves = &plan.setups[0].moves;
    let cycle_idx = moves
        .iter()
        .position(|m| m.kind == "cycle_thread")
        .expect("cycle_thread present");
    let minor = moves[cycle_idx].meta["minor_dia_mm"].as_f64().unwrap();
    let approach_dia = moves[cycle_idx - 1].dia.expect("approach dia present");
    let retract_dia = moves[cycle_idx + 1].dia.expect("retract dia present");

    assert!(minor < 1.0, "M1.0x0.25 minor dia should be < 1.0mm, got {minor}");
    assert!(
        approach_dia > 0.0 && approach_dia < minor,
        "Micro ID thread approach dia ({approach_dia:.4}mm) must be strictly inside (0, {minor:.4}mm)"
    );
    assert!(
        retract_dia > 0.0 && retract_dia < minor,
        "Micro ID thread retract dia ({retract_dia:.4}mm) must be strictly inside (0, {minor:.4}mm)"
    );
}

/// Finding #2a (`src/compiler_lathe.rs:903, 1288`):
/// Negative `leave_dia` must be clamped to `0.0` so `turn_rough` never gouges inside the finished
/// OD profile and `bore_rough` never gouges outside the finished ID bore.
#[test]
fn negative_leave_dia_clamped_to_zero_in_turn_rough_and_bore_rough() {
    let mut od_fields = HashMap::new();
    od_fields.insert("tool".into(), EvalVal::Ident("od_t".into()));
    od_fields.insert("profile".into(), EvalVal::Ident("od_p".into()));
    od_fields.insert("doc".into(), qty(2.0, Dimension::Length));
    od_fields.insert("leave_dia".into(), qty(-2.0, Dimension::Length));
    od_fields.insert("leave_z".into(), qty(-0.5, Dimension::Length));
    od_fields.insert("speed".into(), qty(150.0, Dimension::SurfaceSpeed));
    od_fields.insert("feed".into(), qty(0.2, Dimension::FeedPerRev));

    let mut id_fields = HashMap::new();
    id_fields.insert("tool".into(), EvalVal::Ident("id_t".into()));
    id_fields.insert("profile".into(), EvalVal::Ident("id_p".into()));
    id_fields.insert("doc".into(), qty(1.0, Dimension::Length));
    id_fields.insert("leave_dia".into(), qty(-2.0, Dimension::Length));
    id_fields.insert("leave_z".into(), qty(-0.5, Dimension::Length));
    id_fields.insert("speed".into(), qty(120.0, Dimension::SurfaceSpeed));
    id_fields.insert("feed".into(), qty(0.15, Dimension::FeedPerRev));

    let mut tools = HashMap::new();
    let mut od_tool = HashMap::new();
    od_tool.insert("type".into(), EvalVal::Ident("od_turn".into()));
    tools.insert("od_t".into(), od_tool);
    let mut id_tool = HashMap::new();
    id_tool.insert("type".into(), EvalVal::Ident("id_bore".into()));
    tools.insert("id_t".into(), id_tool);

    let mut profiles = HashMap::new();
    profiles.insert(
        "od_p".into(),
        EvaluatedProfile {
            name: "od_p".into(),
            side: "od".into(),
            segments: vec![
                seg("start", 20.0, 0.0),
                seg("line", 20.0, -30.0),
                seg("line", 30.0, -30.0),
            ],
            span: SourceSpan::default(),
        },
    );
    profiles.insert(
        "id_p".into(),
        EvaluatedProfile {
            name: "id_p".into(),
            side: "id".into(),
            segments: vec![
                seg("start", 14.0, 0.0),
                seg("line", 20.0, 0.0),
                seg("line", 20.0, -25.0),
            ],
            span: SourceSpan::default(),
        },
    );

    let mut stock = HashMap::new();
    stock.insert("dia".into(), qty(30.0, Dimension::Diameter));
    stock.insert("stick_out".into(), qty(60.0, Dimension::Length));

    let prog = ExpandedProgram {
        spec_version: "1".into(),
        name: "NegLeaveDiaGuard".into(),
        flavor: "lathe".into(),
        units: "metric".into(),
        material: "6061-T6".into(),
        hardness_hb: None,
        author: "test".into(),
        tool_order: None,
        params: HashMap::new(),
        machine: HashMap::new(),
        stock,
        tools,
        tools_declared: vec!["od_t".into(), "id_t".into()],
        tool_declared_slots: HashMap::new(),
        profiles,
        contours: HashMap::new(),
        points: HashMap::new(),
        setups: vec![ExpandedSetup {
            index: 0,
            title: "Op 1".into(),
            orientation: "+Z".into(),
            workholding: HashMap::new(),
            datum: HashMap::new(),
            safety: HashMap::new(),
            steps: vec![
                ExpandedStep {
                    index: 0,
                    title: "OD Rough".into(),
                    order: None,
                    already_done: false,
                    ops: vec![ExpandedOp {
                        kind: "turn_rough".into(),
                        fields: od_fields,
                        setup_title: "Op 1".into(),
                        step_title: "OD Rough".into(),
                        step_index: 0,
                        op_index: 0,
                        transform: Transform2D::default(),
                        work_plane: None,
                        macro_trace: Vec::new(),
                        span: SourceSpan::default(),
                    }],
                    span: SourceSpan::default(),
                },
                ExpandedStep {
                    index: 1,
                    title: "ID Rough".into(),
                    order: None,
                    already_done: false,
                    ops: vec![ExpandedOp {
                        kind: "bore_rough".into(),
                        fields: id_fields,
                        setup_title: "Op 1".into(),
                        step_title: "ID Rough".into(),
                        step_index: 1,
                        op_index: 1,
                        transform: Transform2D::default(),
                        work_plane: None,
                        macro_trace: Vec::new(),
                        span: SourceSpan::default(),
                    }],
                    span: SourceSpan::default(),
                },
            ],
            span: SourceSpan::default(),
        }],
    };

    let plan = compile_lathe(&prog);
    let od_cut_dias: Vec<f64> = plan.setups[0]
        .moves
        .iter()
        .filter(|m| m.op_kind == "turn_rough" && m.kind == "linear")
        .filter_map(|m| m.dia)
        .collect();
    assert!(!od_cut_dias.is_empty(), "Expected OD roughing linear cuts");
    for d in &od_cut_dias {
        assert!(
            *d >= 20.0 - 1e-6,
            "Negative leave_dia gouged OD below Ø20.0mm: cut at Ø{d:.3}mm!"
        );
    }

    let id_cut_dias: Vec<f64> = plan.setups[0]
        .moves
        .iter()
        .filter(|m| m.op_kind == "bore_rough" && m.kind == "linear")
        .filter_map(|m| m.dia)
        .collect();
    assert!(!id_cut_dias.is_empty(), "Expected ID roughing linear cuts");
    for d in &id_cut_dias {
        assert!(
            *d <= 20.0 + 1e-6,
            "Negative leave_dia gouged ID beyond Ø20.0mm: cut at Ø{d:.3}mm!"
        );
    }
}

/// Finding #2b (`src/compiler_lathe.rs:1291`):
/// When a pilot hole (`Ø14mm`) is drilled before `bore_rough` on a straight `Ø20mm` bore profile
/// whose segments all sit at `Ø20mm`, `bore_rough` must start passes from `drilled_bore_dia`
/// (`Ø14mm`) instead of skipping all roughing passes.
#[test]
fn bore_rough_starts_from_drilled_pilot_when_smaller_than_profile_min() {
    let src = r#"
        clearnc v1
        program "Bore_Rough_From_Pilot" {
          flavor:   lathe
          units:    metric
          material: "6061-T6"
        }
        stock { form: round_bar, dia: 40mm, stick_out: 60mm }
        tools {
          tool cd   { type: center_drill, dia: 3.15mm, max_depth: 10mm }
          tool d14  { type: twist_drill,  dia: 14mm, max_depth: 40mm }
          tool bore { type: id_bore,      min_bore: 12mm, max_reach: 35mm, nose_rad: 0.4mm }
        }
        profile straight_bore (side: id) {
          start dia 20mm, z 0mm
          line  dia 20mm, z -25mm
        }
        setup "Op 1" {
          workholding { chuck: hard_3jaw, grip_len: 15mm, jaw_face_z: -50mm }
          datum { z_zero: finished_front_face }
          safety { safe_index: (dia 120mm, z 10mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 3000 rpm }
          step "Pilot Drill" {
            center_drill { tool: cd, depth: 3mm, speed: 1200 rpm, feed: 0.08 mm/rev, coolant: flood }
            drill { tool: d14, depth: 28mm, peck: 6mm, speed: 1200 rpm, feed: 0.15 mm/rev, coolant: flood }
          }
          step "Rough & Finish Bore" {
            bore_rough  { tool: bore, profile: straight_bore, doc: 1mm, leave_dia: 0.3mm, leave_z: 0.1mm, speed: 180 m/min, feed: 0.15 mm/rev, coolant: flood }
            bore_finish { tool: bore, profile: straight_bore, speed: 220 m/min, feed: 0.08 mm/rev, coolant: flood }
          }
        }
    "#;
    let res = compile_program_full(src, Some("syntec_22ta"), None, None, Some(true), Some("standard"));
    assert!(res.ok, "{}", res.validation.format_human());
    let plan = res.motion_plan.as_ref().expect("motion plan");
    // Collect cutting pass diameters (axial feed moves reaching z <= -24.0)
    let pass_dias: Vec<f64> = plan.setups[0]
        .moves
        .iter()
        .filter(|m| m.op_kind == "bore_rough" && m.kind == "linear" && m.z.is_some_and(|z| z <= -24.0))
        .filter_map(|m| m.dia)
        .collect();
    // Should take passes from Ø14mm out to Ø19.7mm at 2*doc = 2mm steps: Ø16.0, Ø18.0, Ø19.7
    // (each pass has an axial cut move + a radial retract move at z=-25, so check distinct ascending maxes >= 3).
    assert!(
        pass_dias.iter().any(|&d| (d - 16.0).abs() < 0.05),
        "Expected Ø16.0mm first roughing pass from Ø14mm pilot; got {:?}",
        pass_dias
    );
    assert!(
        pass_dias.iter().any(|&d| (d - 18.0).abs() < 0.05),
        "Expected Ø18.0mm second roughing pass; got {:?}",
        pass_dias
    );
    assert!(
        pass_dias.iter().any(|&d| (d - 19.7).abs() < 0.05),
        "Expected Ø19.7mm final roughing pass (20 - 0.3 leave_dia); got {:?}",
        pass_dias
    );

    let sim = res.simulation.as_ref().expect("simulation");
    assert_eq!(sim.collision_count, 0, "Unexpected collisions: {:?}", sim.collisions);
    let gcv = res.gcode_verification.as_ref().expect("gcode_verify");
    assert!(gcv.ok, "gcode_verify failed: {:?}", gcv.issues);
}
