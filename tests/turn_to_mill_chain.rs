use clearnc::chain::{compile_and_simulate_chain, ChainHandoffOptions, ChainRequest, ChainStageInput};
use clearnc::compile_program_with_options;
use clearnc::wasm::compile_chain_json;

const STANDALONE_REVOLVED_MILL_SRC: &str = r#"clearnc v1
program "Op2_Shaft_Keyway_VMC" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6 Aluminum"
}

profile shaft_od (side: od) {
  start dia 0mm,  z 0mm
  line  dia 24mm, z 0mm
  line  dia 24mm, z -22mm
  line  dia 36mm, z -22mm  fillet rad 2mm
  line  dia 36mm, z -48mm
  line  dia 30mm, z -53mm
  line  dia 30mm, z -65mm
  line  dia 40mm, z -65mm
  line  dia 40mm, z -80mm
  line  dia 0mm,  z -80mm
}

profile shaft_bore (side: id) {
  start dia 12mm, z 0mm
  line  dia 12mm, z -30mm
}

stock {
  form: revolved
  axis: x
  profile: shaft_od
  bore_profile: shaft_bore
  from_program: "Op1_Stepped_Shaft_Lathe"
}

tools {
  tool em5 { type: flat_end_mill, dia: 5mm, flutes: 3, flute_len: 18mm, reach: 30mm, center_cutting: true }
  tool dr5 { type: twist_drill,   dia: 5mm, max_depth: 35mm }
}

contour keyway_slot {
  slot from: (-10mm, 0mm), to: (8mm, 0mm), width: 6mm
}

setup "Op 2 — Keyway & Cross-Hole on Turned Shaft" (axis: +Z) {
  workholding {
    type: vise
    grip_z: 10mm
    jaw_top_z: -24mm
  }

  datum {
    x_zero: stock_center
    y_zero: stock_center
    z_zero: finished_top_face
  }

  safety {
    retract_z: 30mm
    clearance_z: 2mm
    cut_direction: climb
  }

  step "Mill 6mm Keyway on Ø36 Journal" {
    pocket {
      boundary: keyway_slot
      tool: em5
      z_top: -2mm
      z_bottom: -6mm
      step_down: 2mm
      step_over: 45%
      speed: 8000 rpm
      feed: 900 mm/min
      coolant: flood
    }
  }

  step "Cross-Drill Ø5mm Pin Hole" {
    drill {
      at: [(22mm, 0mm)]
      tool: dr5
      z_top: -6mm
      depth: 12mm
      peck: 4mm
      speed: 4500 rpm
      feed: 320 mm/min
      coolant: flood
    }
  }
}
"#;

const LASER_CUT_PLATE_MILL_SRC: &str = r#"clearnc v1
program "Op2_LaserPlate_Drilling" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6 Aluminum"
}

contour plate_outline {
  polygon points: [
    (-50mm, -30mm),
    (50mm, -30mm),
    (50mm, 10mm),
    (15mm, 10mm),
    (15mm, 30mm),
    (-50mm, 30mm)
  ]
}

stock {
  form: polygon
  contour: plate_outline
  thickness: 12mm
  from_program: "Op1_FiberLaser_Nest"
}

tools {
  tool em8 { type: flat_end_mill, dia: 8mm, flutes: 3, flute_len: 20mm, reach: 32mm, center_cutting: true }
  tool dr6 { type: twist_drill,   dia: 6mm, max_depth: 35mm }
}

contour bearing_pocket {
  circle center: (-20mm, 0mm), dia: 20mm
}

setup "Op 2 — Secondary Milling on Laser-Cut Plate" (axis: +Z) {
  workholding {
    type: vise
    grip_z: 4mm
    jaw_top_z: -8mm
  }

  datum {
    x_zero: stock_center
    y_zero: stock_center
    z_zero: finished_top_face
  }

  safety {
    retract_z: 25mm
    clearance_z: 2mm
    cut_direction: climb
  }

  step "Mill Ø20mm Bearing Bore" {
    pocket {
      boundary: bearing_pocket
      tool: em8
      z_top: 0mm
      z_bottom: -6mm
      step_down: 2mm
      step_over: 50%
      speed: 8000 rpm
      feed: 1000 mm/min
      coolant: flood
    }
  }

  step "Drill Mounting Holes" {
    drill {
      at: [(32mm, -12mm), (-34mm, 16mm)]
      tool: dr6
      z_top: 0mm
      depth: 12mm
      peck: 4mm
      speed: 4500 rpm
      feed: 350 mm/min
      coolant: flood
    }
  }
}
"#;

const OP1_LATHE_SHAFT_SRC: &str = r#"clearnc v1
program "Op1_Stepped_Shaft_Lathe" {
  flavor: lathe
  units: metric
  material: "6061-T6 Aluminum"
}

stock {
  form: round_bar
  dia: 42mm
  stick_out: 90mm
}

tools {
  tool od_rough { type: od_turn,     insert: "CNMG120408", hand: right, nose_rad: 0.8mm, approach: 95deg }
  tool od_fin   { type: od_turn,     insert: "VNMG160404", hand: right, nose_rad: 0.4mm, approach: 93deg }
  tool drill10  { type: twist_drill, dia: 10mm, max_depth: 50mm }
  tool part3    { type: part_off,    width: 3mm, max_dia: 50mm }
}

profile shaft_od (side: od) {
  start dia 0mm,  z 0mm
  line  dia 24mm, z 0mm
  line  dia 24mm, z -25mm
  line  dia 38mm, z -25mm
  line  dia 38mm, z -65mm
}

setup "Op 1 — Turn Stepped Shaft" {
  workholding {
    chuck: hard_3jaw
    grip_len: 20mm
    jaw_face_z: -75mm
  }

  datum {
    z_zero: finished_front_face
  }

  safety {
    safe_index: (dia 180mm, z 50mm)
    clearance_rad: 2mm
    clearance_z: 2mm
    max_spindle: 3500 rpm
  }

  step "Face Front" {
    face {
      tool: od_rough
      from_z: 1.5mm
      to_z: 0mm
      doc: 1.5mm
      speed: 240 m/min
      feed: 0.22 mm/rev
      coolant: flood
    }
  }

  step "Rough & Finish OD Steps" {
    turn_rough {
      tool: od_rough
      profile: shaft_od
      doc: 2.0mm
      leave_dia: 0.5mm
      leave_z: 0.1mm
      speed: 240 m/min
      feed: 0.22 mm/rev
      coolant: flood
    }
    turn_finish {
      tool: od_fin
      profile: shaft_od
      speed: 280 m/min
      feed: 0.12 mm/rev
      coolant: flood
    }
  }

  step "Drill Ø10mm Axial Bore" {
    drill {
      tool: drill10
      depth: 25mm
      peck: 6mm
      speed: 1800 rpm
      feed: 0.12 mm/rev
      coolant: flood
    }
  }

  step "Part Off at Z-65mm" {
    part_off {
      tool: part3
      at_z: -65mm
      speed: 140 m/min
      feed: 0.06 mm/rev
      coolant: flood
    }
  }
}
"#;

fn build_op2_vmc_for_lathe(expected_big_od_mm: f64) -> String {
    format!(
        r#"clearnc v1
program "Op2_Shaft_Keyway_VMC" {{
  flavor: mill_3axis
  units: metric
  material: "6061-T6 Aluminum"
}}

profile expected_od (side: od) {{
  start dia 0mm,  z 0mm
  line  dia 24mm, z 0mm
  line  dia 24mm, z -25mm
  line  dia {expected_big_od_mm}mm, z -25mm
  line  dia {expected_big_od_mm}mm, z -65mm
  line  dia 0mm,  z -65mm
}}

profile expected_bore (side: id) {{
  start dia 10mm, z 0mm
  line  dia 10mm, z -25mm
}}

stock {{
  form: revolved
  axis: x
  profile: expected_od
  bore_profile: expected_bore
  from_program: "Op1_Stepped_Shaft_Lathe"
}}

tools {{
  tool em5 {{ type: flat_end_mill, dia: 5mm, flutes: 3, flute_len: 18mm, reach: 30mm, center_cutting: true }}
}}

contour keyway {{
  slot from: (-22mm, 0mm), to: (-4mm, 0mm), width: 6mm
}}

setup "Op 2 — Mill Keyway into Turned Shaft" (axis: +Z) {{
  workholding {{
    type: vise
    grip_z: 10mm
    jaw_top_z: -22mm
  }}

  datum {{
    x_zero: stock_center
    y_zero: stock_center
    z_zero: finished_top_face
  }}

  safety {{
    retract_z: 30mm
    clearance_z: 2mm
    cut_direction: climb
  }}

  step "Mill 6mm Keyway" {{
    pocket {{
      boundary: keyway
      tool: em5
      z_top: 0mm
      z_bottom: -5mm
      step_down: 2.5mm
      step_over: 45%
      speed: 8000 rpm
      feed: 900 mm/min
      coolant: flood
    }}
  }}
}}
"#
    )
}

#[test]
fn standalone_3axis_mill_revolved_blank_builds_3d_volumetric_mesh() {
    let res = compile_program_with_options(
        STANDALONE_REVOLVED_MILL_SRC,
        Some("mitsubishi_m80"),
        None,
        None,
        Some(false),
    );
    assert!(
        res.ok,
        "Standalone revolved-blank 3-axis mill should compile cleanly; diagnostics: {:?}",
        res.validation.diagnostics
    );
    assert!(
        res.gcode_verification.as_ref().is_some_and(|v| v.ok),
        "G-code verification must pass for revolved-blank VMC program"
    );

    let sim = res.simulation.as_ref().expect("simulation must exist");
    assert!(sim.ok, "Simulation must have zero collisions: {:?}", sim.collisions);
    assert_eq!(sim.setups.len(), 1);
    let mill = sim.setups[0].mill.as_ref().expect("mill sim data");
    let cad = mill.cad.as_ref().expect("cad metadata");
    assert_eq!(cad.stock_form.as_str(), "revolved");
    assert_eq!(cad.stock_dia_mm, Some(40.0));

    let vmesh = mill
        .volumetric_mesh
        .as_ref()
        .expect("revolved blank must emit true 3D volumetric mesh on Setup 1");
    assert!(
        vmesh.initial_mesh.tri_count > 100,
        "initial revolved shaft mesh must have triangles, got {}",
        vmesh.initial_mesh.tri_count
    );
    assert!(
        vmesh.final_mesh.tri_count > 100,
        "final carved shaft mesh must have triangles, got {}",
        vmesh.final_mesh.tri_count
    );

    let card = res.setup_card.as_ref().expect("setup card");
    assert!(
        card.stock.summary.contains("revolved") && card.stock.summary.contains("Op1_Stepped_Shaft_Lathe"),
        "setup card must describe revolved stock and upstream traceability, got: {}",
        card.stock.summary
    );
}

#[test]
fn standalone_laser_cut_plate_contour_blank_for_3axis_milling() {
    let res = compile_program_with_options(
        LASER_CUT_PLATE_MILL_SRC,
        Some("mitsubishi_m80"),
        None,
        None,
        Some(false),
    );
    assert!(
        res.ok,
        "Laser-cut plate contour blank should compile cleanly; diagnostics: {:?}",
        res.validation.diagnostics
    );
    let sim = res.simulation.as_ref().expect("simulation must exist");
    assert!(sim.ok, "Simulation must have zero collisions: {:?}", sim.collisions);
    let mill = sim.setups[0].mill.as_ref().expect("mill sim data");
    let cad = mill.cad.as_ref().expect("cad metadata");
    assert_eq!(cad.stock_form.as_str(), "polygon");
    let poly = cad
        .inherited_outer
        .as_ref()
        .expect("inherited_outer must be populated from laser-cut plate contour");
    match poly {
        clearnc::simulate::CadContour2D::Polygon { pts } => {
            assert!(
                pts.len() >= 6,
                "L-shaped laser-cut blank must preserve its 6 vertices, got {}",
                pts.len()
            );
        }
        other => panic!("Expected Polygon inherited_outer for laser-cut plate, got {:?}", other),
    }
}

#[test]
fn chained_turn_to_mill_handoff_matches_and_detects_mismatches() {
    // 1. Clean matching Turn → Mill route
    let op2_matching = build_op2_vmc_for_lathe(38.0);
    let chain = compile_and_simulate_chain(&ChainRequest {
        stages: vec![
            ChainStageInput {
                id: Some("op1_turn".into()),
                title: Some("CNC Turning".into()),
                source: OP1_LATHE_SHAFT_SRC.to_string(),
                controller: Some("syntec_22ta".into()),
                program_number: Some(5001),
                optimize_tool_changes: Some(false),
                has_probe: None,
                pickup_mode: None,
                handoff: None,
            },
            ChainStageInput {
                id: Some("op2_mill".into()),
                title: Some("CNC Milling".into()),
                source: op2_matching,
                controller: Some("mitsubishi_m80".into()),
                program_number: Some(1002),
                optimize_tool_changes: Some(false),
                has_probe: None,
                pickup_mode: None,
                handoff: Some(ChainHandoffOptions {
                    axis: Some("x".into()),
                    flip_axial: Some(false),
                    match_tolerance_mm: Some(0.5),
                    use_upstream_stock: Some(true),
                }),
            },
        ],
        resolution: Some("standard".into()),
    });

    assert!(
        chain.ok,
        "Chained Turn → Mill route must compile cleanly; stage1={:?} stage2={:?}",
        chain.stages[0].validation.diagnostics,
        chain.stages[1].validation.diagnostics
    );
    assert_eq!(chain.stages.len(), 2);
    assert!(chain.total_cycle_seconds > 0.0);

    // Stage 1 must export the exact finished turned blank (~65mm long, Ø38mm max OD)
    let turned = chain.stages[0]
        .finished_revolved_stock
        .as_ref()
        .expect("Op 1 lathe must emit finished_revolved_stock");
    assert!(
        (turned.length_mm - 65.0).abs() < 1.5,
        "Parted-off shaft length should be ~65mm, got {:.2}mm",
        turned.length_mm
    );
    assert!(
        (turned.max_od_mm - 38.0).abs() < 0.6,
        "Finished max OD should be ~38mm, got {:.2}mm",
        turned.max_od_mm
    );

    // Stage 2 cross-check must pass cleanly AND produce 3D volumetric mesh from Op 1's output
    let hc = chain.stages[1]
        .handoff_check
        .as_ref()
        .expect("Op 2 must perform StockHandoffCheck against Op 1");
    assert!(
        hc.matched && chain.handoff_ok,
        "Matching Op 1 → Op 2 stock handoff must pass cleanly; warnings={:?} mismatches={:?}",
        hc.warnings,
        hc.mismatches
    );
    let op2_mill = chain.stages[1]
        .simulation
        .as_ref()
        .expect("Op 2 sim")
        .setups[0]
        .mill
        .as_ref()
        .expect("Op 2 mill");
    assert_eq!(op2_mill.cad.as_ref().map(|c| c.stock_form.as_str()), Some("revolved"));
    let vm = op2_mill
        .volumetric_mesh
        .as_ref()
        .expect("Chained Op 2 must render true 3D volumetric shaft mesh");
    assert!(
        vm.final_mesh.tri_count > 100,
        "Chained Op 2 must render true 3D volumetric shaft mesh"
    );
    // Verify smooth exact revolved cylindrical solid (NOT axis-aligned voxel cubes!):
    // decode norm_f32_b64 and tag_u8_b64 and confirm diagonal cylindrical normals + machined cuts.
    let decode_b64 = |b64: &str| -> Vec<u8> {
        const LUT: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
        let mut rev = [255u8; 256];
        for (i, &c) in LUT.iter().enumerate() {
            rev[c as usize] = i as u8;
        }
        let mut out = Vec::with_capacity(b64.len() * 3 / 4);
        let bytes: Vec<u8> = b64.bytes().filter(|&b| b != b'\n' && b != b'\r' && b != b' ').collect();
        for chunk in bytes.chunks(4) {
            if chunk.len() < 2 {
                break;
            }
            let a = rev[chunk[0] as usize] as u32;
            let b = rev[chunk[1] as usize] as u32;
            out.push(((a << 2) | (b >> 4)) as u8);
            if chunk.len() > 2 && chunk[2] != b'=' {
                let c = rev[chunk[2] as usize] as u32;
                out.push((((b & 0xf) << 4) | (c >> 2)) as u8);
                if chunk.len() > 3 && chunk[3] != b'=' {
                    let d = rev[chunk[3] as usize] as u32;
                    out.push((((c & 0x3) << 6) | d) as u8);
                }
            }
        }
        out
    };
    let norm_bytes = decode_b64(&vm.final_mesh.norm_f32_b64);
    let smooth_cyl_verts = norm_bytes
        .chunks_exact(12)
        .filter(|c| {
            let ny = f32::from_le_bytes([c[4], c[5], c[6], c[7]]);
            let nz = f32::from_le_bytes([c[8], c[9], c[10], c[11]]);
            ny.abs() > 0.25 && nz.abs() > 0.25
        })
        .count();
    assert!(
        smooth_cyl_verts > 100,
        "Turn -> Mill revolved shaft must use smooth cylindrical normals (not blocky voxel cubes), got {smooth_cyl_verts} smooth radial vertices (tris={})",
        vm.final_mesh.tri_count
    );
    let tag_bytes = decode_b64(&vm.final_mesh.tag_u8_b64);
    let stock_tris = tag_bytes.iter().filter(|&&t| t == 0).count();
    let cut_tris = tag_bytes.iter().filter(|&&t| t != 0).count();
    assert!(
        stock_tris > 100 && cut_tris > 10,
        "Turn -> Mill smooth solid must preserve turned stock ({stock_tris}) and milled cut surfaces ({cut_tris})"
    );

    // 2. Deliberate diameter mismatch (Op 2 expects Ø46mm, Op 1 produced Ø38mm) MUST be caught
    let op2_wrong_od = build_op2_vmc_for_lathe(46.0);
    let mismatch_chain = compile_and_simulate_chain(&ChainRequest {
        stages: vec![
            ChainStageInput {
                id: Some("op1_turn".into()),
                title: Some("CNC Turning".into()),
                source: OP1_LATHE_SHAFT_SRC.to_string(),
                controller: Some("syntec_22ta".into()),
                program_number: Some(5001),
                optimize_tool_changes: Some(false),
                has_probe: None,
                pickup_mode: None,
                handoff: None,
            },
            ChainStageInput {
                id: Some("op2_mill".into()),
                title: Some("CNC Milling".into()),
                source: op2_wrong_od,
                controller: Some("mitsubishi_m80".into()),
                program_number: Some(1002),
                optimize_tool_changes: Some(false),
                has_probe: None,
                pickup_mode: None,
                handoff: Some(ChainHandoffOptions {
                    axis: Some("x".into()),
                    flip_axial: Some(false),
                    match_tolerance_mm: Some(0.35),
                    use_upstream_stock: Some(true),
                }),
            },
        ],
        resolution: Some("standard".into()),
    });
    assert!(!mismatch_chain.handoff_ok, "Mismatched stock must set handoff_ok = false");
    let bad_hc = mismatch_chain.stages[1]
        .handoff_check
        .as_ref()
        .expect("mismatch handoff_check");
    assert!(!bad_hc.matched);
    assert!(
        bad_hc.max_od_deviation_mm > 5.0,
        "Expected ~8mm OD deviation, got {:.2}mm",
        bad_hc.max_od_deviation_mm
    );
    assert!(!bad_hc.mismatches.is_empty());
    assert!(
        mismatch_chain.stages[1]
            .validation
            .diagnostics
            .iter()
            .any(|d| d.code == "CNC-CHAIN01"),
        "Expected CNC-CHAIN01 stock mismatch warning"
    );

    // 3. WASM JSON dispatcher test
    let req_bytes = serde_json::to_vec(&serde_json::json!({
        "resolution": "standard",
        "stages": [
            { "id": "turn", "title": "Stage 1: CNC Turning", "source": OP1_LATHE_SHAFT_SRC, "controller": "syntec_22ta" },
            { "id": "mill", "title": "Stage 2: CNC Milling", "source": build_op2_vmc_for_lathe(38.0), "controller": "mitsubishi_m80" }
        ]
    }))
    .unwrap();
    let resp_bytes = compile_chain_json(&req_bytes).expect("compile_chain_json must succeed");
    let resp_val: serde_json::Value = serde_json::from_slice(&resp_bytes).unwrap();
    assert_eq!(resp_val["ok"], true);
    assert_eq!(resp_val["handoff_ok"], true);
    assert_eq!(resp_val["stages"].as_array().unwrap().len(), 2);
}

#[test]
fn turn_to_mill_raw_toolpath_and_cyl_slot_keep_smooth_csg_mesh() {
    let decode_b64 = |s: &str| -> Vec<u8> {
        let mut out = Vec::new();
        let mut rev = [0u8; 256];
        for (i, &c) in b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/"
            .iter()
            .enumerate()
        {
            rev[c as usize] = i as u8;
        }
        let bytes: Vec<u8> = s.bytes().filter(|b| !b.is_ascii_whitespace()).collect();
        for chunk in bytes.chunks(4) {
            if chunk.len() < 2 {
                break;
            }
            let a = rev[chunk[0] as usize] as u32;
            let b = rev[chunk[1] as usize] as u32;
            out.push(((a << 2) | (b >> 4)) as u8);
            if chunk.len() > 2 && chunk[2] != b'=' {
                let c = rev[chunk[2] as usize] as u32;
                out.push((((b & 0xf) << 4) | (c >> 2)) as u8);
                if chunk.len() > 3 && chunk[3] != b'=' {
                    let d = rev[chunk[3] as usize] as u32;
                    out.push((((c & 0x3) << 6) | d) as u8);
                }
            }
        }
        out
    };

    let assert_smooth_cut_mesh = |label: &str, m: &clearnc::cad_csg3d::Mill5CadMesh| {
        let norm_bytes = decode_b64(&m.norm_f32_b64);
        let smooth_cyl_verts = norm_bytes
            .chunks_exact(12)
            .filter(|c| {
                let ny = f32::from_le_bytes([c[4], c[5], c[6], c[7]]);
                let nz = f32::from_le_bytes([c[8], c[9], c[10], c[11]]);
                ny.abs() > 0.25 && nz.abs() > 0.25
            })
            .count();
        assert!(
            smooth_cyl_verts > 100,
            "{label}: expected smooth cylindrical normals (not voxel fallback), got {smooth_cyl_verts} (tris={})",
            m.tri_count
        );
        let tag_bytes = decode_b64(&m.tag_u8_b64);
        let stock_tris = tag_bytes.iter().filter(|&&t| t == 0).count();
        let cut_tris = tag_bytes.iter().filter(|&&t| t != 0).count();
        assert!(
            stock_tris > 100 && cut_tris > 10,
            "{label}: expected both turned stock ({stock_tris}) and milled cut surfaces ({cut_tris})"
        );
    };

    // Case A: Raw toolpath / sampled surface keyway slots (no analytical cad_event emitted)
    let raw_mill_src = r#"clearnc v1
program "Op2_Shaft_Raw_Keyways" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6 Aluminum"
}

stock {
  size: (65mm, 38mm, 38mm)
}

tools {
  tool em6 { type: flat_end_mill, dia: 6mm, flutes: 4, flute_len: 18mm, reach: 30mm, center_cutting: true }
}

setup "Op 2 - Mill Keyways" (axis: +Z) {
  workholding {
    type: vise
    grip_z: 10mm
  }
  datum {
    x_zero: stock_center
    y_zero: stock_center
    z_zero: stock_top
  }
  safety {
    retract_z: 30mm
    clearance_z: 2mm
    cut_direction: climb
  }
  step "S1 - Mill 6mm keyway slot" {
    raw_toolpath {
      tool: em6
      z_top: 0mm
      z_bottom: -3.5mm
      speed: 3200 rpm
      feed: 400 mm/min
      coolant: flood
      moves: [
        rapid(x: -24mm, y: 0mm, z: 30mm),
        rapid(x: -24mm, y: 0mm, z: 2mm),
        linear(x: -24mm, y: 0mm, z: -1.5mm, f: 150),
        linear(x: -6mm, y: 0mm, z: -1.5mm, f: 400),
        linear(x: -6mm, y: 0mm, z: -3.5mm, f: 150),
        linear(x: -24mm, y: 0mm, z: -3.5mm, f: 400),
        rapid(x: -24mm, y: 0mm, z: 30mm)
      ]
    }
  }
  step "S2 - Mill 8mm keyway slot (2 parallel passes)" {
    raw_toolpath {
      tool: em6
      z_top: 0mm
      z_bottom: -4.0mm
      speed: 3200 rpm
      feed: 400 mm/min
      coolant: flood
      moves: [
        rapid(x: 4mm, y: -1mm, z: 30mm),
        rapid(x: 4mm, y: -1mm, z: 2mm),
        linear(x: 4mm, y: -1mm, z: -2.0mm, f: 150),
        linear(x: 24mm, y: -1mm, z: -2.0mm, f: 400),
        linear(x: 24mm, y: 1mm, z: -2.0mm, f: 400),
        linear(x: 4mm, y: 1mm, z: -2.0mm, f: 400),
        linear(x: 4mm, y: -1mm, z: -4.0mm, f: 150),
        linear(x: 24mm, y: -1mm, z: -4.0mm, f: 400),
        linear(x: 24mm, y: 1mm, z: -4.0mm, f: 400),
        linear(x: 4mm, y: 1mm, z: -4.0mm, f: 400),
        rapid(x: 4mm, y: 1mm, z: 30mm)
      ]
    }
  }
}
"#;

    let chain_raw = compile_and_simulate_chain(&ChainRequest {
        stages: vec![
            ChainStageInput {
                id: Some("op1_turn".into()),
                title: Some("CNC Turning".into()),
                source: OP1_LATHE_SHAFT_SRC.to_string(),
                controller: Some("syntec_22ta".into()),
                program_number: Some(5001),
                optimize_tool_changes: Some(false),
                has_probe: None,
                pickup_mode: None,
                handoff: None,
            },
            ChainStageInput {
                id: Some("op2_mill_raw".into()),
                title: Some("CNC Milling".into()),
                source: raw_mill_src.to_string(),
                controller: Some("mitsubishi_m80".into()),
                program_number: Some(1002),
                optimize_tool_changes: Some(false),
                has_probe: None,
                pickup_mode: None,
                handoff: Some(ChainHandoffOptions {
                    axis: Some("x".into()),
                    flip_axial: Some(false),
                    match_tolerance_mm: Some(0.35),
                    use_upstream_stock: Some(true),
                }),
            },
        ],
        resolution: Some("standard".into()),
    });
    assert!(chain_raw.ok, "raw_toolpath chain failed: {:?}", chain_raw.stages[1].validation);
    let vm_raw = chain_raw.stages[1]
        .simulation
        .as_ref()
        .unwrap()
        .setups[0]
        .mill
        .as_ref()
        .unwrap()
        .volumetric_mesh
        .as_ref()
        .expect("raw_toolpath volumetric_mesh");
    assert!(!vm_raw.step_meshes.is_empty(), "expected step_meshes for S1");
    assert_smooth_cut_mesh("raw_toolpath step 1", &vm_raw.step_meshes[0].mesh);
    assert_smooth_cut_mesh("raw_toolpath final", &vm_raw.final_mesh);

    // Case B: Native `slot` operation on cylindrical/spindle_axis_along_x stock
    let cyl_slot_src = r#"clearnc v1
program "Op2_Shaft_Cyl_Slot" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6 Aluminum"
}

profile expected_od (side: od) {
  start dia 0mm,  z 0mm
  line  dia 24mm, z 0mm
  line  dia 24mm, z -25mm
  line  dia 38mm, z -25mm
  line  dia 38mm, z -65mm
  line  dia 0mm,  z -65mm
}

stock {
  form: revolved
  axis: x
  orientation: spindle_axis_along_x
  profile: expected_od
  from_program: "Op1_Stepped_Shaft_Lathe"
}

tools {
  tool em6 { type: flat_end_mill, dia: 6mm, flutes: 4, flute_len: 18mm, reach: 30mm, center_cutting: true }
}

setup "Op 2 - Native Slot on Turned Shaft" (axis: +Z) {
  workholding {
    type: vise
    grip_z: 10mm
  }
  datum {
    x_zero: stock_center
    y_zero: stock_center
    z_zero: stock_top
  }
  safety {
    retract_z: 30mm
    clearance_z: 2mm
    cut_direction: climb
  }
  step "S1 - Mill 6mm keyway slot" {
    slot {
      tool: em6
      path: line from (-22mm, 0mm) to (-4mm, 0mm)
      width: 6mm
      z_top: 0mm
      z_bottom: -3.5mm
      step_down: 1.5mm
      speed: 3200 rpm
      feed: 400 mm/min
      coolant: flood
    }
  }
}
"#;

    let chain_slot = compile_and_simulate_chain(&ChainRequest {
        stages: vec![
            ChainStageInput {
                id: Some("op1_turn".into()),
                title: Some("CNC Turning".into()),
                source: OP1_LATHE_SHAFT_SRC.to_string(),
                controller: Some("syntec_22ta".into()),
                program_number: Some(5001),
                optimize_tool_changes: Some(false),
                has_probe: None,
                pickup_mode: None,
                handoff: None,
            },
            ChainStageInput {
                id: Some("op2_mill_slot".into()),
                title: Some("CNC Milling".into()),
                source: cyl_slot_src.to_string(),
                controller: Some("mitsubishi_m80".into()),
                program_number: Some(1003),
                optimize_tool_changes: Some(false),
                has_probe: None,
                pickup_mode: None,
                handoff: Some(ChainHandoffOptions {
                    axis: Some("x".into()),
                    flip_axial: Some(false),
                    match_tolerance_mm: Some(0.35),
                    use_upstream_stock: Some(true),
                }),
            },
        ],
        resolution: Some("standard".into()),
    });
    assert!(chain_slot.ok, "cyl_slot chain failed: {:?}", chain_slot.stages[1].validation);
    let m_slot = chain_slot.stages[1]
        .simulation
        .as_ref()
        .unwrap()
        .setups[0]
        .mill
        .as_ref()
        .unwrap();
    let cad_slot = m_slot.cad.as_ref().expect("cyl_slot cad model");
    assert!(
        cad_slot.events.iter().any(|e| matches!(e, clearnc::simulate::CadMillEvent::Pocket { .. })),
        "slot on cylindrical stock must emit Pocket CAD event (not FlatCut or None), got {:?}",
        cad_slot.events
    );
    let vm_slot = m_slot.volumetric_mesh.as_ref().expect("cyl_slot volumetric_mesh");
    assert_smooth_cut_mesh("cyl_slot final", &vm_slot.final_mesh);
}
