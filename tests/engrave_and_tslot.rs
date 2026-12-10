//! Comprehensive integration tests for ClearNC v0.23.0 Track 4:
//! - Feature A: Single-Line Part-Number / Text Engraving (`engrave` op + `engraver` tool)
//! - Feature B: T-Slot / Undercut Tooling (`t_slot_cutter` / `keyseat_cutter` + `t_slot` op)

use clearnc::{
    certify_program, compile_program_full, validate_source, CertifyExecOptions, CertifyRequest,
    CompiledGcode, Severity,
};

fn extract_setup1(gcode: &Option<CompiledGcode>) -> String {
    match gcode.as_ref().expect("compiled gcode") {
        CompiledGcode::Setups(map) => map.get("setup_1").expect("setup_1 G-code").clone(),
        CompiledGcode::Single(s) => s.clone(),
    }
}

fn assert_certified(src: &str, controller: &str, gcode: &str) {
    let req: CertifyRequest = serde_json::from_value(serde_json::json!({
        "source": src,
        "controller": controller,
        "gcode_override": gcode,
        "program_number": 1001,
        "optimize_tool_changes": true
    }))
    .expect("valid CertifyRequest JSON");
    let report = certify_program(
        &req,
        &CertifyExecOptions {
            force_wasm_engine: true,
            ..Default::default()
        },
    );
    assert!(
        report.ok && report.status == "certified",
        "Formal certification failed for '{controller}' (status={}):\n{:#?}\nG-code:\n{gcode}",
        report.status,
        report.failures
    );
}

fn decode_b64_heights(b64: &str, height_scale: f64) -> Vec<f64> {
    const LUT: [i8; 128] = {
        let mut t = [-1i8; 128];
        let alpha = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
        let mut i = 0;
        while i < alpha.len() {
            t[alpha[i] as usize] = i as i8;
            i += 1;
        }
        t
    };
    let mut bytes = Vec::new();
    let mut buf: u32 = 0;
    let mut bits: u32 = 0;
    for &b in b64.as_bytes() {
        if b == b'=' || b >= 128 {
            continue;
        }
        let v = LUT[b as usize];
        if v < 0 {
            continue;
        }
        buf = (buf << 6) | (v as u32);
        bits += 6;
        if bits >= 8 {
            bits -= 8;
            bytes.push(((buf >> bits) & 0xFF) as u8);
        }
    }
    bytes
        .chunks_exact(2)
        .map(|c| i16::from_le_bytes([c[0], c[1]]) as f64 * height_scale)
        .collect()
}

fn assert_full_green(res: &clearnc::CompileResult, src: &str, label: &str) -> String {
    let errors: Vec<String> = res
        .validation
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Error)
        .map(|d| format!("{} [{}]: {}", d.code, d.rule, d.message))
        .collect();
    assert!(
        res.ok && errors.is_empty(),
        "{label}: expected 0 errors, got:\n{}",
        errors.join("\n")
    );
    let sim = res.simulation.as_ref().expect("simulation result");
    assert_eq!(
        sim.collision_count, 0,
        "{label}: expected 0 simulation collisions, got:\n{:#?}",
        sim.collisions
    );
    let gv = res
        .gcode_verification
        .as_ref()
        .expect("gcode verification result");
    assert!(
        gv.ok && gv.sim_collisions_total == 0 && gv.part_gouges_total == 0,
        "{label}: expected clean G-code verify (0 collisions, 0 gouges), got ok={} collisions={} gouges={} issues={:#?}",
        gv.ok,
        gv.sim_collisions_total,
        gv.part_gouges_total,
        gv.issues
    );
    let cmp = gv.compare.as_ref().expect("compare summary");
    assert!(
        cmp.matched,
        "{label}: expected compare.matched === true, got:\n{cmp:#?}"
    );
    let nc = extract_setup1(&res.gcode);
    assert_certified(src, "mitsubishi_m80", &nc);
    nc
}

// ============================================================================
// FEATURE A: SINGLE-LINE PART-NUMBER ENGRAVING TESTS
// ============================================================================

#[test]
fn engrave_centered_and_rotated_with_spot_drill_and_engraver_carves_clean_grooves_and_certifies() {
    let src = r#"clearnc v1
program "mocha_part_engrave" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
}
stock {
  form: block
  size: (120mm, 80mm, 20mm)
}
tools {
  tool engrave_v { pocket: 1, type: engraver, dia: 6mm, angle: 60deg, flutes: 2, flute_len: 12mm, reach: 28mm, shank_dia: 6mm, holder_dia: 32mm }
  tool spot_6    { pocket: 2, type: spot_drill, dia: 6mm, angle: 90deg, flutes: 2, flute_len: 14mm, reach: 30mm, shank_dia: 6mm, holder_dia: 32mm }
}
safety {
  retract_z: 25mm
  clearance_z: 2mm
  cut_direction: climb
}
setup "Op 1 Top Engraving" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -15mm }
  datum { work_offset: "G54", x_zero: center, y_zero: center, z_zero: top_of_part }

  step "Engrave Part Number Centered" {
    engrave {
      tool: engrave_v,
      text: "MOCHA-01 REV C",
      at: (0mm, 12mm),
      height: 6mm,
      depth: 0.25mm,
      z_face: 0mm,
      angle: 0deg,
      align: center,
      spacing: 1.0,
      speed: 6000 rpm,
      feed: 250 mm/min,
      coolant: mist
    }
  }

  step "Engrave Rotated Serial with Spot Drill" {
    engrave {
      tool: spot_6,
      text: "SN:2026/04+A",
      at: (0mm, -16mm),
      height: 5mm,
      depth: 0.20mm,
      z_face: 0mm,
      angle: 15deg,
      align: center,
      spacing: 1.05,
      speed: 6000 rpm,
      feed: 250 mm/min,
      coolant: mist
    }
  }
}
"#;

    let res = compile_program_full(
        src,
        Some("mitsubishi_m80"),
        None,
        Some(1001),
        Some(true),
        Some("high"),
    );
    let nc = assert_full_green(&res, src, "engrave_centered_and_rotated");

    // Verify clean engraving stroke G-code (plunge to Z-0.25 and Z-0.2, lift to Z2. between strokes)
    assert!(
        nc.contains("Z-0.25") && nc.contains("Z-0.2"),
        "Expected exact engraving depths Z-0.25 and Z-0.2 in G-code:\n{nc}"
    );
    assert!(
        nc.contains("G01") && nc.contains("G00"),
        "Expected G01 cutting strokes and G00 pen-lifts in G-code"
    );

    // Verify heightfield genuinely carved visible letter grooves across the text zone
    let sim = res.simulation.as_ref().unwrap();
    let mill = sim.setups[0].mill.as_ref().expect("mill heightfield");
    let heights = decode_b64_heights(&mill.final_z_b64, mill.height_scale);
    let carved_cells = heights.iter().filter(|&&z| z < -0.10 && z > -0.45).count();
    let untouched_top = heights.iter().filter(|&&z| z.abs() < 0.02).count();
    assert!(
        carved_cells >= 150,
        "Expected crisp engraved letter grooves (>= 150 carved heightfield cells), got {carved_cells}"
    );
    assert!(
        untouched_top > carved_cells,
        "Expected majority of top face to stay untouched around engraved text (untouched={untouched_top}, carved={carved_cells})"
    );
}

#[test]
fn engrave_honors_coords_origin_corner_g54_transform2d_and_multistage_clamps() {
    let src = r#"clearnc v1
program "engrave_datum_and_stages" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
}
coords {
  origin: bottom_left
  size: (140mm, 100mm)
}
stock {
  form: block
  size: (140mm, 100mm, 20mm)
}
tools {
  tool engrave_v { pocket: 1, type: engraver, dia: 6mm, angle: 60deg, flutes: 2, flute_len: 12mm, reach: 28mm, shank_dia: 6mm, holder_dia: 32mm }
}
safety {
  retract_z: 30mm
  clearance_z: 2mm
  cut_direction: climb
}
setup "Op 1 Corner G54 + Multi-Stage" (axis: +Z) {
  workholding {
    type: strap_clamps
    clamp_clearance: 4mm
    stages: [
      {
        name: "Stage 1 - Outer Clamps",
        clamps: [
          clamp("C1", from: (-78mm, -48mm), to: (-52mm, -28mm), z_top: 12mm),
          clamp("C2", from: (52mm, -48mm),  to: (78mm, -28mm),  z_top: 12mm)
        ]
      },
      {
        name: "Stage 2 - Rear Clamps",
        clamps: [
          clamp("C3", from: (-78mm, 28mm), to: (-52mm, 48mm), z_top: 12mm),
          clamp("C4", from: (52mm, 28mm),  to: (78mm, 48mm),  z_top: 12mm)
        ]
      }
    ]
  }
  datum { work_offset: "G54", corner: front_left, z_zero: top_of_part }

  step "Engrave Drawing Coordinates" {
    engrave {
      tool: engrave_v,
      text: "REV C",
      at: (70mm, 50mm),
      height: 6mm,
      depth: 0.25mm,
      z_face: 0mm,
      align: center,
      speed: 6000 rpm,
      feed: 250 mm/min,
      coolant: mist
    }
    apply rotate(angle: 90deg, around: (0mm, 0mm)) {
      engrave {
        tool: engrave_v,
        text: "A1",
        at: (70mm, 25mm),
        height: 5mm,
        depth: 0.25mm,
        z_face: 0mm,
        align: center,
        speed: 6000 rpm,
        feed: 250 mm/min,
        coolant: mist
      }
    }
  }
}
"#;

    let res = compile_program_full(
        src,
        Some("mitsubishi_m80"),
        None,
        Some(1001),
        Some(true),
        Some("standard"),
    );
    let nc = assert_full_green(&res, src, "engrave_coords_g54_multistage");

    // Front-left corner G54 shifts part center (0, 0) to X=+70mm, Y=+50mm
    let plan = res.motion_plan.as_ref().unwrap();
    let engrave_xs: Vec<f64> = plan.setups[0]
        .moves
        .iter()
        .filter(|m| m.op_kind == "engrave" && m.kind == "linear")
        .filter_map(|m| m.x)
        .collect();
    assert!(!engrave_xs.is_empty());
    assert!(
        engrave_xs.iter().all(|&x| x > 10.0 && x < 130.0),
        "Expected all front_left G54 engraved X coords inside [10, 130]mm, got min={:?} max={:?}\n{nc}",
        engrave_xs.iter().cloned().reduce(f64::min),
        engrave_xs.iter().cloned().reduce(f64::max)
    );
}

#[test]
fn engrave_validation_rejects_empty_text_and_warns_excessive_depth() {
    let empty_src = r#"clearnc v1
program "bad_engrave" { flavor: mill_3axis, units: metric, material: "6061-T6" }
stock { form: block, size: (100mm, 60mm, 20mm) }
tools { tool ev { pocket: 1, type: engraver, dia: 6mm, angle: 60deg, reach: 25mm } }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -15mm }
  datum { work_offset: "G54", x_zero: center, y_zero: center, z_zero: top_of_part }
  step "Bad" {
    engrave { tool: ev, text: "   ", at: (0mm, 0mm), height: 6mm, depth: 0.25mm, speed: 6000 rpm, feed: 250 mm/min }
  }
}
"#;
    let (rep, _) = validate_source(empty_src);
    assert!(
        rep.diagnostics
            .iter()
            .any(|d| d.severity == Severity::Error && d.rule == "engrave_empty_text"),
        "Expected engrave_empty_text error, got: {:#?}",
        rep.diagnostics
    );

    let deep_src = empty_src
        .replace(r#"text: "   ""#, r#"text: "DEEP""#)
        .replace("depth: 0.25mm", "depth: 2.2mm");
    let (rep_deep, _) = validate_source(&deep_src);
    assert!(
        rep_deep
            .diagnostics
            .iter()
            .any(|d| d.severity == Severity::Warning && d.rule == "engrave_unusually_deep"),
        "Expected engrave_unusually_deep warning for depth=2.2mm, got: {:#?}",
        rep_deep.diagnostics
    );
}

// ============================================================================
// FEATURE B: T-SLOT / UNDERCUT TOOLING TESTS
// ============================================================================

#[test]
fn t_slot_open_edge_after_pre_milled_neck_slot_certifies_and_carves_3d_undercut() {
    let src = r#"clearnc v1
program "fixture_plate_tslot_open_edge" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
}
stock {
  form: block
  size: (160mm, 100mm, 25mm)
}
tools {
  tool em_10    { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 22mm, reach: 32mm, shank_dia: 10mm, holder_dia: 36mm, center_cutting: true }
  tool tslot_18 { pocket: 2, type: t_slot_cutter, dia: 18mm, cut_width: 8mm, neck_dia: 10mm, reach: 32mm, flutes: 6, shank_dia: 12mm, holder_dia: 38mm }
}
contour throat_slot {
  slot from: (-80mm, 0mm), to: (80mm, 0mm), width: 11mm
}
safety {
  retract_z: 30mm
  clearance_z: 2mm
  cut_direction: climb
}
setup "Op 1 T-Slot" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -20mm }
  datum { work_offset: "G54", x_zero: center, y_zero: center, z_zero: top_of_part }

  step "Pre-Mill Upper Throat Slot" {
    slot {
      tool: em_10,
      contour: throat_slot,
      z_top: 0mm,
      z_bottom: -14mm,
      step_down: 3.5mm,
      speed: 5000 rpm,
      feed: 900 mm/min,
      coolant: flood
    }
  }

  step "Undercut Wide T-Slot Cavity" {
    t_slot {
      tool: tslot_18,
      from: (-80mm, 0mm),
      to: (80mm, 0mm),
      z_top: 0mm,
      z_bottom: -14mm,
      slot_width: 20mm,
      neck_width: 12.5mm,
      entry: open_edge,
      speed: 1200 rpm,
      feed: 180 mm/min,
      coolant: flood
    }
  }
}
"#;

    let res = compile_program_full(
        src,
        Some("mitsubishi_m80"),
        None,
        Some(1001),
        Some(true),
        Some("standard"),
    );
    let nc = assert_full_green(&res, src, "t_slot_open_edge");

    // Verify open-edge approach enters cleanly past X = -80mm - (9 + 3) = -92mm before descending to Z-14.
    assert!(
        nc.contains("X-92.") && nc.contains("Z-14."),
        "Expected open-edge approach at X-92. and T-slot floor at Z-14.:\n{nc}"
    );

    // Verify SimToolInfo exposes neck_dia_mm and cut_width_mm
    let sim = res.simulation.as_ref().unwrap();
    let tinfo = sim.setups[0].tools.get("tslot_18").expect("tslot_18 SimToolInfo");
    assert_eq!(tinfo.tool_type, "t_slot_cutter");
    assert_eq!(tinfo.dia_mm, Some(18.0));
    assert_eq!(tinfo.neck_dia_mm, Some(10.0));
    assert_eq!(tinfo.cut_width_mm, Some(8.0));

    // Verify true 3D volumetric undercut geometry:
    // - Upper overhang lip at (X=0, Y=8.0mm, Z=-2.0mm) is STILL SOLID metal!
    // - Lower wide T-cavity at (X=0, Y=8.0mm, Z=-10.0mm) is CARVED AIR!
    let vmesh = sim.setups[0]
        .mill
        .as_ref()
        .and_then(|m| m.volumetric_mesh.as_ref())
        .expect("3D volumetric mesh for T-slot undercut");
    let grid = vmesh.final_grid.as_ref().expect("final volumetric grid");
    assert!(
        grid.is_solid_at(0.0, 8.0, -2.0),
        "Expected overhanging upper T-slot lip at (0, 8, -2)mm to remain solid metal"
    );
    assert!(
        !grid.is_solid_at(0.0, 8.0, -10.0),
        "Expected wide lower T-slot cavity at (0, 8, -10)mm to be carved out"
    );
}

#[test]
fn t_slot_pre_bore_closed_end_with_keyseat_cutter_certifies() {
    let src = r#"clearnc v1
program "closed_end_tslot_pre_bore" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
}
stock {
  form: block
  size: (160mm, 100mm, 25mm)
}
tools {
  tool em_10     { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 22mm, reach: 32mm, shank_dia: 10mm, holder_dia: 36mm, center_cutting: true }
  tool keyseat_18 { pocket: 2, type: keyseat_cutter, dia: 18mm, thickness: 8mm, neck_dia: 10mm, reach: 32mm, flutes: 6, shank_dia: 12mm, holder_dia: 38mm }
}
contour throat_closed {
  slot from: (-40mm, 0mm), to: (40mm, 0mm), width: 11mm
}
safety {
  retract_z: 30mm
  clearance_z: 2mm
  cut_direction: climb
}
setup "Op 1 Closed T-Slot" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -20mm }
  datum { work_offset: "G54", x_zero: center, y_zero: center, z_zero: top_of_part }

  step "Pre-Bore Entry Hole" {
    circle_mill {
      tool: em_10,
      at: [(-40mm, 0mm)],
      dia: 20mm,
      z_top: 0mm,
      z_bottom: -14mm,
      step_down: 3.5mm,
      speed: 5000 rpm,
      feed: 850 mm/min,
      coolant: flood
    }
  }

  step "Pre-Mill Throat Slot" {
    slot {
      tool: em_10,
      contour: throat_closed,
      z_top: 0mm,
      z_bottom: -14mm,
      step_down: 3.5mm,
      speed: 5000 rpm,
      feed: 900 mm/min,
      coolant: flood
    }
  }

  step "Sweep Closed T-Slot from Pre-Bore" {
    t_slot {
      tool: keyseat_18,
      from: (-40mm, 0mm),
      to: (40mm, 0mm),
      z_top: 0mm,
      z_bottom: -14mm,
      slot_width: 18mm,
      neck_width: 11mm,
      entry: pre_bore,
      entry_at: (-40mm, 0mm),
      speed: 1200 rpm,
      feed: 180 mm/min,
      coolant: flood
    }
  }
}
"#;

    let res = compile_program_full(
        src,
        Some("mitsubishi_m80"),
        None,
        Some(1001),
        Some(true),
        Some("standard"),
    );
    let nc = assert_full_green(&res, src, "t_slot_pre_bore_closed_end");

    // Verify tool enters at pre-bore (-40, 0), sweeps to (+40, 0), and returns to (-40, 0) before lifting
    assert!(
        nc.contains("X-40.") && nc.contains("X40.") && nc.contains("Z-14."),
        "Expected pre-bore entry at X-40., sweep to X40., at Z-14.:\n{nc}"
    );
    let sim = res.simulation.as_ref().unwrap();
    let tinfo = sim.setups[0].tools.get("keyseat_18").expect("keyseat_18 SimToolInfo");
    assert_eq!(tinfo.neck_dia_mm, Some(10.0));
    assert_eq!(tinfo.cut_width_mm, Some(8.0));
}

#[test]
fn t_slot_negative_safety_rejects_neck_interference_and_solid_stock_vertical_plunge() {
    // 1. Reject neck_width < neck_dia + 0.2mm
    let neck_rub_src = r#"clearnc v1
program "tslot_neck_rub" { flavor: mill_3axis, units: metric, material: "6061-T6" }
stock { form: block, size: (160mm, 100mm, 25mm) }
tools {
  tool tslot_18 { pocket: 1, type: t_slot_cutter, dia: 18mm, cut_width: 8mm, neck_dia: 10mm, reach: 32mm, flutes: 6 }
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -20mm }
  datum { work_offset: "G54", x_zero: center, y_zero: center, z_zero: top_of_part }
  step "Bad Neck" {
    t_slot {
      tool: tslot_18,
      from: (-80mm, 0mm),
      to: (80mm, 0mm),
      z_top: 0mm,
      z_bottom: -14mm,
      slot_width: 18mm,
      neck_width: 9.5mm,
      entry: open_edge,
      speed: 1200 rpm,
      feed: 180 mm/min
    }
  }
}
"#;
    let (rep_neck, _) = validate_source(neck_rub_src);
    assert!(
        rep_neck
            .diagnostics
            .iter()
            .any(|d| d.severity == Severity::Error && d.rule == "tslot_neck_interference"),
        "Expected tslot_neck_interference error when neck_width (9.5mm) < neck_dia (10mm), got: {:#?}",
        rep_neck.diagnostics
    );

    // 2. Reject solid-stock vertical plunge (`entry: plunge`)
    let plunge_src = neck_rub_src
        .replace("neck_width: 9.5mm", "neck_width: 11mm")
        .replace("entry: open_edge", "entry: plunge");
    let (rep_plunge, _) = validate_source(&plunge_src);
    assert!(
        rep_plunge
            .diagnostics
            .iter()
            .any(|d| d.severity == Severity::Error && d.rule == "tslot_vertical_plunge_forbidden"),
        "Expected tslot_vertical_plunge_forbidden error for entry: plunge, got: {:#?}",
        rep_plunge.diagnostics
    );

    // 3. Reject `entry: open_edge` when both ends are buried inside solid stock (would plunge into metal!)
    let buried_open_edge_src = neck_rub_src
        .replace("neck_width: 9.5mm", "neck_width: 11mm")
        .replace("from: (-80mm, 0mm)", "from: (-40mm, 0mm)")
        .replace("to: (80mm, 0mm)", "to: (40mm, 0mm)");
    let (rep_buried, _) = validate_source(&buried_open_edge_src);
    assert!(
        rep_buried
            .diagnostics
            .iter()
            .any(|d| d.severity == Severity::Error && d.rule == "tslot_open_edge_inside_stock"),
        "Expected tslot_open_edge_inside_stock error for buried open_edge slot, got: {:#?}",
        rep_buried.diagnostics
    );

    // 4. Reject `entry: pre_bore` with undersized pre-bore hole (< tool.dia + 0.5mm)
    let small_bore_src = buried_open_edge_src.replace(
        "entry: open_edge",
        "entry: pre_bore, entry_at: (-40mm, 0mm), entry_dia: 17.5mm",
    );
    let (rep_bore, _) = validate_source(&small_bore_src);
    assert!(
        rep_bore
            .diagnostics
            .iter()
            .any(|d| d.severity == Severity::Error && d.rule == "tslot_pre_bore_too_small"),
        "Expected tslot_pre_bore_too_small error for 17.5mm bore with 18mm cutter, got: {:#?}",
        rep_bore.diagnostics
    );

    // 5. Reject tool with neck_dia >= dia
    let bad_tool_src = neck_rub_src
        .replace("neck_dia: 10mm", "neck_dia: 19mm")
        .replace("neck_width: 9.5mm", "neck_width: 20mm");
    let (rep_tool, _) = validate_source(&bad_tool_src);
    assert!(
        rep_tool
            .diagnostics
            .iter()
            .any(|d| d.severity == Severity::Error && d.rule == "invalid_tslot_cutter_geometry"),
        "Expected invalid_tslot_cutter_geometry error when neck_dia >= dia, got: {:#?}",
        rep_tool.diagnostics
    );
}

#[test]
fn t_slot_center_length_angle_and_recessed_floor_engrave_certify() {
    let src = r#"clearnc v1
program "rotated_tslot_and_pocket_engrave" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
}
stock {
  form: block
  size: (120mm, 100mm, 25mm)
}
tools {
  tool em_10     { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 22mm, reach: 32mm, shank_dia: 10mm, holder_dia: 36mm, center_cutting: true }
  tool tslot_16  { pocket: 2, type: t_slot_cutter, dia: 16mm, cut_width: 6mm, neck_dia: 8mm, reach: 30mm, flutes: 6, shank_dia: 10mm, holder_dia: 36mm }
  tool ball_2    { pocket: 3, type: ball_end_mill, dia: 2mm, flutes: 2, flute_len: 8mm, reach: 20mm, shank_dia: 6mm, holder_dia: 32mm }
}
contour y_throat {
  slot from: (-30mm, -50mm), to: (-30mm, 50mm), width: 10mm
}
contour label_pocket {
  rect center: (25mm, 0mm), size: (46mm, 26mm), corner_rad: 5mm
}
safety {
  retract_z: 30mm
  clearance_z: 2mm
  cut_direction: climb
}
setup "Op 1 Combined" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -20mm }
  datum { work_offset: "G54", x_zero: center, y_zero: center, z_zero: top_of_part }

  step "Pre-Mill Y Throat & Label Pocket" {
    slot {
      tool: em_10,
      contour: y_throat,
      z_top: 0mm,
      z_bottom: -12mm,
      step_down: 4mm,
      speed: 5000 rpm,
      feed: 900 mm/min,
      coolant: flood
    }
    pocket {
      tool: em_10,
      boundary: label_pocket,
      z_top: 0mm,
      z_bottom: -3mm,
      step_down: 3mm,
      step_over: 45%,
      speed: 5000 rpm,
      feed: 900 mm/min,
      coolant: flood
    }
  }

  step "Rotated 90deg T-Slot via center+length+angle" {
    t_slot {
      tool: tslot_16,
      center: (-30mm, 0mm),
      length: 100mm,
      angle: 90deg,
      z_top: 0mm,
      z_bottom: -12mm,
      slot_width: 16mm,
      neck_width: 10mm,
      entry: open_edge,
      speed: 1400 rpm,
      feed: 200 mm/min,
      coolant: flood
    }
  }

  step "Engrave on Recessed Pocket Floor" {
    engrave {
      tool: ball_2,
      text: "ID#09",
      at: (25mm, 0mm),
      height: 5mm,
      depth: 0.25mm,
      z_face: -3mm,
      align: center,
      speed: 8000 rpm,
      feed: 250 mm/min,
      coolant: mist
    }
  }
}
"#;

    let res = compile_program_full(
        src,
        Some("mitsubishi_m80"),
        None,
        Some(1001),
        Some(true),
        Some("standard"),
    );
    let nc = assert_full_green(&res, src, "t_slot_center_length_angle_and_recessed_engrave");
    assert!(
        nc.contains("Z-3.25") && nc.contains("Y-61.") && nc.contains("Y61."),
        "Expected recessed engraving Z-3.25 and 90deg open-edge Y-61..Y61 approach:\n{nc}"
    );
}

