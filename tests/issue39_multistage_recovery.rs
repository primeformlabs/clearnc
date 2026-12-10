use clearnc::certify::{certify_program, CertifyExecOptions, CertifyRequest, GcodeOverride};
use clearnc::diagnostics::Severity;
use clearnc::motion::{CompileOptions, StageRecoveryOverride};
use clearnc::{
    compile_program_full, compile_program_with_config_and_pickup, CompiledGcode,
};

fn extract_setup1_gcode(gcode: &CompiledGcode) -> String {
    match gcode {
        CompiledGcode::Single(s) => s.clone(),
        CompiledGcode::Setups(map) => map
            .get("setup_1")
            .or_else(|| map.values().next())
            .cloned()
            .unwrap_or_default(),
    }
}

fn decode_heights_b64(b64: &str, scale: f64) -> Vec<f64> {
    const TABLE: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut lut = [255u8; 256];
    for (i, &c) in TABLE.iter().enumerate() {
        lut[c as usize] = i as u8;
    }
    let bytes: Vec<u8> = b64.bytes().filter(|b| !b.is_ascii_whitespace()).collect();
    let mut raw = Vec::with_capacity((bytes.len() * 3) / 4);
    let mut i = 0;
    while i + 3 < bytes.len() {
        let a = lut[bytes[i] as usize];
        let b = lut[bytes[i + 1] as usize];
        let c = if bytes[i + 2] == b'=' { 0 } else { lut[bytes[i + 2] as usize] };
        let d = if bytes[i + 3] == b'=' { 0 } else { lut[bytes[i + 3] as usize] };
        raw.push((a << 2) | (b >> 4));
        if bytes[i + 2] != b'=' {
            raw.push((b << 4) | (c >> 2));
        }
        if bytes[i + 3] != b'=' {
            raw.push((c << 6) | d);
        }
        i += 4;
    }
    raw.chunks_exact(2)
        .map(|ch| i16::from_le_bytes([ch[0], ch[1]]) as f64 * scale)
        .collect()
}

#[test]
fn stage_z_skip_already_at_z_and_thicker_stage1b_end_to_end_certified() {
    let src = r#"
clearnc v1

program "Issue39_Hero_Recovery" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6"
}

stock {
  form: block
  size: (300mm, 100mm, 22mm)
}

tools {
  tool facemill_50 { pocket: 1, type: face_mill,   dia: 50mm, flutes: 5, reach: 45mm, holder_dia: 50mm, material: carbide }
  tool em_10       { pocket: 2, type: flat_end_mill, dia: 10mm, flutes: 3, reach: 35mm, holder_dia: 25mm, material: carbide }
  tool drill_8     { pocket: 3, type: twist_drill,  dia: 8mm,  flutes: 2, reach: 45mm, holder_dia: 20mm, material: carbide }
}

contour center_pkt { rect center: (0mm, 0mm), size: (60mm, 30mm), corner_rad: 6mm }

setup "Op 1" (axis: +Z) {
  workholding {
    type: strap_clamps
    clamp_clearance: 3mm
    blend_overlap: 4mm
    stages: [
      stage(name: "1A", keep_out: [
        clamp(name: "end_c", edge: "+x", width: 30mm, bite: 25mm, overhang: 30mm, z_top: 15mm, mirror: [x])
      ]),
      stage(name: "1B", keep_out: [
        clamp(name: "mid_c", edge: "+y", at: 40mm, width: 30mm, bite: 16mm, overhang: 30mm, z_top: 15mm, mirror: [x, y])
      ])
    ]
  }
  datum { work_offset: "G54", z_zero: stock_top }
  safety { retract_z: 35mm, clearance_z: 2mm, cut_direction: climb }

  step "Face Top (Stage 1A already faced, Stage 1B thicker)" {
    face_mill {
      tool: facemill_50
      from_z: 0mm
      to_z: -1.5mm
      step_down: 0.5mm
      step_over: 65%
      stage_z: [
        stage(name: "1A", skip: true, already_at_z: -1.5mm),
        stage(name: "1B", from_z: 0.3mm, to_z: -1.5mm)
      ]
      speed: 4000 rpm
      feed: 1600 mm/min
      coolant: flood
    }
  }

  step "Center Pocket on pre-faced Stage 1A surface" {
    pocket {
      tool: em_10
      boundary: center_pkt
      z_top: -1.5mm
      z_bottom: -7.5mm
      step_down: 2.0mm
      step_over: 45%
      speed: 8000 rpm
      feed: 1200 mm/min
      coolant: flood
    }
  }

  step "Holes across Stage 1A and Stage 1B" {
    drill {
      tool: drill_8
      at: [(0mm, 28mm), (-135mm, 0mm), (135mm, 0mm)]
      z_top: -1.5mm
      depth: 10mm
      peck: 4mm
      speed: 3500 rpm
      feed: 350 mm/min
      coolant: flood
    }
  }
}
"#;

    let res = compile_program_full(src, Some("mitsubishi_m80"), None, Some(3901), None, None);
    assert!(res.ok, "Compile failed: {:?}", res.validation.diagnostics);

    // 1. No false CNC-M17 errors; info diagnostic recorded for skipped Stage 1A facing
    let m17_errs: Vec<_> = res
        .validation
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Error && d.code == "CNC-M17")
        .collect();
    assert!(m17_errs.is_empty(), "Expected 0 CNC-M17 errors, got: {m17_errs:?}");
    let skip_info = res
        .validation
        .diagnostics
        .iter()
        .any(|d| d.severity == Severity::Info && d.rule == "multistage_face_stage_skipped");
    assert!(skip_info, "Expected informational note for skipped Stage 1A facing");

    // 2. Stage 1A must have ZERO face_mill tool changes/moves; Stage 1B must run facemill_50 (T01)
    let nc = extract_setup1_gcode(res.gcode.as_ref().unwrap());
    let swap_pos = nc.find("M00 (CLAMP SWAP").expect("Expected M00 clamp swap between 1A and 1B");
    let stage1a_nc = &nc[..swap_pos];
    let stage1b_nc = &nc[swap_pos..];
    assert!(
        !stage1a_nc.contains("T01 M06") && !stage1a_nc.contains("T1 M06"),
        "Stage 1A must NOT load facemill_50 when facing is skipped! Stage 1A NC:\n{stage1a_nc}"
    );
    assert!(
        stage1b_nc.contains("T01 M06") || stage1b_nc.contains("T1 M06"),
        "Stage 1B must run facemill_50! Stage 1B NC:\n{stage1b_nc}"
    );

    // 3. Voxel simulator: 0 collisions (no phantom Z=0 crashes in Stage 1A!) and non-uniform initial heightfield
    let sim = res.simulation.as_ref().expect("simulation present");
    assert!(
        sim.ok && sim.collision_count == 0,
        "Expected 0 voxel collisions, got: {:?}",
        sim.collisions
    );
    let mill = sim.setups[0].mill.as_ref().expect("mill sim data");
    let init_h = decode_heights_b64(&mill.initial_z_b64, mill.height_scale);
    // Center cell (0, 0) is Stage 1A -> pre-machined at -1.5mm
    let center_idx = (mill.ny / 2) * mill.nx + (mill.nx / 2);
    assert!(
        (init_h[center_idx] - (-1.5)).abs() <= 0.05,
        "Stage 1A center voxel should start at -1.5mm, got {:.2}mm",
        init_h[center_idx]
    );
    // Left end cell (-145, 0) is under Stage 1A end clamp -> Stage 1B thicker stock at +0.3mm
    let left_idx = (mill.ny / 2) * mill.nx + 1;
    assert!(
        (init_h[left_idx] - 0.3).abs() <= 0.05,
        "Stage 1B end voxel should start at +0.3mm, got {:.2}mm",
        init_h[left_idx]
    );

    // 4. Elevated clearance plane >= 0.3 + 2.0 = 2.3mm in Stage 1A lateral links
    assert!(
        nc.contains("Z2.3") || nc.contains("Z35."),
        "Expected elevated clearance Z2.3 (0.3 + 2.0) or retract Z35 in NC"
    );

    // 5. Formal Safety Gate Certifier MUST PASS!
    let cert = certify_program(
        &CertifyRequest {
            source: src.to_string(),
            controller: Some("mitsubishi_m80".into()),
            tooling_map: None,
            tool_offsets: None,
            program_number: Some(3901),
            optimize_tool_changes: None,
            resolution: None,
            mill3_post: None,
            lathe_post: None,
            has_probe: None,
            pickup_mode: None,
            gcode_override: None,
        },
        &CertifyExecOptions {
            force_wasm_engine: true,
            ..Default::default()
        },
    );
    assert!(
        cert.ok,
        "Expected Safety Gate Certified for Issue #39 hero scenario, got failures: {:?}",
        cert.failures
    );

    // 6. Negative formal certifier proofs:
    // (a) Lateral rapid at Z2.0 (clear of clamps, but below elevated 0.3 + 2.0 = 2.3mm) MUST be rejected!
    let bad_lateral = concat!(
        "%\nO3902\nG90 G17 G40 G49 G80 G21\n",
        "G91 G28 Z0.\nG90\nT02 M06\nS8000 M03\n",
        "G54 G00 X0. Y0.\nG43 H02 Z35.\n",
        "G00 Z2.0\n",
        "G00 X40. Y0.\n",
        "G00 Z35.\nM05\nG91 G28 Z0.\nG90\nM30\n%\n"
    );
    let cert_bad_lat = certify_program(
        &CertifyRequest {
            source: src.to_string(),
            controller: Some("mitsubishi_m80".into()),
            tooling_map: None,
            tool_offsets: None,
            program_number: Some(3902),
            optimize_tool_changes: None,
            resolution: None,
            mill3_post: None,
            lathe_post: None,
            has_probe: None,
            pickup_mode: None,
            gcode_override: Some(GcodeOverride::Single(bad_lateral.into())),
        },
        &CertifyExecOptions {
            force_wasm_engine: true,
            ..Default::default()
        },
    );
    assert!(
        !cert_bad_lat.ok
            && cert_bad_lat
                .failures
                .iter()
                .any(|f| f.code == "RAPID_LATERAL_BELOW_CLEARANCE"),
        "Lateral rapid at Z2.0 over +0.3mm Stage 1B stock must fail RAPID_LATERAL_BELOW_CLEARANCE: {:?}",
        cert_bad_lat.failures
    );

    // (b) Rapid plunge over uncut Stage 1B (+0.3mm, after clamp swap so clamps are clear) down to Z+0.2mm MUST be rejected!
    let bad_plunge_1b = concat!(
        "%\nO3903\nG90 G17 G40 G49 G80 G21\n",
        "G91 G28 Z0.\nG90\n",
        "M00 (CLAMP SWAP -> 1B)\n",
        "T02 M06\nS8000 M03\n",
        "G54 G00 X-138. Y0.\nG43 H02 Z35.\n",
        "G00 Z0.2\n",
        "G00 Z35.\nM05\nG91 G28 Z0.\nG90\nM30\n%\n"
    );
    let cert_bad_plunge = certify_program(
        &CertifyRequest {
            source: src.to_string(),
            controller: Some("mitsubishi_m80".into()),
            tooling_map: None,
            tool_offsets: None,
            program_number: Some(3903),
            optimize_tool_changes: None,
            resolution: None,
            mill3_post: None,
            lathe_post: None,
            has_probe: None,
            pickup_mode: None,
            gcode_override: Some(GcodeOverride::Single(bad_plunge_1b.into())),
        },
        &CertifyExecOptions {
            force_wasm_engine: true,
            ..Default::default()
        },
    );
    assert!(
        !cert_bad_plunge.ok
            && cert_bad_plunge
                .failures
                .iter()
                .any(|f| f.code == "RAPID_PLUNGE_INTO_UNCUT_STOCK"),
        "Rapid plunge to Z+0.2 over uncut +0.3mm Stage 1B stock must fail RAPID_PLUNGE_INTO_UNCUT_STOCK: {:?}",
        cert_bad_plunge.failures
    );
}

#[test]
fn stage_z_from_z_equals_to_z_cleanly_skipped_no_empty_bucket() {
    let src = r#"
clearnc v1

program "Issue39_FromEqualsTo" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6"
}

stock {
  form: block
  size: (300mm, 100mm, 22mm)
}

tools {
  tool face50  { pocket: 1, type: face_mill,   dia: 50mm, flutes: 5, reach: 45mm, holder_dia: 50mm, material: carbide }
  tool drill_8 { pocket: 2, type: twist_drill, dia: 8mm,  flutes: 2, reach: 45mm, holder_dia: 20mm, material: carbide }
}

setup "Op 1" (axis: +Z) {
  workholding {
    type: strap_clamps
    clamp_clearance: 3mm
    blend_overlap: 4mm
    stages: [
      stage(name: "1A", keep_out: [
        clamp(name: "end_c", edge: "+x", width: 30mm, bite: 25mm, overhang: 30mm, z_top: 15mm, mirror: [x])
      ]),
      stage(name: "1B", keep_out: [
        clamp(name: "mid_c", edge: "+y", at: 40mm, width: 30mm, bite: 16mm, overhang: 30mm, z_top: 15mm, mirror: [x, y])
      ])
    ]
  }
  datum { work_offset: "G54", z_zero: stock_top }
  safety { retract_z: 35mm, clearance_z: 2mm, cut_direction: climb }

  step "Face Top (1A from_z == to_z)" {
    face_mill {
      tool: face50
      from_z: 0mm
      to_z: -1.5mm
      step_down: 0.5mm
      step_over: 65%
      stage_z: [
        stage(name: "1A", from_z: -1.5mm, to_z: -1.5mm),
        stage(name: "1B", from_z: 0mm, to_z: -1.5mm)
      ]
      speed: 4000 rpm
      feed: 1600 mm/min
      coolant: flood
    }
  }

  step "Drill holes" {
    drill {
      tool: drill_8
      at: [(0mm, 0mm), (-135mm, 0mm)]
      z_top: -1.5mm
      depth: 10mm
      peck: 4mm
      speed: 3500 rpm
      feed: 350 mm/min
      coolant: flood
    }
  }
}
"#;

    let res = compile_program_full(src, Some("mitsubishi_m80"), None, Some(3904), None, None);
    assert!(res.ok, "Compile failed: {:?}", res.validation.diagnostics);
    let nc = extract_setup1_gcode(res.gcode.as_ref().unwrap());
    let swap_pos = nc.find("M00 (CLAMP SWAP").expect("Expected M00 clamp swap");
    let stage1a_nc = &nc[..swap_pos];
    let stage1b_nc = &nc[swap_pos..];
    assert!(
        !stage1a_nc.contains("T01 M06") && !stage1a_nc.contains("T1 M06"),
        "Stage 1A with from_z == to_z must NOT emit facemill tool change! NC:\n{stage1a_nc}"
    );
    assert!(
        stage1b_nc.contains("T01 M06") || stage1b_nc.contains("T1 M06"),
        "Stage 1B must run facemill! NC:\n{stage1b_nc}"
    );
    let sim = res.simulation.as_ref().unwrap();
    assert!(sim.ok && sim.collision_count == 0, "Collisions: {:?}", sim.collisions);

    let cert = certify_program(
        &CertifyRequest {
            source: src.to_string(),
            controller: Some("mitsubishi_m80".into()),
            tooling_map: None,
            tool_offsets: None,
            program_number: Some(3904),
            optimize_tool_changes: None,
            resolution: None,
            mill3_post: None,
            lathe_post: None,
            has_probe: None,
            pickup_mode: None,
            gcode_override: None,
        },
        &CertifyExecOptions {
            force_wasm_engine: true,
            ..Default::default()
        },
    );
    assert!(cert.ok, "Certifier failed: {:?}", cert.failures);
}

#[test]
fn all_ops_in_stage1a_skipped_omits_empty_stage_and_m00_swap() {
    let src = r#"
clearnc v1

program "Issue39_EmptyStageSkipped" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6"
}

stock {
  form: block
  size: (300mm, 100mm, 22mm)
}

tools {
  tool face50  { pocket: 1, type: face_mill,   dia: 50mm, flutes: 5, reach: 45mm, holder_dia: 50mm, material: carbide }
  tool drill_8 { pocket: 2, type: twist_drill, dia: 8mm,  flutes: 2, reach: 45mm, holder_dia: 20mm, material: carbide }
}

setup "Op 1" (axis: +Z) {
  workholding {
    type: strap_clamps
    clamp_clearance: 3mm
    blend_overlap: 4mm
    stages: [
      stage(name: "1A", keep_out: [
        clamp(name: "end_c", edge: "+x", width: 30mm, bite: 25mm, overhang: 30mm, z_top: 15mm, mirror: [x])
      ]),
      stage(name: "1B", keep_out: [
        clamp(name: "mid_c", edge: "+y", at: 40mm, width: 30mm, bite: 16mm, overhang: 30mm, z_top: 15mm, mirror: [x, y])
      ])
    ]
  }
  datum { work_offset: "G54", z_zero: stock_top }
  safety { retract_z: 35mm, clearance_z: 2mm, cut_direction: climb }

  step "Face Stage 1B only" {
    face_mill {
      tool: face50
      from_z: 0mm
      to_z: -1.5mm
      step_down: 0.5mm
      step_over: 65%
      stage_z: [
        stage(name: "1A", skip: true, already_at_z: -1.5mm),
        stage(name: "1B", from_z: 0.3mm, to_z: -1.5mm)
      ]
      speed: 4000 rpm
      feed: 1600 mm/min
      coolant: flood
    }
  }

  step "Drill Stage 1B only" (stages: ["1B"]) {
    drill {
      tool: drill_8
      at: [(-135mm, 0mm), (135mm, 0mm)]
      z_top: -1.5mm
      depth: 10mm
      peck: 4mm
      speed: 3500 rpm
      feed: 350 mm/min
      coolant: flood
    }
  }
}
"#;

    let res = compile_program_full(src, Some("mitsubishi_m80"), None, Some(3905), None, None);
    assert!(res.ok, "Compile failed: {:?}", res.validation.diagnostics);
    let nc = extract_setup1_gcode(res.gcode.as_ref().unwrap());
    assert!(
        !nc.contains("M00 (CLAMP SWAP"),
        "Empty Stage 1A must be omitted with ZERO M00 clamp swap! NC:\n{nc}"
    );
    let sim = res.simulation.as_ref().unwrap();
    assert!(sim.ok && sim.collision_count == 0, "Collisions: {:?}", sim.collisions);

    let cert = certify_program(
        &CertifyRequest {
            source: src.to_string(),
            controller: Some("mitsubishi_m80".into()),
            tooling_map: None,
            tool_offsets: None,
            program_number: Some(3905),
            optimize_tool_changes: None,
            resolution: None,
            mill3_post: None,
            lathe_post: None,
            has_probe: None,
            pickup_mode: None,
            gcode_override: None,
        },
        &CertifyExecOptions {
            force_wasm_engine: true,
            ..Default::default()
        },
    );
    assert!(cert.ok, "Certifier failed: {:?}", cert.failures);
}

#[test]
fn per_op_stages_and_skip_stages_on_pocket_profile_drill_slot_zero_false_m17() {
    let src = r#"
clearnc v1

program "Issue39_PerOpStageFilters" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6"
}

stock {
  form: block
  size: (300mm, 100mm, 22mm)
}

tools {
  tool em_10   { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, reach: 35mm, holder_dia: 25mm, material: carbide }
  tool drill_8 { pocket: 2, type: twist_drill,  dia: 8mm,  flutes: 2, reach: 45mm, holder_dia: 20mm, material: carbide }
}

contour outer_prof { rect center: (0mm, 0mm), size: (292mm, 92mm), corner_rad: 5mm }
contour pkt_center { rect center: (0mm, 0mm), size: (40mm, 24mm), corner_rad: 6mm }
contour slot_path  { rect center: (0mm, 0mm), size: (40mm, 10mm), corner_rad: 5mm }

setup "Op 1" (axis: +Z) {
  workholding {
    type: strap_clamps
    clamp_clearance: 3mm
    blend_overlap: 4mm
    stages: [
      stage(name: "1A", keep_out: [
        clamp(name: "end_c", edge: "+x", width: 30mm, bite: 25mm, overhang: 30mm, z_top: 15mm, mirror: [x])
      ]),
      stage(name: "1B", keep_out: [
        clamp(name: "mid_c", edge: "+y", at: 60mm, width: 30mm, bite: 16mm, overhang: 30mm, z_top: 15mm, mirror: [x, y])
      ])
    ]
  }
  datum { work_offset: "G54", z_zero: stock_top }
  safety { retract_z: 35mm, clearance_z: 2mm, cut_direction: climb }

  step "Outer profile Stage 1B only via skip_stages" {
    profile_outside {
      tool: em_10
      contour: outer_prof
      z_top: 0mm
      z_bottom: -6mm
      step_down: 3mm
      skip_stages: ["1A"]
      speed: 7000 rpm
      feed: 1100 mm/min
      coolant: flood
    }
  }

  step "Pocket pinned to Stage 1B via stages" {
    pocket {
      tool: em_10
      boundary: pkt_center
      z_top: 0mm
      z_bottom: -5mm
      step_down: 2.5mm
      step_over: 45%
      stages: ["1B"]
      speed: 7500 rpm
      feed: 1100 mm/min
      coolant: flood
    }
  }

  step "Slot in Stage 1A via stages" (stages: ["1A"]) {
    slot {
      tool: em_10
      contour: slot_path
      width: 10mm
      z_top: 0mm
      z_bottom: -4mm
      step_down: 2mm
      speed: 7500 rpm
      feed: 900 mm/min
      coolant: flood
    }
  }

  step "Drill holes with skip_stages" {
    drill {
      tool: drill_8
      at: [(0mm, 30mm), (-135mm, 0mm), (135mm, 0mm)]
      z_top: 0mm
      depth: 10mm
      peck: 4mm
      skip_stages: ["1A"]
      speed: 3500 rpm
      feed: 350 mm/min
      coolant: flood
    }
  }
}
"#;

    let res = compile_program_full(src, Some("mitsubishi_m80"), None, Some(3906), None, None);
    assert!(res.ok, "Compile failed: {:?}", res.validation.diagnostics);

    // 0 false CNC-M17 errors
    let m17_errs: Vec<_> = res
        .validation
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Error && d.code == "CNC-M17")
        .collect();
    assert!(m17_errs.is_empty(), "Expected 0 CNC-M17 errors, got: {m17_errs:?}");

    // Informational CNC-M17I diagnostics recorded
    let info_cnt = res
        .validation
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Info && d.code == "CNC-M17I")
        .count();
    assert!(info_cnt >= 3, "Expected CNC-M17I info notes for excluded stages, got {info_cnt}");

    // Stage 1A runs ONLY the slot (em_10); drill_8 (T02) must NOT run in Stage 1A!
    let nc = extract_setup1_gcode(res.gcode.as_ref().unwrap());
    let swap_pos = nc.find("M00 (CLAMP SWAP").expect("Expected M00 clamp swap");
    let stage1a_nc = &nc[..swap_pos];
    let stage1b_nc = &nc[swap_pos..];
    assert!(
        !stage1a_nc.contains("T02 M06") && !stage1a_nc.contains("T2 M06"),
        "drill with skip_stages: [\"1A\"] must NOT run in Stage 1A! NC:\n{stage1a_nc}"
    );
    assert!(
        stage1b_nc.contains("X-135.") && stage1b_nc.contains("X135."),
        "Stage 1B must drill the end holes!"
    );

    let sim = res.simulation.as_ref().unwrap();
    assert!(sim.ok && sim.collision_count == 0, "Collisions: {:?}", sim.collisions);

    let cert = certify_program(
        &CertifyRequest {
            source: src.to_string(),
            controller: Some("mitsubishi_m80".into()),
            tooling_map: None,
            tool_offsets: None,
            program_number: Some(3906),
            optimize_tool_changes: None,
            resolution: None,
            mill3_post: None,
            lathe_post: None,
            has_probe: None,
            pickup_mode: None,
            gcode_override: None,
        },
        &CertifyExecOptions {
            force_wasm_engine: true,
            ..Default::default()
        },
    );
    assert!(cert.ok, "Certifier failed: {:?}", cert.failures);
}

#[test]
fn different_target_to_z_across_stages_feeds_accurate_local_top_z() {
    let src = r#"
clearnc v1

program "Issue39_SteppedToZ" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6"
}

stock {
  form: block
  size: (300mm, 100mm, 22mm)
}

tools {
  tool face50  { pocket: 1, type: face_mill,   dia: 50mm, flutes: 5, reach: 45mm, holder_dia: 50mm, material: carbide }
  tool drill_8 { pocket: 2, type: twist_drill, dia: 8mm,  flutes: 2, reach: 45mm, holder_dia: 20mm, material: carbide }
}

setup "Op 1" (axis: +Z) {
  workholding {
    type: strap_clamps
    clamp_clearance: 3mm
    blend_overlap: 4mm
    stages: [
      stage(name: "Stage 1A", keep_out: [
        clamp(name: "end_c", edge: "+x", width: 30mm, bite: 25mm, overhang: 30mm, z_top: 15mm, mirror: [x])
      ]),
      stage(name: "Stage 1B", keep_out: [
        clamp(name: "mid_c", edge: "+y", at: 40mm, width: 30mm, bite: 16mm, overhang: 30mm, z_top: 15mm, mirror: [x, y])
      ])
    ]
  }
  datum { work_offset: "G54", z_zero: stock_top }
  safety { retract_z: 35mm, clearance_z: 2mm, cut_direction: climb }

  step "Stepped per-stage facing" {
    face_mill {
      tool: face50
      from_z: 0mm
      to_z: -1.0mm
      step_down: 0.5mm
      step_over: 65%
      stage_z: [
        stage(name: "Stage 1A", from_z: 0mm, to_z: -1.0mm),
        stage(name: "Stage 1B", from_z: 0mm, to_z: -2.0mm)
      ]
      speed: 4000 rpm
      feed: 1600 mm/min
      coolant: flood
    }
  }

  step "Drill holes using local stage finished top Z" {
    drill {
      tool: drill_8
      at: [(0mm, 0mm), (-135mm, 0mm)]
      depth: 8mm
      peck: 4mm
      speed: 3500 rpm
      feed: 350 mm/min
      coolant: flood
    }
  }
}
"#;

    let res = compile_program_full(src, Some("mitsubishi_m80"), None, Some(3907), None, None);
    assert!(res.ok, "Compile failed: {:?}", res.validation.diagnostics);
    let nc = extract_setup1_gcode(res.gcode.as_ref().unwrap());
    let swap_pos = nc.find("M00 (CLAMP SWAP").expect("Expected M00 clamp swap");
    let stage1a_nc = &nc[..swap_pos];
    let stage1b_nc = &nc[swap_pos..];

    // Stage 1A finished top is -1.0mm -> depth 8mm reaches Z-9.0
    assert!(
        stage1a_nc.contains("Z-9."),
        "Stage 1A hole (local top -1.0mm, depth 8mm) must drill to Z-9.! Stage 1A NC:\n{stage1a_nc}"
    );
    // Stage 1B finished top is -2.0mm -> depth 8mm reaches Z-10.0
    assert!(
        stage1b_nc.contains("Z-10."),
        "Stage 1B hole (local top -2.0mm, depth 8mm) must drill to Z-10.! Stage 1B NC:\n{stage1b_nc}"
    );

    let sim = res.simulation.as_ref().unwrap();
    assert!(sim.ok && sim.collision_count == 0, "Collisions: {:?}", sim.collisions);

    let cert = certify_program(
        &CertifyRequest {
            source: src.to_string(),
            controller: Some("mitsubishi_m80".into()),
            tooling_map: None,
            tool_offsets: None,
            program_number: Some(3907),
            optimize_tool_changes: None,
            resolution: None,
            mill3_post: None,
            lathe_post: None,
            has_probe: None,
            pickup_mode: None,
            gcode_override: None,
        },
        &CertifyExecOptions {
            force_wasm_engine: true,
            ..Default::default()
        },
    );
    assert!(cert.ok, "Certifier failed: {:?}", cert.failures);
}

#[test]
fn runtime_stage_recovery_overrides_skip_facing_and_already_at_z_certified() {
    let src = r#"
clearnc v1

program "Issue39_RuntimeRecovery" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6"
}

stock {
  form: block
  size: (300mm, 100mm, 22mm)
}

tools {
  tool face50  { pocket: 1, type: face_mill,   dia: 50mm, flutes: 5, reach: 45mm, holder_dia: 50mm, material: carbide }
  tool drill_8 { pocket: 2, type: twist_drill, dia: 8mm,  flutes: 2, reach: 45mm, holder_dia: 20mm, material: carbide }
}

setup "Op 1" (axis: +Z) {
  workholding {
    type: strap_clamps
    clamp_clearance: 3mm
    blend_overlap: 4mm
    stages: [
      stage(name: "Stage 1A", keep_out: [
        clamp(name: "end_c", edge: "+x", width: 30mm, bite: 25mm, overhang: 30mm, z_top: 15mm, mirror: [x])
      ]),
      stage(name: "Stage 1B", keep_out: [
        clamp(name: "mid_c", edge: "+y", at: 40mm, width: 30mm, bite: 16mm, overhang: 30mm, z_top: 15mm, mirror: [x, y])
      ])
    ]
  }
  datum { work_offset: "G54", z_zero: stock_top }
  safety { retract_z: 35mm, clearance_z: 2mm, cut_direction: climb }

  step "Face Top" {
    face_mill {
      tool: face50
      from_z: 0mm
      to_z: -1.5mm
      step_down: 0.5mm
      step_over: 65%
      speed: 4000 rpm
      feed: 1600 mm/min
      coolant: flood
    }
  }

  step "Drill Holes" {
    drill {
      tool: drill_8
      at: [(0mm, 0mm), (-135mm, 0mm)]
      z_top: -1.5mm
      depth: 10mm
      peck: 4mm
      speed: 3500 rpm
      feed: 350 mm/min
      coolant: flood
    }
  }
}
"#;

    let mut opts = CompileOptions {
        controller: Some("mitsubishi_m80".into()),
        program_number: Some(3908),
        ..Default::default()
    };
    opts.mill3_post.stage_overrides = vec![
        StageRecoveryOverride {
            stage: "Stage 1A".into(),
            skip_facing: true,
            skip_all_ops: false,
            already_at_z_mm: Some(-1.5),
            from_z_mm: None,
        },
        StageRecoveryOverride {
            stage: "Stage 1B".into(),
            skip_facing: false,
            skip_all_ops: false,
            already_at_z_mm: None,
            from_z_mm: Some(0.3),
        },
    ];

    let res = compile_program_with_config_and_pickup(src, &opts, None, None);
    assert!(res.ok, "Runtime recovery compile failed: {:?}", res.validation.diagnostics);
    let nc = extract_setup1_gcode(res.gcode.as_ref().unwrap());
    assert!(nc.contains("RECOVERY"), "Header should note RECOVERY override! NC:\n{nc}");
    let swap_pos = nc.find("M00 (CLAMP SWAP").expect("Expected M00 clamp swap");
    let stage1a_nc = &nc[..swap_pos];
    let stage1b_nc = &nc[swap_pos..];
    assert!(
        !stage1a_nc.contains("T01 M06") && !stage1a_nc.contains("T1 M06"),
        "Runtime skip_facing must omit facemill in Stage 1A!"
    );
    assert!(
        stage1b_nc.contains("T01 M06") || stage1b_nc.contains("T1 M06"),
        "Stage 1B must still run facemill!"
    );

    let sim = res.simulation.as_ref().unwrap();
    assert!(sim.ok && sim.collision_count == 0, "Collisions: {:?}", sim.collisions);

    let cert = certify_program(
        &CertifyRequest {
            source: src.to_string(),
            controller: Some("mitsubishi_m80".into()),
            tooling_map: None,
            tool_offsets: None,
            program_number: Some(3908),
            optimize_tool_changes: None,
            resolution: None,
            mill3_post: Some(opts.mill3_post),
            lathe_post: None,
            has_probe: None,
            pickup_mode: None,
            gcode_override: None,
        },
        &CertifyExecOptions {
            force_wasm_engine: true,
            ..Default::default()
        },
    );
    assert!(cert.ok, "Runtime recovery must formally certify: {:?}", cert.failures);
}

#[test]
fn real_impossible_clamping_still_emits_cnc_m17_even_with_skip_stages() {
    let src = r#"
clearnc v1

program "Issue39_RealM17StillCaught" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6"
}

stock {
  form: block
  size: (300mm, 100mm, 22mm)
}

tools {
  tool drill_8 { pocket: 1, type: twist_drill, dia: 8mm, flutes: 2, reach: 45mm, holder_dia: 20mm, material: carbide }
}

setup "Op 1" (axis: +Z) {
  workholding {
    type: strap_clamps
    clamp_clearance: 3mm
    allow_overlapping_stages: true
    stages: [
      stage(name: "1A", keep_out: [
        clamp(name: "c1", edge: "+x", width: 30mm, bite: 25mm, overhang: 30mm, z_top: 15mm, mirror: [x])
      ]),
      stage(name: "1B", keep_out: [
        clamp(name: "c2", edge: "+x", width: 30mm, bite: 25mm, overhang: 30mm, z_top: 15mm, mirror: [x])
      ])
    ]
  }
  datum { work_offset: "G54", z_zero: stock_top }
  safety { retract_z: 35mm, clearance_z: 2mm, cut_direction: climb }

  step "Hole blocked in EVERY stage" {
    drill {
      tool: drill_8
      at: [(-140mm, 0mm)]
      z_top: 0mm
      depth: 10mm
      skip_stages: ["1A"]
      speed: 3500 rpm
      feed: 350 mm/min
      coolant: flood
    }
  }
}
"#;

    let res = compile_program_full(src, Some("mitsubishi_m80"), None, Some(3909), None, None);
    assert!(!res.ok, "Hole blocked in ALL stages must still fail validation");
    assert!(
        res.validation
            .diagnostics
            .iter()
            .any(|d| d.severity == Severity::Error && d.code == "CNC-M17"),
        "Expected real CNC-M17 error when feature is blocked in ALL stages: {:?}",
        res.validation.diagnostics
    );
}
