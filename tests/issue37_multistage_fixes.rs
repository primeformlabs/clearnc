use clearnc::motion::CompileOptions;
use clearnc::workholding_stages::{
    compute_face_mill_pass_layout, extract_stage_config, plan_face_mill_stages,
};
use clearnc::{
    certify_program, compile_program_full, compile_program_with_config_and_pickup,
    validate_source, CertifyExecOptions, CertifyRequest, CompiledGcode, Severity,
};

fn extract_setup1_gcode(gcode: &CompiledGcode) -> &str {
    match gcode {
        CompiledGcode::Setups(map) => map.get("setup_1").map(String::as_str).unwrap_or(""),
        CompiledGcode::Single(s) => s.as_str(),
    }
}

#[test]
fn bug1_adaptive_open_edge_micro_lift_never_plows_uncut_stock() {
    let src = r#"
clearnc v1

program "Issue37_Bug1_Adaptive_MicroLift" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}

stock {
  form: block
  size: (120mm, 80mm, 20mm)
}

tools {
  tool em12 { pocket: 1, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 30mm, reach: 45mm, center_cutting: true, material: coated_carbide }
}

contour open_slot { rect center: (-20mm, 0mm), size: (80mm, 50mm) }
contour boss      { rect center: (-10mm, 0mm), size: (20mm, 16mm) }

setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -15mm }
  datum { work_offset: "G54", z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }

  step "Open-edge adaptive roughing" {
    pocket {
      tool: em12
      boundary: open_slot
      islands: [boss]
      open_sides: [left]
      strategy: adaptive
      z_top: 0mm
      z_bottom: -6mm
      step_down: 6mm
      step_over: 25%
      micro_lift: 0.2mm
      speed: 3500 rpm
      feed: 600 mm/min
      coolant: flood
    }
  }
}
"#;

    let res = compile_program_full(src, Some("mitsubishi_m80"), None, Some(3701), None, Some("high"));
    assert!(
        res.ok,
        "Expected adaptive open pocket to compile cleanly: {:?}",
        res.validation.diagnostics
    );
    let sim = res.simulation.as_ref().expect("simulation must exist");
    assert!(
        sim.collisions.is_empty(),
        "Adaptive open-edge micro_lift must not crash/plow through uncut stock: {:#?}",
        sim.collisions
    );

    let cert = certify_program(
        &CertifyRequest {
            source: src.to_string(),
            controller: Some("mitsubishi_m80".into()),
            tooling_map: None,
            tool_offsets: None,
            program_number: Some(3701),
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
    assert!(cert.ok, "Expected formal certifier PASS, got: {:?}", cert.failures);
}

#[test]
fn bug3_multistage_face_mill_one_way_pass1_engagement_and_exact_seam() {
    let src = r#"
clearnc v1

program "Issue37_Bug3_FaceMill" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}

stock {
  form: block
  size: (625mm, 120mm, 20mm)
}

tools {
  tool face63 { pocket: 1, type: face_mill, dia: 63mm, flutes: 5, lead_chamfer: 1.0mm, reach: 50mm, holder_dia: 63mm, material: indexable_carbide }
}

setup "Op 1" (axis: +Z) {
  workholding {
    type: strap_clamps
    clamp_clearance: 3mm
    blend_overlap: 4mm
    stages: [
      stage(name: "Stage 1A", keep_out: [
        clamp(name: "end_clamp", edge: "+x", width: 44mm, bite: 35mm, overhang: 40mm, z_top: 18mm, mirror: [x])
      ]),
      stage(name: "Stage 1B", keep_out: [
        clamp(name: "mid_clamp", edge: "+y", at: 100mm, width: 40mm, bite: 18mm, overhang: 40mm, z_top: 18mm, mirror: [x, y])
      ])
    ]
  }
  datum { work_offset: "G54", z_zero: finished_top_face }
  safety { retract_z: 35mm, clearance_z: 2mm, cut_direction: climb }

  step "Face top one-way" {
    face_mill {
      tool: face63
      from_z: 2.0mm
      to_z: 0mm
      step_down: 1.0mm
      step_over: 60%
      pattern: one_way
      speed: 480 rpm
      feed: 240 mm/min
      coolant: flood
    }
  }
}
"#;

    let (rep, exp_opt) = validate_source(src);
    let exp = exp_opt.expect("program must expand");
    assert!(rep.ok(), "Expected clean validation, got: {:?}", rep.diagnostics);

    let setup = &exp.setups[0];
    let op = &setup.steps[0].ops[0];
    let tool = exp.tools.get("face63").unwrap();
    let cfg = extract_stage_config(&setup.workholding).unwrap();

    let layout = compute_face_mill_pass_layout(op, tool, 625.0, 120.0, "climb");
    assert!(layout.is_one_way, "compute_face_mill_pass_layout must honor pattern: one_way");
    assert!(
        (layout.effective_dia - 61.0).abs() < 1e-6,
        "Effective flat diameter must subtract 2*lead_chamfer (63 - 2 = 61mm), got {}",
        layout.effective_dia
    );

    // Verify Pass 1 radial engagement is strictly capped <= max_ae (60% of 63mm = 37.8mm), NOT 49.6mm!
    let pass1_y = layout.pass_ys[0];
    let pass1_outer_eng = 60.0 - (pass1_y - 31.5);
    assert!(
        pass1_outer_eng <= 37.8 + 1e-3,
        "Pass 1 radial engagement ({pass1_outer_eng:.2}mm) must not exceed 60% step_over (37.8mm)"
    );

    let plan = plan_face_mill_stages(
        &cfg,
        625.0,
        120.0,
        tool,
        0.0,
        &layout.pass_ys,
        layout.ae_each,
        layout.x_left,
        layout.x_right,
        layout.is_one_way,
        "climb",
    );
    assert!(
        plan.uncovered_samples.is_empty(),
        "Multi-stage face_mill must achieve 100% coverage, uncovered: {:?}",
        plan.uncovered_samples
    );

    // One-way mode must NEVER zigzag-link adjacent rows
    for (s_idx, passes) in plan.stage_passes.iter().enumerate() {
        for seg in passes {
            assert!(
                !seg.link_from_prev,
                "Stage {} emitted zigzag link_from_prev in pattern: one_way mode!",
                s_idx + 1
            );
        }
    }

    // Stage 1B left-end seam must NOT over-sweep ~48mm over Stage 1A's faced area
    let s1a_min_center = plan.stage_passes[0]
        .iter()
        .filter(|s| s.y.abs() < 30.0)
        .map(|s| s.x_start.min(s.x_end))
        .reduce(f64::min)
        .unwrap();
    let s1b_left_max_center = plan.stage_passes[1]
        .iter()
        .filter(|s| s.y.abs() < 30.0 && s.x_start.min(s.x_end) < -200.0)
        .map(|s| s.x_start.max(s.x_end))
        .reduce(f64::max)
        .unwrap();
    let overlap_mm = (s1b_left_max_center + 30.5) - (s1a_min_center - 30.5);
    assert!(
        overlap_mm >= 3.5 && overlap_mm <= 22.0,
        "Stage 1B X-seam overlap should be compact (~4–15mm, NOT ~48mm), got {overlap_mm:.1}mm"
    );
}

#[test]
fn bug4_certifier_passes_pocket_when_z_top_negative() {
    let src = r#"
clearnc v1

program "Issue37_Bug4_NegZTop_Certifier" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6"
}

stock {
  form: block
  size: (120mm, 80mm, 20mm)
}

tools {
  tool face50 { pocket: 1, type: face_mill,     dia: 50mm, flutes: 5, reach: 45mm, material: carbide }
  tool em10   { pocket: 2, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 40mm, center_cutting: true, material: carbide }
}

contour pkt { rect center: (0mm, 0mm), size: (50mm, 24mm), corner_rad: 6mm }

setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -14mm }
  datum { work_offset: "G54", z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }

  step "Face below Z0 datum" {
    face_mill {
      tool: face50
      from_z: 0.5mm
      to_z: -0.30mm
      step_down: 0.8mm
      step_over: 65%
      speed: 4000 rpm
      feed: 1600 mm/min
      coolant: flood
    }
  }

  step "Pocket starting on faced datum z_top = -0.30mm" {
    pocket {
      tool: em10
      boundary: pkt
      z_top: -0.30mm
      z_bottom: -6.30mm
      step_down: 3.0mm
      step_over: 45%
      entry: helix(dia: 8mm, ramp: 3deg)
      speed: 8000 rpm
      feed: 1400 mm/min
      coolant: flood
    }
  }
}
"#;

    let cert = certify_program(
        &CertifyRequest {
            source: src.to_string(),
            controller: Some("mitsubishi_m80".into()),
            tooling_map: None,
            tool_offsets: None,
            program_number: Some(3704),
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
        "Pocket starting at z_top = -0.30mm must NOT fail RAPID_LATERAL_BELOW_CLEARANCE: {:?}",
        cert.failures
    );
}

#[test]
fn bug5_check_tool_emits_in_stage_1a_and_supports_stage_selector() {
    let make_src = |stage_clause: &str| {
        format!(
            r#"
clearnc v1

program "Issue37_Bug5_CheckTool" {{
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6"
}}

stock {{
  form: block
  size: (300mm, 100mm, 20mm)
}}

tools {{
  tool face50 {{ pocket: 1, type: face_mill, dia: 50mm, flutes: 5, reach: 45mm, holder_dia: 50mm, material: carbide }}
}}

setup "Op 1" (axis: +Z) {{
  workholding {{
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
  }}
  datum {{ work_offset: "G54", z_zero: finished_top_face }}
  safety {{ retract_z: 35mm, clearance_z: 2mm, cut_direction: climb }}

  step "Face and check" {{
    face_mill {{
      tool: face50
      from_z: 1.0mm
      to_z: 0mm
      step_down: 1.0mm
      step_over: 65%
      speed: 4000 rpm
      feed: 1600 mm/min
      coolant: flood
    }}
    check_tool {{
      tool: face50
      mode: breakage
      manual_note: "INSPECT FACE MILL INSERTS"
      {stage_clause}
    }}
  }}
}}
"#
        )
    };

    // Default (no `stage:`): emits M01 in BOTH Stage 1A and Stage 1B
    let res_all = compile_program_full(&make_src(""), Some("mitsubishi_m80"), None, Some(3705), None, None);
    assert!(res_all.ok, "check_tool default failed: {:?}", res_all.validation.diagnostics);
    let nc_all = extract_setup1_gcode(res_all.gcode.as_ref().unwrap());
    let swap_pos = nc_all.find("M00 (CLAMP SWAP").expect("missing clamp swap");
    let before_swap_m01 = nc_all[..swap_pos].matches("M01").count();
    let after_swap_m01 = nc_all[swap_pos..].matches("M01").count();
    assert!(before_swap_m01 >= 1, "Stage 1A must receive M01 check_tool! NC:\n{nc_all}");
    assert!(after_swap_m01 >= 1, "Stage 1B must receive M01 check_tool! NC:\n{nc_all}");

    // Explicit `stage: first`: only Stage 1A
    let res_first = compile_program_full(&make_src("stage: first"), Some("mitsubishi_m80"), None, Some(3705), None, None);
    assert!(res_first.ok);
    let nc_first = extract_setup1_gcode(res_first.gcode.as_ref().unwrap());
    let swap_first = nc_first.find("M00 (CLAMP SWAP").unwrap();
    assert_eq!(nc_first[..swap_first].matches("M01").count(), 1);
    assert_eq!(nc_first[swap_first..].matches("M01").count(), 0);

    // Explicit `stage: last`: only Stage 1B
    let res_last = compile_program_full(&make_src("stage: last"), Some("mitsubishi_m80"), None, Some(3705), None, None);
    assert!(res_last.ok);
    let nc_last = extract_setup1_gcode(res_last.gcode.as_ref().unwrap());
    let swap_last = nc_last.find("M00 (CLAMP SWAP").unwrap();
    assert_eq!(nc_last[..swap_last].matches("M01").count(), 0);
    assert_eq!(nc_last[swap_last..].matches("M01").count(), 1);
}

#[test]
fn bug6_op2_stock_clip_tracks_raw_toolpath_facing() {
    let src = r#"
clearnc v1

program "Issue37_Bug6_RawFacing_Op2Clip" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6"
}

stock {
  form: block
  size: (100mm, 60mm, 24mm)
}

tools {
  tool face63 { pocket: 1, type: face_mill, dia: 63mm, flutes: 5, reach: 45mm, material: carbide }
}

setup "Op 1 Raw Facing" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -16mm }
  datum { work_offset: "G54", z_zero: finished_top_face, part_thickness: 20mm }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }

  step "Manual face via raw_toolpath (removes 2mm from Z2.0 down to Z0.0)" {
    raw_toolpath {
      tool: face63
      z_top: 2.0mm
      z_bottom: 0mm
      speed: 3500 rpm
      feed: 1200 mm/min
      coolant: flood
      moves: [
        rapid(x: -85mm, y: 0mm),
        rapid(z: 4mm),
        line(z: 0mm, feed: 500 mm/min),
        line(x: 85mm, y: 0mm, z: 0mm),
        rapid(z: 30mm)
      ]
    }
  }
}

setup "Op 2 Flipped Deck" (axis: -Z) {
  workholding {
    type: vise
    from_setup: 1
    flip: "flip_front_to_back"
    parallels_top_z: -20mm
    jaw_top_z: -15mm
  }
  datum { work_offset: "G55", z_zero: finished_top_face, part_thickness: 20mm }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }

  step "Deck back face (raw stock 24mm - 2mm removed in Op 1 = 22mm -> carried top is +2.0mm, not +4.0mm)" {
    face_mill {
      tool: face63
      from_z: 4.0mm
      to_z: 0mm
      step_down: 1.0mm
      step_over: 70%
      speed: 3500 rpm
      feed: 1200 mm/min
      coolant: flood
    }
  }
}
"#;

    let res = compile_program_full(src, Some("mitsubishi_m80"), None, Some(3706), None, None);
    assert!(res.ok, "Op 2 raw_toolpath facing test failed: {:?}", res.validation.diagnostics);
    let nc2 = match res.gcode.as_ref().unwrap() {
        CompiledGcode::Setups(map) => map.get("setup_2").expect("setup_2 gcode"),
        CompiledGcode::Single(s) => s,
    };
    // Op 1 raw_toolpath removed 2.0mm (24mm -> 22mm, part 20mm => carried_top_z = +2.0mm),
    // so Op 2 clips from_z = 4.0mm down to 2.0mm and does NOT cut pure air at Z3.0!
    assert!(
        !nc2.contains("Z3."),
        "Op 2 face_mill must clip pure-air Z3.0 pass above Op 1 raw_toolpath carried stock! NC:\n{nc2}"
    );
}

#[test]
fn limitation1_face_mill_per_stage_z_allowances() {
    let src = r#"
clearnc v1

program "Issue37_Lim1_PerStageZ" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6"
}

stock {
  form: block
  size: (300mm, 100mm, 22mm)
}

tools {
  tool face50 { pocket: 1, type: face_mill, dia: 50mm, flutes: 5, reach: 45mm, holder_dia: 50mm, material: carbide }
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
  datum { work_offset: "G54", z_zero: finished_top_face }
  safety { retract_z: 35mm, clearance_z: 2mm, cut_direction: climb }

  step "Per-stage Z facing" {
    face_mill {
      tool: face50
      from_z: 2.2mm
      to_z: 0mm
      step_down: 1.1mm
      step_over: 65%
      stage_z: [
        stage(name: "Stage 1A", from_z: 0.3mm, to_z: 0mm),
        stage(name: "Stage 1B", from_z: 2.2mm, to_z: 0mm)
      ]
      speed: 4000 rpm
      feed: 1600 mm/min
      coolant: flood
    }
  }
}
"#;

    let res = compile_program_full(src, Some("mitsubishi_m80"), None, Some(3711), None, None);
    assert!(res.ok, "Per-stage Z facing failed: {:?}", res.validation.diagnostics);
    let nc = extract_setup1_gcode(res.gcode.as_ref().unwrap());
    let swap_pos = nc.find("M00 (CLAMP SWAP").expect("missing clamp swap");
    let stage1a_nc = &nc[..swap_pos];
    let stage1b_nc = &nc[swap_pos..];
    assert!(!stage1a_nc.contains("Z1.1"), "Stage 1A must not cut Z1.1 when stage_z sets from_z: 0.3mm");
    assert!(stage1b_nc.contains("Z1.1"), "Stage 1B must cut Z1.1 level for from_z: 2.2mm");
}

#[test]
fn limitation2_single_stage_export_and_resume_from_stage() {
    let src = std::fs::read_to_string("examples/mocha01_bedplate_multistage_mill3.cnc")
        .expect("read mocha01 example");

    // 1. Single-stage export: Stage 1A only
    let mut opts_1a = CompileOptions {
        controller: Some("mitsubishi_m80".into()),
        program_number: Some(3712),
        ..Default::default()
    };
    opts_1a.mill3_post.only_stage = Some("1A".into());
    let res_1a = compile_program_with_config_and_pickup(&src, &opts_1a, None, None);
    assert!(res_1a.ok, "Stage 1A only export failed: {:?}", res_1a.validation.diagnostics);
    let nc_1a = extract_setup1_gcode(res_1a.gcode.as_ref().unwrap());
    assert!(
        !nc_1a.contains("M00 (CLAMP SWAP"),
        "Single-stage export must NOT emit M00 clamp swap!"
    );
    assert!(
        nc_1a.contains("SINGLE-STAGE EXPORT"),
        "Single-stage export should annotate header comment"
    );

    // 2. Resume-from-stage: Stage 1B (2nd stage) — starts directly with Stage 1B clamps and certifies cleanly!
    let mut opts_1b = CompileOptions {
        controller: Some("mitsubishi_m80".into()),
        program_number: Some(3713),
        ..Default::default()
    };
    opts_1b.mill3_post.resume_from_stage = Some("2".into());
    let res_1b = compile_program_with_config_and_pickup(&src, &opts_1b, None, None);
    assert!(res_1b.ok, "Resume Stage 1B failed: {:?}", res_1b.validation.diagnostics);
    let nc_1b = extract_setup1_gcode(res_1b.gcode.as_ref().unwrap());
    assert!(!nc_1b.contains("M00 (CLAMP SWAP"));
    assert!(nc_1b.contains("RESUME FROM STAGE"));
    assert!(nc_1b.contains("X-287.5 Y0."), "Stage 1B resume must include Stage 1B dowel hole D1");

    // Certify resumed Stage 1B program against Stage 1B clamps!
    let cert_1b = certify_program(
        &CertifyRequest {
            source: src,
            controller: Some("mitsubishi_m80".into()),
            tooling_map: None,
            tool_offsets: None,
            program_number: Some(3713),
            optimize_tool_changes: None,
            resolution: None,
            mill3_post: Some(opts_1b.mill3_post),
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
        cert_1b.ok,
        "Resumed Stage 1B program must formally certify against Stage 1B clamps: {:?}",
        cert_1b.failures
    );
}

#[test]
fn limitation3_face_mill_boundary_and_pocket_with_face_mill() {
    let src = r#"
clearnc v1

program "Issue37_Lim3_SelectiveFacing" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6"
}

stock {
  form: block
  size: (400mm, 120mm, 20mm)
}

tools {
  tool face50 { pocket: 1, type: face_mill, dia: 50mm, flutes: 5, reach: 45mm, center_cutting: false, material: carbide }
}

contour mid_pad  { rect center: (0mm, 0mm), size: (160mm, 120mm) }
contour open_end { rect center: (-140mm, 0mm), size: (120mm, 80mm) }

setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -14mm }
  datum { work_offset: "G54", z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }

  step "Selective face_mill with boundary" {
    face_mill {
      tool: face50
      boundary: mid_pad
      from_z: 1.0mm
      to_z: 0mm
      step_down: 1.0mm
      step_over: 65%
      speed: 4000 rpm
      feed: 1600 mm/min
      coolant: flood
    }
  }

  step "Open pocket using face_mill tool" {
    pocket {
      tool: face50
      boundary: open_end
      open_sides: [left]
      z_top: 0mm
      z_bottom: -1.5mm
      step_down: 1.5mm
      step_over: 50%
      speed: 4000 rpm
      feed: 1400 mm/min
      coolant: flood
    }
  }
}
"#;

    let res = compile_program_full(src, Some("mitsubishi_m80"), None, Some(3714), None, None);
    assert!(
        res.ok,
        "face_mill with boundary & open pocket with face_mill must compile cleanly: {:?}",
        res.validation.diagnostics
    );

    // Check face_mill moves stay strictly inside boundary X in [-80 + 25, +80 - 25] = [-55, +55]
    let plan = res.motion_plan.as_ref().unwrap();
    let fm_xs: Vec<f64> = plan.setups[0]
        .moves
        .iter()
        .filter(|m| m.op_kind == "face_mill" && m.kind == "linear")
        .filter_map(|m| m.x)
        .collect();
    assert!(!fm_xs.is_empty(), "Expected face_mill cutting moves");
    for x in fm_xs {
        assert!(
            x >= -55.05 && x <= 55.05,
            "Selective face_mill cutter center X={x:.2} intruded outside boundary [-80, +80] (center limit ±55mm)!"
        );
    }
}

#[test]
fn limitation4_optional_stop_safety_standalone_and_post_option() {
    let src_safety = r#"
clearnc v1

program "Issue37_Lim4_M01" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6"
}

stock {
  form: block
  size: (100mm, 80mm, 20mm)
}

tools {
  tool face50 { pocket: 1, type: face_mill,  dia: 50mm, flutes: 5, reach: 45mm, material: carbide }
  tool spot10 { pocket: 2, type: spot_drill, dia: 10mm, angle: 90deg, reach: 35mm, material: carbide }
}

setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -14mm }
  datum { work_offset: "G54", z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb, optional_stop: true }

  step "Face and spot" {
    face_mill {
      tool: face50
      from_z: 1.0mm
      to_z: 0mm
      step_down: 1.0mm
      step_over: 65%
      speed: 4000 rpm
      feed: 1600 mm/min
      coolant: flood
    }
    optional_stop { reason: "CHECK FACED FLATNESS" }
    spot_drill {
      tool: spot10
      at: [(0mm, 0mm)]
      z_top: 0mm
      depth: 2.0mm
      speed: 4500 rpm
      feed: 350 mm/min
      coolant: flood
    }
  }
}
"#;

    let res = compile_program_full(src_safety, Some("mitsubishi_m80"), None, Some(3715), None, None);
    assert!(res.ok, "optional_stop failed: {:?}", res.validation.diagnostics);
    let nc = extract_setup1_gcode(res.gcode.as_ref().unwrap());
    assert!(
        nc.contains("M01 (CHECK FACED FLATNESS)"),
        "Expected standalone optional_stop M01 comment! NC:\n{nc}"
    );

    // Also test post-option toggle (`optional_stop_on_tool_change: true`) on a program without safety.optional_stop
    let src_plain = src_safety
        .replace(", optional_stop: true", "")
        .replace("optional_stop { reason: \"CHECK FACED FLATNESS\" }", "");
    let mut opts = CompileOptions {
        controller: Some("mitsubishi_m80".into()),
        program_number: Some(3716),
        ..Default::default()
    };
    opts.mill3_post.optional_stop_on_tool_change = true;
    let res_opt = compile_program_with_config_and_pickup(&src_plain, &opts, None, None);
    assert!(res_opt.ok);
    let nc_opt = extract_setup1_gcode(res_opt.gcode.as_ref().unwrap());
    assert!(
        nc_opt.contains("M01 (OPTIONAL STOP BEFORE SPOT10)"),
        "Mill3PostOptions.optional_stop_on_tool_change must emit M01 before tool change! NC:\n{nc_opt}"
    );
}

#[test]
fn limitation5_drill_max_tip_z_and_stock_bottom_breakthrough_guard() {
    let make_src = |guard_line: &str| {
        format!(
            r#"
clearnc v1

program "Issue37_Lim5_DrillTipGuard" {{
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6"
}}

stock {{
  form: block
  size: (100mm, 80mm, 20mm)
}}

tools {{
  tool drill9 {{ pocket: 1, type: twist_drill, dia: 9.0mm, angle: 118deg, flutes: 2, flute_len: 50mm, reach: 65mm, material: carbide }}
}}

setup "Op 1" (axis: +Z) {{
  workholding {{ type: strap_clamps }}
  datum {{ work_offset: "G54", z_zero: finished_top_face }}
  safety {{ retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }}

  step "Through-drill Ø9mm" {{
    drill {{
      tool: drill9
      at: [(0mm, 0mm)]
      z_top: 0mm
      depth: 20.5mm
      depth_ref: full_dia
      {guard_line}
      peck: 4.0mm
      speed: 3000 rpm
      feed: 300 mm/min
      coolant: flood
    }}
  }}
}}
"#
        )
    };

    // 1. Without parallels_top_z or max_drill_tip_z: must warn about stock-bottom breakthrough (Z-23.204 < -20.0)
    let (rep_warn, _) = validate_source(&make_src(""));
    assert!(rep_warn.ok(), "Breakthrough without hard limit is a warning, not error: {:?}", rep_warn.diagnostics);
    assert!(
        rep_warn
            .diagnostics
            .iter()
            .any(|d| d.rule == "drill_stock_bottom_breakthrough" && d.severity == Severity::Warning),
        "Expected drill_stock_bottom_breakthrough warning, got: {:?}",
        rep_warn.diagnostics
    );

    // 2. With `max_drill_tip_z: -22.0mm`: must FAIL validation with hard error `drill_tip_exceeds_max_z`
    let (rep_err, _) = validate_source(&make_src("max_drill_tip_z: -22.0mm"));
    assert!(!rep_err.ok(), "Exceeding max_drill_tip_z must be a hard validation error!");
    assert!(
        rep_err
            .diagnostics
            .iter()
            .any(|d| d.rule == "drill_tip_exceeds_max_z" && d.severity == Severity::Error),
        "Expected drill_tip_exceeds_max_z error, got: {:?}",
        rep_err.diagnostics
    );

    // 3. With `max_drill_tip_z: -24.0mm`: within limit (-23.204 >= -24.0), passes cleanly!
    let (rep_ok, _) = validate_source(&make_src("max_drill_tip_z: -24.0mm"));
    assert!(rep_ok.ok(), "Tip Z-23.204mm within -24.0mm limit must pass: {:?}", rep_ok.diagnostics);
}
