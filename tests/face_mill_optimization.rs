//! Comprehensive integration test suite for Smart Face Milling Optimization:
//! 1. Ø63mm face mill on 140x100mm (2 symmetric passes, tight outer edge overhang, full coverage,
//!    bidirectional zigzag with 0 mid-level retracts) and 140x55mm (1 single centered pass).
//! 2. Tight X entry/exit overhang (`<= tr + 3.5mm`) with zero SIM01 collisions and 100% top-face
//!    removal verified cell-by-cell in heightfield/voxel simulation.
//! 3. Multi-level rough + finish Z chaining (next Z level starts directly from previous pass's
//!    end X/Y in open air without retracting to `retract_z` and returning to start).
//! 4. Explicit `pattern: one_way` opt-in produces unidirectional climb passes and invalid patterns
//!    are rejected cleanly by validation.
//! 5. Tall-in-Y stock (`sy > sx`) orients passes along Y when it strictly reduces pass count.
//! 6. Intent-only `auto_params` (`face_mill { tool: face_63, to_z: -0.5mm }`) + showcase example
//!    `examples/intent_only_manifold_mill3.cnc` + Lean 4 certification (`certify_program`).

use std::path::Path;

use clearnc::certify::{certify_program, CertifyExecOptions, CertifyRequest};
use clearnc::diagnostics::Severity;
use clearnc::{compile_program_full, validate_source, Move};

fn decode_b64_heights(b64: &str, scale: f64) -> Vec<f64> {
    const TABLE: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut lut = [255u8; 256];
    for (i, &c) in TABLE.iter().enumerate() {
        lut[c as usize] = i as u8;
    }
    let mut bytes = Vec::with_capacity(b64.len() * 3 / 4);
    let mut acc: u32 = 0;
    let mut bits: u32 = 0;
    for &b in b64.as_bytes() {
        if b == b'=' {
            break;
        }
        let v = lut[b as usize];
        if v == 255 {
            continue;
        }
        acc = (acc << 6) | (v as u32);
        bits += 6;
        if bits >= 8 {
            bits -= 8;
            bytes.push(((acc >> bits) & 0xff) as u8);
        }
    }
    bytes
        .chunks_exact(2)
        .map(|c| (i16::from_le_bytes([c[0], c[1]]) as f64) * scale)
        .collect()
}

fn certify_program_strict(src: &str, controller: &str) {
    let req = CertifyRequest {
        source: src.to_string(),
        controller: Some(controller.to_string()),
        tooling_map: None,
        tool_offsets: None,
        program_number: Some(6101),
        optimize_tool_changes: Some(false),
        resolution: Some("standard".into()),
        mill3_post: None,
        lathe_post: None,
        has_probe: Some(false),
        pickup_mode: Some("manual".into()),
        gcode_override: None,
    };
    let wasm_rep = certify_program(
        &req,
        &CertifyExecOptions {
            force_wasm_engine: true,
            ..Default::default()
        },
    );
    assert!(
        wasm_rep.ok,
        "WASM certification failed for {controller}: {:?}",
        wasm_rep.failures
    );
    let lean_rep = certify_program(&req, &CertifyExecOptions::default());
    assert!(
        lean_rep.ok,
        "Default/Lean4 certification failed for {controller}: {:?}",
        lean_rep.failures
    );
}

fn face_moves(res: &clearnc::CompileResult) -> Vec<&Move> {
    res.motion_plan
        .as_ref()
        .expect("motion_plan missing")
        .setups[0]
        .moves
        .iter()
        .filter(|m| m.op_kind == "face_mill")
        .collect()
}

/// Extract linear cutting sweep passes along X (moves where X changes significantly).
fn x_sweep_moves<'a>(moves: &[&'a Move]) -> Vec<(f64, f64, f64, f64)> {
    let mut cur_x = 0.0;
    let mut cur_y = 0.0;
    let mut cur_z = 0.0;
    let mut sweeps = Vec::new();
    for m in moves {
        let nx = m.x.unwrap_or(cur_x);
        let ny = m.y.unwrap_or(cur_y);
        let nz = m.z.unwrap_or(cur_z);
        if m.kind == "linear" && (nx - cur_x).abs() > 1.0 && (ny - cur_y).abs() < 1e-3 {
            sweeps.push((cur_x, nx, ny, nz));
        }
        cur_x = nx;
        cur_y = ny;
        cur_z = nz;
    }
    sweeps
}

/// Extract linear cutting sweep passes along Y (moves where Y changes significantly).
fn y_sweep_moves<'a>(moves: &[&'a Move]) -> Vec<(f64, f64, f64, f64)> {
    let mut cur_x = 0.0;
    let mut cur_y = 0.0;
    let mut cur_z = 0.0;
    let mut sweeps = Vec::new();
    for m in moves {
        let nx = m.x.unwrap_or(cur_x);
        let ny = m.y.unwrap_or(cur_y);
        let nz = m.z.unwrap_or(cur_z);
        if m.kind == "linear" && (ny - cur_y).abs() > 1.0 && (nx - cur_x).abs() < 1e-3 {
            sweeps.push((cur_y, ny, nx, nz));
        }
        cur_x = nx;
        cur_y = ny;
        cur_z = nz;
    }
    sweeps
}

fn assert_full_top_face_removed(res: &clearnc::CompileResult, expected_z: f64) {
    let sim = res.simulation.as_ref().expect("simulation missing");
    assert!(
        sim.ok && sim.collision_count == 0,
        "Expected 0 simulation collisions, got: {:?}",
        sim.collisions
    );
    let mill = sim.setups[0].mill.as_ref().expect("mill sim missing");
    let final_z = decode_b64_heights(&mill.final_z_b64, mill.height_scale);
    let max_z = final_z.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    assert!(
        (max_z - expected_z).abs() <= 0.05,
        "Uncut strip detected on top face! max remaining Z={max_z:.3}mm, expected {expected_z:.3}mm"
    );
}

#[test]
fn face_63_on_140x100_uses_two_symmetric_zigzag_passes_with_tight_overhang() {
    let src = r#"clearnc v1
program "Face63_140x100" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6"
}
stock { form: block, size: (140mm, 100mm, 22mm) }
tools {
  tool face_63 { pocket: 1, type: face_mill, dia: 63mm, flutes: 5, reach: 40mm, material: indexable_carbide }
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 8mm, jaw_top_z: -14mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }
  step "Face top" {
    face_mill { tool: face_63, from_z: 0mm, to_z: -0.5mm, step_down: 0.5mm, speed: 2400 rpm, feed: 1400 mm/min, coolant: flood }
  }
}
"#;

    let res = compile_program_full(src, Some("fanuc_mill"), None, None, Some(false), Some("high"));
    assert!(res.ok, "Compile failed:\n{}", res.validation.format_human());
    assert!(
        !res.validation.diagnostics.iter().any(|d| d.severity == Severity::Warning),
        "Expected 0 warnings, got:\n{}",
        res.validation.format_human()
    );

    let moves = face_moves(&res);
    let sweeps = x_sweep_moves(&moves);
    assert_eq!(sweeps.len(), 2, "Ø63mm on 140x100mm must take exactly 2 passes, got {sweeps:?}");

    // Bidirectional zigzag: Pass 1 moves +X, Pass 2 moves -X
    assert!(sweeps[0].1 > sweeps[0].0, "Pass 1 must move +X: {:?}", sweeps[0]);
    assert!(sweeps[1].1 < sweeps[1].0, "Pass 2 must move -X (zigzag): {:?}", sweeps[1]);

    // Symmetric pass Y positions with tight 3..5mm outer edge overhang (never 25-30mm in air!)
    let y1 = sweeps[0].2;
    let y2 = sweeps[1].2;
    assert!((y1 + y2).abs() < 1e-3, "Passes must be symmetric: y1={y1}, y2={y2}");
    let outer_overhang = (y1.abs() + 31.5) - 50.0;
    assert!(
        (3.0..=5.5).contains(&outer_overhang),
        "Outer edge overhang must be ~3-5mm, got {outer_overhang:.2}mm (y1={y1})"
    );
    let pass1_ae = 63.0 - outer_overhang;
    assert!(
        (52.0..=60.0).contains(&pass1_ae),
        "Pass 1 engagement should be ~52-58mm on Ø63mm, got {pass1_ae:.2}mm"
    );

    // Zero mid-level Z retracts (only initial retract before cut + final retract after cut)
    let rapid_retract_count = moves
        .iter()
        .filter(|m| m.kind == "rapid" && m.z.is_some_and(|z| z >= 29.0))
        .count();
    assert_eq!(
        rapid_retract_count, 2,
        "Expected only initial + final retract to retract_z (0 mid-level retracts), got {rapid_retract_count}"
    );
    // No intermediate rapid XY return between passes
    let rapid_xy_count = moves
        .iter()
        .filter(|m| m.kind == "rapid" && (m.x.is_some() || m.y.is_some()))
        .count();
    assert_eq!(rapid_xy_count, 1, "Expected exactly 1 initial rapid XY position, got {rapid_xy_count}");

    // Tight X entry/exit overhang: <= tr + 3.5mm (31.5 + 3.5 = 35.0mm -> |X| <= 105.0mm)
    let x_overhang = sweeps[0].0.abs() - 70.0;
    assert!(
        (31.5 + 1.5..=31.5 + 3.5).contains(&x_overhang),
        "X entry/exit overhang should be tr + ~2.5mm (34.0mm), got {x_overhang:.2}mm"
    );

    // Verify zero SIM01 collisions and 100% top-face removal in voxel/heightfield sim
    assert_full_top_face_removed(&res, -0.5);

    // Certify with both WASM and Lean 4 engines
    certify_program_strict(src, "fanuc_mill");
}

#[test]
fn face_63_on_140x55_uses_single_centered_pass() {
    let src = r#"clearnc v1
program "Face63_140x55" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6"
}
stock { form: block, size: (140mm, 55mm, 20mm) }
tools {
  tool face_63 { pocket: 1, type: face_mill, dia: 63mm, flutes: 5, reach: 40mm, material: indexable_carbide }
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 8mm, jaw_top_z: -12mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }
  step "Face narrow bar" {
    face_mill { tool: face_63, from_z: 0mm, to_z: -0.5mm, step_down: 0.5mm, speed: 2400 rpm, feed: 1400 mm/min, coolant: flood }
  }
}
"#;

    let res = compile_program_full(src, Some("fanuc_mill"), None, None, Some(false), Some("high"));
    assert!(res.ok, "Compile failed:\n{}", res.validation.format_human());

    let moves = face_moves(&res);
    let sweeps = x_sweep_moves(&moves);
    assert_eq!(
        sweeps.len(),
        1,
        "Ø63mm on 140x55mm must emit 1 single centered pass, got {sweeps:?}"
    );
    assert!(
        sweeps[0].2.abs() < 1e-6,
        "Single pass must be centered at Y=0.0, got Y={}",
        sweeps[0].2
    );
    assert_full_top_face_removed(&res, -0.5);
    certify_program_strict(src, "fanuc_mill");
}

#[test]
fn multi_level_rough_and_finish_z_passes_chain_in_open_air_without_retract() {
    let src = r#"clearnc v1
program "Face63_MultiZ_Chain" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6"
}
stock { form: block, size: (140mm, 100mm, 25mm) }
tools {
  tool face_63 { pocket: 1, type: face_mill, dia: 63mm, flutes: 5, reach: 40mm, material: indexable_carbide }
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 8mm, jaw_top_z: -14mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }
  step "Rough and finish face 2.5mm" {
    face_mill { tool: face_63, from_z: 2.5mm, to_z: 0mm, step_down: 1.5mm, speed: 2400 rpm, feed: 1400 mm/min, coolant: flood }
  }
}
"#;

    let res = compile_program_full(src, Some("fanuc_mill"), None, None, Some(false), Some("high"));
    assert!(res.ok, "Compile failed:\n{}", res.validation.format_human());

    let moves = face_moves(&res);
    let sweeps = x_sweep_moves(&moves);
    // 2 Z levels (Z=1.0 rough, Z=0.0 finish) x 2 passes/level = 4 cutting sweeps
    assert_eq!(sweeps.len(), 4, "Expected 4 sweeps (2 Z levels x 2 passes), got {sweeps:?}");

    // Z level 1: Z=1.0, passes 0 (+X at +Y) and 1 (-X at -Y), ending at (x_left, -Y)
    assert!((sweeps[0].3 - 1.0).abs() < 1e-3 && (sweeps[1].3 - 1.0).abs() < 1e-3);
    // Z level 2: Z=0.0, starts right at (x_left, -Y) -> sweep 2 moves +X at -Y, sweep 3 moves -X at +Y!
    assert!((sweeps[2].3 - 0.0).abs() < 1e-3 && (sweeps[3].3 - 0.0).abs() < 1e-3);
    assert!(
        (sweeps[2].0 - sweeps[1].1).abs() < 1e-3 && (sweeps[2].2 - sweeps[1].2).abs() < 1e-3,
        "Z level 2 must start directly at Z level 1's end (X,Y)=({}, {}), got ({}, {})",
        sweeps[1].1,
        sweeps[1].2,
        sweeps[2].0,
        sweeps[2].2
    );

    // Zero mid-op retract to retract_z and only 1 initial XY rapid across BOTH Z levels!
    let rapid_retract_count = moves
        .iter()
        .filter(|m| m.kind == "rapid" && m.z.is_some_and(|z| z >= 29.0))
        .count();
    assert_eq!(
        rapid_retract_count, 2,
        "Expected only initial + final retract across chained multi-level Z passes, got {rapid_retract_count}"
    );
    let rapid_xy_count = moves
        .iter()
        .filter(|m| m.kind == "rapid" && (m.x.is_some() || m.y.is_some()))
        .count();
    assert_eq!(
        rapid_xy_count, 1,
        "Expected 0 full-width rapid returns between Z levels, got {rapid_xy_count} XY rapids"
    );

    // Both Z levels must emit cad_event { kind: "face", z_new } for 3D simulation accuracy
    let face_events: Vec<f64> = moves
        .iter()
        .filter_map(|m| {
            let ev = m.meta.get("cad_event")?;
            if ev.get("kind")?.as_str()? == "face" {
                ev.get("z_new")?.as_f64()
            } else {
                None
            }
        })
        .collect();
    assert_eq!(face_events, vec![1.0, 0.0], "Each Z level must emit cad_event face z_new");

    assert_full_top_face_removed(&res, 0.0);
    certify_program_strict(src, "fanuc_mill");
}

#[test]
fn explicit_pattern_one_way_produces_unidirectional_climb_passes_and_rejects_invalid_pattern() {
    let src = r#"clearnc v1
program "Face63_OneWay" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304"
}
stock { form: block, size: (140mm, 100mm, 20mm) }
tools {
  tool face_63 { pocket: 1, type: face_mill, dia: 63mm, flutes: 5, reach: 40mm, max_step_over: 70%, material: indexable_carbide }
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 8mm, jaw_top_z: -12mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }
  step "One-way climb face" {
    face_mill { tool: face_63, from_z: 0mm, to_z: -0.5mm, step_down: 0.5mm, step_over: 65%, pattern: one_way, speed: 520 rpm, feed: 350 mm/min, coolant: flood }
  }
}
"#;

    let res = compile_program_full(src, Some("fanuc_mill"), None, None, Some(false), Some("high"));
    assert!(res.ok, "Compile failed:\n{}", res.validation.format_human());

    let moves = face_moves(&res);
    let sweeps = x_sweep_moves(&moves);
    assert!(sweeps.len() >= 3, "one_way at 65% on 100mm should emit >=3 climb passes, got {}", sweeps.len());
    for s in &sweeps {
        assert!(s.1 > s.0, "Every one_way climb pass must cut in +X, got {s:?}");
    }
    assert_full_top_face_removed(&res, -0.5);
    certify_program_strict(src, "fanuc_mill");

    // Invalid pattern must be rejected by validator
    let bad_src = src.replace("pattern: one_way", "pattern: spiral_bogus");
    let (rep, _) = validate_source(&bad_src);
    assert!(
        rep.diagnostics.iter().any(|d| d.rule == "invalid_face_mill_pattern"),
        "Expected invalid_face_mill_pattern error, got:\n{}",
        rep.format_human()
    );
}

#[test]
fn tall_in_y_stock_orients_passes_along_y_when_strictly_fewer_passes() {
    // 55mm wide in X, 140mm long in Y -> orienting along Y cuts it in 1 single centered pass vs 3 along X!
    let src = r#"clearnc v1
program "Face63_TallY" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6"
}
stock { form: block, size: (55mm, 140mm, 20mm) }
tools {
  tool face_63 { pocket: 1, type: face_mill, dia: 63mm, flutes: 5, reach: 40mm, material: indexable_carbide }
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 8mm, jaw_top_z: -12mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }
  step "Face tall stock" {
    face_mill { tool: face_63, from_z: 0mm, to_z: -0.5mm, step_down: 0.5mm, speed: 2400 rpm, feed: 1400 mm/min, coolant: flood }
  }
}
"#;

    let res = compile_program_full(src, Some("fanuc_mill"), None, None, Some(false), Some("high"));
    assert!(res.ok, "Compile failed:\n{}", res.validation.format_human());
    let moves = face_moves(&res);
    let y_sweeps = y_sweep_moves(&moves);
    let x_sweeps = x_sweep_moves(&moves);
    assert_eq!(x_sweeps.len(), 0, "Tall 55x140 stock should not emit X sweeps");
    assert_eq!(
        y_sweeps.len(),
        1,
        "Tall 55x140 stock with Ø63mm should emit 1 single centered Y pass, got {y_sweeps:?}"
    );
    assert!(y_sweeps[0].2.abs() < 1e-6, "Centered Y pass should sit at X=0, got {}", y_sweeps[0].2);
    assert_full_top_face_removed(&res, -0.5);
    certify_program_strict(src, "fanuc_mill");
}

#[test]
fn intent_only_auto_params_and_manifold_showcase_face_cleanly_in_two_zigzag_passes() {
    // 1. Minimal intent-only face_mill
    let minimal_src = r#"clearnc v1
program "IntentOnly_Face63" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (140mm, 100mm, 22mm) }
tools {
  tool face_63 { pocket: 1, type: face_mill, dia: 63mm, flutes: 5, reach: 40mm, max_step_over: 70%, material: indexable_carbide }
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 8mm, jaw_top_z: -14mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }
  step "Face top skin" {
    face_mill { tool: face_63, to_z: -0.5mm }
  }
}
"#;
    let res = compile_program_full(minimal_src, Some("fanuc_mill"), None, None, Some(false), Some("high"));
    assert!(res.ok, "Intent-only face_mill failed:\n{}", res.validation.format_human());
    assert!(
        !res.validation.diagnostics.iter().any(|d| d.severity == Severity::Warning),
        "Intent-only face_mill should produce 0 warnings, got:\n{}",
        res.validation.format_human()
    );
    let face_auto = res
        .auto_derived_ops
        .iter()
        .find(|o| o.op_kind == "face_mill")
        .expect("missing auto_derived_op for face_mill");
    assert!(
        face_auto.fields.iter().any(|f| f.field == "step_over" && f.value == "70%"),
        "face_63 with max_step_over: 70% should auto-derive 70% step_over, got: {:?}",
        face_auto.fields
    );
    let sweeps = x_sweep_moves(&face_moves(&res));
    assert_eq!(sweeps.len(), 2, "Intent-only Ø63mm on 140x100mm must emit 2 zigzag passes, got {sweeps:?}");
    assert_full_top_face_removed(&res, -0.5);
    certify_program_strict(minimal_src, "fanuc_mill");

    // 2. Full examples/intent_only_manifold_mill3.cnc showcase
    let p = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("examples")
        .join("intent_only_manifold_mill3.cnc");
    let showcase = std::fs::read_to_string(&p).expect("read intent_only_manifold_mill3.cnc");
    let sres = compile_program_full(&showcase, Some("fanuc_mill"), None, None, Some(false), Some("standard"));
    assert!(sres.ok, "Showcase failed:\n{}", sres.validation.format_human());
    let s_sweeps = x_sweep_moves(&face_moves(&sres));
    assert_eq!(
        s_sweeps.len(),
        2,
        "examples/intent_only_manifold_mill3.cnc must face 140x100mm in 2 crisp zigzag passes, got {s_sweeps:?}"
    );
    assert!(s_sweeps[0].1 > s_sweeps[0].0 && s_sweeps[1].1 < s_sweeps[1].0);
    certify_program_strict(&showcase, "fanuc_mill");
}
