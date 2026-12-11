//! Regression tests for GitHub Issue #53:
//! Split `profile_inside` on multi-stage narrow slots must plunge/retract on the
//! open-air slot centerline and activate/cancel `G41`/`G40` on non-zero XY moves
//! (never plunging on the finished wall or emitting zero-length G41/G40 blocks).

use clearnc::{compile_program_full, CompiledGcode};

#[test]
fn issue53_split_profile_inside_plunges_on_centerline_with_nonzero_g41_g40() {
    let src = r#"
clearnc v1
program "Issue53_Split_Slot_G41" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}
coords { origin: (312.5mm, 60.0mm) }
stock { form: block, size: (650mm, 145mm, 25.5mm) }
tools {
  tool slot_8 { pocket: 4, type: flat_end_mill, dia: 8mm, flutes: 3, flute_len: 23mm, reach: 26mm, shank_dia: 8mm, holder_dia: 36mm, center_cutting: true, comp_mode: wear, material: coated_carbide }
}
safety {
  retract_z:     100mm
  clearance_z:   2.0mm
  cut_direction: climb
}
contour slot_thru (mirror: [y]) {
  rect center: (437.50mm, 20.00mm), size: (274.00mm, 9.10mm), corner_rad: 4.55mm
}
setup "Op 1 - Split 9.10mm Slots" (axis: +Z) {
  workholding {
    type:            strap_clamps
    clamp_clearance: 3.0mm
    blend_overlap:   4.0mm
    stages: [
      stage(
        name: "1A",
        keep_out: [
          clamp(name: "op1_edge_a", edge: "+y", at: 300mm, width: 110mm, bite: 59mm, overhang: 80mm, z_top: 23mm, mirror: [x, y])
        ]
      ),
      stage(
        name: "1B",
        keep_out: [
          clamp(name: "op1_edge_b", edge: "+y", at: 130mm, width: 120mm, bite: 26mm, overhang: 80mm, z_top: 23mm, mirror: [x, y])
        ]
      )
    ]
  }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  defaults { coolant: flood }

  step "Rough and finish split 9.10mm slots" {
    defaults { tool: slot_8, z_bottom: -20.5mm, speed: 3450 rpm }
    pocket         { boundary: slot_thru, z_top: 0mm, step_down: 3.0mm, step_over: 22%, entry: helix(dia: 0.7mm, ramp: 2deg), leave_wall: 0.12mm, comp_mode: cam, feed: 540 mm/min }
    profile_inside { contour:  slot_thru, z_top: 0mm, step_down: 10.3mm, comp_mode: wear, lead_in: arc(rad: 0.45mm), feed: 340 mm/min }
  }
}
"#;
    let res = compile_program_full(src, Some("mitsubishi_m80"), None, Some(5301), Some(false), None);
    assert!(res.ok, "Compile failed: {:#?}", res.validation.diagnostics);
    assert!(
        res.simulation.as_ref().is_some_and(|s| s.collisions.is_empty()),
        "Expected 0 simulation collisions, got: {:?}",
        res.simulation.as_ref().map(|s| &s.collisions)
    );
    assert!(
        res.gcode_verification.as_ref().is_some_and(|v| v.ok),
        "Expected G-code verification to pass"
    );

    let gcode = match res.gcode.as_ref().unwrap() {
        CompiledGcode::Setups(m) => m.get("setup_1").unwrap(),
        CompiledGcode::Single(s) => s,
    };

    // Audit every G41/G42 and G40 line:
    // 1. Both G41 and G40 MUST be emitted for split profile_inside wear comp.
    // 2. Every G41 startup and G40 cancel MUST have real non-zero XY displacement (>= 0.20mm),
    //    never a zero-length block that triggers Mitsubishi M80 P153 cutter-comp alarms.
    // 3. The plunge position immediately before G41 MUST be on the open-air slot centerline
    //    (|Y| ≈ 40.0mm), NOT on the finished wall (|Y| = 39.45 or 40.55mm).
    let mut cur_x = 0.0f64;
    let mut cur_y = 0.0f64;
    let mut g41_count = 0usize;
    let mut g40_count = 0usize;

    for (idx, raw) in gcode.lines().enumerate() {
        let ln = raw.trim();
        if ln.is_empty() || ln.starts_with('(') || ln.starts_with('%') || ln.starts_with('O') {
            continue;
        }
        let code = ln.split('(').next().unwrap_or(ln);
        // Skip header safety block (G21 G17 G40 G49 G80 G90 G94)
        if code.contains("G21") || code.contains("G49") || code.contains("G52") {
            continue;
        }
        let mut nx = cur_x;
        let mut ny = cur_y;
        for tok in code.split_whitespace() {
            if let Some(v) = tok.strip_prefix('X').and_then(|s| s.parse::<f64>().ok()) {
                nx = v;
            } else if let Some(v) = tok.strip_prefix('Y').and_then(|s| s.parse::<f64>().ok()) {
                ny = v;
            }
        }
        let xy_dist = (nx - cur_x).hypot(ny - cur_y);

        if code.contains("G41") || code.contains("G42") {
            g41_count += 1;
            assert!(
                xy_dist >= 0.20,
                "Line {}: G41/G42 startup has near-zero XY displacement ({xy_dist:.4}mm) on `{ln}` (from X{cur_x:.3} Y{cur_y:.3})",
                idx + 1
            );
            assert!(
                (cur_y.abs() - 40.0).abs() <= 0.10,
                "Line {}: Split slot finish must plunge near open-air centerline |Y|=40.0mm, not on wall (got Y={cur_y:.3}) before `{ln}`",
                idx + 1
            );
        } else if code.contains("G40") {
            g40_count += 1;
            assert!(
                xy_dist >= 0.20,
                "Line {}: G40 cancel has near-zero XY displacement ({xy_dist:.4}mm) on `{ln}` (from X{cur_x:.3} Y{cur_y:.3})",
                idx + 1
            );
            assert!(
                (ny.abs() - 40.0).abs() <= 0.10,
                "Line {}: Split slot finish G40 cancel must pull back to open-air centerline |Y|=40.0mm (got Y={ny:.3}) on `{ln}`",
                idx + 1
            );
        }

        cur_x = nx;
        cur_y = ny;
    }

    assert!(
        g41_count >= 4 && g41_count == g40_count,
        "Expected balanced G41/G40 wear-comp passes across Stage 1A/1B split slots, got g41={g41_count}, g40={g40_count}"
    );
}
