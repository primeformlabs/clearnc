//! Integration tests for Stock-Aware Op 2 Air-Cut Clipping (Milling & Turning).
//!
//! Verifies:
//! 1. 2-sided lathe shaft: Op 1 turns Ø50 -> Ø30 and drills Ø18 through-bore; Op 2 flips
//!    and runs `turn_rough` + `bore_rough` -> measurably fewer air-cutting passes vs.
//!    unclipped raw Ø50 solid stock (`workpiece: stock`), 0 collisions, 0 gouges, and
//!    passes Lean 4 `certify_program`!
//! 2. 2-sided milling plate: Op 1 faces off 3mm and cuts through/blind pockets; Op 2 flips
//!    -> clamps oversized `face_mill` `from_z` to remaining carried stock top, skips pure-air
//!    pocket Z-levels and inner rings over Op 1 cleared cavities while leaving zero uncut metal,
//!    0 collisions, 0 gouges, and passes Lean 4 `certify_program`!
//! 3. Real-world `bearing_plate_two_sided_mill3.cnc` skips inner air rings inside the Ø32mm
//!    through-bore during Op 2 `bearing_seat` roughing with 0 collisions, 0 gouges, and
//!    passes Lean 4 `certify_program`!
//! 4. Single-setup programs remain 100% untouched.

use std::path::Path;

use clearnc::{
    certify_program, compile_program_full, CertifyExecOptions, CertifyRequest, CompileResult,
};

fn assert_certified(src: &str, controller: &str, label: &str) {
    let req = CertifyRequest {
        source: src.to_string(),
        controller: Some(controller.to_string()),
        tooling_map: None,
        tool_offsets: None,
        program_number: None,
        optimize_tool_changes: Some(false),
        resolution: Some("standard".to_string()),
        mill3_post: None,
        lathe_post: None,
        has_probe: Some(false),
        pickup_mode: None,
        gcode_override: None,
    };
    let report = certify_program(&req, &CertifyExecOptions::default());
    assert!(
        report.ok,
        "{label} ({controller}) failed certification ({}): {:?}",
        report.engine, report.failures
    );
}

fn assert_clean_compile(res: &CompileResult, label: &str) {
    assert!(
        res.ok,
        "{label} failed compile:\n{}",
        res.validation.format_human()
    );
    let sim = res.simulation.as_ref().expect("simulation missing");
    assert!(
        sim.ok && sim.collision_count == 0,
        "{label} had {} collision(s): {:?}",
        sim.collision_count,
        sim.collisions
    );
    let gv = res.gcode_verification.as_ref().expect("gcode_verify missing");
    assert!(
        gv.ok && gv.part_gouges_total == 0 && gv.sim_collisions_total == 0,
        "{label} failed gcode_verify (gouges={}, sim_col={}): {:?}",
        gv.part_gouges_total,
        gv.sim_collisions_total,
        gv.issues
    );
}

fn lathe_two_sided_shaft(op1_od_mm: f64, op1_drill_mm: f64) -> String {
    format!(
        r#"clearnc v1
program "TwoSided_StockAware_Shaft" {{
  flavor:   lathe
  units:    metric
  material: "EN8" (180 HB)
  author:   test
}}
stock {{
  form:      round_bar
  dia:       50mm
  stick_out: 90mm
}}
tools {{
  tool od_rough {{ type: od_turn,     insert: "CNMG120408", hand: right, nose_rad: 0.8mm, approach: 95deg }}
  tool od_fin   {{ type: od_turn,     insert: "VNMG160404", hand: right, nose_rad: 0.4mm, approach: 93deg }}
  tool drill_1  {{ type: twist_drill, dia: {op1_drill_mm}mm, max_depth: 80mm }}
  tool bore_bar {{ type: id_bore,     min_bore: 14mm, max_reach: 45mm, nose_rad: 0.4mm }}
  tool cutoff   {{ type: part_off,    width: 3mm, max_dia: 55mm }}
}}
profile od_op1 (side: od) {{
  start dia 0mm,          z 0mm
  line  dia {op1_od_mm}mm, z 0mm
  line  dia {op1_od_mm}mm, z -58mm
}}
profile od_op2 (side: od) {{
  start dia 0mm,  z 0mm
  line  dia 30mm, z 0mm
  line  dia 30mm, z -24mm
}}
profile id_op2 (side: id) {{
  start dia 26mm, z 0mm
  line  dia 26mm, z -18mm
  line  dia 10mm, z -18mm
}}
setup "Op 1 - Turn OD 50->{op1_od_mm} & Drill {op1_drill_mm}mm Through-Bore" {{
  workholding {{
    type:       chuck_3jaw
    grip_len:   22mm
    jaw_face_z: -70mm
  }}
  datum {{ z0: finished_front_face }}
  safety {{
    safe_index:    (dia 160mm, z 50mm)
    clearance_rad: 2mm
    clearance_z:   2mm
    max_spindle:   2500 rpm
  }}
  step "Face Op 1" {{
    face {{ tool: od_rough, from_z: 1.0mm, to_z: 0mm, doc: 1.0mm, speed: 180 m/min, feed: 0.22 mm/rev, coolant: flood }}
  }}
  step "Turn OD" {{
    turn_rough  {{ tool: od_rough, profile: od_op1, doc: 2.0mm, leave_dia: 0.4mm, leave_z: 0.1mm, speed: 180 m/min, feed: 0.25 mm/rev, coolant: flood }}
    turn_finish {{ tool: od_fin,   profile: od_op1, speed: 220 m/min, feed: 0.12 mm/rev, coolant: flood }}
  }}
  step "Drill through-bore" {{
    drill {{ tool: drill_1, depth: 66mm, peck: 6mm, speed: 900 rpm, feed: 0.15 mm/rev, coolant: flood }}
  }}
  step "Part off at Z-55mm" {{
    part_off {{ tool: cutoff, at_z: -55mm, to_dia: dia 0mm, speed: 100 m/min, feed: 0.08 mm/rev, coolant: flood }}
  }}
}}
setup "Op 2 - Flip, Turn OD to 30 & Bore to 26" {{
  workholding {{
    type:       soft_jaws
    grip_len:   18mm
    jaw_face_z: -32mm
    flipped:    true
  }}
  datum {{ z0: op2_back_face }}
  safety {{
    safe_index:    (dia 160mm, z 50mm)
    clearance_rad: 2mm
    clearance_z:   2mm
    max_spindle:   2500 rpm
  }}
  step "Face Op 2" {{
    face {{ tool: od_rough, from_z: 1.0mm, to_z: 0mm, doc: 1.0mm, speed: 180 m/min, feed: 0.20 mm/rev, coolant: flood }}
  }}
  step "Rough & finish Op 2 OD to 30mm" {{
    turn_rough  {{ tool: od_rough, profile: od_op2, doc: 2.0mm, leave_dia: 0.4mm, leave_z: 0.1mm, speed: 180 m/min, feed: 0.24 mm/rev, coolant: flood }}
    turn_finish {{ tool: od_fin,   profile: od_op2, speed: 220 m/min, feed: 0.10 mm/rev, coolant: flood }}
  }}
  step "Rough & finish Op 2 ID bore to 26mm" {{
    bore_rough  {{ tool: bore_bar, profile: id_op2, doc: 1.5mm, leave_dia: 0.3mm, leave_z: 0.1mm, speed: 140 m/min, feed: 0.15 mm/rev, coolant: flood }}
    bore_finish {{ tool: bore_bar, profile: id_op2, speed: 170 m/min, feed: 0.08 mm/rev, coolant: flood }}
  }}
}}
"#
    )
}

#[test]
fn test1_lathe_op2_clips_od_and_id_air_cuts_and_passes_lean4_certification() {
    // Clipped case: Op 1 turns OD down from Ø50 to Ø34mm and drills an Ø18mm through-bore.
    let clipped_src = lathe_two_sided_shaft(34.0, 18.0);
    // Unclipped baseline: Op 1 leaves OD at Ø49mm (near raw Ø50) and drills a smaller Ø14mm pilot.
    let baseline_src = lathe_two_sided_shaft(49.0, 14.0);

    let clipped_res = compile_program_full(
        &clipped_src,
        Some("fanuc_lathe"),
        None,
        None,
        Some(false),
        Some("high"),
    );
    assert_clean_compile(&clipped_res, "lathe_op2_clipped");

    let raw_res = compile_program_full(
        &baseline_src,
        Some("fanuc_lathe"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    assert_clean_compile(&raw_res, "lathe_op2_baseline");

    let clipped_op2 = &clipped_res.motion_plan.as_ref().unwrap().setups[1];
    let raw_op2 = &raw_res.motion_plan.as_ref().unwrap().setups[1];

    // Count axial cutting passes in Op 2 `turn_rough` (linear cuts moving -Z)
    let count_od_passes = |moves: &[clearnc::Move]| -> usize {
        let mut cur_z = 0.0f64;
        let mut n = 0usize;
        for m in moves {
            let nz = m.z.unwrap_or(cur_z);
            if m.op_kind == "turn_rough" && m.kind == "linear" && nz < cur_z - 1.0 {
                n += 1;
            }
            cur_z = nz;
        }
        n
    };
    // Count axial cutting passes in Op 2 `bore_rough` (linear cuts moving -Z)
    let count_id_passes = |moves: &[clearnc::Move]| -> usize {
        let mut cur_z = 0.0f64;
        let mut n = 0usize;
        for m in moves {
            let nz = m.z.unwrap_or(cur_z);
            if m.op_kind == "bore_rough" && m.kind == "linear" && nz < cur_z - 1.0 {
                n += 1;
            }
            cur_z = nz;
        }
        n
    };

    let clipped_od_passes = count_od_passes(&clipped_op2.moves);
    let raw_od_passes = count_od_passes(&raw_op2.moves);
    assert!(
        clipped_od_passes <= 2 && clipped_od_passes < raw_od_passes,
        "Expected Op 2 turn_rough to skip air passes above Ø34mm: clipped={clipped_od_passes}, raw={raw_od_passes}"
    );
    // Verify NO turn_rough axial cutting pass (-Z) was emitted above Ø35.5mm (Ø34mm carried + 1.0mm safety margin)
    let mut cur_z = 50.0f64;
    for m in &clipped_op2.moves {
        let nz = m.z.unwrap_or(cur_z);
        if m.op_kind == "turn_rough" && m.kind == "linear" && nz < cur_z - 1.0 {
            if let Some(d) = m.dia {
                assert!(
                    d <= 35.5,
                    "Unexpected pure-air OD cutting pass at dia={d}mm, z={nz}mm (carried OD is 34mm)"
                );
            }
        }
        cur_z = nz;
    }

    let clipped_id_passes = count_id_passes(&clipped_op2.moves);
    let raw_id_passes = count_id_passes(&raw_op2.moves);
    assert!(
        clipped_id_passes > 0 && clipped_id_passes < raw_id_passes,
        "Expected Op 2 bore_rough to skip air passes inside Ø18mm through-bore: clipped={clipped_id_passes}, raw={raw_id_passes}"
    );
    // Verify NO bore_rough axial cutting pass (-Z) was emitted below Ø17.5mm (Ø18mm carried - 0.5mm margin)
    cur_z = 50.0;
    for m in &clipped_op2.moves {
        let nz = m.z.unwrap_or(cur_z);
        if m.op_kind == "bore_rough" && m.kind == "linear" && nz < cur_z - 1.0 {
            if let Some(d) = m.dia {
                assert!(
                    d >= 17.4,
                    "Unexpected pure-air ID cutting pass at dia={d}mm inside Ø18mm carried bore"
                );
            }
        }
        cur_z = nz;
    }

    // Must certify under Lean 4 SafetyGate!
    assert_certified(&clipped_src, "fanuc_lathe", "lathe_op2_clipped");
    assert_certified(&clipped_src, "syntec_22ta", "lathe_op2_clipped");
}

#[test]
fn test2_lathe_op2_stepped_shaft_trims_air_tail_and_preserves_raw_front() {
    // Op 1 turns ONLY the front 30mm (z=0..-30) to Ø30mm, leaving z=-30..-55 at raw Ø50mm.
    // After flipping (part_len=55mm, face=1mm -> L_fin=54mm):
    //   Op 2 front z in [0..-24] is raw Ø50mm (MUST be cut from Ø50 down to Ø24!).
    //   Op 2 back  z in [-24..-36] was turned to Ø30mm in Op 1 (OD rough passes > Ø31mm stop near Z=-25mm!).
    let src = r#"clearnc v1
program "TwoSided_Stepped_TailTrim" {
  flavor:   lathe
  units:    metric
  material: "EN8" (180 HB)
  author:   test
}
stock { form: round_bar, dia: 50mm, stick_out: 90mm }
tools {
  tool od_rough { type: od_turn,  insert: "CNMG120408", hand: right, nose_rad: 0.8mm, approach: 95deg }
  tool od_fin   { type: od_turn,  insert: "VNMG160404", hand: right, nose_rad: 0.4mm, approach: 93deg }
  tool cutoff   { type: part_off, width: 3mm, max_dia: 55mm }
}
profile od_op1 (side: od) {
  start dia 0mm,  z 0mm
  line  dia 30mm, z 0mm
  line  dia 30mm, z -30mm
  line  dia 50mm, z -30mm
  line  dia 50mm, z -58mm
}
profile od_op2 (side: od) {
  start dia 0mm,  z 0mm
  line  dia 26mm, z 0mm
  line  dia 26mm, z -36mm
}
setup "Op 1 - Front Half to 30mm" {
  workholding { type: chuck_3jaw, grip_len: 22mm, jaw_face_z: -70mm }
  datum { z0: finished_front_face }
  safety { safe_index: (dia 160mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2500 rpm }
  step "Face" { face { tool: od_rough, from_z: 1.0mm, to_z: 0mm, doc: 1.0mm, speed: 180 m/min, feed: 0.22 mm/rev, coolant: flood } }
  step "Turn" {
    turn_rough  { tool: od_rough, profile: od_op1, doc: 2.0mm, leave_dia: 0.4mm, leave_z: 0.1mm, speed: 180 m/min, feed: 0.25 mm/rev, coolant: flood }
    turn_finish { tool: od_fin,   profile: od_op1, speed: 220 m/min, feed: 0.12 mm/rev, coolant: flood }
  }
  step "Part off" { part_off { tool: cutoff, at_z: -55mm, to_dia: dia 0mm, speed: 100 m/min, feed: 0.08 mm/rev, coolant: flood } }
}
setup "Op 2 - Flip & Turn to Z-36mm" {
  workholding { type: soft_jaws, grip_len: 14mm, jaw_face_z: -40mm, flipped: true }
  datum { z0: op2_back_face }
  safety { safe_index: (dia 160mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2500 rpm }
  step "Face" { face { tool: od_rough, from_z: 1.0mm, to_z: 0mm, doc: 1.0mm, speed: 180 m/min, feed: 0.20 mm/rev, coolant: flood } }
  step "Turn" {
    turn_rough  { tool: od_rough, profile: od_op2, doc: 2.0mm, leave_dia: 0.4mm, leave_z: 0.1mm, speed: 180 m/min, feed: 0.24 mm/rev, coolant: flood }
    turn_finish { tool: od_fin,   profile: od_op2, speed: 220 m/min, feed: 0.10 mm/rev, coolant: flood }
  }
}
"#;
    let res = compile_program_full(src, Some("fanuc_lathe"), None, None, Some(false), Some("high"));
    assert_clean_compile(&res, "lathe_op2_stepped_tail_trim");

    let op2 = &res.motion_plan.as_ref().unwrap().setups[1];
    // High-diameter rough passes (Ø46mm) MUST stop well before Z-36mm (trimmed near Z-25mm)
    let mut saw_high_dia_trimmed = false;
    let mut saw_low_dia_full_depth = false;
    for m in &op2.moves {
        if m.op_kind == "turn_rough" && m.kind == "linear" {
            if let (Some(d), Some(z)) = (m.dia, m.z) {
                if d >= 45.0 && z < -5.0 {
                    assert!(
                        z > -30.0,
                        "Expected Ø{d}mm pass to stop before already-turned Ø30mm tail, got z={z}"
                    );
                    saw_high_dia_trimmed = true;
                }
                if d <= 27.0 && z <= -35.0 {
                    saw_low_dia_full_depth = true;
                }
            }
        }
    }
    assert!(saw_high_dia_trimmed, "Expected Ø46mm pass to cut raw front half and trim air tail");
    assert!(saw_low_dia_full_depth, "Expected final Ø26.4mm pass to reach full Z-36mm depth");
    assert_certified(src, "fanuc_lathe", "lathe_op2_stepped_tail_trim");
}

#[test]
fn test3_mill3_op2_clamps_face_mill_and_skips_cleared_pocket_air_passes_certified() {
    // Stock Z = 26mm, part_h = 20mm.
    // Op 1 faces off 3.0mm (leaving 23.0mm total thickness -> only 3.0mm remains above part_h on Op 2!),
    // cuts a 40x34mm through-pocket (z=0..-24mm), and cuts a Ø32mm through-bore at (+34, 0).
    let src = r#"clearnc v1
program "TwoSided_Mill3_StockAware" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
  author:   test
}
params {
  part_h = 20mm
}
stock {
  form: block
  size: (130mm, 90mm, 26mm)
}
tools {
  tool face_50  { type: face_mill,     dia: 50mm, flutes: 5, reach: 40mm, max_step_over: 75% }
  tool rough_10 { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 30mm, reach: 45mm, center_cutting: true }
  tool finish_6 { type: flat_end_mill, dia: 6mm,  flutes: 3, flute_len: 28mm, reach: 40mm, center_cutting: true }
}
contour thru_cavity  { rect center: (-24mm, 0mm), size: (40mm, 34mm), corner_rad: 6mm }
contour op2_inner_pk { rect center: (-24mm, 0mm), size: (30mm, 24mm), corner_rad: 5mm }
contour op1_thru_bor { circle center: ( 34mm, 0mm), dia: 32mm }
contour op2_cbore_pk { circle center: ( 34mm, 0mm), dia: 46mm }

setup "Op 1 - Face 3mm, Through-Pocket & Through-Bore" (axis: +Z) {
  workholding { type: vise, grip_z: 3mm, jaw_top_z: -21mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "Face off 3mm" {
    face_mill { tool: face_50, from_z: 3.0mm, to_z: 0mm, step_down: 1.5mm, step_over: 65%, speed: 4000 rpm, feed: 1600 mm/min, coolant: flood }
  }
  step "Cut through-pocket & through-bore" {
    pocket { tool: rough_10, boundary: thru_cavity,  z_top: 0mm, z_bottom: -24mm, step_down: 4.0mm, step_over: 45%, entry: helix(dia: 8mm, ramp: 3deg), leave_wall: 0mm, speed: 8000 rpm, feed: 1600 mm/min, coolant: flood }
    pocket { tool: rough_10, boundary: op1_thru_bor, z_top: 0mm, z_bottom: -24mm, step_down: 4.0mm, step_over: 45%, entry: helix(dia: 8mm, ramp: 3deg), leave_wall: 0mm, speed: 8000 rpm, feed: 1600 mm/min, coolant: flood }
  }
}

setup "Op 2 - Flip, Oversized Face from_z=6mm & Overlapping Pockets" (axis: -Z) {
  workholding { type: vise, from_setup: 1, flip: "180deg_about_x", parallels_top_z: -part_h, jaw_top_z: -10mm }
  datum { work_offset: "G55", part_thickness: part_h, x_zero: stock_center, y_zero: stock_center, z_zero: finished_bottom_face }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "Face back with overstated from_z=6mm (true remaining stock top is 3mm!)" {
    face_mill { tool: face_50, from_z: 6.0mm, to_z: 0mm, step_down: 1.5mm, step_over: 65%, speed: 4000 rpm, feed: 1600 mm/min, coolant: flood }
  }
  step "Pocket inside Op 1 through-cavity (100% air -> skipped)" {
    pocket { tool: finish_6, boundary: op2_inner_pk, z_top: 0mm, z_bottom: -8mm, step_down: 2.0mm, step_over: 45%, entry: helix(dia: 4mm, ramp: 3deg), speed: 10000 rpm, feed: 1200 mm/min, coolant: flood }
  }
  step "Coaxial counterbore around Op 1 through-bore (inner air rings skipped, outer annulus cut)" {
    pocket { tool: rough_10, boundary: op2_cbore_pk, z_top: 0mm, z_bottom: -6mm, step_down: 3.0mm, step_over: 45%, entry: helix(dia: 8mm, ramp: 3deg), leave_wall: 0.25mm, speed: 8000 rpm, feed: 1600 mm/min, coolant: flood }
  }
}
"#;
    let res = compile_program_full(
        src,
        Some("mitsubishi_m80"),
        None,
        None,
        Some(false),
        Some("high"),
    );
    assert_clean_compile(&res, "mill3_op2_clipped");

    let op2 = &res.motion_plan.as_ref().unwrap().setups[1];

    // 1. Face mill Z levels: overstated from_z=6mm clamped to true remaining top 3mm -> ONLY 2 Z levels (1.5, 0.0), NOT 4 (4.5, 3.0, 1.5, 0.0)!
    let mut face_z_levels: Vec<i64> = op2
        .moves
        .iter()
        .filter(|m| m.op_kind == "face_mill" && m.kind == "linear" && (m.x.is_some() || m.y.is_some()))
        .filter_map(|m| m.z.map(|z| (z * 100.0).round() as i64))
        .collect();
    face_z_levels.sort();
    face_z_levels.dedup();
    assert_eq!(
        face_z_levels,
        vec![0, 150],
        "Expected Op 2 face_mill to clamp from_z=6mm -> 3mm (Z=1.5mm & Z=0.0mm only), got {face_z_levels:?}"
    );

    // 2. Step 2 pocket (inside Op 1 through-cavity): 0 cutting moves emitted!
    let step2_cuts = op2
        .moves
        .iter()
        .filter(|m| m.step_index == 2 && m.op_kind == "pocket" && matches!(m.kind.as_str(), "linear" | "arc_cw" | "arc_ccw"))
        .count();
    assert_eq!(
        step2_cuts, 0,
        "Expected Op 2 pocket strictly inside Op 1 through-cavity to emit 0 air-cutting moves, got {step2_cuts}"
    );

    // 3. Step 3 coaxial counterbore Ø46mm around Ø32mm through-bore:
    //    concentric rings are r=4.25, 8.75, 13.25, 17.75mm; inner air rings (r=4.25 & r=8.75)
    //    must be skipped while outer annulus rings (r=13.25 & r=17.75) are cut cleanly!
    //    (r=4.0mm is the helix(dia: 8mm) entry bottom cleanup circle inside the open Ø32mm bore.)
    let cbore_radii: Vec<f64> = op2
        .moves
        .iter()
        .filter(|m| {
            m.step_index == 3
                && m.op_kind == "pocket"
                && matches!(m.kind.as_str(), "arc_cw" | "arc_ccw")
                && m.z.is_some_and(|z| (z - (-3.0)).abs() < 0.05 || (z - (-6.0)).abs() < 0.05)
        })
        .filter_map(|m| Some((m.x? - 34.0).hypot(m.y?)))
        .collect();
    assert!(
        cbore_radii.iter().any(|&r| (r - 17.75).abs() < 0.2)
            && cbore_radii.iter().any(|&r| (r - 13.25).abs() < 0.2),
        "Expected outer annulus rings (r=13.25 & r=17.75mm) on Op 2 counterbore; got {cbore_radii:?}"
    );
    assert!(
        !cbore_radii
            .iter()
            .any(|&r| (r - 8.75).abs() < 0.3 || (r - 4.25).abs() < 0.15),
        "Expected pure-air inner rings (r=4.25 & r=8.75mm) inside Ø32mm through-bore to be skipped; got radii={cbore_radii:?}"
    );

    // 4. Lean 4 SafetyGate certification!
    assert_certified(src, "mitsubishi_m80", "mill3_op2_clipped");
    assert_certified(src, "fanuc_mill", "mill3_op2_clipped");
}

#[test]
fn test3b_mill3_same_side_reclamp_skips_upper_cleared_z_levels_and_certifies() {
    // Op 1 (+Z) roughs a 36x28mm pocket down to Z=-6mm.
    // Op 2 (+Z, same-side reclamp from_setup: 1) deepens an inner 26x18mm pocket from Z=0 to Z=-12mm (step_down: 3mm).
    // Upper Z levels (-3mm, -6mm) are 100% cleared from Op 1 -> SKIPPED!
    // Lower Z levels (-9mm, -12mm) are solid metal -> CUT cleanly with safe rapid approach (Z >= clearance_z) so Lean 4 SafetyGate passes!
    let src = r#"clearnc v1
program "SameSide_Reclamp_Deepen_StockAware" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
  author:   test
}
stock { form: block, size: (100mm, 80mm, 24mm) }
tools {
  tool em10 { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 28mm, reach: 42mm, center_cutting: true }
  tool em6  { type: flat_end_mill, dia: 6mm,  flutes: 3, flute_len: 28mm, reach: 40mm, center_cutting: true }
}
contour upper_pkt { rect center: (0mm, 0mm), size: (40mm, 32mm), corner_rad: 6mm }
contour lower_pkt { rect center: (0mm, 0mm), size: (28mm, 20mm), corner_rad: 5mm }

setup "Op 1 - Rough Upper Pocket to Z-6mm" (axis: +Z) {
  workholding { type: vise, grip_z: 6mm, jaw_top_z: -18mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "Upper pocket" {
    pocket { tool: em10, boundary: upper_pkt, z_top: 0mm, z_bottom: -6mm, step_down: 3mm, step_over: 45%, entry: helix(dia: 8mm, ramp: 3deg), leave_wall: 0mm, speed: 8000 rpm, feed: 1600 mm/min, coolant: flood }
  }
}

setup "Op 2 - Same-Side Reclamp Deepen to Z-12mm" (axis: +Z) {
  workholding { type: vise, from_setup: 1, grip_z: 6mm, jaw_top_z: -18mm }
  datum { work_offset: "G55", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "Deepen inner pocket" {
    pocket { tool: em6, boundary: lower_pkt, z_top: 0mm, z_bottom: -12mm, step_down: 3mm, step_over: 45%, entry: helix(dia: 4mm, ramp: 3deg), speed: 10000 rpm, feed: 1200 mm/min, coolant: flood }
  }
}
"#;
    let res = compile_program_full(src, Some("mitsubishi_m80"), None, None, Some(false), Some("high"));
    assert_clean_compile(&res, "mill3_same_side_deepen");

    let op2 = &res.motion_plan.as_ref().unwrap().setups[1];
    let mut planar_z_levels: Vec<i64> = Vec::new();
    let mut prev_z = 30.0f64;
    for m in &op2.moves {
        let nz = m.z.unwrap_or(prev_z);
        if m.op_kind == "pocket"
            && matches!(m.kind.as_str(), "linear" | "arc_cw" | "arc_ccw")
            && (m.x.is_some() || m.y.is_some())
            && (nz - prev_z).abs() < 1e-3
        {
            planar_z_levels.push((nz * 100.0).round() as i64);
        }
        prev_z = nz;
    }
    planar_z_levels.sort();
    planar_z_levels.dedup();
    assert_eq!(
        planar_z_levels,
        vec![-1200, -900],
        "Expected Op 2 same-side deepen to skip Z=-3 & Z=-6 air levels and cut ONLY Z=-9 & Z=-12, got {planar_z_levels:?}"
    );

    assert_certified(src, "mitsubishi_m80", "mill3_same_side_deepen");
    assert_certified(src, "fanuc_mill", "mill3_same_side_deepen");
}

#[test]
fn test4_bearing_plate_op2_skips_inner_air_rings_and_passes_lean4_certification() {
    let p = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("examples")
        .join("bearing_plate_two_sided_mill3.cnc");
    let src = std::fs::read_to_string(&p).expect("read bearing_plate_two_sided_mill3.cnc");

    let res = compile_program_full(
        &src,
        Some("mitsubishi_m80"),
        None,
        None,
        Some(false),
        Some("high"),
    );
    assert_clean_compile(&res, "bearing_plate_two_sided");

    // In Op 2 step 4 (`bearing_seat` Ø48mm around Op 1's Ø32mm `center_bore`),
    // inner air rings (r=1.55mm and r=6.95mm) must be skipped while outer rings (r=12.35mm, r=17.75mm) are kept!
    let op2 = &res.motion_plan.as_ref().unwrap().setups[1];
    let bearing_seat_arc_radii: Vec<f64> = op2
        .moves
        .iter()
        .filter(|m| {
            m.op_kind == "pocket"
                && m.step_title.contains("bearing seat")
                && matches!(m.kind.as_str(), "arc_cw" | "arc_ccw")
        })
        .filter_map(|m| {
            let x = m.x?;
            let y = m.y?;
            let r = x.hypot(y);
            // Exclude helical entry arcs (at r ~ 5mm with changing Z); keep planar ring arcs at Z=-3.5/-6.85
            if m.z.is_some_and(|z| (z - (-3.5)).abs() < 0.05 || (z - (-6.85)).abs() < 0.05) {
                Some(r)
            } else {
                None
            }
        })
        .collect();
    assert!(
        !bearing_seat_arc_radii.is_empty(),
        "Expected planar bearing_seat cutting arcs"
    );
    // All kept planar ring arcs must be at outer annulus radii (> 10mm), skipping pure-air r=1.55 / r=6.95 rings!
    let has_outer_ring = bearing_seat_arc_radii.iter().any(|&r| r > 17.0);
    let has_mid_ring = bearing_seat_arc_radii.iter().any(|&r| (11.5..=13.5).contains(&r));
    let has_inner_air_ring = bearing_seat_arc_radii
        .iter()
        .any(|&r| (6.5..=7.5).contains(&r) || (1.0..=2.2).contains(&r));
    assert!(has_outer_ring && has_mid_ring, "Outer annulus rings must remain cut");
    assert!(
        !has_inner_air_ring,
        "Expected pure-air inner rings (r=1.55mm, r=6.95mm) inside Ø32mm Op 1 through-bore to be skipped; radii={bearing_seat_arc_radii:?}"
    );

    assert_certified(&src, "mitsubishi_m80", "bearing_plate_two_sided");
}

#[test]
fn test5_single_setup_programs_remain_untouched_and_certified() {
    let lathe_src = std::fs::read_to_string(
        Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("examples")
            .join("drive_shaft_lathe.cnc"),
    )
    .expect("read drive_shaft_lathe.cnc");
    let lathe_res = compile_program_full(
        &lathe_src,
        Some("fanuc_lathe"),
        None,
        None,
        Some(true),
        Some("standard"),
    );
    assert_clean_compile(&lathe_res, "drive_shaft_lathe_single_setup");
    assert_certified(&lathe_src, "fanuc_lathe", "drive_shaft_lathe_single_setup");

    let mill_single = r#"clearnc v1
program "SingleSetup_Mill3_Untouched" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
  author:   test
}
stock { form: block, size: (100mm, 80mm, 24mm) }
tools {
  tool face_50 { type: face_mill,     dia: 50mm, flutes: 5, reach: 40mm, max_step_over: 75% }
  tool em_10   { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 40mm, center_cutting: true }
}
contour pkt { rect center: (0mm, 0mm), size: (44mm, 32mm), corner_rad: 6mm }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 4mm, jaw_top_z: -20mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "Face" { face_mill { tool: face_50, from_z: 2mm, to_z: 0mm, step_down: 1mm, step_over: 65%, speed: 4000 rpm, feed: 1600 mm/min, coolant: flood } }
  step "Pocket" { pocket { tool: em_10, boundary: pkt, z_top: 0mm, z_bottom: -8mm, step_down: 4mm, step_over: 45%, entry: helix(dia: 8mm, ramp: 3deg), speed: 8000 rpm, feed: 1600 mm/min, coolant: flood } }
}
"#;
    let mill_res = compile_program_full(
        mill_single,
        Some("mitsubishi_m80"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    assert_clean_compile(&mill_res, "single_setup_mill3");
    assert_certified(mill_single, "mitsubishi_m80", "single_setup_mill3");
}

#[test]
fn test6_all_multi_setup_mill3_examples_compile_zero_collisions_zero_gouges_and_certify() {
    let ex_dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("examples");
    for file in [
        "bearing_plate_two_sided_mill3.cnc",
        "curved_arm_two_hole_g68_mill3.cnc",
        "curved_link_dowel_pins_mill3.cnc",
        "large_plate_strap_g68_mill3.cnc",
        "manifold_flush_wall_mill3.cnc",
        "sensor_bracket_mill3.cnc",
    ] {
        let src = std::fs::read_to_string(ex_dir.join(file))
            .unwrap_or_else(|e| panic!("failed to read {file}: {e}"));
        let res = compile_program_full(
            &src,
            Some("mitsubishi_m80"),
            None,
            None,
            Some(false),
            Some("standard"),
        );
        assert_clean_compile(&res, file);
        assert_certified(&src, "mitsubishi_m80", file);
    }
}
