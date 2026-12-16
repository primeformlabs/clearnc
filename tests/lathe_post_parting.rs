use clearnc::certify::{certify_program, CertifyExecOptions, CertifyRequest};
use clearnc::compiler_lathe::compile_lathe;
use clearnc::diagnostics::ValidationReport;
use clearnc::exact_session::{parse_exact_frame_binary, ExactSessionOptions, ExactSimSession};
use clearnc::expander::expand_program;
use clearnc::parse;
use clearnc::simulate::{simulate_program, LatheSimData};
use clearnc::compile_program_full;

fn sample_at_z(lathe: &LatheSimData, zq: f64) -> (f64, f64) {
    let idx = lathe
        .z_bins
        .iter()
        .enumerate()
        .min_by(|(_, a), (_, b)| ((*a) - zq).abs().partial_cmp(&((*b) - zq).abs()).unwrap())
        .unwrap()
        .0;
    (lathe.initial_od_r[idx], lathe.initial_id_r[idx])
}

fn sample_final_at_z(lathe: &LatheSimData, zq: f64) -> (f64, f64) {
    let idx = lathe
        .z_bins
        .iter()
        .enumerate()
        .min_by(|(_, a), (_, b)| ((*a) - zq).abs().partial_cmp(&((*b) - zq).abs()).unwrap())
        .unwrap()
        .0;
    (lathe.final_od_r[idx], lathe.final_id_r[idx])
}

#[test]
fn op1_part_off_to_op2_flipped_carries_stepped_od_and_bore_without_raw_stock_reset() {
    let src = r#"clearnc v1
program "Stepped_Bushing_Op1_Op2" {
  flavor: lathe
  units: metric
  material: "EN8"
}
stock {
  form: round_bar
  dia: 50mm
  stick_out: 80mm
}
tools {
  tool od_r   { type: od_turn, insert: "CNMG120408", hand: right, nose_rad: 0.8mm }
  tool od_f   { type: od_turn, insert: "DNMG150404", hand: right, nose_rad: 0.4mm }
  tool dr16   { type: twist_drill, dia: 16mm, max_depth: 50mm }
  tool bb16   { type: id_bore, min_bore: 14mm, max_reach: 40mm, nose_rad: 0.4mm }
  tool cutoff { type: part_off, width: 3mm, max_dia: 55mm }
}
profile od_op1 (side: od) {
  start dia 0mm, z 0mm
  line  dia 28mm, z 0mm
  line  dia 28mm, z -18mm
  line  dia 40mm, z -18mm
  line  dia 40mm, z -32mm
}
profile od_op2 (side: od) {
  start dia 0mm, z 0mm
  line  dia 34mm, z 0mm
  line  dia 36mm, z -1mm
  line  dia 36mm, z -10mm
}
profile id_op2 (side: id) {
  start dia 20mm, z 0mm
  line  dia 18mm, z -1mm
  line  dia 18mm, z -10mm
}
setup "Op 1 - Front Turn & Part Off" {
  workholding { type: chuck_3jaw, grip_len: 22mm, jaw_face_z: -42mm }
  datum { z0: finished_front_face }
  safety { safe_index: (dia 160mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2500 rpm }
  step "Face Front" {
    face { tool: od_r, from_z: 1.5mm, to_z: 0mm, doc: 1.5mm, speed: 200 m/min, feed: 0.22 mm/rev, coolant: flood }
  }
  step "Rough & Finish OD" {
    turn_rough { tool: od_r, profile: od_op1, doc: 2mm, leave_dia: 0.5mm, leave_z: 0.2mm, speed: 200 m/min, feed: 0.22 mm/rev, coolant: flood }
    turn_finish { tool: od_f, profile: od_op1, speed: 240 m/min, feed: 0.10 mm/rev, coolant: flood }
  }
  step "Through Drill" {
    drill { tool: dr16, depth: 36mm, speed: 1400 rpm, feed: 0.16 mm/rev, coolant: flood }
  }
  step "Part Off" {
    part_off { tool: cutoff, at_z: -32mm, to_dia: dia 0mm, speed: 100 m/min, feed: 0.08 mm/rev, coolant: flood }
  }
}
setup "Op 2 - Flip Back Face, OD & Bore" {
  workholding { type: soft_jaws, grip_len: 24mm, jaw_face_z: -15mm, flipped: true }
  datum { z0: op2_back_face }
  safety { safe_index: (dia 160mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2500 rpm }
  step "Face Back Allowance" {
    face { tool: od_r, from_z: 1mm, to_z: 0mm, doc: 1mm, speed: 200 m/min, feed: 0.20 mm/rev, coolant: flood }
  }
  step "Turn Back OD & Chamfer" {
    turn_rough { tool: od_r, profile: od_op2, doc: 2mm, leave_dia: 0.4mm, leave_z: 0.15mm, speed: 200 m/min, feed: 0.20 mm/rev, coolant: flood }
    turn_finish { tool: od_f, profile: od_op2, speed: 240 m/min, feed: 0.10 mm/rev, coolant: flood }
  }
  step "Bore Back Chamfer" {
    bore_finish { tool: bb16, profile: id_op2, speed: 170 m/min, feed: 0.09 mm/rev, coolant: flood }
  }
}
"#;

    let res = compile_program_full(src, Some("syntec_22ta"), None, Some(7101), Some(false), Some("high"));
    assert!(res.ok, "Expected 0 errors:\n{}", res.validation.format_human());
    let sim = res.simulation.as_ref().expect("simulation present");
    assert!(
        sim.ok && sim.collision_count == 0,
        "Expected 0 simulation collisions, got: {:?}",
        sim.collisions
    );
    let gcv = res.gcode_verification.as_ref().expect("gcode verification present");
    assert!(
        gcv.ok && gcv.sim_collisions_total == 0 && gcv.part_gouges_total == 0,
        "Expected clean G-code verification (0 collisions, 0 gouges), got issues={:?}, gouges={:?}",
        gcv.issues,
        gcv.gouges
    );

    let op2 = sim.setups[1].lathe.as_ref().expect("Op 2 lathe sim data");

    // 1. Back-face allowance zone [0..+1mm] in Op 2 comes from Op 1's [-32..-31mm] (Ø40mm OD, Ø16mm bore)
    let (init_od_alw, init_id_alw) = sample_at_z(op2, 0.5);
    assert!(
        (init_od_alw - 20.0).abs() <= 0.4,
        "Expected Op 2 initial OD in back-face allowance (Z=+0.5) to be ~20.0mm (Ø40), got {init_od_alw}"
    );
    assert!(
        (init_id_alw - 8.0).abs() <= 0.3,
        "Expected Op 2 initial ID in back-face allowance (Z=+0.5) to be ~8.0mm (Ø16), got {init_id_alw}"
    );

    // 2. Exposed front section Z=-6mm in Op 2 maps to Op 1 Z=-25mm -> Ø40mm (R=20mm), NOT raw Ø50mm (R=25mm)
    let (init_od_front, init_id_front) = sample_at_z(op2, -6.0);
    assert!(
        (init_od_front - 20.0).abs() <= 0.4,
        "Expected Op 2 initial OD at Z=-6mm to carry over Op 1 R=20mm (Ø40), got {init_od_front}"
    );
    assert!(
        (init_id_front - 8.0).abs() <= 0.3,
        "Expected Op 2 initial ID at Z=-6mm to carry over Op 1 R=8mm (Ø16), got {init_id_front}"
    );

    // 3. Gripped stepped journal Z=-22mm in Op 2 maps to Op 1 Z=-9mm -> Ø28mm (R=14mm), NOT raw Ø50mm (R=25mm)
    let (init_od_step, init_id_step) = sample_at_z(op2, -22.0);
    assert!(
        (init_od_step - 14.0).abs() <= 0.4,
        "Expected Op 2 initial OD at Z=-22mm to carry over Op 1 R=14mm (Ø28), got {init_od_step}"
    );
    assert!(
        (init_id_step - 8.0).abs() <= 0.3,
        "Expected Op 2 initial ID at Z=-22mm to carry over Op 1 R=8mm (Ø16), got {init_id_step}"
    );

    // 4. Empty space behind the 31mm flipped parted-off piece (Z=-36mm inside deeper jaw bore) MUST be 0.0, NOT raw stock!
    let (init_od_behind, init_id_behind) = sample_at_z(op2, -36.0);
    assert!(
        init_od_behind <= 0.05 && init_id_behind <= 0.05,
        "Expected empty air (0.0) behind flipped parted-off length at Z=-36mm, got OD={init_od_behind}, ID={init_id_behind}"
    );

    // 5. Final Op 2 profile: back-face allowance faced to 0, back OD turned to Ø36mm (R=18mm),
    //    back bore enlarged to Ø18mm (R=9mm), and Op 1's Ø28mm journal preserved!
    let (fin_od_alw, _) = sample_final_at_z(op2, 0.5);
    assert!(fin_od_alw <= 0.05, "Expected Z=+0.5mm faced to 0.0, got {fin_od_alw}");
    let (fin_od_front, fin_id_front) = sample_final_at_z(op2, -6.0);
    assert!(
        (fin_od_front - 18.0).abs() <= 0.4,
        "Expected Op 2 final OD at Z=-6mm to be ~18.0mm (Ø36), got {fin_od_front}"
    );
    assert!(
        (fin_id_front - 9.0).abs() <= 0.3,
        "Expected Op 2 final ID at Z=-6mm to be ~9.0mm (Ø18), got {fin_id_front}"
    );
    let (fin_od_step, fin_id_step) = sample_final_at_z(op2, -22.0);
    assert!(
        (fin_od_step - 14.0).abs() <= 0.4 && (fin_id_step - 8.0).abs() <= 0.3,
        "Expected Op 2 final stepped journal at Z=-22mm to retain Op 1 Ø28 OD / Ø16 ID, got OD={fin_od_step}, ID={fin_id_step}"
    );
}

#[test]
fn op1_part_off_to_op2_without_jaw_face_z_or_part_length_infers_blank_cleanly() {
    let src = r#"clearnc v1
program "Auto_Length_Flip_Op1_Op2" {
  flavor: lathe
  units: metric
  material: "6061"
}
stock {
  form: round_bar
  dia: 48mm
  stick_out: 120mm
}
tools {
  tool od_r   { type: od_turn, insert: "CNMG120408", hand: right, nose_rad: 0.8mm }
  tool cutoff { type: part_off, width: 3mm, max_dia: 55mm }
}
profile od_op1 (side: od) {
  start dia 0mm, z 0mm
  line  dia 24mm, z 0mm
  line  dia 24mm, z -16mm
  line  dia 38mm, z -16mm
  line  dia 38mm, z -30mm
}
profile od_op2 (side: od) {
  start dia 0mm, z 0mm
  line  dia 32mm, z 0mm
  line  dia 32mm, z -8mm
}
setup "Op 1 - Bar Work & Part Off" {
  workholding { type: chuck_3jaw, grip_len: 25mm, jaw_face_z: -50mm }
  datum { z0: finished_front_face }
  safety { safe_index: (dia 150mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 3000 rpm }
  step "Face & Turn" {
    face { tool: od_r, from_z: 1mm, to_z: 0mm, doc: 1mm, speed: 300 m/min, feed: 0.22 mm/rev, coolant: flood }
    turn_rough { tool: od_r, profile: od_op1, doc: 2mm, leave_dia: 0.2mm, leave_z: 0.1mm, speed: 300 m/min, feed: 0.22 mm/rev, coolant: flood }
  }
  step "Part Off" {
    part_off { tool: cutoff, at_z: -30mm, to_dia: dia 0mm, speed: 150 m/min, feed: 0.08 mm/rev, coolant: flood }
  }
}
setup "Op 2 - Flip Without Jaw Face Or Part Length" {
  workholding { type: soft_jaws, flipped: true }
  datum { z0: op2_back_face }
  safety { safe_index: (dia 150mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 3000 rpm }
  step "Face & Turn Back" {
    face { tool: od_r, from_z: 1mm, to_z: 0mm, doc: 1mm, speed: 300 m/min, feed: 0.20 mm/rev, coolant: flood }
    turn_rough { tool: od_r, profile: od_op2, doc: 2mm, leave_dia: 0.0mm, leave_z: 0.0mm, speed: 300 m/min, feed: 0.18 mm/rev, coolant: flood }
  }
}
"#;

    let res = compile_program_full(src, Some("syntec_22ta"), None, Some(7102), Some(false), Some("high"));
    assert!(res.ok, "Expected 0 errors:\n{}", res.validation.format_human());
    let sim = res.simulation.as_ref().expect("simulation present");
    assert!(
        sim.ok && sim.collision_count == 0,
        "Expected 0 simulation collisions, got: {:?}",
        sim.collisions
    );
    let gcv = res.gcode_verification.as_ref().expect("gcode verification present");
    assert!(
        gcv.ok && gcv.sim_collisions_total == 0 && gcv.part_gouges_total == 0,
        "Expected clean G-code verification, got issues={:?}, gouges={:?}",
        gcv.issues,
        gcv.gouges
    );

    let op2 = sim.setups[1].lathe.as_ref().expect("Op 2 lathe sim data");

    // Must NOT allocate 120mm+ phantom bar behind the 29mm parted-off flipped blank!
    assert!(
        op2.z_min_mm >= -35.0 && op2.z_min_mm <= -28.0,
        "Expected Op 2 z_min_mm to tightly fit the 29mm flipped parted-off blank (not -145mm phantom bar), got {}",
        op2.z_min_mm
    );

    // Carried-over OD must match Op 1's turned profile (~19.1mm at front, ~12.1mm at gripped end), NOT raw 24mm!
    let (init_front_od, _) = sample_at_z(op2, -5.0);
    let (init_back_od, _) = sample_at_z(op2, -20.0);
    assert!(
        (init_front_od - 19.1).abs() <= 0.6,
        "Expected Op 2 initial OD at Z=-5mm to carry over Op 1 ~19.1mm, got {init_front_od}"
    );
    assert!(
        (init_back_od - 12.1).abs() <= 0.6,
        "Expected Op 2 initial OD at Z=-20mm to carry over Op 1 ~12.1mm, got {init_back_od}"
    );
}

#[test]
fn op1_part_off_unflipped_op2_and_from_setup_carryover() {
    let src = r#"clearnc v1
program "Unflipped_And_FromSetup_Carryover" {
  flavor: lathe
  units: metric
  material: "6061"
}
stock {
  form: round_bar
  dia: 50mm
  stick_out: 90mm
}
tools {
  tool od_r   { type: od_turn, insert: "CNMG120408", hand: right, nose_rad: 0.8mm }
  tool cutoff { type: part_off, width: 3mm, max_dia: 55mm }
}
profile od_op1 (side: od) {
  start dia 0mm, z 0mm
  line  dia 30mm, z 0mm
  line  dia 30mm, z -26mm
}
profile od_op2 (side: od) {
  start dia 0mm, z 0mm
  line  dia 26mm, z 0mm
  line  dia 26mm, z -10mm
}
profile od_op3 (side: od) {
  start dia 0mm, z 0mm
  line  dia 28mm, z 0mm
  line  dia 28mm, z -8mm
}
setup "Op 1 - Turn & Part Off" {
  workholding { type: chuck_3jaw, grip_len: 22mm, jaw_face_z: -40mm }
  datum { z0: finished_front_face }
  safety { safe_index: (dia 160mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 3000 rpm }
  step "Face & Turn" {
    face { tool: od_r, from_z: 1.5mm, to_z: 0mm, doc: 1.5mm, speed: 280 m/min, feed: 0.20 mm/rev, coolant: flood }
    turn_rough { tool: od_r, profile: od_op1, doc: 2mm, leave_dia: 0.0mm, leave_z: 0.0mm, speed: 280 m/min, feed: 0.20 mm/rev, coolant: flood }
  }
  step "Part Off" {
    part_off { tool: cutoff, at_z: -26mm, to_dia: dia 0mm, speed: 140 m/min, feed: 0.08 mm/rev, coolant: flood }
  }
}
setup "Op 2 - Continue Unflipped" {
  workholding { type: soft_jaws, grip_len: 12mm, jaw_face_z: -14mm, flipped: false }
  datum { z0: finished_front_face }
  safety { safe_index: (dia 160mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 3000 rpm }
  step "Step Down Front" {
    turn_rough { tool: od_r, profile: od_op2, doc: 2mm, leave_dia: 0.0mm, leave_z: 0.0mm, speed: 280 m/min, feed: 0.18 mm/rev, coolant: flood }
  }
}
setup "Op 3 - Branch From Setup 1 Flipped" {
  workholding { type: soft_jaws, grip_len: 12mm, jaw_face_z: -14mm, flipped: true, from_setup: 1 }
  datum { z0: op2_back_face }
  safety { safe_index: (dia 160mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 3000 rpm }
  step "Turn Back From Op 1" {
    turn_rough { tool: od_r, profile: od_op3, doc: 1mm, leave_dia: 0.0mm, leave_z: 0.0mm, speed: 280 m/min, feed: 0.18 mm/rev, coolant: flood }
  }
}
"#;

    let res = compile_program_full(src, Some("syntec_22ta"), None, Some(7103), Some(false), Some("high"));
    assert!(res.ok, "Expected 0 errors:\n{}", res.validation.format_human());
    let sim = res.simulation.as_ref().expect("simulation present");
    assert!(sim.ok && sim.collision_count == 0, "Unexpected collisions: {:?}", sim.collisions);

    // Op 2 unflipped: carries over Ø30mm (R=15mm) across [-26..0], NOT raw Ø50mm (R=25mm)!
    let op2 = sim.setups[1].lathe.as_ref().expect("Op 2 lathe");
    let (op2_init_mid, _) = sample_at_z(op2, -12.0);
    assert!(
        (op2_init_mid - 15.0).abs() <= 0.4,
        "Expected unflipped Op 2 initial OD at Z=-12mm to carry over Op 1 R=15mm (Ø30), got {op2_init_mid}"
    );
    // Op 3 explicitly branches from Setup 1 (`from_setup: 1`): its back end (Z=-20mm -> Op 1 Z=-6mm)
    // must carry over Setup 1's Ø30mm (R=15mm), NOT Setup 2's stepped-down Ø26mm (R=13mm)!
    let op3 = sim.setups[2].lathe.as_ref().expect("Op 3 lathe");
    let (op3_init_back, _) = sample_at_z(op3, -20.0);
    assert!(
        (op3_init_back - 15.0).abs() <= 0.4,
        "Expected Op 3 (from_setup: 1) initial OD at Z=-20mm to match Op 1 R=15mm (not Op 2 R=13mm), got {op3_init_back}"
    );
}

#[test]
fn same_setup_step_after_part_off_retains_machined_cuts_in_snapshots_and_final_profile() {
    // Directly exercise the motion + simulation pipeline when an additional step runs after `part_off`
    // in the same setup (e.g., secondary operation on remaining bar after parting off):
    // step_snapshots and final_od_r must NEVER reset back to raw uncut stock!
    let src = r#"clearnc v1
program "Post_PartOff_Same_Setup_Sim" {
  flavor: lathe
  units: metric
  material: "6061"
}
stock {
  form: round_bar
  dia: 50mm
  stick_out: 80mm
}
tools {
  tool od_r   { type: od_turn, insert: "CNMG120408", hand: right, nose_rad: 0.8mm }
  tool grv3   { type: od_groove, width: 3mm, max_depth: 12mm }
  tool cutoff { type: part_off, width: 3mm, max_dia: 55mm }
}
profile od_p (side: od) {
  start dia 0mm, z 0mm
  line  dia 32mm, z 0mm
  line  dia 32mm, z -28mm
}
setup "Op 1 - Turn, Part Off, Groove Stub" {
  workholding { type: chuck_3jaw, grip_len: 20mm, jaw_face_z: -60mm }
  datum { z0: finished_front_face }
  safety { safe_index: (dia 160mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 3000 rpm }
  step "Face" {
    face { tool: od_r, from_z: 1mm, to_z: 0mm, doc: 1mm, speed: 280 m/min, feed: 0.20 mm/rev, coolant: flood }
  }
  step "Turn OD" {
    turn_rough { tool: od_r, profile: od_p, doc: 2mm, leave_dia: 0.0mm, leave_z: 0.0mm, speed: 280 m/min, feed: 0.20 mm/rev, coolant: flood }
  }
  step "Part Off" {
    part_off { tool: cutoff, at_z: -28mm, to_dia: dia 0mm, speed: 140 m/min, feed: 0.08 mm/rev, coolant: flood }
  }
  step "Post-Part Groove On Remaining Bar" {
    groove { tool: grv3, side: od, z_start: -44mm, width: 3mm, to_dia: dia 36mm, speed: 150 m/min, feed: 0.08 mm/rev, coolant: flood }
  }
}
"#;

    let ast = parse(src).expect("parse ok");
    let mut rep = ValidationReport::default();
    let prog = expand_program(&ast, &mut rep);
    let plan = compile_lathe(&prog);
    let sim = simulate_program(&prog, &plan);
    assert_eq!(sim.setups.len(), 1);
    let op1 = sim.setups[0].lathe.as_ref().expect("Op 1 lathe");

    // Must have 4 monotonically ordered step snapshots (Face, Turn OD, Part Off, Post-Part Groove)
    assert_eq!(
        op1.step_snapshots.len(),
        4,
        "Expected 4 step snapshots, got {}",
        op1.step_snapshots.len()
    );
    for w in op1.step_snapshots.windows(2) {
        assert!(
            w[1].after_segment > w[0].after_segment,
            "Snapshot after_segment must strictly increase: {} -> {}",
            w[0].after_segment,
            w[1].after_segment
        );
    }

    let z_idx = |zq: f64| -> usize {
        op1.z_bins
            .iter()
            .enumerate()
            .min_by(|(_, a), (_, b)| ((*a) - zq).abs().partial_cmp(&((*b) - zq).abs()).unwrap())
            .unwrap()
            .0
    };

    // Snapshot after Part Off (index 2):
    // - Turned section at Z=-14mm must still be R=16mm (Ø32), NOT raw R=25mm
    // - Parting kerf at Z=-29.5mm must be carved to 0.0
    // - Remaining bar at Z=-45.5mm is still raw R=25mm before Step 4
    let snap_po = &op1.step_snapshots[2];
    assert!(
        (snap_po.od_r[z_idx(-14.0)] - 16.0).abs() <= 0.4,
        "Post-part-off snapshot must retain turned OD R=16mm at Z=-14mm, got {}",
        snap_po.od_r[z_idx(-14.0)]
    );
    assert!(
        snap_po.od_r[z_idx(-29.5)] <= 0.05,
        "Post-part-off snapshot must record parting kerf at Z=-29.5mm as 0.0, got {}",
        snap_po.od_r[z_idx(-29.5)]
    );
    assert!(
        (snap_po.od_r[z_idx(-45.5)] - 25.0).abs() <= 0.2,
        "Remaining bar at Z=-45.5mm should still be R=25mm before post-part groove, got {}",
        snap_po.od_r[z_idx(-45.5)]
    );

    // Final profile & Step 4 snapshot after post-part groove:
    // - Turned section at Z=-14mm MUST still be R=16mm (never reset to R=25mm!)
    // - Parting kerf at Z=-29.5mm MUST still be 0.0 (never reset to R=25mm!)
    // - Post-part groove at Z=-45.5mm MUST be carved down to R=18mm (Ø36mm)!
    let (fin_turned, _) = sample_final_at_z(op1, -14.0);
    let (fin_kerf, _) = sample_final_at_z(op1, -29.5);
    let (fin_groove, _) = sample_final_at_z(op1, -45.5);
    assert!(
        (fin_turned - 16.0).abs() <= 0.4,
        "Final OD at Z=-14mm must stay R=16mm after post-part step, got {fin_turned}"
    );
    assert!(
        fin_kerf <= 0.05,
        "Final parting kerf at Z=-29.5mm must stay 0.0 after post-part step, got {fin_kerf}"
    );
    assert!(
        (fin_groove - 18.0).abs() <= 0.4,
        "Post-part groove at Z=-45.5mm must carve to R=18mm (Ø36), got {fin_groove}"
    );
}

#[test]
fn setup_after_parting_can_choose_fresh_stock_instead_of_parted_piece() {
    let src = r#"
clearnc v1
program "POST-PART-CHOICE-STOCK" {
  flavor:   lathe
  units:    metric
  material: "6061-T6"
}
stock { form: round_bar, dia: 50mm, stick_out: 80mm }
tools {
  tool od_r { type: od_turn,  nose_rad: 0.8mm, approach: 95deg, tip_direction: 3 }
  tool d14  { type: twist_drill, dia: 14mm, max_depth: 65mm }
  tool part { type: part_off, width: 3.0mm, max_dia: 55mm }
}
profile od_op1 (side: od) {
  start dia 28mm, z 0mm
  line to dia 28mm, z -22mm
  line to dia 38mm, z -22mm
  line to dia 38mm, z -38mm
}
profile od_op2 (side: od) {
  start dia 44mm, z 0mm
  line to dia 44mm, z -30mm
  line to dia 50mm, z -30mm
}
setup "Op 1 - Turn and Part First Piece" {
  workholding { chuck: hard_3jaw, grip_len: 25mm, jaw_face_z: -80mm }
  datum { z_zero: finished_front_face }
  safety { safe_index: (dia 150mm, z 40mm), clearance_rad: 2mm, clearance_z: 2mm, jaw_margin: 3mm, max_spindle: 2800 rpm }
  step "Face" { face { tool: od_r, from_z: 1.0mm, to_z: 0mm, speed: 240 m/min, feed: 0.18 mm/rev, coolant: flood } }
  step "Drill" { drill { tool: d14, depth: 30mm, peck: 8mm, speed: 1400 rpm, feed: 0.16 mm/rev, coolant: flood } }
  step "Turn OD" { turn_rough { tool: od_r, profile: od_op1, doc: 2.5mm, speed: 240 m/min, feed: 0.22 mm/rev, coolant: flood } }
  step "Part Off" { part_off { tool: part, at_z: -38mm, to_dia: dia 0mm, speed: 120 m/min, feed: 0.08 mm/rev, coolant: flood } }
}
setup "Op 2 - Continue on Fresh Stock (Bar Pulled)" {
  workholding { chuck: hard_3jaw, workpiece: stock, grip_len: 25mm, jaw_face_z: -80mm }
  datum { z_zero: finished_front_face }
  safety { safe_index: (dia 150mm, z 40mm), clearance_rad: 2mm, clearance_z: 2mm, jaw_margin: 3mm, max_spindle: 2800 rpm }
  step "Face New Stock" { face { tool: od_r, from_z: 1.0mm, to_z: 0mm, speed: 240 m/min, feed: 0.18 mm/rev, coolant: flood } }
  step "Turn OD on Fresh Stock" { turn_rough { tool: od_r, profile: od_op2, doc: 2.0mm, speed: 240 m/min, feed: 0.22 mm/rev, coolant: flood } }
}
"#;
    let out = compile_program_full(src, Some("syntec_22ta"), None, None, None, None);
    assert!(
        out.ok,
        "Expected valid program, got diagnostics: {:?}",
        out.validation.diagnostics
    );
    let sim = out.simulation.as_ref().expect("simulation must exist");
    assert_eq!(sim.collision_count, 0, "Unexpected collisions: {:?}", sim.collisions);

    let op2 = sim.setups[1].lathe.as_ref().expect("op2 lathe data");
    assert_eq!(op2.workpiece_source.as_deref(), Some("stock"));
    assert!(
        (op2.stick_out_mm - 80.0).abs() <= 0.2,
        "Fresh stock Op 2 should preserve full 80mm stick_out, got {}",
        op2.stick_out_mm
    );
    // Initial blank must be untouched Ø50mm raw stock with NO Op 1 bore or Ø28/Ø38 step!
    let (init_od_10, init_id_10) = sample_at_z(op2, -10.0);
    let (init_od_50, init_id_50) = sample_at_z(op2, -50.0);
    assert!(
        (init_od_10 - 25.0).abs() <= 0.1 && init_id_10 <= 0.05,
        "Op 2 with workpiece: stock must start as solid Ø50mm bar at Z=-10, got OD_r={init_od_10}, ID_r={init_id_10}"
    );
    assert!(
        (init_od_50 - 25.0).abs() <= 0.1 && init_id_50 <= 0.05,
        "Op 2 with workpiece: stock must extend past Op 1 part_off at Z=-50, got OD_r={init_od_50}, ID_r={init_id_50}"
    );
    // And Op 2's own Ø44mm turning cut should carve cleanly!
    let (fin_od_15, _) = sample_final_at_z(op2, -15.0);
    assert!(
        (fin_od_15 - 22.0).abs() <= 0.4,
        "Op 2 should turn Ø44mm (R=22mm) cleanly on fresh stock, got {fin_od_15}"
    );
}

#[test]
fn setup_after_parting_can_continue_on_remaining_bar_stock_stub() {
    let src = r#"
clearnc v1
program "POST-PART-REMAINING-STOCK" {
  flavor:   lathe
  units:    metric
  material: "6061-T6"
}
stock { form: round_bar, dia: 50mm, stick_out: 90mm }
tools {
  tool od_r { type: od_turn,  nose_rad: 0.8mm, approach: 95deg, tip_direction: 3 }
  tool d12  { type: twist_drill, dia: 12mm, max_depth: 65mm }
  tool part { type: part_off, width: 3.0mm, max_dia: 55mm }
}
profile od_op1 (side: od) {
  start dia 32mm, z 0mm
  line to dia 32mm, z -30mm
  line to dia 50mm, z -30mm
}
profile od_op2 (side: od) {
  start dia 42mm, z 0mm
  line to dia 42mm, z -20mm
  line to dia 50mm, z -20mm
}
setup "Op 1 - Turn, Deep-Drill Past Part Plane, and Part Off" {
  workholding { chuck: hard_3jaw, grip_len: 25mm, jaw_face_z: -90mm }
  datum { z_zero: finished_front_face }
  safety { safe_index: (dia 150mm, z 40mm), clearance_rad: 2mm, clearance_z: 2mm, jaw_margin: 3mm, max_spindle: 2800 rpm }
  step "Face" { face { tool: od_r, from_z: 1.0mm, to_z: 0mm, speed: 240 m/min, feed: 0.18 mm/rev, coolant: flood } }
  step "Deep Drill Past Parting" { drill { tool: d12, depth: 50mm, peck: 10mm, speed: 1500 rpm, feed: 0.15 mm/rev, coolant: flood } }
  step "Turn Op 1" { turn_rough { tool: od_r, profile: od_op1, doc: 2.5mm, speed: 240 m/min, feed: 0.22 mm/rev, coolant: flood } }
  step "Part Off" { part_off { tool: part, at_z: -30mm, to_dia: dia 0mm, speed: 120 m/min, feed: 0.08 mm/rev, coolant: flood } }
}
setup "Op 2 - Continue on Remaining Bar Stub" {
  workholding { chuck: hard_3jaw, from_setup: 1, workpiece: remaining_stock, grip_len: 25mm }
  datum { z_zero: finished_front_face }
  safety { safe_index: (dia 150mm, z 40mm), clearance_rad: 2mm, clearance_z: 2mm, jaw_margin: 3mm, max_spindle: 2800 rpm }
  step "Face Remnant" { face { tool: od_r, from_z: 0.5mm, to_z: 0mm, speed: 240 m/min, feed: 0.16 mm/rev, coolant: flood } }
  step "Turn Next Feature on Remnant" { turn_rough { tool: od_r, profile: od_op2, doc: 2.0mm, speed: 240 m/min, feed: 0.20 mm/rev, coolant: flood } }
}
"#;
    let out = compile_program_full(src, Some("syntec_22ta"), None, None, None, None);
    assert!(
        out.ok,
        "Expected valid remaining_stock program, got diagnostics: {:?}",
        out.validation.diagnostics
    );
    let sim = out.simulation.as_ref().expect("simulation must exist");
    assert_eq!(sim.collision_count, 0, "Unexpected collisions: {:?}", sim.collisions);

    let op2 = sim.setups[1].lathe.as_ref().expect("op2 lathe data");
    assert_eq!(op2.workpiece_source.as_deref(), Some("remaining_stock"));
    // Op 1 stick_out = 90mm, parted at -30mm with 3mm kerf => remaining stick_out = 90 - 33 = 57mm!
    assert!(
        (op2.stick_out_mm - 57.0).abs() <= 0.5,
        "Remaining bar stick_out should be ~57mm (90 - 30 - 3), got {}",
        op2.stick_out_mm
    );
    // Remaining bar OD is untouched raw Ø50mm (R=25mm), AND Op 1's 50mm-deep Ø12mm drill penetrated
    // 17mm past the -33mm kerf boundary (so Z=-8mm on the remnant has ID_r = 6mm, while Z=-30mm is solid)!
    let (od_front, id_front) = sample_at_z(op2, -8.0);
    let (od_back, id_back) = sample_at_z(op2, -30.0);
    assert!(
        (od_front - 25.0).abs() <= 0.2 && (id_front - 6.0).abs() <= 0.3,
        "Remnant front at Z=-8mm should carry OD_r=25mm and deep-drilled bore ID_r=6mm, got OD_r={od_front}, ID_r={id_front}"
    );
    assert!(
        (od_back - 25.0).abs() <= 0.2 && id_back <= 0.1,
        "Remnant deeper at Z=-30mm should be solid Ø50mm bar, got OD_r={od_back}, ID_r={id_back}"
    );
}

#[test]
fn invalid_workpiece_and_contradictory_flip_emit_clear_diagnostics() {
    let src_bad = r#"
clearnc v1
program "BAD-WORKPIECE-MODE" {
  flavor:   lathe
  units:    metric
  material: "6061-T6"
}
stock { form: round_bar, dia: 40mm, stick_out: 60mm }
tools {
  tool od_r { type: od_turn, nose_rad: 0.8mm, approach: 95deg, tip_direction: 3 }
}
setup "Op 1" {
  workholding { chuck: hard_3jaw, grip_len: 20mm, jaw_face_z: -60mm }
  datum { z_zero: finished_front_face }
  safety { safe_index: (dia 140mm, z 40mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2500 rpm }
  step "Face" { face { tool: od_r, from_z: 1mm, to_z: 0mm, speed: 200 m/min, feed: 0.15 mm/rev, coolant: flood } }
}
setup "Op 2" {
  workholding { chuck: hard_3jaw, workpiece: mystery_blank, grip_len: 20mm, jaw_face_z: -60mm }
  datum { z_zero: finished_front_face }
  safety { safe_index: (dia 140mm, z 40mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2500 rpm }
  step "Face 2" { face { tool: od_r, from_z: 1mm, to_z: 0mm, speed: 200 m/min, feed: 0.15 mm/rev, coolant: flood } }
}
"#;
    let out_bad = compile_program_full(src_bad, Some("syntec_22ta"), None, None, None, None);
    assert!(
        out_bad.validation.diagnostics.iter().any(|d| d.code == "CNC-L22"),
        "Expected CNC-L22 error for invalid workpiece value, got {:?}",
        out_bad.validation.diagnostics
    );

    let src_warn = src_bad.replace("workpiece: mystery_blank", "workpiece: stock, flipped: true");
    let out_warn = compile_program_full(&src_warn, Some("syntec_22ta"), None, None, None, None);
    assert!(out_warn.ok, "Warning should not fail compilation: {:?}", out_warn.validation.diagnostics);
    assert!(
        out_warn.validation.diagnostics.iter().any(|d| d.code == "CNC-L23"),
        "Expected CNC-L23 warning when workpiece: stock is combined with flipped: true, got {:?}",
        out_warn.validation.diagnostics
    );
}

fn verify_tubular_remnant_full_pipeline(src: &str, label: &str, expected_setups: usize) {
    let out = compile_program_full(src, Some("syntec_22ta"), None, Some(8120), Some(false), Some("standard"));
    assert!(
        out.ok,
        "{label}: compile_program_full failed:\n{}",
        out.validation.format_human()
    );
    let sim = out.simulation.as_ref().expect("simulation must exist");
    assert_eq!(
        sim.collision_count, 0,
        "{label}: unexpected simulation collisions: {:?}",
        sim.collisions
    );
    assert_eq!(sim.setups.len(), expected_setups, "{label}: setup count mismatch");

    let gcv = out
        .gcode_verification
        .as_ref()
        .expect("gcode_verification must exist");
    assert!(
        gcv.ok,
        "{label}: gcode_verification failed: {:?}",
        gcv.issues
    );

    let cert = certify_program(
        &CertifyRequest {
            source: src.to_string(),
            controller: Some("syntec_22ta".to_string()),
            tooling_map: None,
            tool_offsets: None,
            program_number: Some(8120),
            optimize_tool_changes: Some(false),
            resolution: Some("standard".into()),
            mill3_post: None,
            lathe_post: None,
            has_probe: Some(false),
            pickup_mode: Some("manual".into()),
            gcode_override: None,
        },
        &CertifyExecOptions::default(),
    );
    assert!(
        cert.ok,
        "{label}: certify_program failed: status={}, failures={:?}",
        cert.status, cert.failures
    );

    let mut exact = ExactSimSession::from_source(src, &ExactSessionOptions::default())
        .unwrap_or_else(|e| panic!("{label}: ExactSimSession creation failed: {e}"));
    assert_eq!(exact.setup_count(), expected_setups);
    for si in 0..expected_setups {
        let n_segs = exact.segment_count(si);
        let f0 = parse_exact_frame_binary(&exact.eval_frame(si, 0, 0.0, false))
            .unwrap_or_else(|e| panic!("{label} setup {} f0 parse: {e}", si + 1));
        let fend = parse_exact_frame_binary(&exact.eval_frame(si, n_segs, 0.0, false))
            .unwrap_or_else(|e| panic!("{label} setup {} fend parse: {e}", si + 1));
        assert!(
            f0.volume_cm3 > 0.1 && fend.volume_cm3 > 0.0 && fend.volume_cm3 <= f0.volume_cm3 + 1e-3,
            "{label} setup {}: invalid exact volumes init={:.3}cm3 final={:.3}cm3",
            si + 1,
            f0.volume_cm3,
            fend.volume_cm3
        );
        // Verify hollow tubular volume is strictly less than a solid Ø50mm bar of the same Z span
        let l2d = sim.setups[si].lathe.as_ref().expect("lathe sim data");
        let solid_vol_cm3 =
            std::f64::consts::PI * (l2d.stock_dia_mm * 0.5).powi(2) * (l2d.z_max_mm - l2d.z_min_mm) / 1000.0;
        assert!(
            (f0.volume_cm3 as f64) < solid_vol_cm3 * 0.90,
            "{label} setup {}: expected hollow tube volume < 90% solid ({:.2}cm3), got {:.2}cm3",
            si + 1,
            solid_vol_cm3,
            f0.volume_cm3
        );
    }
}

#[test]
fn tubular_stock_variants_with_remaining_stock_compile_simulate_certify_and_exact_run() {
    let stock_variants = [
        ("tube_dia_pre_bore", "stock { form: tube, dia: 50mm, pre_bore: 20mm, stick_out: 100mm }"),
        ("tube_od_id", "stock { form: tube, od: 50mm, id: 20mm, stick_out: 100mm }"),
        ("round_bar_pre_bore", "stock { form: round_bar, dia: 50mm, pre_bore: 20mm, stick_out: 100mm }"),
    ];

    for (label, stock_line) in stock_variants {
        let src = format!(
            r#"clearnc v1
program "TUBE-REMNANT-{label}" {{
  flavor:   lathe
  units:    metric
  material: "6061-T6"
}}
{stock_line}
tools {{
  tool od_r {{ type: od_turn,  nose_rad: 0.8mm, approach: 95deg, tip_direction: 3 }}
  tool bb16 {{ type: id_bore,  min_bore: 16mm, max_reach: 40mm, nose_rad: 0.4mm, tip_direction: 2 }}
  tool part {{ type: part_off, width: 3.0mm, max_dia: 55mm }}
}}
profile od_op1 (side: od) {{
  start dia 44mm, z 0mm
  line to dia 44mm, z -24mm
  line to dia 50mm, z -24mm
}}
profile id_op1 (side: id) {{
  start dia 30mm, z 0mm
  line to dia 30mm, z -20mm
}}
profile od_op2 (side: od) {{
  start dia 42mm, z 0mm
  line to dia 42mm, z -20mm
  line to dia 50mm, z -20mm
}}
profile id_op2 (side: id) {{
  start dia 28mm, z 0mm
  line to dia 28mm, z -18mm
}}
setup "Op 1 - Bore, Turn, and Part Tubular Spacer" {{
  workholding {{ chuck: hard_3jaw, grip_len: 25mm, jaw_face_z: -100mm }}
  datum {{ work_offset: "G54", z_zero: finished_front_face }}
  safety {{ safe_index: (dia 150mm, z 40mm), clearance_rad: 2mm, clearance_z: 2mm, jaw_margin: 3mm, max_spindle: 2600 rpm }}
  step "Face Op 1" {{ face {{ tool: od_r, from_z: 1.0mm, to_z: 0mm, speed: 240 m/min, feed: 0.18 mm/rev, coolant: flood }} }}
  step "Turn Op 1" {{ turn_rough {{ tool: od_r, profile: od_op1, doc: 2.0mm, speed: 240 m/min, feed: 0.20 mm/rev, coolant: flood }} }}
  step "Bore Op 1" {{
    bore_rough  {{ tool: bb16, profile: id_op1, doc: 1.5mm, leave_dia: 0.4mm, leave_z: 0.1mm, speed: 180 m/min, feed: 0.15 mm/rev, coolant: flood }}
    bore_finish {{ tool: bb16, profile: id_op1, speed: 200 m/min, feed: 0.08 mm/rev, coolant: flood }}
  }}
  step "Part Off Op 1" {{ part_off {{ tool: part, at_z: -26mm, to_dia: dia 18mm, speed: 120 m/min, feed: 0.08 mm/rev, coolant: flood }} }}
}}
setup "Op 2 - Continue on Tubular Remnant" {{
  workholding {{ chuck: hard_3jaw, from_setup: 1, workpiece: remaining_stock, grip_len: 25mm }}
  datum {{ z_zero: finished_front_face }}
  safety {{ safe_index: (dia 150mm, z 40mm), clearance_rad: 2mm, clearance_z: 2mm, jaw_margin: 3mm, max_spindle: 2600 rpm }}
  step "Face Remnant" {{ face {{ tool: od_r, from_z: 0.5mm, to_z: 0mm, speed: 240 m/min, feed: 0.16 mm/rev, coolant: flood }} }}
  step "Turn Op 2" {{ turn_rough {{ tool: od_r, profile: od_op2, doc: 2.0mm, speed: 240 m/min, feed: 0.20 mm/rev, coolant: flood }} }}
  step "Bore Op 2" {{
    bore_rough  {{ tool: bb16, profile: id_op2, doc: 1.5mm, leave_dia: 0.4mm, leave_z: 0.1mm, speed: 180 m/min, feed: 0.15 mm/rev, coolant: flood }}
    bore_finish {{ tool: bb16, profile: id_op2, speed: 200 m/min, feed: 0.08 mm/rev, coolant: flood }}
  }}
}}
"#
        );
        verify_tubular_remnant_full_pipeline(&src, label, 2);

        let out = compile_program_full(&src, Some("syntec_22ta"), None, Some(8120), Some(false), Some("standard"));
        let sim = out.simulation.as_ref().unwrap();
        let op2 = sim.setups[1].lathe.as_ref().unwrap();
        assert_eq!(op2.workpiece_source.as_deref(), Some("remaining_stock"));
        assert!(
            (op2.pre_bore_mm - 20.0).abs() <= 0.1,
            "{label}: Op 2 pre_bore_mm should be 20.0, got {}",
            op2.pre_bore_mm
        );
        // Op 1's shallow Ø30mm bore (to Z=-20mm) must NOT leak into Op 2's remnant behind Z=-29mm:
        // Op 2 must start at true raw tube ID Ø20mm (R=10mm) and bore cleanly to Ø28mm (R=14mm)!
        let (init_od, init_id) = sample_at_z(op2, -10.0);
        assert!(
            (init_od - 25.0).abs() <= 0.2 && (init_id - 10.0).abs() <= 0.2,
            "{label}: Op 2 remnant at Z=-10 must start at OD_r=25, ID_r=10, got OD_r={init_od}, ID_r={init_id}"
        );
        let (fin_od, fin_id) = sample_final_at_z(op2, -10.0);
        assert!(
            (fin_od - 21.0).abs() <= 0.3 && (fin_id - 14.0).abs() <= 0.3,
            "{label}: Op 2 final at Z=-10 should be OD_r=21, ID_r=14, got OD_r={fin_od}, ID_r={fin_id}"
        );
        // Verify G52 work shift emitted for auto remaining_stock: -(26 + 3 + 0.5) = -29.500mm
        let nc = match out.gcode.as_ref().unwrap() {
            clearnc::CompiledGcode::Single(s) => s.clone(),
            clearnc::CompiledGcode::Setups(m) => m.values().cloned().collect::<Vec<_>>().join("\n"),
        };
        assert!(
            nc.contains("G52 Z-29.500"),
            "{label}: expected auto G52 Z-29.500 shift on tubular remaining_stock:\n{nc}"
        );
    }
}

#[test]
fn tubular_remaining_stock_with_bar_pull_stop_and_chained_setup3_preserves_tube_id() {
    // 1. Tubular stock + Setup 2 remaining_stock WITH bar_stop (bar pull, z_shift: manual, full stick_out restored)
    let src_bar_pull = r#"clearnc v1
program "TUBE-BAR-PULL-REMNANT" {
  flavor:   lathe
  units:    metric
  material: "6061-T6"
}
stock { form: tube, od: 50mm, id: 20mm, stick_out: 95mm }
tools {
  tool stop { type: bar_stop }
  tool od_r { type: od_turn,  nose_rad: 0.8mm, approach: 95deg, tip_direction: 3 }
  tool bb16 { type: id_bore,  min_bore: 16mm, max_reach: 45mm, nose_rad: 0.4mm, tip_direction: 2 }
  tool part { type: part_off, width: 3.0mm, max_dia: 55mm }
}
profile od_p (side: od) {
  start dia 44mm, z 0mm
  line to dia 44mm, z -24mm
  line to dia 50mm, z -24mm
}
profile id_p (side: id) {
  start dia 28mm, z 0mm
  line to dia 28mm, z -20mm
}
setup "Op 1 - First Tubular Ring" {
  workholding { chuck: hard_3jaw, grip_len: 25mm, jaw_face_z: -95mm }
  datum { work_offset: "G54", z_zero: finished_front_face }
  safety { safe_index: (dia 150mm, z 40mm), clearance_rad: 2mm, clearance_z: 2mm, jaw_margin: 3mm, max_spindle: 2600 rpm }
  step "Face" { face { tool: od_r, from_z: 1.0mm, to_z: 0mm, speed: 240 m/min, feed: 0.18 mm/rev, coolant: flood } }
  step "Turn" { turn_rough { tool: od_r, profile: od_p, doc: 2.0mm, speed: 240 m/min, feed: 0.20 mm/rev, coolant: flood } }
  step "Bore" { bore_rough { tool: bb16, profile: id_p, doc: 1.5mm, speed: 180 m/min, feed: 0.15 mm/rev, coolant: flood } }
  step "Part" { part_off { tool: part, at_z: -26mm, to_dia: dia 18mm, speed: 120 m/min, feed: 0.08 mm/rev, coolant: flood } }
}
setup "Op 2 - Pull Tube to Stop & Machine Next Ring" {
  workholding { chuck: hard_3jaw, from_setup: 1, workpiece: remaining_stock, grip_len: 25mm, jaw_face_z: -95mm }
  datum { work_offset: "G54", z_zero: finished_front_face, z_shift: manual }
  safety { safe_index: (dia 150mm, z 40mm), clearance_rad: 2mm, clearance_z: 2mm, jaw_margin: 3mm, max_spindle: 2600 rpm }
  step "Pull Tube to Stop" {
    bar_stop { tool: stop, z: 0.5mm, dia: dia 30mm, feed: 250 mm/min, pause_note: "PULL TUBE TO STOP & CLAMP" }
  }
  step "Face" { face { tool: od_r, from_z: 0.5mm, to_z: 0mm, speed: 240 m/min, feed: 0.16 mm/rev, coolant: flood } }
  step "Turn" { turn_rough { tool: od_r, profile: od_p, doc: 2.0mm, speed: 240 m/min, feed: 0.20 mm/rev, coolant: flood } }
  step "Bore" { bore_rough { tool: bb16, profile: id_p, doc: 1.5mm, speed: 180 m/min, feed: 0.15 mm/rev, coolant: flood } }
  step "Part" { part_off { tool: part, at_z: -26mm, to_dia: dia 18mm, speed: 120 m/min, feed: 0.08 mm/rev, coolant: flood } }
}
"#;
    verify_tubular_remnant_full_pipeline(src_bar_pull, "tube_bar_pull", 2);
    let out_bp = compile_program_full(src_bar_pull, Some("syntec_22ta"), None, Some(8121), Some(false), Some("standard"));
    let op2_bp = out_bp.simulation.as_ref().unwrap().setups[1].lathe.as_ref().unwrap();
    // Newly pulled-out tail deep near chuck jaws (Z=-80mm) must ALSO preserve Ø20mm tube ID (R=10mm)!
    let (od_deep, id_deep) = sample_at_z(op2_bp, -80.0);
    assert!(
        (od_deep - 25.0).abs() <= 0.2 && (id_deep - 10.0).abs() <= 0.2,
        "Bar-pulled tube tail at Z=-80 must preserve OD_r=25, ID_r=10, got OD_r={od_deep}, ID_r={id_deep}"
    );
    let nc_bp = match out_bp.gcode.as_ref().unwrap() {
        clearnc::CompiledGcode::Single(s) => s.clone(),
        clearnc::CompiledGcode::Setups(m) => m.values().cloned().collect::<Vec<_>>().join("\n"),
    };
    assert!(nc_bp.contains("PULL TUBE TO STOP"), "Missing bar_stop pause note:\n{nc_bp}");
    assert!(!nc_bp.contains("G52 Z-29"), "Manual bar-pull must not emit G52 shift:\n{nc_bp}");

    // 2. Chained 3-setup tubular remaining_stock: Op 1 -> Op 2 (remaining_stock) -> Op 3 (remaining_stock)
    //    with a deep Ø26mm drill in Op 1 penetrating past Op 1's kerf into Op 2, then parted before Op 3!
    let src_chain3 = r#"clearnc v1
program "TUBE-CHAINED-3SETUP-REMNANT" {
  flavor:   lathe
  units:    metric
  material: "6061-T6"
}
stock { form: tube, dia: 50mm, pre_bore: 20mm, stick_out: 110mm }
tools {
  tool od_r { type: od_turn,  nose_rad: 0.8mm, approach: 95deg, tip_direction: 3 }
  tool d26  { type: u_drill,  dia: 26mm, max_depth: 70mm }
  tool bb16 { type: id_bore,  min_bore: 16mm, max_reach: 45mm, nose_rad: 0.4mm, tip_direction: 2 }
  tool part { type: part_off, width: 3.0mm, max_dia: 55mm }
}
profile id_op2 (side: id) {
  start dia 32mm, z 0mm
  line to dia 32mm, z -12mm
}
profile id_op3 (side: id) {
  start dia 28mm, z 0mm
  line to dia 28mm, z -15mm
}
setup "Op 1 - Deep U-Drill & Part Ring 1" {
  workholding { chuck: hard_3jaw, grip_len: 25mm, jaw_face_z: -110mm }
  datum { work_offset: "G54", z_zero: finished_front_face }
  safety { safe_index: (dia 150mm, z 40mm), clearance_rad: 2mm, clearance_z: 2mm, jaw_margin: 3mm, max_spindle: 2600 rpm }
  step "Face 1" { face { tool: od_r, from_z: 1.0mm, to_z: 0mm, speed: 240 m/min, feed: 0.18 mm/rev, coolant: flood } }
  step "Deep Drill Past Part 1" { drill { tool: d26, depth: 40mm, speed: 1200 rpm, feed: 0.12 mm/rev, coolant: flood } }
  step "Part 1" { part_off { tool: part, at_z: -20mm, to_dia: dia 18mm, speed: 120 m/min, feed: 0.08 mm/rev, coolant: flood } }
}
setup "Op 2 - Remnant Ring 2 (Carries Ø26 Front, Ø20 Back)" {
  workholding { chuck: hard_3jaw, from_setup: 1, workpiece: remaining_stock, grip_len: 25mm }
  datum { z_zero: finished_front_face }
  safety { safe_index: (dia 150mm, z 40mm), clearance_rad: 2mm, clearance_z: 2mm, jaw_margin: 3mm, max_spindle: 2600 rpm }
  step "Face 2" { face { tool: od_r, from_z: 0.5mm, to_z: 0mm, speed: 240 m/min, feed: 0.16 mm/rev, coolant: flood } }
  step "Bore 2" { bore_rough { tool: bb16, profile: id_op2, doc: 1.5mm, speed: 180 m/min, feed: 0.15 mm/rev, coolant: flood } }
  step "Part 2" { part_off { tool: part, at_z: -22mm, to_dia: dia 18mm, speed: 120 m/min, feed: 0.08 mm/rev, coolant: flood } }
}
setup "Op 3 - Remnant Ring 3 (Fresh Raw Ø20 Tube)" {
  workholding { chuck: hard_3jaw, from_setup: 2, workpiece: remaining_stock, grip_len: 25mm }
  datum { z_zero: finished_front_face }
  safety { safe_index: (dia 150mm, z 40mm), clearance_rad: 2mm, clearance_z: 2mm, jaw_margin: 3mm, max_spindle: 2600 rpm }
  step "Face 3" { face { tool: od_r, from_z: 0.5mm, to_z: 0mm, speed: 240 m/min, feed: 0.16 mm/rev, coolant: flood } }
  step "Bore 3" {
    bore_rough  { tool: bb16, profile: id_op3, doc: 1.5mm, leave_dia: 0.4mm, leave_z: 0.1mm, speed: 180 m/min, feed: 0.15 mm/rev, coolant: flood }
    bore_finish { tool: bb16, profile: id_op3, speed: 200 m/min, feed: 0.08 mm/rev, coolant: flood }
  }
}
"#;
    verify_tubular_remnant_full_pipeline(src_chain3, "tube_chain3", 3);

    let out3 = compile_program_full(src_chain3, Some("syntec_22ta"), None, Some(8122), Some(false), Some("standard"));
    let sim3 = out3.simulation.as_ref().unwrap();
    let op2_3 = sim3.setups[1].lathe.as_ref().unwrap();
    let op3_3 = sim3.setups[2].lathe.as_ref().unwrap();

    // Op 2 front (Z=-8mm): Op 1's 40mm Ø26mm U-drill penetrated 17mm past -23mm kerf -> ID_r = 13mm
    // Op 2 back (Z=-30mm): beyond Op 1 drill -> raw tube ID_r = 10mm
    let (_, op2_id_front) = sample_at_z(op2_3, -8.0);
    let (_, op2_id_back) = sample_at_z(op2_3, -30.0);
    assert!(
        (op2_id_front - 13.0).abs() <= 0.3,
        "Op 2 front at Z=-8 should carry Ø26mm drill (R=13mm), got {op2_id_front}"
    );
    assert!(
        (op2_id_back - 10.0).abs() <= 0.2,
        "Op 2 deeper at Z=-30 should return to raw Ø20mm tube (R=10mm), got {op2_id_back}"
    );

    // Op 3 starts behind Op 2's -25mm kerf (48mm total consumed > 40mm drill): must start at raw Ø20mm tube (R=10mm)
    // and finish bored cleanly to Ø28mm (R=14mm)!
    let (op3_init_od, op3_init_id) = sample_at_z(op3_3, -8.0);
    assert!(
        (op3_init_od - 25.0).abs() <= 0.2 && (op3_init_id - 10.0).abs() <= 0.2,
        "Op 3 must start at raw Ø50/Ø20 tube (OD_r=25, ID_r=10), got OD_r={op3_init_od}, ID_r={op3_init_id}"
    );
    let (_, op3_fin_id) = sample_final_at_z(op3_3, -8.0);
    assert!(
        (op3_fin_id - 14.0).abs() <= 0.3,
        "Op 3 final bore at Z=-8 should be Ø28mm (R=14mm), got {op3_fin_id}"
    );

    // Cumulative G52 shifts: Op 2 = -(20 + 3 + 0.5) = -23.500, Op 3 = -23.5 - (22 + 3 + 0.5) = -49.000
    let nc3 = match out3.gcode.as_ref().unwrap() {
        clearnc::CompiledGcode::Single(s) => s.clone(),
        clearnc::CompiledGcode::Setups(m) => m.values().cloned().collect::<Vec<_>>().join("\n"),
    };
    assert!(nc3.contains("G52 Z-23.500"), "Missing Op 2 G52 Z-23.500:\n{nc3}");
    assert!(nc3.contains("G52 Z-49.000"), "Missing Op 3 G52 Z-49.000:\n{nc3}");
}
