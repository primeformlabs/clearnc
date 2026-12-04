use clearnc::{
    compile_program_full, compile_program_with_pickup_mode, validate_source, CompiledGcode,
};
use clearnc::simulate::LatheSimData;

fn gcode_text(gc: &CompiledGcode) -> String {
    match gc {
        CompiledGcode::Single(s) => s.clone(),
        CompiledGcode::Setups(m) => m.values().cloned().collect::<Vec<_>>().join("\n"),
    }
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

fn sample_initial_at_z(lathe: &LatheSimData, zq: f64) -> (f64, f64) {
    let idx = lathe
        .z_bins
        .iter()
        .enumerate()
        .min_by(|(_, a), (_, b)| ((*a) - zq).abs().partial_cmp(&((*b) - zq).abs()).unwrap())
        .unwrap()
        .0;
    (lathe.initial_od_r[idx], lathe.initial_id_r[idx])
}

#[test]
fn blade_ref_edge_shifts_programmed_z_while_preserving_physical_kerf() {
    let make_src = |ref_edge: &str| {
        format!(
            r#"clearnc v1
program "Blade_Ref_Edge_Test" {{
  flavor: lathe
  units: metric
  material: "6061-T6"
}}
stock {{ form: round_bar, dia: 40mm, stick_out: 65mm }}
tools {{
  tool od_r   {{ type: od_turn, nose_rad: 0.8mm }}
  tool grv    {{ type: od_groove, width: 3.0mm, max_depth: 10mm, ref_edge: {ref_edge} }}
  tool cutoff {{ type: part_off,  width: 3.0mm, max_dia: 50mm,  ref_edge: {ref_edge} }}
}}
setup "Op 1" {{
  workholding {{ chuck: hard_3jaw, grip_len: 20mm, jaw_face_z: -50mm }}
  datum {{ z_zero: finished_front_face }}
  safety {{ safe_index: (dia 140mm, z 40mm), clearance_rad: 2mm, clearance_z: 2mm, jaw_margin: 2mm, max_spindle: 2500 rpm }}
  step "Face" {{
    face {{ tool: od_r, from_z: 1.0mm, to_z: 0mm, doc: 1.0mm, speed: 220 m/min, feed: 0.20 mm/rev, coolant: flood }}
  }}
  step "Groove" {{
    groove {{ tool: grv, side: od, z_start: -15mm, width: 3.0mm, to_dia: dia 30mm, peck: 2mm, speed: 120 m/min, feed: 0.08 mm/rev, coolant: flood }}
  }}
  step "Part Off" {{
    part_off {{ tool: cutoff, at_z: -40mm, to_dia: dia 0mm, speed: 120 m/min, feed: 0.08 mm/rev, coolant: flood }}
  }}
}}
"#
        )
    };

    for (edge, expected_grv_z, expected_po_z, header_tag) in [
        ("front_edge", "Z-15.", "Z-40.", "FRONT EDGE"),
        ("back_edge", "Z-18.", "Z-43.", "BACK EDGE"),
        ("center", "Z-16.5", "Z-41.5", "CENTER"),
    ] {
        let src = make_src(edge);
        let res = compile_program_full(&src, Some("fanuc_lathe"), None, Some(8001), Some(false), Some("high"));
        assert!(res.ok, "edge={edge} failed:\n{}", res.validation.format_human());
        let nc = gcode_text(res.gcode.as_ref().unwrap());
        assert!(nc.contains(expected_grv_z), "edge={edge}: expected groove Z '{expected_grv_z}' in:\n{nc}");
        assert!(nc.contains(expected_po_z), "edge={edge}: expected part_off Z '{expected_po_z}' in:\n{nc}");
        assert!(nc.contains(header_tag), "edge={edge}: expected referencing header '{header_tag}' in:\n{nc}");

        let sim = res.simulation.as_ref().unwrap();
        assert_eq!(sim.collision_count, 0, "edge={edge}: unexpected sim collisions: {:?}", sim.collisions);
        let lathe = sim.setups[0].lathe.as_ref().unwrap();
        // Physical groove always spans [-18, -15] (radius 15mm = Ø30mm)
        let (grv_mid_od, _) = sample_final_at_z(lathe, -16.5);
        assert!(
            (grv_mid_od - 15.0).abs() <= 0.4,
            "edge={edge}: groove center at Z=-16.5 should be R=15mm, got {grv_mid_od}"
        );
        // Physical finished part remains intact just ahead of part-off at Z=-38.5mm (R=20mm)
        let (part_end_od, _) = sample_final_at_z(lathe, -38.5);
        assert!(
            (part_end_od - 20.0).abs() <= 0.4,
            "edge={edge}: finished part at Z=-38.5 should remain R=20mm, got {part_end_od}"
        );
        // Physical parting kerf [-43, -40] is cut clean to 0
        let (kerf_od, _) = sample_final_at_z(lathe, -41.5);
        assert!(kerf_od <= 0.1, "edge={edge}: parting kerf at Z=-41.5 should be 0, got {kerf_od}");
    }
}

#[test]
fn drill_depth_ref_full_dia_adds_point_cone_and_tip_stops_at_exact_depth() {
    let make_src = |depth_ref: &str| {
        format!(
            r#"clearnc v1
program "Drill_Depth_Ref" {{
  flavor: lathe
  units: metric
  material: "6061-T6"
}}
stock {{ form: round_bar, dia: 40mm, stick_out: 60mm }}
tools {{
  tool d10 {{ type: twist_drill, dia: 10mm, angle: 118deg, max_depth: 45mm, depth_ref: {depth_ref} }}
}}
setup "Op 1" {{
  workholding {{ chuck: hard_3jaw, grip_len: 20mm, jaw_face_z: -50mm }}
  datum {{ z_zero: finished_front_face }}
  safety {{ safe_index: (dia 140mm, z 40mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2500 rpm }}
  step "Drill 10mm" {{
    drill {{ tool: d10, depth: 20mm, speed: 1800 rpm, feed: 0.15 mm/rev, coolant: flood }}
  }}
}}
"#
        )
    };

    // full_dia: tip_h = 5 / tan(59 deg) = 3.004mm -> programmed Z-23.004
    let res_full = compile_program_full(&make_src("full_dia"), Some("fanuc_lathe"), None, Some(8010), Some(false), Some("high"));
    assert!(res_full.ok, "full_dia failed:\n{}", res_full.validation.format_human());
    let nc_full = gcode_text(res_full.gcode.as_ref().unwrap());
    assert!(nc_full.contains("Z-23.004"), "Expected Z-23.004 for full_dia 118deg Ø10mm drill:\n{nc_full}");
    assert!(nc_full.contains("FULL DIA DEPTH"), "Expected FULL DIA DEPTH in header:\n{nc_full}");
    let lathe_full = res_full.simulation.as_ref().unwrap().setups[0].lathe.as_ref().unwrap();
    let (_, id_at_20) = sample_final_at_z(lathe_full, -20.0);
    let (_, id_in_cone) = sample_final_at_z(lathe_full, -21.5);
    assert!(
        (id_at_20 - 5.0).abs() <= 0.25,
        "full_dia must reach full R=5.0mm at Z=-20mm, got {id_at_20}"
    );
    assert!(
        id_in_cone > 1.5 && id_in_cone < 3.5,
        "full_dia should model conical tip (~2.5mm R) at Z=-21.5mm, got {id_in_cone}"
    );

    // tip: stops at exact Z-20.
    let res_tip = compile_program_full(&make_src("tip"), Some("fanuc_lathe"), None, Some(8011), Some(false), Some("high"));
    assert!(res_tip.ok, "tip failed:\n{}", res_tip.validation.format_human());
    let nc_tip = gcode_text(res_tip.gcode.as_ref().unwrap());
    assert!(nc_tip.contains("Z-20."), "Expected exact Z-20. for tip depth_ref:\n{nc_tip}");
    assert!(nc_tip.contains("TIP DEPTH"), "Expected TIP DEPTH in header:\n{nc_tip}");
    let lathe_tip = res_tip.simulation.as_ref().unwrap().setups[0].lathe.as_ref().unwrap();
    let (_, id_at_16) = sample_final_at_z(lathe_tip, -16.0);
    let (_, id_at_19) = sample_final_at_z(lathe_tip, -19.0);
    let (_, id_past_20) = sample_final_at_z(lathe_tip, -21.0);
    assert!((id_at_16 - 5.0).abs() <= 0.25, "tip mode full dia at Z=-16mm should be 5.0, got {id_at_16}");
    assert!(id_at_19 > 0.5 && id_at_19 < 3.0, "tip mode cone near tip Z=-19mm should taper, got {id_at_19}");
    assert!(id_past_20 <= 0.1, "tip mode must not drill past Z=-20mm, got {id_past_20}");
}

#[test]
fn controller_tnrc_emits_g42_g41_g40_nominal_contour_across_controllers() {
    let src = r#"clearnc v1
program "Controller_TNRC_Demo" {
  flavor: lathe
  units: metric
  material: "6061-T6"
}
stock { form: round_bar, dia: 45mm, stick_out: 65mm }
tools {
  tool od_r   { type: od_turn, insert: "CNMG120408", hand: right, nose_rad: 0.8mm }
  tool od_f   { type: od_turn, insert: "DNMG150404", hand: right, nose_rad: 0.4mm, comp_mode: controller }
  tool d16    { type: twist_drill, dia: 16mm, max_depth: 45mm }
  tool bore_f { type: id_bore, insert: "CCMT09T304", hand: right, min_bore: 14mm, max_reach: 35mm, nose_rad: 0.4mm }
}
profile od_part (side: od) {
  start dia 0mm, z 0mm
  line  dia 24mm, z 0mm, chamfer 1.0mm
  line  dia 24mm, z -18mm, fillet 1.0mm
  line  dia 38mm, z -18mm
  line  dia 38mm, z -35mm
}
profile id_part (side: id) {
  start dia 20mm, z 0mm
  line  dia 20mm, z -22mm
  line  dia 16mm, z -22mm
}
setup "Op 1 - Controller TNRC" {
  workholding { chuck: hard_3jaw, grip_len: 22mm, jaw_face_z: -48mm }
  datum { z_zero: finished_front_face }
  safety { safe_index: (dia 150mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2800 rpm }
  step "Face & Rough OD" {
    face { tool: od_r, from_z: 1.0mm, to_z: 0mm, doc: 1.0mm, speed: 240 m/min, feed: 0.22 mm/rev, coolant: flood }
    turn_rough { tool: od_r, profile: od_part, doc: 2.0mm, leave_dia: 0.5mm, leave_z: 0.15mm, speed: 240 m/min, feed: 0.22 mm/rev, coolant: flood }
  }
  step "Finish OD with Controller G42" {
    turn_finish { tool: od_f, profile: od_part, speed: 280 m/min, feed: 0.10 mm/rev, coolant: flood }
  }
  step "Drill & Finish Bore with Controller G41" {
    drill { tool: d16, depth: 28mm, speed: 1500 rpm, feed: 0.15 mm/rev, coolant: flood }
    bore_rough { tool: bore_f, profile: id_part, doc: 1.0mm, leave_dia: 0.3mm, leave_z: 0.1mm, speed: 160 m/min, feed: 0.14 mm/rev, coolant: flood }
    bore_finish { tool: bore_f, profile: id_part, comp_mode: controller, speed: 200 m/min, feed: 0.08 mm/rev, coolant: flood }
  }
}
"#;

    for ctrl in ["syntec_22ta", "haas_st20", "siemens_828d_lathe", "okuma_lb3000_ex2"] {
        let res = compile_program_full(src, Some(ctrl), None, Some(8020), Some(false), Some("standard"));
        assert!(res.ok, "ctrl={ctrl} failed:\n{}", res.validation.format_human());
        let gcv = res.gcode_verification.as_ref().unwrap();
        assert!(
            gcv.ok && gcv.sim_collisions_total == 0 && gcv.part_gouges_total == 0,
            "ctrl={ctrl} verification failed: issues={:?}, gouges={:?}",
            gcv.issues,
            gcv.gouges
        );
        let nc = gcode_text(res.gcode.as_ref().unwrap());
        assert!(nc.contains("G42 G01"), "ctrl={ctrl} missing G42 G01 lead-in:\n{nc}");
        assert!(nc.contains("G41 G01"), "ctrl={ctrl} missing G41 G01 lead-in:\n{nc}");
        assert!(nc.contains("G40 G01"), "ctrl={ctrl} missing G40 G01 lead-out:\n{nc}");
        // Nominal chamfer endpoint on OD Ø24mm with 1mm chamfer is exact Z-1. (NOT CAM-shifted Z-1.166!)
        assert!(nc.contains("X24. Z-1."), "ctrl={ctrl} expected nominal X24. Z-1. contour:\n{nc}");
        // Referencing header lists R=0.40 T=3 and R=0.40 T=2
        assert!(nc.contains("CTRL G42: SET R=0.40 T=3"), "ctrl={ctrl} missing OD CTRL header:\n{nc}");
        assert!(nc.contains("CTRL G41: SET R=0.40 T=2"), "ctrl={ctrl} missing ID CTRL header:\n{nc}");
    }
}

#[test]
fn jaw_stop_back_datum_works_standalone_and_with_op1_to_op2_flip_carryover() {
    // 1. Standalone jaw_stop setup (+Z part from Z=0 to Z=+50mm, jaws gripping [0..18mm])
    let src_jaw_stop = r#"clearnc v1
program "Jaw_Stop_PlusZ_Part" {
  flavor: lathe
  units: metric
  material: "6061-T6"
}
stock { form: round_bar, dia: 45mm, length: 51mm }
tools {
  tool od_r { type: od_turn, insert: "CNMG120408", hand: right, nose_rad: 0.8mm }
  tool od_f { type: od_turn, insert: "DNMG150404", hand: right, nose_rad: 0.4mm }
  tool d12  { type: twist_drill, dia: 12mm, max_depth: 40mm }
}
profile od_plus_z (side: od) {
  start dia 0mm, z 50mm
  line  dia 30mm, z 50mm
  line  dia 30mm, z 25mm
  line  dia 40mm, z 25mm
  line  dia 40mm, z 22mm
}
setup "Op 1 - Jaw Stop Z0" {
  workholding { chuck: soft_jaws, grip_len: 18mm, jaw_face_z: 18mm, part_length: 50mm }
  datum { work_offset: "G55", z_zero: jaw_stop }
  safety { safe_index: (dia 150mm, z 90mm), clearance_rad: 2mm, clearance_z: 2mm, jaw_margin: 2mm, max_spindle: 2800 rpm }
  step "Face to +50mm" {
    face { tool: od_r, from_z: 51mm, to_z: 50mm, doc: 1.0mm, speed: 240 m/min, feed: 0.20 mm/rev, coolant: flood }
  }
  step "Turn +Z OD" {
    turn_rough { tool: od_r, profile: od_plus_z, doc: 2.0mm, leave_dia: 0.4mm, leave_z: 0.15mm, speed: 240 m/min, feed: 0.22 mm/rev, coolant: flood }
    turn_finish { tool: od_f, profile: od_plus_z, speed: 280 m/min, feed: 0.10 mm/rev, coolant: flood }
  }
  step "Drill 15mm Deep from +50mm to +35mm" {
    drill { tool: d12, depth: 15mm, speed: 1600 rpm, feed: 0.15 mm/rev, coolant: flood }
  }
}
"#;

    let res = compile_program_full(src_jaw_stop, Some("fanuc_lathe"), None, Some(8030), Some(false), Some("high"));
    assert!(res.ok, "jaw_stop failed:\n{}", res.validation.format_human());
    let gcv = res.gcode_verification.as_ref().unwrap();
    assert!(
        gcv.ok && gcv.sim_collisions_total == 0 && gcv.part_gouges_total == 0,
        "jaw_stop verification failed: issues={:?}, gouges={:?}",
        gcv.issues,
        gcv.gouges
    );
    let nc = gcode_text(res.gcode.as_ref().unwrap());
    assert!(nc.contains("G55 = JAW STOP"), "Expected G55 = JAW STOP header:\n{nc}");
    assert!(nc.contains("Z50."), "Expected facing/turning at Z50.:\n{nc}");
    assert!(nc.contains("Z35."), "Expected drill bottom at Z35. (50 - 15):\n{nc}");

    let lathe = res.simulation.as_ref().unwrap().setups[0].lathe.as_ref().unwrap();
    assert_eq!(lathe.z_zero_mode.as_deref(), Some("jaw_stop"));
    assert!((lathe.z_min_mm - 0.0).abs() <= 0.1);
    assert!((lathe.z_max_mm - 51.0).abs() <= 0.1);
    let (od_turned, id_drilled) = sample_final_at_z(lathe, 40.0);
    assert!((od_turned - 15.0).abs() <= 0.35, "Expected Ø30mm OD (R=15) at Z=+40mm, got {od_turned}");
    assert!((id_drilled - 6.0).abs() <= 0.3, "Expected Ø12mm bore (R=6) at Z=+40mm, got {id_drilled}");

    // 2. Jaw collision check in jaw_stop mode catches cut below jaw_face_z + jaw_margin (18 + 2 = 20mm)
    let bad_jaw = src_jaw_stop.replace("line  dia 40mm, z 22mm", "line  dia 40mm, z 19mm");
    let (bad_rep, _) = validate_source(&bad_jaw);
    assert!(
        bad_rep.diagnostics.iter().any(|d| d.code == "CNC-L03"),
        "Expected CNC-L03 jaw clash when jaw_stop profile reaches Z=19mm < 18+2mm: {:?}",
        bad_rep.diagnostics
    );

    // 3. Op 1 (front-face Z0, parted at -32mm) -> Op 2 (jaw_stop Z0, flipped: true)
    let src_op1_op2 = r#"clearnc v1
program "Op1_Front_To_Op2_JawStop" {
  flavor: lathe
  units: metric
  material: "6061-T6"
}
stock { form: round_bar, dia: 48mm, stick_out: 60mm }
tools {
  tool od_r   { type: od_turn, insert: "CNMG120408", hand: right, nose_rad: 0.8mm }
  tool cutoff { type: part_off, width: 3mm, max_dia: 55mm }
}
profile od_op1 (side: od) {
  start dia 0mm, z 0mm
  line  dia 26mm, z 0mm
  line  dia 26mm, z -15mm
  line  dia 40mm, z -15mm
  line  dia 40mm, z -32mm
}
setup "Op 1 - Front Face Z0" {
  workholding { chuck: hard_3jaw, grip_len: 20mm, jaw_face_z: -42mm }
  datum { work_offset: "G54", z_zero: finished_front_face }
  safety { safe_index: (dia 150mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2800 rpm }
  step "Face & Turn Op 1" {
    face { tool: od_r, from_z: 1mm, to_z: 0mm, doc: 1mm, speed: 240 m/min, feed: 0.20 mm/rev, coolant: flood }
    turn_rough { tool: od_r, profile: od_op1, doc: 2mm, leave_dia: 0.0mm, leave_z: 0.0mm, speed: 240 m/min, feed: 0.20 mm/rev, coolant: flood }
  }
  step "Part Off at -32mm" {
    part_off { tool: cutoff, at_z: -32mm, to_dia: dia 0mm, speed: 120 m/min, feed: 0.08 mm/rev, coolant: flood }
  }
}
setup "Op 2 - Flipped onto Jaw Stop Z0" {
  workholding { chuck: soft_jaws, grip_len: 14mm, jaw_face_z: 14mm, flipped: true, part_length: 31mm }
  datum { work_offset: "G55", z_zero: jaw_stop }
  safety { safe_index: (dia 150mm, z 70mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2800 rpm }
  step "Face Back Allowance 32->31mm" {
    face { tool: od_r, from_z: 32mm, to_z: 31mm, doc: 1mm, speed: 240 m/min, feed: 0.18 mm/rev, coolant: flood }
  }
}
"#;
    let res2 = compile_program_full(src_op1_op2, Some("fanuc_lathe"), None, Some(8031), Some(false), Some("high"));
    assert!(res2.ok, "Op1->Op2 jaw_stop failed:\n{}", res2.validation.format_human());
    let op2 = res2.simulation.as_ref().unwrap().setups[1].lathe.as_ref().unwrap();
    // z_prev = -z_cur: Op 1's Ø26mm (R=13) nose at z_prev = -6 sits inside Op 2 jaws at z_cur = +6!
    let (op2_nose_r, _) = sample_initial_at_z(op2, 6.0);
    // Op 1's Ø40mm (R=20) body at z_prev = -25 sits at Op 2 z_cur = +25!
    let (op2_body_r, _) = sample_initial_at_z(op2, 25.0);
    assert!((op2_nose_r - 13.0).abs() <= 0.4, "Expected Op 1 Ø26mm nose seated at Op 2 Z=+6mm, got R={op2_nose_r}");
    assert!((op2_body_r - 20.0).abs() <= 0.4, "Expected Op 1 Ø40mm body at Op 2 Z=+25mm, got R={op2_body_r}");
}

#[test]
fn bar_stop_locate_datum_and_check_tool_work_in_probe_and_manual_modes_across_controllers() {
    let src = r#"clearnc v1
program "Lathe_Shop_Floor_Ops" {
  flavor: lathe
  units: metric
  material: "6061-T6"
}
stock { form: round_bar, dia: 40mm, stick_out: 60mm }
tools {
  tool stop_bar { type: bar_stop }
  tool z_probe  { type: touch_probe, dia: 6mm }
  tool od_r     { type: od_turn, nose_rad: 0.8mm }
  tool cutoff   { type: part_off, width: 3mm, max_dia: 50mm }
}
setup "Op 1 - Pull, Probe, Face, Part & Check" {
  workholding { chuck: hard_3jaw, grip_len: 20mm, jaw_face_z: -48mm }
  datum { work_offset: "G54", z_zero: finished_front_face }
  safety { safe_index: (dia 140mm, z 45mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2600 rpm }
  step "Pull Bar to Stop" {
    bar_stop { tool: stop_bar, z: 1.0mm, dia: dia 0mm, feed: 250 mm/min, pause_note: "PULL BAR TO STOP & CLAMP" }
  }
  step "Locate Front Face Z0" {
    locate_datum {
      work_offset: "G54"
      z: front_face(expected_z: 1.0mm, tol: 0.5mm)
      probe_tool: z_probe
      manual_method: skim_face
      manual_note: "TOUCH FRONT FACE"
    }
  }
  step "Face & Part Off" {
    face { tool: od_r, from_z: 1.0mm, to_z: 0mm, doc: 1.0mm, speed: 220 m/min, feed: 0.20 mm/rev, coolant: flood }
    part_off { tool: cutoff, at_z: -30mm, to_dia: dia 0mm, speed: 120 m/min, feed: 0.08 mm/rev, coolant: flood }
  }
  step "Verify Parting Blade Integrity" {
    check_tool { tool: cutoff, mode: breakage, tol: 0.1mm }
  }
}
"#;

    // Probe mode across Syntec/Fanuc, Siemens, Okuma
    for (ctrl, probe_sig, chk_sig) in [
        ("syntec_22ta", "G65 P9811 Z1. H0.5 S54", "G65 P9858"),
        ("siemens_828d_lathe", "CYCLE978(", "CYCLE982("),
        ("okuma_lb3000_ex2", "CALL OO10", "CALL OO30"),
    ] {
        let res = compile_program_with_pickup_mode(
            src,
            Some(ctrl),
            None,
            Some(8040),
            Some(false),
            Some("standard"),
            Some(true),
            Some("probe"),
        );
        assert!(res.ok, "probe ctrl={ctrl} failed:\n{}", res.validation.format_human());
        assert_eq!(res.simulation.as_ref().unwrap().collision_count, 0, "probe ctrl={ctrl} sim collisions: {:?}", res.simulation.as_ref().unwrap().collisions);
        let gcv = res.gcode_verification.as_ref().unwrap();
        assert!(gcv.ok, "probe ctrl={ctrl} gcode verify failed: {:?}", gcv.issues);
        let nc = gcode_text(res.gcode.as_ref().unwrap());
        assert!(nc.contains("PULL BAR TO STOP"), "ctrl={ctrl} missing bar_stop M00:\n{nc}");
        assert!(nc.contains(probe_sig), "ctrl={ctrl} missing probe macro '{probe_sig}':\n{nc}");
        assert!(nc.contains(chk_sig), "ctrl={ctrl} missing tool-setter macro '{chk_sig}':\n{nc}");
    }

    // Manual mode across Fanuc & Siemens
    for ctrl in ["fanuc_lathe", "siemens_828d_lathe"] {
        let res = compile_program_with_pickup_mode(
            src,
            Some(ctrl),
            None,
            Some(8041),
            Some(false),
            Some("standard"),
            Some(false),
            Some("manual"),
        );
        assert!(res.ok, "manual ctrl={ctrl} failed:\n{}", res.validation.format_human());
        let gcv = res.gcode_verification.as_ref().unwrap();
        assert!(gcv.ok, "manual ctrl={ctrl} gcode verify failed: {:?}", gcv.issues);
        let nc = gcode_text(res.gcode.as_ref().unwrap());
        assert!(nc.contains("MANUAL Z0 LOCATE"), "manual ctrl={ctrl} missing M00 locate:\n{nc}");
        assert!(nc.contains("M01"), "manual ctrl={ctrl} missing M01 check_tool:\n{nc}");
        assert!(nc.contains("INSPECT TOOL 'CUTOFF' FOR BREAKAGE"), "manual ctrl={ctrl} missing check_tool note:\n{nc}");
    }
}

#[test]
fn remaining_stock_auto_work_shift_emits_g52_trans_and_honors_manual_opt_out() {
    let make_src = |z_shift_line: &str| {
        format!(
            r#"clearnc v1
program "Remaining_Stock_Work_Shift" {{
  flavor: lathe
  units: metric
  material: "6061-T6"
}}
stock {{ form: round_bar, dia: 45mm, stick_out: 90mm }}
tools {{
  tool od_r   {{ type: od_turn, nose_rad: 0.8mm }}
  tool cutoff {{ type: part_off, width: 3.0mm, max_dia: 55mm }}
}}
setup "Op 1 - Part 1" {{
  workholding {{ chuck: hard_3jaw, grip_len: 25mm, jaw_face_z: -90mm }}
  datum {{ work_offset: "G54", z_zero: finished_front_face }}
  safety {{ safe_index: (dia 150mm, z 40mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2600 rpm }}
  step "Face & Part Off" {{
    face {{ tool: od_r, from_z: 1.0mm, to_z: 0mm, doc: 1.0mm, speed: 240 m/min, feed: 0.20 mm/rev, coolant: flood }}
    part_off {{ tool: cutoff, at_z: -30mm, to_dia: dia 0mm, speed: 120 m/min, feed: 0.08 mm/rev, coolant: flood }}
  }}
}}
setup "Op 2 - Part 2 on Remaining Stub" {{
  workholding {{ chuck: hard_3jaw, from_setup: 1, workpiece: remaining_stock, grip_len: 25mm }}
  datum {{ z_zero: finished_front_face {z_shift_line} }}
  safety {{ safe_index: (dia 150mm, z 40mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2600 rpm }}
  step "Face Remnant" {{
    face {{ tool: od_r, from_z: 0.5mm, to_z: 0mm, doc: 0.5mm, speed: 240 m/min, feed: 0.16 mm/rev, coolant: flood }}
  }}
}}
"#
        )
    };

    // Auto work shift: -(30 + 3 kerf + 0.5 face cleanup) = -33.500mm
    let auto_src = make_src("");
    for (ctrl, shift_on, shift_off) in [
        ("syntec_22ta", "G52 Z-33.500", "G52 Z0."),
        ("haas_st20", "G52 Z-33.500", "G52 Z0."),
        ("siemens_828d_lathe", "TRANS Z-33.500", "TRANS ; CANCEL"),
        ("okuma_lb3000_ex2", "Z-33.500MM", "VZOFZ"),
    ] {
        let res = compile_program_full(&auto_src, Some(ctrl), None, Some(8050), Some(false), Some("standard"));
        assert!(res.ok, "remaining_stock ctrl={ctrl} failed:\n{}", res.validation.format_human());
        let gcv = res.gcode_verification.as_ref().unwrap();
        assert!(gcv.ok, "remaining_stock ctrl={ctrl} gcode verify failed: {:?}", gcv.issues);
        let nc = gcode_text(res.gcode.as_ref().unwrap());
        assert!(nc.contains(shift_on), "ctrl={ctrl} missing shift '{shift_on}':\n{nc}");
        assert!(nc.contains(shift_off), "ctrl={ctrl} missing shift cancel/note '{shift_off}':\n{nc}");
    }

    // Manual opt-out suppresses G52 / TRANS
    let manual_src = make_src(", z_shift: manual");
    let res_man = compile_program_full(&manual_src, Some("fanuc_lathe"), None, Some(8051), Some(false), Some("standard"));
    assert!(res_man.ok, "z_shift: manual failed:\n{}", res_man.validation.format_human());
    let nc_man = gcode_text(res_man.gcode.as_ref().unwrap());
    assert!(!nc_man.contains("G52 Z-33"), "z_shift: manual must not emit G52 shift:\n{nc_man}");
}

#[test]
fn remaining_stock_four_chained_setups_accumulate_g52_and_honor_pause_modes() {
    let make_4part = |pause_clause: &str| {
        format!(
            r#"clearnc v1
program "Chained_4Part_Bar_Work" {{
  flavor: lathe
  units: metric
  material: "6061-T6"
}}
stock {{ form: round_bar, dia: 30mm, stick_out: 95mm }}
tools {{
  tool od_r   {{ type: od_turn,  nose_rad: 0.8mm }}
  tool cutoff {{ type: part_off, width: 3.0mm, max_dia: 50mm }}
}}
setup "Op 1 - Spacer A (10mm)" {{
  workholding {{ chuck: hard_3jaw, grip_len: 25mm, jaw_face_z: -95mm }}
  datum {{ work_offset: "G54", z_zero: finished_front_face }}
  safety {{ safe_index: (dia 140mm, z 40mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2800 rpm }}
  step "Face & part off Part 1" {{
    face {{ tool: od_r, from_z: 1.0mm, to_z: 0mm, doc: 1.0mm, speed: 240 m/min, feed: 0.20 mm/rev, coolant: flood }}
    part_off {{ tool: cutoff, at_z: -10.0mm, to_dia: dia 0mm, speed: 120 m/min, feed: 0.08 mm/rev, coolant: flood }}
  }}
}}
setup "Op 2 - Washer B (5mm, no face)" {{
  workholding {{ chuck: hard_3jaw, from_setup: 1, workpiece: remaining_stock {pause_clause}, grip_len: 25mm }}
  datum {{ z_zero: finished_front_face }}
  safety {{ safe_index: (dia 140mm, z 40mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2800 rpm }}
  step "Part off Part 2" {{
    part_off {{ tool: cutoff, at_z: -5.0mm, to_dia: dia 0mm, speed: 120 m/min, feed: 0.08 mm/rev, coolant: flood }}
  }}
}}
setup "Op 3 - Bushing C (20mm + 2mm face)" {{
  workholding {{ chuck: hard_3jaw, from_setup: 2, workpiece: remaining_stock {pause_clause}, grip_len: 25mm }}
  datum {{ z_zero: finished_front_face }}
  safety {{ safe_index: (dia 140mm, z 40mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2800 rpm }}
  step "Face 2mm & part off Part 3" {{
    face {{ tool: od_r, from_z: 2.0mm, to_z: 0mm, doc: 1.0mm, speed: 240 m/min, feed: 0.18 mm/rev, coolant: flood }}
    part_off {{ tool: cutoff, at_z: -20.0mm, to_dia: dia 0mm, speed: 120 m/min, feed: 0.08 mm/rev, coolant: flood }}
  }}
}}
setup "Op 4 - Pin D (12mm + 4.5mm face)" {{
  workholding {{ chuck: hard_3jaw, from_setup: 3, workpiece: remaining_stock {pause_clause}, grip_len: 25mm }}
  datum {{ z_zero: finished_front_face }}
  safety {{ safe_index: (dia 140mm, z 40mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2800 rpm }}
  step "Face 4.5mm & part off Part 4" {{
    face {{ tool: od_r, from_z: 4.5mm, to_z: 0mm, doc: 1.5mm, speed: 240 m/min, feed: 0.18 mm/rev, coolant: flood }}
    part_off {{ tool: cutoff, at_z: -12.0mm, to_dia: dia 0mm, speed: 120 m/min, feed: 0.08 mm/rev, coolant: flood }}
  }}
}}
"#
        )
    };

    // 1. Default (M00) across Syntec, Fanuc, Haas, Siemens, Okuma:
    //    Setup 2: -(10 + 3) = -13.000
    //    Setup 3: -13 - (5 + 3 + 2.0) = -23.000
    //    Setup 4: -23 - (20 + 3 + 4.5) = -50.500
    let src_m00 = make_4part("");
    for (ctrl, s2, s3, s4) in [
        ("syntec_22ta", "G52 Z-13.000", "G52 Z-23.000", "G52 Z-50.500"),
        ("fanuc_lathe", "G52 Z-13.000", "G52 Z-23.000", "G52 Z-50.500"),
        ("haas_st20", "G52 Z-13.000", "G52 Z-23.000", "G52 Z-50.500"),
        ("siemens_828d_lathe", "TRANS Z-13.000", "TRANS Z-23.000", "TRANS Z-50.500"),
        ("okuma_lb3000_ex2", "Z-13.000MM", "Z-23.000MM", "Z-50.500MM"),
    ] {
        let res = compile_program_full(&src_m00, Some(ctrl), None, Some(8060), Some(false), Some("standard"));
        assert!(res.ok, "4-part ctrl={ctrl} failed:\n{}", res.validation.format_human());
        let sim = res.simulation.as_ref().expect("sim");
        assert!(sim.ok && sim.collision_count == 0, "4-part ctrl={ctrl} collisions: {:?}", sim.collisions);
        let gcv = res.gcode_verification.as_ref().expect("gcv");
        assert!(gcv.ok, "4-part ctrl={ctrl} gcv failed: {:?}", gcv.issues);
        let nc = gcode_text(res.gcode.as_ref().unwrap());
        assert!(nc.contains(s2), "ctrl={ctrl} missing Setup 2 cumulative shift '{s2}':\n{nc}");
        assert!(nc.contains(s3), "ctrl={ctrl} missing Setup 3 cumulative shift '{s3}':\n{nc}");
        assert!(nc.contains(s4), "ctrl={ctrl} missing Setup 4 cumulative shift '{s4}':\n{nc}");
        assert_eq!(nc.matches("M00 ").count(), 3, "ctrl={ctrl} expected 3 M00 stops by default:\n{nc}");
    }

    // 2. pause: m01 -> M01 optional stops, zero M00
    let src_m01 = make_4part(", pause: m01");
    let res_m01 = compile_program_full(&src_m01, Some("syntec_22ta"), None, Some(8061), Some(false), Some("standard"));
    assert!(res_m01.ok, "pause: m01 failed:\n{}", res_m01.validation.format_human());
    assert!(res_m01.gcode_verification.as_ref().unwrap().ok);
    let nc_m01 = gcode_text(res_m01.gcode.as_ref().unwrap());
    assert!(!nc_m01.contains("M00"), "pause: m01 must not emit M00:\n{nc_m01}");
    assert_eq!(nc_m01.matches("M01 (OPTIONAL STOP").count(), 3, "Expected 3 M01 optional stops:\n{nc_m01}");

    // 3. pause: none -> continuous non-stop run, zero M00 and zero M01
    let src_none = make_4part(", pause: none");
    let res_none = compile_program_full(&src_none, Some("syntec_22ta"), None, Some(8062), Some(false), Some("standard"));
    assert!(res_none.ok, "pause: none failed:\n{}", res_none.validation.format_human());
    assert!(res_none.gcode_verification.as_ref().unwrap().ok);
    let nc_none = gcode_text(res_none.gcode.as_ref().unwrap());
    assert!(!nc_none.contains("M00"), "pause: none must not emit M00:\n{nc_none}");
    assert!(!nc_none.contains("M01"), "pause: none must not emit M01:\n{nc_none}");
    assert!(nc_none.contains("G52 Z-50.500"), "pause: none must still emit cumulative G52:\n{nc_none}");

    // 4. Safety check: pause: none on a physical chuck-flip (workpiece: parted) MUST be rejected!
    let unsafe_flip = r#"clearnc v1
program "Unsafe_Flip_No_Pause" { flavor: lathe, units: metric, material: "6061-T6" }
stock { form: round_bar, dia: 30mm, stick_out: 60mm }
tools {
  tool od_r   { type: od_turn,  nose_rad: 0.8mm }
  tool cutoff { type: part_off, width: 3.0mm, max_dia: 50mm }
}
setup "Op 1" {
  workholding { chuck: hard_3jaw, grip_len: 20mm, jaw_face_z: -50mm }
  datum { z_zero: finished_front_face }
  safety { safe_index: (dia 120mm, z 40mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2800 rpm }
  step "Part off" { part_off { tool: cutoff, at_z: -20mm, to_dia: dia 0mm, speed: 120 m/min, feed: 0.08 mm/rev, coolant: flood } }
}
setup "Op 2 - Flipped" {
  workholding { chuck: soft_jaws, from_setup: 1, workpiece: parted, pause: none, grip_len: 10mm, jaw_face_z: -15mm }
  datum { z_zero: finished_front_face }
  safety { safe_index: (dia 120mm, z 40mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2800 rpm }
  step "Face back" { face { tool: od_r, from_z: 0.5mm, to_z: 0mm, doc: 0.5mm, speed: 240 m/min, feed: 0.16 mm/rev, coolant: flood } }
}
"#;
    let (rep_flip, _) = validate_source(unsafe_flip);
    assert!(!rep_flip.ok());
    assert!(
        rep_flip
            .diagnostics
            .iter()
            .any(|d| d.code == "CNC-L28" && d.rule == "lathe_pause_requires_remaining_stock"),
        "Expected lathe_pause_requires_remaining_stock error, got: {:?}",
        rep_flip.diagnostics
    );
}

#[test]
fn validation_diagnostics_cnc_l25_through_l31_catch_invalid_referencing() {
    // CNC-L25: invalid ref_edge + warning on non-grooving tool
    let src_l25 = r#"clearnc v1
program "Bad_Ref_Edge" { flavor: lathe, units: metric, material: "6061-T6" }
stock { form: round_bar, dia: 40mm, stick_out: 60mm }
tools {
  tool od_r   { type: od_turn, nose_rad: 0.8mm, ref_edge: center }
  tool cutoff { type: part_off, width: 3mm, ref_edge: diagonal_edge }
}
setup "Op 1" {
  workholding { chuck: hard_3jaw, grip_len: 20mm, jaw_face_z: -50mm }
  datum { z_zero: finished_front_face }
  safety { safe_index: (dia 140mm, z 40mm), max_spindle: 2500 rpm }
  step "Face" { face { tool: od_r, from_z: 1mm, to_z: 0mm, speed: 200 m/min, feed: 0.2 mm/rev, coolant: flood } }
}
"#;
    let (rep_l25, _) = validate_source(src_l25);
    assert!(rep_l25.diagnostics.iter().any(|d| d.code == "CNC-L25" && d.rule == "invalid_ref_edge"));
    assert!(rep_l25.diagnostics.iter().any(|d| d.code == "CNC-L25" && d.rule == "ref_edge_on_non_grooving_tool"));

    // CNC-L26: invalid depth_ref on tool and drill op
    let src_l26 = r#"clearnc v1
program "Bad_Depth_Ref" { flavor: lathe, units: metric, material: "6061-T6" }
stock { form: round_bar, dia: 40mm, stick_out: 60mm }
tools {
  tool d10 { type: twist_drill, dia: 10mm, depth_ref: mid_flute }
}
setup "Op 1" {
  workholding { chuck: hard_3jaw, grip_len: 20mm, jaw_face_z: -50mm }
  datum { z_zero: finished_front_face }
  safety { safe_index: (dia 140mm, z 40mm), max_spindle: 2500 rpm }
  step "Drill" { drill { tool: d10, depth: 15mm, depth_ref: shank_end, speed: 1500 rpm, feed: 0.15 mm/rev, coolant: flood } }
}
"#;
    let (rep_l26, _) = validate_source(src_l26);
    assert!(rep_l26.diagnostics.iter().filter(|d| d.code == "CNC-L26").count() >= 2);

    // CNC-L27: comp_mode: wear educational error + unknown comp_mode error
    let src_l27 = r#"clearnc v1
program "Bad_Comp_Mode" { flavor: lathe, units: metric, material: "6061-T6" }
stock { form: round_bar, dia: 40mm, stick_out: 60mm }
tools {
  tool od_f { type: od_turn, nose_rad: 0.4mm, comp_mode: wear }
}
profile p (side: od) {
  start dia 20mm, z 0mm
  line  dia 20mm, z -20mm
}
setup "Op 1" {
  workholding { chuck: hard_3jaw, grip_len: 20mm, jaw_face_z: -50mm }
  datum { z_zero: finished_front_face }
  safety { safe_index: (dia 140mm, z 40mm), max_spindle: 2500 rpm }
  step "Finish" { turn_finish { tool: od_f, profile: p, comp_mode: magic, speed: 220 m/min, feed: 0.1 mm/rev, coolant: flood } }
}
"#;
    let (rep_l27, _) = validate_source(src_l27);
    assert!(rep_l27.diagnostics.iter().any(|d| d.code == "CNC-L27" && d.rule == "lathe_comp_mode_wear_unsupported"));
    assert!(rep_l27.diagnostics.iter().any(|d| d.code == "CNC-L27" && d.rule == "invalid_comp_mode"));

    // CNC-L28, CNC-L29, CNC-L30, CNC-L31
    let src_misc = r#"clearnc v1
program "Bad_Datum_And_Shop_Ops" { flavor: lathe, units: metric, material: "6061-T6" }
stock { form: round_bar, dia: 40mm, stick_out: 60mm }
tools {
  tool od_r { type: od_turn, nose_rad: 0.8mm }
}
setup "Op 1" {
  workholding { chuck: hard_3jaw, grip_len: 20mm, jaw_face_z: -50mm }
  datum { z_zero: mystery_face, z_shift: teleport }
  safety { safe_index: (dia 140mm, z 40mm), max_spindle: 2500 rpm }
  step "Bad Ops" {
    bar_stop { tool: od_r, z: 0mm }
    locate_datum { probe_tool: od_r }
    check_tool { tool: od_r, mode: vibes }
  }
}
"#;
    let (rep_misc, _) = validate_source(src_misc);
    assert!(rep_misc.diagnostics.iter().any(|d| d.code == "CNC-L28" && d.rule == "invalid_lathe_z_zero"));
    assert!(rep_misc.diagnostics.iter().any(|d| d.code == "CNC-L28" && d.rule == "invalid_lathe_z_shift"));
    assert!(rep_misc.diagnostics.iter().any(|d| d.code == "CNC-L29" && d.rule == "bar_stop_tool_type"));
    assert!(rep_misc.diagnostics.iter().any(|d| d.code == "CNC-L30" && d.rule == "lathe_locate_datum_requires_z"));
    assert!(rep_misc.diagnostics.iter().any(|d| d.code == "CNC-L30" && d.rule == "lathe_locate_datum_probe_tool"));
    assert!(rep_misc.diagnostics.iter().any(|d| d.code == "CNC-L31" && d.rule == "invalid_check_tool_mode"));

    // Shoulder locate_datum + controller TNRC zero nose_rad warning + ID groove ref_edge: center
    let src_extra = r#"clearnc v1
program "Shoulder_And_ID_Groove_Ref" { flavor: lathe, units: metric, material: "6061-T6" }
stock { form: round_bar, dia: 44mm, stick_out: 60mm }
tools {
  tool z_probe { type: touch_probe, dia: 6mm }
  tool od_r    { type: od_turn, nose_rad: 0.8mm }
  tool od_f0   { type: od_turn, nose_rad: 0mm, comp_mode: controller }
  tool d20     { type: twist_drill, dia: 20mm, max_depth: 45mm }
  tool id_grv  { type: id_groove, width: 2.0mm, min_bore: 16mm, max_reach: 30mm, max_depth: 4mm, ref_edge: center }
}
profile od_p (side: od) {
  start dia 0mm, z 0mm
  line  dia 34mm, z 0mm
  line  dia 34mm, z -24mm
}
setup "Op 1" {
  workholding { chuck: hard_3jaw, grip_len: 20mm, jaw_face_z: -48mm }
  datum { work_offset: "G54", z_zero: finished_front_face }
  safety { safe_index: (dia 140mm, z 40mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2600 rpm }
  step "Probe Shoulder" {
    locate_datum {
      work_offset: "G54"
      z: shoulder(at_dia: 36mm, expected_z: -10mm, tol: 0.2mm)
      probe_tool: z_probe
    }
  }
  step "Rough & Finish OD" {
    face { tool: od_r, from_z: 1mm, to_z: 0mm, doc: 1mm, speed: 220 m/min, feed: 0.2 mm/rev, coolant: flood }
    turn_rough { tool: od_r, profile: od_p, doc: 2mm, leave_dia: 0.4mm, leave_z: 0.1mm, speed: 220 m/min, feed: 0.2 mm/rev, coolant: flood }
    turn_finish { tool: od_f0, profile: od_p, speed: 250 m/min, feed: 0.1 mm/rev, coolant: flood }
  }
  step "Drill & ID Groove (center ref_edge)" {
    drill { tool: d20, depth: 26mm, speed: 1200 rpm, feed: 0.15 mm/rev, coolant: flood }
    groove { tool: id_grv, side: id, z_start: -14mm, width: 2.0mm, to_dia: dia 24mm, peck: 1.0mm, speed: 110 m/min, feed: 0.06 mm/rev, coolant: flood }
  }
}
"#;
    let res_extra = compile_program_with_pickup_mode(
        src_extra,
        Some("fanuc_lathe"),
        None,
        Some(8060),
        Some(false),
        Some("high"),
        Some(true),
        Some("probe"),
    );
    assert!(res_extra.ok, "extra test failed:\n{}", res_extra.validation.format_human());
    assert!(
        res_extra
            .validation
            .diagnostics
            .iter()
            .any(|d| d.code == "CNC-L27" && d.rule == "controller_tnrc_zero_nose_rad"),
        "Expected CNC-L27 warning for nose_rad=0 with comp_mode: controller"
    );
    let nc_extra = gcode_text(res_extra.gcode.as_ref().unwrap());
    assert!(nc_extra.contains("G65 P9811 Z-10. H0.2 S54"), "Expected shoulder Z probe macro:\n{nc_extra}");
    // ID groove at z_start=-14mm with width=2mm and ref_edge: center programs Z-15.
    assert!(nc_extra.contains("Z-15."), "Expected ID groove center-shifted Z-15.:\n{nc_extra}");
    let lathe_extra = res_extra.simulation.as_ref().unwrap().setups[0].lathe.as_ref().unwrap();
    let (_, id_grv_r) = sample_final_at_z(lathe_extra, -15.0);
    assert!((id_grv_r - 12.0).abs() <= 0.35, "Expected physical ID groove Ø24mm (R=12) at Z=-15mm, got {id_grv_r}");
}
