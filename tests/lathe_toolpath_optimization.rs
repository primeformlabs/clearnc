//! End-to-end integration tests for optimal lathe wide grooving (plunge-then-turn roughing +
//! continuous wall-and-floor finishing) and G71-style profile-following roughing cleanup passes
//! (`turn_rough`, `bore_rough`).

use clearnc::{
    certify_program, compile_program_full, CertifyExecOptions, CertifyRequest, CompiledGcode,
};

fn assert_clean_and_certified(src: &str, controller: &str, label: &str) -> clearnc::CompileResult {
    let res = compile_program_full(src, Some(controller), None, None, Some(true), Some("fine"));
    assert!(
        res.ok,
        "[{label}] ({controller}) compilation failed:\n{}",
        res.validation.format_human()
    );
    let sim = res.simulation.as_ref().expect("simulation missing");
    assert_eq!(
        sim.collision_count, 0,
        "[{label}] ({controller}) had simulation collisions: {:?}",
        sim.collisions
    );
    let gcv = res
        .gcode_verification
        .as_ref()
        .expect("gcode_verification missing");
    assert!(
        gcv.ok && gcv.sim_collisions_total == 0 && gcv.gouges.is_empty(),
        "[{label}] ({controller}) failed gcode_verify: issues={:?}, gouges={:?}",
        gcv.issues,
        gcv.gouges
    );

    let cert = certify_program(
        &CertifyRequest {
            source: src.to_string(),
            controller: Some(controller.to_string()),
            tooling_map: None,
            tool_offsets: None,
            program_number: None,
            optimize_tool_changes: Some(true),
            resolution: Some("standard".into()),
            mill3_post: None,
            lathe_post: None,
            has_probe: None,
            pickup_mode: None,
            gcode_override: None,
        },
        &CertifyExecOptions::default(),
    );
    assert!(
        cert.ok,
        "[{label}] ({controller}) failed Lean 4 SafetyGate certification: {:?}",
        cert.failures
    );
    res
}

fn canonical_gcode(gc: &CompiledGcode) -> String {
    match gc {
        CompiledGcode::Single(s) => s.clone(),
        CompiledGcode::Setups(map) => map.values().cloned().collect::<Vec<_>>().join("\n"),
    }
}

#[test]
fn wide_od_groove_plunge_and_turn_roughing_with_continuous_floor_finish() {
    let src = r#"
clearnc v1

program "Wide_OD_Groove_Test" {
  flavor:   lathe
  units:    metric
  material: "4140" (28 HRC)
}

stock {
  form:      round_bar
  dia:       40mm
  stick_out: 75mm
}

tools {
  tool od_rough  { type: od_turn,   insert: "CNMG120408", hand: right, nose_rad: 0.8mm, approach: 95deg }
  tool od_groove { type: od_groove, width: 3.0mm, max_depth: 10mm }
}

setup "Op 1 - Wide OD Groove" {
  workholding {
    chuck:      hard_3jaw
    grip_len:   20mm
    jaw_face_z: -60mm
  }
  datum { z_zero: finished_front_face }
  safety {
    safe_index:    (dia 140mm, z 50mm)
    clearance_rad: 2mm
    clearance_z:   2mm
    max_spindle:   2500 rpm
  }
  step "Face front" {
    face {
      tool: od_rough, from_z: 1mm, to_z: 0mm, doc: 1mm,
      speed: 180 m/min, feed: 0.2 mm/rev, coolant: flood
    }
  }
  step "Cut 12mm wide OD groove with 3mm tool" {
    groove {
      tool:         od_groove
      side:         od
      z_start:      -18mm
      width:        12.0mm
      to_dia:       dia 28.0mm
      peck:         1.5mm
      edge_chamfer: 0.3mm
      speed:        110 m/min
      feed:         0.08 mm/rev
      coolant:      flood
    }
  }
}
"#;

    // Verify across ISO lathe dialects with full Lean 4 certification
    for ctrl in ["fanuc_lathe", "syntec_22ta", "haas_st20", "dmg_mori_nlx2500_700"] {
        assert_clean_and_certified(src, ctrl, "wide_od_groove");
    }
    // Also verify native Siemens SINUMERIK & Okuma OSP-L dialects (0 collisions, 0 gouges)
    for ctrl in ["siemens_828d_lathe", "okuma_lb3000_ex2"] {
        let r = compile_program_full(src, Some(ctrl), None, None, Some(true), Some("standard"));
        assert!(r.ok, "[wide_od_groove] ({ctrl}) compile failed: {}", r.validation.format_human());
        assert_eq!(r.simulation.as_ref().unwrap().collision_count, 0);
        let gcv = r.gcode_verification.as_ref().unwrap();
        assert!(gcv.ok && gcv.sim_collisions_total == 0 && gcv.gouges.is_empty());
    }

    let res = assert_clean_and_certified(src, "fanuc_lathe", "wide_od_groove_detail");
    let plan = res.motion_plan.as_ref().expect("plan missing");
    let groove_moves: Vec<_> = plan.setups[0]
        .moves
        .iter()
        .filter(|m| m.op_kind == "groove")
        .collect();

    // 1. Verify plunge-then-turn roughing uses controlled axial turning sweeps (not pure vertical plunges)
    //    between z_rf = -18.1 and z_rr = -26.9 (width 12mm, tool 3mm -> wall2 at -27.0, fin_z = 0.1mm)
    let mut cur_d = 44.0_f64;
    let mut cur_z = 0.0_f64;
    let mut rough_turn_sweeps = 0usize;
    let mut full_floor_finish_sweeps = 0usize;
    let mut radial_retracts_to_safe = 0usize;

    for m in &groove_moves {
        let next_d = m.dia.unwrap_or(cur_d);
        let next_z = m.z.unwrap_or(cur_z);
        if m.kind == "linear" && (next_d - cur_d).abs() < 1e-4 && (next_z - cur_z).abs() > 5.0 {
            if (next_d - 28.0).abs() < 1e-3 && (cur_z - (-18.0)).abs() < 1e-3 && (next_z - (-27.0)).abs() < 1e-3 {
                full_floor_finish_sweeps += 1;
            } else if next_d > 28.05 && next_d < 40.0 {
                rough_turn_sweeps += 1;
            }
        }
        if m.kind == "rapid" && next_d >= 43.9 && cur_d < 40.0 {
            radial_retracts_to_safe += 1;
        }
        cur_d = next_d;
        cur_z = next_z;
    }

    assert!(
        rough_turn_sweeps >= 4,
        "Expected staged plunge-then-turn axial roughing sweeps, got {rough_turn_sweeps}"
    );
    assert_eq!(
        full_floor_finish_sweeps, 1,
        "Expected exactly 1 unbroken full-floor finish sweep from Z-18 to Z-27 at Ø28mm, got {full_floor_finish_sweeps}"
    );
    assert!(
        radial_retracts_to_safe <= 4,
        "Expected minimal full radial retracts (<=4 vs 20+ naive plunge-only), got {radial_retracts_to_safe}"
    );

    // 2. Verify simulated groove floor is uniformly flat at R=14.0mm across the entire 12mm span
    //    ([-30.0 .. -18.0]) with zero floor cusps or uncut ridges.
    let sim = res.simulation.as_ref().unwrap();
    let lathe = sim.setups[0].lathe.as_ref().unwrap();
    let mut floor_bins = 0usize;
    for (i, &z) in lathe.z_bins.iter().enumerate() {
        if z <= -18.4 && z >= -29.6 {
            floor_bins += 1;
            assert!(
                (lathe.final_od_r[i] - 14.0).abs() <= 0.05,
                "Groove floor cusp/ridge at Z={z:.2}mm: expected R=14.00mm, got R={:.2}mm",
                lathe.final_od_r[i]
            );
        }
    }
    assert!(floor_bins >= 20, "Expected >= 20 sampled bins across 12mm groove floor, got {floor_bins}");
}

#[test]
fn wide_id_groove_inside_bored_hole_is_safe_flat_and_certified() {
    let src = r#"
clearnc v1

program "Wide_ID_Groove_Test" {
  flavor:   lathe
  units:    metric
  material: "6061-T6"
}

stock {
  form:      round_bar
  dia:       50mm
  stick_out: 70mm
}

tools {
  tool od_rough  { type: od_turn,     insert: "CNMG120408", hand: right, nose_rad: 0.8mm }
  tool drill_18  { type: twist_drill, dia: 18mm, max_depth: 60mm }
  tool bore_bar  { type: id_bore,     min_bore: 16mm, max_reach: 50mm, nose_rad: 0.4mm }
  tool id_groove { type: id_groove,   width: 3.0mm, min_bore: 18mm, max_reach: 45mm, max_depth: 6mm }
}

profile main_bore (side: id) {
  start dia 24mm, z 0mm
  line  dia 24mm, z -40mm
}

setup "Op 1 - Bore & Wide ID Groove" {
  workholding {
    chuck:      hard_3jaw
    grip_len:   20mm
    jaw_face_z: -55mm
  }
  datum { z_zero: finished_front_face }
  safety {
    safe_index:    (dia 150mm, z 50mm)
    clearance_rad: 2mm
    clearance_z:   2mm
    max_spindle:   2500 rpm
  }
  step "Face front" {
    face {
      tool: od_rough, from_z: 1mm, to_z: 0mm, doc: 1mm,
      speed: 220 m/min, feed: 0.2 mm/rev, coolant: flood
    }
  }
  step "Drill and bore Ø24mm" {
    drill {
      tool: drill_18, depth: 44mm, peck: 6mm,
      speed: 1200 rpm, feed: 0.16 mm/rev, coolant: flood
    }
    bore_rough {
      tool: bore_bar, profile: main_bore, doc: 1.5mm, leave_dia: 0.4mm,
      speed: 180 m/min, feed: 0.16 mm/rev, coolant: flood
    }
    bore_finish {
      tool: bore_bar, profile: main_bore,
      speed: 220 m/min, feed: 0.09 mm/rev, coolant: flood
    }
  }
  step "Cut 10mm wide ID groove inside Ø24mm bore to Ø30mm" {
    groove {
      tool:         id_groove
      side:         id
      z_start:      -14mm
      width:        10.0mm
      to_dia:       dia 30.0mm
      peck:         1.5mm
      edge_chamfer: 0.25mm
      speed:        120 m/min
      feed:         0.07 mm/rev
      coolant:      flood
    }
  }
}
"#;

    let res = assert_clean_and_certified(src, "fanuc_lathe", "wide_id_groove");
    assert_clean_and_certified(src, "syntec_22ta", "wide_id_groove_syntec");

    let plan = res.motion_plan.as_ref().unwrap();
    let groove_moves: Vec<_> = plan.setups[0]
        .moves
        .iter()
        .filter(|m| m.op_kind == "groove")
        .collect();

    // Verify unbroken full-floor ID sweep from Z-14 to Z-21 at Ø30.0mm, and every axial rapid stays <= safe_id_dia (< 24mm)
    let mut cur_d = 20.0_f64;
    let mut cur_z = 2.0_f64;
    let mut floor_sweeps = 0usize;
    let mut rough_sweeps = 0usize;
    for m in &groove_moves {
        let next_d = m.dia.unwrap_or(cur_d);
        let next_z = m.z.unwrap_or(cur_z);
        if m.kind == "rapid" && (next_z - cur_z).abs() > 1e-4 && (cur_z < 0.0 || next_z < 0.0) {
            assert!(
                cur_d <= 20.5 && next_d <= 20.5,
                "ID groove axial rapid inside bore must stay within safe bore clearance (<=20.5mm), saw Ø{cur_d:.2}->Ø{next_d:.2} at Z{cur_z:.2}->Z{next_z:.2}"
            );
        }
        if m.kind == "linear" && (next_d - cur_d).abs() < 1e-4 && (next_z - cur_z).abs() > 4.0 {
            if (next_d - 30.0).abs() < 1e-3 && (cur_z - (-14.0)).abs() < 1e-3 && (next_z - (-21.0)).abs() < 1e-3 {
                floor_sweeps += 1;
            } else if next_d > 24.05 && next_d < 29.95 {
                rough_sweeps += 1;
            }
        }
        cur_d = next_d;
        cur_z = next_z;
    }
    assert!(rough_sweeps >= 2, "Expected staged ID plunge-then-turn sweeps, got {rough_sweeps}");
    assert_eq!(floor_sweeps, 1, "Expected 1 continuous unbroken ID floor sweep, got {floor_sweeps}");

    // Verify simulated ID groove floor is flat at R=15.0mm across [-24.0 .. -14.0]
    let sim = res.simulation.as_ref().unwrap();
    let lathe = sim.setups[0].lathe.as_ref().unwrap();
    let mut floor_bins = 0usize;
    for (i, &z) in lathe.z_bins.iter().enumerate() {
        if z <= -14.4 && z >= -23.6 {
            floor_bins += 1;
            assert!(
                (lathe.final_id_r[i] - 15.0).abs() <= 0.05,
                "ID groove floor cusp at Z={z:.2}mm: expected R=15.00mm, got R={:.2}mm",
                lathe.final_id_r[i]
            );
        }
    }
    assert!(floor_bins >= 15, "Expected >= 15 bins across 10mm ID groove floor");
}

#[test]
fn narrow_groove_preserves_legacy_plunge_behavior_and_drive_shaft_certifies() {
    let narrow_src = r#"
clearnc v1

program "Narrow_Groove_Test" {
  flavor:   lathe
  units:    metric
  material: "EN8"
}

stock { form: round_bar, dia: 36mm, stick_out: 60mm }

tools {
  tool od_groove { type: od_groove, width: 3.0mm, max_depth: 8mm }
}

setup "Op 1" {
  workholding { chuck: hard_3jaw, grip_len: 18mm, jaw_face_z: -50mm }
  datum { z_zero: finished_front_face }
  safety { safe_index: (dia 120mm, z 40mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2000 rpm }
  step "Narrow 3.5mm groove (<= 1.35 * 3.0 = 4.05mm)" {
    groove {
      tool: od_groove, side: od, z_start: -20mm, width: 3.5mm, to_dia: dia 28mm,
      peck: 1.5mm, speed: 110 m/min, feed: 0.08 mm/rev, coolant: flood
    }
  }
}
"#;
    let res = assert_clean_and_certified(narrow_src, "fanuc_lathe", "narrow_groove");
    let plan = res.motion_plan.as_ref().unwrap();
    let groove_moves: Vec<_> = plan.setups[0]
        .moves
        .iter()
        .filter(|m| m.op_kind == "groove")
        .collect();
    // Narrow groove should emit pure radial linear plunges only (zero axial linear sweeps)
    let mut cur_z = 0.0_f64;
    for m in &groove_moves {
        let next_z = m.z.unwrap_or(cur_z);
        if m.kind == "linear" {
            assert!(
                (next_z - cur_z).abs() < 1e-4,
                "Narrow groove must remain radial plunge-only, saw axial linear move Z{cur_z} -> Z{next_z}"
            );
        }
        cur_z = next_z;
    }

    // Verify examples/drive_shaft_lathe.cnc passes full sim, gouge_verify, and Lean 4 certification
    let ex_path = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("examples")
        .join("drive_shaft_lathe.cnc");
    let ds_src = std::fs::read_to_string(ex_path).expect("read drive_shaft_lathe.cnc");
    assert_clean_and_certified(&ds_src, "syntec_22ta", "drive_shaft_syntec");
    assert_clean_and_certified(&ds_src, "fanuc_lathe", "drive_shaft_fanuc");
}

#[test]
fn tapered_and_filleted_od_turn_rough_cleanup_pass_removes_staircase_cusps() {
    let make_src = |cleanup_opt: &str| {
        format!(
            r#"
clearnc v1

program "Tapered_Shaft_Cleanup" {{
  flavor:   lathe
  units:    metric
  material: "4140" (28 HRC)
}}

stock {{
  form:      round_bar
  dia:       48mm
  stick_out: 80mm
}}

tools {{
  tool od_rough  {{ type: od_turn, insert: "CNMG120408", hand: right, nose_rad: 0.8mm, approach: 95deg }}
  tool od_finish {{ type: od_turn, insert: "VNMG160404", hand: right, nose_rad: 0.4mm, approach: 93deg }}
}}

profile tapered_shaft (side: od) {{
  start dia 0mm,  z 0mm
  line  dia 20mm, z 0mm    chamfer 1.5mm
  line  dia 20mm, z -10mm
  line  dia 34mm, z -34mm  fillet rad 2.0mm
  line  dia 34mm, z -50mm  fillet rad 2.0mm
  line  dia 44mm, z -50mm
  line  dia 44mm, z -65mm
}}

setup "Op 1" {{
  workholding {{ chuck: hard_3jaw, grip_len: 20mm, jaw_face_z: -72mm }}
  datum {{ z_zero: finished_front_face }}
  safety {{ safe_index: (dia 150mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2500 rpm }}
  step "Face" {{
    face {{ tool: od_rough, from_z: 1mm, to_z: 0mm, doc: 1mm, speed: 180 m/min, feed: 0.22 mm/rev, coolant: flood }}
  }}
  step "Rough Tapered OD" {{
    turn_rough {{
      tool:      od_rough
      profile:   tapered_shaft
      doc:       2.0mm
      leave_dia: 0.6mm
      leave_z:   0.2mm
      {cleanup_opt}
      speed:     180 m/min
      feed:      0.26 mm/rev
      coolant:   flood
    }}
  }}
  step "Finish Tapered OD" {{
    turn_finish {{
      tool:    od_finish
      profile: tapered_shaft
      speed:   220 m/min
      feed:    0.12 mm/rev
      coolant: flood
    }}
  }}
}}
"#
        )
    };

    let res_auto = assert_clean_and_certified(&make_src(""), "fanuc_lathe", "taper_od_auto");
    let res_off =
        assert_clean_and_certified(&make_src("cleanup_pass: false"), "fanuc_lathe", "taper_od_off");

    // 1. Auto cleanup emits diagonal taper and arc moves inside turn_rough; cleanup_pass: false does not
    let auto_rough_moves: Vec<_> = res_auto.motion_plan.as_ref().unwrap().setups[0]
        .moves
        .iter()
        .filter(|m| m.op_kind == "turn_rough")
        .collect();
    let off_rough_moves: Vec<_> = res_off.motion_plan.as_ref().unwrap().setups[0]
        .moves
        .iter()
        .filter(|m| m.op_kind == "turn_rough")
        .collect();
    assert!(
        auto_rough_moves.iter().any(|m| m.kind == "arc_cw" || m.kind == "arc_ccw"),
        "Auto cleanup pass on filleted OD shaft should trace fillet arcs"
    );
    assert!(
        !off_rough_moves.iter().any(|m| m.kind == "arc_cw" || m.kind == "arc_ccw"),
        "cleanup_pass: false should not emit profile cleanup arcs"
    );

    // 2. Compare simulated stock remaining on the taper (Z = -14mm .. -30mm) right after Step 2 (turn_rough):
    //    Nominal taper goes linearly from (Z=-10, R=10) to (Z=-34, R=17) -> R_nom(z) = 10 + 7 * (-10 - z) / 24.
    //    With leave_dia=0.6mm (leave_r=0.3mm) and leave_z=0.2mm, cleanup pass should leave uniform stock
    //    (max excess over nominal <= 0.65mm) with zero gouging (< 0.25mm), whereas box-only leaves ~2.0mm staircase steps!
    let snap_auto = &res_auto.simulation.as_ref().unwrap().setups[0]
        .lathe
        .as_ref()
        .unwrap()
        .step_snapshots[1];
    let snap_off = &res_off.simulation.as_ref().unwrap().setups[0]
        .lathe
        .as_ref()
        .unwrap()
        .step_snapshots[1];
    let z_bins = &res_auto.simulation.as_ref().unwrap().setups[0]
        .lathe
        .as_ref()
        .unwrap()
        .z_bins;

    let mut max_stock_auto = 0.0_f64;
    let mut min_stock_auto = f64::INFINITY;
    let mut max_stock_off = 0.0_f64;
    for (i, &z) in z_bins.iter().enumerate() {
        if z <= -14.0 && z >= -30.0 {
            let r_nom = 10.0 + 7.0 * (-10.0 - z) / 24.0;
            let rem_auto = snap_auto.od_r[i] - r_nom;
            let rem_off = snap_off.od_r[i] - r_nom;
            max_stock_auto = max_stock_auto.max(rem_auto);
            min_stock_auto = min_stock_auto.min(rem_auto);
            max_stock_off = max_stock_off.max(rem_off);
        }
    }

    assert!(
        min_stock_auto >= 0.25,
        "Cleanup pass must preserve leave_dia/leave_z stock on taper (min remaining={min_stock_auto:.3}mm)"
    );
    assert!(
        max_stock_auto <= 0.65,
        "Cleanup pass must remove staircase cusps on taper (max remaining={max_stock_auto:.3}mm)"
    );
    assert!(
        max_stock_off > 1.5,
        "Baseline without cleanup_pass should show coarse box staircase steps (got {max_stock_off:.3}mm)"
    );

    // 3. Straight stepped cylindrical OD profile (zero tapers/chamfers/fillets) stays untouched
    let straight_src = r#"
clearnc v1
program "Straight_Stepped_OD" { flavor: lathe, units: metric, material: "EN8" }
stock { form: round_bar, dia: 40mm, stick_out: 60mm }
tools { tool od_rough { type: od_turn, insert: "CNMG120408", hand: right, nose_rad: 0.8mm } }
profile stepped_od (side: od) {
  start dia 0mm,  z 0mm
  line  dia 24mm, z 0mm
  line  dia 24mm, z -20mm
  line  dia 36mm, z -20mm
  line  dia 36mm, z -45mm
}
setup "Op 1" {
  workholding { chuck: hard_3jaw, grip_len: 15mm, jaw_face_z: -52mm }
  datum { z_zero: finished_front_face }
  safety { safe_index: (dia 120mm, z 40mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2200 rpm }
  step "Rough" {
    turn_rough {
      tool: od_rough, profile: stepped_od, doc: 2.0mm, leave_dia: 0.5mm, leave_z: 0.15mm,
      speed: 180 m/min, feed: 0.25 mm/rev, coolant: flood
    }
  }
}
"#;
    let straight_off = straight_src.replace(
        "leave_z: 0.15mm,",
        "leave_z: 0.15mm, cleanup_pass: false,",
    );
    let r_s1 = assert_clean_and_certified(straight_src, "fanuc_lathe", "straight_od_auto");
    let r_s2 = assert_clean_and_certified(&straight_off, "fanuc_lathe", "straight_od_off");
    assert_eq!(
        canonical_gcode(r_s1.gcode.as_ref().unwrap()),
        canonical_gcode(r_s2.gcode.as_ref().unwrap()),
        "Pure straight-stepped cylindrical OD profile must remain untouched when cleanup_pass is omitted"
    );
}

#[test]
fn tapered_and_filleted_id_bore_rough_cleanup_pass_and_back_taper_safety() {
    let bore_src = |cleanup_opt: &str| {
        format!(
            r#"
clearnc v1

program "Tapered_ID_Bore_Cleanup" {{
  flavor:   lathe
  units:    metric
  material: "6061-T6"
}}

stock {{
  form:      round_bar
  dia:       52mm
  stick_out: 65mm
}}

tools {{
  tool od_rough {{ type: od_turn,     insert: "CNMG120408", hand: right, nose_rad: 0.8mm }}
  tool drill_16 {{ type: twist_drill, dia: 16mm, max_depth: 55mm }}
  tool bore_bar {{ type: id_bore,     min_bore: 14mm, max_reach: 45mm, nose_rad: 0.4mm }}
}}

profile tapered_bore (side: id) {{
  start dia 32mm, z 0mm
  line  dia 28mm, z -4mm
  line  dia 28mm, z -12mm  fillet rad 1.5mm
  line  dia 20mm, z -28mm
  line  dia 20mm, z -36mm
}}

setup "Op 1" {{
  workholding {{ chuck: hard_3jaw, grip_len: 18mm, jaw_face_z: -52mm }}
  datum {{ z_zero: finished_front_face }}
  safety {{ safe_index: (dia 140mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2500 rpm }}
  step "Face" {{
    face {{ tool: od_rough, from_z: 1mm, to_z: 0mm, doc: 1mm, speed: 220 m/min, feed: 0.2 mm/rev, coolant: flood }}
  }}
  step "Drill pilot" {{
    drill {{ tool: drill_16, depth: 40mm, peck: 6mm, speed: 1200 rpm, feed: 0.16 mm/rev, coolant: flood }}
  }}
  step "Rough tapered bore" {{
    bore_rough {{
      tool:      bore_bar
      profile:   tapered_bore
      doc:       1.5mm
      leave_dia: 0.4mm
      leave_z:   0.15mm
      {cleanup_opt}
      speed:     160 m/min
      feed:      0.16 mm/rev
      coolant:   flood
    }}
  }}
  step "Finish tapered bore" {{
    bore_finish {{
      tool:    bore_bar
      profile: tapered_bore
      speed:   200 m/min
      feed:    0.09 mm/rev
      coolant: flood
    }}
  }}
}}
"#
        )
    };

    let res_auto = assert_clean_and_certified(&bore_src(""), "fanuc_lathe", "taper_id_auto");
    let res_off =
        assert_clean_and_certified(&bore_src("cleanup_pass: false"), "fanuc_lathe", "taper_id_off");

    // Verify cleanup pass left uniform bore allowance along the ID taper (Z = -15 .. -26)
    // Nominal ID taper: (Z=-12, R=14) -> (Z=-28, R=10) => R_nom(z) = 14 - 4 * (-12 - z) / 16
    let snap_auto = &res_auto.simulation.as_ref().unwrap().setups[0]
        .lathe
        .as_ref()
        .unwrap()
        .step_snapshots[2];
    let snap_off = &res_off.simulation.as_ref().unwrap().setups[0]
        .lathe
        .as_ref()
        .unwrap()
        .step_snapshots[2];
    let z_bins = &res_auto.simulation.as_ref().unwrap().setups[0]
        .lathe
        .as_ref()
        .unwrap()
        .z_bins;

    let mut max_stock_auto = 0.0_f64;
    let mut min_stock_auto = f64::INFINITY;
    let mut max_stock_off = 0.0_f64;
    for (i, &z) in z_bins.iter().enumerate() {
        if z <= -15.0 && z >= -26.0 {
            let r_nom = 14.0 - 4.0 * (-12.0 - z) / 16.0;
            let rem_auto = r_nom - snap_auto.id_r[i];
            let rem_off = r_nom - snap_off.id_r[i];
            max_stock_auto = max_stock_auto.max(rem_auto);
            min_stock_auto = min_stock_auto.min(rem_auto);
            max_stock_off = max_stock_off.max(rem_off);
        }
    }

    assert!(
        min_stock_auto >= 0.15,
        "ID bore cleanup pass must preserve leave_dia/leave_z stock (min remaining={min_stock_auto:.3}mm)"
    );
    assert!(
        max_stock_auto <= 0.50,
        "ID bore cleanup pass must remove staircase cusps (max remaining={max_stock_auto:.3}mm)"
    );
    assert!(
        max_stock_off > 1.0,
        "Baseline ID bore without cleanup_pass should show staircase steps (got {max_stock_off:.3}mm)"
    );

    // Non-monotonic OD back-taper profile with VNMG (52° back clearance) verifies CNC-L15 wedge safety
    let back_taper_src = r#"
clearnc v1
program "Back_Taper_Cleanup_Safety" {
  flavor:   lathe
  units:    metric
  material: "4140"
}
stock { form: round_bar, dia: 46mm, stick_out: 75mm }
tools {
  tool od_prof { type: od_turn, insert: "VNMG160404", hand: right, nose_rad: 0.4mm, approach: 93deg }
}
profile necked_shaft (side: od) {
  start dia 0mm,  z 0mm
  line  dia 34mm, z 0mm    chamfer 1.0mm
  line  dia 34mm, z -15mm
  line  dia 24mm, z -32mm
  line  dia 24mm, z -42mm  fillet rad 1.5mm
  line  dia 42mm, z -52mm
  line  dia 42mm, z -62mm
}
setup "Op 1" {
  workholding { chuck: hard_3jaw, grip_len: 18mm, jaw_face_z: -68mm }
  datum { z_zero: finished_front_face }
  safety { safe_index: (dia 150mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2500 rpm }
  step "Face" {
    face { tool: od_prof, from_z: 1mm, to_z: 0mm, doc: 1mm, speed: 180 m/min, feed: 0.2 mm/rev, coolant: flood }
  }
  step "Rough back-tapered shaft" {
    turn_rough {
      tool: od_prof, profile: necked_shaft, doc: 1.5mm, leave_dia: 0.5mm, leave_z: 0.15mm,
      speed: 180 m/min, feed: 0.22 mm/rev, coolant: flood
    }
  }
  step "Finish back-tapered shaft" {
    turn_finish {
      tool: od_prof, profile: necked_shaft,
      speed: 220 m/min, feed: 0.10 mm/rev, coolant: flood
    }
  }
}
"#;
    assert_clean_and_certified(back_taper_src, "fanuc_lathe", "back_taper_od_cleanup");

    // Non-monotonic OD flange/valley with CNMG120408 (5° trailing clearance): verifies Path B
    // automatically respects insert-wedge clearance without gouging the back wall!
    let cnmg_valley_src = r#"
clearnc v1
program "CNMG_Valley_Cleanup_Wedge_Safety" {
  flavor:   lathe
  units:    metric
  material: "4140"
}
stock { form: round_bar, dia: 46mm, stick_out: 75mm }
tools {
  tool od_rough { type: od_turn, insert: "CNMG120408", hand: right, nose_rad: 0.8mm, approach: 95deg }
}
profile gentle_back_taper (side: od) {
  start dia 0mm,  z 0mm
  line  dia 34mm, z 0mm    chamfer 1.0mm
  line  dia 34mm, z -10mm
  line  dia 32mm, z -40mm
  line  dia 42mm, z -50mm
  line  dia 42mm, z -62mm
}
setup "Op 1" {
  workholding { chuck: hard_3jaw, grip_len: 18mm, jaw_face_z: -68mm }
  datum { z_zero: finished_front_face }
  safety { safe_index: (dia 150mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2500 rpm }
  step "Face" {
    face { tool: od_rough, from_z: 1mm, to_z: 0mm, doc: 1mm, speed: 180 m/min, feed: 0.2 mm/rev, coolant: flood }
  }
  step "Rough gentle back-taper with CNMG" {
    turn_rough {
      tool: od_rough, profile: gentle_back_taper, doc: 1.5mm, leave_dia: 0.5mm, leave_z: 0.15mm,
      speed: 180 m/min, feed: 0.22 mm/rev, coolant: flood
    }
  }
}
"#;
    assert_clean_and_certified(cnmg_valley_src, "fanuc_lathe", "cnmg_valley_od_cleanup");
}
