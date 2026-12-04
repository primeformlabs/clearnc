use clearnc::{compile_program, validate_source};

#[test]
fn lathe_v0181_od_and_id_thread_zones_tip_allowance_and_schema() {
    // 1. Schema exposes all lathe tool parameters + G76 threading parameters
    let schema = clearnc::schema::build_schema();
    let tools_block = schema.blocks.iter().find(|b| b.name == "tools").expect("tools block");
    for expected in [
        "form",
        "pitch_range",
        "tip_offset",
        "insert",
        "hand",
        "nose_rad",
        "tip_direction",
        "nose_comp",
        "width",
        "max_dia",
        "min_bore",
        "max_reach",
        "ref_edge",
        "comp_mode",
    ] {
        assert!(
            tools_block.params.iter().any(|p| p.name == expected),
            "Missing lathe tool param '{expected}' in tools block schema"
        );
    }
    let thread_op = schema
        .operations
        .iter()
        .find(|o| o.name == "thread" && o.flavor == "lathe")
        .expect("thread op");
    for expected in ["cycle", "run_in", "finish_allowance", "chamfer", "taper", "infeed_angle"] {
        assert!(
            thread_op.params.iter().any(|p| p.name == expected),
            "Missing G76 threading param '{expected}' in thread op schema"
        );
    }

    // 2. Internal threading example (HB-401 Threaded Body M24x2-6H) compiles, verifies, and simulates cleanly!
    let id_src = std::fs::read_to_string(
        std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("examples/hb401_threaded_body_id_lathe.cnc"),
    )
    .expect("read hb401_threaded_body_id_lathe.cnc");
    let id_res = compile_program(&id_src, Some("syntec_22ta"), None, Some(5002));
    assert!(
        id_res.ok,
        "HB-401 ID thread example failed:\n{}",
        id_res.validation.format_human()
    );
    let id_sim = id_res.simulation.expect("ID sim present");
    assert!(
        id_sim.ok && id_sim.collision_count == 0,
        "Unexpected ID thread collisions: {:?}",
        id_sim.collisions
    );
    let id_lathe = id_sim.setups[0].lathe.as_ref().expect("lathe sim");
    assert_eq!(id_lathe.threads.len(), 1);
    let id_th = &id_lathe.threads[0];
    assert_eq!(id_th.side, "id");
    assert_eq!(id_th.spec, "M24x2");
    assert_eq!(id_th.class, "6H");
    assert!((id_th.pitch_mm - 2.0).abs() < 0.01);
    assert!((id_th.major_dia_mm - 24.0).abs() < 0.01);
    assert!((id_th.minor_dia_mm - 21.83).abs() < 0.02);
    assert!((id_th.tip_offset_mm - 4.0).abs() < 0.01);

    // 3. Blind bore bottom colliding with internal threading bar tip_offset (4.0mm ahead of Z-40) -> CNC-SIM02!
    let blind_hit = id_src
        .replace("bore_depth   = 48.0mm", "bore_depth   = 41.0mm")
        .replace("depth:   bore_depth + 4.0mm", "depth:   41.0mm")
        .replace("relief_width = 5.0mm", "relief_width = 3.0mm")
        .replace("z_start:      -thread_len", "z_start:      -37.0mm");
    let res_blind = compile_program(&blind_hit, Some("syntec_22ta"), None, None);
    let sim_blind = res_blind.simulation.expect("blind sim");
    assert!(
        sim_blind
            .collisions
            .iter()
            .any(|c| c.code == "CNC-SIM02" && c.kind == "thread_blind_bore_collision"),
        "Expected thread_blind_bore_collision, got: {:?}",
        sim_blind.collisions
    );

    // 4. External HB-401 Main Rod M24x2-6g exiting into Ø21.4mm relief waist -> 0 collisions + OD thread zone!
    let od_src = r#"clearnc v1
program "HB401_Main_Rod" { flavor: lathe, units: metric, material: "EN8" (180 HB), author: engineer }
stock { form: round_bar, dia: 28mm, stick_out: 73mm }
tools {
  tool od_rough  { type: od_turn,   insert: "CNMG120408", hand: right, nose_rad: 0.8mm, approach: 95deg }
  tool od_finish { type: od_turn,   insert: "VNMG160404", hand: right, nose_rad: 0.4mm, tip_direction: 3, nose_comp: true }
  tool od_groove { type: od_groove, width: 3.0mm, max_depth: 8mm }
  tool od_thread { type: od_thread, form: "ISO_60", pitch_range: 1.5mm..3.0mm, tip_offset: 3.0mm }
}
profile rod (side: od) {
  start dia 0mm,     z 0mm
  line  dia 19.88mm, z 0mm
  line  dia 23.88mm, z -2.0mm
  line  dia 23.88mm, z -60.0mm
}
setup "Op 1" {
  workholding { chuck: hard_3jaw, grip_len: 25mm, jaw_face_z: -70mm }
  datum { z_zero: finished_front_face }
  safety { safe_index: (dia 150mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2500 rpm }
  step "Turn blank" {
    turn_rough  { tool: od_rough,  profile: rod, doc: 1.5mm, leave_dia: 0.4mm, leave_z: 0.1mm, speed: 180 m/min, feed: 0.25 mm/rev, coolant: flood }
    turn_finish { tool: od_finish, profile: rod, speed: 220 m/min, feed: 0.10 mm/rev, coolant: flood }
  }
  step "Relief waist" {
    groove { tool: od_groove, side: od, z_start: -40.0mm, width: 4.0mm, to_dia: dia 21.4mm, peck: 1.0mm, speed: 110 m/min, feed: 0.07 mm/rev, coolant: flood }
  }
  step "Thread M24x2-6g" {
    thread {
      tool: od_thread, side: od, spec: "M24x2", class: "6g", cycle: g76,
      z_start: 0mm, z_end: -40.0mm, run_in: 6.0mm, infeed: flank_29deg,
      first_pass: 0.32mm, min_pass: 0.06mm, finish_allowance: 0.05mm,
      spring_passes: 2, chamfer: 0, speed: 800 rpm, coolant: flood
    }
  }
}
"#;
    let od_res = compile_program(od_src, Some("syntec_22ta"), None, Some(5001));
    assert!(od_res.ok, "OD thread failed:\n{}", od_res.validation.format_human());
    let od_sim = od_res.simulation.expect("OD sim");
    assert!(
        od_sim.ok && od_sim.collision_count == 0,
        "Unexpected OD collisions: {:?}",
        od_sim.collisions
    );
    let od_lathe = od_sim.setups[0].lathe.as_ref().expect("lathe sim");
    assert_eq!(od_lathe.threads.len(), 1);
    assert_eq!(od_lathe.threads[0].side, "od");
    assert!((od_lathe.threads[0].minor_dia_mm - 21.55).abs() < 0.02);

    // 5. Missing/unrelieved groove ahead of z_end when chamfer: 0 -> CNC-SIM02!
    let no_relief = od_src.replace("to_dia: dia 21.4mm", "to_dia: dia 23.8mm");
    let sim_nr = compile_program(&no_relief, Some("syntec_22ta"), None, None)
        .simulation
        .expect("sim");
    assert!(
        sim_nr
            .collisions
            .iter()
            .any(|c| c.code == "CNC-SIM02" && c.kind == "thread_relief_insufficient"),
        "Expected thread_relief_insufficient, got: {:?}",
        sim_nr.collisions
    );

    // 6. Chuck jaw clearance accounting for tip_offset -> CNC-L05!
    let jaw_tight = od_src.replace("jaw_face_z: -70mm", "jaw_face_z: -44mm");
    let (rep_jt, _) = validate_source(&jaw_tight);
    assert!(!rep_jt.ok());
    assert!(rep_jt.diagnostics.iter().any(|d| d.rule == "lathe_thread_clearance"));

    // 7. Tailstock clearance accounting for run_in -> CNC-L03!
    let ts_hit = od_src.replace(
        "jaw_face_z: -70mm }",
        "jaw_face_z: -70mm, tailstock_active: true, tailstock_center_z: 4.0mm }",
    );
    let (rep_ts, _) = validate_source(&ts_hit);
    assert!(!rep_ts.ok());
    assert!(rep_ts.diagnostics.iter().any(|d| d.rule == "lathe_tailstock_collision"));
}
