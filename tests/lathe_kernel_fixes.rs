use clearnc::{compile_program_full, validate_source, CompiledGcode};

#[test]
fn lathe_op2_flipped_bore_carryover_passes_with_through_drill_and_blocks_without() {
    let build_src = |op1_drill: Option<(f64, f64)>, with_part_off: bool| -> String {
        let drill_step = match op1_drill {
            Some((dia, depth)) => {
                let bore_op = if dia >= 14.0 && depth >= 30.0 {
                    r#"
    bore_finish { tool: bb16, profile: id_op1, speed: 160 m/min, feed: 0.10 mm/rev, coolant: flood }"#
                } else {
                    ""
                };
                format!(
                    r#"
  step "Drill & Bore Op 1" {{
    drill {{ tool: dr_pilot, depth: {depth}mm, speed: 1400 rpm, feed: 0.18 mm/rev, coolant: flood }}{bore_op}
  }}"#
                )
            }
            None => String::new(),
        };
        let part_off_step = if with_part_off {
            r#"
  step "Part Off" {
    part_off { tool: cutoff, at_z: -30mm, to_dia: dia 0mm, speed: 100 m/min, feed: 0.08 mm/rev, coolant: flood }
  }"#
        } else {
            ""
        };
        let drill_dia = op1_drill.map(|(d, _)| d).unwrap_or(16.0);
        format!(
            r#"clearnc v1
program "Flanged_Bearing_Op1_Op2" {{
  flavor: lathe
  units: metric
  material: "EN8"
}}
stock {{
  form: round_bar
  dia: 50mm
  stick_out: 50mm
}}
tools {{
  tool od_r {{ type: od_turn, insert: "CNMG120408", hand: right, nose_rad: 0.8mm }}
  tool dr_pilot {{ type: twist_drill, dia: {drill_dia}mm, max_depth: 60mm }}
  tool bb16 {{ type: id_bore, min_bore: 14mm, max_reach: 40mm, nose_rad: 0.4mm }}
  tool cutoff {{ type: part_off, width: 3mm, max_dia: 55mm }}
}}
profile od_op1 (side: od) {{
  start dia 0mm, z 0mm
  line  dia 28mm, z 0mm
  line  dia 28mm, z -25mm
  line  dia 42mm, z -25mm
  line  dia 42mm, z -30mm
}}
profile id_op1 (side: id) {{
  start dia 18mm, z 0mm
  line  dia 18mm, z -30mm
}}
profile id_op2 (side: id) {{
  start dia 20mm, z 0mm
  line  dia 18mm, z -1mm
  line  dia 18mm, z -8mm
}}
setup "Op 1 - Main" {{
  workholding {{ type: chuck_3jaw, grip_len: 22mm, jaw_face_z: -37mm }}
  datum {{ z0: finished_front_face }}
  safety {{ safe_index: (dia 160mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2500 rpm }}
  step "Face & Turn OD" {{
    face {{ tool: od_r, from_z: 1.5mm, to_z: 0mm, doc: 1.5mm, speed: 200 m/min, feed: 0.22 mm/rev, coolant: flood }}
    turn_rough {{ tool: od_r, profile: od_op1, doc: 2mm, leave_dia: 0.5mm, leave_z: 0.2mm, speed: 200 m/min, feed: 0.22 mm/rev, coolant: flood }}
  }}{drill_step}{part_off_step}
}}
setup "Op 2 - Flip Bore" {{
  workholding {{ type: soft_jaws, grip_len: 18mm, jaw_face_z: -12mm, flipped: true }}
  datum {{ z0: op2_back_face }}
  safety {{ safe_index: (dia 160mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2500 rpm }}
  step "Bore Op 2 Back Chamfer" {{
    bore_rough {{ tool: bb16, profile: id_op2, doc: 1mm, leave_dia: 0.2mm, speed: 150 m/min, feed: 0.15 mm/rev, coolant: flood }}
    bore_finish {{ tool: bb16, profile: id_op2, speed: 170 m/min, feed: 0.09 mm/rev, coolant: flood }}
  }}
}}
"#
        )
    };

    // Case A: Op 1 through-drill (Ø16, depth 32mm) + Op 1 bore (Ø18) + part_off -> Op 2 flipped bore PASSES
    let res_a = compile_program_full(&build_src(Some((16.0, 32.0)), true), Some("syntec_22ta"), None, Some(6101), Some(false), Some("standard"));
    assert!(res_a.ok, "Op 2 flipped bore with Op 1 through-drill + part_off failed:\n{}", res_a.validation.format_human());
    let sim_a = res_a.simulation.as_ref().expect("sim present");
    assert!(sim_a.ok && sim_a.collision_count == 0, "Unexpected collisions: {:?}", sim_a.collisions);
    let gcv_a = res_a.gcode_verification.as_ref().expect("gcode_verify present");
    assert!(gcv_a.ok && gcv_a.sim_collisions_total == 0, "G-code verify failed: {:?}", gcv_a.issues);
    let op2_lathe_a = sim_a.setups[1].lathe.as_ref().unwrap();
    let z3_idx = op2_lathe_a
        .z_bins
        .iter()
        .enumerate()
        .min_by(|(_, a), (_, b)| ((*a) - (-3.0)).abs().partial_cmp(&((*b) - (-3.0)).abs()).unwrap())
        .unwrap()
        .0;
    assert!(
        op2_lathe_a.initial_id_r[z3_idx] >= 8.5,
        "Expected Op 2 initial_id_r at Z=-3mm to carry over Op 1 Ø18mm bore, got {}",
        op2_lathe_a.initial_id_r[z3_idx]
    );

    // Case B: Op 1 through-drill WITHOUT part_off -> Op 2 flipped bore PASSES
    let res_b = compile_program_full(&build_src(Some((16.0, 32.0)), false), Some("syntec_22ta"), None, Some(6102), Some(false), Some("standard"));
    assert!(res_b.ok, "Op 2 flipped bore without part_off failed:\n{}", res_b.validation.format_human());
    assert!(res_b.simulation.as_ref().unwrap().ok);
    assert!(res_b.gcode_verification.as_ref().unwrap().ok);

    // Case C: Un-drilled solid bar -> MUST still trigger CNC-L04
    let res_c = compile_program_full(&build_src(None, true), Some("syntec_22ta"), None, Some(6103), Some(false), Some("standard"));
    assert!(!res_c.ok && res_c.validation.diagnostics.iter().any(|d| d.code == "CNC-L04"));

    // Case D: Blind Op 1 drill (12mm on 30mm part) -> Op 2 face solid, MUST trigger CNC-L04
    let res_d = compile_program_full(&build_src(Some((16.0, 12.0)), true), Some("syntec_22ta"), None, Some(6104), Some(false), Some("standard"));
    assert!(!res_d.ok && res_d.validation.diagnostics.iter().any(|d| d.code == "CNC-L04"));

    // Case E: Undersized Op 1 through-drill (Ø10 < min_bore Ø14) -> MUST trigger CNC-L04
    let res_e = compile_program_full(&build_src(Some((10.0, 32.0)), true), Some("syntec_22ta"), None, Some(6105), Some(false), Some("standard"));
    assert!(!res_e.ok && res_e.validation.diagnostics.iter().any(|d| d.code == "CNC-L04"));
}

#[test]
fn lathe_non_monotonic_flanged_shaft_valve_spool_and_rising_shoulder_pass_cleanly() {
    let sample_od_r = |lathe: &clearnc::simulate::LatheSimData, zq: f64| -> f64 {
        let idx = lathe
            .z_bins
            .iter()
            .enumerate()
            .min_by(|(_, a), (_, b)| ((*a) - zq).abs().partial_cmp(&((*b) - zq).abs()).unwrap())
            .unwrap()
            .0;
        lathe.final_od_r[idx]
    };

    // Case A: Flanged pin with recessed Ø40 valley behind larger Ø44 mid-flange
    let pin_src = r#"clearnc v1
program "Flanged_Pin_NonMonotonic" {
  flavor: lathe
  units: metric
  material: "EN8"
}
stock { form: round_bar, dia: 50mm, stick_out: 141.1mm }
tools {
  tool od_r { type: od_turn, insert: "VNMG160408", hand: right, nose_rad: 0.8mm, approach: 93deg }
  tool od_f { type: od_turn, insert: "VNMG160404", hand: right, nose_rad: 0.4mm, approach: 93deg }
}
profile od_pin (side: od) {
  start dia 0mm, z 0mm
  line  dia 30mm, z 0mm
  line  dia 30mm, z -30mm
  line  dia 44mm, z -30mm
  line  dia 44mm, z -35mm
  line  dia 40mm, z -37mm
  line  dia 40mm, z -115mm
}
setup "Op 1 - Flanged Pin" {
  workholding { type: chuck_3jaw, grip_len: 22mm, jaw_face_z: -141.1mm }
  datum { z0: finished_front_face }
  safety { safe_index: (dia 70mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 3500 rpm }
  step "Face & Turn" {
    face { tool: od_r, from_z: 2mm, to_z: 0mm, doc: 2mm, speed: 215 m/min, feed: 0.25 mm/rev, coolant: flood }
    turn_rough { tool: od_r, profile: od_pin, doc: 3mm, leave_dia: 0.8mm, leave_z: 0.4mm, speed: 215 m/min, feed: 0.25 mm/rev, coolant: flood }
    turn_finish { tool: od_f, profile: od_pin, speed: 230 m/min, feed: 0.10 mm/rev, coolant: flood }
  }
}
"#;
    let res_pin = compile_program_full(pin_src, Some("syntec_22ta"), None, Some(6201), Some(false), Some("standard"));
    assert!(res_pin.ok, "Flanged pin failed:\n{}", res_pin.validation.format_human());
    let sim_pin = res_pin.simulation.as_ref().unwrap();
    assert!(sim_pin.ok && sim_pin.collision_count == 0, "Pin collisions: {:?}", sim_pin.collisions);
    let gcv_pin = res_pin.gcode_verification.as_ref().unwrap();
    assert!(gcv_pin.ok && gcv_pin.sim_collisions_total == 0, "Pin gcode_verify failed: {:?}", gcv_pin.issues);
    let pin_lathe = sim_pin.setups[0].lathe.as_ref().unwrap();
    assert!((sample_od_r(pin_lathe, -20.0) - 15.0).abs() < 0.6);
    assert!((sample_od_r(pin_lathe, -32.5) - 22.0).abs() < 0.6);
    assert!((sample_od_r(pin_lathe, -70.0) - 20.0).abs() < 0.6);

    // Case B: Multi-flange valve spool (4 recessed Ø8 valleys behind Ø12 lands + rear back-chamfer)
    let spool_src = r#"clearnc v1
program "Valve_Spool_12_NonMonotonic" {
  flavor: lathe
  units: metric
  material: "EN8"
}
stock { form: round_bar, dia: 20mm, stick_out: 113.7mm }
tools {
  tool od_f { type: od_turn, insert: "VNMG160404", hand: right, nose_rad: 0.4mm, approach: 93deg }
  tool cutoff { type: part_off, width: 3mm, max_dia: 40mm }
}
profile od_spool (side: od) {
  start dia 0mm, z 0mm
  line  dia 7.2mm, z 0mm
  line  dia 8mm, z -0.4mm
  line  dia 8mm, z -6mm
  line  dia 12mm, z -6mm
  line  dia 12mm, z -14mm
  line  dia 8mm, z -16mm
  line  dia 8mm, z -21mm
  line  dia 12mm, z -21mm
  line  dia 12mm, z -27mm
  line  dia 8mm, z -29mm
  line  dia 8mm, z -34mm
  line  dia 12mm, z -34mm
  line  dia 12mm, z -44mm
  line  dia 8mm, z -46mm
  line  dia 8mm, z -51mm
  line  dia 12mm, z -51mm
  line  dia 12mm, z -57mm
  line  dia 8mm, z -59mm
  line  dia 8mm, z -64mm
  line  dia 12mm, z -64mm
  line  dia 12mm, z -72mm
  line  dia 8mm, z -74mm
  line  dia 8mm, z -77.6mm
  line  dia 7.2mm, z -78mm
}
setup "Op 1 - Valve Spool" {
  workholding { type: chuck_3jaw, grip_len: 22mm, jaw_face_z: -113.7mm, tailstock_pre_centered: true }
  datum { z0: finished_front_face }
  safety { safe_index: (dia 40mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 3500 rpm }
  step "Turn & Part" {
    face { tool: od_f, from_z: 2mm, to_z: 0mm, doc: 2mm, speed: 220 m/min, feed: 0.15 mm/rev, coolant: flood }
    tailstock { action: engage }
    turn_rough { tool: od_f, profile: od_spool, doc: 1.5mm, leave_dia: 0.4mm, leave_z: 0.2mm, speed: 220 m/min, feed: 0.15 mm/rev, coolant: flood }
    turn_finish { tool: od_f, profile: od_spool, speed: 240 m/min, feed: 0.08 mm/rev, coolant: flood }
    tailstock { action: retract }
    part_off { tool: cutoff, at_z: -78mm, to_dia: dia 0mm, speed: 120 m/min, feed: 0.06 mm/rev, coolant: flood }
  }
}
"#;
    let res_spool = compile_program_full(spool_src, Some("syntec_22ta"), None, Some(6202), Some(false), Some("standard"));
    assert!(res_spool.ok, "Valve spool failed:\n{}", res_spool.validation.format_human());
    let sim_spool = res_spool.simulation.as_ref().unwrap();
    assert!(sim_spool.ok && sim_spool.collision_count == 0, "Spool collisions: {:?}", sim_spool.collisions);
    let gcv_spool = res_spool.gcode_verification.as_ref().unwrap();
    assert!(gcv_spool.ok && gcv_spool.sim_collisions_total == 0, "Spool gcode_verify failed: {:?}", gcv_spool.issues);
    let spool_lathe = sim_spool.setups[0].lathe.as_ref().unwrap();
    assert!((sample_od_r(spool_lathe, -17.5) - 4.0).abs() < 0.6);
    assert!((sample_od_r(spool_lathe, -39.0) - 6.0).abs() < 0.6);
    assert!((sample_od_r(spool_lathe, -60.5) - 4.0).abs() < 0.6);

    // Case C: Terminal vertical rising shoulder at z_min must preserve leave_z (never gouge shoulder!)
    let shoulder_src = r#"clearnc v1
program "Terminal_Rising_Shoulder" {
  flavor: lathe
  units: metric
  material: "AL6061-T6"
}
stock { form: round_bar, dia: 40mm, stick_out: 60mm }
tools {
  tool od_r { type: od_turn, insert: "CNMG120408", hand: right, nose_rad: 0.8mm }
}
profile od_sh (side: od) {
  start dia 0mm, z 0mm
  line  dia 20mm, z 0mm
  line  dia 20mm, z -30mm
  line  dia 40mm, z -30mm
}
setup "Op 1" {
  workholding { type: chuck_3jaw, grip_len: 20mm, jaw_face_z: -50mm }
  datum { z0: finished_front_face }
  safety { safe_index: (dia 80mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 3000 rpm }
  step "Rough" {
    turn_rough { tool: od_r, profile: od_sh, doc: 2mm, leave_dia: 0.4mm, leave_z: 0.5mm, speed: 220 m/min, feed: 0.2 mm/rev, coolant: flood }
  }
}
"#;
    let res_sh = compile_program_full(shoulder_src, Some("syntec_22ta"), None, Some(6203), Some(false), Some("standard"));
    assert!(res_sh.ok, "Terminal rising shoulder failed:\n{}", res_sh.validation.format_human());
    let gcode = match res_sh.gcode.as_ref().unwrap() {
        CompiledGcode::Single(s) => s.as_str(),
        CompiledGcode::Setups(map) => map.values().next().unwrap().as_str(),
    };
    assert!(!gcode.contains("Z-30"), "turn_rough must preserve leave_z=0.5mm on terminal rising shoulder at Z=-30, got:\n{gcode}");
}

#[test]
fn lathe_id_groove_enters_bore_safely_cuts_outward_and_enforces_min_bore() {
    let build_id_groove = |min_bore_mm: f64| -> String {
        format!(
            r#"clearnc v1
program "ID_Groove_Bearing" {{
  flavor: lathe
  units: metric
  material: "EN8"
}}
stock {{ form: round_bar, dia: 40mm, stick_out: 50mm }}
tools {{
  tool od_r {{ type: od_turn, insert: "CNMG120408", hand: right, nose_rad: 0.8mm }}
  tool dr22 {{ type: twist_drill, dia: 22mm, max_depth: 60mm }}
  tool bb18 {{ type: id_bore, min_bore: 18mm, max_reach: 45mm, nose_rad: 0.4mm }}
  tool idg {{ type: id_groove, width: 2mm, min_bore: {min_bore_mm}mm, max_depth: 5mm, max_reach: 40mm }}
}}
profile od_main (side: od) {{
  start dia 0mm, z 0mm
  line  dia 36mm, z 0mm
  line  dia 36mm, z -35mm
}}
profile id_main (side: id) {{
  start dia 24mm, z 0mm
  line  dia 24mm, z -35mm
}}
setup "Op 1 - Bearing with ID Groove" {{
  workholding {{ type: chuck_3jaw, grip_len: 15mm, jaw_face_z: -40mm }}
  datum {{ z0: finished_front_face }}
  safety {{ safe_index: (dia 100mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2500 rpm }}
  step "Turn, Bore & ID Groove" {{
    face {{ tool: od_r, from_z: 1mm, to_z: 0mm, doc: 1mm, speed: 200 m/min, feed: 0.2 mm/rev, coolant: flood }}
    turn_rough {{ tool: od_r, profile: od_main, doc: 2mm, leave_dia: 0.4mm, leave_z: 0.1mm, speed: 200 m/min, feed: 0.2 mm/rev, coolant: flood }}
    turn_finish {{ tool: od_r, profile: od_main, speed: 220 m/min, feed: 0.1 mm/rev, coolant: flood }}
    drill {{ tool: dr22, depth: 36mm, speed: 1200 rpm, feed: 0.15 mm/rev, coolant: flood }}
    bore_finish {{ tool: bb18, profile: id_main, speed: 160 m/min, feed: 0.1 mm/rev, coolant: flood }}
    groove {{ tool: idg, side: id, z_start: -15mm, width: 3mm, to_dia: dia 27mm, peck: 1mm, speed: 100 m/min, feed: 0.06 mm/rev, coolant: flood }}
  }}
}}
"#
        )
    };

    // Valid ID groove: Ø24mm bore -> Ø27mm groove with min_bore Ø20mm
    let res = compile_program_full(&build_id_groove(20.0), Some("syntec_22ta"), None, Some(6301), Some(false), Some("standard"));
    assert!(res.ok, "Valid ID groove failed:\n{}", res.validation.format_human());
    let sim = res.simulation.as_ref().unwrap();
    assert!(sim.ok && sim.collision_count == 0, "ID groove collisions: {:?}", sim.collisions);
    let gcv = res.gcode_verification.as_ref().unwrap();
    assert!(gcv.ok && gcv.sim_collisions_total == 0, "ID groove gcode_verify failed: {:?}", gcv.issues);

    let lathe = sim.setups[0].lathe.as_ref().unwrap();
    let idx = lathe
        .z_bins
        .iter()
        .enumerate()
        .min_by(|(_, a), (_, b)| ((*a) - (-16.0)).abs().partial_cmp(&((*b) - (-16.0)).abs()).unwrap())
        .unwrap()
        .0;
    // OD must remain intact at Ø36mm (r=18mm)
    assert!(
        (lathe.final_od_r[idx] - 18.0).abs() < 0.3,
        "ID groove must NOT gouge OD wall (expected r=18.0mm, got {})",
        lathe.final_od_r[idx]
    );
    // ID at groove Z must enlarge to Ø27mm (r=13.5mm)
    assert!(
        (lathe.final_id_r[idx] - 13.5).abs() < 0.4,
        "ID groove must enlarge ID to r=13.5mm, got {}",
        lathe.final_id_r[idx]
    );

    // Undersized bore for ID grooving tool (min_bore Ø26mm > Ø24mm bore) -> MUST trigger CNC-L04
    let res_bad = compile_program_full(&build_id_groove(26.0), Some("syntec_22ta"), None, Some(6302), Some(false), Some("standard"));
    assert!(!res_bad.ok && res_bad.validation.diagnostics.iter().any(|d| d.code == "CNC-L04"));
}

#[test]
fn closed_two_vertex_bulged_polygon_accepted_while_unbulged_rejected() {
    let valid_circle_poly = r#"clearnc v1
program "Bulged_Two_Vertex_Circle" {
  flavor: mill_3axis
  units: metric
  material: "AL6061-T6"
}
stock { form: block, size: (100mm, 100mm, 20mm) }
tools {
  tool em8 { type: flat_end_mill, dia: 8mm, flutes: 3, flute_len: 22mm, reach: 35mm, center_cutting: true }
}
contour circ_pocket {
  polygon points: [(-15mm, 0mm, 1), (15mm, 0mm, 1)]
}
setup "S1" (axis: +Z) {
  workholding { type: vise, jaw_height: 8mm, jaw_top_z: -12mm }
  datum { origin: stock_center, z0: stock_top }
  safety { clearance_z: 25mm, retract_z: 5mm, max_spindle: 12000 rpm }
  step "Cut Circular Pocket" {
    pocket { tool: em8, contour: circ_pocket, depth: 5mm, step_down: 2.5mm, step_over: 4mm, speed: 8000 rpm, feed: 1000 mm/min, plunge_feed: 300 mm/min, coolant: flood }
  }
}
"#;
    let (rep_ok, _) = validate_source(valid_circle_poly);
    assert!(
        !rep_ok.diagnostics.iter().any(|d| d.code == "CNC-G01"),
        "2-vertex bulged circle polygon should not fail CNC-G01:\n{}",
        rep_ok.format_human()
    );

    let invalid_two_pt = valid_circle_poly.replace("[(-15mm, 0mm, 1), (15mm, 0mm, 1)]", "[(-15mm, 0mm), (15mm, 0mm)]");
    let (rep_bad, _) = validate_source(&invalid_two_pt);
    assert!(
        rep_bad.diagnostics.iter().any(|d| d.code == "CNC-G01"),
        "Unbulged 2-vertex polygon must still trigger CNC-G01:\n{}",
        rep_bad.format_human()
    );
}

#[test]
fn center_drill_angle_geometry_validation_and_lathe_stepped_cone_simulation() {
    let build_lathe = |tool_line: &str, depth_mm: f64| -> String {
        format!(
            r#"clearnc v1
program "Center_Drill_Angle_Test" {{
  flavor: lathe
  units: metric
  material: "EN8"
}}
stock {{
  form: round_bar
  dia: 40mm
  stick_out: 110mm
}}
tools {{
  tool od_r {{ type: od_turn, insert: "CNMG120408", hand: right, nose_rad: 0.8mm }}
  {tool_line}
}}
profile shaft (side: od) {{
  start dia 10mm, z 0mm
  line  dia 32mm, z 0mm
  line  dia 32mm, z -75mm
}}
setup "Op 1" {{
  workholding {{ chuck: hard_3jaw, grip_len: 25mm, jaw_face_z: -85mm }}
  datum {{ z_zero: finished_front_face }}
  safety {{ safe_index: (dia 140mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2500 rpm }}
  step "Face" {{
    face {{ tool: od_r, from_z: 1.0mm, to_z: 0mm, doc: 1.0mm, speed: 180 m/min, feed: 0.20 mm/rev, coolant: flood }}
  }}
  step "Center Drill" {{
    center_drill {{ tool: cd3, depth: {depth_mm:.2}mm, speed: 1400 rpm, feed: 0.08 mm/rev, coolant: flood }}
  }}
  step "Engage Tailstock" {{
    tailstock {{ action: engage, center_z: 8mm }}
  }}
  step "Turn OD" {{
    turn_rough {{ tool: od_r, profile: shaft, doc: 2mm, leave_dia: 0.4mm, leave_z: 0.2mm, speed: 180 m/min, feed: 0.22 mm/rev, coolant: flood }}
  }}
}}
"#
        )
    };

    // 1. Valid ISO 3.15x8 60deg center drill plunged 5.0mm -> clean pass + exact stepped 60deg cone in lathe simulation!
    let ok_src = build_lathe(
        "tool cd3 { type: center_drill, dia: 3.15mm, body_dia: 8mm, angle: 60deg, max_depth: 12mm }",
        5.0,
    );
    let res = compile_program_full(&ok_src, Some("syntec_22ta"), None, Some(6201), Some(false), Some("standard"));
    assert!(res.ok, "Valid 60deg center_drill failed:\n{}", res.validation.format_human());
    assert!(
        !res.validation.diagnostics.iter().any(|d| d.rule == "lathe_center_drill_angle_mismatch" || d.rule == "lathe_center_drill_too_shallow"),
        "Unexpected center_drill warnings:\n{}",
        res.validation.format_human()
    );
    let lathe = res.simulation.as_ref().unwrap().setups[0].lathe.as_ref().unwrap();
    let sample_id = |z_target: f64| -> f64 {
        let idx = lathe
            .z_bins
            .iter()
            .enumerate()
            .min_by(|(_, a), (_, b)| ((*a) - z_target).abs().partial_cmp(&((*b) - z_target).abs()).unwrap())
            .map(|(i, _)| i)
            .unwrap();
        lathe.final_id_r[idx]
    };
    let front_idx = lathe
        .z_bins
        .iter()
        .enumerate()
        .filter(|(i, _)| lathe.final_od_r[*i] > 0.5)
        .max_by(|(_, a), (_, b)| a.partial_cmp(b).unwrap())
        .map(|(i, _)| i)
        .unwrap();
    let r_mouth = lathe.final_id_r[front_idx]; // 60deg countersink funnel at faced front face
    let r_pilot = sample_id(-3.0);             // Ø3.15mm pilot cylinder (~1.575mm)
    let r_tip = sample_id(-4.7);               // 118deg pilot point cone (< 1.0mm)
    assert!(
        r_mouth > 2.1 && r_mouth < 3.5,
        "Expected 60deg countersink flare radius ~2.4-2.6mm at front face (Z={:.2}mm), got {r_mouth:.3}mm",
        lathe.z_bins[front_idx]
    );
    assert!(
        (r_pilot - 1.575).abs() < 0.15,
        "Expected pilot radius ~1.575mm at Z=-3.0mm, got {r_pilot:.3}mm"
    );
    assert!(
        r_tip > 0.1 && r_tip < r_pilot - 0.3,
        "Expected tapered 118deg pilot tip near Z=-4.7mm, got {r_tip:.3}mm"
    );

    // 2. Non-60deg center drill (90deg) before live center -> CNC-L11 angle mismatch warning!
    let wrong_angle_src = build_lathe(
        "tool cd3 { type: center_drill, dia: 3.15mm, angle: 90deg, max_depth: 12mm }",
        5.0,
    );
    let (rep_ang, _) = validate_source(&wrong_angle_src);
    assert!(
        rep_ang.diagnostics.iter().any(|d| d.code == "CNC-L11" && d.rule == "lathe_center_drill_angle_mismatch"),
        "Expected CNC-L11 angle mismatch warning for 90deg center drill before tailstock:\n{}",
        rep_ang.format_human()
    );

    // 3. Too-shallow center drill (2.0mm <= 3.15mm pilot_len) before live center -> CNC-L11 too shallow warning!
    let shallow_src = build_lathe(
        "tool cd3 { type: center_drill, dia: 3.15mm, body_dia: 8mm, angle: 60deg, max_depth: 12mm }",
        2.0,
    );
    let (rep_sh, _) = validate_source(&shallow_src);
    assert!(
        rep_sh.diagnostics.iter().any(|d| d.code == "CNC-L11" && d.rule == "lathe_center_drill_too_shallow"),
        "Expected CNC-L11 too-shallow warning when depth does not reach 60deg countersink cone:\n{}",
        rep_sh.format_human()
    );

    // 4. Invalid physical angle (200deg) and body_dia <= dia -> CNC-U03 errors!
    let invalid_geom_src = build_lathe(
        "tool cd3 { type: center_drill, dia: 3.15mm, body_dia: 2.5mm, angle: 200deg, max_depth: 12mm }",
        5.0,
    );
    let (rep_bad, _) = validate_source(&invalid_geom_src);
    assert!(
        rep_bad.diagnostics.iter().any(|d| d.code == "CNC-U03" && d.rule == "invalid_tool_angle"),
        "Expected CNC-U03 invalid_tool_angle:\n{}",
        rep_bad.format_human()
    );
    assert!(
        rep_bad.diagnostics.iter().any(|d| d.code == "CNC-U03" && d.rule == "invalid_center_drill_geometry"),
        "Expected CNC-U03 invalid_center_drill_geometry:\n{}",
        rep_bad.format_human()
    );
}

#[test]
fn lathe_turret_mounting_and_tool_hand_physics_with_machine_block_config() {
    let build_src = |machine_block: &str, tool_hand: &str, tool_extra: &str, extra_steps: &str| -> String {
        format!(
            r#"clearnc v1
program "Lathe_Handedness_Physics" {{
  flavor: lathe
  units: metric
  material: "AL6061-T6"
}}
{machine_block}
stock {{
  form: round_bar
  dia: 45mm
  stick_out: 65mm
}}
tools {{
  tool od_r {{ type: od_turn, insert: "CNMG120408", hand: {tool_hand}, nose_rad: 0.4mm {tool_extra} }}
  tool cd3  {{ type: center_drill, dia: 3.15mm, body_dia: 8mm, angle: 60deg, max_depth: 10mm }}
}}
profile stepped_od (side: od) {{
  start dia 0mm, z 0mm
  line  dia 24mm, z 0mm
  line  dia 24mm, z -20mm
  line  dia 36mm, z -20mm
  line  dia 36mm, z -45mm
}}
setup "Op 1" {{
  workholding {{ chuck: hard_3jaw, grip_len: 20mm, jaw_face_z: -55mm }}
  datum {{ z_zero: finished_front_face }}
  safety {{ safe_index: (dia 140mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 3000 rpm }}
  step "Face & Turn" {{
    face {{ tool: od_r, from_z: 1.0mm, to_z: 0mm, doc: 1.0mm, speed: 220 m/min, feed: 0.20 mm/rev, coolant: flood }}
    turn_rough {{ tool: od_r, profile: stepped_od, doc: 2.0mm, leave_dia: 0.5mm, leave_z: 0.2mm, speed: 220 m/min, feed: 0.20 mm/rev, coolant: flood }}
    turn_finish {{ tool: od_r, profile: stepped_od, speed: 260 m/min, feed: 0.10 mm/rev, coolant: flood }}
  }}{extra_steps}
}}
"#
        )
    };

    let extract_gcode = |g: &Option<CompiledGcode>| -> String {
        match g {
            Some(CompiledGcode::Single(s)) => s.clone(),
            _ => String::new(),
        }
    };

    // 1. Rear slant-bed + UPRIGHT tool mounting + physical LEFT-hand holder (PCLNL):
    //    Must spin M04 (CCW) and feed cleanly toward chuck (-Z) with 0 errors, 0 collisions, 0 gouges!
    let rear_upright_left = build_src(
        "machine {\n  turret: rear_slant\n  tool_mounting: upright\n  chuck_dia: 210mm\n}",
        "left",
        "",
        "",
    );
    let res1 = compile_program_full(&rear_upright_left, Some("syntec_22ta"), None, Some(6301), Some(false), Some("standard"));
    assert!(res1.ok, "Rear slant-bed upright LEFT-hand tool failed:\n{}", res1.validation.format_human());
    let g1 = extract_gcode(&res1.gcode);
    assert!(g1.contains("M04"), "Expected M04 spindle rotation for rear_slant + upright:\n{g1}");
    assert_eq!(res1.simulation.as_ref().unwrap().collision_count, 0);
    assert_eq!(res1.gcode_verification.as_ref().unwrap().part_gouges_total, 0);

    // 2. Rear slant-bed + UPRIGHT tool mounting + physical RIGHT-hand holder (PCLNR):
    //    Physically points away from chuck (+Z, back-turning), so a rising 90deg shoulder at Z=-20 must trigger CNC-L15!
    let rear_upright_right = build_src(
        "machine {\n  turret: rear_slant\n  tool_mounting: upright\n}",
        "right",
        "",
        "",
    );
    let (rep2, _) = validate_source(&rear_upright_right);
    assert!(
        rep2.diagnostics.iter().any(|d| d.code == "CNC-L15"),
        "Expected CNC-L15 accessibility error when running physical right-hand PCLNR upright on rear slant-bed into a rising -Z shoulder:\n{}",
        rep2.format_human()
    );

    // 3. Front flat-bed + UPRIGHT + physical RIGHT-hand holder (PCLNR):
    //    Must spin M03 (CW) and feed cleanly toward chuck (-Z) with 0 errors, 0 gouges!
    let front_upright_right = build_src(
        "machine {\n  turret: front_flat\n  tool_mounting: upright\n}",
        "right",
        "",
        "",
    );
    let res3 = compile_program_full(&front_upright_right, Some("syntec_22ta"), None, Some(6302), Some(false), Some("standard"));
    assert!(res3.ok, "Front flat-bed upright RIGHT-hand tool failed:\n{}", res3.validation.format_human());
    let g3 = extract_gcode(&res3.gcode);
    assert!(g3.contains("M03"), "Expected M03 spindle rotation for front_flat + upright:\n{g3}");
    assert_eq!(res3.gcode_verification.as_ref().unwrap().part_gouges_total, 0);

    // 4. machine { tailstock: manual } overrides Syntec 22TA programmable M21/M22 with M00 operator stop!
    let manual_ts = build_src(
        "machine {\n  turret: rear_slant\n  tool_mounting: inverted\n  tailstock: manual\n}",
        "right",
        "",
        r#"
  step "Center Drill & Tailstock" {
    center_drill { tool: cd3, depth: 5.0mm, speed: 1400 rpm, feed: 0.08 mm/rev, coolant: flood }
    tailstock { action: engage, center_z: 8mm }
    tailstock { action: retract }
  }"#,
    );
    let res4 = compile_program_full(&manual_ts, Some("syntec_22ta"), None, Some(6303), Some(false), Some("standard"));
    assert!(res4.ok, "Manual tailstock override failed:\n{}", res4.validation.format_human());
    let g4 = extract_gcode(&res4.gcode);
    assert!(g4.contains("M00"), "Expected M00 manual pause when machine.tailstock is manual:\n{g4}");
    assert!(!g4.contains("M21"), "Did not expect programmable M21 when machine.tailstock is manual");

    // 5. Invalid machine block layout values rejected with CNC-U00
    let bad_machine = build_src(
        "machine {\n  turret: sideways\n  tool_mounting: upside_down\n}",
        "right",
        "",
        "",
    );
    let (rep5, _) = validate_source(&bad_machine);
    assert!(rep5.diagnostics.iter().any(|d| d.rule == "invalid_machine_turret"));
    assert!(rep5.diagnostics.iter().any(|d| d.rule == "invalid_machine_tool_mounting"));
}

#[test]
fn diagnostic_locations_populate_insert_wedge_and_zone_ring_overlays() {
    // 1. CNC-L15 insert geometry clash behind flange populates overlay_kind == "insert_wedge" + non-empty wedge_rz
    let wedge_src = r#"clearnc v1
program "Insert_Wedge_Overlay_Test" {
  flavor: lathe
  units: metric
  material: "304 Stainless"
}
stock { form: round_bar, dia: 32mm, stick_out: 120mm }
tools {
  tool od_rough { type: od_turn, insert: "CNMG120408", hand: right, nose_rad: 0.8mm, approach: 95deg }
}
profile od_recess (side: od) {
  start dia 32mm, z 0mm
  line  dia 32mm, z -40mm
  line  dia 20mm, z -40mm
  line  dia 20mm, z -70mm
}
setup "Op 1" {
  workholding { chuck: hard_3jaw, grip_len: 25mm, jaw_face_z: -100mm, steady_rest: true }
  datum { z_zero: finished_front_face }
  safety { safe_index: (dia 120mm, z 10mm), clearance_rad: 3mm, clearance_z: 2mm, max_spindle: 2000 rpm }
  step "Rough behind flange" {
    turn_rough { tool: od_rough, profile: od_recess, doc: 1mm, leave_dia: 0.4mm, leave_z: 0.1mm, speed: 150 m/min, feed: 0.18 mm/rev, coolant: flood }
  }
}
"#;
    let (rep_l15, _) = validate_source(wedge_src);
    let l15 = rep_l15
        .diagnostics
        .iter()
        .find(|d| d.code == "CNC-L15")
        .unwrap_or_else(|| panic!("Expected CNC-L15 diagnostic, got:\n{}", rep_l15.format_human()));
    let loc15 = l15
        .location
        .as_ref()
        .expect("CNC-L15 diagnostic must attach a spatial DiagnosticLocation");
    assert_eq!(loc15.overlay_kind.as_deref(), Some("insert_wedge"));
    let poly = loc15
        .wedge_rz
        .as_ref()
        .expect("CNC-L15 insert_wedge location must populate wedge_rz polygon");
    assert!(poly.len() >= 3, "wedge_rz polygon must have >= 3 vertices, got {}", poly.len());
    let prof = loc15
        .profile_rz
        .as_ref()
        .expect("CNC-L15 insert_wedge location must populate commanded profile_rz polyline");
    assert!(prof.len() >= 2, "profile_rz polyline must have >= 2 vertices, got {}", prof.len());
    let cue = loc15
        .angle_cue
        .as_ref()
        .expect("CNC-L15 insert_wedge location must populate clearance angle_cue");
    assert!((cue.clearance_deg - 5.0).abs() < 0.2, "Expected ~5deg back clearance, got {}", cue.clearance_deg);
    assert!(cue.label.contains("5°"), "Expected 5° label, got {:?}", cue.label);
    assert!(
        loc15.short_label.as_deref().unwrap_or("").contains("CNC-L15"),
        "short_label should identify CNC-L15, got {:?}",
        loc15.short_label
    );

    // 2. CNC-L12 unsupported slender shaft populates overlay_kind == "zone_ring"
    let slender_src = r#"clearnc v1
program "Slender_Zone_Ring_Test" {
  flavor: lathe
  units: metric
  material: "EN8"
}
stock { form: round_bar, dia: 16mm, stick_out: 140mm }
tools {
  tool od_rough { type: od_turn, insert: "CNMG120408", hand: right, nose_rad: 0.8mm, approach: 95deg }
}
profile od_shaft (side: od) {
  start dia 0mm, z 0mm
  line  dia 14mm, z 0mm
  line  dia 14mm, z -100mm
}
setup "Op 1" {
  workholding { chuck: hard_3jaw, grip_len: 25mm, jaw_face_z: -115mm }
  datum { z_zero: finished_front_face }
  safety { safe_index: (dia 100mm, z 10mm), clearance_rad: 3mm, clearance_z: 2mm, max_spindle: 2500 rpm }
  step "Turn slender shaft" {
    turn_rough { tool: od_rough, profile: od_shaft, doc: 1mm, leave_dia: 0.4mm, leave_z: 0.1mm, speed: 180 m/min, feed: 0.2 mm/rev, coolant: flood }
  }
}
"#;
    let (rep_l12, _) = validate_source(slender_src);
    let l12 = rep_l12
        .diagnostics
        .iter()
        .find(|d| d.code == "CNC-L12")
        .unwrap_or_else(|| panic!("Expected CNC-L12 diagnostic, got:\n{}", rep_l12.format_human()));
    let loc12 = l12
        .location
        .as_ref()
        .expect("CNC-L12 diagnostic must attach a spatial DiagnosticLocation");
    assert_eq!(loc12.overlay_kind.as_deref(), Some("zone_ring"));
    assert!(loc12.radius_mm.unwrap_or(0.0) > 0.0);
}

#[test]
fn simulation_exports_declared_lathe_profiles_and_mill_contours() {
    // 1. Lathe turning profile (OD + ID) exported in SetupSimulation.profiles
    let lathe_src = r#"clearnc v1
program "Profile_Export_Lathe" {
  flavor: lathe
  units: metric
  material: "6061-T6 Aluminum"
}
stock { form: round_bar, dia: 40mm, stick_out: 70mm }
tools {
  tool od_rough { type: od_turn, insert: "CNMG120408", hand: right, nose_rad: 0.8mm, approach: 95deg }
}
profile od_body (side: od) {
  start dia 0mm, z 0mm
  line  dia 24mm, z 0mm, chamfer 1mm
  line  dia 24mm, z -20mm, fillet 2mm
  line  dia 36mm, z -20mm
  line  dia 36mm, z -50mm
}
setup "Op 1" {
  workholding { chuck: hard_3jaw, grip_len: 20mm, jaw_face_z: -55mm }
  datum { z_zero: finished_front_face }
  safety { safe_index: (dia 100mm, z 10mm), clearance_rad: 3mm, clearance_z: 2mm, max_spindle: 3000 rpm }
  step "Rough OD" {
    turn_rough { tool: od_rough, profile: od_body, doc: 2mm, leave_dia: 0.4mm, leave_z: 0.1mm, speed: 240 m/min, feed: 0.2 mm/rev, coolant: flood }
  }
}
"#;
    let (_rep, sim_opt, _prog) = clearnc::simulate_source(lathe_src);
    let sim = sim_opt.expect("Lathe simulation must succeed");
    let setup = sim.setups.first().expect("Must have setup 1");
    let od = setup
        .profiles
        .iter()
        .find(|p| p.name == "od_body")
        .expect("SetupSimulation.profiles must include declared od_body profile");
    assert_eq!(od.kind, "od");
    assert!(od.points_rz.len() >= 5, "Expected flattened chamfer/fillet polyline, got {} pts", od.points_rz.len());
    assert!(od.used_by.iter().any(|u| u == "turn_rough"));
    assert!(od.source_line > 0);

    // 2. 3-axis Mill contours (outer_profile, main_pocket, center_boss) exported in SetupSimulation.profiles
    let mill_src = include_str!("../examples/sensor_bracket_mill3.cnc");
    let (_mrep, msim_opt, _mprog) = clearnc::simulate_source(mill_src);
    let msim = msim_opt.expect("Mill simulation must succeed");
    let msetup = msim.setups.first().expect("Must have mill setup 1");
    let cont = msetup
        .profiles
        .iter()
        .find(|p| p.name == "main_pocket")
        .expect("SetupSimulation.profiles must include declared main_pocket contour");
    assert_eq!(cont.kind, "contour");
    assert!(cont.closed);
    assert!(cont.points_xy.len() >= 12);
    assert!(cont.z_bottom_mm.is_some());
    assert!(msetup.profiles.iter().any(|p| p.name == "outer_profile"));
    assert!(msetup.profiles.iter().any(|p| p.name == "center_boss"));
}

#[test]
fn lathe_mid_shaft_profile_starts_at_declared_z_without_cutting_front_flange() {
    let src = r#"clearnc v1
program "MidShaft_Start_Z_Guard" {
  flavor: lathe
  units: metric
  material: "304 Stainless"
  tool_order: strict
}
stock { form: round_bar, dia: 32mm, stick_out: 201mm }
tools {
  tool od_rough  { type: od_turn,   insert: "CNMG120408", hand: right, nose_rad: 0.8mm, approach: 95deg }
  tool od_finish { type: od_turn,   insert: "VNMG160404", hand: right, nose_rad: 0.4mm, approach: 93deg }
  tool center_3  { type: center_drill, dia: 3.15mm, max_depth: 12mm }
  tool od_groove { type: od_groove, width: 3mm, max_depth: 12mm }
}
profile od_main (side: od) {
  start dia 25mm, z 0mm
  line  dia 25mm, z -145mm
  line  dia 32mm, z -145mm
  line  dia 32mm, z -192mm
}
profile od_remaining (side: od) {
  start dia 24mm, z -166mm
  line  dia 24mm, z -192mm
}
setup "Op 1" {
  workholding { chuck: hard_3jaw, grip_len: 34mm, jaw_face_z: -200mm, steady_rest: true }
  datum { z_zero: finished_front_face }
  safety { safe_index: (dia 180mm, z 2mm), clearance_rad: 4.5mm, clearance_z: 2mm, max_spindle: 2000 rpm }
  step "S2 - Center drill" {
    center_drill { tool: center_3, depth: 5mm, speed: 1400 rpm, feed: 0.08 mm/rev, coolant: flood }
  }
  step "S3 - Engage tailstock" {
    tailstock { action: engage, center_z: 5mm, mode: manual }
  }
  step "S4 - Rough main" {
    turn_rough { tool: od_rough, profile: od_main, doc: 1mm, leave_dia: 0.5mm, leave_z: 0.15mm, speed: 150 m/min, feed: 0.2 mm/rev, coolant: flood }
  }
  step "S5 - Finish main" {
    turn_finish { tool: od_finish, profile: od_main, speed: 160 m/min, feed: 0.1 mm/rev, coolant: flood }
  }
  step "S6 - Relief groove" {
    groove { tool: od_groove, side: od, z_start: -162mm, width: 6mm, to_dia: dia 24mm, peck: 1mm, speed: 90 m/min, feed: 0.06 mm/rev, coolant: flood }
  }
  step "S7 - Rough rear from Z-166" {
    turn_rough { tool: od_finish, profile: od_remaining, doc: 1mm, leave_dia: 0.5mm, leave_z: 0.15mm, speed: 150 m/min, feed: 0.2 mm/rev, coolant: flood }
  }
}
"#;
    let res = clearnc::compile_program_with_options(src, Some("syntec_22ta"), None, None, Some(true));
    assert!(res.ok, "Expected clean compilation:\n{}", res.validation.format_human());
    let plan = res.motion_plan.as_ref().expect("motion plan");
    let s7_moves: Vec<_> = plan.setups[0]
        .moves
        .iter()
        .filter(|m| m.step_title.contains("S7") && m.kind == "linear")
        .collect();
    assert!(!s7_moves.is_empty(), "S7 must emit roughing cutting moves");
    for mv in &s7_moves {
        if let Some(z) = mv.z {
            assert!(
                z <= -162.5,
                "S7 cutting move entered front zone at Z={z:.2}mm (must stay at or behind Z=-163mm!)"
            );
        }
    }
    let sim = res.simulation.as_ref().expect("simulation");
    assert!(sim.ok && sim.collision_count == 0, "Unexpected collisions: {:?}", sim.collisions);
    let lathe = sim.setups[0].lathe.as_ref().expect("lathe sim");
    // Verify the Ø32mm flange (Z = -152mm, midpoint of Z=-145..-159) is completely intact!
    let flange_idx = lathe
        .z_bins
        .iter()
        .enumerate()
        .min_by(|a, b| (a.1 - (-152.0)).abs().partial_cmp(&(b.1 - (-152.0)).abs()).unwrap())
        .map(|(i, _)| i)
        .unwrap();
    let flange_dia = lathe.final_od_r[flange_idx] * 2.0;
    assert!(
        flange_dia >= 31.8,
        "Ø32mm flange at Z=-152mm was wiped out! final_dia={flange_dia:.2}mm"
    );
    // Verify the rear section behind Z=-163mm (at Z=-175mm) WAS roughed down to ~Ø24.5mm!
    let rear_idx = lathe
        .z_bins
        .iter()
        .enumerate()
        .min_by(|a, b| (a.1 - (-175.0)).abs().partial_cmp(&(b.1 - (-175.0)).abs()).unwrap())
        .map(|(i, _)| i)
        .unwrap();
    let rear_dia = lathe.final_od_r[rear_idx] * 2.0;
    assert!(
        rear_dia <= 25.0,
        "Rear section at Z=-175mm was not roughed! final_dia={rear_dia:.2}mm"
    );
}

#[test]
fn cnc_l15_respects_prior_relief_groove_and_renders_tnmg_triangle() {
    let make_src = |groove_block: &str| {
        format!(
            r#"clearnc v1
program "Relief_Groove_L15_Test" {{
  flavor: lathe
  units: metric
  material: "304 Stainless"
  tool_order: strict
}}
stock {{ form: round_bar, dia: 32mm, stick_out: 195mm }}
tools {{
  tool od_rough  {{ type: od_turn,   insert: "TNMG160408", hand: right, nose_rad: 0.8mm, approach: 95deg }}
  tool od_groove {{ type: od_groove, width: 3mm, max_depth: 12mm }}
}}
profile od_remaining (side: od) {{
  start dia 33mm, z 0mm
  line  dia 33mm, z -165mm
  line  dia 24mm, z -165mm
  line  dia 24mm, z -185mm
}}
setup "Op 1" {{
  workholding {{ chuck: hard_3jaw, grip_len: 25mm, jaw_face_z: -190mm, steady_rest: true }}
  datum {{ z_zero: finished_front_face }}
  safety {{ safe_index: (dia 160mm, z 2mm), clearance_rad: 4mm, clearance_z: 2mm, max_spindle: 2000 rpm }}
  {groove_block}
  step "Rough rear" {{
    turn_rough {{ tool: od_rough, profile: od_remaining, doc: 1mm, leave_dia: 0.5mm, leave_z: 0.15mm, speed: 150 m/min, feed: 0.2 mm/rev, coolant: flood }}
  }}
}}
"#
        )
    };

    // 1. Adequate 10mm relief groove (Z=-166..-156, > 8.6mm needed for TNMG 25° on 4mm step): ZERO CNC-L15!
    let wide_groove = r#"step "Wide relief groove" {
    groove { tool: od_groove, side: od, z_start: -155mm, width: 11mm, to_dia: dia 24mm, peck: 1mm, speed: 90 m/min, feed: 0.06 mm/rev, coolant: flood }
  }"#;
    let (rep_ok, _) = validate_source(&make_src(wide_groove));
    assert!(
        !rep_ok.diagnostics.iter().any(|d| d.code == "CNC-L15"),
        "Wide relief groove clearing TNMG 25deg back edge should NOT trigger CNC-L15, got:\n{}",
        rep_ok.format_human()
    );

    // 2. Narrow 5mm relief groove (Z=-165..-160, < 8.6mm needed): MUST still flag CNC-L15 with reduced real overlap
    //    (approx 1.2..2.0mm against the actual remaining flange, NOT ~4mm against air) + triangular TNMG wedge!
    let narrow_groove = r#"step "Narrow relief groove" {
    groove { tool: od_groove, side: od, z_start: -160mm, width: 5mm, to_dia: dia 24mm, peck: 1mm, speed: 90 m/min, feed: 0.06 mm/rev, coolant: flood }
  }"#;
    let (rep_narrow, _) = validate_source(&make_src(narrow_groove));
    let l15_narrow = rep_narrow
        .diagnostics
        .iter()
        .find(|d| d.code == "CNC-L15")
        .unwrap_or_else(|| panic!("Narrow 5mm groove must still flag CNC-L15 for TNMG 25deg"));
    let loc_narrow = l15_narrow.location.as_ref().expect("CNC-L15 location");
    let cue_narrow = loc_narrow.angle_cue.as_ref().expect("TNMG angle_cue");
    assert!(
        (cue_narrow.clearance_deg - 25.0).abs() < 0.2,
        "Expected 25deg TNMG back clearance, got {}",
        cue_narrow.clearance_deg
    );
    assert!(
        cue_narrow.overlap_mm > 0.8 && cue_narrow.overlap_mm < 2.6,
        "Expected reduced real overlap (~1.3..2.0mm) against remaining flange, got {:.2}mm",
        cue_narrow.overlap_mm
    );

    // 3. Mid-shaft profile starting directly at Ø24mm (NO Ø33->Ø24 vertical drop in profile!)
    //    behind a Ø32mm flange + narrow 5mm groove MUST STILL catch the real TNMG back-edge clash
    //    against the Ø32mm flange at Z=-160mm, while a wide 11mm groove passes with 0 CNC-L15!
    let make_midshaft_src = |groove_block: &str| {
        format!(
            r#"clearnc v1
program "MidShaft_Dia24_Flange_Check" {{
  flavor: lathe
  units: metric
  material: "304 Stainless"
  tool_order: strict
}}
stock {{ form: round_bar, dia: 32mm, stick_out: 195mm }}
tools {{
  tool od_rough  {{ type: od_turn,   insert: "TNMG160408", hand: right, nose_rad: 0.8mm, approach: 95deg }}
  tool od_groove {{ type: od_groove, width: 3mm, max_depth: 12mm }}
}}
profile od_main (side: od) {{
  start dia 25mm, z 0mm
  line  dia 25mm, z -145mm
  line  dia 32mm, z -145mm
  line  dia 32mm, z -185mm
}}
profile od_remaining (side: od) {{
  start dia 24mm, z -165mm
  line  dia 24mm, z -185mm
}}
setup "Op 1" {{
  workholding {{ chuck: hard_3jaw, grip_len: 25mm, jaw_face_z: -190mm, steady_rest: true }}
  datum {{ z_zero: finished_front_face }}
  safety {{ safe_index: (dia 160mm, z 2mm), clearance_rad: 4mm, clearance_z: 2mm, max_spindle: 2000 rpm }}
  step "Rough main" {{
    turn_rough {{ tool: od_rough, profile: od_main, doc: 1mm, leave_dia: 0.5mm, leave_z: 0.15mm, speed: 130 m/min, feed: 0.2 mm/rev, coolant: flood }}
  }}
  {groove_block}
  step "Rough rear" {{
    turn_rough {{ tool: od_rough, profile: od_remaining, doc: 1mm, leave_dia: 0.5mm, leave_z: 0.15mm, speed: 130 m/min, feed: 0.2 mm/rev, coolant: flood }}
  }}
}}
"#
        )
    };
    let (rep_mid_narrow, _) = validate_source(&make_midshaft_src(narrow_groove));
    let l15_mid = rep_mid_narrow
        .diagnostics
        .iter()
        .find(|d| d.code == "CNC-L15")
        .unwrap_or_else(|| {
            panic!(
                "Mid-shaft Ø24 profile behind narrow 5mm groove MUST still flag CNC-L15 against Ø32 flange! Got:\n{}",
                rep_mid_narrow.format_human()
            )
        });
    assert!(
        l15_mid.location.as_ref().and_then(|l| l.angle_cue.as_ref()).is_some(),
        "Mid-shaft flange clash must attach 25° back-clearance angle_cue"
    );

    let (rep_mid_wide, _) = validate_source(&make_midshaft_src(wide_groove));
    assert!(
        !rep_mid_wide.diagnostics.iter().any(|d| d.code == "CNC-L15"),
        "Mid-shaft Ø24 profile behind wide 11mm groove MUST pass with 0 CNC-L15, got:\n{}",
        rep_mid_wide.format_human()
    );
}

#[test]
fn tailstock_supported_stepped_shaft_avoids_false_l12_and_l13_warnings() {
    // Stepped 225.1mm shaft with Ø19mm nose pinned directly on tailstock live center,
    // Ø25-32mm stiff mid-span, and 22mm chuck grip (plenty for torque drive with tailstock).
    let src = r#"clearnc v1
program "Stepped_Tailstock_Shaft" {
  flavor: lathe
  units: metric
  material: "304 Stainless"
}
stock { form: round_bar, dia: 32mm, stick_out: 225.1mm }
tools {
  tool od_rough  { type: od_turn, insert: "TNMG160408", hand: right, nose_rad: 0.8mm, approach: 95deg }
  tool od_finish { type: od_turn, insert: "TNMG160404", hand: right, nose_rad: 0.4mm, approach: 93deg }
  tool center_3  { type: center_drill, dia: 3.15mm, max_depth: 12mm }
}
profile od_main (side: od) {
  start dia 12mm, z 0mm
  line  dia 19mm, z 0mm
  line  dia 19mm, z -50mm
  line  dia 25mm, z -50mm
  line  dia 25mm, z -145mm
  line  dia 32mm, z -145mm
  line  dia 32mm, z -192mm
}
setup "Op 1" {
  workholding { chuck: hard_3jaw, grip_len: 22mm, jaw_face_z: -225.1mm }
  datum { z_zero: finished_front_face }
  safety { safe_index: (dia 180mm, z 2mm), clearance_rad: 4mm, clearance_z: 2mm, max_spindle: 2000 rpm }
  step "Center drill" {
    center_drill { tool: center_3, depth: 5mm, speed: 1000 rpm, feed: 0.045 mm/rev, coolant: flood }
  }
  step "Engage tailstock" {
    tailstock { action: engage, center_z: 5mm, mode: manual }
  }
  step "Rough" {
    turn_rough { tool: od_rough, profile: od_main, doc: 1mm, leave_dia: 0.8mm, leave_z: 0.4mm, speed: 129 m/min, feed: 0.15 mm/rev, coolant: flood }
  }
  step "Finish" {
    turn_finish { tool: od_finish, profile: od_main, speed: 140 m/min, feed: 0.10 mm/rev, coolant: flood }
  }
  step "Retract tailstock" {
    tailstock { action: retract, mode: manual }
  }
}
"#;
    let (rep, _) = validate_source(src);
    assert!(rep.ok(), "Expected clean validation:\n{}", rep.format_human());
    assert!(
        !rep.diagnostics.iter().any(|d| d.code == "CNC-L12"),
        "Stepped shaft with stiff Ø25-32mm mid-span and tailstock should not warn CNC-L12:\n{}",
        rep.format_human()
    );
    assert!(
        !rep.diagnostics.iter().any(|d| d.code == "CNC-L13"),
        "22mm chuck grip with tailstock active should not warn CNC-L13:\n{}",
        rep.format_human()
    );
}
