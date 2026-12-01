use clearnc::{compile_program_full, validate_source};

fn verify_millturn(src: &str) -> clearnc::CompileResult {
    let res = compile_program_full(
        src,
        Some("mazak_integrex_i200st"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    assert!(
        res.ok,
        "mill_turn compile failed:\n{}",
        res.validation.format_human()
    );
    let sim = res.simulation.as_ref().expect("simulation missing");
    assert_eq!(
        sim.collision_count, 0,
        "mill_turn simulation collisions: {:?}",
        sim.collisions
    );
    let gv = res
        .gcode_verification
        .as_ref()
        .expect("gcode_verification missing");
    assert!(
        gv.ok && gv.sim_collisions_total == 0 && gv.part_gouges_total == 0,
        "mill_turn gcode verification failed (errors={}, crashes={}, gouges={}): {:?}",
        gv.error_count,
        gv.sim_collisions_total,
        gv.part_gouges_total,
        gv.issues
    );
    res
}

#[test]
fn millturn_turn_rough_clears_non_monotonic_flanged_valley_without_gouging_front_flange() {
    // Previously `profile_z_at_dia` ignored falling steps, causing `turn_rough` to plow straight
    // from Z+2 to Z-48 right through the front Ø46 flange.
    let src = r#"clearnc v1
program "MillTurn_Flanged_Spool" {
  flavor: mill_turn
  units: metric
  material: "4140"
}
machine {
  kinematics: integrex_mill_turn_bc
  b_limits: -30deg..210deg
  c_limits: -360deg..360deg
  has_sub_spindle: false
  clearance_sphere_rad: 150mm
}
stock { form: round_bar, dia: 50mm, stick_out: 90mm }
tools {
  tool od_rough  { type: od_turn, insert: "VNMG160408", nose_rad: 0.8mm, hand: right, approach: 93deg }
  tool od_finish { type: od_turn, insert: "VNMG160404", nose_rad: 0.4mm, hand: right, approach: 93deg }
}
profile flanged_od (side: od) {
  start dia 0mm,  z 0mm
  line  dia 46mm, z 0mm
  line  dia 46mm, z -16mm
  line  dia 28mm, z -25mm
  line  dia 28mm, z -48mm
  line  dia 46mm, z -48mm
  line  dia 46mm, z -70mm
}
setup "Op 1" {
  workholding { main_chuck: hard_3jaw, grip_len: 20mm, jaw_face_z: -80mm }
  datum { work_offset: G54 }
  safety { safe_index: (dia 150mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, retract_z: 25mm, max_spindle: 3000 rpm, jaw_margin: 3mm }
  step "Rough flanged OD" {
    turn_rough { tool: od_rough, profile: flanged_od, doc: 2mm, leave_dia: 0.5mm, leave_z: 0.15mm, speed: 180 m/min, feed: 0.25 mm/rev, coolant: flood }
  }
  step "Finish flanged OD" {
    turn_finish { tool: od_finish, profile: flanged_od, speed: 220 m/min, feed: 0.12 mm/rev, coolant: flood }
  }
}
"#;
    let res = verify_millturn(src);
    let moves = &res.motion_plan.as_ref().unwrap().setups[0].moves;
    // Roughing must actually enter the recessed valley (dia <= 32mm inside Z -48..-16) without
    // ever cutting below Ø46mm across the front flange Z -16..0.
    let valley_cuts = moves.iter().any(|m| {
        m.op_kind == "turn_rough"
            && m.kind == "linear"
            && m.dia.is_some_and(|d| d <= 32.0)
            && m.z.is_some_and(|z| z <= -20.0 && z >= -48.0)
    });
    assert!(
        valley_cuts,
        "expected turn_rough to cut recessed valley behind front flange"
    );
}

#[test]
fn millturn_turn_rough_respects_inner_shoulder_fillet_and_chamfer() {
    // Inner-corner fillet (3mm at Z-24) and chamfer (1.5mm at Z-52) add solid material ahead of
    // the raw corner; naive `profile_z_at_dia` used to run straight through both.
    let src = r#"clearnc v1
program "MillTurn_Inner_Fillet" {
  flavor: mill_turn
  units: metric
  material: "4140"
}
machine {
  kinematics: integrex_mill_turn_bc
  b_limits: -30deg..210deg
  c_limits: -360deg..360deg
  has_sub_spindle: false
  clearance_sphere_rad: 150mm
}
stock { form: round_bar, dia: 50mm, stick_out: 90mm }
tools {
  tool od_rough  { type: od_turn, insert: "CNMG120408", nose_rad: 0.8mm, hand: right }
  tool od_finish { type: od_turn, insert: "DNMG150404", nose_rad: 0.4mm, hand: right }
}
profile shaft_od (side: od) {
  start dia 0mm,  z 0mm
  line  dia 24mm, z 0mm
  line  dia 24mm, z -24mm, fillet 3mm
  line  dia 36mm, z -24mm
  line  dia 36mm, z -52mm, chamfer 1.5mm
  line  dia 46mm, z -52mm
  line  dia 46mm, z -70mm
}
setup "Op 1" {
  workholding { main_chuck: hard_3jaw, grip_len: 20mm, jaw_face_z: -80mm }
  datum { work_offset: G54 }
  safety { safe_index: (dia 150mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, retract_z: 25mm, max_spindle: 3000 rpm, jaw_margin: 3mm }
  step "Rough shaft" {
    turn_rough { tool: od_rough, profile: shaft_od, doc: 2mm, leave_dia: 0.4mm, leave_z: 0.1mm, speed: 180 m/min, feed: 0.25 mm/rev, coolant: flood }
  }
  step "Finish shaft" {
    turn_finish { tool: od_finish, profile: shaft_od, speed: 220 m/min, feed: 0.12 mm/rev, coolant: flood }
  }
}
"#;
    verify_millturn(src);
}

#[test]
fn millturn_bore_finish_cuts_explicit_chamfers_and_fillets() {
    let src = r#"clearnc v1
program "MillTurn_Stepped_Bore_Finish" {
  flavor: mill_turn
  units: metric
  material: "4140"
}
machine {
  kinematics: integrex_mill_turn_bc
  b_limits: -30deg..210deg
  c_limits: -360deg..360deg
  has_sub_spindle: false
  clearance_sphere_rad: 150mm
}
stock { form: round_bar, dia: 54mm, stick_out: 80mm }
tools {
  tool d18     { type: twist_drill, dia: 18mm, max_depth: 55mm }
  tool bore14  { type: id_bore, min_bore: 14mm, max_reach: 50mm, nose_rad: 0.4mm }
}
profile bore_prof (side: id) {
  start dia 32mm, z 0mm
  line  dia 32mm, z -18mm, fillet 2mm
  line  dia 22mm, z -18mm
  line  dia 22mm, z -36mm
}
setup "Op 1" {
  workholding { main_chuck: hard_3jaw, grip_len: 20mm, jaw_face_z: -70mm }
  datum { work_offset: G54 }
  safety { safe_index: (dia 150mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, retract_z: 25mm, max_spindle: 3000 rpm, jaw_margin: 3mm }
  step "Pilot drill" {
    drill { tool: d18, depth: 40mm, peck: 6mm, speed: 1100 rpm, feed: 0.16 mm/rev, coolant: flood }
  }
  step "Rough bore" {
    bore_rough { tool: bore14, profile: bore_prof, doc: 1.5mm, leave_dia: 0.3mm, speed: 140 m/min, feed: 0.18 mm/rev, coolant: flood }
  }
  step "Finish bore with fillet" {
    bore_finish { tool: bore14, profile: bore_prof, speed: 160 m/min, feed: 0.10 mm/rev, coolant: flood }
  }
}
"#;
    let res = verify_millturn(src);
    let moves = &res.motion_plan.as_ref().unwrap().setups[0].moves;
    let has_fillet_arc = moves.iter().any(|m| {
        m.op_kind == "bore_finish"
            && matches!(m.kind.as_str(), "arc_cw" | "arc_ccw")
            && m.r.is_some_and(|r| (r - 2.0).abs() < 1e-3)
    });
    assert!(
        has_fillet_arc,
        "expected bore_finish to emit explicit R2.0 arc for the shoulder fillet"
    );
}

#[test]
fn millturn_id_groove_cuts_outward_safely_and_enforces_min_bore() {
    let base = |drill_dia: &str| {
        format!(
            r#"clearnc v1
program "MillTurn_ID_Groove" {{
  flavor: mill_turn
  units: metric
  material: "4140"
}}
machine {{
  kinematics: integrex_mill_turn_bc
  b_limits: -30deg..210deg
  c_limits: -360deg..360deg
  has_sub_spindle: false
  clearance_sphere_rad: 150mm
}}
stock {{ form: round_bar, dia: 54mm, stick_out: 80mm }}
tools {{
  tool d_pilot {{ type: twist_drill, dia: {drill_dia}, max_depth: 50mm }}
  tool id_grv  {{ type: id_groove, width: 3mm, min_bore: 18mm, max_depth: 6mm }}
}}
setup "Op 1" {{
  workholding {{ main_chuck: hard_3jaw, grip_len: 20mm, jaw_face_z: -70mm }}
  datum {{ work_offset: G54 }}
  safety {{ safe_index: (dia 150mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, retract_z: 25mm, max_spindle: 3000 rpm, jaw_margin: 3mm }}
  step "Pilot drill" {{
    drill {{ tool: d_pilot, depth: 36mm, peck: 6mm, speed: 1000 rpm, feed: 0.16 mm/rev, coolant: flood }}
  }}
  step "Internal snap-ring groove" {{
    groove {{ tool: id_grv, side: id, z_start: -15mm, width: 3mm, to_dia: dia 28mm, peck: 1.5mm, speed: 110 m/min, feed: 0.06 mm/rev, coolant: flood }}
  }}
}}
"#
        )
    };

    // Valid: Ø22 pilot bore >= 18mm min_bore
    let res = verify_millturn(&base("22mm"));
    let moves = &res.motion_plan.as_ref().unwrap().setups[0].moves;
    let id_cuts: Vec<f64> = moves
        .iter()
        .filter(|m| m.op_kind == "groove" && m.kind == "linear")
        .filter_map(|m| m.dia)
        .collect();
    assert!(
        id_cuts.iter().any(|&d| (d - 28.0).abs() < 1e-3),
        "expected ID groove to reach Ø28mm, got {id_cuts:?}"
    );
    // Every axial rapid moving along the Ø22 bore must stay strictly smaller than 22mm.
    let mut cur_z = 50.0f64;
    let mut axial_rapids_inside = Vec::new();
    for m in moves {
        let next_z = m.z.unwrap_or(cur_z);
        if m.op_kind == "groove"
            && m.kind == "rapid"
            && (next_z - cur_z).abs() > 1e-3
            && (next_z < -1.0 || cur_z < -1.0)
        {
            if let Some(d) = m.dia {
                axial_rapids_inside.push(d);
            }
        }
        cur_z = next_z;
    }
    assert!(!axial_rapids_inside.is_empty());
    assert!(
        axial_rapids_inside.iter().all(|&d| d < 22.0),
        "ID groove axial rapid inside bore must stay below Ø22mm throat, got {axial_rapids_inside:?}"
    );

    // Invalid: Ø14 pilot bore < 18mm min_bore must trigger CNC-L04
    let (report, _) = validate_source(&base("14mm"));
    assert!(
        report.diagnostics.iter().any(|d| d.code == "CNC-L04"),
        "expected CNC-L04 when pilot bore < id_groove min_bore, got:\n{}",
        report.format_human()
    );
}
