//! Regressions for G-code that came out wrong while the compile still reported `ok`.

use clearnc::{compile_program_full, CompileResult, CompiledGcode};

fn gcode_text(res: &CompileResult) -> String {
    match res.gcode.as_ref().expect("gcode emitted") {
        CompiledGcode::Single(s) => s.clone(),
        CompiledGcode::Setups(m) => m.values().cloned().collect::<Vec<_>>().join("\n"),
    }
}

/// Distinct op kinds of one step, in the order the moves run.
fn step_op_order(res: &CompileResult, step_title_part: &str) -> Vec<String> {
    let plan = res.motion_plan.as_ref().expect("motion plan");
    let mut out: Vec<String> = Vec::new();
    for setup in &plan.setups {
        for mv in &setup.moves {
            if mv.step_title.contains(step_title_part)
                && !mv.op_kind.is_empty()
                && out.last() != Some(&mv.op_kind)
            {
                out.push(mv.op_kind.clone());
            }
        }
    }
    out
}

#[test]
fn batched_5axis_keeps_spot_drill_tap_order_on_each_work_plane() {
    let src = include_str!("../examples/manifold_5sided_mill5.cnc");
    for controller in ["fanuc_5axis", "haas_umc500"] {
        // Some(true) = Studio's default "Batch Tools" order.
        let res = compile_program_full(src, Some(controller), None, None, Some(true), Some("standard"));
        let order = step_op_order(&res, "Front Face");
        let spot = order.iter().position(|k| k == "spot_drill").expect("spot_drill on front face");
        let tap = order.iter().position(|k| k == "tap").expect("tap on front face");
        let drill_between = order[spot..tap].iter().any(|k| k == "drill");
        assert!(
            spot < tap && drill_between,
            "{controller}: front-face holes must be spot drilled, drilled, then tapped; got {order:?}"
        );
    }
}

const LATHE_FLIP: &str = r#"clearnc v1
program "Flip" {
  flavor: lathe
  units: metric
  material: "EN8"
}
stock { form: round_bar, dia: 50mm, stick_out: 80mm }
tools {
  tool od_r   { type: od_turn, insert: "CNMG120408", hand: right, nose_rad: 0.8mm }
  tool cutoff { type: part_off, width: 3mm, max_dia: 55mm }
}
profile od_op1 (side: od) {
  start dia 0mm, z 0mm
  line  dia 40mm, z 0mm
  line  dia 40mm, z -32mm
}
profile od_op2 (side: od) {
  start dia 0mm, z 0mm
  line  dia 30mm, z 0mm
  line  dia 30mm, z -8mm
}
setup "Op 1" {
  workholding { type: chuck_3jaw, grip_len: 22mm, jaw_face_z: -42mm }
  datum { z0: finished_front_face }
  safety { safe_index: (dia 160mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2500 rpm }
  step "Face" { face { tool: od_r, from_z: 1.5mm, to_z: 0mm, doc: 1.5mm, speed: 200 m/min, feed: 0.22 mm/rev } }
  step "OD" { turn_rough { tool: od_r, profile: od_op1, doc: 2mm, leave_dia: 0mm, leave_z: 0mm, speed: 200 m/min, feed: 0.22 mm/rev } }
  step "Part Off" { part_off { tool: cutoff, at_z: -30mm, to_dia: dia 0mm, speed: 100 m/min, feed: 0.08 mm/rev } }
}
setup "Op 2" {
  workholding { type: soft_jaws, grip_len: 16mm, flipped: true }
  datum { z0: op2_back_face }
  safety { safe_index: (dia 160mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2500 rpm }
  step "Face" { face { tool: od_r, from_z: 1mm, to_z: 0mm, doc: 1mm, speed: 200 m/min, feed: 0.20 mm/rev } }
  step "Turn" { turn_rough { tool: od_r, profile: od_op2, doc: 2mm, leave_dia: 0mm, leave_z: 0mm, speed: 200 m/min, feed: 0.20 mm/rev } }
}
"#;

#[test]
fn every_lathe_controller_stops_for_the_flip_between_setups() {
    for controller in ["fanuc_lathe", "haas_st20", "siemens_828d_lathe", "okuma_lb3000_ex2"] {
        let res = compile_program_full(LATHE_FLIP, Some(controller), None, None, Some(false), Some("standard"));
        let nc = gcode_text(&res);
        let stop = nc
            .lines()
            .find(|l| l.contains("FLIP WORKPIECE FOR SETUP 2"))
            .unwrap_or_else(|| panic!("{controller}: no flip stop before setup 2:\n{nc}"));
        assert!(stop.starts_with("M00"), "{controller}: flip line is not an M00 stop: {stop}");
        assert!(
            res.gcode_verification.as_ref().is_none_or(|g| g.ok),
            "{controller}: verifier rejected the stop: {:?}",
            res.gcode_verification
        );
    }
}

#[test]
fn millturn_live_tool_surface_speed_is_converted_to_rpm() {
    let base = include_str!("../examples/drive_hub_integrex_i200st.cnc");
    // em10 wrench-flat pocket: 180 m/min on a 10 mm cutter = 1000*180/(pi*10) = 5730 rpm.
    let src = base.replacen("speed:     4200 rpm", "speed:     180 m/min", 1);
    assert_ne!(src, base);
    let res = compile_program_full(&src, None, None, None, Some(false), Some("standard"));
    let nc = gcode_text(&res);
    assert!(!nc.contains("S180 (LIVE TOOL"), "m/min value posted as rpm:\n{nc}");
    assert!(nc.contains("S5730 (LIVE TOOL"), "expected 5730 rpm live tool:\n{nc}");
}

#[test]
fn low_max_spindle_does_not_panic_process_health() {
    let src = r#"clearnc v1
program "T" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (100mm, 100mm, 30mm) }
tools {
  tool em10 { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 26mm, reach: 35mm, center_cutting: true }
}
contour p { rect center: (0mm, 0mm), size: (50mm, 50mm) }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 8mm, jaw_top_z: -22mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { clearance_z: 30mm, retract_z: 5mm, max_spindle: 250 rpm, cut_direction: climb }
  step "cut" {
    profile_outside { tool: em10, contour: p, z_top: 0mm, z_bottom: -3mm, step_down: 3mm, speed: 200rpm, feed: 100mm/min }
  }
}
"#;
    let res = compile_program_full(src, None, None, None, Some(false), Some("standard"));
    assert!(res.process_health.is_some(), "process health should still be reported");
}
