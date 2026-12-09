//! Lathe checks that silently passed (or wrongly failed) on carried-over and hex-bar parts.

use clearnc::{compile_program_full, CompileResult, CompiledGcode};

fn compile(src: &str) -> CompileResult {
    compile_program_full(src, Some("fanuc_lathe"), None, None, Some(false), Some("standard"))
}

fn codes(res: &CompileResult) -> Vec<&str> {
    res.validation.diagnostics.iter().map(|d| d.code.as_str()).collect()
}

/// Op 2 re-chucks the parted part with `grip_len: 16mm` but no `jaw_face_z`, then turns 24 mm
/// back along a ~30 mm part: 11 mm into the jaws.
const TURN_INTO_JAWS: &str = r#"clearnc v1
program "T" {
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
  line  dia 30mm, z -24mm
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
  workholding { type: soft_jaws, grip_len: 16mm, flipped: true}
  datum { z0: op2_back_face }
  safety { safe_index: (dia 160mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2500 rpm }
  step "Face" { face { tool: od_r, from_z: 1mm, to_z: 0mm, doc: 1mm, speed: 200 m/min, feed: 0.20 mm/rev } }
  step "Turn into jaws" { turn_rough { tool: od_r, profile: od_op2, doc: 2mm, leave_dia: 0mm, leave_z: 0mm, speed: 200 m/min, feed: 0.20 mm/rev } }
}
"#;

#[test]
fn op2_chuck_check_runs_without_an_explicit_jaw_face() {
    let res = compile(TURN_INTO_JAWS);
    assert!(!res.ok, "turning into the Op 2 jaws passed");
    let c = codes(&res);
    assert!(c.contains(&"CNC-L03"), "{}", res.validation.format_human());
    // Same answer as writing the jaw face out by hand.
    let explicit = compile(&TURN_INTO_JAWS.replace("grip_len: 16mm, flipped: true", "grip_len: 16mm, flipped: true, jaw_face_z: -13mm"));
    assert!(codes(&explicit).contains(&"CNC-L03"));
}

/// bore_finish on an ID profile with a 2 mm fillet at the step.
const BORE_FILLET: &str = r#"clearnc v1
program "T" {
  flavor: lathe
  units: metric
  material: "EN8"
}
stock { form: round_bar, dia: 60mm, stick_out: 60mm, pre_bore: dia 20mm }
tools {
  tool od_r   { type: od_turn, insert: "CNMG120408", hand: right, nose_rad: 0.8mm }
  tool bb16   { type: id_bore, min_bore: 16mm, max_reach: 40mm, nose_rad: 0.4mm }
}
profile id_p (side: id) {
  start dia 40mm, z 0mm
  line  dia 40mm, z -10mm fillet 2mm
  line  dia 26mm, z -10mm
  line  dia 26mm, z -25mm
}
setup "Op 1" {
  workholding { type: chuck_3jaw, grip_len: 22mm, jaw_face_z: -40mm }
  datum { z0: finished_front_face }
  safety { safe_index: (dia 160mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2500 rpm }
  step "Bore" {
    bore_rough { tool: bb16, profile: id_p, doc: 1.5mm, leave_dia: 0.3mm, leave_z: 0.1mm, speed: 150 m/min, feed: 0.15 mm/rev }
    bore_finish { tool: bb16, profile: id_p, speed: 170 m/min, feed: 0.09 mm/rev }
  }
}
"#;

#[test]
fn bore_finish_cuts_profile_fillets() {
    let res = compile(BORE_FILLET);
    assert!(res.ok, "{}", res.validation.format_human());
    let gv = res.gcode_verification.as_ref().expect("gcode verification");
    assert_eq!(gv.part_gouges_total, 0, "{:?}", gv.issues);
    let nc = match res.gcode.as_ref().unwrap() {
        CompiledGcode::Single(s) => s.clone(),
        CompiledGcode::Setups(m) => m.values().cloned().collect(),
    };
    assert!(nc.lines().any(|l| (l.starts_with("G02") || l.starts_with("G03")) && l.contains("R2.")), "no R2 fillet arc:\n{nc}");
}

/// Op 1 drills a Ø20 bore through the part it parts off; Op 2 flips it and cuts an ID groove.
const ID_GROOVE_AFTER_FLIP: &str = r#"clearnc v1
program "T" {
  flavor: lathe
  units: metric
  material: "EN8"
}
stock { form: round_bar, dia: 50mm, stick_out: 80mm }
tools {
  tool od_r   { type: od_turn, insert: "CNMG120408", hand: right, nose_rad: 0.8mm }
  tool dr20   { type: twist_drill, dia: 20mm, max_depth: 60mm }
  tool idg    { type: id_groove, width: 2mm, min_bore: 16mm, max_depth: 6mm, max_reach: 40mm }
  tool cutoff { type: part_off, width: 3mm, max_dia: 55mm }
}
setup "Op 1" {
  workholding { type: chuck_3jaw, grip_len: 22mm, jaw_face_z: -50mm }
  datum { z0: finished_front_face }
  safety { safe_index: (dia 160mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2500 rpm }
  step "Face" { face { tool: od_r, from_z: 1.5mm, to_z: 0mm, doc: 1.5mm, speed: 200 m/min, feed: 0.22 mm/rev } }
  step "Drill" { drill { tool: dr20, depth: 40mm, speed: 800 rpm, feed: 0.15 mm/rev } }
  step "Part Off" { part_off { tool: cutoff, at_z: -32mm, to_dia: dia 0mm, speed: 100 m/min, feed: 0.08 mm/rev } }
}
setup "Op 2" {
  workholding { type: soft_jaws, grip_len: 14mm, jaw_face_z: -17mm, flipped: true }
  datum { z0: op2_back_face }
  safety { safe_index: (dia 160mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2500 rpm }
  step "Face" { face { tool: od_r, from_z: 1mm, to_z: 0mm, doc: 1mm, speed: 200 m/min, feed: 0.20 mm/rev } }
  step "ID groove" { groove { tool: idg, side: id, z_start: -10mm, width: 2mm, to_dia: dia 30mm, speed: 100 m/min, feed: 0.06 mm/rev } }
}
"#;

#[test]
fn op2_id_groove_enters_inside_the_carried_bore() {
    let res = compile(ID_GROOVE_AFTER_FLIP);
    assert!(res.ok, "{}", res.validation.format_human());
    let sim = res.simulation.as_ref().expect("simulation");
    assert_eq!(sim.collision_count, 0, "{:?}", sim.collisions);
}

/// A Ø34 bore in 32 mm across-flats hex bar breaks out through every flat.
const HEX_BORE: &str = r#"clearnc v1
program "T" {
  flavor: lathe
  units: metric
  material: "EN8"
}
stock { form: hex_bar, across_flats: 32mm, stick_out: 65mm }
tools {
  tool od_r   { type: od_turn, insert: "CNMG120408", hand: right, nose_rad: 0.8mm }
  tool dr16   { type: twist_drill, dia: 16mm, max_depth: 60mm }
  tool bb16   { type: id_bore, min_bore: 14mm, max_reach: 40mm, nose_rad: 0.4mm }
}
profile id_p (side: id) {
  start dia 34mm, z 0mm
  line  dia 34mm, z -20mm
}
setup "Op 1" {
  workholding { chuck: hard_3jaw, grip_len: 20mm, jaw_face_z: -45mm }
  datum { z0: finished_front_face }
  safety { safe_index: (dia 160mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2500 rpm }
  step "Face" { face { tool: od_r, from_z: 1mm, to_z: 0mm, doc: 1mm, speed: 200 m/min, feed: 0.2 mm/rev } }
  step "Drill" { drill { tool: dr16, depth: 30mm, speed: 800 rpm, feed: 0.15 mm/rev } }
  step "Bore" {
    bore_rough { tool: bb16, profile: id_p, doc: 1.5mm, leave_dia: 0.3mm, leave_z: 0.1mm, speed: 150 m/min, feed: 0.15 mm/rev }
    bore_finish { tool: bb16, profile: id_p, speed: 170 m/min, feed: 0.09 mm/rev }
  }
}
"#;

#[test]
fn hex_bar_bore_is_checked_against_the_flats() {
    let res = compile(HEX_BORE);
    assert!(codes(&res).contains(&"CNC-L04"), "{}", res.validation.format_human());
    let ok = compile(&HEX_BORE.replace("dia 34mm", "dia 28mm"));
    assert!(!codes(&ok).contains(&"CNC-L04"), "{}", ok.validation.format_human());
}
