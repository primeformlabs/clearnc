clearnc v1

// Intent-Only Turning Showcase (EN8 Carbon Steel Shaft)
// Demonstrates full lathe auto-defaults with zero manual CSS, max_spindle, feeds,
// depths of cut, coolant, peck increments, or single-point threading schedules:
//   - Material/insert-coupled Constant Surface Speed (CSS) + automatic safe RPM clamps
//   - Insert nose-radius feed coupling for roughing, finishing, grooving & parting
//   - Boring-bar L/D reach derating for chatter-free internal boring
//   - Automatic multi-pass M24x1.5 threading schedule & spring passes
//   - Tight parting-off RPM cap & centerline feed reduction

program "Intent_Only_EN8_Shaft" {
  flavor:   lathe
  units:    metric
  material: "EN8" (180 HB)
  author:   clearnc_showcase
}

params {
  bar_dia    = 45mm
  part_len   = 65mm
  face_allow = 1.5mm
}

stock {
  form:      round_bar
  dia:       bar_dia
  stick_out: part_len + face_allow + 12mm
}

tools {
  tool od_rough  { type: od_turn,      insert: "CNMG120408", hand: right, nose_rad: 0.8mm, approach: 95deg }
  tool od_finish { type: od_turn,      insert: "VNMG160404", hand: right, nose_rad: 0.4mm, approach: 93deg }
  tool cdrill_4  { type: center_drill, dia: 4.0mm, body_dia: 10mm, pilot_len: 4.0mm, max_depth: 10mm }
  tool drill_14  { type: twist_drill,  dia: 14mm, max_depth: 90mm }
  tool bore_bar  { type: id_bore,      insert: "DCMT11T304", hand: right, min_bore: 13mm, max_reach: 45mm, nose_rad: 0.4mm }
  tool od_groove { type: od_groove,    width: 3.0mm, max_depth: 10mm }
  tool od_thread { type: od_thread,    form: "ISO_60", pitch_range: 1.0mm..3.0mm }
  tool cutoff    { type: part_off,     width: 3.0mm, max_dia: 50mm }
}

profile od_shaft (side: od) {
  start dia 0mm,  z 0mm
  line  dia 24mm, z 0mm    chamfer 1.5mm
  line  dia 24mm, z -24mm
  line  dia 34mm, z -24mm  fillet rad 1.5mm
  line  dia 34mm, z -52mm  chamfer 1.0mm
  line  dia 42mm, z -52mm
  line  dia 42mm, z -part_len
}

profile id_bore_seat (side: id) {
  start dia 18mm, z 0mm    chamfer 1.0mm
  line  dia 18mm, z -28mm
  line  dia 14mm, z -28mm
}

setup "Op 1 - Intent-Only Turning" {
  workholding {
    chuck:      hard_3jaw
    grip_len:   25mm
    jaw_face_z: -(part_len + 10mm)
  }

  datum {
    z_zero: finished_front_face
  }

  safety {
    safe_index:    (dia 180mm, z 50mm)
    clearance_rad: 2mm
    clearance_z:   2mm
  }

  step "Face raw bar end" {
    face { tool: od_rough, to_z: 0mm }
  }

  step "OD rough and finish" {
    turn_rough  { tool: od_rough,  profile: od_shaft }
    turn_finish { tool: od_finish, profile: od_shaft }
  }

  step "Relief groove and M24x1.5 OD thread" {
    groove { tool: od_groove, side: od, z_start: -21mm, width: 3.0mm, to_dia: dia 21.5mm }
    thread { tool: od_thread, side: od, spec: "M24x1.5", z_start: -1.5mm, z_end: -21mm }
  }

  step "Centerline drill and ID bore" {
    center_drill { tool: cdrill_4, depth: 4.5mm }
    drill        { tool: drill_14, depth: 34mm }
    bore_rough   { tool: bore_bar, profile: id_bore_seat }
    bore_finish  { tool: bore_bar, profile: id_bore_seat }
  }

  step "Part off finished shaft" {
    part_off { tool: cutoff, at_z: -part_len, to_dia: dia 0mm }
  }
}
