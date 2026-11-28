clearnc v1

program "Drive_Shaft_Op1" {
  flavor:   lathe
  units:    metric
  material: "EN8" (180 HB)
  author:   auto_cam
}

params {
  bar_dia        = 45mm
  part_len       = 85mm
  face_allow     = 1.5mm
  finish_dia_alw = 0.5mm
  finish_z_alw   = 0.15mm
  groove_pitch   = 12mm
}

assert (bar_dia - 42mm) >= 2mm : "Raw bar must leave at least 1mm radial cleanup on 42mm OD"

stock {
  form:       round_bar
  dia:        bar_dia
  stick_out:  part_len + face_allow + 12mm
}

tools {
  tool od_rough   { type: od_turn,     insert: "CNMG120408", hand: right, nose_rad: 0.8mm, approach: 95deg }
  tool od_finish  { type: od_turn,     insert: "VNMG160404", hand: right, nose_rad: 0.4mm, approach: 93deg }
  tool od_groove  { type: od_groove,   width: 3.0mm, max_depth: 10mm }
  tool od_thread  { type: od_thread,   form: "ISO_60", pitch_range: 1.0mm..3.0mm }
  tool drill_14   { type: twist_drill, dia: 14mm, max_depth: 95mm }
  tool bore_bar   { type: id_bore,     min_bore: 13mm, max_reach: 50mm, nose_rad: 0.4mm }
  tool cutoff     { type: part_off,    width: 3.0mm, max_dia: 50mm }
}

profile od_shaft (side: od) {
  start dia 0mm,    z 0mm
  line  dia 24mm,   z 0mm    chamfer 1.5mm
  line  dia 24mm,   z -26mm
  line  dia 34mm,   z -26mm  fillet rad 1.5mm
  line  dia 34mm,   z -58mm  chamfer 1.0mm
  line  dia 42mm,   z -58mm
  line  dia 42mm,   z -part_len
}

profile id_bearing_seat (side: id) {
  start dia 18mm,   z 0mm    chamfer 1.0mm
  line  dia 18mm,   z -32mm
  line  dia 14mm,   z -32mm
}

macro seal_groove(at_z, root_dia, width) {
  groove {
    tool:          od_groove
    side:          od
    z_start:       at_z
    width:         width
    to_dia:        root_dia
    peck:          1.5mm
    edge_chamfer:  0.3mm
    speed:         110 m/min
    feed:          0.08 mm/rev
    coolant:       flood
  }
}

setup "Op 1 - Main Turning" {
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
    max_spindle:   2500 rpm
  }

  step "Face raw bar end to Z0" {
    face {
      tool:    od_rough
      from_z:  face_allow
      to_z:    0mm
      doc:     1.0mm
      speed:   180 m/min
      feed:    0.22 mm/rev
      coolant: flood
    }
  }

  step "Rough turn OD profile" {
    turn_rough {
      tool:      od_rough
      profile:   od_shaft
      doc:       2.0mm
      leave_dia: finish_dia_alw
      leave_z:   finish_z_alw
      speed:     180 m/min
      feed:      0.28 mm/rev
      coolant:   flood
    }
  }

  step "Finish turn OD profile" {
    turn_finish {
      tool:    od_finish
      profile: od_shaft
      speed:   220 m/min
      feed:    0.12 mm/rev
      coolant: flood
    }
  }

  step "Cut thread undercut & two O-ring seal grooves" {
    seal_groove(at_z: -23mm, root_dia: dia 21.5mm, width: 3.0mm)

    repeat 2 times as i {
      seal_groove(at_z: -36mm - (i * groove_pitch), root_dia: dia 29.0mm, width: 3.5mm)
    }
  }

  step "Cut M24x1.5 external thread" {
    thread {
      tool:          od_thread
      side:          od
      spec:          "M24x1.5"
      class:         "6g"
      z_start:       -1.5mm
      z_end:         -23mm
      infeed:        flank_29deg
      first_pass:    0.28mm
      min_pass:      0.06mm
      spring_passes: 2
      speed:         900 rpm
      coolant:       flood
    }
  }

  step "Drill center through-hole & finish bearing bore" {
    drill {
      tool:    drill_14
      depth:   part_len + 4mm
      peck:    6mm
      speed:   1100 rpm
      feed:    0.16 mm/rev
      coolant: flood
    }

    bore_rough {
      tool:      bore_bar
      profile:   id_bearing_seat
      doc:       1.0mm
      leave_dia: 0.3mm
      speed:     140 m/min
      feed:      0.16 mm/rev
      coolant:   flood
    }

    bore_finish {
      tool:    bore_bar
      profile: id_bearing_seat
      speed:   170 m/min
      feed:    0.09 mm/rev
      coolant: flood
    }
  }

  step "Part off finished shaft" {
    part_off {
      tool:            cutoff
      at_z:            -part_len
      to_dia:          dia 12mm
      back_chamfer:    0.5mm
      slow_feed_below: dia 18mm
      speed:           120 m/min
      feed:            0.10 mm/rev
      coolant:         flood
    }
  }
}
