clearnc v1

program "HB401_Threaded_Body_ID_M24x2" {
  flavor:   lathe
  units:    metric
  material: "EN8" (180 HB)
  author:   engineer
}

params {
  bar_dia      = 45mm
  body_od      = 42.0mm
  pre_bore_dia = 21.95mm     // Target Ø21.85–22.05 (ISO 6H minor D1: 21.835–22.210mm)
  relief_dia   = 24.40mm     // Internal thread exit relief above M24x2 major Ø24.000mm
  thread_len   = 40.0mm
  relief_width = 5.0mm
  bore_depth   = 48.0mm      // Extra clearance past Z-40mm for internal threading bar tip_offset
  face_allow   = 1.0mm
  part_len     = 58.0mm
}

stock {
  form:      round_bar
  dia:       bar_dia
  stick_out: part_len + face_allow + 12mm
}

tools {
  tool od_rough   { type: od_turn,      insert: "CNMG120408", hand: right, nose_rad: 0.8mm, approach: 95deg }
  tool od_finish  { type: od_turn,      insert: "VNMG160404", hand: right, nose_rad: 0.4mm, approach: 93deg, tip_direction: 3, nose_comp: true }
  tool cdrill_4   { type: center_drill, dia: 4.0mm, body_dia: 10.0mm, pilot_len: 4.0mm, max_depth: 10mm }
  tool drill_18   { type: twist_drill,  dia: 18.0mm, max_depth: 70mm }
  tool bore_bar   { type: id_bore,      insert: "DCMT11T304", hand: right, min_bore: 16mm, max_reach: 55mm, nose_rad: 0.4mm, tip_direction: 2, nose_comp: true }
  tool id_groove  { type: id_groove,    width: 3.0mm, max_depth: 6mm, min_bore: 18mm, max_reach: 55mm }
  tool id_thread  { type: id_thread,    form: "ISO_60", pitch_range: 1.5mm..3.0mm, tip_offset: 4.0mm, min_bore: 18mm, max_reach: 55mm, hand: right }
}

profile body_od_prof (side: od) {
  start dia 0mm,            z 0mm
  line  dia body_od - 2mm,  z 0mm
  line  dia body_od,        z -1.0mm
  line  dia body_od,        z -part_len
}

profile body_id_bore (side: id) {
  start dia pre_bore_dia + 4.0mm, z 0mm      // 2mm x 45° internal lead-in chamfer for clean thread start
  line  dia pre_bore_dia,         z -2.0mm
  line  dia pre_bore_dia,         z -bore_depth
  line  dia 18.0mm,               z -bore_depth
}

setup "Op 1 - HB-401 Threaded Body (Internal M24x2-6H)" {
  workholding {
    chuck:      hard_3jaw
    grip_len:   25mm
    jaw_face_z: -(part_len + 10mm)
  }

  datum {
    z_zero: finished_front_face
  }

  safety {
    safe_index:    (dia 160mm, z 50mm)
    clearance_rad: 2mm
    clearance_z:   2mm
    max_spindle:   2500 rpm
  }

  step "Face bar end to Z0" {
    face {
      tool:    od_rough
      from_z:  face_allow
      to_z:    0mm
      doc:     1.0mm
      speed:   180 m/min
      feed:    0.20 mm/rev
      coolant: flood
    }
  }

  step "Rough and finish turn valve body OD to Ø42mm" {
    turn_rough {
      tool:      od_rough
      profile:   body_od_prof
      doc:       1.5mm
      leave_dia: 0.4mm
      leave_z:   0.1mm
      speed:     180 m/min
      feed:      0.25 mm/rev
      coolant:   flood
    }

    turn_finish {
      tool:    od_finish
      profile: body_od_prof
      speed:   220 m/min
      feed:    0.10 mm/rev
      coolant: flood
    }
  }

  step "Center drill and pilot drill Ø18mm core hole" {
    center_drill {
      tool:    cdrill_4
      depth:   4.5mm
      speed:   1200 rpm
      feed:    0.08 mm/rev
      coolant: flood
    }

    drill {
      tool:    drill_18
      depth:   bore_depth + 4.0mm
      peck:    6.0mm
      speed:   900 rpm
      feed:    0.15 mm/rev
      coolant: flood
    }
  }

  step "Rough and finish bore M24x2-6H minor diameter (Ø21.95mm)" {
    bore_rough {
      tool:      bore_bar
      profile:   body_id_bore
      doc:       0.8mm
      leave_dia: 0.3mm
      speed:     140 m/min
      feed:      0.14 mm/rev
      coolant:   flood
    }

    bore_finish {
      tool:    bore_bar
      profile: body_id_bore
      speed:   170 m/min
      feed:    0.08 mm/rev
      coolant: flood
    }
  }

  step "Cut Ø24.4mm internal thread relief undercut at Z-40mm" {
    groove {
      tool:         id_groove
      side:         id
      z_start:      -thread_len
      width:        relief_width
      to_dia:       dia relief_dia
      peck:         0.6mm
      speed:        95 m/min
      feed:         0.06 mm/rev
      coolant:      flood
    }
  }

  step "Single-point M24x2 - 6H RH internal thread" {
    thread {
      tool:             id_thread
      side:             id
      spec:             "M24x2"
      class:            "6H"
      cycle:            g76
      z_start:          0mm
      z_end:            -thread_len
      run_in:           6.0mm
      infeed:           flank_29deg
      first_pass:       0.26mm
      min_pass:         0.05mm
      finish_allowance: 0.04mm
      spring_passes:    2
      chamfer:          0
      speed:            700 rpm
      coolant:          flood
    }
  }
}
