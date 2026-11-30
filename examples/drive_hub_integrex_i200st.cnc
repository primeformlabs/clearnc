clearnc v1

program "Drive_Hub_INTEGREX_i200ST" {
  flavor:   mill_turn
  units:    metric
  material: "4140 Alloy Steel" (28 HRC)
  author:   engineer
  notes:    "Single-setup Mazak INTEGREX i-200ST multi-tasking Drive Hub: OD turn + chamfers/fillet + grooves + M24x1.5 thread + B90/B45/B0 milling + automated sub-spindle Op 2"
}

machine {
  kinematics:           integrex_mill_turn_bc
  b_limits:             -30deg..210deg
  c_limits:             -360deg..360deg
  has_sub_spindle:      true
  clearance_sphere_rad: 150mm
}

stock {
  form:      round_bar
  dia:       50mm
  stick_out: 105mm
}

tools {
  tool od_rough  { type: od_turn,       insert: "CNMG120408", nose_rad: 0.8mm, hand: right }
  tool od_finish { type: od_turn,       insert: "DNMG150404", nose_rad: 0.4mm, hand: right }
  tool od_groove { type: od_groove,     width: 3mm, max_depth: 10mm }
  tool od_thread { type: od_thread,     form: "ISO_60" }
  tool cutoff    { type: part_off,      width: 3mm, max_dia: 60mm }
  tool em10      { type: flat_end_mill, dia: 10mm, flutes: 4, flute_len: 22mm, reach: 38mm, holder_dia: 32mm, holder_len: 42mm, center_cutting: true }
  tool d6        { type: twist_drill,   dia: 6mm, flute_len: 30mm, reach: 45mm, max_depth: 35mm, holder_dia: 28mm, holder_len: 38mm }
  tool d5        { type: twist_drill,   dia: 5mm, flute_len: 25mm, reach: 38mm, max_depth: 28mm, holder_dia: 26mm, holder_len: 36mm }
  tool d16       { type: twist_drill,   dia: 16mm, flute_len: 45mm, reach: 55mm, max_depth: 45mm }
  tool bore14    { type: id_bore,       min_bore: 14mm, max_reach: 35mm }
}

profile hub_od (side: od) {
  start dia 0mm,  z 0mm
  line  dia 24mm, z 0mm,    chamfer 1.5mm
  line  dia 24mm, z -24mm
  line  dia 36mm, z -24mm,  fillet 2mm
  line  dia 36mm, z -52mm
  line  dia 46mm, z -52mm,  chamfer 1.5mm
  line  dia 46mm, z -82mm
}

profile rear_bore (side: id) {
  start dia 22mm, z -79mm
  line  dia 22mm, z -63mm
}

contour wrench_flat {
  rect center: (0mm, 0mm), size: (14mm, 38mm), corner_rad: 2mm
}

setup "Single-Channel Multi-Tasking (Op 1 Main + Op 2 Sub-Spindle)" {
  workholding {
    main_chuck:     hard_3jaw
    grip_len:       25mm
    jaw_face_z:     -95mm
    sub_spindle:    true
    sub_jaw_face_z: 120mm
  }

  datum { work_offset: G54 }

  safety {
    safe_index:    (dia 150mm, z 50mm)
    clearance_rad: 2mm
    clearance_z:   2mm
    retract_z:     25mm
    max_spindle:   3000 rpm
    jaw_margin:    3mm
    cut_direction: climb
  }

  step "Face Front Datum" {
    face {
      tool:    od_rough
      from_z:  1.5mm
      to_z:    0mm
      doc:     0.75mm
      speed:   180 m/min
      feed:    0.22 mm/rev
      coolant: flood
    }
  }

  step "Rough Turn Stepped Hub OD" {
    turn_rough {
      tool:      od_rough
      profile:   hub_od
      doc:       2mm
      leave_dia: 0.5mm
      leave_z:   0.15mm
      speed:     180 m/min
      feed:      0.26 mm/rev
      coolant:   flood
    }
  }

  step "Finish Turn OD with Chamfers & Fillet" {
    turn_finish {
      tool:    od_finish
      profile: hub_od
      speed:   220 m/min
      feed:    0.12 mm/rev
      coolant: flood
    }
  }

  step "Cut Thread Relief & O-Ring Seal Groove" {
    groove {
      tool:    od_groove
      z_start: -21mm
      width:   3mm
      to_dia:  dia 20.5mm
      peck:    1.5mm
      speed:   110 m/min
      feed:    0.08 mm/rev
      coolant: flood
    }
    groove {
      tool:    od_groove
      z_start: -46mm
      width:   3mm
      to_dia:  dia 31mm
      peck:    1.5mm
      speed:   110 m/min
      feed:    0.08 mm/rev
      coolant: flood
    }
  }

  step "Cut M24x1.5 Drive Thread" {
    thread {
      tool:          od_thread
      side:          od
      spec:          "M24x1.5"
      z_start:       -1.5mm
      z_end:         -20mm
      first_pass:    0.25mm
      min_pass:      0.06mm
      spring_passes: 2
      speed:         900 rpm
      coolant:       flood
    }
  }

  step "B90 Radial Wrench Flats (C0 & C180)" {
    work_plane "Wrench_Flat_C0" (tilt_b: 90deg, rotate_c: 0deg, origin: (23mm, 0mm, -65mm)) {
      pocket {
        tool:      em10
        boundary:  wrench_flat
        z_top:     0mm
        z_bottom:  -3mm
        step_down: 1.5mm
        step_over: 55%
        speed:     4200 rpm
        feed:      750 mm/min
        coolant:   flood
      }
    }
    work_plane "Wrench_Flat_C180" (tilt_b: 90deg, rotate_c: 180deg, origin: (-23mm, 0mm, -65mm)) {
      pocket {
        tool:      em10
        boundary:  wrench_flat
        z_top:     0mm
        z_bottom:  -3mm
        step_down: 1.5mm
        step_over: 55%
        speed:     4200 rpm
        feed:      750 mm/min
        coolant:   flood
      }
    }
  }

  step "B90 Radial Oil Port (C90)" {
    work_plane "Radial_Oil_Port" (tilt_b: 90deg, rotate_c: 90deg, origin: (0mm, 18mm, -36mm)) {
      drill {
        tool:    d6
        at:      [(0mm, 0mm)]
        z_top:   0mm
        depth:   15mm
        peck:    4mm
        speed:   3600 rpm
        feed:    320 mm/min
        coolant: through_spindle
      }
    }
  }

  step "B45 Angled Grease Port (C270)" {
    work_plane "Angled_Grease_Port_45" (tilt_b: 45deg, rotate_c: 270deg, origin: (0mm, -23mm, -56mm)) {
      drill {
        tool:    d5
        at:      [(0mm, 0mm)]
        z_top:   0mm
        depth:   14mm
        peck:    3.5mm
        speed:   4000 rpm
        feed:    280 mm/min
        coolant: through_spindle
      }
    }
  }

  step "B0 Front-Face 4x Bolt Circle" {
    work_plane "Front_Face_BCD" (tilt_b: 0deg, rotate_c: 0deg, origin: (0mm, 0mm, 0mm)) {
      drill {
        tool:    d5
        at:      [(8mm, 0mm), (0mm, 8mm), (-8mm, 0mm), (0mm, -8mm)]
        z_top:   0mm
        depth:   12mm
        peck:    4mm
        speed:   4000 rpm
        feed:    300 mm/min
        coolant: through_spindle
      }
    }
  }

  step "Automated Sub-Spindle Handoff & Part-Off" {
    part_transfer {
      sub_grip_len:  20mm
      sync_rpm:      800 rpm
      part_off_tool: cutoff
      at_z:          -80mm
      speed:         110 m/min
      feed:          0.08 mm/rev
      coolant:       flood
    }
  }

  step "Op 2 Sub-Spindle Back-Face & Rear Bearing Bore" {
    back_face {
      tool:    od_finish
      from_z:  -80mm
      to_z:    -79mm
      doc:     1mm
      speed:   200 m/min
      feed:    0.14 mm/rev
      coolant: flood
    }
    drill {
      tool:    d16
      depth:   18mm
      peck:    5mm
      speed:   1100 rpm
      feed:    0.16 mm/rev
      coolant: through_spindle
    }
    bore_finish {
      tool:    bore14
      profile: rear_bore
      speed:   140 m/min
      feed:    0.12 mm/rev
      coolant: flood
    }
  }
}
