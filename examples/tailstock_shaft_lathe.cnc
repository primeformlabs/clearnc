// ClearNC v1 — Slender Driven Shaft with Machine-Aware Tailstock & Live-Center Safety
// Demonstrates the full shop-floor turning workflow for high L/D (>3.5) shafts:
// Face -> Center Drill -> Tailstock Engage (auto OEM M-code or manual M00 by machine) ->
// OD Rough & Finish -> Relief/Snap-Ring Grooves -> M20x1.5 Thread -> Tailstock Retract -> Part-Off.

clearnc v1

program "Slender Driven Shaft — Center Drill & Tailstock" {
  flavor:   lathe
  units:    metric
  material: "4140 Alloy Steel" (220 HB)
  author:   engineer
}

machine {
  turret:        rear_slant
  tool_mounting: upright
  headstock:     left
}

params {
  bar_dia        = 40mm
  part_len       = 135mm
  face_allow     = 1.5mm
  finish_dia_alw = 0.5mm
  finish_z_alw   = 0.15mm
}

assert (bar_dia - 36mm) >= 2mm : "Raw bar must leave at least 1mm radial cleanup on 36mm OD"

stock {
  form:      round_bar
  dia:       bar_dia
  stick_out: part_len + face_allow + 15mm
}

tools {
  tool od_rough  { type: od_turn,      insert: "CNMG120408", hand: left, nose_rad: 0.8mm, approach: 95deg }
  tool od_finish { type: od_turn,      insert: "VNMG160404", hand: left, nose_rad: 0.4mm, approach: 93deg }
  tool center_3  { type: center_drill, dia: 3.15mm, body_dia: 8mm, angle: 60deg, max_depth: 12mm }
  tool od_groove { type: od_groove,    width: 3.0mm, max_depth: 10mm }
  tool od_thread { type: od_thread,    form: "ISO_60", pitch_range: 1.0mm..3.0mm }
  tool cutoff    { type: part_off,     width: 3.0mm, max_dia: 50mm }
}

profile slender_shaft (side: od) {
  start dia 10mm, z 0mm
  line  dia 20mm, z 0mm    chamfer 1.5mm
  line  dia 20mm, z -28mm
  line  dia 28mm, z -28mm  fillet rad 1.5mm
  line  dia 28mm, z -88mm  chamfer 1.0mm
  line  dia 36mm, z -88mm
  line  dia 36mm, z -part_len
}

setup "Op 1 - Slender Shaft Between Chuck & Live Center" {
  workholding {
    chuck:      hard_3jaw
    grip_len:   28mm
    jaw_face_z: -(part_len + 12mm)
  }

  datum {
    z_zero: finished_front_face
  }

  safety {
    safe_index:    (dia 160mm, z 60mm)
    clearance_rad: 2mm
    clearance_z:   2mm
    max_spindle:   2800 rpm
    jaw_margin:    3mm
  }

  step "Face raw bar end to Z0" {
    face {
      tool:    od_rough
      from_z:  face_allow
      to_z:    0mm
      doc:     0.75mm
      speed:   180 m/min
      feed:    0.20 mm/rev
      coolant: flood
    }
  }

  step "Center-drill 60-deg live-center seat" {
    center_drill {
      tool:    center_3
      depth:   5.0mm
      speed:   1400 rpm
      feed:    0.08 mm/rev
      coolant: flood
    }
  }

  step "Engage tailstock live center" {
    tailstock {
      action:   engage
      center_z: 8mm
    }
  }

  step "Rough & finish slender shaft OD between centers" {
    turn_rough {
      tool:      od_rough
      profile:   slender_shaft
      doc:       2.0mm
      leave_dia: finish_dia_alw
      leave_z:   finish_z_alw
      speed:     180 m/min
      feed:      0.26 mm/rev
      coolant:   flood
    }

    turn_finish {
      tool:    od_finish
      profile: slender_shaft
      speed:   220 m/min
      feed:    0.12 mm/rev
      coolant: flood
    }
  }

  step "Cut thread relief & bearing snap-ring groove" {
    groove {
      tool:         od_groove
      side:         od
      z_start:      -24mm
      width:        3.0mm
      to_dia:       dia 17.5mm
      peck:         1.5mm
      edge_chamfer: 0.3mm
      speed:        110 m/min
      feed:         0.08 mm/rev
      coolant:      flood
    }

    groove {
      tool:         od_groove
      side:         od
      z_start:      -62mm
      width:        3.0mm
      to_dia:       dia 25.0mm
      peck:         1.5mm
      edge_chamfer: 0.3mm
      speed:        110 m/min
      feed:         0.08 mm/rev
      coolant:      flood
    }
  }

  step "Cut M20x1.5 driven-end thread" {
    thread {
      tool:          od_thread
      side:          od
      spec:          "M20x1.5"
      class:         "6g"
      z_start:       -1.5mm
      z_end:         -24mm
      infeed:        flank_29deg
      first_pass:    0.26mm
      min_pass:      0.06mm
      spring_passes: 2
      speed:         900 rpm
      coolant:       flood
    }
  }

  step "Retract tailstock live center before parting" {
    tailstock {
      action: retract
    }
  }

  step "Part off finished slender shaft" {
    part_off {
      tool:            cutoff
      at_z:            -part_len
      to_dia:          dia 0mm
      back_chamfer:    0.5mm
      slow_feed_below: dia 14mm
      speed:           110 m/min
      feed:            0.08 mm/rev
      coolant:         flood
    }
  }
}
