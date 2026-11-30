clearnc v1

program "L_Bracket_Complex_VMC" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
  author:   clearnc_studio
}

params {
  part_h        = 20mm
  stock_top_alw = 1.5mm
  carrier_tab   = 4.5mm
  pocket_depth  = 10mm
  relief_depth  = 6mm
  wall_alw      = 0.25mm
  floor_alw     = 0.15mm
}

assert (part_h - pocket_depth) >= 8mm : "Minimum structural web thickness must stay >= 8mm"

stock {
  form: block
  size: (146mm, 106mm, part_h + stock_top_alw + carrier_tab)
}

tools {
  tool face_50   { type: face_mill,     dia: 50mm, flutes: 5, reach: 40mm, max_step_over: 75% }
  tool rough_10  { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 26mm, reach: 42mm, center_cutting: true }
  tool finish_6  { type: flat_end_mill, dia: 6mm,  flutes: 3, flute_len: 22mm, reach: 32mm, center_cutting: true }
  tool spot_10   { type: spot_drill,    dia: 10mm, angle: 90deg, reach: 30mm }
  tool drill_5   { type: twist_drill,   dia: 5.0mm, max_depth: 35mm }
  tool tap_m6    { type: rigid_tap,     spec: "M6x1.0", lead_threads: 2.5, max_depth: 20mm }
}

// Concave L-shaped bracket outer contour (reflex inside corner at (8, 4))
contour l_outer {
  polygon points: [
    (-68mm, -48mm),
    ( 68mm, -48mm),
    ( 68mm,   4mm),
    (  8mm,   4mm),
    (  8mm,  48mm),
    (-68mm,  48mm)
  ]
}

// Open-corner roughing pocket to clear the upper-right billet waste completely (no detached slug)
contour upper_right_waste {
  rect center: (47mm, 34mm), size: (72mm, 54mm)
}

// Lower-arm rectangular pocket with tight-clearance offset mounting boss
contour lower_pocket {
  rect center: (20mm, -22mm), size: (76mm, 32mm), corner_rad: 4mm
}

// Ø18 boss with a 7mm gap to top/bottom/right walls: tighter than Ø10 rougher, cleanly finished by Ø6 finisher
contour tight_boss {
  circle center: (42mm, -22mm), dia: 18mm
}

// Left-arm concave L-shaped instrument pocket (exact inset + helical entry, zero overlap)
contour l_pocket {
  polygon points: [
    (-60mm, -38mm),
    (-24mm, -38mm),
    (-24mm, -20mm),
    (-42mm, -20mm),
    (-42mm,   2mm),
    (-60mm,   2mm)
  ]
}

// Upper-arm 48-degree acute triangular weight-relief pocket (zero overlap)
contour acute_relief {
  polygon points: [
    (-56mm, 12mm),
    ( -8mm, 12mm),
    (-32mm, 40mm)
  ]
}

setup "Op 1 - Top Side in Vise" (axis: +Z) {
  workholding {
    type:      vise
    grip_z:    carrier_tab
    jaw_top_z: -(part_h + 1.5mm)
  }

  datum {
    x_zero: stock_center
    y_zero: stock_center
    z_zero: finished_top_face
  }

  safety {
    retract_z:     30mm
    clearance_z:   2mm
    cut_direction: climb
  }

  step "Face top surface to Z0" {
    face_mill {
      tool:      face_50
      from_z:    stock_top_alw
      to_z:      0mm
      step_down: 1.5mm
      step_over: 65%
      speed:     4200 rpm
      feed:      1600 mm/min
      coolant:   flood
    }
  }

  step "Clear upper-right billet waste before L-profiling" {
    pocket {
      tool:        rough_10
      boundary:    upper_right_waste
      z_top:       0mm
      z_bottom:    -part_h
      step_down:   5.0mm
      step_over:   45%
      leave_wall:  0mm
      leave_floor: 0mm
      speed:       7500 rpm
      feed:        1800 mm/min
      coolant:     flood
    }
  }

  step "Rough & finish L-shaped outer profile" {
    profile_outside {
      tool:       rough_10
      contour:    l_outer
      z_top:      0mm
      z_bottom:   -part_h
      step_down:  5.0mm
      leave_wall: wall_alw
      lead_in:    arc(rad: 4mm)
      lead_out:   arc(rad: 4mm)
      speed:      7500 rpm
      feed:       1600 mm/min
      coolant:    flood
    }

    profile_outside {
      tool:      finish_6
      contour:   l_outer
      z_top:     0mm
      z_bottom:  -part_h
      step_down: 10.0mm
      lead_in:   arc(rad: 3mm)
      lead_out:  arc(rad: 3mm)
      speed:     9500 rpm
      feed:      1350 mm/min
      coolant:   flood
    }
  }

  step "Rough & finish lower pocket around tight-clearance boss (7mm gap)" {
    pocket {
      tool:        rough_10
      boundary:    lower_pocket
      islands:     [tight_boss]
      z_top:       0mm
      z_bottom:    -pocket_depth
      step_down:   3.5mm
      step_over:   45%
      leave_wall:  wall_alw
      leave_floor: floor_alw
      entry:       helix(dia: 7mm, pitch: 1.5mm)
      speed:       7800 rpm
      feed:        1700 mm/min
      coolant:     flood
    }

    profile_inside {
      tool:      finish_6
      contour:   lower_pocket
      z_top:     0mm
      z_bottom:  -pocket_depth
      step_down: 5.0mm
      lead_in:   arc(rad: 2mm)
      lead_out:  arc(rad: 2mm)
      speed:     9500 rpm
      feed:      1200 mm/min
      coolant:   flood
    }

    profile_outside {
      tool:      finish_6
      contour:   tight_boss
      z_top:     0mm
      z_bottom:  -pocket_depth
      step_down: 5.0mm
      lead_in:   arc(rad: 2mm)
      lead_out:  arc(rad: 2mm)
      speed:     9500 rpm
      feed:      1200 mm/min
      coolant:   flood
    }
  }

  step "Rough & finish concave L-shaped pocket (exact inset)" {
    pocket {
      tool:        finish_6
      boundary:    l_pocket
      z_top:       0mm
      z_bottom:    -relief_depth
      step_down:   3.0mm
      step_over:   42%
      leave_wall:  0.2mm
      leave_floor: 0.1mm
      entry:       helix(dia: 4mm, pitch: 1.2mm)
      speed:       9000 rpm
      feed:        1300 mm/min
      coolant:     flood
    }

    profile_inside {
      tool:      finish_6
      contour:   l_pocket
      z_top:     0mm
      z_bottom:  -relief_depth
      step_down: 6.0mm
      lead_in:   arc(rad: 2mm)
      lead_out:  arc(rad: 2mm)
      speed:     9500 rpm
      feed:      1150 mm/min
      coolant:   flood
    }
  }

  step "Rough & finish 48-degree acute triangular relief pocket" {
    pocket {
      tool:        finish_6
      boundary:    acute_relief
      z_top:       0mm
      z_bottom:    -relief_depth
      step_down:   3.0mm
      step_over:   42%
      leave_wall:  0.2mm
      leave_floor: 0.1mm
      entry:       ramp(angle: 3deg)
      speed:       9000 rpm
      feed:        1300 mm/min
      coolant:     flood
    }

    profile_inside {
      tool:      finish_6
      contour:   acute_relief
      z_top:     0mm
      z_bottom:  -relief_depth
      step_down: 6.0mm
      lead_in:   arc(rad: 2mm)
      lead_out:  arc(rad: 2mm)
      speed:     9500 rpm
      feed:      1150 mm/min
      coolant:   flood
    }
  }

  step "Drill & tap 4x M6 mounting holes" {
    spot_drill {
      tool:    spot_10
      at:      [(42mm, -22mm), (-56mm, 40mm), (0mm, 40mm), (-32mm, -8mm)]
      z_top:   0mm
      depth:   3.2mm
      speed:   4500 rpm
      feed:    350 mm/min
      coolant: flood
    }

    drill {
      tool:    drill_5
      at:      [(42mm, -22mm), (-56mm, 40mm), (0mm, 40mm), (-32mm, -8mm)]
      z_top:   0mm
      depth:   14mm
      peck:    4.5mm
      speed:   5000 rpm
      feed:    500 mm/min
      coolant: flood
    }

    tap {
      tool:    tap_m6
      at:      [(42mm, -22mm), (-56mm, 40mm), (0mm, 40mm), (-32mm, -8mm)]
      z_top:   0mm
      depth:   10mm
      speed:   800 rpm
      coolant: flood
    }
  }
}
