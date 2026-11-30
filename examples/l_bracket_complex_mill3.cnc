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

// Lower-arm rectangular pocket with tight-clearance offset mounting boss
contour lower_pocket {
  rect center: (0mm, -22mm), size: (116mm, 34mm), corner_rad: 4mm
}

// Ø20 boss placed just 4mm from the right wall of lower_pocket (wall at X=+58, boss right edge at X=+54)
contour tight_boss {
  circle center: (44mm, -22mm), dia: 20mm
}

// Upper-arm 48-degree acute triangular weight-relief pocket
contour acute_relief {
  polygon points: [
    (-56mm, 14mm),
    ( -4mm, 14mm),
    (-30mm, 42mm)
  ]
}

// Concave L-shaped internal step shelf contour (verified with inside profile + rest cleanup)
contour l_step_shelf {
  polygon points: [
    (-60mm, -42mm),
    (  2mm, -42mm),
    (  2mm,   0mm),
    (-26mm,   0mm),
    (-26mm,  38mm),
    (-60mm,  38mm)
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

  step "Rough L-shaped outer profile (concave reflex corner)" {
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
  }

  step "Finish L-shaped outer profile" {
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

  step "Rough lower pocket around tight-clearance boss (4mm wall gap)" {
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
  }

  step "Finish tight-clearance boss OD & pocket wall" {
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

  step "Rough & finish acute triangular weight-relief pocket" {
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

  step "Finish concave L-shelf contour & corner rest cleanup" {
    profile_inside {
      tool:      rough_10
      contour:   l_step_shelf
      z_top:     0mm
      z_bottom:  -2.5mm
      step_down: 2.5mm
      lead_in:   arc(rad: 2.5mm)
      lead_out:  arc(rad: 2.5mm)
      speed:     8000 rpm
      feed:      1400 mm/min
      coolant:   flood
    }

    rest_pocket {
      tool:             finish_6
      boundary:         l_step_shelf
      previous_tool:    rough_10
      z_top:            0mm
      z_bottom:         -2.5mm
      step_down:        2.5mm
      speed:            9500 rpm
      feed:             1200 mm/min
      coolant:          flood
    }
  }

  step "Drill & tap 4x M6 mounting holes" {
    spot_drill {
      tool:    spot_10
      at:      [(-52mm, -22mm), (44mm, -22mm), (-56mm, 40mm), (-2mm, 40mm)]
      z_top:   0mm
      depth:   3.2mm
      speed:   4500 rpm
      feed:    350 mm/min
      coolant: flood
    }

    drill {
      tool:    drill_5
      at:      [(-52mm, -22mm), (44mm, -22mm), (-56mm, 40mm), (-2mm, 40mm)]
      z_top:   0mm
      depth:   14mm
      peck:    4.5mm
      speed:   5000 rpm
      feed:    500 mm/min
      coolant: flood
    }

    tap {
      tool:    tap_m6
      at:      [(-52mm, -22mm), (44mm, -22mm), (-56mm, 40mm), (-2mm, 40mm)]
      z_top:   0mm
      depth:   10mm
      speed:   800 rpm
      coolant: flood
    }
  }
}
