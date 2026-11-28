clearnc v1

program "Sensor_Bracket_VMC" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
  author:   auto_cam
}

params {
  part_x         = 140mm
  part_y         = 90mm
  part_h         = 22mm
  stock_top_alw  = 1.5mm
  carrier_tab    = 5.0mm
  pocket_depth   = 12mm
  wall_alw       = 0.25mm
  floor_alw      = 0.15mm
}

assert (part_h - pocket_depth) >= 6mm : "Pocket floor thickness must stay >= 6mm"

stock {
  form:   block
  size:   (146mm, 96mm, part_h + stock_top_alw + carrier_tab)
}

tools {
  tool face_50    { type: face_mill,     dia: 50mm, flutes: 5, reach: 40mm, max_step_over: 75% }
  tool rough_12   { type: flat_end_mill, dia: 12mm, flutes: 3, flute_len: 28mm, reach: 45mm, center_cutting: true }
  tool finish_6   { type: flat_end_mill, dia: 6mm,  flutes: 3, flute_len: 24mm, reach: 30mm, center_cutting: true }
  tool spot_10    { type: spot_drill,    dia: 10mm, angle: 90deg, reach: 30mm }
  tool drill_5    { type: twist_drill,   dia: 5.0mm, max_depth: 35mm }
  tool tap_m6     { type: rigid_tap,     spec: "M6x1.0", lead_threads: 2.5, max_depth: 20mm }
  tool chamfer_10 { type: chamfer_mill,  dia: 10mm, angle: 90deg, tip_rad: 0.2mm, reach: 25mm }
}

contour outer_profile {
  rect center: (0mm, 0mm), size: (part_x, part_y), corner_rad: 8mm
}

contour main_pocket {
  rect center: (0mm, 0mm), size: (96mm, 54mm), corner_rad: 4mm
}

contour center_boss {
  circle center: (0mm, 0mm), dia: 26mm
}

macro m6_tapped_hole(locations, depth) {
  spot_drill {
    tool:    spot_10
    at:      locations
    z_top:   0mm
    depth:   3.3mm
    speed:   4500 rpm
    feed:    350 mm/min
    coolant: flood
  }

  drill {
    tool:    drill_5
    at:      locations
    z_top:   0mm
    depth:   depth + 4mm
    peck:    5mm
    speed:   5000 rpm
    feed:    500 mm/min
    coolant: flood
  }

  tap {
    tool:    tap_m6
    at:      locations
    z_top:   0mm
    depth:   depth
    speed:   800 rpm
    coolant: flood
  }
}

setup "Op 1 - Top Side in Vise" (axis: +Z) {
  workholding {
    type:      vise
    grip_z:    carrier_tab
    jaw_top_z: -(part_h + 2.0mm)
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
      speed:     4000 rpm
      feed:      1600 mm/min
      coolant:   flood
    }
  }

  step "Rough central pocket around boss" {
    pocket {
      tool:        rough_12
      boundary:    main_pocket
      islands:     [center_boss]
      z_top:       0mm
      z_bottom:    -pocket_depth
      step_down:   3.0mm
      step_over:   45%
      entry:       helix(dia: 10mm, ramp: 3deg)
      leave_wall:  wall_alw
      leave_floor: floor_alw
      speed:       8000 rpm
      feed:        1800 mm/min
      coolant:     flood
    }
  }

  step "Rest-machine tight R4 pocket corners & finish pocket" {
    rest_pocket {
      tool:       finish_6
      boundary:   main_pocket
      islands:    [center_boss]
      from_tool:  rough_12
      z_top:      0mm
      z_bottom:   -pocket_depth
      step_down:  3.0mm
      leave_wall: wall_alw
      speed:      10000 rpm
      feed:       1200 mm/min
      coolant:    flood
    }

    profile_inside {
      tool:      finish_6
      contour:   main_pocket
      z_top:     0mm
      z_bottom:  -pocket_depth
      step_down: 6.0mm
      lead_in:   arc(rad: 3mm)
      speed:     10000 rpm
      feed:      1100 mm/min
      coolant:   flood
    }

    profile_outside {
      tool:      finish_6
      contour:   center_boss
      z_top:     0mm
      z_bottom:  -pocket_depth
      step_down: 6.0mm
      lead_in:   arc(rad: 3mm)
      speed:     10000 rpm
      feed:      1100 mm/min
      coolant:   flood
    }
  }

  step "Mill outer contour down to carrier tab" {
    profile_outside {
      tool:       rough_12
      contour:    outer_profile
      z_top:      0mm
      z_bottom:   -(part_h + 0.5mm)
      step_down:  4.5mm
      leave_wall: wall_alw
      lead_in:    arc(rad: 6mm)
      speed:      8000 rpm
      feed:       1600 mm/min
      coolant:    flood
    }

    profile_outside {
      tool:      finish_6
      contour:   outer_profile
      z_top:     0mm
      z_bottom:  -(part_h + 0.5mm)
      step_down: 11.5mm
      lead_in:   arc(rad: 4mm)
      speed:     10000 rpm
      feed:      1200 mm/min
      coolant:   flood
    }
  }

  step "Drill & tap symmetric flange holes (mirrored across X and Y)" {
    apply mirror_x, mirror_y {
      m6_tapped_hole(locations: [(58mm, 34mm)], depth: 14mm)
    }
  }

  step "Drill & tap 4-hole bolt circle on central boss" {
    apply bolt_circle(center: (0mm, 0mm), dia: 18mm, count: 4, start_angle: 45deg) {
      m6_tapped_hole(locations: [(0mm, 0mm)], depth: 12mm)
    }
  }

  step "Break sharp outer & pocket edges" {
    edge_break {
      tool:    chamfer_10
      contour: outer_profile
      z_face:  0mm
      size:    0.8mm
      speed:   8000 rpm
      feed:    1200 mm/min
      coolant: flood
    }

    edge_break {
      tool:    chamfer_10
      contour: main_pocket
      side:    inside
      z_face:  0mm
      size:    0.5mm
      speed:   8000 rpm
      feed:    1200 mm/min
      coolant: flood
    }
  }
}

setup "Op 2 - Flip in Soft Jaws to Deck Back Face" (axis: -Z) {
  workholding {
    type:         soft_jaws
    pocket_shape: outer_profile
    pocket_depth: 10mm
  }

  datum {
    x_zero: touch_center(outer_profile)
    y_zero: touch_center(outer_profile)
    z_zero: finished_bottom_face
  }

  safety {
    retract_z:     30mm
    clearance_z:   2mm
    cut_direction: climb
  }

  step "Face off 5mm carrier tab to final part height" {
    face_mill {
      tool:      face_50
      from_z:    carrier_tab
      to_z:      0mm
      step_down: 1.7mm
      step_over: 65%
      speed:     4000 rpm
      feed:      1600 mm/min
      coolant:   flood
    }
  }

  step "Break bottom outer edge" {
    edge_break {
      tool:    chamfer_10
      contour: outer_profile
      z_face:  0mm
      size:    0.8mm
      speed:   8000 rpm
      feed:    1200 mm/min
      coolant: flood
    }
  }
}
