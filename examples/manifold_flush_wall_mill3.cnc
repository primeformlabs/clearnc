clearnc v1

program "Manifold_Block_FlushWall" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
  author:   auto_cam
}

params {
  part_x     = 120mm
  part_y     = 70mm
  part_h     = 24mm
  top_alw    = 1.5mm
  bottom_alw = 1.5mm
  wall_alw   = 0.2mm
  floor_alw  = 0.15mm
}

assert (part_h - 10mm - 6mm) >= 6mm : "Minimum internal manifold web must stay >= 6mm"

stock {
  form: block
  size: (part_x, part_y, top_alw + part_h + bottom_alw)
}

tools {
  tool face_50    { type: face_mill,     dia: 50mm, flutes: 5, reach: 40mm, max_step_over: 75% }
  tool finish_8   { type: flat_end_mill, dia: 8mm,  flutes: 3, flute_len: 30mm, reach: 42mm, center_cutting: true }
  tool finish_6   { type: flat_end_mill, dia: 6mm,  flutes: 3, flute_len: 28mm, reach: 38mm, center_cutting: true }
  tool spot_10    { type: spot_drill,    dia: 10mm, angle: 90deg, reach: 30mm }
  tool drill_5    { type: twist_drill,   dia: 5.0mm, max_depth: 35mm }
  tool tap_m6     { type: rigid_tap,     spec: "M6x1.0", lead_threads: 2.5, max_depth: 20mm }
  tool chamfer_10 { type: chamfer_mill,  dia: 10mm, angle: 90deg, tip_rad: 0.2mm, reach: 25mm }
  tool probe_3d   { type: touch_probe,   tip_dia: 6mm, reach: 60mm }
}

contour main_port {
  circle center: (0mm, 0mm), dia: 24mm
}

contour left_gallery {
  circle center: (-36mm, 0mm), dia: 20mm
}

contour right_gallery {
  circle center: (36mm, 0mm), dia: 20mm
}

contour port_counterbore {
  circle center: (0mm, 0mm), dia: 36mm
}

contour left_chamber {
  rect center: (-36mm, 0mm), size: (22mm, 32mm), corner_rad: 4mm
}

contour right_chamber {
  rect center: (36mm, 0mm), size: (22mm, 32mm), corner_rad: 4mm
}

macro m6_port_hole(locations, depth) {
  spot_drill {
    tool:    spot_10
    at:      locations
    z_top:   0mm
    depth:   3.2mm
    speed:   4500 rpm
    feed:    350 mm/min
    coolant: flood
  }

  drill {
    tool:    drill_5
    at:      locations
    z_top:   0mm
    depth:   depth + 4mm
    peck:    4mm
    speed:   5000 rpm
    feed:    480 mm/min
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

setup "Op 1 - End Toe Clamps: Full-Height Y Walls & Main Ports" (axis: +Z) {
  workholding {
    type: toe_clamps
    keep_out: [
      clamp(name: "left_toe",  center: (-66mm, 0mm), size: (12mm, 32mm), z_top: -4mm),
      clamp(name: "right_toe", center: (66mm, 0mm),  size: (12mm, 32mm), z_top: -4mm)
    ]
  }

  datum {
    work_offset: "G54"
    x_zero:      stock_center
    y_zero:      stock_center
    z_zero:      finished_top_face
  }

  safety {
    retract_z:     30mm
    clearance_z:   2mm
    cut_direction: climb
  }

  step "Face top surface cleanly above low-profile toe clamps" {
    face_mill {
      tool:      face_50
      from_z:    top_alw
      to_z:      0mm
      step_down: 1.5mm
      step_over: 65%
      speed:     4000 rpm
      feed:      1600 mm/min
      coolant:   flood
    }
  }

  step "Finish front & rear Y-walls full depth (zero carrier tab)" {
    profile_outside {
      tool:      finish_8
      path:      line from (-58mm, 35mm) to (58mm, 35mm)
      datum_tag: "D_REAR_WALL"
      z_top:     0mm
      z_bottom:  -(part_h + bottom_alw)
      step_down: 6.5mm
      speed:     9000 rpm
      feed:      1300 mm/min
      coolant:   flood
    }

    profile_outside {
      tool:      finish_8
      path:      line from (58mm, -35mm) to (-58mm, -35mm)
      z_top:     0mm
      z_bottom:  -(part_h + bottom_alw)
      step_down: 6.5mm
      speed:     9000 rpm
      feed:      1300 mm/min
      coolant:   flood
    }
  }

  step "Rough & finish central Ø24mm through-port datum bore" {
    pocket {
      tool:       finish_8
      boundary:   main_port
      z_top:      0mm
      z_bottom:   -(part_h + bottom_alw + 0.5mm)
      step_down:  4.0mm
      step_over:  45%
      entry:      helix(dia: 8mm, ramp: 3deg)
      leave_wall: wall_alw
      speed:      9000 rpm
      feed:       1350 mm/min
      coolant:    flood
    }

    profile_inside {
      tool:      finish_6
      contour:   main_port
      datum_tag: "D_MAIN_PORT"
      z_top:     0mm
      z_bottom:  -(part_h + bottom_alw + 0.5mm)
      step_down: 8.5mm
      lead_in:   arc(rad: 3mm)
      speed:     10000 rpm
      feed:      1100 mm/min
      coolant:   flood
    }
  }

  step "Mill symmetric side valve galleries (10mm deep)" {
    pocket {
      tool:        finish_8
      boundary:    left_gallery
      z_top:       0mm
      z_bottom:    -10mm
      step_down:   5.0mm
      step_over:   45%
      entry:       helix(dia: 6mm, ramp: 3deg)
      leave_wall:  0mm
      leave_floor: 0mm
      speed:       9000 rpm
      feed:        1300 mm/min
      coolant:     flood
    }

    pocket {
      tool:        finish_8
      boundary:    right_gallery
      z_top:       0mm
      z_bottom:    -10mm
      step_down:   5.0mm
      step_over:   45%
      entry:       helix(dia: 6mm, ramp: 3deg)
      leave_wall:  0mm
      leave_floor: 0mm
      speed:       9000 rpm
      feed:        1300 mm/min
      coolant:     flood
    }
  }

  step "Drill & tap 4 corner M6 manifold flange bolts" {
    apply mirror_x, mirror_y {
      m6_port_hole(locations: [(46mm, 24mm)], depth: 10mm)
    }
  }

  step "Break Op 1 main port edge" {
    edge_break {
      tool:    chamfer_10
      contour: main_port
      side:    inside
      z_face:  0mm
      size:    0.6mm
      speed:   8000 rpm
      feed:    1200 mm/min
      coolant: flood
    }
  }
}

setup "Op 2 - Direct Hard Vise Grip on Flush Y-Walls (Zero Re-Clamp)" (axis: -Z) {
  workholding {
    type:            vise
    from_setup:      1
    flip:            "180deg_about_x"
    parallels_top_z: -part_h
    jaw_top_z:       -10mm
  }

  datum {
    work_offset:    "G55"
    xy_from_datum:  "D_MAIN_PORT"
    part_thickness: part_h
    x_zero:         datum_bore
    y_zero:         datum_bore
    z_zero:         finished_bottom_face
  }

  safety {
    retract_z:     30mm
    clearance_z:   2mm
    cut_direction: climb
  }

  step "Locate G55 directly on flush Op 1 Y-walls & Ø24mm bore" {
    locate_datum {
      work_offset:   "G55"
      xy:            bore(datum: "D_MAIN_PORT", dia: 24mm, tol: 0.05mm)
      rotation:      fixed_jaw(datum: "D_REAR_WALL")
      z:             parallels_plus_height(height: part_h)
      probe_tool:    probe_3d
      manual_method: dial_indicator_bore_and_parallels_z
      manual_note:   "Clamp flush Op 1 rear wall on fixed jaw, dial-indicate Ø24mm port -> G55 X0 Y0; parallels + 24.0mm -> G55 Z0"
    }
  }

  step "Face off 1.5mm bottom stock to exact 24.0mm height" {
    face_mill {
      tool:      face_50
      from_z:    bottom_alw
      to_z:      0mm
      step_down: 1.5mm
      step_over: 65%
      speed:     4000 rpm
      feed:      1600 mm/min
      coolant:   flood
    }
  }

  step "Mill coaxial Ø36mm port seal counterbore & side chambers" {
    pocket {
      tool:      finish_8
      boundary:  port_counterbore
      z_top:     0mm
      z_bottom:  -6mm
      step_down: 3.0mm
      step_over: 45%
      entry:     helix(dia: 8mm, ramp: 3deg)
      speed:     9000 rpm
      feed:      1350 mm/min
      coolant:   flood
    }

    pocket {
      tool:      finish_6
      boundary:  left_chamber
      z_top:     0mm
      z_bottom:  -6mm
      step_down: 3.0mm
      step_over: 45%
      entry:     helix(dia: 6mm, ramp: 3deg)
      speed:     10000 rpm
      feed:      1200 mm/min
      coolant:   flood
    }

    pocket {
      tool:      finish_6
      boundary:  right_chamber
      z_top:     0mm
      z_bottom:  -6mm
      step_down: 3.0mm
      step_over: 45%
      entry:     helix(dia: 6mm, ramp: 3deg)
      speed:     10000 rpm
      feed:      1200 mm/min
      coolant:   flood
    }
  }

  step "Break Op 2 counterbore & chamber edges" {
    edge_break {
      tool:    chamfer_10
      contour: port_counterbore
      side:    inside
      z_face:  0mm
      size:    0.5mm
      speed:   8000 rpm
      feed:    1200 mm/min
      coolant: flood
    }
  }
}
