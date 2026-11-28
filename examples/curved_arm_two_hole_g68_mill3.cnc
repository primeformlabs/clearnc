clearnc v1

program "Curved_Arm_TwoHole_G68" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
  author:   auto_cam
}

params {
  arm_x    = 160mm
  arm_y    = 56mm
  part_h   = 18mm
  top_alw  = 1.5mm
  wall_alw = 0.2mm
}

assert (part_h - 6mm - 5mm) >= 4mm : "Cross-setup web must stay >= 4mm"

stock {
  form: block
  size: (arm_x + 6mm, arm_y + 6mm, top_alw + part_h)
}

tools {
  tool face_50    { type: face_mill,     dia: 50mm, flutes: 5, reach: 35mm }
  tool rough_10   { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 26mm, reach: 42mm, center_cutting: true }
  tool finish_6   { type: flat_end_mill, dia: 6mm,  flutes: 3, flute_len: 24mm, reach: 36mm, center_cutting: true }
  tool chamfer_10 { type: chamfer_mill,  dia: 10mm, angle: 90deg, tip_rad: 0.2mm, reach: 25mm }
  tool probe_3d   { type: touch_probe,   tip_dia: 6mm, reach: 60mm }
}

contour outer_arm {
  rect center: (0mm, 0mm), size: (arm_x, arm_y), corner_rad: 28mm
}

contour hole_a {
  circle center: (-48mm, 0mm), dia: 16mm
}

contour hole_b {
  circle center: (48mm, 0mm), dia: 16mm
}

contour center_pocket {
  rect center: (0mm, 0mm), size: (64mm, 24mm), corner_rad: 12mm
}

contour cbore_a {
  circle center: (-48mm, 0mm), dia: 26mm
}

contour cbore_b {
  circle center: (48mm, 0mm), dia: 26mm
}

setup "Op 1 - Curved Arm Profile & Two Datum Through-Holes" (axis: +Z) {
  workholding {
    type:            vise
    parallels_top_z: -part_h
    jaw_top_z:       -(part_h + 1.0mm)
  }

  datum {
    work_offset: "G54"
    x_zero:      stock_center
    y_zero:      stock_center
    z_zero:      part_top
  }

  safety {
    retract_z:     35mm
    clearance_z:   2mm
    cut_direction: climb
  }

  step "Face top datum surface" {
    face_mill {
      tool:      face_50
      from_z:    top_alw
      to_z:      0mm
      step_down: 1.5mm
      step_over: 65%
      speed:     4500 rpm
      feed:      1500 mm/min
      coolant:   flood
    }
  }

  step "Rough & finish curved outer arm profile" {
    profile_outside {
      tool:       rough_10
      contour:    outer_arm
      z_top:      0mm
      z_bottom:   -part_h
      step_down:  4.5mm
      leave_wall: wall_alw
      lead_in:    arc(rad: 4mm)
      speed:      8500 rpm
      feed:       1600 mm/min
      coolant:    flood
    }

    profile_outside {
      tool:      finish_6
      contour:   outer_arm
      z_top:     0mm
      z_bottom:  -part_h
      step_down: 9.0mm
      lead_in:   arc(rad: 3mm)
      speed:     10500 rpm
      feed:      1200 mm/min
      coolant:   flood
    }
  }

  step "Interpolate two Ø16mm datum through-holes (96mm span)" {
    pocket {
      tool:       finish_6
      boundary:   hole_a
      z_top:      0mm
      z_bottom:   -(part_h + 1.0mm)
      step_down:  4.75mm
      step_over:  45%
      entry:      helix(dia: 5mm, ramp: 3deg)
      leave_wall: wall_alw
      speed:      10000 rpm
      feed:       1100 mm/min
      coolant:    flood
    }

    profile_inside {
      tool:      finish_6
      contour:   hole_a
      datum_tag: "D_HOLE_A"
      z_top:     0mm
      z_bottom:  -(part_h + 1.0mm)
      step_down: 9.5mm
      lead_in:   arc(rad: 2mm)
      speed:     10500 rpm
      feed:      1000 mm/min
      coolant:   flood
    }

    pocket {
      tool:       finish_6
      boundary:   hole_b
      z_top:      0mm
      z_bottom:   -(part_h + 1.0mm)
      step_down:  4.75mm
      step_over:  45%
      entry:      helix(dia: 5mm, ramp: 3deg)
      leave_wall: wall_alw
      speed:      10000 rpm
      feed:       1100 mm/min
      coolant:    flood
    }

    profile_inside {
      tool:      finish_6
      contour:   hole_b
      datum_tag: "D_HOLE_B"
      z_top:     0mm
      z_bottom:  -(part_h + 1.0mm)
      step_down: 9.5mm
      lead_in:   arc(rad: 2mm)
      speed:     10500 rpm
      feed:      1000 mm/min
      coolant:   flood
    }
  }

  step "Mill central weight-relief pocket" {
    pocket {
      tool:       rough_10
      boundary:   center_pocket
      z_top:      0mm
      z_bottom:   -6mm
      step_down:  3.0mm
      step_over:  45%
      entry:      helix(dia: 8mm, ramp: 3deg)
      leave_wall: wall_alw
      speed:      8500 rpm
      feed:       1500 mm/min
      coolant:    flood
    }

    profile_inside {
      tool:      finish_6
      contour:   center_pocket
      z_top:     0mm
      z_bottom:  -6mm
      step_down: 6.0mm
      lead_in:   arc(rad: 2.5mm)
      speed:     10500 rpm
      feed:      1100 mm/min
      coolant:   flood
    }
  }

  step "Break Op 1 top edges" {
    edge_break {
      tool:    chamfer_10
      contour: outer_arm
      side:    outside
      z_face:  0mm
      size:    0.6mm
      speed:   8000 rpm
      feed:    1200 mm/min
      coolant: flood
    }

    edge_break {
      tool:    chamfer_10
      contour: hole_a
      side:    inside
      z_face:  0mm
      size:    0.5mm
      speed:   8000 rpm
      feed:    1000 mm/min
      coolant: flood
    }

    edge_break {
      tool:    chamfer_10
      contour: hole_b
      side:    inside
      z_face:  0mm
      size:    0.5mm
      speed:   8000 rpm
      feed:    1000 mm/min
      coolant: flood
    }

    edge_break {
      tool:    chamfer_10
      contour: center_pocket
      side:    inside
      z_face:  0mm
      size:    0.5mm
      speed:   8000 rpm
      feed:    1100 mm/min
      coolant: flood
    }
  }
}

setup "Op 2 - Freehand Strap Clamps (Operator Seed + Two-Hole G68)" (axis: -Z) {
  workholding {
    type:       strap_clamps
    from_setup: 1
    flip:       "180deg_about_x"
    keep_out: [
      clamp(name: "front_strap", center: (0mm, -22mm), size: (24mm, 14mm), z_top: 12mm),
      clamp(name: "rear_strap",  center: (0mm, 22mm),  size: (24mm, 14mm), z_top: 12mm)
    ]
  }

  datum {
    work_offset:    "G55"
    xy_from_datum:  "D_HOLE_A"
    part_thickness: part_h
    x_zero:         datum_bore
    y_zero:         datum_bore
    z_zero:         stock_top
  }

  safety {
    retract_z:     35mm
    clearance_z:   2mm
    cut_direction: climb
  }

  step "Locate G55 via two-hole midpoint & G68 angle (Seed over Hole A)" {
    locate_datum {
      work_offset:   "G55"
      seed:          operator_seed(feature: "D_HOLE_A", note: "Jog ruby probe stylus roughly over Hole A (-48, 0) within +-2mm then press Cycle Start")
      xy:            two_holes(datum_a: "D_HOLE_A", datum_b: "D_HOLE_B", origin: midpoint, dia_a: 16mm, dia_b: 16mm, tol: 0.05mm)
      rotation:      two_bores(datum_a: "D_HOLE_A", datum_b: "D_HOLE_B")
      z:             surface(at: (0mm, 0mm), expected_z: 0mm, tol: 0.3mm)
      probe_tool:    probe_3d
      manual_method: dial_indicator_two_holes
      manual_note:   "Indicate Hole A (-48, 0) and Hole B (+48, 0) to set G55 midpoint origin & angular alignment, then touch top Z0"
    }
  }

  step "Mill coaxial Ø26mm precision bearing counterbores" {
    pocket {
      tool:       finish_6
      boundary:   cbore_a
      z_top:      0mm
      z_bottom:   -5mm
      step_down:  2.5mm
      step_over:  45%
      entry:      helix(dia: 5mm, ramp: 3deg)
      leave_wall: wall_alw
      speed:      10000 rpm
      feed:       1200 mm/min
      coolant:    flood
    }

    profile_inside {
      tool:      finish_6
      contour:   cbore_a
      z_top:     0mm
      z_bottom:  -5mm
      step_down: 5.0mm
      lead_in:   arc(rad: 2.5mm)
      speed:     10500 rpm
      feed:      1050 mm/min
      coolant:   flood
    }

    pocket {
      tool:       finish_6
      boundary:   cbore_b
      z_top:      0mm
      z_bottom:   -5mm
      step_down:  2.5mm
      step_over:  45%
      entry:      helix(dia: 5mm, ramp: 3deg)
      leave_wall: wall_alw
      speed:      10000 rpm
      feed:       1200 mm/min
      coolant:    flood
    }

    profile_inside {
      tool:      finish_6
      contour:   cbore_b
      z_top:     0mm
      z_bottom:  -5mm
      step_down: 5.0mm
      lead_in:   arc(rad: 2.5mm)
      speed:     10500 rpm
      feed:      1050 mm/min
      coolant:   flood
    }
  }

  step "Break Op 2 bearing counterbore edges" {
    edge_break {
      tool:    chamfer_10
      contour: cbore_a
      side:    inside
      z_face:  0mm
      size:    0.5mm
      speed:   8000 rpm
      feed:    1000 mm/min
      coolant: flood
    }

    edge_break {
      tool:    chamfer_10
      contour: cbore_b
      side:    inside
      z_face:  0mm
      size:    0.5mm
      speed:   8000 rpm
      feed:    1000 mm/min
      coolant: flood
    }
  }
}
