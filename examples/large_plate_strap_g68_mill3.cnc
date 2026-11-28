clearnc v1

program "Large_Plate_Strap_G68" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
  author:   auto_cam
}

params {
  plate_x  = 260mm
  plate_y  = 160mm
  part_h   = 18mm
  wall_alw = 0.25mm
}

assert (part_h - 7mm - 6mm) >= 4mm : "Cross-setup web must stay >= 4mm"

stock {
  form: block
  size: (plate_x, plate_y, part_h)
}

tools {
  tool rough_12   { type: flat_end_mill, dia: 12mm, flutes: 3, flute_len: 26mm, reach: 42mm, center_cutting: true }
  tool finish_8   { type: flat_end_mill, dia: 8mm,  flutes: 3, flute_len: 24mm, reach: 38mm, center_cutting: true }
  tool spot_10    { type: spot_drill,    dia: 10mm, angle: 90deg, reach: 30mm }
  tool drill_68   { type: twist_drill,   dia: 6.8mm, max_depth: 35mm }
  tool tap_m8     { type: rigid_tap,     spec: "M8x1.25", lead_threads: 2.5, max_depth: 20mm }
  tool chamfer_10 { type: chamfer_mill,  dia: 10mm, angle: 90deg, tip_rad: 0.2mm, reach: 25mm }
  tool probe_3d   { type: touch_probe,   tip_dia: 6mm, reach: 60mm }
}

contour center_bore {
  circle center: (0mm, 0mm), dia: 40mm
}

contour left_relief {
  rect center: (-58mm, 0mm), size: (56mm, 92mm), corner_rad: 8mm
}

contour right_relief {
  rect center: (58mm, 0mm), size: (56mm, 92mm), corner_rad: 8mm
}

contour housing_seat {
  circle center: (0mm, 0mm), dia: 64mm
}

contour rear_actuator {
  rect center: (0mm, 58mm), size: (68mm, 20mm), corner_rad: 4mm
}

contour front_actuator {
  rect center: (0mm, -58mm), size: (68mm, 20mm), corner_rad: 4mm
}

macro m8_base_hole(locations) {
  spot_drill {
    tool:    spot_10
    at:      locations
    z_top:   0mm
    depth:   4.2mm
    speed:   4500 rpm
    feed:    350 mm/min
    coolant: flood
  }

  drill {
    tool:    drill_68
    at:      locations
    z_top:   0mm
    depth:   16mm
    peck:    5mm
    speed:   4200 rpm
    feed:    420 mm/min
    coolant: flood
  }

  tap {
    tool:    tap_m8
    at:      locations
    z_top:   0mm
    depth:   11mm
    speed:   650 rpm
    coolant: flood
  }
}

setup "Op 1 - Oversized Plate on Table Strap Clamps" (axis: +Z) {
  workholding {
    type: strap_clamps
    keep_out: [
      clamp(name: "left_strap",  center: (-118mm, 0mm), size: (28mm, 44mm), z_top: 16mm),
      clamp(name: "right_strap", center: (118mm, 0mm),  size: (28mm, 44mm), z_top: 16mm)
    ]
  }

  datum {
    work_offset: "G54"
    x_zero:      stock_center
    y_zero:      stock_center
    z_zero:      stock_top
  }

  safety {
    retract_z:     35mm
    clearance_z:   2mm
    cut_direction: climb
  }

  step "Rough & finish central Ø40mm datum through-bore" {
    pocket {
      tool:       rough_12
      boundary:   center_bore
      z_top:      0mm
      z_bottom:   -(part_h + 1.0mm)
      step_down:  4.0mm
      step_over:  45%
      entry:      helix(dia: 10mm, ramp: 3deg)
      leave_wall: wall_alw
      speed:      8000 rpm
      feed:       1600 mm/min
      coolant:    flood
    }

    profile_inside {
      tool:      finish_8
      contour:   center_bore
      datum_tag: "D_CENTER_BORE"
      z_top:     0mm
      z_bottom:  -(part_h + 1.0mm)
      step_down: 9.5mm
      lead_in:   arc(rad: 3mm)
      speed:     9500 rpm
      feed:      1200 mm/min
      coolant:   flood
    }
  }

  step "Skim precision rear reference wall for Op 2 angular pickup" {
    profile_outside {
      tool:      finish_8
      path:      line from (-90mm, 80mm) to (90mm, 80mm)
      datum_tag: "D_REAR_WALL"
      z_top:     0mm
      z_bottom:  -part_h
      step_down: 6.0mm
      speed:     9000 rpm
      feed:      1300 mm/min
      coolant:   flood
    }
  }

  step "Mill symmetric weight-relief pockets clear of strap clamps" {
    pocket {
      tool:      rough_12
      boundary:  left_relief
      z_top:     0mm
      z_bottom:  -7mm
      step_down: 3.5mm
      step_over: 45%
      entry:     helix(dia: 10mm, ramp: 3deg)
      speed:     8000 rpm
      feed:      1800 mm/min
      coolant:   flood
    }

    pocket {
      tool:      rough_12
      boundary:  right_relief
      z_top:     0mm
      z_bottom:  -7mm
      step_down: 3.5mm
      step_over: 45%
      entry:     helix(dia: 10mm, ramp: 3deg)
      speed:     8000 rpm
      feed:      1800 mm/min
      coolant:   flood
    }
  }

  step "Drill & tap 4 corner M8 mounting holes" {
    apply mirror_x, mirror_y {
      m8_base_hole(locations: [(88mm, 56mm)])
    }
  }

  step "Break Op 1 center bore edge" {
    edge_break {
      tool:    chamfer_10
      contour: center_bore
      side:    inside
      z_face:  0mm
      size:    0.6mm
      speed:   8000 rpm
      feed:    1200 mm/min
      coolant: flood
    }
  }
}

setup "Op 2 - Flipped on Strap Clamps (Manual Tram OR Probe + G68)" (axis: -Z) {
  workholding {
    type:       strap_clamps
    from_setup: 1
    flip:       "180deg_about_x"
    keep_out: [
      clamp(name: "left_strap",  center: (-118mm, 0mm), size: (28mm, 44mm), z_top: 16mm),
      clamp(name: "right_strap", center: (118mm, 0mm),  size: (28mm, 44mm), z_top: 16mm)
    ]
  }

  datum {
    work_offset:    "G55"
    xy_from_datum:  "D_CENTER_BORE"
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

  step "Locate G55 bore center & angular alignment (Manual Tram / Probe G68)" {
    locate_datum {
      work_offset:   "G55"
      xy:            bore(datum: "D_CENTER_BORE", dia: 40mm, tol: 0.05mm)
      rotation:      edge_two_point(datum: "D_REAR_WALL", span: 160mm)
      z:             surface(at: (45mm, 45mm), expected_z: 0mm, tol: 0.3mm)
      probe_tool:    probe_3d
      manual_method: dial_indicator_bore_and_edge_tram
      manual_note:   "Dial-indicate Ø40mm bore -> G55 X0 Y0; tram Op 1 rear wall parallel to X within 0.01mm over 160mm; touch top -> G55 Z0"
    }
  }

  step "Mill coaxial Ø64mm precision bearing housing counterbore" {
    pocket {
      tool:       rough_12
      boundary:   housing_seat
      z_top:      0mm
      z_bottom:   -6mm
      step_down:  3.0mm
      step_over:  45%
      entry:      helix(dia: 10mm, ramp: 3deg)
      leave_wall: wall_alw
      speed:      8000 rpm
      feed:       1600 mm/min
      coolant:    flood
    }

    profile_inside {
      tool:      finish_8
      contour:   housing_seat
      z_top:     0mm
      z_bottom:  -6mm
      step_down: 6.0mm
      lead_in:   arc(rad: 3mm)
      speed:     9500 rpm
      feed:      1200 mm/min
      coolant:   flood
    }
  }

  step "Mill symmetric actuator mounting pockets clear of Op 1 reliefs" {
    pocket {
      tool:      finish_8
      boundary:  rear_actuator
      z_top:     0mm
      z_bottom:  -6mm
      step_down: 3.0mm
      step_over: 45%
      entry:     helix(dia: 6mm, ramp: 3deg)
      speed:     9500 rpm
      feed:      1300 mm/min
      coolant:   flood
    }

    pocket {
      tool:      finish_8
      boundary:  front_actuator
      z_top:     0mm
      z_bottom:  -6mm
      step_down: 3.0mm
      step_over: 45%
      entry:     helix(dia: 6mm, ramp: 3deg)
      speed:     9500 rpm
      feed:      1300 mm/min
      coolant:   flood
    }
  }

  step "Break Op 2 bearing housing edge" {
    edge_break {
      tool:    chamfer_10
      contour: housing_seat
      side:    inside
      z_face:  0mm
      size:    0.6mm
      speed:   8000 rpm
      feed:    1200 mm/min
      coolant: flood
    }
  }
}
