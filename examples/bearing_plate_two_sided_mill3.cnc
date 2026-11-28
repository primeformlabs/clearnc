clearnc v1

program "Bearing_Mount_Plate_DeckReseat" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
  author:   auto_cam
}

params {
  part_x     = 150mm
  part_y     = 100mm
  part_h     = 20mm
  top_alw    = 1.5mm
  bottom_alw = 4.5mm
  wall_alw   = 0.25mm
  floor_alw  = 0.15mm
}

assert (part_h - 8mm - 3mm) >= 6mm : "Minimum cross-setup web thickness must stay >= 6mm"

stock {
  form: block
  size: (156mm, 106mm, top_alw + part_h + bottom_alw)
}

tools {
  tool face_50    { type: face_mill,     dia: 50mm, flutes: 5, reach: 40mm, max_step_over: 75% }
  tool rough_12   { type: flat_end_mill, dia: 12mm, flutes: 3, flute_len: 28mm, reach: 45mm, center_cutting: true }
  tool finish_6   { type: flat_end_mill, dia: 6mm,  flutes: 3, flute_len: 28mm, reach: 38mm, center_cutting: true }
  tool finish_3   { type: flat_end_mill, dia: 3mm,  flutes: 3, flute_len: 10mm, reach: 20mm, center_cutting: true }
  tool spot_10    { type: spot_drill,    dia: 10mm, angle: 90deg, reach: 30mm }
  tool drill_68   { type: twist_drill,   dia: 6.8mm, max_depth: 40mm }
  tool tap_m8     { type: rigid_tap,     spec: "M8x1.25", lead_threads: 2.5, max_depth: 25mm }
  tool chamfer_10 { type: chamfer_mill,  dia: 10mm, angle: 90deg, tip_rad: 0.2mm, reach: 25mm }
  tool probe_3d   { type: touch_probe,   tip_dia: 6mm, reach: 60mm }
}

contour outer_profile {
  rect center: (0mm, 0mm), size: (part_x, part_y), corner_rad: 8mm
}

contour center_bore {
  circle center: (0mm, 0mm), dia: 32mm
}

contour left_relief {
  rect center: (-50mm, 0mm), size: (28mm, 54mm), corner_rad: 5mm
}

contour right_relief {
  rect center: (50mm, 0mm), size: (28mm, 54mm), corner_rad: 5mm
}

contour bearing_seat {
  circle center: (0mm, 0mm), dia: 48mm
}

contour oring_outer {
  circle center: (0mm, 0mm), dia: 60mm
}

contour oring_inner {
  circle center: (0mm, 0mm), dia: 52mm
}

macro m8_tapped_hole(locations, drill_depth, tap_depth) {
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
    depth:   drill_depth
    peck:    5mm
    speed:   4200 rpm
    feed:    420 mm/min
    coolant: flood
  }

  tap {
    tool:    tap_m8
    at:      locations
    z_top:   0mm
    depth:   tap_depth
    speed:   650 rpm
    coolant: flood
  }
}

setup "Op 1 - Top Face, Datum Bore, Outer Walls & Reliefs" (axis: +Z) {
  workholding {
    type:      vise
    grip_z:    bottom_alw
    jaw_top_z: -(part_h + 2.0mm)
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

  step "Face top surface to Z0" {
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

  step "Rough & finish central Ø32mm datum through-bore" {
    pocket {
      tool:        rough_12
      boundary:    center_bore
      z_top:       0mm
      z_bottom:    -(part_h + bottom_alw + 0.5mm)
      step_down:   3.5mm
      step_over:   45%
      entry:       helix(dia: 10mm, ramp: 3deg)
      leave_wall:  wall_alw
      speed:       8000 rpm
      feed:        1600 mm/min
      coolant:     flood
    }

    profile_inside {
      tool:      finish_6
      contour:   center_bore
      datum_tag: "D_CENTER_BORE"
      z_top:     0mm
      z_bottom:  -(part_h + bottom_alw + 0.5mm)
      step_down: 7.0mm
      lead_in:   arc(rad: 3mm)
      speed:     10000 rpm
      feed:      1100 mm/min
      coolant:   flood
    }
  }

  step "Rough & finish R8 outer perimeter down to carrier tab" {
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
      tool:       finish_6
      contour:    outer_profile
      datum_tag:  "D_OUTER_WALL"
      datum_tags: ["D_REAR_WALL", "D_LEFT_WALL"]
      z_top:      0mm
      z_bottom:   -(part_h + 0.5mm)
      step_down:  10.5mm
      lead_in:    arc(rad: 4mm)
      speed:      10000 rpm
      feed:       1200 mm/min
      coolant:    flood
    }
  }

  step "Mill symmetric weight-relief pockets (8mm deep)" {
    pocket {
      tool:        rough_12
      boundary:    left_relief
      z_top:       0mm
      z_bottom:    -8mm
      step_down:   4.0mm
      step_over:   45%
      entry:       helix(dia: 8mm, ramp: 3deg)
      leave_wall:  wall_alw
      leave_floor: floor_alw
      speed:       8000 rpm
      feed:        1800 mm/min
      coolant:     flood
    }

    pocket {
      tool:        rough_12
      boundary:    right_relief
      z_top:       0mm
      z_bottom:    -8mm
      step_down:   4.0mm
      step_over:   45%
      entry:       helix(dia: 8mm, ramp: 3deg)
      leave_wall:  wall_alw
      leave_floor: floor_alw
      speed:       8000 rpm
      feed:        1800 mm/min
      coolant:     flood
    }

    profile_inside {
      tool:      finish_6
      contour:   left_relief
      z_top:     0mm
      z_bottom:  -8mm
      step_down: 4.0mm
      lead_in:   arc(rad: 3mm)
      speed:     10000 rpm
      feed:      1100 mm/min
      coolant:   flood
    }

    profile_inside {
      tool:      finish_6
      contour:   right_relief
      z_top:     0mm
      z_bottom:  -8mm
      step_down: 4.0mm
      lead_in:   arc(rad: 3mm)
      speed:     10000 rpm
      feed:      1100 mm/min
      coolant:   flood
    }
  }

  step "Drill & tap 4 corner M8 mounting holes" {
    apply mirror_x, mirror_y {
      m8_tapped_hole(locations: [(62mm, 38mm)], drill_depth: 16mm, tap_depth: 11mm)
    }
  }

  step "Break Op 1 outer & bore edges" {
    edge_break {
      tool:    chamfer_10
      contour: outer_profile
      z_face:  0mm
      size:    0.6mm
      speed:   8000 rpm
      feed:    1200 mm/min
      coolant: flood
    }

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

setup "Op 2 - Deck Tab, Re-Seat in Hard Vise & Mill Bearing Seat" (axis: -Z) {
  workholding {
    type:            vise
    from_setup:      1
    flip:            "180deg_about_x"
    parallels_top_z: -part_h
    jaw_top_z:       -10mm
  }

  datum {
    work_offset:    "G55"
    xy_from_datum:  "D_CENTER_BORE"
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

  step "Deck off 4.5mm carrier tab FIRST to expose Op 1 walls" {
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

  step "Re-seat finished Op 1 walls against fixed jaw & vise stop" {
    reclamp {
      action:      reseat_on_finished_walls
      seats:       [seat(feature: "D_REAR_WALL", against: fixed_jaw), seat(feature: "D_LEFT_WALL", against: vise_stop)]
      instruction: "Open vise 1 turn, wipe chips, seat Op 1 finished rear wall against fixed jaw & left wall against vise stop, tighten."
    }
  }

  step "Locate G55 datum on exposed bore, fixed jaw & fresh-faced Z0" {
    locate_datum {
      work_offset:   "G55"
      xy:            bore(datum: "D_CENTER_BORE", dia: 32mm, tol: 0.05mm)
      rotation:      fixed_jaw(datum: "D_REAR_WALL")
      z:             fresh_faced_top(z: 0mm)
      probe_tool:    probe_3d
      manual_method: vise_stop_and_bore_indicator
      manual_note:   "Confirm left wall against vise stop & dial-indicate Ø32mm bore -> G55 X0 Y0; touch fresh-faced top -> G55 Z0"
    }
  }

  step "Rough & finish coaxial Ø48mm bearing seat counterbore" {
    pocket {
      tool:        rough_12
      boundary:    bearing_seat
      z_top:       0mm
      z_bottom:    -7mm
      step_down:   3.5mm
      step_over:   45%
      entry:       helix(dia: 10mm, ramp: 3deg)
      leave_wall:  wall_alw
      leave_floor: floor_alw
      speed:       8000 rpm
      feed:        1600 mm/min
      coolant:     flood
    }

    profile_inside {
      tool:      finish_6
      contour:   bearing_seat
      z_top:     0mm
      z_bottom:  -7mm
      step_down: 7.0mm
      lead_in:   arc(rad: 3mm)
      speed:     10000 rpm
      feed:      1100 mm/min
      coolant:   flood
    }
  }

  step "Mill coaxial Ø60mm / Ø52mm O-ring seal groove" {
    pocket {
      tool:      finish_3
      boundary:  oring_outer
      islands:   [oring_inner]
      z_top:     0mm
      z_bottom:  -3mm
      step_down: 1.5mm
      step_over: 45%
      speed:     12000 rpm
      feed:      750 mm/min
      coolant:   flood
    }
  }

  step "Break bottom outer & bearing seat edges" {
    edge_break {
      tool:    chamfer_10
      contour: outer_profile
      z_face:  0mm
      size:    0.6mm
      speed:   8000 rpm
      feed:    1200 mm/min
      coolant: flood
    }

    edge_break {
      tool:    chamfer_10
      contour: bearing_seat
      side:    inside
      z_face:  0mm
      size:    0.5mm
      speed:   8000 rpm
      feed:    1200 mm/min
      coolant: flood
    }
  }
}
