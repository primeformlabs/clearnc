clearnc v1

program "Curved_Link_DowelPins" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
  author:   auto_cam
}

params {
  link_x     = 140mm
  link_y     = 52mm
  part_h     = 16mm
  top_alw    = 1.5mm
  bottom_alw = 3.5mm
  wall_alw   = 0.25mm
  floor_alw  = 0.15mm
}

assert (part_h - 6mm - 6mm) >= 4mm : "Central I-beam web must stay >= 4mm thick"

stock {
  form: block
  size: (148mm, 60mm, top_alw + part_h + bottom_alw)
}

tools {
  tool face_50    { type: face_mill,     dia: 50mm, flutes: 5, reach: 40mm, max_step_over: 75% }
  tool rough_10   { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 24mm, reach: 38mm, center_cutting: true }
  tool finish_6   { type: flat_end_mill, dia: 6mm,  flutes: 3, flute_len: 22mm, reach: 34mm, center_cutting: true }
  tool spot_10    { type: spot_drill,    dia: 10mm, angle: 90deg, reach: 30mm }
  tool drill_78   { type: twist_drill,   dia: 7.8mm, max_depth: 35mm }
  tool ream_8     { type: reamer,        dia: 8.0mm, max_depth: 30mm }
  tool chamfer_10 { type: chamfer_mill,  dia: 10mm, angle: 90deg, tip_rad: 0.2mm, reach: 25mm }
  tool probe_3d   { type: touch_probe,   tip_dia: 6mm, reach: 60mm }
}

contour outer_link {
  rect center: (0mm, 0mm), size: (link_x, link_y), corner_rad: 26mm
}

contour web_pocket {
  rect center: (0mm, 0mm), size: (52mm, 24mm), corner_rad: 8mm
}

setup "Op 1 - Top Side in Vise: Dowel Holes, Web Pocket & Curved Link" (axis: +Z) {
  workholding {
    type:      vise
    grip_z:    bottom_alw
    jaw_top_z: -(part_h + 1.5mm)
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

  step "Spot, drill & ream two Ø8.0mm H7 through dowel datum holes" {
    spot_drill {
      tool:    spot_10
      at:      [(-44mm, 0mm), (44mm, 0mm)]
      z_top:   0mm
      depth:   4.2mm
      speed:   4500 rpm
      feed:    350 mm/min
      coolant: flood
    }

    drill {
      tool:    drill_78
      at:      [(-44mm, 0mm), (44mm, 0mm)]
      z_top:   0mm
      depth:   part_h + bottom_alw + 1.0mm
      peck:    5mm
      speed:   3800 rpm
      feed:    380 mm/min
      coolant: flood
    }

    ream {
      tool:      ream_8
      at:        [(-44mm, 0mm)]
      datum_tag: "D_DOWEL_A"
      z_top:     0mm
      depth:     part_h + bottom_alw + 1.0mm
      speed:     1200 rpm
      feed:      240 mm/min
      coolant:   flood
    }

    ream {
      tool:      ream_8
      at:        [(44mm, 0mm)]
      datum_tag: "D_DOWEL_B"
      z_top:     0mm
      depth:     part_h + bottom_alw + 1.0mm
      speed:     1200 rpm
      feed:      240 mm/min
      coolant:   flood
    }
  }

  step "Mill central I-beam weight-reduction pocket (6mm deep)" {
    pocket {
      tool:        rough_10
      boundary:    web_pocket
      z_top:       0mm
      z_bottom:    -6mm
      step_down:   3.0mm
      step_over:   45%
      entry:       helix(dia: 8mm, ramp: 3deg)
      leave_wall:  wall_alw
      leave_floor: floor_alw
      speed:       8500 rpm
      feed:        1600 mm/min
      coolant:     flood
    }

    profile_inside {
      tool:      finish_6
      contour:   web_pocket
      z_top:     0mm
      z_bottom:  -6mm
      step_down: 6.0mm
      lead_in:   arc(rad: 3mm)
      speed:     10000 rpm
      feed:      1100 mm/min
      coolant:   flood
    }
  }

  step "Rough & finish curved stadium outer profile down to carrier tab" {
    profile_outside {
      tool:       rough_10
      contour:    outer_link
      z_top:      0mm
      z_bottom:   -(part_h + 0.5mm)
      step_down:  4.5mm
      leave_wall: wall_alw
      lead_in:    arc(rad: 5mm)
      speed:      8500 rpm
      feed:       1500 mm/min
      coolant:    flood
    }

    profile_outside {
      tool:      finish_6
      contour:   outer_link
      z_top:     0mm
      z_bottom:  -(part_h + 0.5mm)
      step_down: 8.5mm
      lead_in:   arc(rad: 3mm)
      speed:     10000 rpm
      feed:      1200 mm/min
      coolant:   flood
    }
  }

  step "Break Op 1 outer link & pocket edges" {
    edge_break {
      tool:    chamfer_10
      contour: outer_link
      z_face:  0mm
      size:    0.6mm
      speed:   8000 rpm
      feed:    1200 mm/min
      coolant: flood
    }

    edge_break {
      tool:    chamfer_10
      contour: web_pocket
      side:    inside
      z_face:  0mm
      size:    0.5mm
      speed:   8000 rpm
      feed:    1200 mm/min
      coolant: flood
    }
  }
}

setup "Op 2 - Flipped onto Dowel Pin Subplate (Zero Soft Jaws)" (axis: -Z) {
  workholding {
    type:            dowel_subplate
    from_setup:      1
    flip:            "180deg_about_x"
    parallels_top_z: -part_h
    pins: [
      pin(name: "pin_a", at: (-44mm, 0mm), dia: 8mm, height: 14mm),
      pin(name: "pin_b", at: (44mm, 0mm),  dia: 8mm, height: 14mm)
    ]
  }

  datum {
    work_offset:    "G55"
    xy_from_datum:  "D_DOWEL_A"
    part_thickness: part_h
    x_zero:         subplate_center
    y_zero:         subplate_center
    z_zero:         finished_bottom_face
  }

  safety {
    retract_z:     30mm
    clearance_z:   2mm
    cut_direction: climb
  }

  step "Mount flipped link onto Ø8mm subplate dowel pins A & B" {
    reclamp {
      action:      mount_on_pins
      seats:       [seat(feature: "D_DOWEL_A", against: pin_a), seat(feature: "D_DOWEL_B", against: pin_b)]
      instruction: "Flip curved link 180 deg about X, press Op 1 reamed Ø8mm holes onto subplate pins A & B, seat flush."
    }
  }

  step "Confirm G55 mechanical pin lock (XY + θ + subplate Z)" {
    locate_datum {
      work_offset:   "G55"
      xy:            dowel_pins(datum_a: "D_DOWEL_A", datum_b: "D_DOWEL_B")
      rotation:      dowel_pins(datum_a: "D_DOWEL_A", datum_b: "D_DOWEL_B")
      z:             subplate_face(height: part_h)
      probe_tool:    probe_3d
      manual_method: subplate_pin_zero
      manual_note:   "Two ground Ø8mm dowel pins lock G55 X0 Y0 & angle automatically; confirm G55 Z0 = subplate top + 16.0mm"
    }
  }

  step "Deck off 3.5mm carrier tab above 14mm dowel pins" {
    face_mill {
      tool:      face_50
      from_z:    bottom_alw
      to_z:      0mm
      step_down: 1.75mm
      step_over: 65%
      speed:     4000 rpm
      feed:      1600 mm/min
      coolant:   flood
    }
  }

  step "Mill symmetric back I-beam weight-reduction pocket (4mm web)" {
    pocket {
      tool:        rough_10
      boundary:    web_pocket
      z_top:       0mm
      z_bottom:    -6mm
      step_down:   3.0mm
      step_over:   45%
      entry:       helix(dia: 8mm, ramp: 3deg)
      leave_wall:  wall_alw
      leave_floor: floor_alw
      speed:       8500 rpm
      feed:        1600 mm/min
      coolant:     flood
    }

    profile_inside {
      tool:      finish_6
      contour:   web_pocket
      z_top:     0mm
      z_bottom:  -6mm
      step_down: 6.0mm
      lead_in:   arc(rad: 3mm)
      speed:     10000 rpm
      feed:      1100 mm/min
      coolant:   flood
    }
  }

  step "Break Op 2 outer link & back pocket edges" {
    edge_break {
      tool:    chamfer_10
      contour: outer_link
      z_face:  0mm
      size:    0.6mm
      speed:   8000 rpm
      feed:    1200 mm/min
      coolant: flood
    }

    edge_break {
      tool:    chamfer_10
      contour: web_pocket
      side:    inside
      z_face:  0mm
      size:    0.5mm
      speed:   8000 rpm
      feed:    1200 mm/min
      coolant: flood
    }
  }
}
