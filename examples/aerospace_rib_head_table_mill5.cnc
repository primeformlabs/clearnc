// ClearNC v1 — 5-Axis Head-Table (B-Tilt Spindle Head + C-Rotary Table) Aerospace Rib
// Demonstrates `kinematics: head_table_bc` with a `zero_point_chuck` riser, contrasting with
// trunnion A/C machines: in Studio Machine View the rotary table spins in C while the
// swivel spindle head tilts in B across 45° wing flanges and 30° actuator clevis seats.

clearnc v1

program "Aerospace_Rib_HeadTable_BC" {
  flavor:   mill_5axis
  units:    metric
  material: "7075-T6" (150 HB)
  author:   engineer
}

machine {
  kinematics:           head_table_bc
  a_limits:             -15deg..15deg
  b_limits:             -110deg..110deg
  c_limits:             -360deg..360deg
  clearance_sphere_rad: 145mm
}

stock {
  form: block
  size: (116mm, 84mm, 54mm)
}

tools {
  tool em12   { type: flat_end_mill, dia: 12mm, flutes: 3, flute_len: 26mm, reach: 44mm, shank_dia: 12mm, holder_dia: 38mm, holder_len: 46mm, gauge_len: 96mm, center_cutting: true }
  tool em8    { type: flat_end_mill, dia: 8mm,  flutes: 3, flute_len: 20mm, reach: 38mm, shank_dia: 8mm,  holder_dia: 32mm, holder_len: 42mm, gauge_len: 90mm, center_cutting: true }
  tool spot8  { type: spot_drill,    dia: 8mm,  flute_len: 16mm, reach: 34mm, shank_dia: 8mm, holder_dia: 32mm, holder_len: 40mm }
  tool d5     { type: twist_drill,   dia: 5mm,  flute_len: 32mm, reach: 44mm, max_depth: 36mm, shank_dia: 5mm, holder_dia: 30mm, holder_len: 42mm }
  tool tap_m6 { type: rigid_tap,     spec: "M6x1.0", lead_threads: 2.5, flute_len: 22mm, reach: 36mm, max_depth: 24mm, holder_dia: 30mm, holder_len: 42mm }
}

contour top_web_left {
  rect from: (-46mm, -28mm), to: (-6mm, 28mm), corner_rad: 6mm
}

contour top_web_right {
  rect from: (6mm, -28mm), to: (46mm, 28mm), corner_rad: 6mm
}

contour flange_pad {
  rect center: (0mm, 0mm), size: (18mm, 48mm), corner_rad: 5mm
}

contour clevis_seat {
  circle center: (0mm, 0mm), dia: 22mm
}

points rib_holes {
  (0mm, -20mm), (0mm, 20mm)
}

points flange_bolts {
  (0mm, -15mm), (0mm, 15mm)
}

setup "Op 1 — Head-Table B/C Structural Rib" (axis: +Z) {
  workholding {
    type:         zero_point_chuck
    grip_z:       -54mm
    vise_top_z:   -54mm
    riser_height: 44mm
  }
  datum {
    work_offset: "G54"
    x_zero:      stock_center
    y_zero:      stock_center
    z_zero:      stock_top
  }
  safety {
    retract_z:            32mm
    clearance_z:          2mm
    clearance_sphere_rad: 145mm
    cut_direction:        climb
  }

  step "Top Web (+Z, B=0°, C=0°): Lightening Pockets & Rib M6 Holes" {
    pocket {
      tool:      em12
      boundary:  top_web_left
      z_top:     0mm
      z_bottom:  -10mm
      step_down: 5mm
      entry:     helix
      speed:     9500 rpm
      feed:      1450 mm/min
      coolant:   flood
    }
    pocket {
      tool:      em12
      boundary:  top_web_right
      z_top:     0mm
      z_bottom:  -10mm
      step_down: 5mm
      entry:     helix
      speed:     9500 rpm
      feed:      1450 mm/min
      coolant:   flood
    }
    spot_drill { tool: spot8,  at: rib_holes, z_top: 0mm, depth: 2.0mm, speed: 5200 rpm, feed: 360 mm/min, coolant: flood }
    drill      { tool: d5,     at: rib_holes, z_top: 0mm, depth: 15mm, peck: 5mm, speed: 4800 rpm, feed: 450 mm/min, coolant: flood }
    tap        { tool: tap_m6, at: rib_holes, z_top: 0mm, depth: 10mm, speed: 800 rpm, coolant: flood }
  }

  step "Right Wing Flange (B=45°, C=0°): 45° Pad & M6 Mounts" {
    work_plane "Right 45deg Flange" (tilt_b: 45deg, rotate_c: 0deg, origin: (58mm, 0mm, 0mm)) {
      pocket {
        tool:      em8
        boundary:  flange_pad
        z_top:     0mm
        z_bottom:  -8mm
        step_down: 4mm
        entry:     helix
        speed:     10500 rpm
        feed:      1150 mm/min
        coolant:   flood
      }
      spot_drill { tool: spot8,  at: flange_bolts, z_top: 0mm, depth: 2.0mm, speed: 5200 rpm, feed: 360 mm/min, coolant: flood }
      drill      { tool: d5,     at: flange_bolts, z_top: 0mm, depth: 18mm, peck: 5mm, speed: 4800 rpm, feed: 450 mm/min, coolant: flood }
      tap        { tool: tap_m6, at: flange_bolts, z_top: 0mm, depth: 13mm, speed: 800 rpm, coolant: flood }
    }
  }

  step "Left Wing Flange (B=45°, C=180°): Symmetric 45° Pad & M6 Mounts" {
    work_plane "Left 45deg Flange" (tilt_b: 45deg, rotate_c: 180deg, origin: (-58mm, 0mm, 0mm)) {
      pocket {
        tool:      em8
        boundary:  flange_pad
        z_top:     0mm
        z_bottom:  -8mm
        step_down: 4mm
        entry:     helix
        speed:     10500 rpm
        feed:      1150 mm/min
        coolant:   flood
      }
      spot_drill { tool: spot8,  at: flange_bolts, z_top: 0mm, depth: 2.0mm, speed: 5200 rpm, feed: 360 mm/min, coolant: flood }
      drill      { tool: d5,     at: flange_bolts, z_top: 0mm, depth: 18mm, peck: 5mm, speed: 4800 rpm, feed: 450 mm/min, coolant: flood }
      tap        { tool: tap_m6, at: flange_bolts, z_top: 0mm, depth: 13mm, speed: 800 rpm, coolant: flood }
    }
  }

  step "Rear Actuator Clevis (B=30°, C=90°): 30° Seat & Feed Bore" {
    work_plane "Rear 30deg Clevis" (tilt_b: 30deg, rotate_c: 90deg, origin: (0mm, 42mm, 0mm)) {
      pocket {
        tool:      em8
        boundary:  clevis_seat
        z_top:     0mm
        z_bottom:  -8mm
        step_down: 4mm
        entry:     helix
        speed:     10500 rpm
        feed:      1100 mm/min
        coolant:   flood
      }
      drill { tool: d5, at: [(0mm, 0mm)], z_top: 0mm, depth: 20mm, peck: 5mm, speed: 4800 rpm, feed: 450 mm/min, coolant: flood }
    }
  }

  step "Front Actuator Clevis (B=30°, C=-90°): 30° Seat & Feed Bore" {
    work_plane "Front 30deg Clevis" (tilt_b: 30deg, rotate_c: -90deg, origin: (0mm, -42mm, 0mm)) {
      pocket {
        tool:      em8
        boundary:  clevis_seat
        z_top:     0mm
        z_bottom:  -8mm
        step_down: 4mm
        entry:     helix
        speed:     10500 rpm
        feed:      1100 mm/min
        coolant:   flood
      }
      drill { tool: d5, at: [(0mm, 0mm)], z_top: 0mm, depth: 20mm, peck: 5mm, speed: 4800 rpm, feed: 450 mm/min, coolant: flood }
    }
  }
}
