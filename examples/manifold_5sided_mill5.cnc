// ClearNC v1 — 5-Axis 3+2 Indexed Hydraulic Manifold (5 Sides + 35° Angled Port)
// Demonstrates dovetail_block stock in a dovetail_vise, stepped tool holders,
// multi-way 2D contour constructors (hex across_flats, obround slot, radius circle),
// and single-setup 5-sided G68.2 / CYCLE800 machining verified in 3D volumetric voxels.

clearnc v1

program "Hydraulic_Manifold_5Axis" {
  flavor:   mill_5axis
  units:    metric
  material: "6061-T6" (95 HB)
  author:   engineer
}

machine {
  kinematics:           trunnion_ac
  a_limits:             -120deg..120deg
  b_limits:             -30deg..30deg
  c_limits:             -360deg..360deg
  clearance_sphere_rad: 130mm
}

stock {
  form:            dovetail_block
  size:            (90mm, 76mm, 62mm)
  dovetail_height: 10mm
  dovetail_angle:  45deg
}

tools {
  tool em12   { type: flat_end_mill, dia: 12mm, flutes: 3, flute_len: 26mm, reach: 45mm, shank_dia: 12mm, holder_dia: 38mm, holder_len: 45mm, gauge_len: 95mm, center_cutting: true }
  tool em8    { type: flat_end_mill, dia: 8mm,  flutes: 3, flute_len: 20mm, reach: 38mm, shank_dia: 8mm,  holder_dia: 32mm, holder_len: 42mm, gauge_len: 88mm, center_cutting: true }
  tool spot8  { type: spot_drill,    dia: 8mm,  flute_len: 16mm, reach: 34mm, shank_dia: 8mm, holder_dia: 32mm, holder_len: 40mm }
  tool d6_8   { type: twist_drill,   dia: 6.8mm, flute_len: 35mm, reach: 48mm, max_depth: 40mm, shank_dia: 6.8mm, holder_dia: 32mm, holder_len: 42mm }
  tool tap_m8 { type: rigid_tap,     spec: "M8x1.25", lead_threads: 2.5, flute_len: 24mm, reach: 38mm, max_depth: 26mm, holder_dia: 32mm, holder_len: 42mm }
  tool ch6    { type: chamfer_mill,  dia: 6mm,  flute_len: 12mm, reach: 30mm, shank_dia: 6mm, holder_dia: 28mm, holder_len: 40mm }
}

contour top_cavity {
  rect center: (0mm, 0mm), size: (54mm, 42mm), corner_rad: 8mm
}

contour hex_seat {
  polygon center: (0mm, 0mm), sides: 6, across_flats: 24mm
}

contour front_port {
  circle center: (0mm, 0mm), rad: 12mm
}

contour side_gallery {
  slot center: (0mm, 0mm), length: 34mm, width: 12mm, angle: 0deg
}

contour angled_port {
  circle center: (0mm, 0mm), dia: 20mm
}

points top_mount_holes {
  (-34mm, -26mm), (34mm, -26mm), (34mm, 26mm), (-34mm, 26mm)
}

points front_flange_holes {
  (-24mm, 0mm), (24mm, 0mm)
}

setup "Single Setup — 5-Sided Manifold" (axis: +Z) {
  workholding {
    type:       dovetail_vise
    grip_z:     -52mm
    vise_top_z: -52mm
  }
  datum {
    work_offset: "G54"
    x_zero:      stock_center
    y_zero:      stock_center
    z_zero:      stock_top
  }
  safety {
    retract_z:            30mm
    clearance_z:          2mm
    clearance_sphere_rad: 130mm
    cut_direction:        climb
  }

  step "Top Face (+Z): Valve Cavity, Hex Seat & M8 Mount Holes" {
    pocket {
      tool:      em12
      boundary:  top_cavity
      z_top:     0mm
      z_bottom:  -8mm
      step_down: 4mm
      entry:     helix
      speed:     9000 rpm
      feed:      1400 mm/min
      coolant:   flood
    }
    pocket {
      tool:      em8
      boundary:  hex_seat
      z_top:     -8mm
      z_bottom:  -14mm
      step_down: 3mm
      entry:     helix
      speed:     10000 rpm
      feed:      1100 mm/min
      coolant:   flood
    }
    edge_break {
      tool:    ch6
      contour: top_cavity
      side:    inside
      z_face:  0mm
      size:    0.8mm
      speed:   10000 rpm
      feed:    900 mm/min
      coolant: flood
    }
    spot_drill { tool: spot8,  at: top_mount_holes, z_top: 0mm, depth: 2.5mm, speed: 5000 rpm, feed: 350 mm/min, coolant: flood }
    drill      { tool: d6_8,   at: top_mount_holes, z_top: 0mm, depth: 16mm, peck: 5mm, speed: 4200 rpm, feed: 420 mm/min, coolant: flood }
    tap        { tool: tap_m8, at: top_mount_holes, z_top: 0mm, depth: 11mm, speed: 700 rpm, coolant: flood }
  }

  step "Front Face (-Y, A=90°): Main Supply Port & M8 Flange Bolts" {
    work_plane "Front Port (-Y)" (tilt_a: 90deg, rotate_c: 0deg, origin: (0mm, -38mm, -24mm)) {
      pocket {
        tool:      em8
        boundary:  front_port
        z_top:     0mm
        z_bottom:  -7mm
        step_down: 3.5mm
        entry:     helix
        speed:     10000 rpm
        feed:      1100 mm/min
        coolant:   flood
      }
      drill { tool: d6_8, at: [(0mm, 0mm)], z_top: 0mm, depth: 25mm, peck: 5mm, speed: 4200 rpm, feed: 420 mm/min, coolant: flood }
      spot_drill { tool: spot8,  at: front_flange_holes, z_top: 0mm,  depth: 2.5mm, speed: 5000 rpm, feed: 350 mm/min, coolant: flood }
      drill      { tool: d6_8,   at: front_flange_holes, z_top: 0mm,  depth: 16mm, peck: 5mm, speed: 4200 rpm, feed: 420 mm/min, coolant: flood }
      tap        { tool: tap_m8, at: front_flange_holes, z_top: 0mm,  depth: 11mm, speed: 700 rpm, coolant: flood }
    }
  }

  step "Right Face (+X, A=90°, C=90°): Fluid Gallery Slot & Cross-Port" {
    work_plane "Right Face (+X)" (tilt_a: 90deg, rotate_c: 90deg, origin: (45mm, 0mm, -24mm)) {
      pocket {
        tool:      em8
        boundary:  side_gallery
        z_top:     0mm
        z_bottom:  -7mm
        step_down: 3.5mm
        entry:     helix
        speed:     10000 rpm
        feed:      1100 mm/min
        coolant:   flood
      }
      drill { tool: d6_8, at: [(0mm, 0mm)], z_top: 0mm, depth: 24mm, peck: 5mm, speed: 4200 rpm, feed: 420 mm/min, coolant: flood }
    }
  }

  step "Left Face (-X, A=90°, C=-90°): Return Gallery Slot & Cross-Port" {
    work_plane "Left Face (-X)" (tilt_a: 90deg, rotate_c: -90deg, origin: (-45mm, 0mm, -24mm)) {
      pocket {
        tool:      em8
        boundary:  side_gallery
        z_top:     0mm
        z_bottom:  -7mm
        step_down: 3.5mm
        entry:     helix
        speed:     10000 rpm
        feed:      1100 mm/min
        coolant:   flood
      }
      drill { tool: d6_8, at: [(0mm, 0mm)], z_top: 0mm, depth: 24mm, peck: 5mm, speed: 4200 rpm, feed: 420 mm/min, coolant: flood }
    }
  }

  step "Angled 35° Relief Port (A=-35°, C=0°): Tilted Bleed Seat" {
    work_plane "Back 35deg Relief" (tilt_a: -35deg, rotate_c: 0deg, origin: (0mm, 38mm, 0mm)) {
      pocket {
        tool:      em8
        boundary:  angled_port
        z_top:     0mm
        z_bottom:  -10mm
        step_down: 5mm
        entry:     helix
        speed:     10000 rpm
        feed:      1050 mm/min
        coolant:   flood
      }
      drill { tool: d6_8, at: [(0mm, 0mm)], z_top: 0mm, depth: 22mm, peck: 5mm, speed: 4200 rpm, feed: 400 mm/min, coolant: flood }
    }
  }
}
