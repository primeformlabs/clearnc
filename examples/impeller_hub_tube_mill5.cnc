// ClearNC v1 — 5-Axis Impeller Hub from Hollow Tube Stock (3+2 Radial + Simultaneous RTCP)
// Demonstrates hollow `tube` stock (od: 92mm, id: 46mm) in a `five_axis_vise` on a trunnion A/C
// machine, 3x 120° radial window pockets + radial bores, and a simultaneous 5-axis `sampled_5axis`
// blending pass with RTCP (`G43.4` / `TRAORI`) and `G93` inverse-time feed.

clearnc v1

program "Impeller_Hub_Tube_5Axis" {
  flavor:   mill_5axis
  units:    metric
  material: "7075-T6" (150 HB)
  author:   engineer
}

machine {
  kinematics:           trunnion_ac
  a_limits:             -110deg..110deg
  b_limits:             -30deg..30deg
  c_limits:             -360deg..360deg
  clearance_sphere_rad: 135mm
}

stock {
  form:   tube
  od:     92mm
  id:     46mm
  length: 64mm
  axis:   z
}

tools {
  tool em8   { type: flat_end_mill, dia: 8mm, flutes: 3, flute_len: 20mm, reach: 38mm, shank_dia: 8mm, holder_dia: 32mm, holder_len: 42mm, gauge_len: 90mm, center_cutting: true }
  tool bm8   { type: ball_end_mill, dia: 8mm, flutes: 2, flute_len: 18mm, reach: 40mm, shank_dia: 8mm, holder_dia: 32mm, holder_len: 42mm, gauge_len: 92mm, center_cutting: true }
  tool d6    { type: twist_drill,   dia: 6mm, flute_len: 32mm, reach: 44mm, max_depth: 34mm, shank_dia: 6mm, holder_dia: 30mm, holder_len: 40mm }
}

contour radial_window {
  rect center: (0mm, 0mm), size: (22mm, 16mm), corner_rad: 4mm
}

setup "Op 1 — Tube Hub 3+2 & Simultaneous 5-Axis" (axis: +Z) {
  workholding {
    type:       five_axis_vise
    grip_z:     -54mm
    vise_top_z: -54mm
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
    clearance_sphere_rad: 135mm
    cut_direction:        climb
  }

  step "Top Flange (+Z): 6-Hole Bolt Circle" {
    apply bolt_circle(center: (0mm, 0mm), dia: 69mm, count: 6, start_angle: 0deg) {
      drill {
        tool:    d6
        at:      [(0mm, 0mm)]
        z_top:   0mm
        depth:   14mm
        peck:    5mm
        speed:   4800 rpm
        feed:    450 mm/min
        coolant: flood
      }
    }
  }

  step "Radial Window 1 (A=90°, C=0°): Pocket & Through-Wall Port" {
    work_plane "Radial C0" (tilt_a: 90deg, rotate_c: 0deg, origin: (0mm, -46mm, -26mm)) {
      pocket {
        tool:      em8
        boundary:  radial_window
        z_top:     0mm
        z_bottom:  -7mm
        step_down: 3.5mm
        entry:     helix
        speed:     10500 rpm
        feed:      1150 mm/min
        coolant:   flood
      }
      drill { tool: d6, at: [(0mm, 0mm)], z_top: 0mm, depth: 22mm, peck: 5mm, speed: 4800 rpm, feed: 450 mm/min, coolant: flood }
    }
  }

  step "Radial Window 2 (A=90°, C=120°): Pocket & Through-Wall Port" {
    work_plane "Radial C120" (tilt_a: 90deg, rotate_c: 120deg, origin: (39.84mm, 23mm, -26mm)) {
      pocket {
        tool:      em8
        boundary:  radial_window
        z_top:     0mm
        z_bottom:  -7mm
        step_down: 3.5mm
        entry:     helix
        speed:     10500 rpm
        feed:      1150 mm/min
        coolant:   flood
      }
      drill { tool: d6, at: [(0mm, 0mm)], z_top: 0mm, depth: 22mm, peck: 5mm, speed: 4800 rpm, feed: 450 mm/min, coolant: flood }
    }
  }

  step "Radial Window 3 (A=90°, C=240°): Pocket & Through-Wall Port" {
    work_plane "Radial C240" (tilt_a: 90deg, rotate_c: 240deg, origin: (-39.84mm, 23mm, -26mm)) {
      pocket {
        tool:      em8
        boundary:  radial_window
        z_top:     0mm
        z_bottom:  -7mm
        step_down: 3.5mm
        entry:     helix
        speed:     10500 rpm
        feed:      1150 mm/min
        coolant:   flood
      }
      drill { tool: d6, at: [(0mm, 0mm)], z_top: 0mm, depth: 22mm, peck: 5mm, speed: 4800 rpm, feed: 450 mm/min, coolant: flood }
    }
  }

  step "Simultaneous 5-Axis Upper Shroud Blend (RTCP G43.4 + G93)" {
    sampled_5axis {
      tool:      bm8
      rtcp:      true
      feed_mode: inverse_time
      speed:     12000 rpm
      feed:      900 mm/min
      coolant:   flood
      moves: [
        rapid(x: 0mm,     y: -52mm,   z: 18mm,  a: 35deg, c: 0deg),
        line (x: 0mm,     y: -44mm,   z: -2mm,  a: 35deg, c: 0deg,   feed: 600 mm/min),
        line (x: 22mm,    y: -38.1mm, z: -2.5mm,a: 35deg, c: 30deg,  feed: 900 mm/min),
        line (x: 38.1mm,  y: -22mm,   z: -3mm,  a: 35deg, c: 60deg,  feed: 900 mm/min),
        line (x: 44mm,    y: 0mm,     z: -3mm,  a: 35deg, c: 90deg,  feed: 900 mm/min),
        line (x: 38.1mm,  y: 22mm,    z: -2.5mm,a: 35deg, c: 120deg, feed: 900 mm/min),
        line (x: 22mm,    y: 38.1mm,  z: -2mm,  a: 35deg, c: 150deg, feed: 900 mm/min),
        line (x: 0mm,     y: 44mm,    z: -2mm,  a: 35deg, c: 180deg, feed: 900 mm/min),
        line (x: -22mm,   y: 38.1mm,  z: -2.5mm,a: 35deg, c: 210deg, feed: 900 mm/min),
        line (x: -38.1mm, y: 22mm,    z: -3mm,  a: 35deg, c: 240deg, feed: 900 mm/min),
        line (x: -44mm,   y: 0mm,     z: -3mm,  a: 35deg, c: 270deg, feed: 900 mm/min),
        line (x: -38.1mm, y: -22mm,   z: -2.5mm,a: 35deg, c: 300deg, feed: 900 mm/min),
        line (x: -22mm,   y: -38.1mm, z: -2mm,  a: 35deg, c: 330deg, feed: 900 mm/min),
        line (x: 0mm,     y: -44mm,   z: -2mm,  a: 35deg, c: 360deg, feed: 900 mm/min)
      ]
    }
  }
}
