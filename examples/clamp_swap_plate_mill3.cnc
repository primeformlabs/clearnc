clearnc v1

program "Fixture_Plate_ClampSwap" {
  flavor:   mill_3axis
  units:    metric
  material: "Mild Steel" (140 HB)
  author:   engineer
}

stock {
  form: block
  size: (200mm, 120mm, 20mm)
}

tools {
  tool drill_68 { type: twist_drill, dia: 6.8mm, max_depth: 40mm }
  tool tap_m8   { type: rigid_tap,   spec: "M8x1.25", lead_threads: 2.5, max_depth: 25mm }
}

setup "Op 1 - Two-Clamping Strap Setup" (axis: +Z) {
  workholding {
    type: strap_clamps
    keep_out: [
      clamp(name: "left_strap",  center: (-85mm, 0mm), size: (30mm, 40mm), z_top: 18mm),
      clamp(name: "right_strap", center: (85mm, 0mm),  size: (30mm, 40mm), z_top: 18mm)
    ]
  }

  datum {
    x_zero: stock_center
    y_zero: stock_center
    z_zero: stock_top
  }

  safety {
    retract_z:     35mm
    clearance_z:   2mm
    cut_direction: climb
  }

  step "Drill & tap inner bolt holes clear of outer straps" {
    apply grid(origin: (-40mm, -25mm), nx: 2, ny: 2, dx: 80mm, dy: 50mm) {
      drill {
        tool:    drill_68
        at:      [(0mm, 0mm)]
        z_top:   0mm
        depth:   18mm
        peck:    4mm
        speed:   1400 rpm
        feed:    140 mm/min
        coolant: flood
      }
      tap {
        tool:    tap_m8
        at:      [(0mm, 0mm)]
        z_top:   0mm
        depth:   12mm
        speed:   450 rpm
        coolant: flood
      }
    }
  }

  step "Pause to move strap clamps inward" {
    clamp_swap {
      release_clamps: ["left_strap", "right_strap"]
      install_clamps: [
        clamp(name: "inner_left",  center: (-40mm, 0mm), size: (30mm, 70mm), z_top: 18mm),
        clamp(name: "inner_right", center: (40mm, 0mm),  size: (30mm, 70mm), z_top: 18mm)
      ]
      pause_reason:   "Move strap clamps to center tapped holes"
    }
  }

  step "Drill outer edge holes under former clamp zones" {
    drill {
      tool:    drill_68
      at:      [(-85mm, 0mm), (85mm, 0mm)]
      z_top:   0mm
      depth:   18mm
      peck:    4mm
      speed:   1400 rpm
      feed:    140 mm/min
      coolant: flood
    }
  }
}
