clearnc v1

program "Drive_Shaft_Op2_Flats" {
  flavor:   mill_3axis
  units:    metric
  material: "EN8" (180 HB)
  author:   auto_cam
}

stock {
  from_program: "Drive_Shaft_Op1"
  orientation:  spindle_axis_along_x
}

tools {
  tool mill_10 { type: flat_end_mill, dia: 10mm, flutes: 4, flute_len: 38mm, reach: 45mm, center_cutting: true }
}

setup "Op 2 - Mill Symmetric 30mm Wrench Flats" (axis: +Z) {
  workholding {
    type:         vise_v_block
    clamp_on_dia: dia 42mm
  }

  datum {
    x_zero: op1_front_face
    y_zero: shaft_centerline
    z_zero: shaft_centerline
  }

  safety {
    retract_z:     35mm
    clearance_z:   2mm
    cut_direction: climb
  }

  step "Mill two symmetric wrench flats (30mm across flats)" {
    apply mirror_y {
      profile_outside {
        tool:      mill_10
        path:      line from (-30mm, 15mm) to (-56mm, 15mm)
        z_top:     18mm
        z_bottom:  -18mm
        step_down: 6mm
        speed:     3200 rpm
        feed:      480 mm/min
        coolant:   flood
      }
    }
  }
}
