clearnc v1

// Intent-Only 3-Axis Milling Showcase (SUS304 Stainless Steel)
// Demonstrates all five advanced milling capabilities working together with
// zero manual speeds, feeds, step-downs, step-overs, entries, lead-ins, or coolant:
//   1. Full 2D Adaptive Clearing (HEM) with floor micro-lift & chip-thinning feed
//   2. True Stock-Aware Rest Machining with automatic prior-tool inference
//   3. Native Helical Thread Milling (M10x1.5)
//   4. Closed-Loop In-Process Probing & Wear Compensation (`verify_size: 0.015mm`)
//   5. Transparent Intent-Only Auto-Parameters (every derived value logged in G-code & Process Health)

program "Intent_Only_SUS304_Manifold" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
  author:   clearnc_showcase
}

stock {
  form: block
  size: (140mm, 100mm, 22mm)
}

tools {
  tool probe3d  { pocket: 1, type: touch_probe,   tip_dia: 6mm,  reach: 50mm }
  tool face_63  { pocket: 2, type: face_mill,     dia: 63mm,     flutes: 5, reach: 40mm, max_step_over: 70%, material: indexable_carbide }
  tool em_10    { pocket: 3, type: flat_end_mill, dia: 10mm,     flutes: 4, flute_len: 22mm, reach: 26mm, center_cutting: true, material: coated_carbide }
  tool em_4     { pocket: 4, type: flat_end_mill, dia: 4mm,      flutes: 4, flute_len: 12mm, reach: 14mm, center_cutting: true, material: coated_carbide }
  tool em_6_fin { pocket: 5, type: flat_end_mill, dia: 6mm,      flutes: 4, flute_len: 14mm, reach: 16mm, center_cutting: true, comp_mode: wear, material: coated_carbide }
  tool drill_85 { pocket: 6, type: twist_drill,   dia: 8.5mm,    max_depth: 25mm, depth_ref: full_dia, material: hss_co }
  tool tm_m10   { pocket: 7, type: thread_mill,   dia: 7.5mm,    flutes: 3, flute_len: 16mm, reach: 20mm, pitch: 1.5mm, form: single_point, material: coated_carbide }
}

contour main_cavity { rect center: (-18mm, 0mm), size: (64mm, 50mm), corner_rad: 3.5mm }
contour finish_bore { circle center: (36mm, 18mm), dia: 24mm }

setup "Op 1 - Top Side (Intent-Only)" (axis: +Z) {
  workholding {
    type:      vise
    grip_z:    8mm
    jaw_top_z: -14mm
  }

  datum {
    work_offset: "G54"
    x_zero:      stock_center
    y_zero:      stock_center
    z_zero:      stock_top
  }

  safety {
    retract_z:     30mm
    clearance_z:   3mm
    cut_direction: climb
  }

  step "Face top skin" {
    face_mill { tool: face_63, to_z: -0.5mm }
  }

  step "Adaptive HEM rough main cavity" {
    pocket {
      tool:        em_10
      boundary:    main_cavity
      depth:       6.0mm
      strategy:    adaptive
      leave_wall:  0.25mm
      leave_floor: 0.0mm
    }
  }

  step "Stock-aware rest machine corners (auto from_tool & depth)" {
    rest_pocket {
      tool:     em_4
      boundary: main_cavity
    }
  }

  step "Adaptive rough & closed-loop finish precision bore" {
    pocket {
      tool:        em_10
      boundary:    finish_bore
      depth:       6.0mm
      strategy:    adaptive
      leave_wall:  0.25mm
      leave_floor: 0.0mm
    }
    profile_inside {
      tool:        em_6_fin
      contour:     finish_bore
      comp_mode:   wear
      verify_size: 0.015mm
    }
  }

  step "Pilot drill & helical M10x1.5 thread mill" {
    drill { tool: drill_85, at: [(36mm, -20mm)], depth: 11.5mm }
    thread_mill {
      tool:  tm_m10
      at:    [(36mm, -20mm)]
      spec:  "M10x1.5"
      depth: 9.0mm
    }
  }
}
