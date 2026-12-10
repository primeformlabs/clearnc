use clearnc::compile_program_full;
use clearnc::simulate::{CadContour2D, CadMillEvent, SimResolution};
use std::path::Path;

#[test]
fn area_preserving_grid_budget_for_long_plate_and_square_stock() {
    // Square stock stays identical across all three presets
    assert_eq!(SimResolution::Standard.mill_grid_dims(100.0, 100.0), (128, 128));
    assert_eq!(SimResolution::High.mill_grid_dims(100.0, 100.0), (224, 224));
    assert_eq!(SimResolution::Ultra.mill_grid_dims(100.0, 100.0), (320, 320));

    // 650x145mm long plate redistributes the 2D budget isotropically along X/Y
    let (sx, sy) = (650.0, 145.0);
    let (nx_std, ny_std) = SimResolution::Standard.mill_grid_dims(sx, sy);
    let (nx_hi, ny_hi) = SimResolution::High.mill_grid_dims(sx, sy);
    let (nx_ult, ny_ult) = SimResolution::Ultra.mill_grid_dims(sx, sy);

    assert!(nx_std >= 260 && nx_std <= 320, "Standard nx={nx_std}");
    assert!(ny_std >= 55 && ny_std <= 70, "Standard ny={ny_std}");
    assert!(sx / (nx_hi as f64) < 1.5, "High cell_x must be < 1.5mm, got {}", sx / (nx_hi as f64));
    assert!(sy / (ny_hi as f64) < 1.5, "High cell_y must be < 1.5mm, got {}", sy / (ny_hi as f64));
    assert!(sx / (nx_ult as f64) < 1.05, "Ultra cell_x must be < 1.05mm, got {}", sx / (nx_ult as f64));
    assert!(sy / (ny_ult as f64) < 1.05, "Ultra cell_y must be < 1.05mm, got {}", sy / (ny_ult as f64));

    // Cell aspect ratio stays nearly 1:1 (isotropic)
    let ratio_hi = (sx / nx_hi as f64) / (sy / ny_hi as f64);
    assert!(
        (ratio_hi - 1.0).abs() < 0.05,
        "High cells should be isotropic, got aspect ratio {ratio_hi:.3}"
    );

    // Extreme aspect ratio respects axis clamp and >= 8 min cells
    let (nx_ext, ny_ext) = SimResolution::High.mill_grid_dims(2000.0, 30.0);
    assert!(nx_ext <= 560, "High axis clamp exceeded: nx={nx_ext}");
    assert!(ny_ext >= 8, "Min axis cells violated: ny={ny_ext}");
}

#[test]
fn long_plate_650x145_simulation_achieves_high_and_ultra_sub_1p5mm_cells() {
    let src = std::fs::read_to_string(
        Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("examples")
            .join("mocha01_bedplate_multistage_mill3.cnc"),
    )
    .expect("read mocha01_bedplate_multistage_mill3.cnc");

    for (res_name, max_cell_mm) in [("high", 1.5), ("ultra", 1.05)] {
        let out = compile_program_full(&src, None, None, None, None, Some(res_name));
        assert!(
            out.ok,
            "MOCHA-01 ({res_name}) compile failed:\n{}",
            out.validation.format_human()
        );
        let sim = out.simulation.expect("simulation present");
        let mill = sim.setups[0].mill.as_ref().expect("op1 mill data");
        let sx = mill.stock_max[0] - mill.stock_min[0];
        let sy = mill.stock_max[1] - mill.stock_min[1];
        let cell_x = sx / mill.nx as f64;
        let cell_y = sy / mill.ny as f64;
        assert!(
            cell_x < max_cell_mm && cell_y < max_cell_mm,
            "MOCHA-01 ({res_name}) cell size too coarse: {cell_x:.2}x{cell_y:.2}mm (grid {}x{} on {sx:.1}x{sy:.1}mm)",
            mill.nx,
            mill.ny
        );
    }
}

#[test]
fn pocket_cad_event_emits_tool_rad_for_sharp_corner_end_mill_fillets() {
    let src = r#"clearnc v1

program "SharpPocketToolRad" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
}

stock {
  form: block
  size: (120mm, 100mm, 25mm)
}

tools {
  tool em10 { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 35mm, center_cutting: true }
  tool em6  { type: flat_end_mill, dia: 6mm,  flutes: 3, flute_len: 18mm, reach: 28mm, center_cutting: true }
}

contour sharp_pkt {
  rect center: (0mm, 0mm), size: (60mm, 40mm), corner_rad: 0mm
}

setup "Op 1" (axis: +Z) {
  workholding {
    type:      vise
    grip_z:    5mm
    jaw_top_z: -20mm
  }

  datum {
    x_zero: stock_center
    y_zero: stock_center
    z_zero: finished_top_face
  }

  safety {
    retract_z:     30mm
    clearance_z:   2mm
    cut_direction: climb
  }

  step "Rough sharp rectangular pocket with Ø10 end mill" {
    pocket {
      tool: em10
      boundary: sharp_pkt
      z_top: 0mm
      z_bottom: -10mm
      step_down: 5mm
      step_over: 45%
      leave_wall: 0.25mm
      speed: 8000 rpm
      feed: 1200 mm/min
      coolant: flood
    }
  }

  step "Finish pocket walls with Ø6 end mill" {
    profile_inside {
      tool: em6
      contour: sharp_pkt
      z_top: 0mm
      z_bottom: -10mm
      step_down: 10mm
      speed: 10000 rpm
      feed: 900 mm/min
      coolant: flood
    }
  }
}
"#;

    let out = compile_program_full(src, None, None, None, None, Some("high"));
    assert!(out.ok, "compile failed:\n{}", out.validation.format_human());
    let sim = out.simulation.expect("simulation present");
    let cad = sim.setups[0]
        .mill
        .as_ref()
        .and_then(|m| m.cad.as_ref())
        .expect("CAD model present");

    let pocket_events: Vec<(f64, Option<f64>)> = cad
        .events
        .iter()
        .filter_map(|ev| match ev {
            CadMillEvent::Pocket {
                boundary: CadContour2D::Rect { corner_rad, .. },
                tool_rad,
                ..
            } => Some((*corner_rad, *tool_rad)),
            _ => None,
        })
        .collect();

    assert!(
        !pocket_events.is_empty(),
        "Expected CadMillEvent::Pocket events for sharp_pkt"
    );
    assert!(
        pocket_events
            .iter()
            .any(|(cr, tr)| *cr == 0.0 && tr.is_some_and(|r| (r - 5.0).abs() < 0.05)),
        "Expected Ø10 roughing pocket event with tool_rad=5.0mm, got {:?}",
        pocket_events
    );
    assert!(
        pocket_events
            .iter()
            .any(|(cr, tr)| *cr == 0.0 && tr.is_some_and(|r| (r - 3.0).abs() < 0.05)),
        "Expected Ø6 finishing profile_inside pocket event with tool_rad=3.0mm, got {:?}",
        pocket_events
    );
}
