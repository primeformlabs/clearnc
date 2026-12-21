//! Regression tests for open & closed polygon/path pocket interior clearing (MOCHA-03 sawed L-cavity).

use clearnc::{compile_program_full, CompiledGcode, Move};

fn setup1_nc(gc: &CompiledGcode) -> &str {
    match gc {
        CompiledGcode::Single(s) => s,
        CompiledGcode::Setups(m) => m.get("setup_1").map(String::as_str).unwrap_or(""),
    }
}

fn assert_interior_points_swept(
    moves: &[Move],
    pts: &[(f64, f64)],
    tool_r: f64,
    z_range: Option<(f64, f64)>,
) {
    let mut segs: Vec<((f64, f64), (f64, f64), f64)> = Vec::new();
    let (mut cx, mut cy, mut cz) = (0.0_f64, 0.0_f64, 0.0_f64);
    for m in moves {
        let nx = m.x.unwrap_or(cx);
        let ny = m.y.unwrap_or(cy);
        let nz = m.z.unwrap_or(cz);
        if m.op_kind == "pocket" && matches!(m.kind.as_str(), "linear" | "arc_cw" | "arc_ccw") {
            segs.push(((cx, cy), (nx, ny), nz));
        }
        cx = nx;
        cy = ny;
        cz = nz;
    }

    for &(px, py) in pts {
        let swept = segs.iter().any(|&((ax, ay), (bx, by), z)| {
            if let Some((z_lo, z_hi)) = z_range {
                if z < z_lo || z > z_hi {
                    return false;
                }
            }
            let dx = bx - ax;
            let dy = by - ay;
            let len2 = dx * dx + dy * dy;
            let t = if len2 > 1e-12 {
                (((px - ax) * dx + (py - ay) * dy) / len2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let qx = ax + t * dx;
            let qy = ay + t * dy;
            (px - qx).hypot(py - qy) <= tool_r + 0.05
        });
        assert!(swept, "Interior point ({px}, {py}) was NOT swept by pocket cutting moves!");
    }
}

#[test]
fn mocha03_sawed_polygon_left_cavity_clears_full_interior_not_just_perimeter() {
    let src = r#"clearnc v1
program "MOCHA03_Op3_Polygon_Pocket" {
  flavor: mill_3axis
  units: metric
  material: "SUS304" (170 HB)
}
stock {
  form: polygon
  points: [(-146mm, 0mm), (0mm, 0mm), (0mm, -96mm), (-48mm, -96mm), (-146mm, -38mm)]
  thickness: 114mm
}
tools {
  tool rough_12 { pocket: 2, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 45mm, reach: 45mm, shank_dia: 12mm, holder_dia: 40mm, center_cutting: true, comp_mode: wear, material: coated_carbide }
}
contour left_cavity {
  start (-152.0mm, -15.0mm)
  line  (-15.0mm, -15.0mm)
  line  (-15.0mm, -102.0mm)
  line  (-54.0mm, -102.0mm)
  line  (-152.0mm, -44.0mm)
  line  (-152.0mm, -15.0mm)
}
setup "Op 3 - Left Side (-X) UP" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -80.0mm }
  datum {
    work_offset: "G56"
    x_zero: stock_right
    y_zero: stock_rear
    z_zero: stock_top
  }
  safety { retract_z: 50mm, clearance_z: 2.0mm, cut_direction: climb }
  defaults { coolant: flood }
  step "HEM rough & finish 37.0mm Left L-cavity" {
    defaults { tool: rough_12, z_top: 0mm, z_bottom: -37.0mm }
    pocket         { boundary: left_cavity, step_down: 4.4mm, step_over: 15%, leave_wall: 0.25mm, comp_mode: cam, speed: 2050 rpm, feed: 430 mm/min }
    profile_inside { contour:  left_cavity, step_down: 8.5mm, comp_mode: wear, lead_in: arc(rad: 4mm), speed: 2050 rpm, feed: 400 mm/min }
  }
}
"#;

    let res = compile_program_full(src, Some("mitsubishi_m80"), None, None, Some(false), Some("standard"));
    assert!(res.ok, "compile failed:\n{}", res.validation.format_human());
    let nc = setup1_nc(res.gcode.as_ref().unwrap());
    let line_count = nc.lines().count();
    let plan = res.motion_plan.as_ref().expect("motion_plan");
    let pocket_moves: Vec<_> = plan.setups[0]
        .moves
        .iter()
        .filter(|m| m.op_kind == "pocket" && matches!(m.kind.as_str(), "linear" | "arc_cw" | "arc_ccw"))
        .collect();

    // Must have real interior peel passes, not just 9 perimeter rings!
    assert!(
        pocket_moves.len() > 150,
        "Expected full interior HEM peel passes (>150 cut moves), got only {} pocket moves ({} NC lines):\n{}",
        pocket_moves.len(),
        line_count,
        nc.lines().take(50).collect::<Vec<_>>().join("\n")
    );

    // Verify every interior sample point inside left_cavity is swept within tool_r (6.0mm)
    // by pocket cutting moves at mid-depth (-22.0mm <= z <= -17.0mm).
    assert_interior_points_swept(
        &plan.setups[0].moves,
        &[(-35.0, -35.0), (-55.0, -35.0), (-35.0, -60.0), (-75.0, -35.0), (-40.0, -80.0)],
        6.0,
        Some((-22.0, -17.0)),
    );

    let sim = res.simulation.as_ref().expect("simulation");
    assert_eq!(sim.collision_count, 0, "unexpected collisions: {:?}", sim.collisions);
}

#[test]
fn closed_non_convex_path_pocket_clears_full_interior_with_zero_gouges() {
    let src = r#"clearnc v1
program "Closed_L_Polygon_Pocket" {
  flavor: mill_3axis
  units: metric
  material: "AL6061-T6" (95 HB)
}
stock { form: block, size: (120mm, 100mm, 30mm) }
tools {
  tool em10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 30mm, reach: 35mm, shank_dia: 10mm, holder_dia: 32mm, center_cutting: true, comp_mode: wear, material: coated_carbide }
}
contour l_pocket {
  start (-45.0mm, -30.0mm)
  line  ( 45.0mm, -30.0mm)
  line  ( 45.0mm,   5.0mm)
  line  ( -5.0mm,   5.0mm)
  line  ( -5.0mm,  35.0mm)
  line  (-45.0mm,  35.0mm)
  line  (-45.0mm, -30.0mm)
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -22.0mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 2.0mm, cut_direction: climb }
  defaults { coolant: flood }
  step "Rough and finish closed L-pocket" {
    defaults { tool: em10, z_top: 0mm, z_bottom: -12.0mm }
    pocket         { boundary: l_pocket, step_down: 4.0mm, step_over: 15%, leave_wall: 0.25mm, comp_mode: cam, speed: 6000 rpm, feed: 1200 mm/min }
    profile_inside { contour:  l_pocket, step_down: 6.0mm, comp_mode: wear, lead_in: arc(rad: 3mm), speed: 6000 rpm, feed: 1000 mm/min }
  }
}
"#;

    let res = compile_program_full(src, Some("mitsubishi_m80"), None, None, Some(false), Some("standard"));
    assert!(res.ok, "compile failed:\n{}", res.validation.format_human());
    let plan = res.motion_plan.as_ref().expect("motion_plan");
    let pocket_moves: Vec<_> = plan.setups[0]
        .moves
        .iter()
        .filter(|m| m.op_kind == "pocket" && matches!(m.kind.as_str(), "linear" | "arc_cw" | "arc_ccw"))
        .collect();
    assert!(
        pocket_moves.len() > 80,
        "Expected full interior clearing passes (>80 moves), got {}",
        pocket_moves.len()
    );

    assert_interior_points_swept(
        &plan.setups[0].moves,
        &[(-25.0, 20.0), (-25.0, -15.0), (20.0, -15.0)],
        5.0,
        None,
    );

    let sim = res.simulation.as_ref().expect("simulation");
    assert_eq!(sim.collision_count, 0, "unexpected collisions: {:?}", sim.collisions);
}
