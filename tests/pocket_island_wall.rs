use clearnc::{compile_program_full, motion::Move};

/// A pocket roughed around one island with a Ø12 end mill leaving 0.25mm on the walls.
fn pocket_around_island(boundary: &str, island: &str) -> String {
    format!(
        r#"clearnc v1
program "Pocket_Island" {{
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}}
stock {{ form: block, size: (146mm, 96mm, 28mm) }}
tools {{
  tool rough_12 {{ type: flat_end_mill, dia: 12mm, flutes: 3, flute_len: 28mm, reach: 45mm, center_cutting: true }}
}}
contour pocket_wall {{
  {boundary}
}}
contour boss {{
  {island}
}}
setup "Op 1" (axis: +Z) {{
  workholding {{ type: vise, grip_z: 5mm, jaw_top_z: -24mm }}
  datum {{ x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }}
  safety {{ retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }}
  step "Rough the pocket" {{
    pocket {{
      tool: rough_12
      boundary: pocket_wall
      islands: [boss]
      z_top: 0mm
      z_bottom: -12mm
      step_down: 3.0mm
      step_over: 45%
      leave_wall: 0.25mm
      leave_floor: 0.15mm
      speed: 8000 rpm
      feed: 1800 mm/min
      coolant: flood
    }}
  }}
}}
"#
    )
}

/// Every point the cutter's centre passes through while the pocket cuts, arcs sampled every degree.
fn pocket_cutter_path(src: &str) -> Vec<(f64, f64)> {
    let res = compile_program_full(
        src,
        Some("mitsubishi_m80"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    assert!(res.ok, "{}", res.validation.format_human());
    let plan = res.motion_plan.as_ref().unwrap();
    let mut at = (0.0, 0.0);
    let mut pts = Vec::new();
    let mut follow = |m: &Move, at: &mut (f64, f64)| {
        let to = (m.x.unwrap_or(at.0), m.y.unwrap_or(at.1));
        let cutting = m.op_kind == "pocket" && m.kind != "rapid";
        if cutting && m.kind.starts_with("arc") {
            let c = (at.0 + m.i.unwrap_or(0.0), at.1 + m.j.unwrap_or(0.0));
            let r = (at.0 - c.0).hypot(at.1 - c.1);
            let a0 = (at.1 - c.1).atan2(at.0 - c.0);
            let a1 = (to.1 - c.1).atan2(to.0 - c.0);
            let tau = std::f64::consts::TAU;
            let mut sweep = if m.kind == "arc_ccw" {
                a1 - a0
            } else {
                a0 - a1
            };
            sweep = sweep.rem_euclid(tau);
            if sweep < 1e-9 {
                sweep = tau;
            }
            let dir = if m.kind == "arc_ccw" { 1.0 } else { -1.0 };
            let n = (sweep.to_degrees().ceil() as usize).max(1);
            for k in 0..=n {
                let a = a0 + dir * sweep * k as f64 / n as f64;
                pts.push((c.0 + r * a.cos(), c.1 + r * a.sin()));
            }
        } else if cutting {
            pts.push(*at);
            pts.push(to);
        }
        *at = to;
    };
    for m in &plan.setups[0].moves {
        follow(m, &mut at);
    }
    assert!(!pts.is_empty());
    pts
}

#[test]
fn an_island_near_the_wall_is_cut_without_gouging_the_wall() {
    // A Ø26 boss 4mm from the right wall of a 96 x 54 pocket. The roughing loop around it, 19.25mm
    // from its centre, used to swing out to X49.25: 7.5mm past the 41.75mm the wall allows.
    let src = pocket_around_island(
        "rect center: (0mm, 0mm), size: (96mm, 54mm), corner_rad: 4mm",
        "circle center: (30mm, 0mm), dia: 26mm",
    );
    let pts = pocket_cutter_path(&src);
    for &(x, y) in &pts {
        assert!(
            x.abs() <= 41.75 + 1e-3 && y.abs() <= 20.75 + 1e-3,
            "the cutter reached ({x:.3}, {y:.3}), past the pocket wall"
        );
    }
    // The side of the boss facing the open pocket is still cut to its allowance.
    assert!(pts
        .iter()
        .any(|&(x, y)| (x - 10.75).abs() < 1e-3 && y.abs() < 1e-3));
}

#[test]
fn an_island_near_a_polygon_wall_stays_inside_every_edge() {
    // A Ø26 boss 4mm above the floor edge of a trapezoid pocket.
    let corners = [(-45.0, -25.0), (45.0, -25.0), (25.0, 25.0), (-25.0, 25.0)];
    let src = pocket_around_island(
        "polygon points: [(-45mm, -25mm), (45mm, -25mm), (25mm, 25mm), (-25mm, 25mm)]",
        "circle center: (0mm, -8mm), dia: 26mm",
    );
    let pts = pocket_cutter_path(&src);
    for &(x, y) in &pts {
        for k in 0..corners.len() {
            let (a, b) = (corners[k], corners[(k + 1) % corners.len()]);
            let (dx, dy) = (b.0 - a.0, b.1 - a.1);
            // The pocket runs counter-clockwise, so its inside is to the left of each edge.
            let inside = (dx * (y - a.1) - dy * (x - a.0)) / dx.hypot(dy);
            assert!(
                inside >= 6.25 - 1e-3,
                "the cutter at ({x:.3}, {y:.3}) is {:.3}mm past the wall from {a:?} to {b:?}",
                6.25 - inside
            );
        }
    }
    // The top of the boss, away from the wall, is still cut to its allowance.
    assert!(pts
        .iter()
        .any(|&(x, y)| x.abs() < 1e-3 && (y - 11.25).abs() < 1e-3));
}
