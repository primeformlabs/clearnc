use clearnc::{compile_program_full, motion::Move};

/// A 90 x 50 rectangle with its top-right quarter cut away, counter-clockwise. Its inside corner
/// at (0, 0) is also the centroid of its corners.
const L_SHAPE: [(f64, f64); 6] = [
    (-45.0, -25.0),
    (45.0, -25.0),
    (45.0, 0.0),
    (0.0, 0.0),
    (0.0, 25.0),
    (-45.0, 25.0),
];

fn l_program(op: &str) -> String {
    format!(
        r#"clearnc v1
program "L_Pocket" {{
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}}
stock {{ form: block, size: (146mm, 96mm, 28mm) }}
tools {{
  tool rough_12 {{ type: flat_end_mill, dia: 12mm, flutes: 3, flute_len: 28mm, reach: 45mm, center_cutting: true }}
  tool finish_6 {{ type: flat_end_mill, dia: 6mm, flutes: 3, flute_len: 24mm, reach: 30mm, center_cutting: true }}
}}
contour l_shape {{
  polygon points: [(-45mm, -25mm), (45mm, -25mm), (45mm, 0mm), (0mm, 0mm), (0mm, 25mm), (-45mm, 25mm)]
}}
setup "Op 1" (axis: +Z) {{
  workholding {{ type: vise, grip_z: 5mm, jaw_top_z: -24mm }}
  datum {{ x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }}
  safety {{ retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }}
  step "Cut the L" {{
    {op}
  }}
}}
"#
    )
}

/// Every point the cutter's centre passes through while `op_kind` cuts: lines sampled every 0.1mm,
/// arcs every degree.
fn cutter_path(src: &str, op_kind: &str) -> Vec<(f64, f64)> {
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
    for m in &plan.setups[0].moves {
        let to = (m.x.unwrap_or(at.0), m.y.unwrap_or(at.1));
        let cuts = matches!(m.kind.as_str(), "linear" | "arc_cw" | "arc_ccw");
        if m.op_kind == op_kind && cuts {
            pts.extend(move_points(m, at, to));
        }
        at = to;
    }
    assert!(!pts.is_empty());
    pts
}

fn move_points(m: &Move, from: (f64, f64), to: (f64, f64)) -> Vec<(f64, f64)> {
    if !m.kind.starts_with("arc") {
        let n = (((to.0 - from.0).hypot(to.1 - from.1) / 0.1).ceil() as usize).max(1);
        return (0..=n)
            .map(|k| {
                let t = k as f64 / n as f64;
                (from.0 + (to.0 - from.0) * t, from.1 + (to.1 - from.1) * t)
            })
            .collect();
    }
    let c = (from.0 + m.i.unwrap_or(0.0), from.1 + m.j.unwrap_or(0.0));
    let r = (from.0 - c.0).hypot(from.1 - c.1);
    let a0 = (from.1 - c.1).atan2(from.0 - c.0);
    let a1 = (to.1 - c.1).atan2(to.0 - c.0);
    let ccw = m.kind == "arc_ccw";
    let mut sweep = (if ccw { a1 - a0 } else { a0 - a1 }).rem_euclid(std::f64::consts::TAU);
    if sweep < 1e-9 {
        sweep = std::f64::consts::TAU;
    }
    let dir = if ccw { 1.0 } else { -1.0 };
    let n = (sweep.to_degrees().ceil() as usize).max(1);
    (0..=n)
        .map(|k| {
            let a = a0 + dir * sweep * k as f64 / n as f64;
            (c.0 + r * a.cos(), c.1 + r * a.sin())
        })
        .collect()
}

/// How far inside the L `p` is, from its nearest edge: negative outside it.
fn clearance(p: (f64, f64)) -> f64 {
    let mut inside = false;
    let mut nearest = f64::INFINITY;
    for k in 0..L_SHAPE.len() {
        let (a, b) = (L_SHAPE[k], L_SHAPE[(k + 1) % L_SHAPE.len()]);
        let (dx, dy) = (b.0 - a.0, b.1 - a.1);
        let s = (((p.0 - a.0) * dx + (p.1 - a.1) * dy) / (dx * dx + dy * dy)).clamp(0.0, 1.0);
        nearest = nearest.min((a.0 + s * dx - p.0).hypot(a.1 + s * dy - p.1));
        if (a.1 > p.1) != (b.1 > p.1) && p.0 < a.0 + (p.1 - a.1) * dx / dy {
            inside = !inside;
        }
    }
    if inside {
        nearest
    } else {
        -nearest
    }
}

/// Asserts the cutter keeps `wall` from every edge of the L, and comes to it: so it neither cuts
/// into the inside corner nor leaves stock along the walls.
fn assert_cuts_to_the_wall(op: &str, op_kind: &str, wall: f64) {
    let pts = cutter_path(&l_program(op), op_kind);
    let p = *pts
        .iter()
        .min_by(|a, b| clearance(**a).total_cmp(&clearance(**b)))
        .unwrap();
    assert!(
        (clearance(p) - wall).abs() < 1e-3,
        "{op_kind}: the cutter at ({:.3}, {:.3}) is {:.3}mm from the wall, not {wall}",
        p.0,
        p.1,
        clearance(p)
    );
}

#[test]
fn an_inside_profile_cuts_around_the_inside_corner_of_an_l() {
    // The L's corners have their centroid on its inside corner, and the inset corner used to be
    // put right there: the cutter's centre on the corner, a full radius into both walls.
    assert_cuts_to_the_wall(
        "profile_inside { tool: finish_6, contour: l_shape, z_top: 0mm, z_bottom: -6mm, \
         step_down: 6mm, speed: 10000 rpm, feed: 1100 mm/min, coolant: flood }",
        "profile_inside",
        3.0,
    );
}

#[test]
fn rest_machining_cuts_around_it_too() {
    assert_cuts_to_the_wall(
        "rest_pocket { tool: finish_6, boundary: l_shape, from_tool: rough_12, z_top: 0mm, \
         z_bottom: -6mm, step_down: 3mm, leave_wall: 0.25mm, speed: 10000 rpm, \
         feed: 1200 mm/min, coolant: flood }",
        "rest_pocket",
        3.25,
    );
}
