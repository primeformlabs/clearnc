use clearnc::{compile_program_full, motion::Move};

/// A 90 x 50 rectangle with its top-right quarter cut away.
const L_SHAPE: &[(f64, f64)] = &[
    (-45.0, -25.0),
    (45.0, -25.0),
    (45.0, 0.0),
    (0.0, 0.0),
    (0.0, 25.0),
    (-45.0, 25.0),
];

/// A 90 x 50 rectangle with a thin spike of material reaching down into it from the top wall.
const SPIKE: &[(f64, f64)] = &[
    (-45.0, -25.0),
    (45.0, -25.0),
    (45.0, 25.0),
    (5.0, 25.0),
    (0.0, -5.0),
    (-5.0, 25.0),
    (-45.0, 25.0),
];

/// Two 40mm squares joined by a neck 10mm wide, too narrow for a Ø12 cutter.
const DUMBBELL: &[(f64, f64)] = &[
    (-50.0, -20.0),
    (-10.0, -20.0),
    (-10.0, -5.0),
    (10.0, -5.0),
    (10.0, -20.0),
    (50.0, -20.0),
    (50.0, 20.0),
    (10.0, 20.0),
    (10.0, 5.0),
    (-10.0, 5.0),
    (-10.0, 20.0),
    (-50.0, 20.0),
];

/// A 90 x 50 rectangle with a 58 x 34 block of material reaching down into it from the top wall,
/// leaving a U 16mm wide: room for one ring of a Ø12 cutter.
const U_SHAPE: &[(f64, f64)] = &[
    (-45.0, -25.0),
    (45.0, -25.0),
    (45.0, 25.0),
    (29.0, 25.0),
    (29.0, -9.0),
    (-29.0, -9.0),
    (-29.0, 25.0),
    (-45.0, 25.0),
];

const POCKET: &str = "pocket { tool: rough_12, boundary: shape, z_top: 0mm, z_bottom: -6mm, \
    step_down: 3mm, step_over: 45%, leave_wall: 0.25mm, leave_floor: 0.15mm, speed: 8000 rpm, \
    feed: 1800 mm/min, coolant: flood }";

const HELIX_POCKET: &str = "pocket { tool: rough_12, boundary: shape, z_top: 0mm, z_bottom: -6mm, \
    step_down: 3mm, step_over: 45%, leave_wall: 0.25mm, leave_floor: 0.15mm, \
    entry: helix(dia: 8mm), speed: 8000 rpm, feed: 1800 mm/min, coolant: flood }";

fn program(shape: &[(f64, f64)], op: &str) -> String {
    let points: Vec<String> = shape
        .iter()
        .map(|(x, y)| format!("({x}mm, {y}mm)"))
        .collect();
    format!(
        r#"clearnc v1
program "Polygon_Pocket" {{
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}}
stock {{ form: block, size: (146mm, 96mm, 28mm) }}
tools {{
  tool rough_12 {{ type: flat_end_mill, dia: 12mm, flutes: 3, flute_len: 28mm, reach: 45mm, center_cutting: true }}
}}
contour shape {{
  polygon points: [{}]
}}
setup "Op 1" (axis: +Z) {{
  workholding {{ type: vise, grip_z: 5mm, jaw_top_z: -24mm }}
  datum {{ x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }}
  safety {{ retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }}
  step "Cut the shape" {{
    {op}
  }}
}}
"#,
        points.join(", ")
    )
}

fn plan_moves(src: &str) -> Vec<Move> {
    let res = compile_program_full(
        src,
        Some("mitsubishi_m80"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    assert!(res.ok, "{}", res.validation.format_human());
    res.motion_plan.as_ref().unwrap().setups[0].moves.clone()
}

/// Every point the cutter's centre passes through while `op_kind` cuts at the final depth: lines
/// sampled every 0.25mm, arcs every degree.
fn floor_path(src: &str, op_kind: &str) -> Vec<(f64, f64)> {
    let moves = &plan_moves(src);
    let cuts = |m: &Move| {
        m.op_kind == op_kind && matches!(m.kind.as_str(), "linear" | "arc_cw" | "arc_ccw")
    };
    let floor = moves
        .iter()
        .filter(|m| cuts(m))
        .filter_map(|m| m.z)
        .fold(f64::INFINITY, f64::min);
    let mut at = (0.0, 0.0, 0.0);
    let mut pts = Vec::new();
    for m in moves {
        let to = (
            m.x.unwrap_or(at.0),
            m.y.unwrap_or(at.1),
            m.z.unwrap_or(at.2),
        );
        if cuts(m) && (to.2 - floor).abs() < 1e-9 {
            pts.extend(move_points(m, (at.0, at.1), (to.0, to.1)));
        }
        at = to;
    }
    assert!(!pts.is_empty());
    pts
}

/// Each helix the cutter enters by, as the points its centre passes through, every degree.
fn helices(src: &str) -> Vec<Vec<(f64, f64)>> {
    let mut at = (0.0, 0.0, 0.0);
    let mut out = Vec::new();
    for m in &plan_moves(src) {
        let to = (
            m.x.unwrap_or(at.0),
            m.y.unwrap_or(at.1),
            m.z.unwrap_or(at.2),
        );
        if m.kind.starts_with("arc") && (to.2 - at.2).abs() > 1e-9 {
            out.push(move_points(m, (at.0, at.1), (to.0, to.1)));
        }
        at = to;
    }
    out
}

fn move_points(m: &Move, from: (f64, f64), to: (f64, f64)) -> Vec<(f64, f64)> {
    if !m.kind.starts_with("arc") {
        let n = (((to.0 - from.0).hypot(to.1 - from.1) / 0.25).ceil() as usize).max(1);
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

/// How far inside `shape` the point `p` is, from its nearest edge: negative outside it.
fn clearance(shape: &[(f64, f64)], p: (f64, f64)) -> f64 {
    let mut inside = false;
    let mut nearest = f64::INFINITY;
    for k in 0..shape.len() {
        let (a, b) = (shape[k], shape[(k + 1) % shape.len()]);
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

/// Asserts the cutter's centre comes exactly to `wall` from the shape's edges, never nearer.
fn assert_keeps_to_the_wall(shape: &[(f64, f64)], pts: &[(f64, f64)], wall: f64) {
    let p = *pts
        .iter()
        .min_by(|a, b| clearance(shape, **a).total_cmp(&clearance(shape, **b)))
        .unwrap();
    assert!(
        (clearance(shape, p) - wall).abs() < 1e-3,
        "the cutter at ({:.3}, {:.3}) is {:.3}mm from the wall, not {wall}",
        p.0,
        p.1,
        clearance(shape, p)
    );
}

/// Asserts that every point of the floor the cutter's centre could reach is cut: within the
/// cutter's radius of its path.
fn assert_clears_the_floor(shape: &[(f64, f64)], pts: &[(f64, f64)], wall: f64, radius: f64) {
    for i in -100..=100 {
        for j in -60..=60 {
            let q = (i as f64 * 0.5, j as f64 * 0.5);
            if clearance(shape, q) < wall {
                continue;
            }
            let near = pts
                .iter()
                .map(|p| (p.0 - q.0).hypot(p.1 - q.1))
                .fold(f64::INFINITY, f64::min);
            assert!(
                near <= radius + 0.13,
                "({:.1}, {:.1}) is left uncut",
                q.0,
                q.1
            );
        }
    }
}

#[test]
fn a_pocket_in_an_l_keeps_off_its_inside_corner() {
    // Past the arms' half-width, the inner rings used to turn inside out across the inside
    // corner, 3.45mm into the part.
    let pts = floor_path(&program(L_SHAPE, POCKET), "pocket");
    assert_keeps_to_the_wall(L_SHAPE, &pts, 6.25);
    assert_clears_the_floor(L_SHAPE, &pts, 6.25, 6.0);
}

#[test]
fn a_pocket_around_a_thin_spike_keeps_off_it() {
    let pts = floor_path(&program(SPIKE, POCKET), "pocket");
    assert_keeps_to_the_wall(SPIKE, &pts, 6.25);
    assert_clears_the_floor(SPIKE, &pts, 6.25, 6.0);
}

#[test]
fn a_pocket_split_by_a_narrow_neck_clears_both_ends() {
    // The Ø12 cutter can't pass the 10mm neck, so each end is cleared on its own.
    let pts = floor_path(&program(DUMBBELL, POCKET), "pocket");
    assert_keeps_to_the_wall(DUMBBELL, &pts, 6.25);
    assert_clears_the_floor(DUMBBELL, &pts, 6.25, 6.0);
}

#[test]
fn a_helix_into_a_u_shaped_pocket_starts_inside_it() {
    // The helix used to go about the centroid of the ring's corners, which for a U is in the
    // material between its arms.
    let src = program(U_SHAPE, HELIX_POCKET);
    let helices = helices(&src);
    assert!(helices.len() >= 2, "expected multi-turn helices, got {}", helices.len());
    for &p in helices.iter().flatten() {
        assert!(
            clearance(U_SHAPE, p) >= 6.25,
            "the helix comes to ({:.3}, {:.3}), {:.3}mm from the wall",
            p.0,
            p.1,
            clearance(U_SHAPE, p)
        );
    }
    let pts = floor_path(&src, "pocket");
    assert_keeps_to_the_wall(U_SHAPE, &pts, 6.25);
    assert_clears_the_floor(U_SHAPE, &pts, 6.25, 6.0);
}

#[test]
fn each_end_past_a_narrow_neck_gets_its_own_helix() {
    let src = program(DUMBBELL, HELIX_POCKET);
    let pts = floor_path(&src, "pocket");
    assert_keeps_to_the_wall(DUMBBELL, &pts, 6.25);
    assert_clears_the_floor(DUMBBELL, &pts, 6.25, 6.0);
    // Two depths, two ends: the far end is entered by multi-turn helices too, not a plunge.
    assert!(helices(&src).len() >= 4);
}

#[test]
fn an_inside_profile_past_a_narrow_neck_cuts_each_end() {
    let op = "profile_inside { tool: rough_12, contour: shape, z_top: 0mm, z_bottom: -6mm, \
              step_down: 6mm, speed: 8000 rpm, feed: 1800 mm/min, coolant: flood }";
    let pts = floor_path(&program(DUMBBELL, op), "profile_inside");
    assert_keeps_to_the_wall(DUMBBELL, &pts, 6.0);
}
