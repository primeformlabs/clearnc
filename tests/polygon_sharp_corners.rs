use clearnc::{compile_program_full, motion::Move};

/// A triangle with two 48° corners, counter-clockwise.
const TRIANGLE: [(f64, f64); 3] = [(-45.0, -25.0), (45.0, -25.0), (0.0, 25.0)];

fn triangle_program(op: &str) -> String {
    format!(
        r#"clearnc v1
program "Triangle" {{
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}}
stock {{ form: block, size: (146mm, 96mm, 28mm) }}
tools {{
  tool rough_12 {{ type: flat_end_mill, dia: 12mm, flutes: 3, flute_len: 28mm, reach: 45mm, center_cutting: true }}
  tool finish_6 {{ type: flat_end_mill, dia: 6mm, flutes: 3, flute_len: 24mm, reach: 30mm, center_cutting: true }}
}}
contour triangle {{
  polygon points: [(-45mm, -25mm), (45mm, -25mm), (0mm, 25mm)]
}}
setup "Op 1" (axis: +Z) {{
  workholding {{ type: vise, grip_z: 5mm, jaw_top_z: -24mm }}
  datum {{ x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }}
  safety {{ retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }}
  step "Cut the triangle" {{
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

/// How far inside the triangle `p` is, from its nearest edge: negative outside it.
fn depth_inside(p: (f64, f64)) -> f64 {
    (0..3)
        .map(|k| {
            let (a, b) = (TRIANGLE[k], TRIANGLE[(k + 1) % 3]);
            let (dx, dy) = (b.0 - a.0, b.1 - a.1);
            (dx * (p.1 - a.1) - dy * (p.0 - a.0)) / dx.hypot(dy)
        })
        .fold(f64::INFINITY, f64::min)
}

/// How far `p` is from the triangle, for a point outside it.
fn distance_outside(p: (f64, f64)) -> f64 {
    (0..3)
        .map(|k| {
            let (a, b) = (TRIANGLE[k], TRIANGLE[(k + 1) % 3]);
            let (dx, dy) = (b.0 - a.0, b.1 - a.1);
            let s = (((p.0 - a.0) * dx + (p.1 - a.1) * dy) / (dx * dx + dy * dy)).clamp(0.0, 1.0);
            (a.0 + s * dx - p.0).hypot(a.1 + s * dy - p.1)
        })
        .fold(f64::INFINITY, f64::min)
}

/// The point nearest the material by `clearance`.
fn deepest(pts: &[(f64, f64)], clearance: fn((f64, f64)) -> f64) -> (f64, f64) {
    *pts.iter()
        .min_by(|a, b| clearance(**a).total_cmp(&clearance(**b)))
        .unwrap()
}

#[test]
fn a_pocket_keeps_its_allowance_into_sharp_corners() {
    // A Ø12 cutter leaving 0.25mm keeps its centre 6.25mm inside every edge, right into the 48°
    // corners. The wall pass used to stop short of them, cutting 0.41mm into both walls.
    let src = triangle_program(
        "pocket { tool: rough_12, boundary: triangle, z_top: 0mm, z_bottom: -6mm, step_down: 3mm, \
         step_over: 45%, leave_wall: 0.25mm, leave_floor: 0.15mm, speed: 8000 rpm, \
         feed: 1800 mm/min, coolant: flood }",
    );
    let pts = cutter_path(&src, "pocket");
    let p = deepest(&pts, depth_inside);
    assert!(
        depth_inside(p) >= 6.25 - 1e-3,
        "the cutter at ({:.3}, {:.3}) is {:.3}mm into the allowance",
        p.0,
        p.1,
        6.25 - depth_inside(p)
    );
    // Into each sharp corner as far as the cutter fits: 6.25 / sin(half the corner) from it.
    let reach = 6.25 / (50f64.atan2(45.0) / 2.0).sin();
    for corner in &TRIANGLE[..2] {
        let closest = pts
            .iter()
            .map(|p| (p.0 - corner.0).hypot(p.1 - corner.1))
            .fold(f64::INFINITY, f64::min);
        assert!((closest - reach).abs() < 1e-3, "{closest} from {corner:?}");
    }
}

#[test]
fn an_inside_profile_keeps_clear_of_sharp_corners() {
    let src = triangle_program(
        "profile_inside { tool: finish_6, contour: triangle, z_top: 0mm, z_bottom: -6mm, \
         step_down: 6mm, speed: 10000 rpm, feed: 1100 mm/min, coolant: flood }",
    );
    let p = deepest(&cutter_path(&src, "profile_inside"), depth_inside);
    assert!(
        depth_inside(p) >= 3.0 - 1e-3,
        "the cutter at ({:.3}, {:.3}) is {:.3}mm into the wall",
        p.0,
        p.1,
        3.0 - depth_inside(p)
    );
}

#[test]
fn an_outside_profile_rounds_sharp_corners_without_cutting_into_them() {
    // Around a 48° corner the cutter rolls on an arc about the corner. It used to cut a clamped
    // miter there that came 0.32mm into both faces.
    let src = triangle_program(
        "profile_outside { tool: finish_6, contour: triangle, z_top: 0mm, z_bottom: -6mm, \
         step_down: 6mm, speed: 10000 rpm, feed: 1100 mm/min, coolant: flood }",
    );
    let pts = cutter_path(&src, "profile_outside");
    assert!(pts.iter().all(|&p| depth_inside(p) < 0.0));
    let p = deepest(&pts, distance_outside);
    assert!(
        distance_outside(p) >= 3.0 - 1e-3,
        "the cutter at ({:.3}, {:.3}) is {:.3}mm into the part",
        p.0,
        p.1,
        3.0 - distance_outside(p)
    );
    for corner in &TRIANGLE[..2] {
        let closest = pts
            .iter()
            .map(|p| (p.0 - corner.0).hypot(p.1 - corner.1))
            .fold(f64::INFINITY, f64::min);
        assert!((closest - 3.0).abs() < 1e-3, "{closest} from {corner:?}");
    }
}
