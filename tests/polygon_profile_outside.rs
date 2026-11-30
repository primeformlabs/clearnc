use clearnc::{compile_program_full, motion::Move};

/// A 90 x 50 block with a 10mm-wide, 25mm-deep notch cut into its top edge: narrower than a Ø12 cutter.
const U_NOTCH: &[(f64, f64)] = &[
    (-45.0, -25.0),
    (45.0, -25.0),
    (45.0, 25.0),
    (5.0, 25.0),
    (5.0, 0.0),
    (-5.0, 0.0),
    (-5.0, 25.0),
    (-45.0, 25.0),
];

/// A 90 x 50 block with a shallow 4mm x 2mm V-notch on its top edge.
/// Corner-by-corner offsetting reverses the notch edges into a self-intersecting bow-tie above the top edge.
const SHALLOW_V_NOTCH: &[(f64, f64)] = &[
    (-45.0, -25.0),
    (45.0, -25.0),
    (45.0, 25.0),
    (2.0, 25.0),
    (0.0, 23.0),
    (-2.0, 25.0),
    (-45.0, 25.0),
];

/// A C-clamp (90 x 50 outer) with a 10mm mouth on the top opening into a 44 x 28 interior cavity:
/// a Ø12 cutter cannot pass the mouth, so the outer boundary bridges across it while the cavity
/// becomes a separate closed loop.
const C_CLAMP: &[(f64, f64)] = &[
    (-45.0, -25.0),
    (45.0, -25.0),
    (45.0, 25.0),
    (5.0, 25.0),
    (5.0, 14.0),
    (22.0, 14.0),
    (22.0, -14.0),
    (-22.0, -14.0),
    (-22.0, 14.0),
    (-5.0, 14.0),
    (-5.0, 25.0),
    (-45.0, 25.0),
];

/// Two prongs separated by a narrow 8mm angled slot, given clockwise to verify orientation invariance.
const FORK_CW: &[(f64, f64)] = &[
    (-40.0, -20.0),
    (-40.0, 22.0),
    (-4.0, 22.0),
    (-6.0, -4.0),
    (6.0, -4.0),
    (4.0, 22.0),
    (40.0, 22.0),
    (40.0, -20.0),
];

fn program(shape: &[(f64, f64)], op: &str, wrapper: Option<&str>) -> String {
    let points: Vec<String> = shape
        .iter()
        .map(|(x, y)| format!("({x:.3}mm, {y:.3}mm)"))
        .collect();
    let step_body = match wrapper {
        Some(w) => format!("{w} {{\n      {op}\n    }}"),
        None => op.to_string(),
    };
    format!(
        r#"clearnc v1
program "Polygon_Profile_Outside" {{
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
  step "Cut the outside profile" {{
    {step_body}
  }}
}}
"#,
        points.join(", ")
    )
}

fn compile_and_extract_loops(src: &str, op_kind: &str) -> Vec<Vec<(f64, f64)>> {
    let res = compile_program_full(
        src,
        Some("mitsubishi_m80"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    assert!(res.ok, "compile failed:\n{}", res.validation.format_human());
    let gv = res
        .gcode_verification
        .as_ref()
        .expect("gcode_verification missing");
    assert!(
        gv.ok && gv.sim_collisions_total == 0 && gv.part_gouges_total == 0,
        "verification failed: {:?}",
        gv.issues
    );

    let moves = &res.motion_plan.as_ref().unwrap().setups[0].moves;
    let cuts = |m: &Move| {
        m.op_kind == op_kind && matches!(m.kind.as_str(), "linear" | "arc_cw" | "arc_ccw")
    };
    let floor = moves
        .iter()
        .filter(|m| cuts(m))
        .filter_map(|m| m.z)
        .fold(f64::INFINITY, f64::min);

    let mut at = (0.0, 0.0, 30.0);
    let mut loops: Vec<Vec<(f64, f64)>> = Vec::new();
    let mut cur: Vec<(f64, f64)> = Vec::new();
    for m in moves {
        let to = (
            m.x.unwrap_or(at.0),
            m.y.unwrap_or(at.1),
            m.z.unwrap_or(at.2),
        );
        if cuts(m) && (to.2 - floor).abs() < 1e-9 && (at.2 - floor).abs() < 1e-9 {
            let pts = move_points(m, (at.0, at.1), (to.0, to.1));
            if cur.is_empty() {
                cur.extend(pts);
            } else {
                cur.extend(pts.into_iter().skip(1));
            }
        } else if !cur.is_empty() {
            loops.push(std::mem::take(&mut cur));
        }
        at = to;
    }
    if !cur.is_empty() {
        loops.push(cur);
    }
    assert!(!loops.is_empty(), "expected at least one cutting loop");
    loops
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

/// Signed distance outside `shape`: positive outside, negative inside.
fn outside_clearance(shape: &[(f64, f64)], p: (f64, f64)) -> f64 {
    let mut inside = false;
    let mut nearest = f64::INFINITY;
    for k in 0..shape.len() {
        let (a, b) = (shape[k], shape[(k + 1) % shape.len()]);
        let (dx, dy) = (b.0 - a.0, b.1 - a.1);
        let len2 = dx * dx + dy * dy;
        let s = if len2 < 1e-18 {
            0.0
        } else {
            (((p.0 - a.0) * dx + (p.1 - a.1) * dy) / len2).clamp(0.0, 1.0)
        };
        nearest = nearest.min((a.0 + s * dx - p.0).hypot(a.1 + s * dy - p.1));
        if (a.1 > p.1) != (b.1 > p.1) && p.0 < a.0 + (p.1 - a.1) * dx / dy {
            inside = !inside;
        }
    }
    if inside {
        -nearest
    } else {
        nearest
    }
}

fn signed_area2(pts: &[(f64, f64)]) -> f64 {
    (0..pts.len())
        .map(|k| {
            let j = (k + 1) % pts.len();
            pts[k].0 * pts[j].1 - pts[j].0 * pts[k].1
        })
        .sum()
}

fn assert_keeps_outside(shape: &[(f64, f64)], loops: &[Vec<(f64, f64)>], wall: f64) {
    let all_pts: Vec<(f64, f64)> = loops.iter().flatten().copied().collect();
    let p = *all_pts
        .iter()
        .min_by(|a, b| outside_clearance(shape, **a).total_cmp(&outside_clearance(shape, **b)))
        .unwrap();
    let c = outside_clearance(shape, p);
    assert!(
        (c - wall).abs() < 1e-3,
        "cutter at ({:.3}, {:.3}) is {:.3}mm outside the part, expected {wall}",
        p.0,
        p.1,
        c
    );
}

#[test]
fn outside_profile_bridges_a_narrow_notch_without_gouging() {
    // A 10mm notch with a Ø12 cutter leaving 0.25mm (d = 6.25mm): corner-by-corner offsetting
    // used to invert the notch walls and gouge straight through both sides of the notch.
    let op = "profile_outside { tool: rough_12, contour: shape, z_top: 0mm, z_bottom: -6mm, \
              step_down: 6mm, leave_wall: 0.25mm, speed: 8000 rpm, feed: 1600 mm/min, coolant: flood }";
    let loops = compile_and_extract_loops(&program(U_NOTCH, op, None), "profile_outside");
    assert_eq!(loops.len(), 1);
    assert_keeps_outside(U_NOTCH, &loops, 6.25);

    // Climb milling outside must go clockwise (negative signed area).
    assert!(
        signed_area2(&loops[0]) < 0.0,
        "outer loop should be CW for climb milling"
    );

    // The cutter should dip into the 10mm notch to the exact mouth bridge at y = 25 + sqrt(6.25^2 - 5^2).
    let expected_bridge_y = 25.0 + (6.25_f64 * 6.25 - 25.0).sqrt();
    let bridge = loops[0]
        .iter()
        .filter(|p| p.0.abs() < 0.5 && p.1 > 20.0)
        .map(|p| p.1)
        .fold(f64::INFINITY, f64::min);
    assert!(
        (bridge - expected_bridge_y).abs() < 0.05,
        "expected bridge near y={expected_bridge_y:.3}, got {bridge:.3}"
    );
}

#[test]
fn outside_profile_over_a_shallow_v_notch_has_no_bowtie_loop() {
    // Corner-by-corner offsetting kept >= 6mm clearance everywhere on this shallow 4mm x 2mm
    // V-notch, yet inverted the notch edges into a self-intersecting bow-tie above the top wall.
    let op = "profile_outside { tool: rough_12, contour: shape, z_top: 0mm, z_bottom: -6mm, \
              step_down: 6mm, speed: 8000 rpm, feed: 1600 mm/min, coolant: flood }";
    let loops = compile_and_extract_loops(&program(SHALLOW_V_NOTCH, op, None), "profile_outside");
    assert_eq!(loops.len(), 1);
    assert_keeps_outside(SHALLOW_V_NOTCH, &loops, 6.0);

    // Along the top edge (y > 28, climbing CW = moving left-to-right), X must never reverse backward.
    let top_xs: Vec<f64> = loops[0]
        .iter()
        .filter(|p| p.1 > 28.0 && p.0.abs() < 40.0)
        .map(|p| p.0)
        .collect();
    assert!(top_xs.len() > 20);
    for w in top_xs.windows(2) {
        assert!(
            w[1] >= w[0] - 1e-4,
            "bow-tie reversal along top edge: x jumped backward from {:.3} to {:.3}",
            w[0],
            w[1]
        );
    }
}

#[test]
fn outside_profile_of_a_c_clamp_bridges_mouth_and_cuts_interior_cavity() {
    // 10mm mouth opening into a 44 x 28 cavity with a Ø12 cutter (d = 6mm):
    // loop 0 cuts the outer silhouette CW (climb), loop 1 cuts the enclosed cavity CCW (climb).
    let op = "profile_outside { tool: rough_12, contour: shape, z_top: 0mm, z_bottom: -6mm, \
              step_down: 6mm, speed: 8000 rpm, feed: 1600 mm/min, coolant: flood }";
    let loops = compile_and_extract_loops(&program(C_CLAMP, op, None), "profile_outside");
    assert_eq!(loops.len(), 2, "expected outer loop + enclosed cavity loop");
    assert_keeps_outside(C_CLAMP, &loops, 6.0);
    assert!(
        signed_area2(&loops[0]) < 0.0,
        "outer silhouette must be CW (climb)"
    );
    assert!(
        signed_area2(&loops[1]) > 0.0,
        "interior cavity loop must be CCW (climb)"
    );
}

#[test]
fn outside_profile_handles_cw_polygons_mirror_and_rotation() {
    let op = "profile_outside { tool: rough_12, contour: shape, z_top: 0mm, z_bottom: -6mm, \
              step_down: 6mm, speed: 8000 rpm, feed: 1600 mm/min, coolant: flood }";

    // Plain clockwise polygon with an 8mm slot
    let loops_plain = compile_and_extract_loops(&program(FORK_CW, op, None), "profile_outside");
    assert_keeps_outside(FORK_CW, &loops_plain, 6.0);

    // Mirrored across X (flips reflection; climb direction must stay preserved)
    let mirrored: Vec<(f64, f64)> = FORK_CW.iter().map(|&(x, y)| (-x, y)).collect();
    let loops_mir = compile_and_extract_loops(
        &program(FORK_CW, op, Some("apply mirror_x")),
        "profile_outside",
    );
    assert_keeps_outside(&mirrored, &loops_mir, 6.0);
    assert!(
        signed_area2(&loops_mir[0]) < 0.0,
        "mirrored outer loop must remain CW for climb milling"
    );

    // Rotated 25°
    let rad = 25f64.to_radians();
    let (s, c) = rad.sin_cos();
    let rotated: Vec<(f64, f64)> = FORK_CW
        .iter()
        .map(|&(x, y)| (x * c - y * s, x * s + y * c))
        .collect();
    let loops_rot = compile_and_extract_loops(
        &program(FORK_CW, op, Some("apply rotate(angle: 25deg)")),
        "profile_outside",
    );
    assert_keeps_outside(&rotated, &loops_rot, 6.0);
}

#[test]
fn outside_profile_random_star_polygons_never_gouge() {
    // Deterministic LCG generating 60 varied non-convex star-shaped polygons with tight notches and spikes.
    let mut seed: u64 = 0x5EED_CAFE_1234_5678;
    let mut next_f64 = || -> f64 {
        seed = seed
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        ((seed >> 11) as f64) / ((1u64 << 53) as f64)
    };
    let op = "profile_outside { tool: rough_12, contour: shape, z_top: 0mm, z_bottom: -6mm, \
              step_down: 6mm, speed: 8000 rpm, feed: 1600 mm/min, coolant: flood }";

    for case in 0..60 {
        let n = 6 + (case % 9);
        let mut pts = Vec::with_capacity(n);
        for k in 0..n {
            let ang = (k as f64) * std::f64::consts::TAU / (n as f64) + (next_f64() - 0.5) * 0.25;
            let r = if k % 2 == 0 {
                22.0 + next_f64() * 18.0
            } else {
                7.0 + next_f64() * 15.0
            };
            pts.push((
                (r * ang.cos() * 10.0).round() / 10.0,
                (r * ang.sin() * 10.0).round() / 10.0,
            ));
        }
        let loops = compile_and_extract_loops(&program(&pts, op, None), "profile_outside");
        assert_keeps_outside(&pts, &loops, 6.0);
    }
}

#[test]
fn outside_profile_exact_pinch_notch_and_mouth_width_equals_cutter_dia() {
    // Exact-tangency case: notch/mouth width == 2 * d == 12.0mm with a Ø12 cutter (d = 6.0mm).
    let exact_notch: &[(f64, f64)] = &[
        (-45.0, -25.0),
        (45.0, -25.0),
        (45.0, 25.0),
        (6.0, 25.0),
        (6.0, 0.0),
        (-6.0, 0.0),
        (-6.0, 25.0),
        (-45.0, 25.0),
    ];
    let exact_c_clamp: &[(f64, f64)] = &[
        (-45.0, -25.0),
        (45.0, -25.0),
        (45.0, 25.0),
        (6.0, 25.0),
        (6.0, 14.0),
        (22.0, 14.0),
        (22.0, -14.0),
        (-22.0, -14.0),
        (-22.0, 14.0),
        (-6.0, 14.0),
        (-6.0, 25.0),
        (-45.0, 25.0),
    ];
    let op = "profile_outside { tool: rough_12, contour: shape, z_top: 0mm, z_bottom: -6mm, \
              step_down: 6mm, speed: 8000 rpm, feed: 1600 mm/min, coolant: flood }";

    let loops_notch = compile_and_extract_loops(&program(exact_notch, op, None), "profile_outside");
    assert_eq!(loops_notch.len(), 1, "expected 1 outer loop for exact-pinch notch");
    assert_keeps_outside(exact_notch, &loops_notch, 6.0);
    assert!(
        signed_area2(&loops_notch[0]) < 0.0,
        "exact-pinch notch outer loop must remain CW for climb milling"
    );
    let min_x = loops_notch[0].iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
    let max_x = loops_notch[0].iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
    assert!(min_x < -50.5 && max_x > 50.5, "exact-pinch notch outer loop was truncated: x in [{min_x:.2}, {max_x:.2}]");

    let loops_c = compile_and_extract_loops(&program(exact_c_clamp, op, None), "profile_outside");
    assert!(
        !loops_c.is_empty(),
        "expected outer silhouette loop for exact-pinch C-clamp"
    );
    assert_keeps_outside(exact_c_clamp, &loops_c, 6.0);
    assert!(
        signed_area2(&loops_c[0]) < 0.0,
        "exact-pinch C-clamp outer loop must remain CW for climb milling"
    );
    let c_min_x = loops_c[0].iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
    let c_max_x = loops_c[0].iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
    assert!(c_min_x < -50.5 && c_max_x > 50.5, "exact-pinch C-clamp outer loop was truncated: x in [{c_min_x:.2}, {c_max_x:.2}]");
    // Ensure the interior cavity was also reached (either joined through the exact-fit mouth or as a second loop).
    let reached_cavity = loops_c
        .iter()
        .flatten()
        .any(|p| p.0.abs() < 17.0 && p.1.abs() < 9.0);
    assert!(reached_cavity, "exact-pinch C-clamp interior cavity was dropped");
}
