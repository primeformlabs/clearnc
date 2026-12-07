use clearnc::{compile_program_full, motion::Move};

/// Two 44mm squares joined by a 10mm neck: too narrow for a Ø12 cutter.
const DUMBBELL: &[(f64, f64)] = &[
    (-54.0, -22.0),
    (-10.0, -22.0),
    (-10.0, -5.0),
    (10.0, -5.0),
    (10.0, -22.0),
    (54.0, -22.0),
    (54.0, 22.0),
    (10.0, 22.0),
    (10.0, 5.0),
    (-10.0, 5.0),
    (-10.0, 22.0),
    (-54.0, 22.0),
];

/// A 100 x 64 concave L-shaped pocket.
const L_POCKET: &[(f64, f64)] = &[
    (-50.0, -32.0),
    (50.0, -32.0),
    (50.0, 0.0),
    (0.0, 0.0),
    (0.0, 32.0),
    (-50.0, 32.0),
];

/// A hexagonal boss polygon centered at (0, 0), radius 14mm.
const HEX_BOSS: &[(f64, f64)] = &[
    (14.0, 0.0),
    (7.0, 12.124),
    (-7.0, 12.124),
    (-14.0, 0.0),
    (-7.0, -12.124),
    (7.0, -12.124),
];

/// A concave L-shaped boss polygon inside a pocket.
const L_BOSS: &[(f64, f64)] = &[
    (-18.0, -12.0),
    (12.0, -12.0),
    (12.0, -2.0),
    (-6.0, -2.0),
    (-6.0, 12.0),
    (-18.0, 12.0),
];

fn poly_str(pts: &[(f64, f64)]) -> String {
    let items: Vec<String> = pts
        .iter()
        .map(|(x, y)| format!("({x:.3}mm, {y:.3}mm)"))
        .collect();
    format!("polygon points: [{}]", items.join(", "))
}

fn build_program(contours: &str, op: &str) -> String {
    format!(
        r#"clearnc v1
program "Polygon_Rest_Island" {{
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}}
stock {{ form: block, size: (156mm, 106mm, 28mm) }}
tools {{
  tool rough_12 {{ type: flat_end_mill, dia: 12mm, flutes: 3, flute_len: 28mm, reach: 45mm, center_cutting: true }}
  tool rough_10 {{ type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 26mm, reach: 42mm, center_cutting: true }}
}}
{contours}
setup "Op 1" (axis: +Z) {{
  workholding {{ type: vise, grip_z: 5mm, jaw_top_z: -24mm }}
  datum {{ x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }}
  safety {{ retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }}
  step "Cut pocket" {{
    {op}
  }}
}}
"#
    )
}

fn compile_and_sample_floor(src: &str, op_kind: &str) -> (Vec<(f64, f64)>, Vec<Vec<(f64, f64)>>) {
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
        "verification failed (crashes={}, gouges={}): {:?}",
        gv.sim_collisions_total,
        gv.part_gouges_total,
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
    let mut pts = Vec::new();
    let mut helices = Vec::new();
    for m in moves {
        let to = (
            m.x.unwrap_or(at.0),
            m.y.unwrap_or(at.1),
            m.z.unwrap_or(at.2),
        );
        if m.op_kind == op_kind && m.kind.starts_with("arc") && (to.2 - at.2).abs() > 1e-9 {
            helices.push(move_points(m, (at.0, at.1), (to.0, to.1)));
        }
        if cuts(m) && (to.2 - floor).abs() < 1e-9 {
            pts.extend(move_points(m, (at.0, at.1), (to.0, to.1)));
        }
        at = to;
    }
    assert!(!pts.is_empty(), "expected cutting points at floor Z");
    (pts, helices)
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

/// Positive inside `poly`, negative outside.
fn inside_clearance(poly: &[(f64, f64)], p: (f64, f64)) -> f64 {
    let mut inside = false;
    let mut nearest = f64::INFINITY;
    for k in 0..poly.len() {
        let (a, b) = (poly[k], poly[(k + 1) % poly.len()]);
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
        nearest
    } else {
        -nearest
    }
}

#[test]
fn rest_pocket_on_narrow_necked_polygon_clears_both_ends_without_gouging() {
    // Previously rest_pocket followed the corner-offset polyline, crossing the 10mm neck and
    // gouging both walls.
    let contours = format!("contour shape {{ {} }}", poly_str(DUMBBELL));
    let op = "rest_pocket { tool: rough_12, boundary: shape, from_tool: rough_12, z_top: 0mm, \
              z_bottom: -6mm, step_down: 6mm, leave_wall: 0.25mm, speed: 8000 rpm, \
              feed: 1600 mm/min, coolant: flood }";
    let (pts, _) = compile_and_sample_floor(&build_program(&contours, op), "rest_pocket");

    let min_clr = pts
        .iter()
        .map(|&p| inside_clearance(DUMBBELL, p))
        .fold(f64::INFINITY, f64::min);
    assert!(
        min_clr >= 6.25 - 1e-3,
        "rest_pocket encroached on dumbbell wall: min clearance {min_clr:.3}mm"
    );
    // Both left and right lobes must be cut.
    assert!(pts.iter().any(|p| p.0 < -25.0), "left lobe was not cut");
    assert!(pts.iter().any(|p| p.0 > 25.0), "right lobe was not cut");
}

#[test]
fn rest_pocket_clips_wall_pass_around_tight_clearance_island() {
    // Ø18 boss 6mm from right wall of an 80 x 44 pocket with a Ø10 cutter (leave_wall 0.25mm):
    // cutter radius + allowance = 5.25mm, so outer wall pass overlaps the boss's keepout zone.
    let contours = "\
contour outer { rect center: (0mm, 0mm), size: (80mm, 44mm), corner_rad: 4mm }
contour boss  { circle center: (25mm, 0mm), dia: 18mm }";
    let op =
        "rest_pocket { tool: rough_10, boundary: outer, islands: [boss], from_tool: rough_12, \
              z_top: 0mm, z_bottom: -6mm, step_down: 6mm, leave_wall: 0.25mm, speed: 8000 rpm, \
              feed: 1400 mm/min, coolant: flood }";
    let (pts, _) = compile_and_sample_floor(&build_program(contours, op), "rest_pocket");

    // Boss center (25, 0), radius 9mm, required cutter-center clearance = 9 + 5.25 = 14.25mm.
    for &(x, y) in &pts {
        let d_boss = (x - 25.0).hypot(y);
        assert!(
            d_boss >= 14.25 - 1e-3,
            "rest_pocket gouged tight boss at ({x:.3}, {y:.3}), dist={d_boss:.3}mm"
        );
    }
}

#[test]
fn concave_l_polygon_pocket_with_island_clears_interior_and_keeps_helix_safe() {
    // Previously a polygon pocket with islands emitted NO interior raster clearing and NO entry
    // helix, and clipped against a corner-offset polyline.
    let contours = format!(
        "contour l_wall {{ {} }}\ncontour boss {{ circle center: (-24mm, -16mm), dia: 14mm }}",
        poly_str(L_POCKET)
    );
    let op = "pocket { tool: rough_10, boundary: l_wall, islands: [boss], z_top: 0mm, \
              z_bottom: -6mm, step_down: 3mm, step_over: 45%, leave_wall: 0.25mm, \
              leave_floor: 0.15mm, entry: helix(dia: 6mm), speed: 8000 rpm, \
              feed: 1600 mm/min, coolant: flood }";
    let (pts, helices) = compile_and_sample_floor(&build_program(&contours, op), "pocket");

    let keep = 5.25;
    let boss_c = (-24.0, -16.0);
    let boss_r = 7.0;

    // Must have multi-turn helices across both 3mm Z-passes, all clear of both L-walls and boss.
    assert!(helices.len() >= 2, "expected multi-turn helical entries, got {}", helices.len());
    for &p in helices.iter().flatten() {
        assert!(
            inside_clearance(L_POCKET, p) >= keep - 1e-3,
            "helix encroached on L-wall at ({:.3}, {:.3})",
            p.0,
            p.1
        );
        assert!(
            (p.0 - boss_c.0).hypot(p.1 - boss_c.1) >= boss_r + keep - 1e-3,
            "helix encroached on boss at ({:.3}, {:.3})",
            p.0,
            p.1
        );
    }

    // Every floor cutting move must stay clear of L-walls and boss.
    for &p in &pts {
        assert!(
            inside_clearance(L_POCKET, p) >= keep - 1e-3,
            "cut encroached on L-wall at ({:.3}, {:.3}): clr={:.3}mm",
            p.0,
            p.1,
            inside_clearance(L_POCKET, p)
        );
        let d_boss = (p.0 - boss_c.0).hypot(p.1 - boss_c.1);
        assert!(
            d_boss >= boss_r + keep - 1e-3,
            "cut encroached on boss at ({:.3}, {:.3}): dist={d_boss:.3}mm",
            p.0,
            p.1
        );
    }

    // Interior floor of BOTH arms of the L must actually be cleared (not left uncut!).
    for probe in [(-25.0, 14.0), (24.0, -16.0)] {
        let near = pts
            .iter()
            .map(|p| (p.0 - probe.0).hypot(p.1 - probe.1))
            .fold(f64::INFINITY, f64::min);
        assert!(
            near <= 5.0 + 0.15,
            "interior point {probe:?} of L-pocket with island was left uncut (nearest pass {near:.2}mm)"
        );
    }
}

#[test]
fn pocket_with_polygon_island_clears_around_hex_and_concave_bosses() {
    // Previously IslandZone::from_contour returned None for polygon islands, so island_zones
    // became empty and the pocket plowed straight through the polygon boss.
    for (name, boss_pts) in [("hex", HEX_BOSS), ("concave_L", L_BOSS)] {
        let contours = format!(
            "contour wall {{ rect center: (0mm, 0mm), size: (104mm, 64mm), corner_rad: 4mm }}\n\
             contour boss {{ {} }}",
            poly_str(boss_pts)
        );
        let op = "pocket { tool: rough_10, boundary: wall, islands: [boss], z_top: 0mm, \
                  z_bottom: -6mm, step_down: 6mm, step_over: 45%, leave_wall: 0.25mm, \
                  leave_floor: 0.15mm, entry: helix(dia: 6mm), speed: 8000 rpm, \
                  feed: 1600 mm/min, coolant: flood }";
        let (pts, _) = compile_and_sample_floor(&build_program(&contours, op), "pocket");

        let keep = 5.25;
        for &p in &pts {
            let sd_boss = inside_clearance(boss_pts, p);
            assert!(
                sd_boss <= -keep + 1e-3,
                "pocket with {name} polygon island gouged boss at ({:.3}, {:.3}): sd={sd_boss:.3}mm",
                p.0,
                p.1
            );
            assert!(
                p.0.abs() <= 52.0 - keep + 1e-3 && p.1.abs() <= 32.0 - keep + 1e-3,
                "pocket with {name} island gouged outer wall at ({:.3}, {:.3})",
                p.0,
                p.1
            );
        }

        // Open floor on the right side of the boss must be cleared.
        let near = pts
            .iter()
            .map(|p| (p.0 - 34.0).hypot(p.1))
            .fold(f64::INFINITY, f64::min);
        assert!(
            near <= 5.0 + 0.15,
            "open floor next to {name} polygon island was left uncut"
        );
    }
}

#[test]
fn polygon_pocket_with_two_tight_islands_clips_islands_against_each_other_and_walls() {
    // Two bosses 6mm apart (tighter than Ø10 cutter) inside a concave L-pocket, one polygon and one circle.
    let hex_shifted: Vec<(f64, f64)> = HEX_BOSS
        .iter()
        .map(|&(x, y)| (x * 0.5 - 28.0, y * 0.5 - 16.0))
        .collect();
    let contours = format!(
        "contour l_wall {{ {} }}\n\
         contour hex_isl {{ {} }}\n\
         contour circ_isl {{ circle center: (-8mm, -16mm), dia: 14mm }}",
        poly_str(L_POCKET),
        poly_str(&hex_shifted)
    );
    let op =
        "pocket { tool: rough_10, boundary: l_wall, islands: [hex_isl, circ_isl], z_top: 0mm, \
              z_bottom: -6mm, step_down: 6mm, step_over: 45%, leave_wall: 0.25mm, \
              leave_floor: 0.15mm, speed: 8000 rpm, feed: 1600 mm/min, coolant: flood }";
    let (pts, _) = compile_and_sample_floor(&build_program(&contours, op), "pocket");

    let keep = 5.25;
    for &p in &pts {
        assert!(
            inside_clearance(L_POCKET, p) >= keep - 1e-3,
            "cut gouged L-wall at ({:.3}, {:.3})",
            p.0,
            p.1
        );
        assert!(
            inside_clearance(&hex_shifted, p) <= -keep + 1e-3,
            "cut gouged hex island at ({:.3}, {:.3})",
            p.0,
            p.1
        );
        assert!(
            (p.0 + 8.0).hypot(p.1 + 16.0) >= 7.0 + keep - 1e-3,
            "cut gouged circle island at ({:.3}, {:.3})",
            p.0,
            p.1
        );
    }
}

#[test]
fn pocket_with_slot_island_clears_around_tilted_slot_boss() {
    // Previously IslandZone::from_contour returned None for slot islands (`from`/`to`/`width`),
    // so island_zones became empty and the pocket plowed straight through the slot boss.
    let contours = format!(
        "contour l_wall {{ {} }}\n\
         contour rib {{ slot from: (-30mm, -20mm), to: (-14mm, -12mm), width: 10mm }}",
        poly_str(L_POCKET)
    );
    let op = "pocket { tool: rough_10, boundary: l_wall, islands: [rib], z_top: 0mm, \
              z_bottom: -6mm, step_down: 6mm, step_over: 45%, leave_wall: 0.25mm, \
              leave_floor: 0.15mm, entry: helix(dia: 6mm), speed: 8000 rpm, \
              feed: 1600 mm/min, coolant: flood }";
    let (pts, helices) = compile_and_sample_floor(&build_program(&contours, op), "pocket");

    let keep = 5.25;
    let p1 = (-30.0_f64, -20.0_f64);
    let p2 = (-14.0_f64, -12.0_f64);
    let seg_dist = |p: (f64, f64)| -> f64 {
        let dx = p2.0 - p1.0;
        let dy = p2.1 - p1.1;
        let s = (((p.0 - p1.0) * dx + (p.1 - p1.1) * dy) / (dx * dx + dy * dy)).clamp(0.0, 1.0);
        (p1.0 + s * dx - p.0).hypot(p1.1 + s * dy - p.1)
    };
    assert!(helices.len() >= 1, "expected multi-turn helical entry for slot island pocket, got {}", helices.len());
    for &p in pts.iter().chain(helices.iter().flatten()) {
        assert!(
            inside_clearance(L_POCKET, p) >= keep - 1e-3,
            "cut gouged L-wall at ({:.3}, {:.3})",
            p.0,
            p.1
        );
        let d = seg_dist(p);
        assert!(
            d >= 5.0 + keep - 1e-3,
            "cut gouged tilted slot island at ({:.3}, {:.3}): dist={d:.3}mm",
            p.0,
            p.1
        );
    }
    let near = pts
        .iter()
        .map(|p| (p.0 - 24.0).hypot(p.1 + 16.0))
        .fold(f64::INFINITY, f64::min);
    assert!(
        near <= 5.0 + 0.15,
        "open floor of L-pocket with slot island was left uncut"
    );
}

#[test]
fn transformed_polygon_island_pocket_helix_matches_mirror_and_rotation() {
    // Under mirror_x or rotate, the helical entry circle's start point must be transformed in
    // lockstep with `cur_local` so the link to the first raster pass never jumps across a boss.
    let keep = 5.25;

    // 1. Mirror_x emits both `orig` (x < 0) and `mirror_x` (x > 0) copies.
    let left_l: &[(f64, f64)] = &[
        (-68.0, -32.0),
        (-10.0, -32.0),
        (-10.0, 2.0),
        (-36.0, 2.0),
        (-36.0, 32.0),
        (-68.0, 32.0),
    ];
    let left_hex: Vec<(f64, f64)> = HEX_BOSS
        .iter()
        .map(|&(x, y)| (x * 0.45 - 50.0, y * 0.45 - 14.0))
        .collect();
    let contours_mir = format!(
        "contour l_wall {{ {} }}\n\
         contour hex_isl {{ {} }}",
        poly_str(left_l),
        poly_str(&left_hex)
    );
    let op_mir = "apply mirror_x {\n      pocket { tool: rough_10, boundary: l_wall, \
                  islands: [hex_isl], z_top: 0mm, z_bottom: -6mm, step_down: 6mm, \
                  step_over: 45%, leave_wall: 0.25mm, leave_floor: 0.15mm, \
                  entry: helix(dia: 6mm), speed: 8000 rpm, feed: 1600 mm/min, \
                  coolant: flood }\n    }";
    let (pts_mir, helices_mir) =
        compile_and_sample_floor(&build_program(&contours_mir, op_mir), "pocket");
    assert!(helices_mir.len() >= 2, "expected multi-turn helices (orig + mirror_x), got {}", helices_mir.len());
    let right_l: Vec<(f64, f64)> = left_l.iter().map(|&(x, y)| (-x, y)).collect();
    let right_hex: Vec<(f64, f64)> = left_hex.iter().map(|&(x, y)| (-x, y)).collect();
    for &p in pts_mir.iter().chain(helices_mir.iter().flatten()) {
        let (wall, isl) = if p.0 < 0.0 {
            (left_l, left_hex.as_slice())
        } else {
            (right_l.as_slice(), right_hex.as_slice())
        };
        assert!(
            inside_clearance(wall, p) >= keep - 1e-3,
            "mirror_x: cut gouged L-wall at ({:.3}, {:.3})",
            p.0,
            p.1
        );
        assert!(
            inside_clearance(isl, p) <= -keep + 1e-3,
            "mirror_x: cut gouged hex island at ({:.3}, {:.3})",
            p.0,
            p.1
        );
    }

    // 2. Rotate(25deg) transforms both the pocket and its polygon island.
    let hex_shifted: Vec<(f64, f64)> = HEX_BOSS
        .iter()
        .map(|&(x, y)| (x * 0.5 - 24.0, y * 0.5 - 16.0))
        .collect();
    let contours_rot = format!(
        "contour l_wall {{ {} }}\n\
         contour hex_isl {{ {} }}",
        poly_str(L_POCKET),
        poly_str(&hex_shifted)
    );
    let op_rot = "apply rotate(angle: 25deg) {\n      pocket { tool: rough_10, boundary: l_wall, \
                  islands: [hex_isl], z_top: 0mm, z_bottom: -6mm, step_down: 6mm, \
                  step_over: 45%, leave_wall: 0.25mm, leave_floor: 0.15mm, \
                  entry: helix(dia: 6mm), speed: 8000 rpm, feed: 1600 mm/min, \
                  coolant: flood }\n    }";
    let (pts_rot, helices_rot) =
        compile_and_sample_floor(&build_program(&contours_rot, op_rot), "pocket");
    assert!(helices_rot.len() >= 1, "expected multi-turn helix under rotate(25deg), got {}", helices_rot.len());
    let (s, c) = 25f64.to_radians().sin_cos();
    let rot_pt = |(x, y): (f64, f64)| (x * c - y * s, x * s + y * c);
    let tf_wall: Vec<(f64, f64)> = L_POCKET.iter().map(|&p| rot_pt(p)).collect();
    let tf_isl: Vec<(f64, f64)> = hex_shifted.iter().map(|&p| rot_pt(p)).collect();
    for &p in pts_rot.iter().chain(helices_rot.iter().flatten()) {
        assert!(
            inside_clearance(&tf_wall, p) >= keep - 1e-3,
            "rotate_25: cut gouged transformed L-wall at ({:.3}, {:.3})",
            p.0,
            p.1
        );
        assert!(
            inside_clearance(&tf_isl, p) <= -keep + 1e-3,
            "rotate_25: cut gouged transformed hex island at ({:.3}, {:.3})",
            p.0,
            p.1
        );
    }
}
