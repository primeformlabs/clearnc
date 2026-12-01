use clearnc::{compile_program_full, motion::Move};

fn program(contour: &str, op: &str) -> String {
    format!(
        r#"clearnc v1
program "Polygon_Bulge_Arcs" {{
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}}
stock {{ form: block, size: (150mm, 100mm, 26mm) }}
tools {{
  tool em10 {{ type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 26mm, reach: 42mm, center_cutting: true }}
}}
{contour}
setup "Op 1" (axis: +Z) {{
  workholding {{ type: vise, grip_z: 5mm, jaw_top_z: -22mm }}
  datum {{ x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }}
  safety {{ retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }}
  step "Cut bulged contour" {{
    {op}
  }}
}}
"#
    )
}

fn verify_and_collect_floor_moves(src: &str, op_kind: &str) -> Vec<Move> {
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
    let floor = moves
        .iter()
        .filter(|m| m.op_kind == op_kind && matches!(m.kind.as_str(), "linear" | "arc_cw" | "arc_ccw"))
        .filter_map(|m| m.z)
        .fold(f64::INFINITY, f64::min);
    let mut cur_z = 30.0f64;
    let mut out = Vec::new();
    for m in moves {
        let next_z = m.z.unwrap_or(cur_z);
        if m.op_kind == op_kind
            && matches!(m.kind.as_str(), "linear" | "arc_cw" | "arc_ccw")
            && (cur_z - floor).abs() < 1e-6
            && (next_z - floor).abs() < 1e-6
        {
            out.push(m.clone());
        }
        cur_z = next_z;
    }
    assert!(!out.is_empty(), "expected cutting moves at floor Z={floor:.2}");
    out
}

#[test]
fn two_vertex_bulged_circle_emits_true_arcs_for_pocket_and_profiles() {
    // Previously `extract_polygon_xy` dropped 3-element `(x, y, bulge)` tuples completely,
    // leaving 0 vertices and emitting empty toolpaths.
    for (label, bulge) in [("ccw", "1.0"), ("cw", "-1.0")] {
        let cont = format!(
            "contour disc {{ polygon points: [(-18mm, 0mm, {bulge}), (18mm, 0mm, {bulge})] }}"
        );

        // 1. Pocket (Ø10 cutter, 0.25mm wall allowance -> wall ring radius = 18 - 5.25 = 12.75mm)
        let pocket_moves = verify_and_collect_floor_moves(
            &program(
                &cont,
                "pocket { tool: em10, boundary: disc, z_top: 0mm, z_bottom: -6mm, \
                 step_down: 6mm, step_over: 45%, leave_wall: 0.25mm, speed: 8000 rpm, \
                 feed: 1400 mm/min, coolant: flood }",
            ),
            "pocket",
        );
        let arc_moves: Vec<&Move> = pocket_moves
            .iter()
            .filter(|m| m.kind == "arc_ccw")
            .collect();
        assert!(
            arc_moves.len() >= 2,
            "{label}: expected true CCW climb arcs in 2-vertex bulged circle pocket, got {}",
            arc_moves.len()
        );
        let max_arc_r = arc_moves
            .iter()
            .map(|m| m.i.unwrap_or(0.0).hypot(m.j.unwrap_or(0.0)))
            .fold(0.0f64, f64::max);
        assert!(
            (max_arc_r - 12.75).abs() < 1e-3,
            "{label}: expected outer pocket ring arc R=12.75mm, got {max_arc_r:.3}mm"
        );

        // 2. Outside profile (radius = 18 + 5.0 = 23.0mm, CW climb)
        let out_moves = verify_and_collect_floor_moves(
            &program(
                &cont,
                "profile_outside { tool: em10, contour: disc, z_top: 0mm, z_bottom: -6mm, \
                 step_down: 6mm, speed: 8000 rpm, feed: 1400 mm/min, coolant: flood }",
            ),
            "profile_outside",
        );
        let cw_arcs: Vec<&Move> = out_moves.iter().filter(|m| m.kind == "arc_cw").collect();
        assert_eq!(
            cw_arcs.len(),
            2,
            "{label}: expected 2 exact CW semicircular arcs on 2-vertex bulged circle profile_outside"
        );
        for m in cw_arcs {
            let r = m.i.unwrap_or(0.0).hypot(m.j.unwrap_or(0.0));
            assert!((r - 23.0).abs() < 1e-3, "{label}: expected R=23.0mm, got {r:.3}mm");
        }
    }
}

#[test]
fn d_shape_bulged_polygon_cuts_exact_semicircular_arc_not_dropped_triangle() {
    // Straight left/top/bottom + semicircular right end centered at (10, 0), R = 16mm.
    let cont = "contour d_shape { polygon points: [(-22mm, -16mm), (10mm, -16mm, 1.0), (10mm, 16mm), (-22mm, 16mm)] }";

    // Inside profile (em10, R = 16 - 5 = 11mm)
    let in_moves = verify_and_collect_floor_moves(
        &program(
            cont,
            "profile_inside { tool: em10, contour: d_shape, z_top: 0mm, z_bottom: -6mm, \
             step_down: 6mm, speed: 8000 rpm, feed: 1400 mm/min, coolant: flood }",
        ),
        "profile_inside",
    );
    let in_arcs: Vec<&Move> = in_moves.iter().filter(|m| m.kind == "arc_ccw").collect();
    assert_eq!(in_arcs.len(), 1, "expected 1 exact semicircular arc inside D-shape");
    let r_in = in_arcs[0].i.unwrap_or(0.0).hypot(in_arcs[0].j.unwrap_or(0.0));
    assert!((r_in - 11.0).abs() < 1e-3, "expected D-shape inside arc R=11.0mm, got {r_in:.3}mm");

    // Outside profile (em10, R = 16 + 5 = 21mm semicircle + two R=5mm corner arcs at left corners)
    let out_moves = verify_and_collect_floor_moves(
        &program(
            cont,
            "profile_outside { tool: em10, contour: d_shape, z_top: 0mm, z_bottom: -6mm, \
             step_down: 6mm, speed: 8000 rpm, feed: 1400 mm/min, coolant: flood }",
        ),
        "profile_outside",
    );
    let out_arcs: Vec<f64> = out_moves
        .iter()
        .filter(|m| m.kind == "arc_cw")
        .map(|m| m.i.unwrap_or(0.0).hypot(m.j.unwrap_or(0.0)))
        .collect();
    assert!(
        out_arcs.iter().any(|&r| (r - 21.0).abs() < 1e-3),
        "expected exact R=21.0mm semicircular outer arc on D-shape, got arcs {out_arcs:?}"
    );

    // Pocket clears the entire D-shape interior including the semicircular end.
    let pocket_moves = verify_and_collect_floor_moves(
        &program(
            cont,
            "pocket { tool: em10, boundary: d_shape, z_top: 0mm, z_bottom: -6mm, \
             step_down: 6mm, step_over: 45%, leave_wall: 0.25mm, speed: 8000 rpm, \
             feed: 1400 mm/min, coolant: flood }",
        ),
        "pocket",
    );
    assert!(
        pocket_moves.iter().any(|m| m.kind == "arc_ccw"),
        "expected true arcs in D-shape pocket rings"
    );
}

#[test]
fn concave_and_non_tangent_bulged_polygons_pass_pocket_and_outside_profile() {
    // 1. Saddle shape with a concave inward arc (bulge = -0.35) along the top edge.
    let saddle = "contour saddle { polygon points: [(-34mm, -18mm), (34mm, -18mm), (34mm, 20mm, -0.35), (-34mm, 20mm)] }";
    let saddle_pocket = verify_and_collect_floor_moves(
        &program(
            saddle,
            "pocket { tool: em10, boundary: saddle, z_top: 0mm, z_bottom: -6mm, \
             step_down: 6mm, step_over: 45%, leave_wall: 0.25mm, speed: 8000 rpm, \
             feed: 1400 mm/min, coolant: flood }",
        ),
        "pocket",
    );
    assert!(
        saddle_pocket.iter().any(|m| m.kind.starts_with("arc")),
        "expected true arc along concave saddle pocket wall"
    );

    let saddle_out = verify_and_collect_floor_moves(
        &program(
            saddle,
            "profile_outside { tool: em10, contour: saddle, z_top: 0mm, z_bottom: -6mm, \
             step_down: 6mm, speed: 8000 rpm, feed: 1400 mm/min, coolant: flood }",
        ),
        "profile_outside",
    );
    assert!(
        saddle_out.iter().any(|m| m.kind == "arc_ccw"),
        "expected true concave arc (CCW on CW outer climb pass) on saddle profile_outside"
    );

    // 2. Two-vertex lens / eye shape (non-tangent arcs meeting at sharp cusps, bulge = 0.5).
    let lens = "contour lens { polygon points: [(-30mm, 0mm, 0.5), (30mm, 0mm, 0.5)] }";
    let lens_pocket = verify_and_collect_floor_moves(
        &program(
            lens,
            "pocket { tool: em10, boundary: lens, z_top: 0mm, z_bottom: -6mm, \
             step_down: 6mm, step_over: 45%, speed: 8000 rpm, feed: 1400 mm/min, coolant: flood }",
        ),
        "pocket",
    );
    assert!(
        lens_pocket.iter().any(|m| m.kind == "arc_ccw"),
        "expected true trimmed arcs in sharp-cusp lens pocket"
    );

    let lens_out = verify_and_collect_floor_moves(
        &program(
            lens,
            "profile_outside { tool: em10, contour: lens, z_top: 0mm, z_bottom: -6mm, \
             step_down: 6mm, speed: 8000 rpm, feed: 1400 mm/min, coolant: flood }",
        ),
        "profile_outside",
    );
    let out_arcs: Vec<&Move> = lens_out.iter().filter(|m| m.kind == "arc_cw").collect();
    assert_eq!(
        out_arcs.len(),
        4,
        "expected 2 lens body arcs + 2 cusp corner arcs on lens profile_outside"
    );
}

#[test]
fn bulged_polygon_preserves_climb_arcs_under_mirror_x_and_rotation() {
    // Left-half D-shape so `apply mirror_x` creates non-overlapping left & right pockets.
    let cont = "contour d_left { polygon points: [(-56mm, -14mm), (-26mm, -14mm, 1.0), (-26mm, 14mm), (-56mm, 14mm)] }";
    let mir_moves = verify_and_collect_floor_moves(
        &program(
            cont,
            "apply mirror_x {\n      pocket { tool: em10, boundary: d_left, z_top: 0mm, \
             z_bottom: -6mm, step_down: 6mm, step_over: 45%, leave_wall: 0.25mm, \
             speed: 8000 rpm, feed: 1400 mm/min, coolant: flood }\n    }",
        ),
        "pocket",
    );
    assert!(
        mir_moves.iter().filter(|m| m.kind == "arc_ccw").count() >= 2,
        "mirrored bulged pockets must keep CCW climb arcs on both copies"
    );

    let rot_moves = verify_and_collect_floor_moves(
        &program(
            "contour d_shape { polygon points: [(-22mm, -16mm), (10mm, -16mm, 1.0), (10mm, 16mm), (-22mm, 16mm)] }",
            "apply rotate(angle: 30deg) {\n      profile_outside { tool: em10, contour: d_shape, \
             z_top: 0mm, z_bottom: -6mm, step_down: 6mm, speed: 8000 rpm, feed: 1400 mm/min, \
             coolant: flood }\n    }",
        ),
        "profile_outside",
    );
    assert!(
        rot_moves.iter().any(|m| m.kind == "arc_cw"
            && (m.i.unwrap_or(0.0).hypot(m.j.unwrap_or(0.0)) - 21.0).abs() < 1e-3),
        "rotated D-shape profile_outside must preserve exact R=21mm CW arc"
    );
}

#[test]
fn pinched_peanut_bulged_pocket_falls_back_to_multi_lobe_inset_without_gouging() {
    // Two 30mm-tall lobes joined by a 9.6mm waist formed by opposing concave arcs
    // (chord 24mm, bulge -0.85 -> sagitta 10.2mm each side, narrower than the Ø10 cutter):
    // single-loop curve offsetting crosses at the waist and cleanly falls back to exact multi-lobe inset.
    let cont = "contour peanut { polygon points: [\
        (-42mm, -15mm), (-12mm, -15mm, -0.85), (12mm, -15mm), (42mm, -15mm), \
        (42mm, 15mm), (12mm, 15mm, -0.85), (-12mm, 15mm), (-42mm, 15mm)\
    ] }";
    let moves = verify_and_collect_floor_moves(
        &program(
            cont,
            "pocket { tool: em10, boundary: peanut, z_top: 0mm, z_bottom: -6mm, \
             step_down: 6mm, step_over: 45%, leave_wall: 0.25mm, speed: 8000 rpm, \
             feed: 1400 mm/min, coolant: flood }",
        ),
        "pocket",
    );
    // Both left (x < -15) and right (x > +15) lobes must be cleared with 0 gouges.
    assert!(moves.iter().any(|m| m.x.is_some_and(|x| x < -20.0)), "left lobe of peanut pocket was not cleared");
    assert!(moves.iter().any(|m| m.x.is_some_and(|x| x > 20.0)), "right lobe of peanut pocket was not cleared");

    // Bulged D-shape island inside a rectangular pocket must be avoided cleanly with true arcs.
    let island_src = program(
        "contour outer { rect center: (0mm, 0mm), size: (96mm, 60mm), corner_rad: 4mm }\n\
         contour d_boss { polygon points: [(-12mm, -10mm), (4mm, -10mm, 1.0), (4mm, 10mm), (-12mm, 10mm)] }",
        "pocket { tool: em10, boundary: outer, islands: [d_boss], z_top: 0mm, z_bottom: -6mm, \
         step_down: 6mm, step_over: 45%, leave_wall: 0.25mm, speed: 8000 rpm, \
         feed: 1400 mm/min, coolant: flood }",
    );
    let isl_moves = verify_and_collect_floor_moves(&island_src, "pocket");
    assert!(
        isl_moves.iter().any(|m| m.kind == "arc_cw"
            && (m.i.unwrap_or(0.0).hypot(m.j.unwrap_or(0.0)) - 15.25).abs() < 1e-2),
        "expected exact R=15.25mm CW island perimeter arc around bulged D-shape boss"
    );
}
