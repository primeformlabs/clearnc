use clearnc::{compile_program_full, motion::Move};

fn program(contours: &str, op: &str) -> String {
    format!(
        r#"clearnc v1
program "Ramp_And_Slot_Entry" {{
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}}
stock {{ form: block, size: (140mm, 90mm, 26mm) }}
tools {{
  tool em8 {{ type: flat_end_mill, dia: 8mm, flutes: 3, flute_len: 24mm, reach: 40mm, center_cutting: false }}
}}
{contours}
setup "Op 1" (axis: +Z) {{
  workholding {{ type: vise, grip_z: 5mm, jaw_top_z: -22mm }}
  datum {{ x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }}
  safety {{ retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }}
  step "Cut feature" {{
    {op}
  }}
}}
"#
    )
}

struct RampStats {
    ramp_moves: usize,
    max_ramp_deg: f64,
    vertical_plunges_into_stock: usize,
    min_z: f64,
}

fn verify_and_inspect_ramp(src: &str, op_kind: &str, z_top: f64) -> RampStats {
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
    analyze_moves(moves, op_kind, z_top)
}

fn analyze_moves(moves: &[Move], op_kind: &str, z_top: f64) -> RampStats {
    let mut cur = (0.0f64, 0.0f64, 30.0f64);
    let mut ramp_moves = 0usize;
    let mut max_ramp_deg = 0.0f64;
    let mut vertical_plunges_into_stock = 0usize;
    let mut min_z = f64::INFINITY;
    let mut cleared_z = z_top;

    for m in moves {
        let next = (
            m.x.unwrap_or(cur.0),
            m.y.unwrap_or(cur.1),
            m.z.unwrap_or(cur.2),
        );
        if m.op_kind == op_kind && matches!(m.kind.as_str(), "linear" | "arc_cw" | "arc_ccw") {
            let dz = cur.2 - next.2;
            min_z = min_z.min(next.2);
            let dxy = if m.kind.starts_with("arc") {
                let cx = cur.0 + m.i.unwrap_or(0.0);
                let cy = cur.1 + m.j.unwrap_or(0.0);
                let r = (cur.0 - cx).hypot(cur.1 - cy);
                let a0 = (cur.1 - cy).atan2(cur.0 - cx);
                let a1 = (next.1 - cy).atan2(next.0 - cx);
                let mut sweep = if m.kind == "arc_ccw" {
                    (a1 - a0).rem_euclid(std::f64::consts::TAU)
                } else {
                    (a0 - a1).rem_euclid(std::f64::consts::TAU)
                };
                if sweep < 1e-6 {
                    sweep = std::f64::consts::TAU;
                }
                r * sweep
            } else {
                (next.0 - cur.0).hypot(next.1 - cur.1)
            };
            if dz > 1e-6 {
                if dxy < 1e-4 {
                    // Only count vertical plunges that actually enter uncut material below `cleared_z`.
                    if next.2 < cleared_z - 1e-4 {
                        vertical_plunges_into_stock += 1;
                    }
                } else {
                    ramp_moves += 1;
                    max_ramp_deg = max_ramp_deg.max((dz / dxy).atan().to_degrees());
                }
            }
            if dxy >= 1e-4 {
                cleared_z = cleared_z.min(next.2);
            }
        }
        cur = next;
    }

    RampStats {
        ramp_moves,
        max_ramp_deg,
        vertical_plunges_into_stock,
        min_z,
    }
}

#[test]
fn pocket_ramp_entry_emits_bounded_slope_for_rect_circle_and_acute_polygon() {
    let cases = [
        (
            "rect",
            "contour p { rect center: (0mm, 0mm), size: (46mm, 28mm), corner_rad: 4mm }",
            "ramp(angle: 3deg)",
            3.0,
        ),
        (
            "rect_bare",
            "contour p { rect center: (0mm, 0mm), size: (46mm, 28mm), corner_rad: 4mm }",
            "ramp",
            3.0,
        ),
        (
            "circle",
            "contour p { circle center: (0mm, 0mm), dia: 34mm }",
            "ramp(angle: 4deg)",
            4.0,
        ),
        (
            "acute_triangle",
            "contour p { polygon points: [(-26mm, -14mm), (26mm, -14mm), (0mm, 18mm)] }",
            "ramp(angle: 3deg)",
            3.0,
        ),
    ];

    for (label, cont, entry, max_deg) in cases {
        let op = format!(
            "pocket {{ tool: em8, boundary: p, z_top: 0mm, z_bottom: -6mm, step_down: 3mm, \
             step_over: 45%, leave_wall: 0.2mm, leave_floor: 0.1mm, entry: {entry}, \
             speed: 9000 rpm, feed: 1200 mm/min, coolant: flood }}"
        );
        let st = verify_and_inspect_ramp(&program(cont, &op), "pocket", 0.0);
        assert!(
            st.ramp_moves >= 2,
            "{label}: expected ramped descending moves for `entry: {entry}`, got {}",
            st.ramp_moves
        );
        assert_eq!(
            st.vertical_plunges_into_stock, 0,
            "{label}: non-center-cutting cutter plunged vertically into stock with `entry: {entry}`"
        );
        assert!(
            st.max_ramp_deg <= max_deg + 0.05,
            "{label}: ramp slope {:.2}deg exceeded declared {max_deg}deg",
            st.max_ramp_deg
        );
        assert!((st.min_z - (-5.9)).abs() < 1e-3, "{label}: expected floor -5.9, got {}", st.min_z);
    }
}

#[test]
fn pocket_with_island_and_annular_groove_honor_ramp_entry() {
    // 1. Concentric annular O-ring groove with ramp entry
    let ann = program(
        "contour outer { circle center: (0mm, 0mm), dia: 56mm }\n\
         contour inner { circle center: (0mm, 0mm), dia: 32mm }",
        "pocket { tool: em8, boundary: outer, islands: [inner], z_top: 0mm, z_bottom: -4mm, \
         step_down: 2mm, step_over: 45%, entry: ramp(angle: 3deg), speed: 9000 rpm, \
         feed: 1200 mm/min, coolant: flood }",
    );
    let st_ann = verify_and_inspect_ramp(&ann, "pocket", 0.0);
    assert!(st_ann.ramp_moves >= 4, "annular groove should ramp helically");
    assert_eq!(st_ann.vertical_plunges_into_stock, 0);
    assert!(st_ann.max_ramp_deg <= 3.05);

    // 2. Rectangular pocket with circular boss island and ramp entry
    let isl = program(
        "contour outer { rect center: (0mm, 0mm), size: (76mm, 48mm), corner_rad: 4mm }\n\
         contour boss { circle center: (0mm, 0mm), dia: 18mm }",
        "pocket { tool: em8, boundary: outer, islands: [boss], z_top: 0mm, z_bottom: -6mm, \
         step_down: 3mm, step_over: 45%, leave_wall: 0.25mm, entry: ramp(angle: 3deg), \
         speed: 9000 rpm, feed: 1200 mm/min, coolant: flood }",
    );
    let st_isl = verify_and_inspect_ramp(&isl, "pocket", 0.0);
    assert!(st_isl.ramp_moves >= 2, "island pocket should ramp into raster passes");
    assert!(st_isl.max_ramp_deg <= 3.05);
}

#[test]
fn slot_and_level_rough_honor_ramp_and_helix_entry_without_plunging() {
    for entry in ["ramp(angle: 3deg)", "ramp", "helix(dia: 5mm, ramp: 3deg)"] {
        let src = program(
            "",
            &format!(
                "slot {{ tool: em8, path: line from (-25mm, 0mm) to (25mm, 0mm), \
                 z_top: 0mm, z_bottom: -6mm, step_down: 3mm, entry: {entry}, \
                 speed: 8000 rpm, feed: 900 mm/min, coolant: flood }}"
            ),
        );
        let st = verify_and_inspect_ramp(&src, "slot", 0.0);
        assert!(st.ramp_moves >= 2, "slot `entry: {entry}` must emit ramped passes");
        assert_eq!(
            st.vertical_plunges_into_stock, 0,
            "slot `entry: {entry}` plunged vertically into stock"
        );
        assert!(
            st.max_ramp_deg <= 3.05,
            "slot `entry: {entry}` exceeded 3deg slope ({:.2}deg)",
            st.max_ramp_deg
        );
        assert!((st.min_z - (-6.0)).abs() < 1e-3);
    }

    let lr = program(
        "",
        "level_rough { tool: em8, z_top: 0mm, z_bottom: -4mm, entry: ramp(angle: 3deg), \
         speed: 8000 rpm, feed: 1000 mm/min, coolant: flood }",
    );
    let st_lr = verify_and_inspect_ramp(&lr, "level_rough", 0.0);
    assert!(st_lr.ramp_moves >= 1, "level_rough should ramp instead of plunging");
    assert_eq!(st_lr.vertical_plunges_into_stock, 0);
    assert!(st_lr.max_ramp_deg <= 3.05);
}

#[test]
fn l_bracket_complex_acute_relief_uses_ramped_entry_with_zero_gouges() {
    let src = include_str!("../examples/l_bracket_complex_mill3.cnc");
    let res = compile_program_full(
        src,
        Some("mitsubishi_m80"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    assert!(res.ok, "l_bracket compile failed:\n{}", res.validation.format_human());
    let gv = res.gcode_verification.as_ref().expect("gcode_verification");
    assert!(gv.ok && gv.sim_collisions_total == 0 && gv.part_gouges_total == 0);

    // Isolate step 6 (the 48-degree acute triangular relief pocket with `entry: ramp(angle: 3deg)`).
    let step6_moves: Vec<Move> = res
        .motion_plan
        .as_ref()
        .unwrap()
        .setups[0]
        .moves
        .iter()
        .filter(|m| m.step_index == 6)
        .cloned()
        .collect();
    let st = analyze_moves(&step6_moves, "pocket", 0.0);
    assert!(st.ramp_moves >= 10, "expected ramped contour entry in acute_relief, got {}", st.ramp_moves);
    assert_eq!(st.vertical_plunges_into_stock, 0, "acute_relief plunged vertically into stock");
    assert!(st.max_ramp_deg <= 3.05, "acute_relief ramp exceeded 3deg: {:.2}deg", st.max_ramp_deg);
}
