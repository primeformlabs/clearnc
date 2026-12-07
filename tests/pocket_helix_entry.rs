use clearnc::{compile_program_full, motion::Move};

fn program(contour: &str, tool_extra: &str, op: &str) -> String {
    format!(
        r#"clearnc v1
program "Pocket_Helix_Entry" {{
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}}
stock {{ form: block, size: (140mm, 90mm, 26mm) }}
tools {{
  tool em {{ type: flat_end_mill, dia: 8mm, flutes: 3, flute_len: 24mm, reach: 40mm{tool_extra} }}
}}
{contour}
setup "Op 1" (axis: +Z) {{
  workholding {{ type: vise, grip_z: 5mm, jaw_top_z: -22mm }}
  datum {{ x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }}
  safety {{ retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }}
  step "Cut pocket" {{
    {op}
  }}
}}
"#
    )
}

fn verify_and_collect_helices(src: &str) -> Vec<Move> {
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
    let mut cur_z = 30.0f64;
    let mut helices = Vec::new();
    for m in moves {
        let next_z = m.z.unwrap_or(cur_z);
        if m.op_kind == "pocket" && m.kind.starts_with("arc") && (next_z - cur_z).abs() > 1e-6 {
            helices.push(m.clone());
        }
        cur_z = next_z;
    }
    helices
}

#[test]
fn bare_entry_helix_emits_helical_entry_instead_of_plunging() {
    // Previously `entry: helix` (without parentheses) passed CNC-M01 validation for a
    // non-center-cutting cutter yet silently compiled as a vertical plunge.
    let src = program(
        "contour p { rect center: (0mm, 0mm), size: (44mm, 30mm), corner_rad: 4mm }",
        ", center_cutting: false",
        "pocket { tool: em, boundary: p, z_top: 0mm, z_bottom: -6mm, step_down: 3mm, \
         step_over: 45%, entry: helix, speed: 9000 rpm, feed: 1200 mm/min, coolant: flood }",
    );
    let helices = verify_and_collect_helices(&src);
    assert!(
        helices.len() >= 2,
        "expected multi-turn helical entries (>= 2 helical arcs) for bare `entry: helix`, got {}",
        helices.len()
    );

    // Same for a pocket with an island
    let src_isl = program(
        "contour p { rect center: (0mm, 0mm), size: (60mm, 40mm), corner_rad: 4mm }\n\
         contour b { circle center: (0mm, 0mm), dia: 12mm }",
        ", center_cutting: false",
        "pocket { tool: em, boundary: p, islands: [b], z_top: 0mm, z_bottom: -6mm, \
         step_down: 3mm, step_over: 45%, entry: helix, speed: 9000 rpm, feed: 1200 mm/min, \
         coolant: flood }",
    );
    let helices_isl = verify_and_collect_helices(&src_isl);
    assert!(
        helices_isl.len() >= 2,
        "expected multi-turn helical entries (>= 2 helical arcs) for island pocket with bare `entry: helix`, got {}",
        helices_isl.len()
    );
}

#[test]
fn helix_radius_is_clamped_to_fit_narrow_slot_rect_and_circle_pockets() {
    // Ø8 cutter (radius 4mm) + 0.25mm leave_wall = 4.25mm clearance.
    // A 12mm-wide slot/rect/circle leaves only 1.75mm radial room for a helix, so an oversized
    // `helix(dia: 7mm)` (r = 3.5mm) or bare `entry: helix` (default r = 3.2mm) used to gouge
    // both walls by >1.4mm.
    let shapes = [
        (
            "slot",
            "contour p { slot center: (0mm, 0mm), length: 34mm, width: 12mm, angle: 0deg }",
        ),
        (
            "rect",
            "contour p { rect center: (0mm, 0mm), size: (36mm, 12mm), corner_rad: 2mm }",
        ),
        (
            "circle",
            "contour p { circle center: (0mm, 0mm), dia: 12mm }",
        ),
    ];
    for (label, contour) in shapes {
        for entry in ["helix", "helix(dia: 7mm)"] {
            let op = format!(
                "pocket {{ tool: em, boundary: p, z_top: 0mm, z_bottom: -6mm, step_down: 3mm, \
                 step_over: 45%, leave_wall: 0.25mm, entry: {entry}, speed: 9000 rpm, \
                 feed: 1200 mm/min, coolant: flood }}"
            );
            let helices =
                verify_and_collect_helices(&program(contour, ", center_cutting: true", &op));
            assert!(
                helices.len() >= 2,
                "expected multi-turn clamped helices (>= 2 arcs) for narrow {label} with entry: {entry}, got {}",
                helices.len()
            );
            for h in &helices {
                let hr = h.i.unwrap_or(0.0).hypot(h.j.unwrap_or(0.0));
                assert!(
                    hr <= 1.75 + 1e-6,
                    "helix radius {hr:.3}mm exceeded narrow {label} room (1.75mm) for entry: {entry}"
                );
            }
        }
    }
}

#[test]
fn mill5_validator_accepts_parameterized_and_bare_helix_with_non_center_cutting_tool() {
    let make_src = |entry_clause: &str| {
        format!(
            r#"clearnc v1
program "Mill5_Helix_Validation" {{
  flavor: mill_5axis
  units: metric
  material: "6061-T6"
}}
machine {{
  kinematics: trunnion_ac
  a_limits: -120deg..120deg
  b_limits: -30deg..30deg
  c_limits: -360deg..360deg
  clearance_sphere_rad: 130mm
}}
stock {{ form: block, size: (100mm, 80mm, 40mm) }}
tools {{
  tool em8 {{ type: flat_end_mill, dia: 8mm, flutes: 3, flute_len: 20mm, reach: 38mm, holder_dia: 32mm, holder_len: 35mm, gauge_len: 85mm, center_cutting: false }}
}}
contour p {{ rect center: (0mm, 0mm), size: (40mm, 30mm), corner_rad: 4mm }}
setup "Op 1" (axis: +Z) {{
  workholding {{ type: dovetail_vise, grip_z: -32mm, vise_top_z: -32mm }}
  datum {{ x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }}
  safety {{ retract_z: 30mm, clearance_z: 2mm, clearance_sphere_rad: 130mm, cut_direction: climb }}
  step "Helix pocket" {{
    pocket {{ tool: em8, boundary: p, z_top: 0mm, z_bottom: -6mm, step_down: 3mm, step_over: 45%, {entry_clause}speed: 9000 rpm, feed: 1200 mm/min, coolant: flood }}
  }}
}}
"#
        )
    };

    for entry in ["helix", "helix(dia: 6mm)"] {
        let src = make_src(&format!("entry: {entry}, "));
        let res = compile_program_full(
            &src,
            Some("fanuc_5axis"),
            None,
            None,
            Some(false),
            Some("standard"),
        );
        assert!(
            res.ok,
            "mill_5axis compile with `entry: {entry}` and `center_cutting: false` failed:\n{}",
            res.validation.format_human()
        );
        let gv = res
            .gcode_verification
            .as_ref()
            .expect("gcode_verification missing");
        assert!(
            gv.ok && gv.sim_collisions_total == 0 && gv.part_gouges_total == 0,
            "mill_5axis verification failed for `entry: {entry}`: {:?}",
            gv.issues
        );
        let moves = &res.motion_plan.as_ref().unwrap().setups[0].moves;
        let mut cur_z = 30.0f64;
        let mut helix_count = 0usize;
        for m in moves {
            let next_z = m.z.unwrap_or(cur_z);
            if m.op_kind == "pocket" && m.kind.starts_with("arc") && (next_z - cur_z).abs() > 1e-6 {
                helix_count += 1;
            }
            cur_z = next_z;
        }
        assert!(
            helix_count >= 2,
            "expected multi-turn helical entries (>= 2 arcs) in mill_5axis for `entry: {entry}`, got {helix_count}"
        );
    }

    // Omitting `entry` (defaults to plunge) must still be blocked by CNC-M01.
    let bad = compile_program_full(
        &make_src(""),
        Some("fanuc_5axis"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    assert!(
        !bad.ok && bad.validation.diagnostics.iter().any(|d| d.code == "CNC-M01"),
        "expected CNC-M01 when plunging with center_cutting: false in mill_5axis:\n{}",
        bad.validation.format_human()
    );
}
