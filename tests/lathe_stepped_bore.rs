use clearnc::{compile_program_full, CompileResult};

/// A Ø22 counterbore 10 deep over a Ø18 bore 32 deep, drilled Ø14 through. Rough boring used to
/// take every pass to the bottom, cutting the Ø18 bore out to Ø21.7 while every check passed.
fn counterbored_bushing(finish: bool) -> String {
    let bore_finish = if finish {
        "bore_finish { tool: bore_bar, profile: id_counterbore, speed: 170 m/min, feed: 0.09 mm/rev, coolant: flood }"
    } else {
        ""
    };
    format!(
        r#"clearnc v1
program "Counterbored_Bushing" {{
  flavor: lathe
  units: metric
  material: "EN8"
}}
stock {{ form: round_bar, dia: 45mm, stick_out: 50mm }}
tools {{
  tool drill_14 {{ type: twist_drill, dia: 14mm, max_depth: 60mm }}
  tool bore_bar {{ type: id_bore, min_bore: 13mm, max_reach: 50mm, nose_rad: 0.4mm }}
}}
profile id_counterbore (side: id) {{
  start dia 22mm, z 0mm
  line  dia 22mm, z -10mm
  line  dia 18mm, z -10mm
  line  dia 18mm, z -32mm
  line  dia 14mm, z -32mm
}}
setup "Op 1" {{
  workholding {{ type: chuck_3jaw, grip_len: 10mm, jaw_face_z: -48mm }}
  datum {{ z0: finished_front_face }}
  safety {{ safe_index: (dia 120mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2500 rpm }}
  step "Drill and bore" {{
    drill {{ tool: drill_14, depth: 40mm, peck: 6mm, speed: 1100 rpm, feed: 0.16 mm/rev, coolant: flood }}
    bore_rough {{ tool: bore_bar, profile: id_counterbore, doc: 1.0mm, leave_dia: 0.3mm, speed: 140 m/min, feed: 0.16 mm/rev, coolant: flood }}
    {bore_finish}
  }}
}}
"#
    )
}

fn compile(finish: bool) -> CompileResult {
    let src = counterbored_bushing(finish);
    let res = compile_program_full(
        &src,
        Some("fanuc_lathe"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    assert!(res.ok, "{}", res.validation.format_human());
    res
}

#[test]
fn rough_boring_stops_each_pass_where_a_stepped_bore_narrows() {
    let res = compile(false);

    // No roughing pass wider than the Ø18 bore, less its allowance, runs past the counterbore's floor.
    let plan = res.motion_plan.as_ref().unwrap();
    let cuts: Vec<(f64, f64)> = plan.setups[0]
        .moves
        .iter()
        .filter(|m| m.op_kind == "bore_rough" && m.kind == "linear")
        .filter_map(|m| Some((m.dia?, m.z?)))
        .collect();
    assert!(!cuts.is_empty());
    for &(dia, z) in &cuts {
        assert!(
            dia <= 17.7 + 1e-6 || z >= -10.0 - 1e-6,
            "Ø{dia} pass cut to z {z}, into the Ø18 bore"
        );
    }
    // Both diameters are roughed to their allowance: a pass at Ø17.7 to the bottom, Ø21.7 to the floor.
    assert!(
        cuts.iter()
            .any(|&(d, z)| (d - 17.7).abs() < 1e-6 && (z + 32.0).abs() < 1e-6),
        "{cuts:?}"
    );
    assert!(
        cuts.iter()
            .any(|&(d, z)| (d - 21.7).abs() < 1e-6 && (z + 10.0).abs() < 1e-6),
        "{cuts:?}"
    );

    // The simulated part agrees, roughed and then finished.
    for (finish, counterbore_r, bore_r) in [(false, 10.85, 8.85), (true, 11.0, 9.0)] {
        let res = compile(finish);
        let sim = res.simulation.as_ref().unwrap();
        assert!(sim.ok && sim.collision_count == 0, "{:?}", sim.collisions);
        let lathe = sim.setups[0].lathe.as_ref().unwrap();
        let id_r_at = |zq: f64| {
            let (i, _) = lathe
                .z_bins
                .iter()
                .enumerate()
                .min_by(|(_, a), (_, b)| (*a - zq).abs().total_cmp(&(*b - zq).abs()))
                .unwrap();
            lathe.final_id_r[i]
        };
        assert!(
            (id_r_at(-5.0) - counterbore_r).abs() < 0.05,
            "counterbore r {}",
            id_r_at(-5.0)
        );
        assert!(
            (id_r_at(-20.0) - bore_r).abs() < 0.05,
            "bore r {}",
            id_r_at(-20.0)
        );
    }
}
