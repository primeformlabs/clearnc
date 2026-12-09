use std::path::PathBuf;

use clearnc::gcode_verify::verify_mill_gcode;
use clearnc::simulate::SimResolution;
use clearnc::{compile_program_full, validate_source, CompiledGcode, COMPARE_TOL_MM};

fn read_example(name: &str) -> String {
    let p = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("examples")
        .join(name);
    std::fs::read_to_string(&p).unwrap_or_else(|e| panic!("failed to read {}: {e}", p.display()))
}

fn nc_lines_for_setup<'a>(gcode: &'a CompiledGcode, program_key: &str) -> Vec<&'a str> {
    match gcode {
        CompiledGcode::Single(s) => s.lines().collect(),
        CompiledGcode::Setups(map) => map
            .get(program_key)
            .unwrap_or_else(|| panic!("missing gcode program_key '{program_key}'"))
            .lines()
            .collect(),
    }
}

#[test]
fn mocha01_multistage_gcode_sim_has_exact_lines_arcs_clamp_handoff_and_compare() {
    let src = read_example("mocha01_bedplate_multistage_mill3.cnc");
    let res = compile_program_full(
        &src,
        Some("mitsubishi_m80"),
        None,
        None,
        Some(true),
        Some("high"),
    );
    assert!(
        res.ok,
        "MOCHA-01 compile failed:\n{}",
        res.validation.format_human()
    );

    let gcode = res.gcode.as_ref().expect("gcode present");
    let gv = res
        .gcode_verification
        .as_ref()
        .expect("gcode_verification present");
    assert!(gv.ok, "gv failed: {:?}", gv.issues);
    assert_eq!(gv.sim_collisions_total, 0);
    assert!(
        gv.max_deviation_mm <= COMPARE_TOL_MM,
        "max_deviation_mm {} > {}",
        gv.max_deviation_mm,
        COMPARE_TOL_MM
    );

    // Verify compare summary
    let cmp = gv.compare.as_ref().expect("compare summary present");
    assert!(cmp.matched, "compare should match: {cmp:?}");
    assert!(cmp.divergences.is_empty());
    assert_eq!(cmp.setups.len(), 2, "MOCHA-01 has 2 setups");
    for sc in &cmp.setups {
        assert!(sc.matched, "setup {} not matched: {sc:?}", sc.setup_index);
        assert!(sc.max_deviation_mm <= COMPARE_TOL_MM);
        assert!(sc.plan_cutting_segments > 0);
        assert!(sc.gcode_cutting_segments > 0);
    }

    // Verify gcode_simulation is present and serialized in CompileResult JSON
    let gsim = gv
        .gcode_simulation
        .as_ref()
        .expect("gcode_simulation present");
    assert!(gsim.ok);
    assert_eq!(gsim.collision_count, 0);
    assert_eq!(gsim.setups.len(), 2);

    // Measure JSON payload size (CompileResult total vs gcode_simulation)
    let full_json = serde_json::to_vec(&res).expect("serialize CompileResult");
    let gsim_json = serde_json::to_vec(gsim).expect("serialize gcode_simulation");
    let plan_sim_json =
        serde_json::to_vec(res.simulation.as_ref().unwrap()).expect("serialize plan sim");
    eprintln!(
        "[SIZE] MOCHA-01 high: full={:.1} KB, plan_sim={:.1} KB, gcode_sim={:.1} KB",
        full_json.len() as f64 / 1024.0,
        plan_sim_json.len() as f64 / 1024.0,
        gsim_json.len() as f64 / 1024.0
    );
    // Ensure gcode_simulation stays compact (< 4 MB uncompressed JSON) and omits plan CAD
    assert!(
        gsim_json.len() < 4 * 1024 * 1024,
        "MOCHA-01 gcode_simulation JSON too large: {} bytes",
        gsim_json.len()
    );

    // Verify exact gcode_line, curved arcs, and multi-stage clamp_swap M00 handoff on both setups
    for setup in &gsim.setups {
        let pkey = setup
            .gcode_program_key
            .as_deref()
            .expect("gcode_program_key set on gcode_simulation setup");
        assert_eq!(pkey, format!("setup_{}", setup.setup_index));
        let lines = nc_lines_for_setup(gcode, pkey);

        let mill = setup.mill.as_ref().expect("mill data present");
        assert!(
            mill.cad.is_none(),
            "gcode_simulation must omit plan CAD so visualizer renders G-code-carved heightfield"
        );

        // Every segment in gcode_simulation must carry a valid 1-based gcode_line
        assert!(!setup.segments.is_empty());
        let mut arc_with_geom_count = 0usize;
        let mut clamp_swap_seg: Option<(usize, usize)> = None;

        for seg in &setup.segments {
            let gl = seg
                .gcode_line
                .unwrap_or_else(|| panic!("setup {} seg {} missing gcode_line", setup.setup_index, seg.index));
            assert!(
                gl >= 1 && gl <= lines.len(),
                "setup {} seg {} gcode_line {} out of bounds (1..={})",
                setup.setup_index,
                seg.index,
                gl,
                lines.len()
            );
            let nc_line = lines[gl - 1].trim();
            assert!(!nc_line.is_empty(), "gcode_line {gl} pointed to blank line");

            if matches!(seg.kind.as_str(), "arc_cw" | "arc_ccw") {
                assert!(
                    seg.arc_center.is_some() && seg.arc_sweep_rad.is_some(),
                    "setup {} seg {} (NC L{}: '{}') missing arc_center/arc_sweep_rad",
                    setup.setup_index,
                    seg.index,
                    gl,
                    nc_line
                );
                let sw = seg.arc_sweep_rad.unwrap();
                assert!(sw.abs() > 1e-3, "arc sweep should be non-zero");
                arc_with_geom_count += 1;
            }

            if seg.kind == "pause" && seg.op_kind == "clamp_swap" {
                assert!(
                    nc_line.contains("M00"),
                    "clamp_swap seg {} gcode_line {} ('{}') must point to M00",
                    seg.index,
                    gl,
                    nc_line
                );
                assert!(
                    seg.checkpoint.is_some(),
                    "setup {} clamp_swap seg {} should preserve checkpoint metadata",
                    setup.setup_index,
                    seg.index
                );
                assert!(
                    !seg.released_clamps.is_empty(),
                    "setup {} clamp_swap seg {} should release stage-A clamps",
                    setup.setup_index,
                    seg.index
                );
                clamp_swap_seg = Some((seg.index, gl));
            }
        }

        // Op 1 & Op 2 both have R10 outer corners / helical bores and a clamp_swap M00
        assert!(
            arc_with_geom_count >= 4,
            "setup {} expected >= 4 curved arcs with arc_center/arc_sweep_rad, got {}",
            setup.setup_index,
            arc_with_geom_count
        );

        let (swap_seg_idx, swap_gl) = clamp_swap_seg.unwrap_or_else(|| {
            panic!("setup {} missing clamp_swap M00 pause segment", setup.setup_index)
        });
        let released_at_swap = mill
            .clamps
            .iter()
            .filter(|c| c.released_at_segment == Some(swap_seg_idx))
            .count();
        let installed_at_swap = mill
            .clamps
            .iter()
            .filter(|c| c.installed_at_segment == Some(swap_seg_idx))
            .count();
        assert!(
            released_at_swap >= 2,
            "setup {} (M00 L{}) expected >= 2 clamps released at seg {}, got {}",
            setup.setup_index,
            swap_gl,
            swap_seg_idx,
            released_at_swap
        );
        assert!(
            installed_at_swap >= 2,
            "setup {} (M00 L{}) expected >= 2 clamps installed at seg {}, got {}",
            setup.setup_index,
            swap_gl,
            swap_seg_idx,
            installed_at_swap
        );
    }

    // Plan simulation segments must NOT carry gcode_line (backwards compatibility)
    let plan_sim = res.simulation.as_ref().expect("plan simulation present");
    assert!(
        plan_sim.setups[0]
            .segments
            .iter()
            .all(|s| s.gcode_line.is_none()),
        "Plan simulation should not set gcode_line"
    );
}

#[test]
fn lathe_gcode_sim_has_exact_lines_curved_fillets_and_compare() {
    let src = read_example("drive_shaft_lathe.cnc");
    let res = compile_program_full(
        &src,
        Some("syntec_22ta"),
        None,
        None,
        Some(true),
        Some("standard"),
    );
    assert!(
        res.ok,
        "Lathe compile failed:\n{}",
        res.validation.format_human()
    );

    let gcode = res.gcode.as_ref().expect("gcode present");
    let gv = res
        .gcode_verification
        .as_ref()
        .expect("gcode_verification present");
    assert!(gv.ok, "lathe gv failed: {:?}", gv.issues);
    assert_eq!(gv.sim_collisions_total, 0);

    let cmp = gv.compare.as_ref().expect("lathe compare present");
    assert!(cmp.matched, "lathe compare mismatch: {cmp:?}");
    assert!(cmp.max_deviation_mm <= COMPARE_TOL_MM);

    let gsim = gv
        .gcode_simulation
        .as_ref()
        .expect("lathe gcode_simulation present");
    assert!(gsim.ok);
    assert_eq!(gsim.collision_count, 0);
    assert!(!gsim.setups.is_empty());

    let mut total_arcs_with_geom = 0usize;
    for setup in &gsim.setups {
        let pkey = setup
            .gcode_program_key
            .as_deref()
            .expect("lathe gcode_program_key present");
        let lines = nc_lines_for_setup(gcode, pkey);
        assert!(setup.lathe.is_some());
        assert!(!setup.segments.is_empty());
        for seg in &setup.segments {
            let gl = seg.gcode_line.expect("lathe seg gcode_line present");
            assert!(gl >= 1 && gl <= lines.len());
            if matches!(seg.kind.as_str(), "arc_cw" | "arc_ccw") {
                assert!(
                    seg.arc_center.is_some() && seg.arc_sweep_rad.is_some(),
                    "lathe arc seg {} (L{}: '{}') missing arc_center/arc_sweep_rad",
                    seg.index,
                    gl,
                    lines[gl - 1]
                );
                total_arcs_with_geom += 1;
            }
        }
    }
    assert!(
        total_arcs_with_geom >= 1,
        "drive_shaft_lathe should have at least 1 curved fillet arc in gcode_simulation"
    );
}

#[test]
fn mill5_and_millturn_gcode_sim_have_exact_lines_arcs_and_reasonable_size() {
    // 1. 5-Axis
    let src5 = read_example("manifold_5sided_mill5.cnc");
    let res5 = compile_program_full(
        &src5,
        Some("fanuc_5axis"),
        None,
        None,
        Some(true),
        Some("standard"),
    );
    assert!(
        res5.ok,
        "5-axis compile failed:\n{}",
        res5.validation.format_human()
    );
    let gcode5 = res5.gcode.as_ref().expect("5-axis gcode");
    let gv5 = res5
        .gcode_verification
        .as_ref()
        .expect("5-axis gcode_verification");
    assert!(gv5.ok, "5-axis gv failed: {:?}", gv5.issues);
    let cmp5 = gv5.compare.as_ref().expect("5-axis compare");
    assert!(cmp5.matched, "5-axis compare mismatch: {cmp5:?}");
    let gsim5 = gv5
        .gcode_simulation
        .as_ref()
        .expect("5-axis gcode_simulation");
    assert!(gsim5.ok);
    assert_eq!(gsim5.collision_count, 0);

    let gsim5_json = serde_json::to_vec(gsim5).expect("serialize 5-axis gcode_simulation");
    let full5_json = serde_json::to_vec(&res5).expect("serialize 5-axis CompileResult");
    eprintln!(
        "[SIZE] manifold_5sided_mill5 standard: full={:.1} KB, gcode_sim={:.1} KB",
        full5_json.len() as f64 / 1024.0,
        gsim5_json.len() as f64 / 1024.0
    );
    assert!(
        gsim5_json.len() < 4 * 1024 * 1024,
        "5-axis gcode_simulation JSON too large: {} bytes",
        gsim5_json.len()
    );

    let mut arcs5 = 0usize;
    for setup in &gsim5.setups {
        let pkey = setup.gcode_program_key.as_deref().expect("5-axis pkey");
        let lines = nc_lines_for_setup(gcode5, pkey);
        let m5 = setup.mill5.as_ref().expect("mill5 data present");
        assert!(m5.cad.is_none(), "5-axis gcode_simulation should omit CAD mesh");
        assert!(!setup.segments.is_empty());
        for seg in &setup.segments {
            let gl = seg.gcode_line.expect("5-axis seg gcode_line");
            assert!(gl >= 1 && gl <= lines.len());
            if matches!(seg.kind.as_str(), "arc_cw" | "arc_ccw") {
                assert!(
                    seg.arc_center.is_some() && seg.arc_sweep_rad.is_some(),
                    "5-axis arc seg {} (L{}) missing arc_center/arc_sweep_rad",
                    seg.index,
                    gl
                );
                arcs5 += 1;
            }
        }
    }
    eprintln!("[INFO] manifold_5sided_mill5 gcode_sim curved arcs: {arcs5}");

    // 2. Mill-Turn
    let src_mt = read_example("drive_hub_integrex_i200st.cnc");
    let res_mt = compile_program_full(
        &src_mt,
        Some("mazak_integrex_i200st"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    assert!(
        res_mt.ok,
        "mill-turn compile failed:\n{}",
        res_mt.validation.format_human()
    );
    let gcode_mt = res_mt.gcode.as_ref().expect("mill-turn gcode");
    let gv_mt = res_mt
        .gcode_verification
        .as_ref()
        .expect("mill-turn gcode_verification");
    assert!(gv_mt.ok, "mill-turn gv failed: {:?}", gv_mt.issues);
    let cmp_mt = gv_mt.compare.as_ref().expect("mill-turn compare");
    assert!(cmp_mt.matched, "mill-turn compare mismatch: {cmp_mt:?}");
    let gsim_mt = gv_mt
        .gcode_simulation
        .as_ref()
        .expect("mill-turn gcode_simulation");
    assert!(gsim_mt.ok);
    assert_eq!(gsim_mt.collision_count, 0);

    for setup in &gsim_mt.setups {
        let pkey = setup.gcode_program_key.as_deref().expect("mill-turn pkey");
        let lines = nc_lines_for_setup(gcode_mt, pkey);
        let m5 = setup.mill5.as_ref().expect("mill-turn mill5 data present");
        assert!(m5.cad.is_none(), "mill-turn gcode_simulation should omit CAD mesh");
        assert!(!setup.segments.is_empty());
        for seg in &setup.segments {
            let gl = seg.gcode_line.expect("mill-turn seg gcode_line");
            assert!(gl >= 1 && gl <= lines.len());
            if matches!(seg.kind.as_str(), "arc_cw" | "arc_ccw") {
                assert!(
                    seg.arc_center.is_some() && seg.arc_sweep_rad.is_some(),
                    "mill-turn arc seg {} (L{}) missing arc_center/arc_sweep_rad",
                    seg.index,
                    gl
                );
            }
        }
    }
}

#[test]
fn gcode_compare_reports_exact_divergence_when_gcode_is_perturbed() {
    let src = read_example("sensor_bracket_mill3.cnc");
    let (_, exp_opt) = validate_source(&src);
    let exp = exp_opt.unwrap();
    let (opt_prog, _) = clearnc::optimizer::optimize_program(&exp, Some(true));
    let plan = clearnc::compiler_mill3::compile_mill3(&opt_prog);
    let (mut nc_map, _) =
        clearnc::post_mill3::post_mill3(&plan, "mitsubishi_m80", None, 1001).unwrap();

    // Perturb the first G01 cutting line's Z by +1.0 mm to induce a > 0.05 mm divergence
    let setup1 = nc_map.get("setup_1").unwrap().clone();
    let mut perturbed_line_no = 0usize;
    let perturbed: String = setup1
        .lines()
        .enumerate()
        .map(|(idx, line)| {
            if perturbed_line_no == 0 && line.starts_with("G01 ") && line.contains("Z-") {
                perturbed_line_no = idx + 1;
                line.replacen("Z-", "Z-99.", 1)
            } else {
                line.to_string()
            }
        })
        .collect::<Vec<_>>()
        .join("\n");
    assert!(perturbed_line_no > 0, "expected a G01 Z- line to perturb");
    nc_map.insert("setup_1".into(), perturbed);

    let rep = verify_mill_gcode(
        &opt_prog,
        &plan,
        &CompiledGcode::Setups(nc_map),
        "mitsubishi_m80",
        None,
        SimResolution::Standard,
    );
    assert!(!rep.ok);
    let cmp = rep.compare.as_ref().expect("compare present");
    assert!(!cmp.matched, "perturbed G-code must not match");
    assert!(cmp.max_deviation_mm > 1.0);
    assert!(
        cmp.divergences
            .iter()
            .any(|d| d.setup_index == 1 && d.gcode_line == perturbed_line_no && d.deviation_mm > 1.0),
        "expected divergence at setup 1 L{perturbed_line_no}, got: {:?}",
        cmp.divergences
    );
}
