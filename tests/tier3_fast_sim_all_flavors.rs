//! Tier 3 integration tests verifying zero-redundancy fast-path equivalence and
//! zero-weakening crash/tamper bypass across Lathe, 5-Axis (`mill_5axis`), and Mill-Turn (`mill_turn`).

use std::path::PathBuf;

use clearnc::gcode_verify::verify_compiled_gcode_with_options;
use clearnc::motion::{LathePostOptions, Mill3PostOptions};
use clearnc::simulate::SimResolution;
use clearnc::{compile_program_full, validate_source_for_controller, CompiledGcode};

fn load_example(name: &str) -> String {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("examples")
        .join(name);
    std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("failed reading {name}: {e}"))
}

fn assert_clean_fast_matches_full(example: &str, controller: &str) {
    let src = load_example(example);
    let res = compile_program_full(&src, Some(controller), None, None, Some(true), Some("standard"));
    assert!(
        res.ok,
        "{example} ({controller}) compile failed:\n{}",
        res.validation.format_human()
    );
    let gv_fast = res
        .gcode_verification
        .as_ref()
        .expect("compile_program_full must populate gcode_verification");
    assert!(gv_fast.ok, "{example} fast verify failed: {:#?}", gv_fast.issues);
    assert_eq!(gv_fast.sim_collisions_total, 0);

    let (_, exp_opt) = validate_source_for_controller(&src, Some(controller));
    let exp = exp_opt.expect("expanded program");
    let plan = res.motion_plan.as_ref().expect("motion_plan");
    let gcode = res.gcode.as_ref().expect("gcode");

    let gv_full = verify_compiled_gcode_with_options(
        &exp,
        plan,
        gcode,
        controller,
        None,
        &Mill3PostOptions::default(),
        &LathePostOptions::default(),
        SimResolution::Standard,
    );
    assert!(gv_full.ok, "{example} full verify failed: {:#?}", gv_full.issues);
    assert_eq!(gv_full.sim_collisions_total, 0);
    assert_eq!(gv_fast.total_replayed_moves, gv_full.total_replayed_moves);

    let sim_fast = gv_fast.gcode_simulation.as_ref().expect("fast sim");
    let sim_full = gv_full.gcode_simulation.as_ref().expect("full sim");
    assert_eq!(sim_fast.setups.len(), sim_full.setups.len());
    for (sf, sl) in sim_fast.setups.iter().zip(sim_full.setups.iter()) {
        assert_eq!(
            sf.segments.len(),
            sl.segments.len(),
            "{example} setup {} segment count mismatch",
            sf.setup_index
        );
        for (seg_f, seg_l) in sf.segments.iter().zip(sl.segments.iter()) {
            assert_eq!(
                seg_f.gcode_line, seg_l.gcode_line,
                "{example} setup {} seg {} gcode_line mismatch",
                sf.setup_index, seg_f.index
            );
        }
    }
}

fn mutate_first_setup(gcode: &CompiledGcode, f: impl FnOnce(&str) -> String) -> CompiledGcode {
    match gcode {
        CompiledGcode::Single(s) => CompiledGcode::Single(f(s)),
        CompiledGcode::Setups(map) => {
            let mut m = map.clone();
            if let Some((k, v)) = m.iter().next().map(|(k, v)| (k.clone(), v.clone())) {
                m.insert(k, f(&v));
            }
            CompiledGcode::Setups(m)
        }
    }
}

#[test]
fn lathe_fast_path_matches_full_and_catches_tampered_crash() {
    assert_clean_fast_matches_full("drive_shaft_lathe.cnc", "fanuc_lathe");

    let src = load_example("drive_shaft_lathe.cnc");
    let res = compile_program_full(&src, Some("fanuc_lathe"), None, None, Some(true), Some("standard"));
    let (_, exp_opt) = validate_source_for_controller(&src, Some("fanuc_lathe"));
    let exp = exp_opt.expect("expanded");
    let plan = res.motion_plan.as_ref().expect("plan");
    let base_nc = res.gcode.as_ref().expect("gcode");

    // Inject a rapid plunge straight into the bar/chuck zone -> must bypass fast-path and flag GC04/GC05.
    let tampered = mutate_first_setup(base_nc, |nc| {
        nc.replacen("G01 ", "G00 X10. Z-25.\nG01 ", 1)
    });
    let gv = verify_compiled_gcode_with_options(
        &exp,
        plan,
        &tampered,
        "fanuc_lathe",
        None,
        &Mill3PostOptions::default(),
        &LathePostOptions::default(),
        SimResolution::Standard,
    );
    assert!(!gv.ok, "tampered lathe rapid must fail verification");
    assert!(
        gv.issues.iter().any(|i| i.code == "CNC-GC04" || i.code == "CNC-GC05"),
        "expected CNC-GC04/GC05, got: {:#?}",
        gv.issues
    );
}

#[test]
fn mill5_fast_path_matches_full_and_catches_tampered_crash() {
    assert_clean_fast_matches_full("manifold_5sided_mill5.cnc", "fanuc_5axis");

    let src = load_example("manifold_5sided_mill5.cnc");
    let res = compile_program_full(&src, Some("fanuc_5axis"), None, None, Some(true), Some("standard"));
    let (_, exp_opt) = validate_source_for_controller(&src, Some("fanuc_5axis"));
    let exp = exp_opt.expect("expanded");
    let plan = res.motion_plan.as_ref().expect("plan");
    let base_nc = res.gcode.as_ref().expect("gcode");

    let tampered = mutate_first_setup(base_nc, |nc| {
        nc.replacen("G01 ", "G00 X0. Y0. Z-15.\nG01 ", 1)
    });
    let gv = verify_compiled_gcode_with_options(
        &exp,
        plan,
        &tampered,
        "fanuc_5axis",
        None,
        &Mill3PostOptions::default(),
        &LathePostOptions::default(),
        SimResolution::Standard,
    );
    assert!(!gv.ok, "tampered 5-axis rapid must fail verification");
    assert!(
        gv.issues.iter().any(|i| i.code == "CNC-GC04" || i.code == "CNC-GC05"),
        "expected CNC-GC04/GC05, got: {:#?}",
        gv.issues
    );
}

#[test]
fn millturn_fast_path_matches_full_and_catches_tampered_crash() {
    assert_clean_fast_matches_full("drive_hub_integrex_i200st.cnc", "mazak_integrex_i200st");

    let src = load_example("drive_hub_integrex_i200st.cnc");
    let res = compile_program_full(
        &src,
        Some("mazak_integrex_i200st"),
        None,
        None,
        Some(true),
        Some("standard"),
    );
    let (_, exp_opt) = validate_source_for_controller(&src, Some("mazak_integrex_i200st"));
    let exp = exp_opt.expect("expanded");
    let plan = res.motion_plan.as_ref().expect("plan");
    let base_nc = res.gcode.as_ref().expect("gcode");

    let tampered = mutate_first_setup(base_nc, |nc| {
        nc.replacen("G01 ", "G00 X10. Z-30.\nG01 ", 1)
    });
    let gv = verify_compiled_gcode_with_options(
        &exp,
        plan,
        &tampered,
        "mazak_integrex_i200st",
        None,
        &Mill3PostOptions::default(),
        &LathePostOptions::default(),
        SimResolution::Standard,
    );
    assert!(!gv.ok, "tampered mill-turn rapid must fail verification");
    assert!(
        gv.issues.iter().any(|i| i.code == "CNC-GC04" || i.code == "CNC-GC05"),
        "expected CNC-GC04/GC05, got: {:#?}",
        gv.issues
    );
}
