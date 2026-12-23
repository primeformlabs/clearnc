//! Layer 2, 3 & 4 Machine Architecture verification suite:
//! - Validates structural invariants of all 59 declarative MachineProfile definitions
//!   across 17 OEMs, 9 controller dialects, and 4 flavors (26 mill_3axis, 18 mill_5axis, 12 lathe, 3 mill_turn)
//! - Compiles, simulates, and independently post-G-code + gouge verifies EVERY single registered machine
//! - Verifies controller-native idioms across all 9 dialects (Haas 3x/5x/lathe, Siemens 3x/5x/lathe,
//!   Okuma OSP 3x/5x/lathe/mill-turn, Brother Speedio, FANUC ISO, Mitsubishi M80, Mazak EIA, Syntec 21MA/22TA)
//!   with 0 errors, 0 crashes, and 0 gouges.

use clearnc::{
    builtin_machines, compile_program_full, resolve_machine_for_flavor, validate_machine_profile,
    CompiledGcode,
};

fn flatten_gcode(gc: &CompiledGcode) -> String {
    match gc {
        CompiledGcode::Single(s) => s.clone(),
        CompiledGcode::Setups(map) => map.values().cloned().collect::<Vec<_>>().join("\n"),
    }
}

#[test]
fn all_builtin_machine_profiles_pass_declarative_validation() {
    let machines = builtin_machines();
    assert_eq!(machines.len(), 59, "Expected 59 verified built-in machines");

    let count_flavor = |fl: &str| machines.iter().filter(|m| m.flavor == fl).count();
    assert_eq!(count_flavor("mill_3axis"), 26, "Expected 26 mill_3axis machines");
    assert_eq!(count_flavor("mill_5axis"), 18, "Expected 18 mill_5axis machines");
    assert_eq!(count_flavor("lathe"), 12, "Expected 12 lathe machines");
    assert_eq!(count_flavor("mill_turn"), 3, "Expected 3 mill_turn machines");

    let mut ids = std::collections::HashSet::new();
    for m in &machines {
        assert!(ids.insert(m.id.clone()), "Duplicate machine id '{}'", m.id);
        validate_machine_profile(m)
            .unwrap_or_else(|errs| panic!("Machine '{}' failed validation: {:?}", m.id, errs));
        let resolved = resolve_machine_for_flavor(&m.id, &m.flavor)
            .unwrap_or_else(|e| panic!("resolve_machine_for_flavor failed for '{}': {e}", m.id));
        assert_eq!(resolved.id, m.id);
    }

    // Wrong flavor must be rejected cleanly
    assert!(resolve_machine_for_flavor("haas_vf2ss", "lathe").is_err());
    assert!(resolve_machine_for_flavor("unknown_machine_xyz", "mill_3axis").is_err());

    // Unpaired air_on_mcode without air_off_mcode must fail declarative validation
    let mut bad_air = resolve_machine_for_flavor("haas_vf2", "mill_3axis").unwrap();
    assert_eq!(bad_air.options.air_on_mcode.as_deref(), Some("M83"));
    assert_eq!(bad_air.options.air_off_mcode.as_deref(), Some("M84"));
    bad_air.options.air_off_mcode = None;
    let errs = validate_machine_profile(&bad_air).expect_err("unpaired air_on_mcode must fail");
    assert!(
        errs.iter().any(|e| e.contains("air_on_mcode") && e.contains("air_off_mcode")),
        "expected paired air M-code error, got: {errs:?}"
    );
}

#[test]
fn all_registered_machines_compile_simulate_and_verify_with_zero_crashes() {
    let ex_dir = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("examples");
    let mill3_src = std::fs::read_to_string(ex_dir.join("sensor_bracket_mill3.cnc")).unwrap();
    let mill5_src = std::fs::read_to_string(ex_dir.join("manifold_5sided_mill5.cnc")).unwrap();
    let lathe_src = std::fs::read_to_string(ex_dir.join("drive_shaft_lathe.cnc")).unwrap();
    let mt_src = std::fs::read_to_string(ex_dir.join("drive_hub_integrex_i200st.cnc")).unwrap();

    for m in builtin_machines() {
        let src = match m.flavor.as_str() {
            "mill_3axis" => &mill3_src,
            "mill_5axis" => &mill5_src,
            "lathe" => &lathe_src,
            "mill_turn" => &mt_src,
            other => panic!("unexpected flavor {other}"),
        };
        let res = compile_program_full(src, Some(&m.id), None, None, Some(true), Some("standard"));
        assert!(
            res.ok,
            "Machine '{}' ({}) failed compilation:\n{}",
            m.id,
            m.name,
            res.validation.format_human()
        );
        let sim = res.simulation.as_ref().expect("simulation missing");
        assert_eq!(
            sim.collision_count, 0,
            "Machine '{}' had collisions: {:?}",
            m.id, sim.collisions
        );
        let gcv = res.gcode_verification.as_ref().expect("gcode_verification missing");
        assert!(
            gcv.ok && gcv.sim_collisions_total == 0 && gcv.part_gouges_total == 0,
            "Machine '{}' failed gcode_verify: {:?}",
            m.id,
            gcv.issues
        );

        let nc = flatten_gcode(res.gcode.as_ref().expect("gcode missing"));
        // Verify machine-native idioms are actually emitted (no lowest-common-denominator flattening!)
        match m.id.as_str() {
            "haas_vf2" | "haas_vf2ss" | "haas_vf4ss" => {
                assert!(nc.contains("G187 P2"), "{} must emit G187 P2 smoothing", m.id);
                assert!(nc.contains("G187 (RESET HAAS SMOOTHING)"), "{} must cancel G187", m.id);
                assert!(nc.contains("G99 G84"), "{} must emit native G84 rigid tap", m.id);
                assert!(!nc.contains("M29 "), "{} must NOT emit Fanuc M29 before G84", m.id);
                if m.id == "haas_vf2" {
                    assert!(nc.contains("G53 G00 Z0."), "haas_vf2 must emit Haas G53 Z0 home");
                    assert!(!nc.contains("PRE-STAGE NEXT"), "standard haas_vf2 carousel ATC must NOT pre-stage next tool");
                }
            }
            "siemens_828d_mill" | "dmg_mori_cmx600v_siemens" => {
                assert!(nc.contains("G71"), "{} must emit Siemens G71 metric", m.id);
                assert!(nc.contains("SUPA G00 Z0. D0"), "{} must emit SUPA home", m.id);
                assert!(nc.contains("CYCLE832("), "{} must emit CYCLE832 smoothing", m.id);
                assert!(nc.contains("MCALL CYCLE84("), "{} must emit native CYCLE84 rigid tap", m.id);
            }
            "syntec_21ma_vmc" => {
                assert!(nc.contains("G05.1 Q1"), "Syntec 21MA must emit G05.1 Q1 smoothing");
                assert!(nc.contains("G05.1 Q0"), "Syntec 21MA must cancel G05.1 Q0 smoothing");
                assert!(nc.contains("M29 S"), "Syntec 21MA must emit standalone M29 rigid tap");
            }
            "fanuc_robodrill_d21lib5" | "dn_solutions_dnm5700" | "makino_f5" => {
                assert!(nc.contains("G05.1 Q1"), "{} must emit G05.1 Q1 AICC/SGI smoothing", m.id);
                assert!(nc.contains("G05.1 Q0"), "{} must cancel G05.1 Q0 smoothing", m.id);
                assert!(nc.contains("M29 S"), "{} must emit M29 rigid tap sync", m.id);
            }
            "haas_umc750" | "haas_umc500" | "haas_umc750ss" | "haas_umc500ss" => {
                assert!(nc.contains("G254"), "{} must emit Haas G254 DWO", m.id);
                assert!(nc.contains("G255"), "{} must cancel Haas G255 DWO", m.id);
                assert!(nc.contains("G187 P2"), "{} must emit Haas G187 P2 smoothing", m.id);
                assert!(nc.contains("G187 (RESET HAAS SMOOTHING)"), "{} must cancel Haas G187", m.id);
                assert!(!nc.contains("G52 "), "{} must NOT nest G52 under G254", m.id);
            }
            "haas_vf_tr160_2" => {
                assert_eq!(m.kinematics.archetype, "trunnion_ab");
                assert!(nc.contains("G254"), "haas_vf_tr160_2 must emit Haas G254 DWO");
                assert!(nc.contains("G255"), "haas_vf_tr160_2 must cancel Haas G255 DWO");
                assert!(nc.contains("G187 P2"), "haas_vf_tr160_2 must emit Haas G187 P2 smoothing");
                assert!(nc.contains("G187 (RESET HAAS SMOOTHING)"), "haas_vf_tr160_2 must cancel Haas G187");
                assert!(!nc.contains("G52 "), "haas_vf_tr160_2 must NOT nest G52 under G254");
                assert!(nc.contains("G00 A0. B0."), "haas_vf_tr160_2 must unwind A/B axes (not C)");
                assert!(nc.contains("M11 (UNCLAMP A-AXIS BRAKE)"), "haas_vf_tr160_2 must unclamp A-axis brake");
                assert!(nc.contains("M13 (UNCLAMP B-AXIS BRAKE)"), "haas_vf_tr160_2 must unclamp B-axis brake");
                for line in nc.lines() {
                    let code = line.split('(').next().unwrap_or("");
                    assert!(
                        !code.contains(" C"),
                        "haas_vf_tr160_2 (trunnion_ab) must NEVER emit C-axis word: {line}"
                    );
                }
            }
            "dmg_mori_dmu50_siemens" | "dmg_mori_dmu65_monoblock" | "hermle_c250" | "hermle_c400" => {
                assert!(nc.contains("CYCLE800("), "{} must emit Siemens CYCLE800", m.id);
                assert!(nc.contains("TRAFOOF"), "{} must emit TRAFOOF", m.id);
            }
            "mazak_variaxis_i600" | "makino_d500_fanuc" | "dn_solutions_dvf5000" | "makino_d200z" | "matsuura_mx520" => {
                assert!(nc.contains("G68.2"), "{} must emit G68.2 tilted work plane", m.id);
                assert!(nc.contains("G53.1"), "{} must emit G53.1 alignment", m.id);
            }
            "haas_st20" | "haas_st25" => {
                assert!(nc.contains("G74 Z") && nc.contains(" K"), "{} must emit Haas 1-line G74 peck", m.id);
                assert!(!nc.contains("G187"), "{} must NOT emit mill-only G187", m.id);
            }
            "siemens_828d_lathe" => {
                assert!(nc.contains("DIAMON"), "Siemens 828D lathe must emit DIAMON");
                assert!(nc.contains("LIMS="), "Siemens 828D lathe must emit LIMS= clamp");
                assert!(nc.contains("G33 "), "Siemens 828D lathe must emit native G33 threading");
            }
            "mazak_integrex_i300s_smoothx" => {
                assert!(nc.contains("M202") && nc.contains("M200"), "INTEGREX i-300S must emit M202/M200");
                assert!(nc.contains("M511") && nc.contains("M306"), "INTEGREX i-300S must emit sub-spindle transfer");
            }
            "brother_speedio_s700xd1" => {
                assert!(nc.contains("G77 "), "Brother S700Xd1 must emit native G77 rigid tap");
                assert!(!nc.contains("M29 "), "Brother S700Xd1 must NOT emit M29");
                assert!(nc.contains("M298") || nc.contains("M299"), "Brother S700Xd1 must emit M298/M299 smoothing");
            }
            "okuma_genos_m560v" => {
                assert!(nc.contains("G15 H1"), "Okuma GENOS M560-V must emit G15 H1 WCS");
                assert!(nc.contains("G56 H"), "Okuma GENOS M560-V must emit G56 H tool length comp");
                assert!(nc.contains("G284"), "Okuma GENOS M560-V must emit G284 rigid tap");
                assert!(nc.contains("M02"), "Okuma GENOS M560-V must end with M02");
            }
            "okuma_mu5000v" => {
                assert!(nc.contains("CALL OO88"), "Okuma MU-5000V must emit CALL OO88 3D plane");
                assert!(nc.contains("G15 H1"), "Okuma MU-5000V must emit G15 H1 WCS");
                assert!(nc.contains("M02"), "Okuma MU-5000V must end with M02");
            }
            "okuma_lb3000_ex2" => {
                assert!(nc.contains("G71 "), "Okuma LB3000 EX II must emit Okuma G71 threading");
                assert!(!nc.contains("M51"), "Okuma LB3000 EX II must NOT emit M51 coolant");
                assert!(nc.contains("M02"), "Okuma LB3000 EX II must end with M02");
            }
            "okuma_multus_u3000" => {
                assert!(nc.contains("G140") && nc.contains("G141"), "Okuma MULTUS U3000 must emit G140/G141");
                assert!(nc.contains("M02"), "Okuma MULTUS U3000 must end with M02");
            }
            "makino_a51nx" => {
                assert_eq!(m.kinematics.archetype, "hmc_4axis_b");
                assert!(nc.contains("G05.1 Q1"), "Makino a51nx must emit G05.1 Q1 SGI.5 smoothing");
            }
            _ => {}
        }
    }
}
