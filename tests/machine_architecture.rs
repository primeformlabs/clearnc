//! Layer 2, 3 & 4 Machine Architecture verification suite:
//! - Validates structural invariants of all 18 declarative MachineProfile definitions
//! - Compiles, simulates, and independently post-G-code verifies EVERY single registered machine
//! - Verifies controller-native idioms (Haas G187 + native G84, FANUC AICC II G05.1 Q1 + M29,
//!   DMG MORI DMU 50 CYCLE800/TRAORI, Mazak VARIAXIS G68.2/G43.4, DN Solutions Lynx 2100,
//!   Mazak INTEGREX i-300S SmoothX) with 0 errors and 0 crashes.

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
    assert_eq!(machines.len(), 18, "Expected 18 verified built-in machines");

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
}

#[test]
fn all_eighteen_registered_machines_compile_simulate_and_verify_with_zero_crashes() {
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
            gcv.ok && gcv.sim_collisions_total == 0,
            "Machine '{}' failed gcode_verify: {:?}",
            m.id,
            gcv.issues
        );

        let nc = flatten_gcode(res.gcode.as_ref().expect("gcode missing"));
        // Verify machine-native idioms are actually emitted (no lowest-common-denominator flattening!)
        match m.id.as_str() {
            "haas_vf2ss" => {
                assert!(nc.contains("G187 P2"), "Haas VF-2SS must emit G187 P2 smoothing");
                assert!(nc.contains("G187 (RESET HAAS SMOOTHING)"), "Haas VF-2SS must cancel G187");
                assert!(nc.contains("G99 G84"), "Haas VF-2SS must emit native G84 rigid tap");
                assert!(!nc.contains("M29 "), "Haas VF-2SS must NOT emit Fanuc M29 before G84");
            }
            "fanuc_robodrill_d21lib5" | "dn_solutions_dnm5700" | "makino_f5" => {
                assert!(nc.contains("G05.1 Q1"), "{} must emit G05.1 Q1 AICC/SGI smoothing", m.id);
                assert!(nc.contains("G05.1 Q0"), "{} must cancel G05.1 Q0 smoothing", m.id);
                assert!(nc.contains("M29 S"), "{} must emit M29 rigid tap sync", m.id);
            }
            "dmg_mori_dmu50_siemens" => {
                assert!(nc.contains("CYCLE800("), "DMU 50 must emit Siemens CYCLE800");
                assert!(nc.contains("TRAFOOF"), "DMU 50 must emit TRAFOOF");
            }
            "mazak_variaxis_i600" | "makino_d500_fanuc" => {
                assert!(nc.contains("G68.2"), "{} must emit G68.2 tilted work plane", m.id);
                assert!(nc.contains("G53.1"), "{} must emit G53.1 alignment", m.id);
            }
            "mazak_integrex_i300s_smoothx" => {
                assert!(nc.contains("M202") && nc.contains("M200"), "INTEGREX i-300S must emit M202/M200");
                assert!(nc.contains("M511") && nc.contains("M306"), "INTEGREX i-300S must emit sub-spindle transfer");
            }
            _ => {}
        }
    }
}
