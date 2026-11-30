//! Golden byte-for-byte G-code regression lock for all 9 original ClearNC controllers.
//!
//! Captured prior to the 4-Layer Composable Machine Architecture refactor so every
//! existing controller is mathematically guaranteed to emit identical, crash-verified
//! G-code with zero regressions.

use clearnc::{compile_program_full, CompiledGcode};

fn fnv1a_64(bytes: &[u8]) -> u64 {
    let mut h: u64 = 0xcbf29ce484222325;
    for &b in bytes {
        h ^= b as u64;
        h = h.wrapping_mul(0x100000001b3);
    }
    h
}

fn canonical_gcode(gc: &CompiledGcode) -> String {
    match gc {
        CompiledGcode::Single(s) => s.clone(),
        CompiledGcode::Setups(map) => {
            let mut entries: Vec<(&String, &String)> = map.iter().collect();
            entries.sort_by(|a, b| a.0.cmp(b.0));
            entries
                .into_iter()
                .map(|(k, v)| format!("==={k}===\n{v}"))
                .collect::<Vec<_>>()
                .join("\n")
        }
    }
}

#[test]
fn all_nine_legacy_controllers_match_exact_golden_gcode_bytes() {
    let cases: &[(&str, &str, u64, usize)] = &[
        ("sensor_bracket_mill3.cnc", "mitsubishi_m80", 0x4a14cd438a8addf1, 980),
        ("sensor_bracket_mill3.cnc", "fanuc_mill", 0xc9093ebe419a139f, 984),
        ("sensor_bracket_mill3.cnc", "mazak_matrix_nexus2", 0x850d6dd564e5800e, 995),
        // Updated when G68.2 I J K became Z-X-Z Euler angles, CYCLE800 took _MODE 27 (Z, Y, X),
        // Siemens 5-axis holes became CYCLE81/83/84 calls, and 5-axis comments became ASCII only.
        // The Integrex case is in this group for its G68.2 planes.
        ("manifold_5sided_mill5.cnc", "fanuc_5axis", 0x6f09262de4039acc, 502),
        ("manifold_5sided_mill5.cnc", "mitsubishi_m80_5axis", 0x2fee8366014faaaf, 503),
        ("manifold_5sided_mill5.cnc", "siemens_840d", 0x5d6b144a44d80d79, 359),
        // Updated after Finished-Part Gouge Verifier caught & fixed a 0.60mm turn_rough gouge into od_shaft's Z-58 chamfer
        ("drive_shaft_lathe.cnc", "syntec_22ta", 0xef6de6121fe03dbc, 195),
        ("drive_shaft_lathe.cnc", "fanuc_lathe", 0x168da9329162625c, 195),
        ("drive_hub_integrex_i200st.cnc", "mazak_integrex_i200st", 0x97ec8e3f2382855d, 351),
    ];

    let ex_dir = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("examples");
    for &(file, controller, expected_hash, expected_lines) in cases {
        let src = std::fs::read_to_string(ex_dir.join(file))
            .unwrap_or_else(|e| panic!("failed to read {file}: {e}"));
        let res = compile_program_full(&src, Some(controller), None, None, Some(true), Some("standard"));
        assert!(
            res.ok,
            "{file} on {controller} failed compilation:\n{}",
            res.validation.format_human()
        );
        let sim = res.simulation.as_ref().expect("simulation missing");
        assert_eq!(sim.collision_count, 0, "{file} on {controller} had collisions: {:?}", sim.collisions);
        let gcv = res.gcode_verification.as_ref().expect("gcode_verification missing");
        assert!(gcv.ok && gcv.sim_collisions_total == 0, "{file} on {controller} failed gcode_verify: {:?}", gcv.issues);

        let nc = canonical_gcode(res.gcode.as_ref().expect("gcode missing"));
        let lines = nc.split('\n').count();
        let hash = fnv1a_64(nc.as_bytes());
        assert_eq!(
            (hash, lines),
            (expected_hash, expected_lines),
            "Golden G-code drift detected for {file} on {controller}: got hash=0x{hash:016x} ({lines} lines), expected 0x{expected_hash:016x} ({expected_lines} lines)"
        );
    }
}
