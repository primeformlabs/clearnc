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
        // Updated in v0.27.1 after Universal Controller-Aware G-Code Sanitizer & CNC-GC12 gate
        // (identical line counts 934/938/949; zero motion/code changes; strictly sanitized comments:
        // pure 7-bit ASCII, zero nested parens, zero forbidden ISO symbols & | [ ] >, <= 72 chars).
        ("sensor_bracket_mill3.cnc", "mitsubishi_m80", 0x7a5f604e844996ac, 934),
        ("sensor_bracket_mill3.cnc", "fanuc_mill", 0xc4b79aea359185f2, 938),
        ("sensor_bracket_mill3.cnc", "mazak_matrix_nexus2", 0x5ab702bf3bf2bf83, 949),
        // Updated in v0.27.1 after CNC-GC12 sanitizer (identical line counts 629/630/479;
        // removes | and [ ] brackets from 5-axis ISO comments & normalizes ° -> DEG).
        ("manifold_5sided_mill5.cnc", "fanuc_5axis", 0x16be741460d765a7, 629),
        ("manifold_5sided_mill5.cnc", "mitsubishi_m80_5axis", 0x09a90c97c7754cae, 630),
        ("manifold_5sided_mill5.cnc", "siemens_840d", 0x026bd3cd6f3b4b21, 479),
        // Updated in v0.27.1 after CNC-GC12 sanitizer (identical line counts 239/239;
        // sanitizes & -> AND in step comments).
        ("drive_shaft_lathe.cnc", "syntec_22ta", 0xe3f671cc4951e207, 239),
        ("drive_shaft_lathe.cnc", "fanuc_lathe", 0x77aedb282a4cc4a7, 239),
        // Updated in v0.27.1 after CNC-GC12 sanitizer (identical 351 lines;
        // sanitizes & -> AND and -> -> TO in mill-turn comments).
        ("drive_hub_integrex_i200st.cnc", "mazak_integrex_i200st", 0xbf80f9755df9ad90, 351),
    ];

    let ex_dir = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("examples");
    let mut mismatches = Vec::new();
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
        if (hash, lines) != (expected_hash, expected_lines) {
            mismatches.push(format!(
                "{file} on {controller}: got hash=0x{hash:016x} ({lines} lines), expected 0x{expected_hash:016x} ({expected_lines} lines)"
            ));
        }
    }
    assert!(
        mismatches.is_empty(),
        "Golden G-code drift detected:\n{}",
        mismatches.join("\n")
    );
}
