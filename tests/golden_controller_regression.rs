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
        // Updated in v0.18.8 (audited): 3-axis tool changes now position XY first at Z home and
        // combine G43 H.. with the Z rapid (`G00 G43 H.. Z..`) to prevent M80/ISO +Z soft-overtravel.
        ("sensor_bracket_mill3.cnc", "mitsubishi_m80", 0x114e040c40d4e9fc, 971),
        ("sensor_bracket_mill3.cnc", "fanuc_mill", 0xc3bf32242c8a4282, 975),
        ("sensor_bracket_mill3.cnc", "mazak_matrix_nexus2", 0x86c3d90b67fcdf31, 986),
        // Updated in v0.18.7 (audited): tool numbers now follow top-level `tools { ... }` declaration
        // order (e.g., manifold_5sided's 6th-declared `ch6` is T6 even when executed 3rd).
        ("manifold_5sided_mill5.cnc", "fanuc_5axis", 0xf5d72c2d87ad9922, 516),
        ("manifold_5sided_mill5.cnc", "mitsubishi_m80_5axis", 0xb3a6fd0644428991, 517),
        ("manifold_5sided_mill5.cnc", "siemens_840d", 0x877bfc1a5d9e2f43, 373),
        // Updated in v0.13.0 (line-by-line audited): Issue #18 Bug #18 honors drive_shaft_lathe's
        // groove edge_chamfer (0.3mm), thread flank_29deg Z-shifted infeed, and part_off back_chamfer (0.5mm)
        ("drive_shaft_lathe.cnc", "syntec_22ta", 0x20d410f9ccae9bf5, 228),
        ("drive_shaft_lathe.cnc", "fanuc_lathe", 0xe748531a847b3d15, 228),
        // Updated in v0.18.7 (audited): tool numbers follow declaration order (`cutoff` declared 5th -> T05).
        ("drive_hub_integrex_i200st.cnc", "mazak_integrex_i200st", 0xf83f0178d281d8bd, 351),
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
