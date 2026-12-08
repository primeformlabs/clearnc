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
        // Updated after shortest-path hole ordering & clamp-aware G99 low-plane hopping
        // (eliminates diagonal flange-hole crossing, seeds bolt circle from closest prior XY,
        // uses G99 R2. hopping with full G00 Z30. end retract; -6 lines each, audited: 0 collisions / 0 gouges).
        ("sensor_bracket_mill3.cnc", "mitsubishi_m80", 0x35b5549deacf852f, 909),
        ("sensor_bracket_mill3.cnc", "fanuc_mill", 0x960c54c9f4a0926b, 913),
        ("sensor_bracket_mill3.cnc", "mazak_matrix_nexus2", 0xafd7df0bf2763776, 924),
        // Updated after PR #31 A/C trunnion rotary home fix (`G00 A0. B0. C0.` -> `G00 A0. C0.`,
        // same line counts 630/631, audited: 0 collisions / 0 gouges).
        ("manifold_5sided_mill5.cnc", "fanuc_5axis", 0xbbf85ce69514dcba, 630),
        ("manifold_5sided_mill5.cnc", "mitsubishi_m80_5axis", 0xcfc64ea9d7800063, 631),
        ("manifold_5sided_mill5.cnc", "siemens_840d", 0x82ba945e3a7f6b48, 474),
        // Updated in v0.13.0 (line-by-line audited): Issue #18 Bug #18 honors drive_shaft_lathe's
        // groove edge_chamfer (0.3mm), thread flank_29deg Z-shifted infeed, and part_off back_chamfer (0.5mm)
        ("drive_shaft_lathe.cnc", "syntec_22ta", 0x20d410f9ccae9bf5, 228),
        ("drive_shaft_lathe.cnc", "fanuc_lathe", 0xe748531a847b3d15, 228),
        // Updated after internal concave-arc feed scaling (audited, 0 collisions / 0 gouges).
        ("drive_hub_integrex_i200st.cnc", "mazak_integrex_i200st", 0xe1d865c236b084f1, 351),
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
