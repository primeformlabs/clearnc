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
        // Updated after Smart Face Milling Optimization (bidirectional symmetric zigzag facing,
        // tight R+2.5mm X clearance, and open-air multi-level Z chaining — 30 fewer lines on
        // sensor_bracket_mill3.cnc Op 1 + Op 2 facing, audited: 0 collisions / 0 gouges).
        ("sensor_bracket_mill3.cnc", "mitsubishi_m80", 0xa60073867d6a12a9, 885),
        ("sensor_bracket_mill3.cnc", "fanuc_mill", 0x5ba077e5a90a32eb, 889),
        ("sensor_bracket_mill3.cnc", "mazak_matrix_nexus2", 0x47626179c3bc598a, 900),
        // Updated after 5-axis minimum-angle direct plane-to-plane rotary indexing (skips
        // redundant intermediate `M11 / G00 A0. C0. / M10` return-to-zero between consecutive
        // `work_plane_off` -> `work_plane_on` while preserving full `G91 G28 Z0.` + `G69` retract:
        // -6 lines on fanuc_5axis/mitsubishi_m80_5axis, 0 collisions / 0 gouges / Lean 4 certified).
        ("manifold_5sided_mill5.cnc", "fanuc_5axis", 0x180056179c6c0f12, 624),
        ("manifold_5sided_mill5.cnc", "mitsubishi_m80_5axis", 0x3683c16c856b3df7, 625),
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
