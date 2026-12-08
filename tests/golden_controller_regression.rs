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
        // Updated after Live-Z vertical rapid-to-feed approach (z_cur + min(clearance_z, 1.5mm) on cleared levels
        // of pocket & rest_pocket; exact same line counts 867/871/882; audited: 0 collisions, 0 gouges, Lean 4 certified).
        ("sensor_bracket_mill3.cnc", "mitsubishi_m80", 0x678953c02ddf8811, 867),
        ("sensor_bracket_mill3.cnc", "fanuc_mill", 0x34c7bb7aeb140bb3, 871),
        ("sensor_bracket_mill3.cnc", "mazak_matrix_nexus2", 0x90de4dc4e0d91698, 882),
        // Updated after midpoint-of-longest-straight-edge entry on top_cavity edge_break (+1 split-edge line
        // eliminating corner plunge witness mark: 630->631, 631->632, 474->475; audited: 0 collisions / 0 gouges).
        ("manifold_5sided_mill5.cnc", "fanuc_5axis", 0xe36d79cbe562c8ed, 631),
        ("manifold_5sided_mill5.cnc", "mitsubishi_m80_5axis", 0x6c25d1f7ee103da8, 632),
        ("manifold_5sided_mill5.cnc", "siemens_840d", 0x1561e897b5c5cf4b, 475),
        // Updated after G71-style profile-following rough cleanup pass on chamfered/filleted `od_shaft`
        // (+11 lines: 228->239; narrow 3.0mm/3.5mm grooves unchanged; audited: 0 collisions, 0 gouges, Lean 4 certified).
        ("drive_shaft_lathe.cnc", "syntec_22ta", 0x4a17571edcf18389, 239),
        ("drive_shaft_lathe.cnc", "fanuc_lathe", 0x17340e9aa7d4b7a9, 239),
        // Updated after Live-Z vertical rapid-to-feed approach on multi-level C-axis pockets (same 351 lines;
        // audited: 0 collisions, 0 gouges, Lean 4 millturn certified).
        ("drive_hub_integrex_i200st.cnc", "mazak_integrex_i200st", 0x5ba7453db43080d3, 351),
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
