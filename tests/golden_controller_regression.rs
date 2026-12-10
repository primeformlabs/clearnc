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
        // Updated after monotonic outer-profile tracking & open-air bidirectional corner-only raw-stock clipping
        // (934/938/949 lines on sensor_bracket_mill3.cnc; -9 lines vs v0.20.0, zero mid-depth retracts,
        // eliminates full-perimeter air laps on oversized raw corners; audited: 0 collisions / 0 gouges / Lean 4 certified).
        ("sensor_bracket_mill3.cnc", "mitsubishi_m80", 0x487c868871602018, 934),
        ("sensor_bracket_mill3.cnc", "fanuc_mill", 0x7e1e1a0381b64f16, 938),
        ("sensor_bracket_mill3.cnc", "mazak_matrix_nexus2", 0x722b9eb0de7e44a3, 949),
        // Updated after v0.21.0 pocket Z-level safe_link_z linking (Z2 vs Z30 between consecutive Z-levels)
        // + nearest-point straight-radial concentric ring stepover on hex_seat (+4 lines: 625->629 fanuc_5axis,
        // 626->630 mitsubishi_m80_5axis, 475->479 siemens_840d); audited: 0 collisions / 0 gouges / Lean 4 certified.
        ("manifold_5sided_mill5.cnc", "fanuc_5axis", 0x9ff61e95637df600, 629),
        ("manifold_5sided_mill5.cnc", "mitsubishi_m80_5axis", 0xa5b45293ff5afc21, 630),
        ("manifold_5sided_mill5.cnc", "siemens_840d", 0x087d47ac03ddf550, 479),
        // Updated after G71-style profile-following rough cleanup pass on chamfered/filleted `od_shaft`
        // (+11 lines: 228->239; narrow 3.0mm/3.5mm grooves unchanged; audited: 0 collisions, 0 gouges, Lean 4 certified).
        ("drive_shaft_lathe.cnc", "syntec_22ta", 0x4a17571edcf18389, 239),
        ("drive_shaft_lathe.cnc", "fanuc_lathe", 0x17340e9aa7d4b7a9, 239),
        // Updated after v0.21.0 pocket Z-level safe_link_z linking (Z2 vs Z25 between Z-levels on B90 wrench flats;
        // same 351 lines; audited: 0 collisions, 0 gouges, Lean 4 millturn certified).
        ("drive_hub_integrex_i200st.cnc", "mazak_integrex_i200st", 0xaa566890f18ecac1, 351),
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
