use clearnc::machines::{machines_for_flavor, ControllerDialect, RigidTapStyle};
use clearnc::{compile_program_full, CompiledGcode};

fn flatten_nc(gc: &CompiledGcode) -> String {
    match gc {
        CompiledGcode::Single(s) => s.clone(),
        CompiledGcode::Setups(m) => m.values().cloned().collect::<Vec<_>>().join("\n"),
    }
}

#[test]
fn issue18_bug1_all_15_mill5_controllers_match_rigid_tap_rpm_never_hardcoded_s600() {
    let manifold = include_str!("../examples/manifold_5sided_mill5.cnc");
    let aerospace = include_str!("../examples/aerospace_rib_head_table_mill5.cnc");
    let manifold_400 = manifold.replace("speed: 700 rpm", "speed: 400 rpm");
    assert_ne!(manifold, manifold_400, "test edit must replace manifold tap speed");

    let machines = machines_for_flavor("mill_5axis");
    assert_eq!(machines.len(), 15);

    for m in &machines {
        for (label, src, expected_rpm, expected_feed) in [
            ("manifold_700", manifold, 700, "F875."),
            ("aerospace_800", aerospace, 800, "F800."),
            ("manifold_400", manifold_400.as_str(), 400, "F500."),
        ] {
            let res = compile_program_full(src, Some(&m.id), None, None, Some(true), Some("standard"));
            assert!(
                res.ok,
                "{} failed {label} compile: {}",
                m.id,
                res.validation.format_human()
            );
            let gcv = res.gcode_verification.as_ref().expect("gcv");
            assert!(
                gcv.ok && gcv.sim_collisions_total == 0 && gcv.part_gouges_total == 0,
                "{} failed {label} verify: {:?}",
                m.id,
                gcv.issues
            );
            let nc = flatten_nc(res.gcode.as_ref().expect("gcode"));

            // Every 5-axis program must be strictly ASCII (no degree signs or em dashes)
            assert!(
                nc.is_ascii(),
                "{} ({label}) emitted non-ASCII bytes in G-code!",
                m.id
            );

            // Hardcoded M29 S600 must NEVER appear when programmed tap RPM is 700, 800, or 400
            assert!(
                !nc.contains("M29 S600"),
                "{} ({label}) leaked hardcoded M29 S600!",
                m.id
            );

            match m.dialect {
                ControllerDialect::Siemens840d => {
                    let want = format!("{expected_rpm}., {expected_rpm}.)");
                    assert!(
                        nc.contains("CYCLE84(") && nc.contains(&want),
                        "{} ({label}) expected CYCLE84 with {want}",
                        m.id
                    );
                    for iso in ["G80", "G81", "G83", "G84", "M29"] {
                        assert!(!nc.contains(iso), "{} ({label}) leaked ISO {iso}", m.id);
                    }
                }
                ControllerDialect::HaasNgc => {
                    assert!(!nc.contains("M29"), "{} ({label}) must not emit M29", m.id);
                    assert!(
                        nc.contains(&format!("S{expected_rpm} M03"))
                            && nc.contains("G99 G84 ")
                            && nc.contains(expected_feed),
                        "{} ({label}) missing S{expected_rpm} + G84 {expected_feed}",
                        m.id
                    );
                }
                ControllerDialect::OkumaOsp => {
                    assert!(!nc.contains("M29"), "{} ({label}) must not emit M29", m.id);
                    assert!(
                        nc.contains(&format!("S{expected_rpm} M03"))
                            && nc.contains("G284 ")
                            && nc.contains(expected_feed),
                        "{} ({label}) missing S{expected_rpm} + G284 {expected_feed}",
                        m.id
                    );
                }
                _ if m.options.rigid_tap_style == RigidTapStyle::MitsubishiCommaR1 => {
                    // Mitsubishi M80 native rigid tap: `G99 G84 ... F<pitch> ,R1 S<rpm> ,S<rpm>`
                    let want_sync = format!(",R1 S{expected_rpm} ,S{expected_rpm}");
                    assert!(
                        nc.contains(&want_sync),
                        "{} ({label}) missing {want_sync}",
                        m.id
                    );
                    assert!(
                        nc.contains(&format!("S{expected_rpm} M03"))
                            && nc.contains("G99 G84 "),
                        "{} ({label}) missing S{expected_rpm} + G84",
                        m.id
                    );
                }
                _ => {
                    // Fanuc / Mazak / Makino / Matsuura / DN Solutions
                    let want_m29 = format!("M29 S{expected_rpm}");
                    assert!(
                        nc.contains(&want_m29),
                        "{} ({label}) missing {want_m29}",
                        m.id
                    );
                    assert!(
                        nc.contains(&format!("S{expected_rpm} M03"))
                            && nc.contains("G99 G84 ")
                            && nc.contains(expected_feed),
                        "{} ({label}) missing S{expected_rpm} + G84 {expected_feed}",
                        m.id
                    );
                }
            }
        }
    }
}

#[test]
fn issue18_bug4_mill5_tap_with_surface_speed_m_per_min_synchronizes_spindle_and_feed() {
    let manifold = include_str!("../examples/manifold_5sided_mill5.cnc");
    // M8x1.25 tap at 10 m/min -> rpm = round(1000 * 10 / (pi * 8)) = 398 rpm, feed = 398 * 1.25 = 497.5 mm/min
    let manifold_vc = manifold.replace("speed: 700 rpm", "speed: 10 m/min");
    assert_ne!(manifold, manifold_vc);

    for m in machines_for_flavor("mill_5axis") {
        let res = compile_program_full(&manifold_vc, Some(&m.id), None, None, Some(true), Some("standard"));
        assert!(
            res.ok,
            "{} failed m/min tap compile: {}",
            m.id,
            res.validation.format_human()
        );
        let gcv = res.gcode_verification.as_ref().expect("gcv");
        assert!(
            gcv.ok && gcv.sim_collisions_total == 0 && gcv.part_gouges_total == 0,
            "{} failed m/min tap verify: {:?}",
            m.id,
            gcv.issues
        );
        let nc = flatten_nc(res.gcode.as_ref().expect("gcode"));
        assert!(
            nc.contains("S398 M03"),
            "{}: expected S398 M03 for M8x1.25 at 10 m/min",
            m.id
        );
        assert!(
            !nc.contains("M29 S10") && !nc.contains("F12.5"),
            "{}: raw m/min leaked into tap sync or feed!",
            m.id
        );
        match m.dialect {
            ControllerDialect::Siemens840d => {
                assert!(nc.contains("398., 398.)"), "{}: expected CYCLE84 at 398 RPM", m.id);
            }
            ControllerDialect::HaasNgc => {
                assert!(nc.contains("F497.5"), "{}: expected G84 F497.5", m.id);
            }
            ControllerDialect::OkumaOsp => {
                assert!(nc.contains("G284 ") && nc.contains("F497.5"), "{}: expected G284 F497.5", m.id);
            }
            _ if m.options.rigid_tap_style == RigidTapStyle::MitsubishiCommaR1 => {
                assert!(
                    nc.contains("F1.25 ,R1 S398 ,S398"),
                    "{}: expected native Mitsubishi F1.25 ,R1 S398 ,S398",
                    m.id
                );
            }
            _ => {
                assert!(
                    nc.contains("M29 S398") && nc.contains("F497.5"),
                    "{}: expected M29 S398 + F497.5",
                    m.id
                );
            }
        }
    }
}

#[test]
fn all_15_mill5_machines_emit_ascii_only_and_zero_gouges_on_all_examples() {
    let examples = [
        ("manifold_5sided_mill5.cnc", include_str!("../examples/manifold_5sided_mill5.cnc")),
        ("impeller_hub_tube_mill5.cnc", include_str!("../examples/impeller_hub_tube_mill5.cnc")),
        ("aerospace_rib_head_table_mill5.cnc", include_str!("../examples/aerospace_rib_head_table_mill5.cnc")),
    ];

    for m in machines_for_flavor("mill_5axis") {
        for (ex_name, src) in &examples {
            let res = compile_program_full(src, Some(&m.id), None, None, Some(true), Some("standard"));
            assert!(res.ok, "{} failed {ex_name}: {}", m.id, res.validation.format_human());
            let gcv = res.gcode_verification.as_ref().expect("gcv");
            assert!(
                gcv.ok && gcv.sim_collisions_total == 0 && gcv.part_gouges_total == 0,
                "{} failed {ex_name} verify: {:?}",
                m.id,
                gcv.issues
            );
            let nc = flatten_nc(res.gcode.as_ref().expect("gcode"));
            assert!(nc.is_ascii(), "{} ({ex_name}) emitted non-ASCII bytes", m.id);
        }
    }

    // Also verify Wave 2 Makino a51nx 4-axis HMC compiles ASCII-clean with 0 gouges
    let hmc_res = compile_program_full(
        include_str!("../examples/sensor_bracket_mill3.cnc"),
        Some("makino_a51nx"),
        None,
        None,
        Some(true),
        Some("standard"),
    );
    assert!(hmc_res.ok, "makino_a51nx compile failed: {}", hmc_res.validation.format_human());
    let hmc_gcv = hmc_res.gcode_verification.as_ref().expect("gcv");
    assert!(hmc_gcv.ok && hmc_gcv.part_gouges_total == 0, "makino_a51nx verify failed: {:?}", hmc_gcv.issues);
    assert!(flatten_nc(hmc_res.gcode.as_ref().expect("gcode")).is_ascii());
}
