//! Integration tests for ClearNC lathe integration gap closures:
//! 1. Multi-standard & left-hand threading (UN, BSP/G/R, NPT, Tr, Acme, LH, custom/worm)
//! 2. Cut-blank / disc stock (`round_blank`, `disc`, `plate_blank`) and hollow `tube` stock
//! 3. Freeform curved turning profiles (`spline`, `ellipse`, `curve` with tangent-arc fitting)
//! 4. Lathe knurling (`knurl` op + `knurl` tool + `LatheKnurlZone` simulation)
//! 5. Static / `between_centers` tailstock live-centre simulation metadata

use clearnc::turning_geom::{parse_thread_spec, ThreadForm, ThreadHand};
use clearnc::{compile_program, validate_source, CompiledGcode};

fn gcode_text(gc: &CompiledGcode) -> String {
    match gc {
        CompiledGcode::Single(s) => s.clone(),
        _ => String::new(),
    }
}

#[test]
fn thread_spec_parser_covers_all_industrial_standards() {
    // ISO metric + LH
    let m = parse_thread_spec("M24x1.5").expect("M24x1.5");
    assert_eq!(m.form, ThreadForm::IsoMetric);
    assert_eq!(m.hand, ThreadHand::Right);
    assert!((m.major_dia_mm - 24.0).abs() < 1e-6);
    assert!((m.pitch_mm - 1.5).abs() < 1e-6);

    let m_lh = parse_thread_spec("M20x2.5-LH").expect("M20x2.5-LH");
    assert_eq!(m_lh.form, ThreadForm::IsoMetric);
    assert_eq!(m_lh.hand, ThreadHand::Left);
    assert!((m_lh.major_dia_mm - 20.0).abs() < 1e-6);
    assert!((m_lh.pitch_mm - 2.5).abs() < 1e-6);

    // Unified Imperial (UNC / UNF / UNEF)
    let unc = parse_thread_spec("1/2-13 UNC").expect("1/2-13 UNC");
    assert_eq!(unc.form, ThreadForm::Unified);
    assert!((unc.major_dia_mm - 12.7).abs() < 1e-3);
    assert!((unc.pitch_mm - 25.4 / 13.0).abs() < 1e-4);

    let unf_num = parse_thread_spec("#10-32 UNF-LH").expect("#10-32 UNF-LH");
    assert_eq!(unf_num.form, ThreadForm::Unified);
    assert_eq!(unf_num.hand, ThreadHand::Left);
    assert!((unf_num.major_dia_mm - 0.190 * 25.4).abs() < 1e-3);

    // BSP Parallel (55° Whitworth)
    let bspp = parse_thread_spec("G1/2").expect("G1/2");
    assert_eq!(bspp.form, ThreadForm::BspParallel);
    assert!((bspp.flank_angle_deg - 55.0).abs() < 1e-6);
    assert!((bspp.major_dia_mm - 20.955).abs() < 1e-3);
    assert!((bspp.pitch_mm - 25.4 / 14.0).abs() < 1e-4);
    assert_eq!(bspp.taper_ratio, 0.0);

    // BSP Taper (55°, 1:16)
    let bspt = parse_thread_spec("R1/2").expect("R1/2");
    assert_eq!(bspt.form, ThreadForm::BspTaper);
    assert!((bspt.flank_angle_deg - 55.0).abs() < 1e-6);
    assert!((bspt.taper_ratio - 1.0 / 32.0).abs() < 1e-6);

    // NPT (60°, 1:16)
    let npt = parse_thread_spec("1/2-14 NPT").expect("1/2-14 NPT");
    assert_eq!(npt.form, ThreadForm::Npt);
    assert!((npt.flank_angle_deg - 60.0).abs() < 1e-6);
    assert!((npt.major_dia_mm - 21.336).abs() < 1e-3);
    assert!((npt.taper_ratio - 1.0 / 32.0).abs() < 1e-6);

    // Trapezoidal (30°)
    let tr = parse_thread_spec("Tr20x4-LH").expect("Tr20x4-LH");
    assert_eq!(tr.form, ThreadForm::Trapezoidal);
    assert_eq!(tr.hand, ThreadHand::Left);
    assert!((tr.flank_angle_deg - 30.0).abs() < 1e-6);
    assert!((tr.major_dia_mm - 20.0).abs() < 1e-6);
    assert!((tr.pitch_mm - 4.0).abs() < 1e-6);

    // Acme (29°)
    let acme = parse_thread_spec("3/4-6 ACME").expect("3/4-6 ACME");
    assert_eq!(acme.form, ThreadForm::Acme);
    assert!((acme.flank_angle_deg - 29.0).abs() < 1e-6);
    assert!((acme.major_dia_mm - 19.05).abs() < 1e-3);
    assert!((acme.pitch_mm - 25.4 / 6.0).abs() < 1e-4);

    // Invalid spec must still be rejected
    assert!(parse_thread_spec("INVALID").is_none());
    assert!(parse_thread_spec("M24").is_none());
}

#[test]
fn multi_standard_and_left_hand_threads_compile_verify_and_simulate() {
    let cases = [
        ("UN_Imperial", "3/4-16 UNF", 19.05, "g76", false, false),
        ("BSP_Parallel", "G1/2", 20.955, "g76", false, false),
        ("NPT_Taper", "1/2-14 NPT", 21.336, "g76", true, false),
        ("BSP_Taper", "R1/2", 20.955, "g92", true, false),
        ("Trapezoidal", "Tr20x4", 20.0, "g76", false, false),
        ("LeftHand_ISO", "M20x1.5-LH", 20.0, "g92", false, true),
    ];

    for (name, spec, blank_dia, cycle, expect_taper, expect_lh) in cases {
        let src = format!(
            r#"
clearnc v1
program "{name}" {{
    flavor: lathe
    units: metric
    material: "Steel 4140"
}}

stock {{ form: round_bar, dia: {stock_d:.2}mm, stick_out: 70mm }}

tools {{
    tool rough1 {{ type: od_turn, insert: "CNMG120408", nose_rad: 0.8mm }}
    tool th1    {{ type: od_thread, pitch_range: 1.0mm..5.0mm }}
}}

profile od_p (side: od) {{
    start dia 0mm, z 0mm
    line to dia {blank_dia:.3}mm, z 0mm chamfer 1.0mm
    line to dia {blank_dia:.3}mm, z -30mm
    line to dia {stock_d:.2}mm, z -30mm
    line to dia {stock_d:.2}mm, z -55mm
}}

setup "Op 1" {{
    workholding {{ chuck: hard_3jaw, jaw_face_z: -62mm, grip_len: 25mm }}
    safety {{ max_spindle: 2500 rpm, safe_index: (dia 120mm, z 60mm) }}

    step "Turn & Thread" {{
        turn_rough {{ tool: rough1, profile: od_p, doc: 2mm, leave_dia: 0.4mm, speed: 180 m/min, feed: 0.25 mm/rev, coolant: flood }}
        turn_finish {{ tool: rough1, profile: od_p, speed: 220 m/min, feed: 0.12 mm/rev, coolant: flood }}
        thread {{
            tool: th1,
            side: od,
            spec: "{spec}",
            cycle: {cycle},
            z_start: 0mm,
            z_end: -22mm,
            infeed: flank,
            speed: 600 rpm,
            coolant: flood
        }}
    }}
}}
"#,
            stock_d = blank_dia + 6.0,
        );

        // Compile & verify across Syntec, Haas, Siemens, and Okuma controllers!
        for machine_id in ["syntec_22ta", "haas_st20", "jyoti_dx200_siemens", "okuma_lb3000_ex2"] {
            let res = compile_program(&src, Some(machine_id), None, None);
            assert!(
                res.ok,
                "Thread case '{name}' ({spec}) failed on {machine_id}:\n{}",
                res.validation.format_human()
            );
            let vrep = res.gcode_verification.as_ref().expect("gcode_verification");
            assert!(
                vrep.ok,
                "Thread '{name}' failed G-code verification on {machine_id}: {:?}",
                vrep.issues
            );
            if machine_id == "syntec_22ta" {
                let nc = gcode_text(res.gcode.as_ref().expect("gcode"));
                if expect_taper {
                    assert!(
                        nc.contains("R-"),
                        "Tapered pipe thread '{name}' should emit negative OD taper R word, got:\n{nc}"
                    );
                }
                if expect_lh {
                    assert!(
                        nc.contains("M04"),
                        "Left-hand front-to-back thread '{name}' should emit reversed spindle M04, got:\n{nc}"
                    );
                }
                let sim = res.simulation.as_ref().expect("sim");
                let lsim = sim.setups[0].lathe.as_ref().expect("lathe sim");
                assert_eq!(lsim.threads.len(), 1);
                if expect_lh {
                    assert_eq!(lsim.threads[0].hand.as_deref(), Some("left"));
                }
                if expect_taper {
                    assert!(lsim.threads[0].taper_mm.unwrap_or(0.0).abs() > 0.1);
                }
            }
        }
    }
}

#[test]
fn custom_worm_thread_explicit_geometry_succeeds() {
    let src = r#"
clearnc v1
program "Worm_Shaft" {
    flavor: lathe
    units: metric
    material: "Steel 4140"
}

stock { form: round_bar, dia: 32mm, stick_out: 75mm }

tools {
    tool rough1 { type: od_turn, insert: "CNMG120408", nose_rad: 0.8mm }
    tool worm_th { type: od_thread, pitch_range: 1.0mm..8.0mm }
}

profile od_p (side: od) {
    start dia 0mm, z 0mm
    line to dia 28mm, z 0mm
    line to dia 28mm, z -40mm
    line to dia 32mm, z -40mm
    line to dia 32mm, z -60mm
}

setup "Op 1" {
    workholding { chuck: hard_3jaw, jaw_face_z: -68mm, grip_len: 25mm }
    safety { max_spindle: 2000 rpm, safe_index: (dia 120mm, z 60mm) }
    step "Turn & Worm" {
        turn_rough { tool: rough1, profile: od_p, doc: 2mm, leave_dia: 0.4mm, speed: 160 m/min, feed: 0.25 mm/rev, coolant: flood }
        turn_finish { tool: rough1, profile: od_p, speed: 200 m/min, feed: 0.12 mm/rev, coolant: flood }
        thread {
            tool: worm_th,
            side: od,
            spec: "Worm M2.0",
            major_dia: 28mm,
            pitch: 6.283mm,
            thread_depth: 4.4mm,
            flank_angle: 40deg,
            hand: left,
            cycle: g76,
            z_start: 0mm,
            z_end: -28mm,
            speed: 350 rpm,
            coolant: flood
        }
    }
}
"#;
    let res = compile_program(src, Some("syntec_22ta"), None, None);
    assert!(res.ok, "Custom worm thread failed:\n{}", res.validation.format_human());
    let nc = gcode_text(res.gcode.as_ref().unwrap());
    assert!(nc.contains("F6.283"), "Expected worm pitch F6.283 in G-code:\n{nc}");
    assert!(nc.contains("M04"), "Expected left-hand M04 in G-code:\n{nc}");
    assert!(res.gcode_verification.unwrap().ok);
}

#[test]
fn round_blank_disc_and_tube_stock_compile_and_label_cleanly() {
    let disc_src = r#"
clearnc v1
program "Flange_From_Plate_Blank" {
    flavor: lathe
    units: metric
    material: "Steel 1018"
}

stock { form: round_blank, dia: 140mm, thickness: 25mm }

tools {
    tool rough1 { type: od_turn, insert: "CNMG120408", nose_rad: 0.8mm }
}

profile flange_od (side: od) {
    start dia 0mm, z 0mm
    line to dia 90mm, z 0mm chamfer 1mm
    line to dia 90mm, z -8mm
    line to dia 136mm, z -8mm
    line to dia 136mm, z -18mm
}

setup "Op 1" {
    workholding { chuck: soft_3jaw, jaw_face_z: -21mm, grip_len: 10mm }
    safety { max_spindle: 1800 rpm, safe_index: (dia 180mm, z 60mm) }
    step "Turn Flange" {
        face { tool: rough1, from_z: 1.5mm, to_z: 0mm, doc: 1.5mm, speed: 180 m/min, feed: 0.2 mm/rev, coolant: flood }
        turn_rough { tool: rough1, profile: flange_od, doc: 2mm, leave_dia: 0.4mm, speed: 180 m/min, feed: 0.25 mm/rev, coolant: flood }
        turn_finish { tool: rough1, profile: flange_od, speed: 220 m/min, feed: 0.12 mm/rev, coolant: flood }
    }
}
"#;
    let res = compile_program(disc_src, Some("syntec_22ta"), None, None);
    assert!(res.ok, "round_blank failed:\n{}", res.validation.format_human());
    let sim = res.simulation.as_ref().unwrap();
    assert_eq!(
        sim.setups[0].lathe.as_ref().unwrap().stock_form.as_deref(),
        Some("round_blank")
    );
    let card = res.setup_card.as_ref().expect("setup_card");
    assert!(
        card.stock.summary.contains("cut disc blank"),
        "Expected cut disc blank label in setup card, got: {}",
        card.stock.summary
    );

    // Invalid round_blank (id >= dia) must fail validation
    let bad_disc = disc_src.replace(
        "stock { form: round_blank, dia: 140mm, thickness: 25mm }",
        "stock { form: round_blank, dia: 140mm, id: 150mm, thickness: 25mm }",
    );
    let (bad_rep, _) = validate_source(&bad_disc);
    assert!(!bad_rep.ok());

    // Tube stock
    let tube_src = r#"
clearnc v1
program "Bushing_From_Tube" {
    flavor: lathe
    units: metric
    material: "Bronze C932"
}

stock { form: tube, od: 60mm, id: 30mm, stick_out: 50mm }

tools {
    tool od1 { type: od_turn, insert: "CNMG120408", nose_rad: 0.8mm }
    tool id1 { type: id_bore, insert: "CCMT09T304", nose_rad: 0.4mm, min_bore: 20mm, reach: 45mm }
}

profile od_p (side: od) {
    start dia 30mm, z 0mm
    line to dia 56mm, z 0mm chamfer 1mm
    line to dia 56mm, z -32mm
}

profile id_p (side: id) {
    start dia 34mm, z 0mm
    line to dia 34mm, z -34mm
}

setup "Op 1" {
    workholding { chuck: hard_3jaw, jaw_face_z: -42mm, grip_len: 20mm }
    safety { max_spindle: 2500 rpm, safe_index: (dia 110mm, z 60mm) }
    step "Turn & Bore Tube" {
        turn_rough { tool: od1, profile: od_p, doc: 2mm, leave_dia: 0.4mm, speed: 200 m/min, feed: 0.2 mm/rev, coolant: flood }
        turn_finish { tool: od1, profile: od_p, speed: 240 m/min, feed: 0.1 mm/rev, coolant: flood }
        bore_rough { tool: id1, profile: id_p, doc: 1.5mm, leave_dia: 0.3mm, speed: 180 m/min, feed: 0.15 mm/rev, coolant: flood }
        bore_finish { tool: id1, profile: id_p, speed: 220 m/min, feed: 0.08 mm/rev, coolant: flood }
    }
}
"#;
    let tres = compile_program(tube_src, Some("syntec_22ta"), None, None);
    assert!(tres.ok, "tube stock failed:\n{}", tres.validation.format_human());
    let tl = tres.simulation.as_ref().unwrap().setups[0].lathe.as_ref().unwrap();
    assert_eq!(tl.stock_form.as_deref(), Some("tube"));
    assert!((tl.pre_bore_mm - 30.0).abs() < 0.05);
}

#[test]
fn freeform_spline_and_ellipse_turning_profiles_fit_arcs_and_verify() {
    let src = r#"
clearnc v1
program "Ergonomic_Handle_Freeform" {
    flavor: lathe
    units: metric
    material: "Aluminum 6061"
}

stock { form: round_bar, dia: 44mm, stick_out: 85mm }

tools {
    tool vnmg { type: od_turn, insert: "VNMG160404", nose_rad: 0.4mm }
}

profile handle_od (side: od) {
    start dia 0mm, z 0mm
    line to dia 18mm, z 0mm
    ellipse to dia 34mm, z -16mm, rx 8mm, rz 16mm, ccw, tol 0.005mm
    spline points: [(dia 34mm, z -16mm), (dia 28mm, z -30mm), (dia 36mm, z -46mm), (dia 40mm, z -60mm)], tol: 0.005mm
    line to dia 44mm, z -60mm
}

setup "Op 1" {
    workholding { chuck: hard_3jaw, jaw_face_z: -72mm, grip_len: 25mm }
    safety { max_spindle: 3000 rpm, safe_index: (dia 110mm, z 60mm) }
    step "Turn Freeform Handle" {
        turn_rough { tool: vnmg, profile: handle_od, doc: 2mm, leave_dia: 0.4mm, speed: 260 m/min, feed: 0.22 mm/rev, coolant: flood }
        turn_finish { tool: vnmg, profile: handle_od, speed: 320 m/min, feed: 0.10 mm/rev, coolant: flood }
    }
}
"#;
    let res = compile_program(src, Some("syntec_22ta"), None, None);
    assert!(
        res.ok,
        "Freeform spline/ellipse turning profile failed:\n{}",
        res.validation.format_human()
    );
    let (vrep_src, exp_opt) = validate_source(src);
    assert!(vrep_src.ok());
    let exp = exp_opt.unwrap();
    let prof = &exp.profiles["handle_od"];
    assert!(
        prof.segments.iter().any(|s| s.kind == "arc"),
        "Expected ellipse/spline fitter to emit compact tangent G02/G03 arcs"
    );
    let nc = gcode_text(res.gcode.as_ref().unwrap());
    assert!(nc.contains("G02") || nc.contains("G03"), "Expected arc interpolation in G-code");
    let vrep = res.gcode_verification.as_ref().expect("gcode_verification");
    assert!(vrep.ok, "Freeform spline/ellipse G-code verification failed: {:?}", vrep.issues);
}

#[test]
fn lathe_knurling_and_between_centers_tailstock_work_end_to_end() {
    let src = r#"
clearnc v1
program "Knurled_Long_Shaft" {
    flavor: lathe
    units: metric
    material: "Aluminum 6061"
}

stock { form: round_bar, dia: 44mm, stick_out: 130mm }

tools {
    tool od1 { type: od_turn, insert: "CNMG120408", nose_rad: 0.8mm }
    tool knurl1 { type: knurl, width: 8mm, pitch: 0.8mm, pattern: diamond }
}

profile shaft_od (side: od) {
    start dia 12mm, z 0mm
    line to dia 40mm, z 0mm chamfer 1mm
    line to dia 40mm, z -100mm
    line to dia 44mm, z -100mm
}

setup "Op 1" {
    workholding { chuck: between_centers, jaw_face_z: -115mm, grip_len: 25mm }
    safety { max_spindle: 2500 rpm, safe_index: (dia 110mm, z 60mm) }
    step "Turn & Knurl" {
        turn_rough { tool: od1, profile: shaft_od, doc: 2mm, leave_dia: 0.4mm, speed: 240 m/min, feed: 0.25 mm/rev, coolant: flood }
        turn_finish { tool: od1, profile: shaft_od, speed: 300 m/min, feed: 0.12 mm/rev, coolant: flood }
        knurl {
            tool: knurl1,
            pattern: diamond,
            mode: form,
            pitch: 0.8mm,
            depth: 0.35mm,
            z_start: -15mm,
            z_end: -45mm,
            dwell: 0.5,
            speed: 250 rpm,
            feed: 0.15 mm/rev,
            coolant: flood
        }
    }
}
"#;
    let res = compile_program(src, Some("syntec_22ta"), None, None);
    assert!(res.ok, "Knurled long shaft failed:\n{}", res.validation.format_human());
    let vrep = res.gcode_verification.as_ref().expect("gcode_verification");
    assert!(vrep.ok, "Knurl G-code verification failed: {:?}", vrep.issues);

    let lsim = res.simulation.as_ref().unwrap().setups[0].lathe.as_ref().unwrap();
    assert_eq!(lsim.knurls.len(), 1);
    assert_eq!(lsim.knurls[0].pattern, "diamond");
    assert!(lsim.tailstock_initial_active, "between_centers must mark tailstock_initial_active");
    assert_eq!(lsim.tailstock_center_z_mm, Some(8.0));
}
