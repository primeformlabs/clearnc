use clearnc::expander::expand_program;
use clearnc::gcode_verify::verify_compiled_gcode;
use clearnc::{compile_program_full, parse, CompiledGcode, SimResolution, ValidationReport};
use std::collections::BTreeMap;

fn tamper_and_verify(
    src: &str,
    controller: &str,
    mut mutate: impl FnMut(&str) -> (String, usize),
) -> (clearnc::gcode_verify::GcodeVerificationReport, usize) {
    let compiled = compile_program_full(
        src,
        Some(controller),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    assert!(
        compiled.ok,
        "baseline compile ({controller}) failed:\n{}",
        compiled.validation.format_human()
    );
    let base_gv = compiled.gcode_verification.as_ref().expect("gcode_verification");
    assert!(
        base_gv.ok && base_gv.part_gouges_total == 0,
        "baseline ({controller}) should have 0 gouges, got: {:#?}",
        base_gv.issues
    );

    let program = parse(src).expect("parse");
    let mut val = ValidationReport::default();
    let expanded = expand_program(&program, &mut val);
    let plan = compiled.motion_plan.as_ref().expect("motion_plan");
    let gcode = compiled.gcode.as_ref().expect("gcode");

    let mut tampered_line = 0usize;
    let mutated = match gcode {
        CompiledGcode::Single(s) => {
            let (m, ln) = mutate(s);
            tampered_line = ln;
            CompiledGcode::Single(m)
        }
        CompiledGcode::Setups(map) => {
            let mut out = BTreeMap::new();
            for (idx, (k, v)) in map.iter().enumerate() {
                if idx == 0 {
                    let (m, ln) = mutate(v);
                    tampered_line = ln;
                    out.insert(k.clone(), m);
                } else {
                    out.insert(k.clone(), v.clone());
                }
            }
            CompiledGcode::Setups(out)
        }
    };
    assert!(tampered_line > 0, "mutation did not match any G-code line for {controller}");

    let rep = verify_compiled_gcode(&expanded, plan, &mutated, controller, None, SimResolution::Standard);
    (rep, tampered_line)
}

fn replace_first_after(nc: &str, after_marker: &str, from: &str, to: &str) -> (String, usize) {
    let mut seen_marker = false;
    let mut replaced_line = 0usize;
    let lines: Vec<String> = nc
        .lines()
        .enumerate()
        .map(|(idx, line)| {
            if line.contains(after_marker) {
                seen_marker = true;
            }
            if seen_marker && replaced_line == 0 && line.contains(from) {
                replaced_line = idx + 1;
                line.replacen(from, to, 1)
            } else {
                line.to_string()
            }
        })
        .collect();
    (lines.join("\n"), replaced_line)
}

#[test]
fn mill5_g68_2_catches_tilted_wall_floor_and_origin_tamper() {
    let src = include_str!("../examples/manifold_5sided_mill5.cnc");

    for ctrl in ["fanuc_5axis", "mitsubishi_m80_5axis"] {
        // 1. Tilted pocket wall gouge inside Step 2 (Front Port -Y, circle rad 12mm, em8 -> max R=8mm)
        let (rep_wall, ln_wall) = tamper_and_verify(src, ctrl, |nc| {
            replace_first_after(nc, "FRONT PORT", "G01 X8.", "G01 X11.")
        });
        assert!(
            !rep_wall.ok && rep_wall.part_gouges_total > 0,
            "{ctrl}: expected CNC-GC06 on tilted pocket wall tamper"
        );
        let f_wall = rep_wall
            .gouges
            .iter()
            .find(|f| f.rule == "part_gouge_pocket_wall")
            .expect("expected part_gouge_pocket_wall finding");
        assert_eq!(f_wall.gcode_line, ln_wall, "{ctrl}: wrong gcode_line for wall tamper");
        assert!(f_wall.depth_mm >= 2.8, "{ctrl}: expected ~3mm gouge, got {}", f_wall.depth_mm);

        // 2. Tilted pocket floor overcut inside Step 2 (z_bottom: -7mm -> tampered to -9.5mm)
        let (rep_floor, ln_floor) = tamper_and_verify(src, ctrl, |nc| {
            replace_first_after(nc, "FRONT PORT", "G03 Z-7.", "G03 Z-9.5")
        });
        assert!(
            !rep_floor.ok && rep_floor.part_gouges_total > 0,
            "{ctrl}: expected CNC-GC06 on tilted floor overcut"
        );
        let f_floor = rep_floor
            .gouges
            .iter()
            .find(|f| f.rule == "part_gouge_floor")
            .expect("expected part_gouge_floor finding");
        assert_eq!(f_floor.gcode_line, ln_floor, "{ctrl}: wrong gcode_line for floor tamper");
        assert!(f_floor.depth_mm >= 2.4, "{ctrl}: expected ~2.5mm floor gouge, got {}", f_floor.depth_mm);

        // 3. Post-processor G68.2 origin shift (3mm X shift in work plane origin)
        let (rep_orig, _) = tamper_and_verify(src, ctrl, |nc| {
            replace_first_after(
                nc,
                "T02 M06",
                "G68.2 X0. Y-38. Z-24.",
                "G68.2 X3. Y-38. Z-24.",
            )
        });
        assert!(
            !rep_orig.ok && rep_orig.part_gouges_total > 0,
            "{ctrl}: expected CNC-GC06 on shifted G68.2 origin"
        );
        assert!(
            rep_orig
                .gouges
                .iter()
                .any(|f| f.rule == "part_gouge_pocket_wall" && f.depth_mm >= 2.8),
            "{ctrl}: expected >=2.8mm wall gouge from G68.2 origin shift, got: {:?}",
            rep_orig.gouges
        );
    }
}

#[test]
fn mill5_siemens_cycle800_catches_tilted_wall_and_origin_tamper() {
    let src = include_str!("../examples/manifold_5sided_mill5.cnc");

    // 1. Wall gouge inside CYCLE800 Step 2
    let (rep_wall, ln_wall) = tamper_and_verify(src, "siemens_840d", |nc| {
        replace_first_after(nc, "WORK PLANE FRONT PORT", "G01 X8.", "G01 X11.")
    });
    assert!(
        !rep_wall.ok && rep_wall.part_gouges_total > 0,
        "siemens_840d: expected CNC-GC06 on CYCLE800 wall tamper"
    );
    let f = rep_wall
        .gouges
        .iter()
        .find(|f| f.rule == "part_gouge_pocket_wall")
        .expect("expected part_gouge_pocket_wall finding");
    assert_eq!(f.gcode_line, ln_wall);
    assert!(f.depth_mm >= 2.8);

    // 2. Shifted CYCLE800 origin (X0 -> X3) with _MODE 27
    let (rep_orig, _) = tamper_and_verify(src, "siemens_840d", |nc| {
        replace_first_after(
            nc,
            "T2 M06",
            "CYCLE800(1,\"\",0,27,0.,-38.,-24.,",
            "CYCLE800(1,\"\",0,27,3.,-38.,-24.,",
        )
    });
    assert!(
        !rep_orig.ok
            && rep_orig
                .gouges
                .iter()
                .any(|f| f.rule == "part_gouge_pocket_wall" && f.depth_mm >= 2.8),
        "siemens_840d: expected wall gouge from CYCLE800 origin shift, got: {:?}",
        rep_orig.gouges
    );
}

#[test]
fn mill5_haas_dwo_g254_and_trunnion_bc_fanuc_catch_tilted_gouges() {
    let src = include_str!("../examples/manifold_5sided_mill5.cnc");

    // 1. Haas UMC-750 (G254 DWO with baked origin + trunnion_bc remapping)
    let (rep_haas_wall, ln_haas_wall) = tamper_and_verify(src, "haas_umc750", |nc| {
        replace_first_after(nc, "FRONT PORT", "G01 Y8.", "G01 Y11.")
    });
    assert!(
        !rep_haas_wall.ok
            && rep_haas_wall
                .gouges
                .iter()
                .any(|f| f.rule == "part_gouge_pocket_wall" && f.gcode_line == ln_haas_wall && f.depth_mm >= 2.8),
        "haas_umc750: expected wall gouge at L{ln_haas_wall}, got: {:?}",
        rep_haas_wall.gouges
    );

    let (rep_haas_floor, ln_haas_floor) = tamper_and_verify(src, "haas_umc750", |nc| {
        replace_first_after(nc, "FRONT PORT", "G03 Z31.", "G03 Z28.")
    });
    assert!(
        !rep_haas_floor.ok
            && rep_haas_floor
                .gouges
                .iter()
                .any(|f| f.rule == "part_gouge_floor" && f.gcode_line == ln_haas_floor && f.depth_mm >= 2.8),
        "haas_umc750: expected floor gouge at L{ln_haas_floor}, got: {:?}",
        rep_haas_floor.gouges
    );

    // 2. DN Solutions DVF5000 (Fanuc G68.2 with trunnion_bc in-plane rotation remapping)
    let (rep_dvf, ln_dvf) = tamper_and_verify(src, "dn_solutions_dvf5000", |nc| {
        replace_first_after(nc, "FRONT PORT", "G01 Y8.", "G01 Y11.")
    });
    assert!(
        !rep_dvf.ok
            && rep_dvf
                .gouges
                .iter()
                .any(|f| f.rule == "part_gouge_pocket_wall" && f.gcode_line == ln_dvf && f.depth_mm >= 2.8),
        "dn_solutions_dvf5000: expected wall gouge at L{ln_dvf}, got: {:?}",
        rep_dvf.gouges
    );

    // 3. Haas VF + TR160-2 (G254 DWO with trunnion_ab A-tilt / B-platter mapping)
    let (rep_tr_wall, ln_tr_wall) = tamper_and_verify(src, "haas_vf_tr160_2", |nc| {
        replace_first_after(nc, "FRONT PORT", "G01 X8.", "G01 X11.")
    });
    assert!(
        !rep_tr_wall.ok
            && rep_tr_wall
                .gouges
                .iter()
                .any(|f| f.rule == "part_gouge_pocket_wall" && f.gcode_line == ln_tr_wall && f.depth_mm >= 2.8),
        "haas_vf_tr160_2: expected wall gouge at L{ln_tr_wall}, got: {:?}",
        rep_tr_wall.gouges
    );

    // Omitting M13 (B-axis platter brake unclamp) before indexing B on trunnion_ab must be caught
    let (rep_tr_brake, _) = tamper_and_verify(src, "haas_vf_tr160_2", |nc| {
        replace_first_after(nc, "FRONT PORT", "M13 (UNCLAMP B-AXIS BRAKE)", "(MISSING M13)")
    });
    assert!(
        !rep_tr_brake.ok
            && rep_tr_brake
                .issues
                .iter()
                .any(|i| i.code == "CNC-GC02" && i.rule == "gcode_haas_rotary_brake_clamped"),
        "haas_vf_tr160_2: expected gcode_haas_rotary_brake_clamped when M13 removed, got: {:?}",
        rep_tr_brake.issues
    );
}

#[test]
fn mill5_okuma_oo88_catches_tilted_wall_and_origin_tamper() {
    let src = include_str!("../examples/manifold_5sided_mill5.cnc");

    // 1. Wall gouge inside Okuma CALL OO88 Step 2
    let (rep_wall, ln_wall) = tamper_and_verify(src, "okuma_mu5000v", |nc| {
        replace_first_after(nc, "FRONT PORT", "G01 X8.", "G01 X11.")
    });
    assert!(
        !rep_wall.ok
            && rep_wall
                .gouges
                .iter()
                .any(|f| f.rule == "part_gouge_pocket_wall" && f.gcode_line == ln_wall && f.depth_mm >= 2.8),
        "okuma_mu5000v: expected wall gouge at L{ln_wall}, got: {:?}",
        rep_wall.gouges
    );

    // 2. Shifted CALL OO88 origin (PX=0. -> PX=3.)
    let (rep_orig, _) = tamper_and_verify(src, "okuma_mu5000v", |nc| {
        replace_first_after(
            nc,
            "FRONT PORT",
            "CALL OO88 PX=0. PY=-38. PZ=-24.",
            "CALL OO88 PX=3. PY=-38. PZ=-24.",
        )
    });
    assert!(
        !rep_orig.ok
            && rep_orig
                .gouges
                .iter()
                .any(|f| f.rule == "part_gouge_pocket_wall" && f.depth_mm >= 2.8),
        "okuma_mu5000v: expected wall gouge from CALL OO88 origin shift, got: {:?}",
        rep_orig.gouges
    );
}

#[test]
fn millturn_catches_od_turn_sub_spindle_bore_and_g68_2_milling_gouges() {
    let src = include_str!("../examples/drive_hub_integrex_i200st.cnc");
    let ctrl = "mazak_integrex_i200st";

    // 1. Op 1 OD turning mode (M202): cut X34. -> X20. inside Step 2 rough turning
    let (rep_od, _) = tamper_and_verify(src, ctrl, |nc| {
        replace_first_after(nc, "STEP 2:", "X34.", "X20.")
    });
    assert!(
        !rep_od.ok
            && rep_od
                .gouges
                .iter()
                .any(|f| f.rule == "part_gouge_od_turn" && f.depth_mm >= 1.5),
        "mill_turn: expected part_gouge_od_turn on tampered OD rough pass, got: {:?}",
        rep_od.gouges
    );

    // 2. Op 2 Sub-spindle bore mode (G55 + M202): bore Ø22 -> Ø26 inside Step 11
    let (rep_bore, ln_bore) = tamper_and_verify(src, ctrl, |nc| {
        replace_first_after(nc, "STEP 11:", "Z-63.", "X26. Z-63.")
    });
    assert!(
        !rep_bore.ok
            && rep_bore
                .gouges
                .iter()
                .any(|f| f.rule == "part_gouge_id_bore" && f.gcode_line == ln_bore && f.depth_mm >= 1.8),
        "mill_turn: expected part_gouge_id_bore at L{ln_bore}, got: {:?}",
        rep_bore.gouges
    );

    // 3. Milling mode (M200 + G68.2) on the SECOND wrench flat in Step 6 (Wrench_Flat_C180, -X side)
    let (rep_mill, ln_mill) = tamper_and_verify(src, ctrl, |nc| {
        replace_first_after(nc, "WRENCH_FLAT_C180", "G01 Z-3.", "G01 Z-5.")
    });
    let f_mill = rep_mill
        .gouges
        .iter()
        .find(|f| f.rule == "part_gouge_floor")
        .expect("mill_turn: expected part_gouge_floor on tampered WRENCH_FLAT_C180");
    assert_eq!(f_mill.gcode_line, ln_mill);
    assert!(f_mill.depth_mm >= 1.8);
    assert!(
        f_mill.position_xyz[0] < -15.0,
        "mill_turn: expected 3D marker on -X side for WRENCH_FLAT_C180, got {:?}",
        f_mill.position_xyz
    );
}

#[test]
fn millturn_okuma_multus_catches_od_turn_and_m110_oo88_milling_gouges() {
    let src = include_str!("../examples/drive_hub_integrex_i200st.cnc");
    let ctrl = "okuma_multus_u3000";

    // 1. Op 1 OD turning mode (G140): cut X34. -> X20. inside Step 2 rough turning
    let (rep_od, _) = tamper_and_verify(src, ctrl, |nc| {
        replace_first_after(nc, "STEP 2:", "X34.", "X20.")
    });
    assert!(
        !rep_od.ok
            && rep_od
                .gouges
                .iter()
                .any(|f| f.rule == "part_gouge_od_turn" && f.depth_mm >= 1.5),
        "okuma_multus_u3000: expected part_gouge_od_turn on tampered OD rough pass, got: {:?}",
        rep_od.gouges
    );

    // 2. Milling mode (M110 + CALL OO88) on WRENCH_FLAT_C180 floor overcut
    let (rep_mill, ln_mill) = tamper_and_verify(src, ctrl, |nc| {
        replace_first_after(nc, "WRENCH_FLAT_C180", "G01 Z-3.", "G01 Z-5.")
    });
    let f_mill = rep_mill
        .gouges
        .iter()
        .find(|f| f.rule == "part_gouge_floor")
        .expect("okuma_multus_u3000: expected part_gouge_floor on tampered WRENCH_FLAT_C180");
    assert_eq!(f_mill.gcode_line, ln_mill);
    assert!(f_mill.depth_mm >= 1.8);
    assert!(
        f_mill.position_xyz[0] < -15.0,
        "okuma_multus_u3000: expected 3D marker on -X side for WRENCH_FLAT_C180, got {:?}",
        f_mill.position_xyz
    );
}
