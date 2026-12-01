use std::collections::BTreeMap;
use std::path::PathBuf;

use clearnc::expander::expand_program;
use clearnc::gcode_verify::verify_compiled_gcode;
use clearnc::{
    builtin_machines, compile_program_full, parse, CompiledGcode, ControllerDialect, SimResolution,
    ValidationReport,
};

fn flatten_nc(gc: &CompiledGcode) -> String {
    match gc {
        CompiledGcode::Single(s) => s.clone(),
        CompiledGcode::Setups(map) => map.values().cloned().collect::<Vec<_>>().join("\n"),
    }
}

fn load_example(name: &str) -> String {
    let p = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("examples")
        .join(name);
    std::fs::read_to_string(&p).unwrap_or_else(|e| panic!("failed to read {}: {e}", p.display()))
}

fn active_feed_mode_at_line(nc: &str, needle: &str) -> Option<String> {
    let mut mode: Option<String> = None;
    for line in nc.lines() {
        let code = line.split('(').next().unwrap_or("").split(';').next().unwrap_or("");
        for tok in code.split_whitespace() {
            let up = tok.to_ascii_uppercase();
            if matches!(up.as_str(), "G94" | "G95" | "G98" | "G99") {
                mode = Some(up);
            }
        }
        if code.contains(needle) {
            return mode;
        }
    }
    None
}

#[test]
fn bug02_lathe_mm_per_min_feed_switches_feed_mode_on_all_12_controllers() {
    let ds = load_example("drive_shaft_lathe.cnc");
    assert!(ds.contains("feed:      0.28 mm/rev"));
    let src = ds.replacen("feed:      0.28 mm/rev", "feed:      80 mm/min", 1);

    let lathe_machines: Vec<_> = builtin_machines()
        .into_iter()
        .filter(|m| m.flavor == "lathe")
        .collect();
    assert_eq!(lathe_machines.len(), 12);

    for m in &lathe_machines {
        let res = compile_program_full(&src, Some(&m.id), None, None, Some(false), Some("standard"));
        assert!(
            res.ok,
            "lathe {} failed to compile mm/min feed:\n{}",
            m.id,
            res.validation.format_human()
        );
        let gv = res.gcode_verification.as_ref().expect("gcode_verification");
        assert!(
            gv.ok && gv.sim_collisions_total == 0 && gv.part_gouges_total == 0,
            "lathe {} failed verification: {:?}",
            m.id,
            gv.issues
        );
        let nc = flatten_nc(res.gcode.as_ref().expect("gcode"));
        let expected_per_min = match m.dialect {
            ControllerDialect::Siemens840d | ControllerDialect::OkumaOsp => "G94",
            _ => "G98",
        };
        let expected_per_rev = match m.dialect {
            ControllerDialect::Siemens840d | ControllerDialect::OkumaOsp => "G95",
            _ => "G99",
        };
        let mode_at_f80 = active_feed_mode_at_line(&nc, "F80.")
            .unwrap_or_else(|| panic!("lathe {} missing F80. in NC", m.id));
        assert_eq!(
            mode_at_f80, expected_per_min,
            "lathe {} emitted F80. under {mode_at_f80} instead of {expected_per_min}",
            m.id
        );
        let mode_at_finish = active_feed_mode_at_line(&nc, "F0.12")
            .unwrap_or_else(|| panic!("lathe {} missing F0.12 in NC", m.id));
        assert_eq!(
            mode_at_finish, expected_per_rev,
            "lathe {} did not restore {expected_per_rev} before turn_finish F0.12 (got {mode_at_finish})",
            m.id
        );
    }

    // Tamper check: removing G98 on fanuc_lathe must be caught by gcode_verify!
    let compiled = compile_program_full(&src, Some("fanuc_lathe"), None, None, Some(false), Some("standard"));
    let prog = parse(&src).expect("parse");
    let mut val = ValidationReport::default();
    let expanded = expand_program(&prog, &mut val);
    let plan = compiled.motion_plan.as_ref().unwrap();
    let nc = flatten_nc(compiled.gcode.as_ref().unwrap());
    let tampered = CompiledGcode::Single(nc.replace("\nG98\n", "\n"));
    let rep = verify_compiled_gcode(&expanded, plan, &tampered, "fanuc_lathe", None, SimResolution::Standard);
    assert!(
        !rep.ok && rep.issues.iter().any(|i| i.rule == "gcode_feed_mode_mismatch"),
        "expected gcode_feed_mode_mismatch when G98 is stripped before F80., got: {:?}",
        rep.issues
    );
}

#[test]
fn bug02_millturn_mm_per_min_turning_feed_switches_feed_mode_on_all_3_controllers() {
    let hub = load_example("drive_hub_integrex_i200st.cnc");
    assert!(hub.contains("feed:      0.26 mm/rev"));
    let src = hub.replacen("feed:      0.26 mm/rev", "feed:      80 mm/min", 1);

    let mt_machines: Vec<_> = builtin_machines()
        .into_iter()
        .filter(|m| m.flavor == "mill_turn")
        .collect();
    assert_eq!(mt_machines.len(), 3);

    for m in &mt_machines {
        let res = compile_program_full(&src, Some(&m.id), None, None, Some(false), Some("standard"));
        assert!(
            res.ok,
            "mill_turn {} failed to compile mm/min turning feed:\n{}",
            m.id,
            res.validation.format_human()
        );
        let gv = res.gcode_verification.as_ref().expect("gcode_verification");
        assert!(
            gv.ok && gv.sim_collisions_total == 0 && gv.part_gouges_total == 0,
            "mill_turn {} failed verification: {:?}",
            m.id,
            gv.issues
        );
        let nc = flatten_nc(res.gcode.as_ref().expect("gcode"));
        let expected_per_min = if m.dialect == ControllerDialect::OkumaOsp {
            "G94"
        } else {
            "G98"
        };
        let expected_per_rev = if m.dialect == ControllerDialect::OkumaOsp {
            "G95"
        } else {
            "G99"
        };
        let mode_at_f80 = active_feed_mode_at_line(&nc, "F80.")
            .unwrap_or_else(|| panic!("mill_turn {} missing F80. in NC", m.id));
        assert_eq!(
            mode_at_f80, expected_per_min,
            "mill_turn {} emitted F80. under {mode_at_f80} instead of {expected_per_min}",
            m.id
        );
        let mode_at_finish = active_feed_mode_at_line(&nc, "F0.12")
            .unwrap_or_else(|| panic!("mill_turn {} missing F0.12 in NC", m.id));
        assert_eq!(
            mode_at_finish, expected_per_rev,
            "mill_turn {} did not restore {expected_per_rev} before turn_finish F0.12 (got {mode_at_finish})",
            m.id
        );
    }
}

#[test]
fn bug17_corner_break_emits_real_cutting_moves_on_all_12_lathe_controllers() {
    let src = r#"clearnc v1
program "Corner_Break_Test" {
  flavor:   lathe
  units:    metric
  material: "EN8" (180 HB)
}
stock {
  form:      round_bar
  dia:       45mm
  stick_out: 110mm
}
tools {
  tool od_rough { type: od_turn, insert: "CNMG120408", hand: right, nose_rad: 0.8mm, approach: 95deg }
}
setup "Op" {
  workholding {
    chuck:      hard_3jaw
    grip_len:   25mm
    jaw_face_z: -90mm
  }
  datum { z_zero: finished_front_face }
  safety {
    safe_index:    (dia 180mm, z 50mm)
    clearance_rad: 2mm
    clearance_z:   2mm
    max_spindle:   2500 rpm
  }
  step "Chamfer and radius breaks" {
    corner_break {
      tool:   od_rough
      side:   od
      at_dia: dia 45mm
      at_z:   0mm
      kind:   chamfer
      size:   1mm
      speed:  900 rpm
      feed:   0.1 mm/rev
    }
    corner_break {
      tool:   od_rough
      side:   od
      dia:    dia 45mm
      at_z:   0mm
      kind:   radius
      size:   1.5mm
      speed:  900 rpm
      feed:   0.1 mm/rev
    }
  }
}
"#;

    let lathe_machines: Vec<_> = builtin_machines()
        .into_iter()
        .filter(|m| m.flavor == "lathe")
        .collect();
    assert_eq!(lathe_machines.len(), 12);

    for m in &lathe_machines {
        let res = compile_program_full(src, Some(&m.id), None, None, Some(false), Some("standard"));
        assert!(
            res.ok,
            "lathe {} failed corner_break compile:\n{}",
            m.id,
            res.validation.format_human()
        );
        let moves = &res.motion_plan.as_ref().unwrap().setups[0].moves;
        let cb_linear = moves
            .iter()
            .filter(|mv| mv.op_kind == "corner_break" && mv.kind == "linear")
            .count();
        let cb_arc = moves
            .iter()
            .filter(|mv| mv.op_kind == "corner_break" && matches!(mv.kind.as_str(), "arc_cw" | "arc_ccw"))
            .count();
        assert!(
            cb_linear >= 2,
            "lathe {} expected corner_break chamfer linear cuts, got {cb_linear}",
            m.id
        );
        assert!(
            cb_arc >= 1,
            "lathe {} expected corner_break radius arc cut, got {cb_arc}",
            m.id
        );
        let gv = res.gcode_verification.as_ref().expect("gcode_verification");
        assert!(
            gv.ok && gv.sim_collisions_total == 0 && gv.part_gouges_total == 0,
            "lathe {} corner_break verification failed: {:?}",
            m.id,
            gv.issues
        );
    }
}

#[test]
fn bug18_edge_chamfer_back_chamfer_infeed_and_face_groove_produce_distinct_gcode() {
    let ds = load_example("drive_shaft_lathe.cnc");
    let base_res = compile_program_full(&ds, Some("fanuc_lathe"), None, None, Some(false), Some("standard"));
    assert!(base_res.ok, "baseline drive_shaft failed: {}", base_res.validation.format_human());
    let base_gv = base_res.gcode_verification.as_ref().unwrap();
    assert!(base_gv.ok && base_gv.sim_collisions_total == 0 && base_gv.part_gouges_total == 0, "{:?}", base_gv.issues);
    let base_nc = flatten_nc(base_res.gcode.as_ref().unwrap());

    // 1. edge_chamfer 0.3mm -> 3mm changes G-code and verifies cleanly
    let src_ec = ds.replacen("edge_chamfer:  0.3mm", "edge_chamfer:  3mm", 1);
    let res_ec = compile_program_full(&src_ec, Some("fanuc_lathe"), None, None, Some(false), Some("standard"));
    assert!(res_ec.ok, "edge_chamfer 3mm failed: {}", res_ec.validation.format_human());
    let nc_ec = flatten_nc(res_ec.gcode.as_ref().unwrap());
    assert_ne!(nc_ec, base_nc, "edge_chamfer: 3mm must differ from edge_chamfer: 0.3mm");
    assert!(res_ec.gcode_verification.as_ref().unwrap().ok);

    // 2. back_chamfer 0.5mm -> 4mm changes G-code and verifies cleanly
    let src_bc = ds.replacen("back_chamfer:    0.5mm", "back_chamfer:    4mm", 1);
    let res_bc = compile_program_full(&src_bc, Some("fanuc_lathe"), None, None, Some(false), Some("standard"));
    assert!(res_bc.ok, "back_chamfer 4mm failed: {}", res_bc.validation.format_human());
    let nc_bc = flatten_nc(res_bc.gcode.as_ref().unwrap());
    assert_ne!(nc_bc, base_nc, "back_chamfer: 4mm must differ from back_chamfer: 0.5mm");
    assert!(res_bc.gcode_verification.as_ref().unwrap().ok);

    // 3. infeed flank_29deg -> radial changes G-code across Fanuc, Haas, Siemens, and Okuma
    let src_rad = ds.replacen("infeed:        flank_29deg", "infeed:        radial", 1);
    for ctrl in ["fanuc_lathe", "haas_st20", "siemens_828d_lathe", "okuma_lb3000_ex2"] {
        let r_flank = compile_program_full(&ds, Some(ctrl), None, None, Some(false), Some("standard"));
        let r_radial = compile_program_full(&src_rad, Some(ctrl), None, None, Some(false), Some("standard"));
        assert!(r_flank.ok && r_radial.ok, "{ctrl} thread compile failed");
        let gv_f = r_flank.gcode_verification.as_ref().unwrap();
        let gv_r = r_radial.gcode_verification.as_ref().unwrap();
        assert!(gv_f.ok && gv_f.sim_collisions_total == 0, "{ctrl} flank verify: {:?}", gv_f.issues);
        assert!(gv_r.ok && gv_r.sim_collisions_total == 0, "{ctrl} radial verify: {:?}", gv_r.issues);
        assert_ne!(
            flatten_nc(r_flank.gcode.as_ref().unwrap()),
            flatten_nc(r_radial.gcode.as_ref().unwrap()),
            "{ctrl}: infeed: flank_29deg vs radial must emit different G-code"
        );
    }

    // 4. groove side: face must NOT produce identical G-code to side: od
    let src_face = ds.replacen("side:          od", "side:          face", 1);
    assert_ne!(src_face, ds, "side: od edit must apply");
    let res_face = compile_program_full(&src_face, Some("fanuc_lathe"), None, None, Some(false), Some("standard"));
    if res_face.ok {
        let nc_face = flatten_nc(res_face.gcode.as_ref().unwrap());
        assert_ne!(nc_face, base_nc, "groove side: face must not produce identical G-code to side: od");
    }
}

#[test]
fn pr17_millturn_tilted_planes_and_ascii_comments_verified_across_all_3_machines() {
    let hub = load_example("drive_hub_integrex_i200st.cnc");
    for id in ["mazak_integrex_i200st", "mazak_integrex_i300s_smoothx", "okuma_multus_u3000"] {
        let res = compile_program_full(&hub, Some(id), None, None, Some(false), Some("standard"));
        assert!(res.ok, "{id} failed compile:\n{}", res.validation.format_human());
        let gv = res.gcode_verification.as_ref().unwrap();
        assert!(
            gv.ok && gv.sim_collisions_total == 0 && gv.part_gouges_total == 0,
            "{id} failed gcode_verify: {:?}",
            gv.issues
        );
        let nc = flatten_nc(res.gcode.as_ref().unwrap());
        assert!(
            nc.is_ascii(),
            "{id} emitted non-ASCII bytes in G-code!"
        );
        if id.starts_with("mazak_integrex") {
            assert!(
                nc.contains("I90. J90. K-90."),
                "{id} must emit Z-X-Z Euler G68.2 I90. J90. K-90. for B=90 C=0"
            );
            assert!(
                nc.contains("I360. J45. K-90."),
                "{id} must emit Z-X-Z Euler G68.2 I360. J45. K-90. for B=45 C=270"
            );
        }
    }

    // Tampering Mazak G68.2 back to old wrong convention (I0. J90. K0.) must fail verification!
    let compiled = compile_program_full(&hub, Some("mazak_integrex_i200st"), None, None, Some(false), Some("standard"));
    let prog = parse(&hub).expect("parse");
    let mut val = ValidationReport::default();
    let expanded = expand_program(&prog, &mut val);
    let plan = compiled.motion_plan.as_ref().unwrap();
    let mut mutated_map = BTreeMap::new();
    if let CompiledGcode::Setups(map) = compiled.gcode.as_ref().unwrap() {
        for (k, v) in map {
            mutated_map.insert(k.clone(), v.replace("I90. J90. K-90.", "I0. J90. K0."));
        }
    }
    let rep = verify_compiled_gcode(
        &expanded,
        plan,
        &CompiledGcode::Setups(mutated_map),
        "mazak_integrex_i200st",
        None,
        SimResolution::Standard,
    );
    assert!(
        !rep.ok && rep.max_deviation_mm > 1.0,
        "wrong Mazak G68.2 convention should fail verification, got: {:?}",
        rep.issues
    );
}
