use clearnc::builder::ProgramBuilder;
use clearnc::diagnostics::{Diagnostic, Severity};
use clearnc::turning_geom::{
    hex_across_corners_from_af, hex_across_flats_from_ac, hex_radius_at_angle,
    hex_stiffness_eq_dia_from_af,
};
use clearnc::{compile_program_full, CompileResult};

fn errors(res: &CompileResult) -> Vec<&Diagnostic> {
    res.validation
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Error)
        .collect()
}

fn warnings(res: &CompileResult) -> Vec<&Diagnostic> {
    res.validation
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Warning)
        .collect()
}

fn compile_lathe(src: &str) -> CompileResult {
    compile_program_full(
        src,
        Some("fanuc_lathe"),
        None,
        None,
        Some(false),
        Some("standard"),
    )
}

fn hex_bolt_source(stock_block: &str, chuck: &str, safe_index_dia: f64) -> String {
    format!(
        r#"clearnc v1
program "Hex_Hydraulic_Fitting" {{
  flavor: lathe
  units: metric
  material: "4140 Alloy Steel"
}}
{stock_block}
tools {{
  tool od_rough  {{ type: od_turn,   insert: "CNMG120408", nose_rad: 0.8mm, hand: right }}
  tool od_finish {{ type: od_turn,   insert: "DNMG150404", nose_rad: 0.4mm, hand: right }}
  tool od_groove {{ type: od_groove, width: 3.0mm, max_depth: 10mm }}
  tool od_thread {{ type: od_thread, pitch_range: 1.0mm..3.0mm }}
  tool cutoff    {{ type: part_off,  width: 3.0mm, max_dia: 50mm }}
}}
profile hex_fitting_od (side: od) {{
  start dia 0mm, z 0mm
  line  dia 22mm, z 0mm chamfer 1.5mm
  line  dia 22mm, z -32mm fillet rad 1.0mm
  line  dia 37.5mm, z -32mm
}}
setup "Op 1 — Turn shank & leave 32mm AF hex head" {{
  workholding {{ chuck: {chuck}, grip_len: 20mm, jaw_face_z: -62mm }}
  datum {{ z0: finished_front_face }}
  safety {{ safe_index: (dia {safe_index_dia:.1}mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2800 rpm }}

  step "Face front of 32mm AF hex bar" {{
    face {{
      tool:    od_rough
      from_z:  1.0mm
      to_z:    0mm
      doc:     1.0mm
      speed:   160 m/min
      feed:    0.22 mm/rev
      coolant: flood
    }}
  }}

  step "Rough & finish Ø22mm shank leaving hex head untouched" {{
    turn_rough {{
      tool:      od_rough
      profile:   hex_fitting_od
      doc:       2.0mm
      leave_dia: 0.4mm
      leave_z:   0.1mm
      speed:     170 m/min
      feed:      0.24 mm/rev
      coolant:   flood
    }}
    turn_finish {{
      tool:    od_finish
      profile: hex_fitting_od
      speed:   210 m/min
      feed:    0.10 mm/rev
      coolant: flood
    }}
  }}

  step "Cut thread relief groove" {{
    groove {{
      tool:         od_groove
      side:         od
      z_start:      -24mm
      width:        3.0mm
      to_dia:       dia 19.0mm
      peck:         1.5mm
      edge_chamfer: 0.3mm
      speed:        110 m/min
      feed:         0.08 mm/rev
      coolant:      flood
    }}
  }}

  step "Cut M22x1.5 external thread" {{
    thread {{
      tool:          od_thread
      side:          od
      spec:          "M22x1.5"
      class:         "6g"
      z_start:       -1.5mm
      z_end:         -23mm
      infeed:        flank_29deg
      first_pass:    0.26mm
      min_pass:      0.06mm
      spring_passes: 2
      speed:         900 rpm
      coolant:       flood
    }}
  }}

  step "Part off hex fitting behind 18mm hex head" {{
    part_off {{
      tool:            cutoff
      at_z:            -50mm
      to_dia:          dia 0mm
      slow_feed_below: dia 12mm
      speed:           110 m/min
      feed:            0.07 mm/rev
      coolant:         flood
    }}
  }}
}}
"#
    )
}

#[test]
fn hex_bar_geometry_math_exact() {
    let af = 32.0;
    let ac = hex_across_corners_from_af(af);
    assert!((ac - 36.950_417_228_136_055).abs() < 1e-9);
    assert!((hex_across_flats_from_ac(ac) - af).abs() < 1e-9);

    let d_eq = hex_stiffness_eq_dia_from_af(af);
    // I_hex = (5*sqrt(3)/144) * AF^4 == (pi/64) * D_eq^4
    let i_hex = (5.0 * 3.0_f64.sqrt() / 144.0) * af.powi(4);
    let i_eq = (std::f64::consts::PI / 64.0) * d_eq.powi(4);
    assert!((i_hex - i_eq).abs() < 1e-6);
    assert!(d_eq > af && d_eq < ac);

    // Hex radial boundary: flat at 30 deg, corner at 0 deg and 60 deg
    let rf = af * 0.5;
    let rc = ac * 0.5;
    assert!((hex_radius_at_angle(0.0, rf) - rc).abs() < 1e-9);
    assert!((hex_radius_at_angle(std::f64::consts::PI / 6.0, rf) - rf).abs() < 1e-9);
    assert!((hex_radius_at_angle(std::f64::consts::PI / 3.0, rf) - rc).abs() < 1e-9);
}

#[test]
fn hex_bar_full_lathe_part_clears_across_corners_zero_errors_collisions_gouges() {
    let src = hex_bolt_source(
        "stock { form: hex_bar, across_flats: 32mm, stick_out: 65mm }",
        "hard_3jaw",
        120.0,
    );
    let res = compile_lathe(&src);
    assert!(res.ok, "Validation failed:\n{}", res.validation.format_human());
    assert!(
        warnings(&res).is_empty(),
        "Expected 0 warnings for hard_3jaw on hex_bar, got: {:?}",
        warnings(&res)
    );

    let ac = hex_across_corners_from_af(32.0); // ~36.95mm

    // 1. Verify G-code verification passes with 0 errors and 0 part gouges
    let gv = res.gcode_verification.as_ref().expect("gcode_verification");
    assert!(gv.ok, "G-code verification failed: {:?}", gv.issues);
    assert_eq!(gv.part_gouges_total, 0, "Expected 0 gouges");

    // 2. Verify simulation: 0 collisions, hex metadata serialized, hex head preserved
    let sim = res.simulation.as_ref().expect("simulation");
    assert_eq!(sim.collision_count, 0, "Expected 0 collisions: {:?}", sim.collisions);
    let lathe = sim.setups[0].lathe.as_ref().expect("lathe sim data");
    assert_eq!(lathe.stock_form.as_deref(), Some("hex_bar"));
    assert_eq!(lathe.stock_across_flats_mm, Some(32.0));
    assert!(
        (lathe.stock_dia_mm - ac).abs() < 0.05,
        "Expected stock_dia_mm ≈ {ac:.2}, got {}",
        lathe.stock_dia_mm
    );

    // Check serialized JSON contains stock_form & stock_across_flats_mm
    let sim_json = serde_json::to_value(lathe).expect("serialize lathe sim");
    assert_eq!(sim_json["stock_form"], "hex_bar");
    assert_eq!(sim_json["stock_across_flats_mm"], 32.0);

    // Check that before part-off (after turn_finish), front shank is Ø22 (r=11) and hex head near z=-40 is still at r ≈ AC/2
    let finish_snap = lathe
        .step_snapshots
        .iter()
        .find(|s| s.step_title.contains("Rough & finish"))
        .expect("turn_finish snapshot");
    let idx_shank = lathe
        .z_bins
        .iter()
        .enumerate()
        .min_by(|(_, a), (_, b)| ((*a + 15.0).abs()).partial_cmp(&((*b + 15.0).abs())).unwrap())
        .unwrap()
        .0;
    let idx_hex = lathe
        .z_bins
        .iter()
        .enumerate()
        .min_by(|(_, a), (_, b)| ((*a + 40.0).abs()).partial_cmp(&((*b + 40.0).abs())).unwrap())
        .unwrap()
        .0;
    assert!(
        (finish_snap.od_r[idx_shank] - 11.0).abs() < 0.25,
        "Expected turned shank r≈11.0mm, got {}",
        finish_snap.od_r[idx_shank]
    );
    assert!(
        (finish_snap.od_r[idx_hex] - ac * 0.5).abs() < 0.1,
        "Expected untouched hex head r≈{:.2}mm, got {}",
        ac * 0.5,
        finish_snap.od_r[idx_hex]
    );

    // 3. CRITICAL SAFETY: Verify motion plan facing, roughing & part-off approaches all clear across_corners!
    let plan = res.motion_plan.as_ref().expect("motion_plan");
    let moves = &plan.setups[0].moves;

    let face_rapid_dias: Vec<f64> = moves
        .iter()
        .filter(|m| m.op_kind == "face" && m.kind == "rapid")
        .filter_map(|m| m.dia)
        .collect();
    assert!(!face_rapid_dias.is_empty());
    for d in &face_rapid_dias {
        assert!(
            *d >= ac + 3.5,
            "Face rapid dia {d:.2}mm must clear across_corners ({ac:.2}mm) + 2*clr_r!"
        );
    }

    let rough_first_cut_dia = moves
        .iter()
        .filter(|m| m.op_kind == "turn_rough" && m.kind == "linear")
        .filter_map(|m| m.dia)
        .fold(0.0_f64, f64::max);
    assert!(
        rough_first_cut_dia > 32.0,
        "First OD roughing pass ({rough_first_cut_dia:.2}mm) must start cutting hex corners above AF=32mm!"
    );

    let part_off_start_dia = moves
        .iter()
        .filter(|m| m.op_kind == "part_off" && m.kind == "rapid")
        .filter_map(|m| m.dia)
        .fold(0.0_f64, f64::max);
    assert!(
        part_off_start_dia >= ac + 3.5,
        "Part-off rapid start dia ({part_off_start_dia:.2}mm) must clear across_corners ({ac:.2}mm) + 2*clr_r!"
    );

    // 4. Verify process health uses across_corners for initial facing Vc/RPM reference
    let health = res.process_health.as_ref().expect("process_health");
    let face_op = health
        .ops
        .iter()
        .find(|o| o.op_kind == "face")
        .expect("face op in process_health");
    let ref_dia = face_op.tool_dia_mm.expect("ref_dia on face op");
    assert!(
        (ref_dia - ac).abs() < 0.1,
        "Expected face reference diameter ≈ across_corners ({ac:.2}mm), got {ref_dia:.2}mm"
    );
}

#[test]
fn hex_bar_across_corners_spec_and_mismatch_validation() {
    // 1. Valid across_corners specification (derives across_flats = 32.0mm)
    let src_ac = hex_bolt_source(
        "stock { form: hex_bar, across_corners: 36.95mm, stick_out: 65mm }",
        "collet_hex",
        120.0,
    );
    let res_ac = compile_lathe(&src_ac);
    assert!(res_ac.ok, "across_corners spec failed:\n{}", res_ac.validation.format_human());
    assert!(
        warnings(&res_ac).is_empty(),
        "Expected 0 warnings for collet_hex: {:?}",
        warnings(&res_ac)
    );
    let lathe = res_ac.simulation.as_ref().unwrap().setups[0].lathe.as_ref().unwrap();
    assert_eq!(lathe.stock_form.as_deref(), Some("hex_bar"));
    assert!(
        (lathe.stock_across_flats_mm.unwrap() - 32.0).abs() < 0.05,
        "Expected derived AF ≈ 32.0mm, got {:?}",
        lathe.stock_across_flats_mm
    );

    // 2. Both across_flats and across_corners matching within 0.2mm -> OK
    let src_both_ok = hex_bolt_source(
        "stock { form: hex_bar, across_flats: 32mm, across_corners: 37.0mm, stick_out: 65mm }",
        "hard_3jaw",
        120.0,
    );
    let res_ok = compile_lathe(&src_both_ok);
    assert!(res_ok.ok, "Matching AF + AC should pass:\n{}", res_ok.validation.format_human());

    // 3. Geometrically inconsistent AF + AC (> 0.2mm mismatch) -> clean error
    let src_bad = hex_bolt_source(
        "stock { form: hex_bar, across_flats: 32mm, across_corners: 40.0mm, stick_out: 65mm }",
        "hard_3jaw",
        120.0,
    );
    let res_bad = compile_lathe(&src_bad);
    assert!(!res_bad.ok, "Inconsistent AF/AC must fail validation");
    assert!(
        errors(&res_bad)
            .iter()
            .any(|e| e.rule == "hex_bar_dimension_mismatch"),
        "Expected hex_bar_dimension_mismatch error, got: {:?}",
        errors(&res_bad)
    );
}

#[test]
fn hex_bar_workholding_validation_rules() {
    let stock = "stock { form: hex_bar, across_flats: 32mm, stick_out: 65mm }";

    // Valid chucks for hex_bar: zero errors, zero warnings
    for valid_chuck in ["hard_3jaw", "soft_3jaw", "three_jaw_hard", "three_jaw_soft", "collet_hex"] {
        let src = hex_bolt_source(stock, valid_chuck, 120.0);
        let res = compile_lathe(&src);
        assert!(
            res.ok,
            "Chuck '{valid_chuck}' should pass on hex_bar:\n{}",
            res.validation.format_human()
        );
        assert!(
            warnings(&res).is_empty(),
            "Chuck '{valid_chuck}' should produce 0 warnings on hex_bar, got: {:?}",
            warnings(&res)
        );
    }

    // Standard round collets warn on hex_bar
    for round_collet in ["collet", "collet_5c", "collet_er32"] {
        let src = hex_bolt_source(stock, round_collet, 120.0);
        let res = compile_lathe(&src);
        assert!(
            res.ok,
            "Round collet '{round_collet}' should warn (not hard-error CNC-U00):\n{}",
            res.validation.format_human()
        );
        assert!(
            warnings(&res)
                .iter()
                .any(|w| w.rule == "hex_bar_round_collet"),
            "Expected hex_bar_round_collet warning for '{round_collet}', got: {:?}",
            warnings(&res)
        );
    }

    // 4-jaw chuck warns on hex_bar (cannot center a 6-sided hex)
    for four_jaw in ["four_jaw", "hard_4jaw", "chuck_4jaw", "\"4jaw\""] {
        let src_4jaw = hex_bolt_source(stock, four_jaw, 120.0);
        let res_4jaw = compile_lathe(&src_4jaw);
        assert!(
            res_4jaw.ok,
            "{four_jaw} should warn cleanly:\n{}",
            res_4jaw.validation.format_human()
        );
        assert!(
            warnings(&res_4jaw)
                .iter()
                .any(|w| w.rule == "hex_bar_four_jaw_chuck"),
            "Expected hex_bar_four_jaw_chuck warning for {four_jaw}, got: {:?}",
            warnings(&res_4jaw)
        );
    }
}

#[test]
fn hex_bar_safe_index_checked_against_across_corners() {
    // AF = 32mm, AC = 36.95mm -> safe_index dia 35mm is ABOVE AF (32mm) but INSIDE rotating corners (36.95mm)!
    let src = hex_bolt_source(
        "stock { form: hex_bar, across_flats: 32mm, stick_out: 65mm }",
        "hard_3jaw",
        35.0,
    );
    let res = compile_lathe(&src);
    assert!(!res.ok, "safe_index=35mm must fail against AC=36.95mm");
    assert!(
        errors(&res)
            .iter()
            .any(|e| e.code == "CNC-L02" && e.rule == "lathe_safe_index"),
        "Expected CNC-L02 lathe_safe_index error, got: {:?}",
        errors(&res)
    );
}

#[test]
fn round_bar_sim_payload_omits_hex_fields() {
    let src = hex_bolt_source(
        "stock { form: round_bar, dia: 40mm, stick_out: 65mm }",
        "hard_3jaw",
        120.0,
    );
    let res = compile_lathe(&src);
    assert!(res.ok, "{}", res.validation.format_human());
    let lathe = res.simulation.as_ref().unwrap().setups[0].lathe.as_ref().unwrap();
    assert_eq!(lathe.stock_form, None);
    assert_eq!(lathe.stock_across_flats_mm, None);
    let json = serde_json::to_value(lathe).unwrap();
    assert!(json.get("stock_form").is_none());
    assert!(json.get("stock_across_flats_mm").is_none());
}

#[test]
fn hex_bar_stiffness_eq_dia_used_in_process_health() {
    // Compare initial facing deflection between:
    // - round_bar dia 32mm (stiffness D = 32.0)
    // - hex_bar across_flats 32mm (stiffness D_eq ≈ 33.67)
    // - round_bar dia 36.95mm (stiffness D = 36.95)
    let make_face_only = |stock_line: &str| {
        format!(
            r#"clearnc v1
program "Hex_Stiffness_Check" {{
  flavor: lathe
  units: metric
  material: "4140 Alloy Steel"
}}
{stock_line}
tools {{
  tool od_rough {{ type: od_turn, insert: "CNMG120408", nose_rad: 0.8mm, hand: right }}
}}
setup "Op 1" {{
  workholding {{ chuck: hard_3jaw, grip_len: 20mm, jaw_face_z: -90mm }}
  datum {{ z0: finished_front_face }}
  safety {{ safe_index: (dia 120mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2500 rpm }}
  step "Face end" {{
    face {{ tool: od_rough, from_z: 2.0mm, to_z: 0mm, doc: 2.0mm, speed: 160 m/min, feed: 0.25 mm/rev, coolant: flood }}
  }}
}}
"#
        )
    };
    let face_defl = |stock_line: &str| -> f64 {
        let res = compile_lathe(&make_face_only(stock_line));
        assert!(res.ok, "{}", res.validation.format_human());
        res.process_health
            .as_ref()
            .unwrap()
            .ops
            .iter()
            .find(|o| o.op_kind == "face")
            .unwrap()
            .deflection_um
    };

    let d_round_32 = face_defl("stock { form: round_bar, dia: 32mm, stick_out: 95mm }");
    let d_hex_32 = face_defl("stock { form: hex_bar, across_flats: 32mm, stick_out: 95mm }");
    let d_round_ac = face_defl("stock { form: round_bar, dia: 36.95mm, stick_out: 95mm }");

    assert!(
        d_round_ac < d_hex_32 && d_hex_32 < d_round_32,
        "Expected hex deflection ({d_hex_32:.2}um) strictly between round AC ({d_round_ac:.2}um) and round AF ({d_round_32:.2}um)"
    );
}

#[test]
fn builder_stock_hex_bar_and_millturn_hex_bar_work() {
    // 1. Builder helper produces valid ClearNC AST
    let mut b = ProgramBuilder::new("Hex_Builder_Test", "lathe", "6061-T6");
    b.stock_hex_bar(24.0, 50.0);
    let ast = b.build();
    assert!(ast.stock.iter().any(|(k, _)| k == "across_flats"));

    // 2. Mill-turn hex bar simulation & compilation
    let mt_src = r#"clearnc v1
program "MillTurn_Hex_Fitting" {
  flavor: mill_turn
  units: metric
  material: "6061-T6"
}
machine {
  kinematics: integrex_mill_turn_bc
  b_limits: -30deg..210deg
  c_limits: -360deg..360deg
  has_sub_spindle: false
  chuck_dia: 160mm
  clearance_sphere_rad: 150mm
}
stock { form: hex_bar, across_flats: 32mm, stick_out: 65mm }
tools {
  tool od_rough  { type: od_turn, insert: "CNMG120408", nose_rad: 0.8mm, hand: right }
  tool od_finish { type: od_turn, insert: "DNMG150404", nose_rad: 0.4mm, hand: right }
}
profile front_journal (side: od) {
  start dia 0mm, z 0mm
  line  dia 24mm, z 0mm chamfer 1.0mm
  line  dia 24mm, z -28mm
  line  dia 37.5mm, z -28mm
}
setup "Main Spindle" {
  workholding { main_chuck: hard_3jaw, grip_len: 20mm, jaw_face_z: -60mm, sub_spindle: false }
  datum { work_offset: "G54", z0: finished_front_face }
  safety { safe_index: (dia 130mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 3000 rpm }
  step "Face & turn front journal" {
    face { tool: od_rough, from_z: 1.0mm, to_z: 0mm, doc: 1.0mm, speed: 240 m/min, feed: 0.22 mm/rev, coolant: flood }
    turn_rough { tool: od_rough, profile: front_journal, doc: 2.0mm, leave_dia: 0.4mm, leave_z: 0.1mm, speed: 250 m/min, feed: 0.22 mm/rev, coolant: flood }
    turn_finish { tool: od_finish, profile: front_journal, speed: 300 m/min, feed: 0.10 mm/rev, coolant: flood }
  }
}
"#;
    let res = compile_program_full(
        mt_src,
        Some("mazak_integrex_i200st"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    assert!(res.ok, "Mill-turn hex_bar failed:\n{}", res.validation.format_human());
    let sim = res.simulation.as_ref().expect("mill-turn sim");
    assert_eq!(sim.collision_count, 0, "Expected 0 collisions: {:?}", sim.collisions);
    let m5 = sim.setups[0].mill5.as_ref().expect("mill5 sim data");
    assert_eq!(m5.stock_form, "mill_turn_hex_bar");
    assert_eq!(m5.stock_across_flats_mm, Some(32.0));
}
