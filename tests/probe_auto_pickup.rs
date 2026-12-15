//! Regression suite for ClearNC v0.26.0 language-native `touch_probe` specifications
//! and automatic datum pickup resolution (`PickupMode::Auto`).
//!
//! Verifies:
//! 1. Rich `touch_probe` specs (`stylus_dia`, `stylus_len`, `probe_protocol`, `approach_feed`,
//!    `measure_feed`, `overtravel`, `repeatability`) auto-bind without repeating `probe_tool:`
//!    on `locate_datum` / `datum_pickup`, emit touch-probe G-code cycles, and propagate specs
//!    to MotionPlan metadata and the setup card.
//! 2. Without a declared `touch_probe` tool, `pickup_mode: "auto"` defaults to Guided Macro
//!    (`#3006` / `#5021-#5023` -> `G10 L2`) on macro-capable controllers, and falls back cleanly
//!    to `M00` manual checklist on Siemens / Okuma controllers.
//! 3. Language-level overrides (`safety { datum_pickup: manual | guided_macro | probe }` and
//!    `locate_datum { method: manual | guided_macro | probe }`) take exact precedence in `auto`
//!    mode while keeping `PickupMode::resolve` 100% backward compatible.
//! 4. Validation rejects invalid `datum_pickup` / `method` / `probe_protocol` / negative specs
//!    and rejects explicit `probe` requests when no `type: touch_probe` tool is declared; live
//!    WASM schema exposes all new keys.
//! 5. Lathe, Mill 3-axis, Mill 5-axis, and Mill-Turn `auto` pickup smoke checks across
//!    multiple controllers (0 errors, 0 crashes).

use clearnc::compiler_mill3::PickupMode;
use clearnc::schema::build_schema;
use clearnc::{compile_program_with_pickup_mode, validate_source, CompileResult, CompiledGcode};

fn all_gcode(res: &CompileResult) -> String {
    match res.gcode.as_ref().expect("expected G-code output") {
        CompiledGcode::Single(s) => s.clone(),
        CompiledGcode::Setups(map) => map.values().cloned().collect::<Vec<_>>().join("\n"),
    }
}

fn setup_gcode(res: &CompileResult, idx: usize) -> String {
    match res.gcode.as_ref().expect("expected G-code output") {
        CompiledGcode::Single(s) => s.clone(),
        CompiledGcode::Setups(map) => map
            .values()
            .nth(idx)
            .cloned()
            .unwrap_or_else(|| panic!("missing setup index {idx} in gcode map")),
    }
}

fn code_part(line: &str) -> &str {
    let end = line.find([';', '(']).unwrap_or(line.len());
    &line[..end]
}

fn mill3_two_setup_program(
    probe_decl: &str,
    safety_extra: &str,
    locate_extra: &str,
) -> String {
    format!(
        r#"clearnc v1
program "Auto_Pickup_Mill3" {{
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}}
stock {{ form: block, size: (100mm, 70mm, 20mm) }}
tools {{
  tool face50 {{ pocket: 1, type: face_mill, dia: 50mm, flutes: 4, flute_len: 10mm, reach: 30mm }}
  tool em10   {{ pocket: 2, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 26mm, reach: 38mm, center_cutting: true }}
  {probe_decl}
}}
contour center_bore {{ circle center: (0mm, 0mm), dia: 24mm }}
contour outer_wall  {{ rect center: (0mm, 0mm), size: (96mm, 66mm), corner_rad: 4mm }}

setup "Op 1 - Bore and Perimeter" (axis: +Z) {{
  workholding {{ type: vise, jaw_top_z: -16mm, grip_z: 4mm, parallels_top_z: -20mm }}
  datum {{ work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }}
  safety {{ retract_z: 30mm, clearance_z: 2mm, cut_direction: climb{safety_extra} }}
  step "Face Top" {{
    face_mill {{ tool: face50, from_z: 1mm, to_z: 0mm, step_down: 1mm, step_over: 65%, speed: 2400 rpm, feed: 600 mm/min, coolant: flood }}
  }}
  step "Bore Datum" {{
    pocket {{ tool: em10, boundary: center_bore, z_top: 0mm, z_bottom: -15mm, step_down: 5mm, step_over: 45%, speed: 7000 rpm, feed: 800 mm/min, coolant: flood, datum_tag: "D_BORE" }}
    profile_outside {{ tool: em10, contour: outer_wall, z_top: 0mm, z_bottom: -15mm, step_down: 5mm, speed: 7000 rpm, feed: 800 mm/min, coolant: flood, datum_tag: "D_REAR_WALL" }}
  }}
}}

setup "Op 2 - Flip and Locate" (axis: -Z) {{
  workholding {{ type: vise, jaw_top_z: -12mm, grip_z: 6mm, parallels_top_z: -14.5mm }}
  datum {{ work_offset: "G55", xy_from_datum: "D_BORE", z_zero: finished_top_face }}
  safety {{ retract_z: 30mm, clearance_z: 2mm, cut_direction: climb{safety_extra} }}
  step "Deck Carrier Tab" {{
    face_mill {{ tool: face50, from_z: 4.5mm, to_z: 0mm, step_down: 2.25mm, step_over: 65%, speed: 2400 rpm, feed: 600 mm/min, coolant: flood }}
    reclamp {{ action: reseat_on_finished_walls, seats: [seat(feature: "D_REAR_WALL", against: fixed_jaw)], instruction: "Wipe chips and reseat Op 1 finished walls against fixed jaw." }}
  }}
  step "Locate G55" {{
    locate_datum {{
      work_offset: "G55"
      xy: bore(datum: "D_BORE", dia: 24mm, tol: 0.05mm)
      rotation: fixed_jaw(datum: "D_REAR_WALL")
      z: surface(at: (25mm, 0mm), expected_z: 0mm, tol: 0.3mm)
      manual_method: dial_indicator_bore
      manual_note: "Dial indicate Op 1 bore -> G55 X0 Y0"
      {locate_extra}
    }}
  }}
  step "Finish Bore" {{
    profile_inside {{ tool: em10, contour: center_bore, z_top: 0mm, z_bottom: -6mm, step_down: 3mm, speed: 7000 rpm, feed: 700 mm/min, coolant: flood }}
  }}
}}
"#
    )
}

#[test]
fn test1_auto_mode_uses_declared_touch_probe_without_probe_tool_and_propagates_specs() {
    let probe_decl = r#"tool p1 { pocket: 20, type: touch_probe, stylus_dia: 6mm, stylus_len: 50mm, probe_protocol: "renishaw", approach_feed: 1500 mm/min, measure_feed: 150 mm/min, overtravel: 3mm, repeatability: 0.001mm }"#;
    let src = mill3_two_setup_program(probe_decl, "", "");

    let res = compile_program_with_pickup_mode(
        &src,
        Some("mitsubishi_m80"),
        None,
        Some(2601),
        Some(false),
        Some("standard"),
        None,
        Some("auto"),
    );
    assert!(
        res.ok,
        "Auto mode with declared touch_probe failed:\n{}",
        res.validation.format_human()
    );

    let op2_nc = setup_gcode(&res, 1);
    assert!(op2_nc.contains("T20"), "Expected auto-bound pocket T20:\n{op2_nc}");
    assert!(op2_nc.contains("G65 P9832"), "Expected probe ON (G65 P9832):\n{op2_nc}");
    assert!(op2_nc.contains("G65 P9810") && op2_nc.contains("F1500."), "Expected approach_feed F1500. on protected positioning:\n{op2_nc}");
    assert!(op2_nc.contains("G65 P9814 D24. H0.05 S55 Q3."), "Expected bore probe cycle with overtravel Q3.:\n{op2_nc}");
    assert!(op2_nc.contains("G65 P9811 Z0. S55 Q3."), "Expected Z surface probe cycle with overtravel Q3.:\n{op2_nc}");
    assert!(op2_nc.contains("G65 P9833"), "Expected probe OFF (G65 P9833):\n{op2_nc}");
    assert!(op2_nc.contains("PROBE D6. L50. RENISHAW APP F1500. MEAS F150. OT 3."), "Expected probe spec comment:\n{op2_nc}");

    // Verify MotionPlan probe move metadata propagation
    let plan = res.motion_plan.as_ref().expect("motion plan");
    assert!(plan.tools_used.contains(&"p1".to_string()), "p1 should be in tools_used");
    let bore_mv = plan.setups[1]
        .moves
        .iter()
        .find(|m| m.kind == "probe" && m.meta["probe_cycle"].as_str() == Some("bore"))
        .expect("bore probe move");
    assert_eq!(bore_mv.tool_name.as_deref(), Some("p1"));
    assert_eq!(bore_mv.meta["probe_tool"].as_str(), Some("p1"));
    assert_eq!(bore_mv.meta["stylus_dia_mm"].as_f64(), Some(6.0));
    assert_eq!(bore_mv.meta["stylus_len_mm"].as_f64(), Some(50.0));
    assert_eq!(bore_mv.meta["probe_protocol"].as_str(), Some("renishaw"));
    assert_eq!(bore_mv.meta["approach_feed_mm_min"].as_f64(), Some(1500.0));
    assert_eq!(bore_mv.meta["measure_feed_mm_min"].as_f64(), Some(150.0));
    assert_eq!(bore_mv.meta["overtravel_mm"].as_f64(), Some(3.0));
    assert_eq!(bore_mv.meta["repeatability_mm"].as_f64(), Some(0.001));
    assert_eq!(bore_mv.feed, Some(150.0));

    let prot_mv = plan.setups[1]
        .moves
        .iter()
        .find(|m| m.kind == "probe" && m.meta["probe_cycle"].as_str() == Some("protected"))
        .expect("protected probe move");
    assert_eq!(prot_mv.feed, Some(1500.0));

    // Verify setup card tool crib & datum notes include rich touch_probe specs
    let card = res.setup_card.as_ref().expect("setup card");
    let probe_entry = card
        .tools
        .iter()
        .find(|t| t.name == "p1")
        .expect("p1 in setup card tools");
    assert_eq!(probe_entry.diameter_mm, Some(6.0));
    assert_eq!(probe_entry.declared_reach_mm, Some(50.0));
    assert!(
        card.setups[1]
            .datum
            .instructions
            .iter()
            .any(|s| s.contains("Touch probe 'p1'") && s.contains("renishaw") && s.contains("overtravel 3.00mm")),
        "Setup card datum instructions missing probe spec summary: {:?}",
        card.setups[1].datum.instructions
    );

    // Also test legacy `datum_pickup` without `probe_tool:` auto-binding `p1`
    let dp_src = r#"clearnc v1
program "Auto_DatumPickup_Legacy" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (100mm, 70mm, 24mm) }
tools {
  tool face50 { pocket: 1, type: face_mill, dia: 50mm, flutes: 4, flute_len: 10mm, reach: 30mm }
  tool em10   { pocket: 2, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 26mm, reach: 38mm, center_cutting: true }
  tool p1     { pocket: 20, type: touch_probe, stylus_dia: 6mm, stylus_len: 50mm, macro_family: "renishaw", approach_feed: 1500 mm/min, measure_feed: 150 mm/min, overtravel: 3mm }
}
contour center_bore { circle center: (0mm, 0mm), dia: 24mm }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -18mm, grip_z: 6mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "Bore" {
    pocket { tool: em10, boundary: center_bore, z_top: 0mm, z_bottom: -14mm, step_down: 4mm, step_over: 45%, speed: 7000 rpm, feed: 800 mm/min, coolant: flood, datum_tag: "D_BORE" }
  }
}
setup "Op 2" (axis: -Z) {
  workholding { type: vise, jaw_top_z: -16mm, grip_z: 6mm, parallels_top_z: -20mm }
  datum { work_offset: "G55", xy_from_datum: "D_BORE", z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "Pickup G55" {
    datum_pickup {
      work_offset: "G55"
      from_datum: "D_BORE"
      feature_type: bore
      nominal_dia: 24mm
      tol_dia: 0.05mm
      z_surface: 0mm
    }
  }
  step "Face Back" {
    face_mill { tool: face50, from_z: 1mm, to_z: 0mm, step_down: 1mm, step_over: 65%, speed: 2400 rpm, feed: 600 mm/min, coolant: flood }
  }
}
"#;
    let dp_res = compile_program_with_pickup_mode(
        dp_src,
        Some("mitsubishi_m80"),
        None,
        Some(2602),
        Some(false),
        Some("standard"),
        None,
        Some("auto"),
    );
    assert!(dp_res.ok, "datum_pickup auto-bind failed:\n{}", dp_res.validation.format_human());
    let dp_op2 = setup_gcode(&dp_res, 1);
    assert!(dp_op2.contains("G65 P9814 D24. H0.05 S55 Q3."), "Expected auto-bound probe on datum_pickup:\n{dp_op2}");
}

#[test]
fn test2_auto_mode_without_probe_defaults_to_guided_macro_and_falls_back_cleanly() {
    let src = mill3_two_setup_program("", "", "");

    // Macro-capable controllers emit Guided Macro (#3006 / #5021-#5023 -> G10 L2)
    for ctrl in ["mitsubishi_m80", "fanuc_mill", "haas_vf2ss"] {
        let res = compile_program_with_pickup_mode(
            &src,
            Some(ctrl),
            None,
            Some(2610),
            Some(false),
            Some("standard"),
            None,
            Some("auto"),
        );
        assert!(res.ok, "{ctrl} auto guided_macro failed:\n{}", res.validation.format_human());
        let op2_nc = setup_gcode(&res, 1);
        assert!(op2_nc.contains("#3006=1"), "{ctrl} missing #3006=1:\n{op2_nc}");
        assert!(op2_nc.contains("#5021"), "{ctrl} missing #5021:\n{op2_nc}");
        assert!(op2_nc.contains("#5022"), "{ctrl} missing #5022:\n{op2_nc}");
        assert!(op2_nc.contains("#5023"), "{ctrl} missing #5023:\n{op2_nc}");
        assert!(op2_nc.contains("G10 L2"), "{ctrl} missing G10 L2:\n{op2_nc}");
        assert!(!op2_nc.contains("G65 P9814"), "{ctrl} should not emit Renishaw probe without touch_probe:\n{op2_nc}");
    }

    // Controllers without Fanuc Macro B (Siemens / Okuma) fall back cleanly to M00 manual checklist
    for ctrl in ["siemens_828d_mill", "okuma_genos_m560v"] {
        let res = compile_program_with_pickup_mode(
            &src,
            Some(ctrl),
            None,
            Some(2611),
            Some(false),
            Some("standard"),
            None,
            Some("auto"),
        );
        assert!(res.ok, "{ctrl} auto fallback failed:\n{}", res.validation.format_human());
        assert!(
            res.validation.diagnostics.iter().any(|d| d.code == "CNC-GC07"),
            "{ctrl} expected CNC-GC07 fallback warning"
        );
        let op2_nc = setup_gcode(&res, 1);
        assert!(op2_nc.contains("M00"), "{ctrl} expected M00 manual checklist:\n{op2_nc}");
        for line in op2_nc.lines() {
            let code = code_part(line);
            assert!(
                !code.contains('#') && !code.contains("G65") && !code.contains("G10 L2"),
                "{ctrl} leaked Fanuc macro code `{line}`"
            );
        }
    }
}

#[test]
fn test3_language_overrides_and_backward_compatible_pickup_mode_resolution() {
    // PickupMode::resolve backward compatibility
    assert_eq!(PickupMode::resolve(None, None), PickupMode::Manual);
    assert_eq!(PickupMode::resolve(None, Some(true)), PickupMode::Probe);
    assert_eq!(PickupMode::resolve(Some("manual"), Some(true)), PickupMode::Manual);
    assert_eq!(PickupMode::resolve(Some("guided_macro"), None), PickupMode::GuidedMacro);
    assert_eq!(PickupMode::resolve(Some("guided"), None), PickupMode::GuidedMacro);
    assert_eq!(PickupMode::resolve(Some("macro"), None), PickupMode::GuidedMacro);
    assert_eq!(PickupMode::resolve(Some("probe"), None), PickupMode::Probe);
    assert_eq!(PickupMode::resolve(Some("auto"), None), PickupMode::Auto);

    let probe_decl = r#"tool p1 { pocket: 20, type: touch_probe, stylus_dia: 6mm, stylus_len: 50mm }"#;

    // 3a. `safety { datum_pickup: manual }` overrides auto even when a touch_probe is declared
    let src_safety_manual = mill3_two_setup_program(probe_decl, ", datum_pickup: manual", "");
    let res_sm = compile_program_with_pickup_mode(
        &src_safety_manual,
        Some("mitsubishi_m80"),
        None,
        Some(2620),
        Some(false),
        Some("standard"),
        None,
        Some("auto"),
    );
    assert!(res_sm.ok, "safety.datum_pickup: manual failed:\n{}", res_sm.validation.format_human());
    let nc_sm = setup_gcode(&res_sm, 1);
    assert!(nc_sm.contains("M00"), "Expected M00 manual checklist:\n{nc_sm}");
    assert!(!nc_sm.contains("G65 P9814"), "Should not probe when safety.datum_pickup is manual:\n{nc_sm}");
    assert!(!nc_sm.contains("#3006"), "Should not emit guided macro when safety.datum_pickup is manual:\n{nc_sm}");

    // 3b. Op-level `locate_datum { method: manual }` overrides auto even with a probe declared
    let src_op_manual = mill3_two_setup_program(probe_decl, "", "method: manual");
    let res_om = compile_program_with_pickup_mode(
        &src_op_manual,
        Some("mitsubishi_m80"),
        None,
        Some(2621),
        Some(false),
        Some("standard"),
        None,
        Some("auto"),
    );
    assert!(res_om.ok, "locate_datum.method: manual failed:\n{}", res_om.validation.format_human());
    let nc_om = setup_gcode(&res_om, 1);
    assert!(nc_om.contains("M00"), "Expected M00 manual checklist:\n{nc_om}");
    assert!(!nc_om.contains("G65 P9814"), "Op method: manual must beat declared probe:\n{nc_om}");
    assert!(!nc_om.contains("#3006"), "Op method: manual must not emit guided macro:\n{nc_om}");

    // 3c. Op-level `locate_datum { method: guided_macro }` forces Guided Macro even with a probe declared
    let src_op_guided = mill3_two_setup_program(probe_decl, "", "method: guided_macro");
    let res_og = compile_program_with_pickup_mode(
        &src_op_guided,
        Some("mitsubishi_m80"),
        None,
        Some(2622),
        Some(false),
        Some("standard"),
        None,
        Some("auto"),
    );
    assert!(res_og.ok, "locate_datum.method: guided_macro failed:\n{}", res_og.validation.format_human());
    let nc_og = setup_gcode(&res_og, 1);
    assert!(nc_og.contains("#3006=1") && nc_og.contains("G10 L2"), "Expected guided macro:\n{nc_og}");
    assert!(!nc_og.contains("G65 P9814"), "Op method: guided_macro must not emit Renishaw probe:\n{nc_og}");

    // 3d. Op-level `locate_datum { method: probe }` overrides `safety { datum_pickup: manual }`
    let src_op_probe = mill3_two_setup_program(probe_decl, ", datum_pickup: manual", "method: probe");
    let res_op = compile_program_with_pickup_mode(
        &src_op_probe,
        Some("mitsubishi_m80"),
        None,
        Some(2623),
        Some(false),
        Some("standard"),
        None,
        Some("auto"),
    );
    assert!(res_op.ok, "Op method: probe override failed:\n{}", res_op.validation.format_human());
    let nc_op = setup_gcode(&res_op, 1);
    assert!(nc_op.contains("G65 P9814"), "Op method: probe must override safety.datum_pickup: manual:\n{nc_op}");
}

#[test]
fn test4_validation_errors_and_schema_coverage() {
    // 4a. Unknown safety.datum_pickup value
    let bad_safety = mill3_two_setup_program("", ", datum_pickup: laser_tracker", "");
    let (rep, _) = validate_source(&bad_safety);
    assert!(!rep.ok(), "Expected error for invalid safety.datum_pickup");
    assert!(
        rep.diagnostics.iter().any(|d| d.rule == "invalid_datum_pickup_mode"),
        "Expected invalid_datum_pickup_mode, got:\n{}",
        rep.format_human()
    );

    // 4b. Unknown locate_datum.method value
    let bad_method = mill3_two_setup_program("", "", "method: vision_cam");
    let (rep, _) = validate_source(&bad_method);
    assert!(!rep.ok(), "Expected error for invalid locate_datum.method");
    assert!(
        rep.diagnostics.iter().any(|d| d.rule == "invalid_datum_pickup_method"),
        "Expected invalid_datum_pickup_method, got:\n{}",
        rep.format_human()
    );

    // 4c. Negative stylus_dia, negative approach_feed, unknown probe_protocol
    let bad_probe = mill3_two_setup_program(
        r#"tool p1 { pocket: 20, type: touch_probe, stylus_dia: -6mm, stylus_len: 0mm, probe_protocol: "bogus", approach_feed: -100 mm/min, overtravel: -2mm }"#,
        "",
        "",
    );
    let (rep, _) = validate_source(&bad_probe);
    assert!(!rep.ok(), "Expected validation errors for negative probe specs & bogus protocol");
    assert!(
        rep.diagnostics.iter().any(|d| d.rule == "invalid_probe_protocol"),
        "Expected invalid_probe_protocol, got:\n{}",
        rep.format_human()
    );
    assert!(
        rep.diagnostics.iter().any(|d| d.message.contains("stylus_dia")),
        "Expected stylus_dia positive-sign error, got:\n{}",
        rep.format_human()
    );

    // 4d. Requesting `probe` in safety.datum_pickup WITHOUT a declared touch_probe tool
    let missing_probe_safety = mill3_two_setup_program("", ", datum_pickup: probe", "");
    let (rep, _) = validate_source(&missing_probe_safety);
    assert!(!rep.ok(), "Expected error when safety.datum_pickup: probe has no touch_probe tool");
    assert!(
        rep.diagnostics.iter().any(|d| d.rule == "probe_pickup_requires_touch_probe" && d.message.contains("touch_probe")),
        "Expected probe_pickup_requires_touch_probe, got:\n{}",
        rep.format_human()
    );

    // 4e. Requesting `probe` in locate_datum.method WITHOUT a declared touch_probe tool
    let missing_probe_op = mill3_two_setup_program("", "", "method: probe");
    let (rep, _) = validate_source(&missing_probe_op);
    assert!(!rep.ok(), "Expected error when locate_datum.method: probe has no touch_probe tool");
    assert!(
        rep.diagnostics.iter().any(|d| d.rule == "probe_pickup_requires_touch_probe" && d.message.contains("touch_probe")),
        "Expected probe_pickup_requires_touch_probe, got:\n{}",
        rep.format_human()
    );

    // 4f. Live WASM schema exposes all new keys
    let schema = build_schema();
    let has_param = |item_name: &str, param_name: &str| {
        schema
            .operations
            .iter()
            .chain(schema.blocks.iter())
            .find(|o| o.name == item_name)
            .is_some_and(|o| o.params.iter().any(|p| p.name == param_name))
    };
    assert!(has_param("safety", "datum_pickup"), "schema missing safety.datum_pickup");
    assert!(has_param("locate_datum", "method"), "schema missing locate_datum.method");
    assert!(has_param("datum_pickup", "method"), "schema missing datum_pickup.method");
    for key in [
        "stylus_dia",
        "stylus_len",
        "probe_protocol",
        "macro_family",
        "approach_feed",
        "measure_feed",
        "overtravel",
        "repeatability",
    ] {
        assert!(has_param("tools", key), "schema missing tools.{key}");
    }
}

#[test]
fn test5_all_four_flavors_auto_pickup_smoke_across_controllers() {
    // 5a. Lathe (with touch_probe omitted from locate_datum.probe_tool, AND without touch_probe)
    let lathe_with_probe = r#"clearnc v1
program "Lathe_Auto_Probe" {
  flavor: lathe
  units: metric
  material: "6061-T6"
}
stock { form: round_bar, dia: 40mm, stick_out: 60mm }
tools {
  tool z_probe { type: touch_probe, stylus_dia: 6mm, stylus_len: 40mm, probe_protocol: "renishaw", measure_feed: 120 mm/min, overtravel: 2mm }
  tool od_r    { type: od_turn, nose_rad: 0.8mm }
}
setup "Op 1" {
  workholding { chuck: hard_3jaw, grip_len: 20mm, jaw_face_z: -48mm }
  datum { work_offset: "G54", z_zero: finished_front_face }
  safety { safe_index: (dia 140mm, z 45mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2600 rpm }
  step "Locate Z0" {
    locate_datum {
      work_offset: "G54"
      z: front_face(expected_z: 1.0mm, tol: 0.5mm)
      manual_method: skim_face
    }
  }
  step "Face" {
    face { tool: od_r, from_z: 1.0mm, to_z: 0mm, doc: 1.0mm, speed: 220 m/min, feed: 0.20 mm/rev, coolant: flood }
  }
}
"#;
    for (ctrl, probe_sig) in [
        ("syntec_22ta", "G65 P9811"),
        ("fanuc_lathe", "G65 P9811"),
        ("siemens_828d_lathe", "CYCLE978("),
        ("okuma_lb3000_ex2", "CALL OO10"),
    ] {
        let res = compile_program_with_pickup_mode(
            lathe_with_probe,
            Some(ctrl),
            None,
            Some(2650),
            Some(false),
            Some("standard"),
            None,
            Some("auto"),
        );
        assert!(res.ok, "lathe auto probe {ctrl} failed:\n{}", res.validation.format_human());
        let g = all_gcode(&res);
        assert!(g.contains(probe_sig), "lathe auto probe {ctrl} missing `{probe_sig}`:\n{g}");
    }

    let lathe_no_probe = lathe_with_probe
        .lines()
        .filter(|l| !l.contains("touch_probe"))
        .collect::<Vec<_>>()
        .join("\n");
    for ctrl in ["syntec_22ta", "siemens_828d_lathe", "okuma_lb3000_ex2"] {
        let res = compile_program_with_pickup_mode(
            &lathe_no_probe,
            Some(ctrl),
            None,
            Some(2651),
            Some(false),
            Some("standard"),
            None,
            Some("auto"),
        );
        assert!(res.ok, "lathe auto no-probe {ctrl} failed:\n{}", res.validation.format_human());
        assert!(all_gcode(&res).contains("M00"), "lathe no-probe {ctrl} should emit M00");
    }

    // 5b. Mill 5-axis (with touch_probe auto-bound, AND without touch_probe)
    let mill5_with_probe = r#"clearnc v1
program "Mill5_Auto_Probe" {
  flavor: mill_5axis
  units: metric
  material: "6061-T6"
}
machine { kinematics: trunnion_ac, a_limits: -110deg..110deg, c_limits: -360deg..360deg, clearance_sphere_rad: 110mm }
stock { form: block, size: (60mm, 60mm, 40mm) }
tools {
  tool p5      { pocket: 12, type: touch_probe, stylus_dia: 6mm, stylus_len: 50mm, approach_feed: 1800 mm/min, measure_feed: 150 mm/min }
  tool drill10 { pocket: 1, type: twist_drill, dia: 10mm, angle: 118deg, max_depth: 25mm, reach: 45mm }
}
setup "Op 1" {
  workholding { type: five_axis_vise, riser_height: 60mm }
  datum { work_offset: "G54", anchor: work_offset, x_zero: center, y_zero: center, z_zero: top_of_part }
  safety { retract_z: 30mm, clearance_z: 2mm, clearance_sphere_rad: 110mm }
  step "Locate Top" {
    locate_datum {
      work_offset: "G54"
      z: surface(expected_z: 0mm)
      tol: 0.1mm
    }
  }
  step "Angled Drill" {
    work_plane "Side_Face" (origin: (0mm, 30mm, -20mm), tilt_a: -90deg, rotate_c: 0deg) {
      drill { tool: drill10, at: [(0mm, 0mm)], z_top: 0mm, depth: 10mm, peck: 4mm, speed: 2400 rpm, feed: 240 mm/min, coolant: flood }
    }
  }
}
"#;
    for (ctrl, probe_sig) in [
        ("fanuc_5axis", "G65 P9811"),
        ("siemens_840d", "CYCLE978("),
        ("okuma_mu5000v", "CALL OO10"),
    ] {
        let res = compile_program_with_pickup_mode(
            mill5_with_probe,
            Some(ctrl),
            None,
            Some(2660),
            Some(false),
            Some("standard"),
            None,
            Some("auto"),
        );
        assert!(res.ok, "mill5 auto probe {ctrl} failed:\n{}", res.validation.format_human());
        let g = all_gcode(&res);
        assert!(g.contains(probe_sig), "mill5 auto probe {ctrl} missing `{probe_sig}`:\n{g}");
    }

    let mill5_no_probe = mill5_with_probe
        .lines()
        .filter(|l| !l.contains("touch_probe"))
        .collect::<Vec<_>>()
        .join("\n");
    for ctrl in ["fanuc_5axis", "siemens_840d", "okuma_mu5000v"] {
        let res = compile_program_with_pickup_mode(
            &mill5_no_probe,
            Some(ctrl),
            None,
            Some(2661),
            Some(false),
            Some("standard"),
            None,
            Some("auto"),
        );
        assert!(res.ok, "mill5 auto no-probe {ctrl} failed:\n{}", res.validation.format_human());
        assert!(all_gcode(&res).contains("M00"), "mill5 no-probe {ctrl} should emit M00");
    }

    // 5c. Mill-Turn (with touch_probe auto-bound, AND without touch_probe)
    let millturn_with_probe = r#"clearnc v1
program "MillTurn_Auto_Probe" {
  flavor: mill_turn
  units: metric
  material: "6061-T6"
}
stock { form: round_bar, dia: 50mm, stick_out: 70mm }
tools {
  tool mt_probe { type: touch_probe, stylus_dia: 6mm, stylus_len: 45mm, probe_protocol: "renishaw", measure_feed: 120 mm/min }
  tool od_r     { type: od_turn, nose_rad: 0.8mm }
}
setup "Op 1" {
  workholding { chuck: hard_3jaw, grip_len: 20mm, jaw_face_z: -55mm }
  datum { work_offset: "G54", z_zero: finished_front_face }
  safety { safe_index: (dia 150mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2600 rpm }
  step "Locate Z0" {
    locate_datum {
      work_offset: "G54"
      z: front_face(expected_z: 1.0mm, tol: 0.5mm)
    }
  }
  step "Face" {
    face { tool: od_r, from_z: 1.0mm, to_z: 0mm, doc: 1.0mm, speed: 220 m/min, feed: 0.20 mm/rev, coolant: flood }
  }
}
"#;
    for (ctrl, probe_sig) in [
        ("mazak_integrex_i200st", "G65 P9811"),
        ("okuma_multus_u3000", "CALL OO10"),
    ] {
        let res = compile_program_with_pickup_mode(
            millturn_with_probe,
            Some(ctrl),
            None,
            Some(2670),
            Some(false),
            Some("standard"),
            None,
            Some("auto"),
        );
        assert!(res.ok, "millturn auto probe {ctrl} failed:\n{}", res.validation.format_human());
        let g = all_gcode(&res);
        assert!(g.contains(probe_sig), "millturn auto probe {ctrl} missing `{probe_sig}`:\n{g}");
    }

    let millturn_no_probe = millturn_with_probe
        .lines()
        .filter(|l| !l.contains("touch_probe"))
        .collect::<Vec<_>>()
        .join("\n");
    for ctrl in ["mazak_integrex_i200st", "okuma_multus_u3000"] {
        let res = compile_program_with_pickup_mode(
            &millturn_no_probe,
            Some(ctrl),
            None,
            Some(2671),
            Some(false),
            Some("standard"),
            None,
            Some("auto"),
        );
        assert!(res.ok, "millturn auto no-probe {ctrl} failed:\n{}", res.validation.format_human());
        assert!(all_gcode(&res).contains("M00"), "millturn no-probe {ctrl} should emit M00");
    }
}

#[test]
fn test6_tool_order_language_control_with_none_override() {
    let make_src = |prog_extra: &str, top_safety: &str, setup_safety_extra: &str| {
        format!(
            r#"clearnc v1
program "ToolOrder_Auto" {{
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
  {prog_extra}
}}
stock {{ form: block, size: (100mm, 80mm, 20mm) }}
{top_safety}
tools {{
  tool spot {{ pocket: 1, type: spot_drill, dia: 10mm, angle: 90deg, reach: 30mm }}
  tool d5   {{ pocket: 2, type: twist_drill, dia: 5.0mm, max_depth: 30mm, reach: 40mm }}
}}
setup "Op 1" (axis: +Z) {{
  workholding {{ type: vise, jaw_top_z: -16mm, grip_z: 5mm }}
  datum {{ work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }}
  safety {{ retract_z: 25mm, clearance_z: 2mm, cut_direction: climb{setup_safety_extra} }}
  step "Hole A" {{
    spot_drill {{ tool: spot, at: [(-20mm, 0mm)], z_top: 0mm, depth: 2mm, speed: 3000 rpm, feed: 250 mm/min, coolant: flood }}
    drill      {{ tool: d5,   at: [(-20mm, 0mm)], z_top: 0mm, depth: 10mm, peck: 4mm, speed: 3000 rpm, feed: 300 mm/min, coolant: flood }}
  }}
  step "Hole B" {{
    spot_drill {{ tool: spot, at: [(20mm, 0mm)], z_top: 0mm, depth: 2mm, speed: 3000 rpm, feed: 250 mm/min, coolant: flood }}
    drill      {{ tool: d5,   at: [(20mm, 0mm)], z_top: 0mm, depth: 10mm, peck: 4mm, speed: 3000 rpm, feed: 300 mm/min, coolant: flood }}
  }}
}}
"#
        )
    };

    // 1. Omitted `tool_order` + `optimize_tool_changes: None` -> defaults to dependency-safe batching
    let src_default = make_src("", "", "");
    let res_default = compile_program_with_pickup_mode(
        &src_default,
        Some("mitsubishi_m80"),
        None,
        Some(2680),
        None,
        Some("standard"),
        None,
        Some("auto"),
    );
    assert!(res_default.ok, "default batched failed:\n{}", res_default.validation.format_human());
    let opt_default = res_default.optimization.as_ref().expect("opt summary");
    assert_eq!(opt_default.policy, "batched");
    assert!(
        opt_default.tool_changes_after < opt_default.tool_changes_before,
        "Expected dependency-safe batching to reduce tool changes: {opt_default:?}"
    );

    // 2. Program-level `tool_order: strict` + `optimize_tool_changes: None` -> strict
    let src_prog_strict = make_src("tool_order: strict", "", "");
    let res_prog_strict = compile_program_with_pickup_mode(
        &src_prog_strict,
        Some("mitsubishi_m80"),
        None,
        Some(2681),
        None,
        Some("standard"),
        None,
        Some("auto"),
    );
    assert!(res_prog_strict.ok, "program tool_order strict failed:\n{}", res_prog_strict.validation.format_human());
    let opt_ps = res_prog_strict.optimization.as_ref().expect("opt summary");
    assert_eq!(opt_ps.policy, "strict");
    assert_eq!(opt_ps.reordered_ops, 0);

    // 3. Top-level `safety { tool_order: strict }` inherited into setup -> strict
    let src_top_safety_strict = make_src("", "safety { tool_order: strict }", "");
    let res_tss = compile_program_with_pickup_mode(
        &src_top_safety_strict,
        Some("mitsubishi_m80"),
        None,
        Some(2682),
        None,
        Some("standard"),
        None,
        Some("auto"),
    );
    assert!(res_tss.ok, "top-level safety tool_order strict failed:\n{}", res_tss.validation.format_human());
    assert_eq!(res_tss.optimization.as_ref().unwrap().policy, "strict");

    // 4. Per-setup `safety { tool_order: strict }` overrides default batched -> strict
    let src_setup_strict = make_src("", "", ", tool_order: strict");
    let res_ss = compile_program_with_pickup_mode(
        &src_setup_strict,
        Some("mitsubishi_m80"),
        None,
        Some(2683),
        None,
        Some("standard"),
        None,
        Some("auto"),
    );
    assert!(res_ss.ok, "per-setup safety tool_order strict failed:\n{}", res_ss.validation.format_human());
    assert_eq!(res_ss.optimization.as_ref().unwrap().policy, "strict");

    // 5. Per-setup `safety { tool_order: batched }` overrides `program { tool_order: strict }` -> batched
    let src_setup_batched = make_src("tool_order: strict", "", ", tool_order: batched");
    let res_sb = compile_program_with_pickup_mode(
        &src_setup_batched,
        Some("mitsubishi_m80"),
        None,
        Some(2684),
        None,
        Some("standard"),
        None,
        Some("auto"),
    );
    assert!(res_sb.ok, "per-setup safety tool_order batched failed:\n{}", res_sb.validation.format_human());
    assert_eq!(res_sb.optimization.as_ref().unwrap().policy, "batched");
}
