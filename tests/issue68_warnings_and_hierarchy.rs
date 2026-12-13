//! Regression & contract tests for GitHub Issues #68 & #69:
//! 1. Tool-aware shallow facing warning (`CNC-M14` `face_mill_min_doc_plowing` in `validator.rs` & `process_health.rs`):
//!    - Solid flat endmill `0.15mm` / `0.35mm` SUS304 facing skim emits 0 plowing warnings.
//!    - Solid flat endmill `0.05mm` skim emits accurate solid-endmill wording (zero `"insert"`/`"wiper"` text).
//!    - Solid bull-nose endmill with explicit `corner_rad` uses that threshold with solid-endmill wording.
//!    - Indexable `face_mill` `0.35mm` still emits insert plowing warning (Issue #58 preserved).
//! 2. `Diagnostic.risk_tier` (`"high"` vs `"advisory"`), 1-based `setup_index`/`step_index`, and
//!    `CNC-SIM06` plain machinist language + `DiagnosticLocation { kind: "vise_grip", ... }`.
//! 3. `ProcessHealthOp` 4-level hierarchy metadata (`setup_index`, `stage_name`, `step_index`,
//!    1-based within-step `op_index`, `status_reason`).

use clearnc::diagnostics::classify_warning_risk_tier;
use clearnc::{compile_program_full, validate_source, Severity};

#[test]
fn issue68_solid_endmill_shallow_facing_is_tool_aware_in_validator_and_health() {
    let make_solid_src = |step_down_mm: f64| {
        format!(
            r#"clearnc v1
program "Issue68_SolidEndmill_Facing" {{
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}}
stock {{ form: block, size: (120mm, 90mm, 25mm) }}
tools {{
  tool fin_12 {{ pocket: 1, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 30mm, reach: 38mm, center_cutting: true }}
}}
setup "Setup 1 - Top Face (+Z)" (axis: +Z) {{
  workholding {{ type: vise, grip_z: 10mm, jaw_top_z: -12mm }}
  datum {{ work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }}
  safety {{ retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }}
  step "Skim finish top face" {{
    face_mill {{ tool: fin_12, from_z: {step_down_mm:.2}mm, to_z: 0mm, step_down: {step_down_mm:.2}mm, step_over: 55%, speed: 2400 rpm, feed: 480 mm/min, coolant: flood }}
  }}
}}
"#
        )
    };

    // 1. 0.15mm finishing skim with Ø12 solid carbide flat endmill -> 0 plowing warnings & optimal DOC health!
    let res_015 = compile_program_full(
        &make_solid_src(0.15),
        Some("mitsubishi_m80"),
        None,
        Some(6801),
        Some(false),
        Some("standard"),
    );
    assert!(
        res_015.ok,
        "0.15mm solid endmill facing should compile cleanly:\n{}",
        res_015.validation.format_human()
    );
    let plowing_015: Vec<_> = res_015
        .validation
        .diagnostics
        .iter()
        .filter(|d| d.rule == "face_mill_min_doc_plowing")
        .collect();
    assert!(
        plowing_015.is_empty(),
        "0.15mm solid flat_end_mill skim in SUS304 must emit 0 plowing warnings, got: {plowing_015:?}"
    );
    let health_015 = res_015
        .process_health
        .as_ref()
        .expect("process_health present");
    let fm_015 = health_015
        .ops
        .iter()
        .find(|o| o.op_kind == "face_mill")
        .expect("face_mill op in process_health");
    assert_eq!(
        fm_015.doc.as_ref().map(|g| g.status.as_str()),
        Some("optimal"),
        "0.15mm solid flat_end_mill skim must have optimal DOC gauge, got: {:?}",
        fm_015.doc
    );
    assert_eq!(
        fm_015.overall_status, "optimal",
        "0.15mm solid endmill skim should be optimal, got: {} ({:?})",
        fm_015.summary_note, fm_015.status_reason
    );
    assert!(fm_015.status_reason.is_none());

    // 2. 0.35mm skim with Ø12 solid carbide flat endmill -> also 0 plowing warnings!
    let (rep_035, _) = validate_source(&make_solid_src(0.35));
    assert!(rep_035.ok());
    assert!(
        !rep_035
            .diagnostics
            .iter()
            .any(|d| d.rule == "face_mill_min_doc_plowing"),
        "0.35mm solid flat_end_mill skim must emit 0 plowing warnings, got:\n{}",
        rep_035.format_human()
    );

    // 3. 0.05mm skim (< 0.10mm threshold) -> emits CNC-M14 with accurate solid-endmill wording (NO insert/wiper text!)
    let res_005 = compile_program_full(
        &make_solid_src(0.05),
        Some("mitsubishi_m80"),
        None,
        Some(6802),
        Some(false),
        Some("standard"),
    );
    assert!(res_005.ok);
    let warn_005 = res_005
        .validation
        .diagnostics
        .iter()
        .find(|d| {
            d.severity == Severity::Warning
                && d.code == "CNC-M14"
                && d.rule == "face_mill_min_doc_plowing"
        })
        .unwrap_or_else(|| {
            panic!(
                "Expected CNC-M14 face_mill_min_doc_plowing at 0.05mm solid endmill skim, got:\n{}",
                res_005.validation.format_human()
            )
        });
    assert!(
        warn_005.message.contains("Shallow facing skim (0.05mm)")
            && warn_005.message.contains("solid endmill 'fin_12'")
            && warn_005.message.contains("may rub instead of shearing cleanly"),
        "Unexpected solid-endmill warning message: {}",
        warn_005.message
    );
    let combined_005 = format!(
        "{} {}",
        warn_005.message.to_ascii_lowercase(),
        warn_005.hint.as_deref().unwrap_or("").to_ascii_lowercase()
    );
    assert!(
        !combined_005.contains("insert") && !combined_005.contains("wiper"),
        "Solid endmill warning must NEVER mention 'insert' or 'wiper': {combined_005}"
    );
    assert_eq!(warn_005.risk_tier.as_deref(), Some("advisory"));
    assert_eq!(warn_005.setup_index, Some(1));
    assert_eq!(warn_005.step_index, Some(1));

    let fm_005 = res_005
        .process_health
        .as_ref()
        .expect("process_health present")
        .ops
        .iter()
        .find(|o| o.op_kind == "face_mill")
        .expect("face_mill op");
    assert_eq!(fm_005.doc.as_ref().map(|g| g.status.as_str()), Some("low"));
    let doc_note_lc = fm_005
        .doc
        .as_ref()
        .and_then(|g| g.note.as_deref())
        .unwrap_or("")
        .to_ascii_lowercase();
    assert!(
        !doc_note_lc.contains("insert") && !doc_note_lc.contains("wiper"),
        "Solid endmill ProcessHealth DOC note must not mention insert/wiper: {doc_note_lc}"
    );
    assert_eq!(fm_005.overall_status, "caution");
    let reason_005 = fm_005
        .status_reason
        .as_deref()
        .expect("caution op must populate inline status_reason");
    assert!(
        reason_005.contains("0.05mm") && reason_005.contains("Shallow skim"),
        "Expected concise shallow skim status_reason, got: {reason_005}"
    );

    // 4. Solid bull-nose endmill with explicit corner_rad: 0.50mm uses explicit corner_rad with solid-endmill wording
    let bull_src = r#"clearnc v1
program "Issue68_BullNose_Facing" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (120mm, 90mm, 25mm) }
tools {
  tool bn_12 { pocket: 1, type: bull_nose_end_mill, dia: 12mm, corner_rad: 0.5mm, flutes: 4, flute_len: 30mm, reach: 38mm, center_cutting: true }
}
setup "Setup 1" (axis: +Z) {
  workholding { type: vise, grip_z: 10mm, jaw_top_z: -12mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "Skim with bull nose" {
    face_mill { tool: bn_12, from_z: 0.30mm, to_z: 0mm, step_down: 0.30mm, step_over: 55%, speed: 2400 rpm, feed: 480 mm/min, coolant: flood }
  }
}
"#;
    let (rep_bn, _) = validate_source(bull_src);
    assert!(rep_bn.ok());
    let bn_warn = rep_bn
        .diagnostics
        .iter()
        .find(|d| d.rule == "face_mill_min_doc_plowing")
        .expect("bull_nose_end_mill with 0.30mm < corner_rad 0.50mm must warn");
    assert!(bn_warn.message.contains("solid endmill 'bn_12'") && bn_warn.message.contains("R0.50mm"));
    assert!(!bn_warn.message.to_ascii_lowercase().contains("insert"));
    assert!(!bn_warn.hint.as_deref().unwrap_or("").to_ascii_lowercase().contains("insert"));

    // 5. Indexable face_mill at 0.35mm STILL emits insert plowing warning (Issue #58 preserved!)
    let indexable_src = r#"clearnc v1
program "Issue68_Indexable_FaceMill" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (140mm, 100mm, 25mm) }
tools {
  tool fm_50 { pocket: 1, type: face_mill, dia: 50mm, flutes: 4, reach: 40mm, material: indexable_carbide }
}
setup "Setup 1" (axis: +Z) {
  workholding { type: vise, grip_z: 10mm, jaw_top_z: -12mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "Face top" {
    face_mill { tool: fm_50, from_z: 2.0mm, to_z: 0mm, step_down: 0.35mm, step_over: 65%, speed: 600 rpm, feed: 240 mm/min, coolant: flood }
  }
}
"#;
    let (rep_idx, _) = validate_source(indexable_src);
    assert!(rep_idx.ok());
    let idx_warn = rep_idx
        .diagnostics
        .iter()
        .find(|d| d.code == "CNC-M14" && d.rule == "face_mill_min_doc_plowing")
        .expect("indexable face_mill at 0.35mm must still emit insert plowing warning");
    assert!(
        idx_warn.message.to_ascii_lowercase().contains("insert"),
        "Indexable face_mill warning must preserve insert wording, got: {}",
        idx_warn.message
    );
    assert_eq!(idx_warn.risk_tier.as_deref(), Some("advisory"));
}

#[test]
fn issue68_risk_tiers_setup_indices_and_cnc_sim06_vise_grip_location() {
    // Direct classification matrix verification
    for code in [
        "CNC-SIM02",
        "CNC-SIM03",
        "CNC-SIM04",
        "CNC-SIM05",
        "CNC-SIM06",
        "CNC-M03",
        "CNC-M05",
        "CNC-M09",
        "CNC-M11",
        "CNC-M12",
        "CNC-M22",
    ] {
        assert_eq!(
            classify_warning_risk_tier(code, "generic_rule"),
            "high",
            "{code} must classify as high risk"
        );
    }
    for (code, rule) in [
        ("CNC-M14", "face_mill_min_doc_plowing"),
        ("CNC-M15", "raw_corner_tight_stock_allowance"),
        ("CNC-M19", "stage_single_clamp"),
        ("CNC-M20", "finish_pass_split_across_stages"),
    ] {
        assert_eq!(
            classify_warning_risk_tier(code, rule),
            "advisory",
            "{code}/{rule} must classify as advisory"
        );
    }

    // Multi-setup L-bracket triggering CNC-M14 (Setup 1), CNC-M15 (Setup 2), and CNC-SIM06 (Setup 2)
    let src = r#"clearnc v1
program "Issue68_RiskTiers_And_Sim06" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}
params {
  stock_x   = 114.5mm
  stock_y   = 114.2mm
  stock_h   = 152.0mm
  left_alw  = 0.15mm
  back_alw  = 2.00mm
  base_alw  = 10.00mm
  part_x    = 114.0mm
  part_y    = 90.0mm
  part_h    = 140.0mm
  front_alw = stock_y - part_y - back_alw
  part_left_x  = -stock_x / 2 + left_alw
  part_right_x = part_left_x + part_x
  face_b_y     = stock_y / 2 - back_alw
  front_y      = face_b_y - part_y
}
stock { form: block, size: (stock_x, stock_y, stock_h) }
tools {
  tool face_63  { pocket: 1, type: face_mill,     dia: 63mm, flutes: 5, reach: 45mm, holder_dia: 63mm, max_step_over: 60% }
  tool rough_12 { pocket: 2, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 45mm, reach: 45mm, shank_dia: 12mm, holder_dia: 40mm, center_cutting: true }
}
safety { retract_z: 50mm, clearance_z: 2.0mm, cut_direction: climb }
contour base_a_front_trim {
  rect center: (0mm, front_y - front_alw / 2 - 2mm), size: (stock_x + 4mm, front_alw + 4mm)
}
contour base_a_outer {
  rect center: ((part_left_x + part_right_x) / 2, (front_y + face_b_y) / 2), size: (part_x, part_y), corner_rad: 5mm
}

setup "Setup 1 - Base Face A (+Z)" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -110.0mm }
  datum { work_offset: "G54", x_zero: stock_left, y_zero: stock_rear, z_zero: finished_top_face }
  defaults { coolant: flood }
  step "Rough and finish Base A" {
    face_mill       { tool: rough_12, from_z: base_alw, to_z: 0.8mm, step_down: 2.3mm, step_over: 60%, speed: 2050 rpm, feed: 500 mm/min }
    pocket          { tool: rough_12, boundary: base_a_front_trim, z_top: 0.8mm, z_bottom: -42.2mm, step_down: 4.3mm, step_over: 25%, entry: ramp(angle: 3deg), speed: 2050 rpm, feed: 430 mm/min }
    profile_outside { tool: rough_12, contour: base_a_outer, z_top: 0.8mm, z_bottom: -42.2mm, step_down: 5.0mm, datum_tag: "D_BASE_PERIM", speed: 2050 rpm, feed: 400 mm/min }
    face_mill       { tool: face_63, from_z: 0.8mm, to_z: 0.0mm, step_down: 0.35mm, step_over: 60%, speed: 430 rpm, feed: 180 mm/min }
  }
}

setup "Setup 2 - Back Face B (+Y)" (axis: +Y) {
  workholding {
    type: vise
    from_setup: 1
    flip: "stand_back_up"
    jaw_top_z: -85.0mm
  }
  datum {
    work_offset: "G55"
    xy_from_datum: "D_BASE_PERIM"
    part_thickness: stock_y - back_alw
    x_zero: part_left
    y_zero: part_front
    z_zero: finished_top_face
  }
  defaults { coolant: flood }
  step "Face Datum B" {
    face_mill { tool: face_63, from_z: back_alw, to_z: 0.0mm, step_down: 1.0mm, step_over: 60%, speed: 430 rpm, feed: 200 mm/min }
  }
}
"#;

    let res = compile_program_full(
        src,
        Some("mitsubishi_m80"),
        None,
        Some(6803),
        Some(false),
        Some("standard"),
    );
    assert!(res.ok, "Compile failed:\n{}", res.validation.format_human());

    // CNC-SIM06: high risk_tier, Setup 2, plain machinist language, kind: "vise_grip" location
    let sim06 = res
        .validation
        .diagnostics
        .iter()
        .find(|d| d.code == "CNC-SIM06")
        .expect("CNC-SIM06 must be emitted on Setup 2");
    assert_eq!(sim06.risk_tier.as_deref(), Some("high"));
    assert_eq!(sim06.setup_index, Some(2));
    assert_eq!(sim06.step_index, None);
    assert!(
        sim06.message.contains("Front (-Y) vise jaw only touches ~")
            && sim06.message.contains("jaw height on solid stock")
            && sim06.message.contains("% grip")
            && sim06.message.contains("pull out")
            && !sim06.message.contains("nominal jaw band"),
        "CNC-SIM06 message must use crisp machinist language, got: {}",
        sim06.message
    );
    let loc = sim06
        .location
        .as_ref()
        .expect("CNC-SIM06 must attach vise_grip DiagnosticLocation");
    assert_eq!(loc.kind.as_deref(), Some("vise_grip"));
    assert_eq!(loc.overlay_kind.as_deref(), Some("vise_grip"));
    assert_eq!(loc.setup_index, Some(2));
    assert!(loc.jaw_height_mm.unwrap_or(0.0) > 10.0);
    assert!(loc.solid_grip_mm.is_some());
    assert!(loc.contact_pct.is_some());
    assert!(loc.z_span.is_some());

    // Check serialized JSON fields match frontend contract 1:1
    let sim06_json = serde_json::to_value(sim06).expect("serialize Diagnostic");
    assert_eq!(sim06_json["risk_tier"], "high");
    assert_eq!(sim06_json["setup_index"], 2);
    assert_eq!(sim06_json["location"]["kind"], "vise_grip");
    assert_eq!(sim06_json["location"]["overlay_kind"], "vise_grip");
    assert_eq!(sim06_json["location"]["setup_index"], 2);

    // CNC-M14 plowing advisory on Setup 1 Step 1
    let m14 = res
        .validation
        .diagnostics
        .iter()
        .find(|d| d.code == "CNC-M14" && d.rule == "face_mill_min_doc_plowing")
        .expect("CNC-M14 plowing warning expected on Setup 1");
    assert_eq!(m14.risk_tier.as_deref(), Some("advisory"));
    assert_eq!(m14.setup_index, Some(1));
    assert_eq!(m14.step_index, Some(1));

    // CNC-M15 advisory (raw_corner_tight_stock_allowance on 0.15mm left_alw)
    if let Some(m15) = res.validation.diagnostics.iter().find(|d| d.code == "CNC-M15") {
        assert_eq!(m15.risk_tier.as_deref(), Some("advisory"));
        assert!(m15.setup_index.is_some());
    }
}

#[test]
fn issue69_process_health_carries_4level_hierarchy_and_inline_status_reason() {
    // 1. Single-stage multi-setup, multi-step, multi-op program:
    //    `stage_name` MUST be None; `op_index` MUST be 1-based within each step!
    let single_stage_src = r#"clearnc v1
program "Issue69_SingleStage_Hierarchy" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (120mm, 90mm, 30mm) }
tools {
  tool em_12 { pocket: 1, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 30mm, reach: 38mm, center_cutting: true }
  tool dr_6  { pocket: 2, type: twist_drill,   dia: 6mm,  flutes: 2, flute_len: 40mm, reach: 45mm, material: carbide }
}
contour pocket_a { rect center: (0mm, 0mm), size: (40mm, 30mm), corner_rad: 7mm }

setup "Setup 1 - Top (+Z)" (axis: +Z) {
  workholding { type: vise, grip_z: 10mm, jaw_top_z: -15mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }

  step "Face and rough pocket" {
    face_mill { tool: em_12, from_z: 0.05mm, to_z: 0mm, step_down: 0.05mm, step_over: 55%, speed: 2400 rpm, feed: 480 mm/min, coolant: flood }
    pocket    { tool: em_12, boundary: pocket_a, z_top: 0mm, z_bottom: -6mm, step_down: 2mm, step_over: 35%, entry: ramp(angle: 3deg), speed: 2400 rpm, feed: 480 mm/min, coolant: flood }
  }

  step "Drill mounting holes" {
    drill { tool: dr_6, at: [(-35mm, 0mm), (35mm, 0mm)], z_top: 0mm, depth: 10mm, peck: 3mm, speed: 2200 rpm, feed: 220 mm/min, coolant: flood }
  }
}

setup "Setup 2 - Bottom (-Z)" (axis: -Z) {
  workholding { type: vise, from_setup: 1, flip: "flip_front_to_back", jaw_top_z: -15mm }
  datum { work_offset: "G55", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }

  step "Skim bottom face" {
    face_mill { tool: em_12, from_z: 0.20mm, to_z: 0mm, step_down: 0.20mm, step_over: 55%, speed: 2400 rpm, feed: 480 mm/min, coolant: flood }
  }
}
"#;
    let res = compile_program_full(
        single_stage_src,
        Some("mitsubishi_m80"),
        None,
        Some(6901),
        Some(false),
        Some("standard"),
    );
    assert!(res.ok, "Compile failed:\n{}", res.validation.format_human());
    let health = res.process_health.as_ref().expect("process_health present");
    assert_eq!(health.ops.len(), 4, "Expected 4 evaluated ops, got: {:?}", health.ops.len());

    // Every single-stage op must have stage_name == None (and omitted in JSON)
    for op in &health.ops {
        assert_eq!(op.stage_name, None, "Single-stage op must not carry stage_name: {op:?}");
        let v = serde_json::to_value(op).unwrap();
        assert!(v.get("stage_name").is_none(), "stage_name should be omitted in JSON on single-stage setups");
    }

    // Exact 1-based (setup_index, step_index, op_index) within step!
    let coords: Vec<(usize, usize, usize, &str)> = health
        .ops
        .iter()
        .map(|o| (o.setup_index, o.step_index, o.op_index, o.op_kind.as_str()))
        .collect();
    assert_eq!(
        coords,
        vec![
            (1, 1, 1, "face_mill"),
            (1, 1, 2, "pocket"),
            (1, 2, 1, "drill"),
            (2, 1, 1, "face_mill"),
        ]
    );
    // Op 1.1.1 (0.05mm skim) is caution with concise inline status_reason
    assert_eq!(health.ops[0].overall_status, "caution");
    assert!(
        health.ops[0]
            .status_reason
            .as_deref()
            .is_some_and(|r| r.contains("0.05mm")),
        "Expected concise status_reason on warned op, got: {:?}",
        health.ops[0].status_reason
    );
    // Op 2.1.1 (0.20mm skim with solid endmill) is optimal with status_reason == None
    assert_eq!(health.ops[3].overall_status, "optimal");
    assert_eq!(health.ops[3].status_reason, None);

    // 2. Multi-stage strap-clamp setup: `stage_name` MUST carry "1A" / "1B"!
    let multi_stage_src = r#"clearnc v1
program "Issue69_MultiStage_Hierarchy" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6"
}
stock { form: block, size: (300mm, 120mm, 25mm) }
tools {
  tool fm_50 { pocket: 1, type: face_mill, dia: 50mm, flutes: 4, reach: 40mm, material: indexable_carbide }
}
setup "Setup 1 - Staged Plate (+Z)" (axis: +Z) {
  workholding {
    type: strap_clamps
    clamp_clearance: 3.0mm
    blend_overlap: 4.0mm
    stages: [
      stage(name: "1A", keep_out: [
        clamp(name: "c_a", edge: "+y", at: 120mm, width: 50mm, bite: 30mm, overhang: 40mm, z_top: 22mm, mirror: [x, y])
      ]),
      stage(name: "1B", keep_out: [
        clamp(name: "c_b", edge: "+y", at: 40mm, width: 50mm, bite: 30mm, overhang: 40mm, z_top: 22mm, mirror: [x, y])
      ])
    ]
  }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 35mm, clearance_z: 2mm, cut_direction: climb }
  step "Face top plate" {
    face_mill { tool: fm_50, from_z: 0mm, to_z: -1.0mm, step_down: 1.0mm, step_over: 65%, speed: 2400 rpm, feed: 1200 mm/min, coolant: flood }
  }
}
"#;
    let ms_res = compile_program_full(
        multi_stage_src,
        Some("mitsubishi_m80"),
        None,
        Some(6902),
        Some(false),
        Some("standard"),
    );
    assert!(ms_res.ok, "Multi-stage compile failed:\n{}", ms_res.validation.format_human());
    let ms_health = ms_res.process_health.as_ref().expect("process_health present");
    let stages: Vec<Option<&str>> = ms_health
        .ops
        .iter()
        .map(|o| o.stage_name.as_deref())
        .collect();
    assert!(
        stages.contains(&Some("1A")) && stages.contains(&Some("1B")),
        "Multi-stage ProcessHealth ops must carry stage_name '1A' and '1B', got: {stages:?}"
    );
    for op in &ms_health.ops {
        assert_eq!(op.setup_index, 1);
        assert!(op.step_index >= 1);
        assert!(op.op_index >= 1);
    }
}
