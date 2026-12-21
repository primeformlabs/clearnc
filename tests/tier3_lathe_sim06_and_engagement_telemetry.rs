//! Tier 3 integration tests for:
//! 1. Lathe chuck-jaw grip-contact safety auditing (`CNC-SIM06`):
//!    - Clamping air (jaw_face_z outside carried-over part stub / bar stock) -> blocking Error.
//!    - Short chuck grip (< 5mm or < 40% of declared grip_len) -> Warning.
//!    - Zero false positives across ALL shipped lathe examples (`examples/*lathe*.cnc`).
//! 2. `EngagementModulationStats` telemetry surfaced on `SetupMotion` and `ProcessHealthReport`
//!    when `engagement_feed_opt: true`, and strictly `None` when disabled.

use std::path::PathBuf;

use clearnc::compile_program_full;
use clearnc::diagnostics::Severity;

#[test]
fn lathe_sim06_catches_clamping_air_on_op2() {
    // Op 1 parts off a 30mm stub occupying Z[-30, 0].
    // Op 2 sets jaw_face_z: -50mm, grip_len: 15mm -> jaws span Z[-65, -50], completely in air!
    let src = r#"clearnc v1
program "Lathe_SIM06_Air_Grip" {
  flavor:   lathe
  units:    metric
  material: "6061-T6 Aluminum"
}
stock { form: round_bar, dia: 40mm, stick_out: 60mm }
tools {
  tool od_rough { type: od_turn, insert: "CNMG120408", nose_rad: 0.8mm, hand: right }
  tool part_off { type: part_off, width: 3mm, nose_rad: 0.2mm, hand: neutral, reach: 28mm }
}
setup "Op 1" {
  workholding { chuck: hard_3jaw, grip_len: 20mm, jaw_face_z: -55mm }
  datum { work_offset: G54, z_zero: stock_front }
  safety { safe_index: (dia 100mm, z 40mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 3000 rpm, jaw_margin: 3mm }
  step "Face" {
    face { tool: od_rough, from_z: 1mm, to_z: 0mm, doc: 1mm, speed: 200 m/min, feed: 0.2 mm/rev, coolant: flood }
  }
  step "Part" {
    part_off { tool: part_off, at_z: -30mm, to_dia: 0mm, speed: 120 m/min, feed: 0.08 mm/rev, coolant: flood }
  }
}
setup "Op 2" {
  workholding { chuck: hard_3jaw, workpiece: parted, grip_len: 15mm, jaw_face_z: -50mm }
  datum { work_offset: G55, z_zero: stock_front }
  safety { safe_index: (dia 100mm, z 40mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 3000 rpm, jaw_margin: 3mm }
  step "Face Op2" {
    face { tool: od_rough, from_z: 0.5mm, to_z: 0mm, doc: 0.5mm, speed: 200 m/min, feed: 0.15 mm/rev, coolant: flood }
  }
}
"#;
    let res = compile_program_full(src, Some("fanuc_lathe"), None, None, Some(true), Some("standard"));
    let sim = res.simulation.as_ref().expect("simulation present");
    assert!(
        sim.collisions
            .iter()
            .any(|c| c.code == "CNC-SIM06" && c.kind == "zero_chuck_grip"),
        "expected zero_chuck_grip CNC-SIM06 error, got collisions={:#?} warnings={:#?}",
        sim.collisions,
        sim.all_warnings()
    );
    assert!(
        res.validation
            .diagnostics
            .iter()
            .any(|d| d.code == "CNC-SIM06" && d.severity == Severity::Error),
        "expected blocking CNC-SIM06 diagnostic, got: {:#?}",
        res.validation.diagnostics
    );
}

#[test]
fn lathe_sim06_warns_on_short_chuck_grip() {
    // Op 1 parts off a 30mm stub occupying Z[-30, 0].
    // Op 2 sets jaw_face_z: -27mm, grip_len: 15mm -> jaws span Z[-42, -27], only ~3mm of solid grip!
    let src = r#"clearnc v1
program "Lathe_SIM06_Short_Grip" {
  flavor:   lathe
  units:    metric
  material: "6061-T6 Aluminum"
}
stock { form: round_bar, dia: 40mm, stick_out: 60mm }
tools {
  tool od_rough { type: od_turn, insert: "CNMG120408", nose_rad: 0.8mm, hand: right }
  tool part_off { type: part_off, width: 3mm, nose_rad: 0.2mm, hand: neutral, reach: 28mm }
}
setup "Op 1" {
  workholding { chuck: hard_3jaw, grip_len: 20mm, jaw_face_z: -55mm }
  datum { work_offset: G54, z_zero: stock_front }
  safety { safe_index: (dia 100mm, z 40mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 3000 rpm, jaw_margin: 3mm }
  step "Face" {
    face { tool: od_rough, from_z: 1mm, to_z: 0mm, doc: 1mm, speed: 200 m/min, feed: 0.2 mm/rev, coolant: flood }
  }
  step "Part" {
    part_off { tool: part_off, at_z: -30mm, to_dia: 0mm, speed: 120 m/min, feed: 0.08 mm/rev, coolant: flood }
  }
}
setup "Op 2" {
  workholding { chuck: hard_3jaw, workpiece: parted, grip_len: 15mm, jaw_face_z: -27mm }
  datum { work_offset: G55, z_zero: stock_front }
  safety { safe_index: (dia 100mm, z 40mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 3000 rpm, jaw_margin: 3mm }
  step "Face Op2" {
    face { tool: od_rough, from_z: 0.5mm, to_z: 0mm, doc: 0.5mm, speed: 200 m/min, feed: 0.15 mm/rev, coolant: flood }
  }
}
"#;
    let res = compile_program_full(src, Some("fanuc_lathe"), None, None, Some(true), Some("standard"));
    let sim = res.simulation.as_ref().expect("simulation present");
    assert!(
        sim.collisions.iter().all(|c| c.code != "CNC-SIM06"),
        "expected warning (not blocking error) for 3mm partial grip, got: {:#?}",
        sim.collisions
    );
    assert!(
        sim.all_warnings()
            .iter()
            .any(|w| w.code == "CNC-SIM06" && w.kind == "insufficient_chuck_grip"),
        "expected insufficient_chuck_grip CNC-SIM06 warning, got: {:#?}",
        sim.all_warnings()
    );
}

#[test]
fn all_shipped_lathe_examples_have_zero_sim06_false_positives() {
    let dir = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("examples");
    let mut checked = 0usize;
    for entry in std::fs::read_dir(&dir).expect("read examples dir") {
        let path = entry.expect("dir entry").path();
        let name = path.file_name().and_then(|s| s.to_str()).unwrap_or("");
        if !name.contains("lathe") || !name.ends_with(".cnc") {
            continue;
        }
        let src = std::fs::read_to_string(&path).expect("read example");
        let res = compile_program_full(&src, Some("fanuc_lathe"), None, None, Some(true), Some("standard"));
        let sim06_errors: Vec<_> = res
            .validation
            .diagnostics
            .iter()
            .filter(|d| d.code == "CNC-SIM06" && d.severity == Severity::Error)
            .collect();
        let sim06_warns: Vec<_> = res
            .validation
            .diagnostics
            .iter()
            .filter(|d| d.code == "CNC-SIM06" && d.severity == Severity::Warning)
            .collect();
        assert!(
            sim06_errors.is_empty() && sim06_warns.is_empty(),
            "{name} produced false-positive CNC-SIM06: errors={sim06_errors:#?} warns={sim06_warns:#?}"
        );
        checked += 1;
    }
    assert!(checked >= 3, "expected at least 3 shipped lathe examples, checked {checked}");
}

#[test]
fn engagement_modulation_stats_surfaced_only_when_enabled() {
    let base = r#"clearnc v1
program "Engagement_Telemetry_Check" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6 Aluminum"
}
stock { form: block, size: (120mm, 80mm, 25mm) }
tools {
  tool t1 { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 35mm, center_cutting: true }
}
contour pkt {
  rect center: (0mm, 0mm), size: (60mm, 40mm), corner_rad: 6mm
}
setup "Op 1" {
  workholding { type: vise, grip_z: 10mm, jaw_top_z: 10mm }
  datum { work_offset: G54, x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 25mm, clearance_z: 2mm, max_spindle: 10000 rpm, cut_direction: climb }
  step "Pocket" {
    pocket {
      tool: t1, boundary: pkt, z_top: 0mm, z_bottom: -6mm, step_down: 6mm, step_over: 2.5mm,
      entry: helix(dia: 8mm, ramp: 3deg), speed: 9000 rpm, feed: 1800 mm/min, plunge_feed: 500 mm/min,
      coolant: flood__OPT__
    }
  }
}
"#;
    let src_off = base.replace("__OPT__", "");
    let res_off = compile_program_full(&src_off, Some("fanuc_mill"), None, None, Some(true), Some("standard"));
    assert!(res_off.ok, "baseline failed:\n{}", res_off.validation.format_human());
    let plan_off = res_off.motion_plan.as_ref().expect("plan_off");
    assert!(plan_off.setups[0].engagement_opt.is_none(), "expected None when engagement_feed_opt is off");
    let ph_off = res_off.process_health.as_ref().expect("ph_off");
    assert!(ph_off.engagement_opt.is_none());
    assert!(ph_off.engagement_opt_summary.is_none());

    let src_on = base.replace("__OPT__", ", engagement_feed_opt: true");
    let res_on = compile_program_full(&src_on, Some("fanuc_mill"), None, None, Some(true), Some("standard"));
    assert!(res_on.ok, "enabled failed:\n{}", res_on.validation.format_human());
    let plan_on = res_on.motion_plan.as_ref().expect("plan_on");
    let s_stats = plan_on.setups[0]
        .engagement_opt
        .as_ref()
        .expect("expected SetupMotion.engagement_opt to be populated");
    assert!(s_stats.cutting_moves_evaluated > 0);
    let ph_on = res_on.process_health.as_ref().expect("ph_on");
    let p_stats = ph_on
        .engagement_opt
        .as_ref()
        .expect("expected ProcessHealthReport.engagement_opt to be populated");
    assert_eq!(p_stats.cutting_moves_evaluated, s_stats.cutting_moves_evaluated);
    assert!(
        ph_on
            .engagement_opt_summary
            .as_deref()
            .is_some_and(|s| s.contains("Engagement feed modulation:")),
        "expected engagement_opt_summary, got: {:?}",
        ph_on.engagement_opt_summary
    );

    // Ensure serialization omits engagement_opt when disabled and includes it when enabled.
    let json_off = serde_json::to_value(ph_off).expect("serialize off");
    assert!(json_off.get("engagement_opt").is_none());
    let json_on = serde_json::to_value(ph_on).expect("serialize on");
    assert!(json_on.get("engagement_opt").is_some());
}
