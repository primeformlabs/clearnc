//! Regression tests for formal verification Phase 2 findings:
//! 1. 5-axis `emit_wp_cancel` pure tool-axis retract move & Haas safe retract ordering before G49/G255.
//! 2. `reclamp` datum-lock invalidation (`CNC-M12` `reclamp_requires_locate_datum`) vs in-place `clamp_swap`.
//! 3. `CNC-M14` unlocked Z-rotation when `locate_datum` omits `rotation` on non-vise workholding.
//! 4. Pre-`locate_datum` `face_mill` machining away a shallow datum feature (`CNC-M10` `datum_feature_machined_away`).
//! 5. 5-axis (`mill_5axis`) multi-setup datum guard parity (`CNC-M10`, `CNC-M12`, `CNC-M14`).

use clearnc::{compile_program_full, validate_source};

fn has_error(rep: &clearnc::diagnostics::ValidationReport, code: &str, rule: &str) -> bool {
    rep.diagnostics
        .iter()
        .any(|d| d.severity == clearnc::diagnostics::Severity::Error && d.code == code && d.rule == rule)
}

#[test]
fn mill5_wp_cancel_emits_pure_tool_axis_retract_and_haas_retracts_before_g49_g255() {
    // 1. Direct mathematical verification of `compute_wp_cancel_retract`:
    // On a 90° tilted side face (A = -90°, origin = (0, 40, -20), tool axis w = (0, 1, 0)),
    // a tool at local (10, 5, 2) sits at global (10, 42, -15). Retracting to retract_z = 30mm
    // must move purely along +w (zero lateral drift in u/v) by +28mm to global (10, 70, -15).
    let (u, v, w) = clearnc::compiler_mill5::work_plane_basis(-90.0, 0.0, 0.0);
    let orig = [0.0, 40.0, -20.0];
    let cur = [
        orig[0] + 10.0 * u[0] + 5.0 * v[0] + 2.0 * w[0],
        orig[1] + 10.0 * u[1] + 5.0 * v[1] + 2.0 * w[1],
        orig[2] + 10.0 * u[2] + 5.0 * v[2] + 2.0 * w[2],
    ];
    let (safe_pt, lx, ly, tz, delta) =
        clearnc::compiler_mill5::compute_wp_cancel_retract(orig, -90.0, 0.0, 0.0, cur, 30.0)
            .expect("must retract when cur_lz=2mm < retract_z=30mm");
    assert!((delta - 28.0).abs() < 1e-6);
    assert!((lx - 10.0).abs() < 1e-4 && (ly - 5.0).abs() < 1e-4 && (tz - 30.0).abs() < 1e-4);
    let mv = [safe_pt[0] - cur[0], safe_pt[1] - cur[1], safe_pt[2] - cur[2]];
    let dot_u = mv[0] * u[0] + mv[1] * u[1] + mv[2] * u[2];
    let dot_v = mv[0] * v[0] + mv[1] * v[1] + mv[2] * v[2];
    let dot_w = mv[0] * w[0] + mv[1] * w[1] + mv[2] * w[2];
    assert!(dot_u.abs() < 1e-4 && dot_v.abs() < 1e-4, "zero lateral drift required: ({dot_u}, {dot_v})");
    assert!((dot_w - 28.0).abs() < 1e-4, "must increase clearance by +28mm along +w, got {dot_w}");
    // Once already at retract_z, no redundant extra rapid is emitted
    assert!(
        clearnc::compiler_mill5::compute_wp_cancel_retract(orig, -90.0, 0.0, 0.0, safe_pt, 30.0)
            .is_none()
    );

    // 2. End-to-end 5-axis tilted compilation on Fanuc & Haas (verifying safe retract before G49/G255)
    let src = r#"clearnc v1
program "Mill5_Cancel_Retract" {
  flavor:   mill_5axis
  units:    metric
  material: "6061-T6"
  author:   engineer
}
machine {
  kinematics: trunnion_ac
  a_limits: -110deg..110deg
  c_limits: -360deg..360deg
  clearance_sphere_rad: 120mm
}
stock { form: block, size: (80mm, 80mm, 40mm) }
tools {
  tool drl8 { type: twist_drill, dia: 8mm, flutes: 2, flute_len: 30mm, reach: 45mm }
}
points side_hole { (0mm, 0mm) }
setup "Op 1 - 5-Axis Side Drill" {
  workholding { type: five_axis_vise, riser_height: 80mm }
  datum { work_offset: "G54", x_zero: center, y_zero: center, z_zero: top_of_part }
  safety { retract_z: 30mm, clearance_z: 2mm, clearance_sphere_rad: 120mm }
  step "Drill Side Face at A=-90" {
    work_plane "Side_90" (origin: (0mm, 40mm, -20mm), tilt_a: -90deg, rotate_c: 0deg) {
      drill {
        tool: drl8, at: side_hole,
        z_top: 0mm, depth: 12mm, peck: 4mm,
        speed: 3000 rpm, feed: 300 mm/min, coolant: flood
      }
    }
  }
}
"#;
    let res_haas = compile_program_full(src, Some("haas_umc750"), None, None, Some(true), Some("standard"));
    assert!(
        res_haas.ok,
        "haas_umc750 compile failed:\n{}\ngv={:?}",
        res_haas.validation.format_human(),
        res_haas.gcode_verification.as_ref().map(|g| &g.issues)
    );
    assert_eq!(res_haas.simulation.as_ref().unwrap().collision_count, 0);

    // 3. Defense-in-depth in post_mill5 (Haas UMC-750): even if a MotionPlan drops the final
    // retract before `work_plane_off` (leaving modal Z at cutting depth local_z = -5mm -> Haas Z35.),
    // Haas post MUST emit a safe local-Z rapid retract (`G00 Z70.`) BEFORE `G49` and `G255` and `G53 G00 Z0.`!
    let mut plan = res_haas.motion_plan.clone().expect("motion plan");
    let moves = &mut plan.setups[0].moves;
    let off_idx = moves.iter().position(|m| m.kind == "work_plane_off").expect("work_plane_off");
    let mut low_cut = moves[off_idx - 1].clone();
    low_cut.kind = "linear".into();
    low_cut.feed = Some(500.0);
    if let Some(obj) = low_cut.meta.as_object_mut() {
        obj.insert("local_z".into(), serde_json::json!(-5.0));
    }
    moves.insert(off_idx, low_cut);
    let (posted_files, _smap) =
        clearnc::post_mill5::post_mill5(&plan, "haas_umc750", None, 5001).expect("post_mill5");
    let nc = posted_files.values().cloned().collect::<Vec<_>>().join("\n");
    let g254_pos = nc.find("G254").expect("G254");
    let g255_pos = nc[g254_pos..].find("G255").expect("G255") + g254_pos;
    let between = &nc[g254_pos..g255_pos];
    // Origin Y=40mm -> rotated +Z=40mm, so safe retract_z=30mm maps to Haas DWO Z70.
    let retract_pos = between
        .rfind("G00 Z70.")
        .expect(&format!("expected Haas post defense-in-depth G00 Z70. retract before G49/G255 in:\n{between}"));
    let g49_pos = between.rfind("G49").expect(&format!("expected G49 before G255 in:\n{between}"));
    assert!(
        retract_pos < g49_pos,
        "Haas must retract to safe local Z before cancelling G49/G255:\n{between}"
    );
    let after_g255 = &nc[g255_pos..];
    assert!(
        after_g255.contains("G53 G00 Z0."),
        "Haas must emit G53 G00 Z0. after G255:\n{after_g255}"
    );
}

#[test]
fn mill3_reclamp_invalidates_datum_until_locate_datum_but_clamp_swap_preserves_it() {
    let bad_after_reclamp = r#"clearnc v1
program "ReclampMissingLocate" { flavor: mill_3axis, units: metric, material: "6061-T6" }
stock { form: block, size: (120mm, 80mm, 20mm) }
tools {
  tool em10 { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 40mm, center_cutting: true }
  tool fm50 { type: face_mill, dia: 50mm, flutes: 4, flute_len: 10mm, reach: 35mm }
}
contour outer { rect center: (0mm, 0mm), size: (110mm, 70mm), corner_rad: 5mm }
contour pkt { rect center: (0mm, 0mm), size: (30mm, 20mm), corner_rad: 5mm }
setup "Op 1" (axis: +Z) {
  datum { x_zero: center, y_zero: center, z_zero: top }
  safety { retract_z: 25mm, clearance_z: 2mm }
  step "Walls" {
    profile_outside { tool: em10, contour: outer, datum_tag: "D_WALL", z_top: 0mm, z_bottom: -20mm, step_down: 5mm, speed: 8000 rpm, feed: 1200 mm/min }
  }
}
setup "Op 2" (axis: -Z) {
  workholding { type: vise, from_setup: 1, flip: "180deg_about_x", parallels_top_z: -20mm }
  datum { work_offset: "G55", part_thickness: 20mm, x_zero: center, y_zero: center, z_zero: top }
  safety { retract_z: 25mm, clearance_z: 2mm }
  step "Deck" {
    face_mill { tool: fm50, from_z: 2mm, to_z: 0mm, step_down: 2mm, step_over: 65%, speed: 4000 rpm, feed: 1200 mm/min }
  }
  step "Reseat" {
    reclamp { action: reseat_on_finished_walls, seats: [seat(feature: "D_WALL", against: fixed_jaw)], instruction: "Reseat" }
  }
  step "CutWithoutRelocate" {
    pocket { tool: em10, boundary: pkt, z_top: 0mm, z_bottom: -5mm, step_down: 5mm, speed: 8000 rpm, feed: 1200 mm/min }
  }
}
"#;
    let (rep_bad, _) = validate_source(bad_after_reclamp);
    assert!(!rep_bad.ok(), "precision cut after reclamp without locate_datum must fail");
    assert!(
        has_error(&rep_bad, "CNC-M12", "reclamp_requires_locate_datum"),
        "expected CNC-M12 reclamp_requires_locate_datum, got:\n{}",
        rep_bad.format_human()
    );

    // In-place `reclamp { action: clamp_swap }` does NOT move the workpiece and must stay valid
    let ok_clamp_swap = r#"clearnc v1
program "InPlaceClampSwap" { flavor: mill_3axis, units: metric, material: "6061-T6" }
stock { form: block, size: (120mm, 80mm, 20mm) }
tools {
  tool em10 { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 40mm, center_cutting: true }
}
contour pkt { rect center: (0mm, 0mm), size: (30mm, 20mm), corner_rad: 5mm }
setup "Op 1" (axis: +Z) {
  workholding {
    type: strap_clamps
    keep_out: [clamp(name: "c1", center: (-50mm, 0mm), size: (20mm, 30mm), z_top: 12mm)]
  }
  datum { x_zero: center, y_zero: center, z_zero: top }
  safety { retract_z: 25mm, clearance_z: 2mm }
  step "SwapClamp" {
    reclamp { action: clamp_swap, release: ["c1"], instruction: "Move strap clamp c1" }
  }
  step "CutAfterSwap" {
    pocket { tool: em10, boundary: pkt, z_top: 0mm, z_bottom: -5mm, step_down: 5mm, speed: 8000 rpm, feed: 1200 mm/min }
  }
}
"#;
    let (rep_ok, _) = validate_source(ok_clamp_swap);
    assert!(
        rep_ok.ok(),
        "in-place clamp_swap must not trigger reclamp_requires_locate_datum:\n{}",
        rep_ok.format_human()
    );
}

#[test]
fn mill3_m14_catches_omitted_rotation_on_non_vise_single_bore_but_allows_axisym_and_vise() {
    let base = |wh: &str, cut_contour: &str| {
        format!(
            r#"clearnc v1
program "NonViseSingleBore" {{ flavor: mill_3axis, units: metric, material: "6061-T6" }}
stock {{ form: block, size: (120mm, 120mm, 20mm) }}
tools {{
  tool em10 {{ type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 40mm, center_cutting: true }}
  tool prb  {{ type: touch_probe, tip_dia: 6mm, reach: 60mm }}
}}
contour bore_c {{ circle center: (0mm, 0mm), dia: 32mm }}
contour off_pkt {{ rect center: (30mm, 0mm), size: (24mm, 24mm), corner_rad: 4mm }}
contour ctr_cb {{ circle center: (0mm, 0mm), dia: 44mm }}
setup "Op 1" (axis: +Z) {{
  datum {{ x_zero: center, y_zero: center, z_zero: top }}
  safety {{ retract_z: 25mm, clearance_z: 2mm }}
  step "Bore" {{
    pocket {{ tool: em10, boundary: bore_c, datum_tag: "D_BORE", z_top: 0mm, z_bottom: -20mm, step_down: 5mm, speed: 8000 rpm, feed: 1200 mm/min }}
  }}
}}
setup "Op 2" (axis: -Z) {{
  workholding {{ type: {wh}, from_setup: 1, flip: "180deg_about_x" }}
  datum {{ work_offset: "G55", part_thickness: 20mm, x_zero: datum_bore, y_zero: datum_bore, z_zero: top }}
  safety {{ retract_z: 25mm, clearance_z: 2mm }}
  step "LocateSingleBoreNoRot" {{
    locate_datum {{ work_offset: "G55", xy: bore(datum: "D_BORE", dia: 32mm), z: fresh_faced_top(z: 0mm), probe_tool: prb }}
  }}
  step "Cut" {{
    pocket {{ tool: em10, boundary: {cut_contour}, z_top: 0mm, z_bottom: -5mm, step_down: 5mm, speed: 8000 rpm, feed: 1200 mm/min }}
  }}
}}
"#
        )
    };

    // 1. strap_clamps + single bore + omitted rotation + off-center pocket -> CNC-M14 error
    let (rep_bad, _) = validate_source(&base("strap_clamps", "off_pkt"));
    assert!(!rep_bad.ok());
    assert!(
        has_error(&rep_bad, "CNC-M14", "rotation_not_locked"),
        "expected CNC-M14 on non-vise single-bore without rotation, got:\n{}",
        rep_bad.format_human()
    );

    // 2. strap_clamps + single bore + omitted rotation + strictly centered axisymmetric circle -> OK
    let (rep_axisym, _) = validate_source(&base("strap_clamps", "ctr_cb"));
    assert!(
        rep_axisym.ok(),
        "axisymmetric cut about origin should be allowed with 5-DOF single-bore lock:\n{}",
        rep_axisym.format_human()
    );

    // 3. vise + single bore + omitted rotation + off-center pocket -> OK (fixed jaw locks rotation)
    let (rep_vise, _) = validate_source(&base("vise", "off_pkt"));
    assert!(
        rep_vise.ok(),
        "vise fixed jaw physically locks rotation:\n{}",
        rep_vise.format_human()
    );
}

#[test]
fn mill3_catches_pre_locate_face_mill_machining_away_shallow_datum_feature() {
    // Same-side setup: Op 1 cuts a 3mm deep datum pocket; Op 2 faces down to -5mm before locate_datum
    let bad_same_side = r#"clearnc v1
program "FacedAwayShallowDatum" { flavor: mill_3axis, units: metric, material: "6061-T6" }
stock { form: block, size: (120mm, 80mm, 20mm) }
tools {
  tool em10 { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 40mm, center_cutting: true }
  tool fm50 { type: face_mill, dia: 50mm, flutes: 4, flute_len: 10mm, reach: 35mm }
  tool prb  { type: touch_probe, tip_dia: 6mm, reach: 60mm }
}
contour shallow_bore { circle center: (0mm, 0mm), dia: 28mm }
contour deep_bore { circle center: (30mm, 0mm), dia: 28mm }
setup "Op 1" (axis: +Z) {
  datum { x_zero: center, y_zero: center, z_zero: top }
  safety { retract_z: 25mm, clearance_z: 2mm }
  step "CutDatums" {
    pocket { tool: em10, boundary: shallow_bore, datum_tag: "D_SHALLOW", z_top: 0mm, z_bottom: -3mm, step_down: 3mm, speed: 8000 rpm, feed: 1200 mm/min }
    pocket { tool: em10, boundary: deep_bore, datum_tag: "D_DEEP", z_top: 0mm, z_bottom: -12mm, step_down: 4mm, speed: 8000 rpm, feed: 1200 mm/min }
  }
}
setup "Op 2" (axis: +Z) {
  workholding { type: vise, from_setup: 1, flip: "none" }
  datum { work_offset: "G55", x_zero: datum_bore, y_zero: datum_bore, z_zero: top }
  safety { retract_z: 25mm, clearance_z: 2mm }
  step "OverFace" {
    face_mill { tool: fm50, from_z: 0mm, to_z: -5mm, step_down: 2.5mm, step_over: 65%, speed: 4000 rpm, feed: 1200 mm/min }
  }
  step "LocateDestroyed" {
    locate_datum { work_offset: "G55", xy: bore(datum: "D_SHALLOW", dia: 28mm), rotation: fixed_jaw(), z: fresh_faced_top(z: -5mm), probe_tool: prb }
  }
}
"#;
    let (rep_bad, _) = validate_source(bad_same_side);
    assert!(!rep_bad.ok());
    assert!(
        has_error(&rep_bad, "CNC-M10", "datum_feature_machined_away"),
        "expected CNC-M10 datum_feature_machined_away for faced-away 3mm datum, got:\n{}",
        rep_bad.format_human()
    );

    // Probing the surviving 12mm-deep datum after facing to -5mm must pass cleanly
    let ok_deep = bad_same_side.replace("D_SHALLOW", "D_DEEP");
    let (rep_ok, _) = validate_source(&ok_deep);
    assert!(
        rep_ok.ok(),
        "surviving 12mm datum after facing to -5mm should pass:\n{}",
        rep_ok.format_human()
    );
}

#[test]
fn mill5_enforces_multi_setup_datum_guard_parity_m10_m12_m14() {
    // 1. CNC-M10 missing datum ref + CNC-M12 locate after precision cut + CNC-M12 reclamp without locate + CNC-M14 unlocked rotation
    let bad_mill5 = r#"clearnc v1
program "Mill5DatumGuards" { flavor: mill_5axis, units: metric, material: "6061-T6" }
machine { kinematics: trunnion_ac, a_limits: -110deg..110deg, c_limits: -360deg..360deg, clearance_sphere_rad: 120mm }
stock { form: block, size: (100mm, 100mm, 30mm) }
tools {
  tool em10 { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 45mm, center_cutting: true }
  tool fm50 { type: face_mill, dia: 50mm, flutes: 4, flute_len: 10mm, reach: 35mm }
  tool prb  { type: touch_probe, tip_dia: 6mm, reach: 60mm }
}
contour bore_c { circle center: (0mm, 0mm), dia: 28mm }
contour off_pkt { rect center: (25mm, 0mm), size: (20mm, 20mm), corner_rad: 4mm }
setup "Op 1" (axis: +Z) {
  workholding { type: five_axis_vise, riser_height: 80mm }
  datum { work_offset: "G54", x_zero: center, y_zero: center, z_zero: top_of_part }
  safety { retract_z: 30mm, clearance_z: 2mm, clearance_sphere_rad: 120mm }
  step "CutOp1Bore" {
    pocket { tool: em10, boundary: bore_c, datum_tag: "D_BORE", z_top: 0mm, z_bottom: -4mm, step_down: 4mm, speed: 8000 rpm, feed: 1200 mm/min }
  }
}
setup "Op 2" (axis: +Z) {
  workholding { type: fixture_plate, from_setup: 1, flip: "none" }
  datum { work_offset: "G55", x_zero: datum_bore, y_zero: datum_bore, z_zero: top_of_part }
  safety { retract_z: 30mm, clearance_z: 2mm, clearance_sphere_rad: 120mm }
  step "FaceAwayDatum" {
    face_mill { tool: fm50, from_z: 0mm, to_z: -6mm, step_down: 3mm, step_over: 65%, speed: 4000 rpm, feed: 1200 mm/min }
  }
  step "BadLocate" {
    locate_datum { work_offset: "G55", xy: bore(datum: "D_BORE", dia: 28mm), z: surface(z: -6mm), probe_tool: prb }
  }
  step "OffCenterUnlocked" {
    pocket { tool: em10, boundary: off_pkt, z_top: -6mm, z_bottom: -10mm, step_down: 4mm, speed: 8000 rpm, feed: 1200 mm/min }
  }
  step "LocateAfterCut" {
    locate_datum { work_offset: "G55", xy: bore(datum: "D_MISSING", dia: 28mm), z: surface(z: -6mm), probe_tool: prb }
  }
  step "ReclampWithoutRelocate" {
    reclamp { action: flip, instruction: "Flip part" }
    pocket { tool: em10, boundary: off_pkt, z_top: 0mm, z_bottom: -4mm, step_down: 4mm, speed: 8000 rpm, feed: 1200 mm/min }
  }
}
"#;
    let (rep_bad, _) = validate_source(bad_mill5);
    assert!(!rep_bad.ok());
    assert!(
        has_error(&rep_bad, "CNC-M10", "datum_feature_machined_away"),
        "expected CNC-M10 datum_feature_machined_away in mill_5axis:\n{}",
        rep_bad.format_human()
    );
    assert!(
        has_error(&rep_bad, "CNC-M14", "rotation_not_locked"),
        "expected CNC-M14 rotation_not_locked in mill_5axis:\n{}",
        rep_bad.format_human()
    );
    assert!(
        has_error(&rep_bad, "CNC-M12", "datum_pickup_order_or_probe"),
        "expected CNC-M12 datum_pickup_order_or_probe in mill_5axis:\n{}",
        rep_bad.format_human()
    );
    assert!(
        has_error(&rep_bad, "CNC-M10", "missing_datum_reference"),
        "expected CNC-M10 missing_datum_reference in mill_5axis:\n{}",
        rep_bad.format_human()
    );
    assert!(
        has_error(&rep_bad, "CNC-M12", "reclamp_requires_locate_datum"),
        "expected CNC-M12 reclamp_requires_locate_datum in mill_5axis:\n{}",
        rep_bad.format_human()
    );

    // 2. Valid 2-setup mill_5axis workflow with published datum + reclamp + full 6-DOF locate_datum
    let ok_mill5 = r#"clearnc v1
program "Mill5DatumGuardsValid" { flavor: mill_5axis, units: metric, material: "6061-T6" }
machine { kinematics: trunnion_ac, a_limits: -110deg..110deg, c_limits: -360deg..360deg, clearance_sphere_rad: 120mm }
stock { form: block, size: (100mm, 100mm, 30mm) }
tools {
  tool em10 { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 45mm, center_cutting: true }
  tool prb  { type: touch_probe, tip_dia: 6mm, reach: 60mm }
}
contour bore_c { circle center: (0mm, 0mm), dia: 28mm }
contour off_pkt { rect center: (25mm, 0mm), size: (20mm, 20mm), corner_rad: 4mm }
setup "Op 1" (axis: +Z) {
  workholding { type: five_axis_vise, riser_height: 80mm }
  datum { work_offset: "G54", x_zero: center, y_zero: center, z_zero: top_of_part }
  safety { retract_z: 30mm, clearance_z: 2mm, clearance_sphere_rad: 120mm }
  step "CutOp1Bore" {
    pocket { tool: em10, boundary: bore_c, datum_tag: "D_BORE", z_top: 0mm, z_bottom: -20mm, step_down: 5mm, speed: 8000 rpm, feed: 1200 mm/min }
  }
}
setup "Op 2" (axis: +Z) {
  workholding { type: fixture_plate, from_setup: 1, flip: "none" }
  datum { work_offset: "G55", xy_from_datum: "D_BORE", x_zero: datum_bore, y_zero: datum_bore, z_zero: top_of_part }
  safety { retract_z: 30mm, clearance_z: 2mm, clearance_sphere_rad: 120mm }
  step "ReclampAndLocate" {
    reclamp { action: flip, instruction: "Remount on fixture plate" }
    locate_datum { work_offset: "G55", xy: bore(datum: "D_BORE", dia: 28mm), rotation: edge_two_point(datum: "D_BORE", span: 60mm), z: surface(z: 0mm), probe_tool: prb }
  }
  step "OffCenterLocked" {
    pocket { tool: em10, boundary: off_pkt, z_top: 0mm, z_bottom: -5mm, step_down: 5mm, speed: 8000 rpm, feed: 1200 mm/min }
  }
}
"#;
    let (rep_ok, _) = validate_source(ok_mill5);
    assert!(
        rep_ok.ok(),
        "valid 2-setup mill_5axis datum handoff must pass:\n{}",
        rep_ok.format_human()
    );
}
