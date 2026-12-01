//! Comprehensive integration tests for ClearNC v0.15.0:
//! 1. 3-Tier Turning Cutting-Load, Insert-Edge DOC, Feed-vs-Nose-Radius, Roughness & Spindle Power (`CNC-L16`/`CNC-L17`)
//! 2. 3-Tier Milling Chip-Load, Drill Feed-per-Rev, Work-Hardening Rubbing & Spindle Power (`CNC-M13`/`CNC-M14`)
//! 3. Tool-Crib Manufacturer Box Ratings (`max_doc`, `max_feed`, `max_fz`, `vc_min`/`vc_max`, `wiper`, `high_feed`)
//! 4. Chamfer Mill Cone Bevel, Tip-to-Floor & Upper-Cone Wall Clearance (`CNC-M15`)
//! 5. 3-Axis Multi-Stage Stepped Tool-Holder Radial Clearance (`CNC-M12` `holder_stages`)
//! 6. 5-Axis Tilted Work-Envelope Machine Travel Limits (`CNC-5X06`)

use clearnc::diagnostics::{Severity, ValidationReport};
use clearnc::{compile_program, validate_source};

fn has_error(rep: &ValidationReport, code: &str, rule: &str) -> bool {
    rep.diagnostics
        .iter()
        .any(|d| d.severity == Severity::Error && d.code == code && d.rule == rule)
}

fn has_warning(rep: &ValidationReport, code: &str, rule: &str) -> bool {
    rep.diagnostics
        .iter()
        .any(|d| d.severity == Severity::Warning && d.code == code && d.rule == rule)
}

#[test]
fn turning_3mm_per_rev_and_insert_edge_doc_blocked_as_tier1_errors() {
    // User's exact scenario: 3.0 mm/rev on a CNMG120408 (R0.8mm nose) -> physically impossible!
    let bad_feed = r#"
clearnc v1
program "Lathe_3mm_Per_Rev" {
  flavor:   lathe
  units:    metric
  material: "EN8" (180 HB)
  author:   engineer
}
stock { form: round_bar, dia: 45mm, stick_out: 60mm }
tools {
  tool od_rough { type: od_turn, insert: "CNMG120408", hand: right, nose_rad: 0.8mm, approach: 95deg }
}
profile shaft (side: od) {
  start dia 0mm, z 0mm
  line  dia 38mm, z 0mm
  line  dia 38mm, z -40mm
}
setup "Op 1" {
  workholding { chuck: hard_3jaw, grip_len: 18mm, jaw_face_z: -50mm }
  datum { z_zero: finished_front_face }
  safety { safe_index: (dia 180mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2500 rpm }
  step "Rough" {
    turn_rough { tool: od_rough, profile: shaft, doc: 2.0mm, leave_dia: 0.4mm, leave_z: 0.1mm, speed: 180 m/min, feed: 3.0 mm/rev, coolant: flood }
  }
}
"#;
    let (rep, _) = validate_source(bad_feed);
    assert!(
        has_error(&rep, "CNC-L16", "lathe_feed_exceeds_insert_geometry"),
        "Expected CNC-L16 feed > insert geometry error for 3.0 mm/rev, got: {:?}",
        rep.diagnostics
    );

    // DOC 12mm exceeds 85% of CNMG120408 12.9mm edge (10.96mm max) -> clamp crashes into bar!
    let bad_doc = bad_feed
        .replace("feed: 3.0 mm/rev", "feed: 0.25 mm/rev")
        .replace("doc: 2.0mm", "doc: 12.0mm");
    let (rep_doc, _) = validate_source(&bad_doc);
    assert!(
        has_error(&rep_doc, "CNC-L16", "lathe_insert_doc_exceeds_edge"),
        "Expected CNC-L16 DOC > insert edge length error, got: {:?}",
        rep_doc.diagnostics
    );

    // Wiper insert override allows 0.55 mm/rev cleanly without Tier 1 error
    let wiper_ok = bad_feed
        .replace(
            "approach: 95deg }",
            "approach: 95deg, wiper: true, max_feed: 0.65 mm/rev }",
        )
        .replace("feed: 3.0 mm/rev", "feed: 0.55 mm/rev");
    let (rep_wiper, _) = validate_source(&wiper_ok);
    assert!(
        rep_wiper.ok(),
        "Wiper insert with explicit max_feed should pass with 0 errors, got: {:?}",
        rep_wiper.diagnostics
    );
}

#[test]
fn turning_spindle_power_warning_respects_selected_machine_rating() {
    // Medium-heavy 4140 cut: doc=3.0mm, f=0.35mm/rev, Vc=220m/min -> ~10.6 kW:
    // Warns on 7.5 kW Jyoti DX 200, stays clean on 22 kW DMG MORI NLX!
    let medium_heavy = r#"
clearnc v1
program "Power_Check" {
  flavor:   lathe
  units:    metric
  material: "4140 Alloy Steel" (220 HB)
  author:   engineer
}
stock { form: round_bar, dia: 50mm, stick_out: 60mm }
tools {
  tool od_rough { type: od_turn, insert: "CNMG120408", hand: right, nose_rad: 0.8mm, approach: 95deg }
}
profile shaft (side: od) {
  start dia 0mm, z 0mm
  line  dia 40mm, z 0mm
  line  dia 40mm, z -40mm
}
setup "Op 1" {
  workholding { chuck: hard_3jaw, grip_len: 18mm, jaw_face_z: -50mm }
  datum { z_zero: finished_front_face }
  safety { safe_index: (dia 180mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2500 rpm }
  step "Rough" {
    turn_rough { tool: od_rough, profile: shaft, doc: 3.0mm, leave_dia: 0.4mm, leave_z: 0.1mm, speed: 220 m/min, feed: 0.35 mm/rev, coolant: flood }
  }
}
"#;
    let res_jyoti = compile_program(medium_heavy, Some("jyoti_dx200"), None, None);
    assert!(
        has_warning(&res_jyoti.validation, "CNC-L17", "lathe_spindle_power_exceeded"),
        "Expected spindle power warning on 7.5 kW Jyoti DX 200, got: {:?}",
        res_jyoti.validation.diagnostics
    );

    let res_nlx = compile_program(medium_heavy, Some("dmg_mori_nlx2500_700"), None, None);
    assert!(
        !has_warning(&res_nlx.validation, "CNC-L17", "lathe_spindle_power_exceeded"),
        "10.6 kW cut should NOT trigger spindle power warning on 22 kW DMG MORI NLX, got: {:?}",
        res_nlx.validation.diagnostics
    );
}

#[test]
fn turning_partoff_and_drill_excessive_feeds_blocked() {
    let src = r#"
clearnc v1
program "Bad_PartOff_Drill_Feed" {
  flavor:   lathe
  units:    metric
  material: "EN8" (180 HB)
  author:   engineer
}
stock { form: round_bar, dia: 40mm, stick_out: 55mm }
tools {
  tool d8   { type: twist_drill, dia: 8mm, max_depth: 40mm }
  tool part { type: part_off, width: 3mm, max_dia: 50mm }
}
setup "Op 1" {
  workholding { chuck: hard_3jaw, grip_len: 18mm, jaw_face_z: -50mm }
  datum { z_zero: finished_front_face }
  safety { safe_index: (dia 180mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm, max_spindle: 2500 rpm }
  step "Drill" {
    drill { tool: d8, depth: 20mm, peck: 5mm, speed: 1200 rpm, feed: 1.2 mm/rev, coolant: flood }
  }
  step "Part" {
    part_off { tool: part, at_z: -35mm, to_dia: dia 0mm, speed: 120 m/min, feed: 0.9 mm/rev, coolant: flood }
  }
}
"#;
    let (rep, _) = validate_source(src);
    assert!(
        has_error(&rep, "CNC-L16", "lathe_drill_feed_excessive"),
        "Expected lathe drill feed error, got: {:?}",
        rep.diagnostics
    );
    assert!(
        has_error(&rep, "CNC-L16", "lathe_partoff_groove_feed_excessive"),
        "Expected lathe part-off feed error, got: {:?}",
        rep.diagnostics
    );
}

#[test]
fn milling_chip_load_impossible_work_hardening_and_box_ratings() {
    // 1. Impossible chip load: Ø6mm 2-flute cutter at 1000 rpm, 5000 mm/min -> fz = 2.5 mm/tooth (> 25% of 6mm = 1.5mm!)
    let bad_mill = r#"
clearnc v1
program "Bad_Mill_Feed" {
  flavor:   mill_3axis
  units:    metric
  material: "304 Stainless Steel" (190 HB)
  author:   engineer
}
stock { form: block, size: (100mm, 80mm, 25mm) }
tools {
  tool em6 { type: flat_end_mill, dia: 6mm, flutes: 2, flute_len: 18mm, reach: 30mm, center_cutting: true }
  tool d5  { type: twist_drill, dia: 5mm, max_depth: 30mm }
}
contour pkt { rect center: (0mm, 0mm), size: (40mm, 30mm), corner_rad: 5mm }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 5mm, jaw_top_z: -18mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "Pocket" {
    pocket { tool: em6, boundary: pkt, z_top: 0mm, z_bottom: -6mm, step_down: 2mm, step_over: 40%, entry: helix(dia: 4mm, ramp: 3deg), speed: 1000 rpm, feed: 5000 mm/min, coolant: flood }
  }
  step "Drill" {
    drill { tool: d5, at: [(0mm, 0mm)], z_top: -6mm, depth: 10mm, peck: 3mm, speed: 500 rpm, feed: 1500 mm/min, coolant: flood }
  }
}
"#;
    let (rep, _) = validate_source(bad_mill);
    assert!(
        has_error(&rep, "CNC-M13", "mill_chip_load_impossible"),
        "Expected CNC-M13 impossible chip load error, got: {:?}",
        rep.diagnostics
    );
    assert!(
        has_error(&rep, "CNC-M13", "mill_drill_feed_impossible"),
        "Expected CNC-M13 impossible drill feed error, got: {:?}",
        rep.diagnostics
    );

    // 2. Rubbing / work-hardening warning in 304 Stainless when fz is tiny (20 mm/min at 6000 rpm 2-flute -> 0.0017 mm/tooth!)
    let rubbing = bad_mill
        .replace("speed: 1000 rpm, feed: 5000 mm/min", "speed: 6000 rpm, feed: 20 mm/min")
        .replace("speed: 500 rpm, feed: 1500 mm/min", "speed: 2500 rpm, feed: 200 mm/min");
    let (rep_rub, _) = validate_source(&rubbing);
    assert!(
        has_warning(&rep_rub, "CNC-M14", "mill_rubbing_work_hardening"),
        "Expected CNC-M14 work-hardening rubbing warning in 304 stainless, got: {:?}",
        rep_rub.diagnostics
    );

    // 3. Explicit tool box rating max_doc enforced as Tier 1 error
    let box_exceeded = bad_mill
        .replace("center_cutting: true }", "center_cutting: true, max_doc: 1.5mm }")
        .replace("speed: 1000 rpm, feed: 5000 mm/min", "speed: 4000 rpm, feed: 400 mm/min")
        .replace("speed: 500 rpm, feed: 1500 mm/min", "speed: 2500 rpm, feed: 200 mm/min");
    let (rep_box, _) = validate_source(&box_exceeded);
    assert!(
        has_error(&rep_box, "CNC-M13", "mill_tool_max_doc_exceeded"),
        "Expected CNC-M13 max_doc box-rating error, got: {:?}",
        rep_box.diagnostics
    );
}

#[test]
fn chamfer_mill_tip_floor_and_upper_cone_wall_collisions_caught() {
    let src = r#"
clearnc v1
program "Chamfer_Clearance_Check" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
  author:   engineer
}
stock { form: block, size: (100mm, 80mm, 25mm) }
tools {
  tool ch10 { type: chamfer_mill, dia: 10mm, tip_dia: 1mm, angle: 90deg, flutes: 2, reach: 30mm }
}
contour step_edge    { rect center: (0mm, 0mm), size: (60mm, 40mm), corner_rad: 4mm }
contour narrow_slot  { rect center: (0mm, 0mm), size: (30mm, 5mm), corner_rad: 2mm }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 5mm, jaw_top_z: -18mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "Chamfer hits step floor below" {
    edge_break { tool: ch10, contour: step_edge, side: outside, z_face: 0mm, floor_z: -2mm, size: 2.0mm, tip_offset: 1.0mm, speed: 6000 rpm, feed: 800 mm/min, coolant: flood }
  }
  step "Chamfer upper cone hits narrow slot wall" {
    edge_break { tool: ch10, contour: narrow_slot, side: inside, z_face: 0mm, size: 1.0mm, speed: 6000 rpm, feed: 800 mm/min, coolant: flood }
  }
}
"#;
    let (rep, _) = validate_source(src);
    assert!(
        has_error(&rep, "CNC-M15", "mill_chamfer_tip_floor_collision"),
        "Expected CNC-M15 chamfer tip-to-floor collision, got: {:?}",
        rep.diagnostics
    );
    assert!(
        has_error(&rep, "CNC-M15", "mill_chamfer_wall_collision"),
        "Expected CNC-M15 chamfer upper-cone wall collision, got: {:?}",
        rep.diagnostics
    );
}

#[test]
fn three_axis_multi_stage_stepped_holder_collision_caught() {
    let src = r#"
clearnc v1
program "Stepped_Holder_3Axis" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
  author:   engineer
}
stock { form: block, size: (120mm, 90mm, 40mm) }
tools {
  tool em8 { type: flat_end_mill, dia: 8mm, flutes: 3, flute_len: 28mm, reach: 35mm, holder_stages: [(24mm, 15mm), (50mm, 28mm)], center_cutting: true }
}
contour tight_pkt { rect center: (0mm, 0mm), size: (40mm, 20mm), corner_rad: 5mm }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 5mm, jaw_top_z: -32mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "Deep tight pocket clips Ø24mm collet stage" {
    pocket { tool: em8, boundary: tight_pkt, z_top: 0mm, z_bottom: -22mm, step_down: 4mm, step_over: 45%, entry: helix(dia: 6mm, ramp: 3deg), speed: 6000 rpm, feed: 900 mm/min, coolant: flood }
  }
}
"#;
    let (rep, _) = validate_source(src);
    assert!(
        has_error(&rep, "CNC-M12", "mill_holder_clearance"),
        "Expected CNC-M12 stepped holder stage collision inside 20mm pocket, got: {:?}",
        rep.diagnostics
    );
}

#[test]
fn five_axis_tilted_work_envelope_exceeding_machine_travel_caught() {
    // Tall 260mm riser + 120mm block tilted 90deg swings Z/Y beyond Makino D200Z (300 x 300 x 250 mm)!
    let src = r#"
clearnc v1
program "Tall_Riser_5Axis_Travel" {
  flavor:   mill_5axis
  units:    metric
  material: "6061-T6" (95 HB)
  author:   engineer
}
machine {
  kinematics:           trunnion_ac
  a_limits:             -120deg..120deg
  c_limits:             -360deg..360deg
  clearance_sphere_rad: 260mm
}
stock { form: block, size: (120mm, 120mm, 120mm) }
tools {
  tool d8 { type: twist_drill, dia: 8mm, max_depth: 40mm, reach: 50mm }
}
setup "Op 1" {
  workholding { type: riser, riser_height: 260mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }
  work_plane "Side Face" (tilt_a: 90deg, rotate_c: 0deg, origin: (0mm, -60mm, -40mm)) {
    step "Drill Side" {
      drill { tool: d8, at: [(0mm, 0mm)], z_top: 0mm, depth: 15mm, peck: 5mm, speed: 4000 rpm, feed: 400 mm/min, coolant: flood }
    }
  }
}
"#;
    let res = compile_program(src, Some("makino_d200z"), None, None);
    assert!(
        has_error(&res.validation, "CNC-5X06", "mill5_tilted_travel_exceeded"),
        "Expected CNC-5X06 tilted travel-envelope error on compact Makino D200Z (300x300x250), got: {:?}",
        res.validation.diagnostics
    );
}
