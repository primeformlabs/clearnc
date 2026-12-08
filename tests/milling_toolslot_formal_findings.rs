//! Phase 5 regression tests for formal-verification findings in:
//! - `src/validator.rs`: groove wall-breakthrough / centerline crossing (Finding #6),
//!   milling ATC pocket collision regardless of H-offset (Finding #10),
//!   and `MachineProfile.tool_capacity` enforcement (Finding #11).
//! - `src/motion.rs`: `resolve_tool_slot_map` Pass 1a/1b collision prevention (Finding #9,
//!   witnessed formally by `buggySinglePassMerge_collides_on_T05`).
//! - `src/compiler_mill3.rs`: `emit_helix_entry` ramp-angle preservation above 40 turns &
//!   consistent `0.2mm` radius floor (Finding #12), and verified curved-contour helix
//!   clearance fallback (Finding #13).

use clearnc::motion::{MotionPlan, ToolSlot};
use clearnc::{compile_program_with_config, CompileOptions, CompiledGcode, ValidationReport};
use std::collections::HashMap;

fn gcode_text(gcode: &CompiledGcode) -> String {
    match gcode {
        CompiledGcode::Single(s) => s.clone(),
        CompiledGcode::Setups(m) => m.values().cloned().collect::<Vec<_>>().join("\n"),
    }
}

fn validate_with_machine(src: &str, machine_id: Option<&str>) -> ValidationReport {
    let mut opts = CompileOptions::default();
    opts.controller = machine_id.map(|s| s.to_string());
    compile_program_with_config(src, &opts).validation
}

// =========================================================================
// Finding #6: Lathe OD/ID groove wall-breakthrough & centerline crossing
// =========================================================================

#[test]
fn od_groove_rejects_bore_breakthrough_centerline_and_wrong_side() {
    let base = |groove_dia: &str| {
        format!(
            r#"
program "Groove_Breakthrough_Check" {{
  flavor: lathe
  units: metric
  material: "1045"
}}
stock {{ form: round_bar, dia: dia 40mm, length: 90mm, stick_out: 65mm }}
tools {{
  tool drl20 {{ type: twist_drill, dia: 20mm, angle: 118deg, max_depth: 50mm, depth_ref: full_dia }}
  tool grv   {{ type: od_groove, width: 3mm, max_depth: 18mm }}
}}
setup "Op 1" {{
  workholding {{ chuck: hard_3jaw, grip_len: 25mm, jaw_face_z: -60mm }}
  datum {{ work_offset: "G54" }}
  safety {{ safe_index: (dia 140mm, z 40mm), max_spindle: 3000 rpm, jaw_margin: 3mm }}
  step "Drill Ø20mm axial bore" {{
    drill {{ tool: drl20, depth: 35mm, peck: 5mm, speed: 900 rpm, feed: 0.12 mm/rev, coolant: flood }}
  }}
  step "Cut OD groove" {{
    groove {{ tool: grv, side: od, z_start: -15mm, width: 3mm, to_dia: {groove_dia}, speed: 120 m/min, feed: 0.06 mm/rev, coolant: flood }}
  }}
}}
"#
        )
    };

    // 1. Breaks through into Ø20mm bore (to_dia = 18mm <= 20mm)
    let rep_bore = validate_with_machine(&base("dia 18mm"), None);
    assert!(
        rep_bore
            .diagnostics
            .iter()
            .any(|d| d.code == "CNC-L09" && d.rule == "lathe_od_groove_breaks_through_bore"),
        "Expected CNC-L09 lathe_od_groove_breaks_through_bore, got:\n{}",
        rep_bore.format_human()
    );

    // 2. Wrong-side OD groove (to_dia = 44mm >= local OD 40mm) — previously masked by .abs()
    let rep_wrong_side = validate_with_machine(&base("dia 44mm"), None);
    assert!(
        rep_wrong_side
            .diagnostics
            .iter()
            .any(|d| d.code == "CNC-L07" && d.rule == "lathe_groove_invalid_diameter"),
        "Expected CNC-L07 lathe_groove_invalid_diameter, got:\n{}",
        rep_wrong_side.format_human()
    );

    // 3. Crosses centerline (to_dia = 0mm)
    let rep_zero = validate_with_machine(&base("dia 0mm"), None);
    assert!(
        rep_zero
            .diagnostics
            .iter()
            .any(|d| d.code == "CNC-L07" && d.rule == "lathe_groove_crosses_centerline"),
        "Expected CNC-L07 lathe_groove_crosses_centerline, got:\n{}",
        rep_zero.format_human()
    );

    // 4. Safe OD groove (to_dia = 28mm, leaving 4mm wall over Ø20mm bore)
    let rep_ok = validate_with_machine(&base("dia 28mm"), None);
    assert!(
        rep_ok.ok(),
        "Safe OD groove should pass validation, got:\n{}",
        rep_ok.format_human()
    );
}

#[test]
fn id_groove_rejects_external_od_wall_breakthrough() {
    let make_src = |id_to_dia: &str| {
        format!(
            r#"
program "ID_Groove_OD_Breakthrough" {{
  flavor: lathe
  units: metric
  material: "1045"
}}
stock {{ form: round_bar, dia: dia 36mm, length: 90mm, stick_out: 65mm }}
tools {{
  tool drl22  {{ type: twist_drill, dia: 22mm, angle: 118deg, max_depth: 50mm, depth_ref: full_dia }}
  tool id_grv {{ type: id_groove, width: 3mm, max_depth: 10mm, min_bore: 18mm, max_reach: 40mm }}
}}
setup "Op 1" {{
  workholding {{ chuck: hard_3jaw, grip_len: 25mm, jaw_face_z: -60mm }}
  datum {{ work_offset: "G54" }}
  safety {{ safe_index: (dia 140mm, z 40mm), max_spindle: 3000 rpm, jaw_margin: 3mm }}
  step "Drill Ø22mm bore" {{
    drill {{ tool: drl22, depth: 30mm, peck: 5mm, speed: 900 rpm, feed: 0.12 mm/rev, coolant: flood }}
  }}
  step "Cut ID groove" {{
    groove {{ tool: id_grv, side: id, z_start: -15mm, width: 3mm, to_dia: {id_to_dia}, speed: 100 m/min, feed: 0.05 mm/rev, coolant: flood }}
  }}
}}
"#
        )
    };

    // Breaks out through Ø36mm external OD
    let rep_bad = validate_with_machine(&make_src("dia 38mm"), None);
    assert!(
        rep_bad
            .diagnostics
            .iter()
            .any(|d| d.code == "CNC-L09" && d.rule == "lathe_id_groove_breaks_through_od"),
        "Expected CNC-L09 lathe_id_groove_breaks_through_od, got:\n{}",
        rep_bad.format_human()
    );

    // Safe ID groove (to_dia = 26mm < Ø36mm OD)
    let rep_ok = validate_with_machine(&make_src("dia 26mm"), None);
    assert!(
        rep_ok.ok(),
        "Safe ID groove should pass validation, got:\n{}",
        rep_ok.format_human()
    );
}

// =========================================================================
// Finding #9: resolve_tool_slot_map Pass 1a/1b collision prevention
// =========================================================================

#[test]
fn resolve_tool_slot_map_prevents_declared_vs_tooling_map_collision() {
    // Mirrors Lean 4 counterexample `buggySinglePassMerge_collides_on_T05`:
    // `em10` comes before `drl8` in tools_declared, has external tooling_map T05,
    // while `drl8` declares explicit `pocket: 5` in program source.
    let mut declared = HashMap::new();
    declared.insert("drl8".to_string(), ToolSlot::simple(5));

    let plan = MotionPlan {
        program_name: "SlotCollisionRepro".into(),
        flavor: "mill_3axis".into(),
        material: "6061-T6".into(),
        tools_used: vec!["em10".into(), "drl8".into()],
        tools_declared: vec!["em10".into(), "drl8".into()],
        tool_declared_slots: declared,
        setups: Vec::new(),
    };

    let mut external = HashMap::new();
    external.insert("em10".to_string(), ToolSlot::simple(5));

    let resolved = plan.resolve_tool_slot_map(Some(&external));
    let drl_slot = resolved.get("drl8").expect("drl8 resolved");
    let em_slot = resolved.get("em10").expect("em10 resolved");

    assert_eq!(drl_slot.tool_number, 5, "Explicit source pocket: 5 on drl8 must win");
    assert_ne!(
        em_slot.tool_number, drl_slot.tool_number,
        "External tooling_map T05 for em10 must NOT collide with explicit drl8 pocket 5"
    );
    assert_eq!(em_slot.tool_number, 1, "Unnumbered em10 should auto-allocate cleanly to T01");
}

#[test]
fn compile_program_with_tooling_map_colliding_with_explicit_pocket_resolves_cleanly() {
    let src = r#"
program "ToolingMap_Explicit_Precedence" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (100mm, 80mm, 20mm) }
tools {
  tool em10 { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 35mm, center_cutting: true }
  tool drl8 { pocket: 5, type: twist_drill, dia: 8mm, angle: 118deg, max_depth: 30mm }
}
contour pkt { rect center: (0mm, 0mm), size: (30mm, 30mm), corner_rad: 6mm }
points hole { (30mm, 0mm) }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -12mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 3mm }
  step "Pocket" {
    pocket { tool: em10, boundary: pkt, z_top: 0mm, z_bottom: -5mm, step_down: 2.5mm, step_over: 50%, speed: 6000 rpm, feed: 800 mm/min, plunge_feed: 250 mm/min, coolant: flood }
  }
  step "Drill" {
    drill { tool: drl8, at: hole, depth: 10mm, peck: 5mm, speed: 2500 rpm, feed: 250 mm/min, coolant: flood }
  }
}
"#;
    let mut external = HashMap::new();
    external.insert("em10".to_string(), ToolSlot::simple(5));

    let mut opts = CompileOptions::default();
    opts.controller = Some("mitsubishi_m80".into());
    opts.tooling_map = Some(external);
    let res = compile_program_with_config(src, &opts);
    assert!(
        res.ok,
        "Compile should succeed without T05 collision:\n{}",
        res.validation.format_human()
    );
    let nc = gcode_text(res.gcode.as_ref().unwrap());
    assert!(nc.contains("T05 M06 (DRL8)"), "drl8 must keep explicit T05:\n{nc}");
    assert!(
        nc.contains("T01 M06 (EM10)"),
        "em10 must fall back to T01 instead of colliding on T05:\n{nc}"
    );
}

// =========================================================================
// Finding #10: Milling ATC pocket uniqueness (even with distinct h_offset)
// =========================================================================

#[test]
fn milling_rejects_duplicate_atc_pocket_even_with_distinct_h_offsets() {
    let src_mill = r#"
program "Mill_ATC_Pocket_Collision" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (100mm, 80mm, 20mm) }
tools {
  tool em10 { pocket: 5, h_offset: 5,  type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 35mm, center_cutting: true }
  tool drl8 { pocket: 5, h_offset: 15, type: twist_drill,   dia: 8mm,  angle: 118deg, max_depth: 30mm }
}
points hole { (0mm, 0mm) }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -12mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 3mm }
  step "Drill" {
    drill { tool: drl8, at: hole, depth: 8mm, speed: 2500 rpm, feed: 250 mm/min, coolant: flood }
  }
}
"#;
    let rep = validate_with_machine(src_mill, None);
    assert!(
        rep.diagnostics
            .iter()
            .any(|d| d.code == "CNC-T13" && d.rule == "duplicate_tool_station"),
        "Milling must reject two tools sharing ATC pocket 5 even with different H-offsets:\n{}",
        rep.format_human()
    );

    // Also via external tooling_map with different H-offsets on the same milling ATC pocket
    let src_unnumbered = src_mill
        .replace("pocket: 5, h_offset: 5,  ", "")
        .replace("pocket: 5, h_offset: 15, ", "")
        .replace(
            "step \"Drill\" {",
            "contour p { rect center: (0mm, 0mm), size: (24mm, 24mm), corner_rad: 6mm }\n  step \"Pocket\" {\n    pocket { tool: em10, boundary: p, z_top: 0mm, z_bottom: -3mm, step_down: 3mm, step_over: 50%, speed: 6000 rpm, feed: 700 mm/min, plunge_feed: 250 mm/min, coolant: flood }\n  }\n  step \"Drill\" {",
        );
    // Keep contour at top-level for clean parsing
    let src_unnumbered_clean = r#"
program "Mill_ATC_Crib_Collision" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (100mm, 80mm, 20mm) }
tools {
  tool em10 { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 35mm, center_cutting: true }
  tool drl8 { type: twist_drill,   dia: 8mm,  angle: 118deg, max_depth: 30mm }
}
contour p { rect center: (0mm, 0mm), size: (24mm, 24mm), corner_rad: 6mm }
points hole { (25mm, 0mm) }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -12mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 3mm }
  step "Pocket" {
    pocket { tool: em10, boundary: p, z_top: 0mm, z_bottom: -3mm, step_down: 3mm, step_over: 50%, speed: 6000 rpm, feed: 700 mm/min, plunge_feed: 250 mm/min, coolant: flood }
  }
  step "Drill" {
    drill { tool: drl8, at: hole, depth: 8mm, speed: 2500 rpm, feed: 250 mm/min, coolant: flood }
  }
}
"#;
    let _ = src_unnumbered;
    let mut crib = HashMap::new();
    crib.insert(
        "em10".to_string(),
        ToolSlot {
            tool_number: 5,
            length_offset_number: Some(5),
            diameter_offset_number: Some(5),
        },
    );
    crib.insert(
        "drl8".to_string(),
        ToolSlot {
            tool_number: 5,
            length_offset_number: Some(15),
            diameter_offset_number: Some(15),
        },
    );
    let mut opts = CompileOptions::default();
    opts.tooling_map = Some(crib);
    let crib_res = compile_program_with_config(src_unnumbered_clean, &opts);
    assert!(
        !crib_res.ok
            && crib_res
                .validation
                .diagnostics
                .iter()
                .any(|d| d.code == "CNC-T13" && d.rule == "duplicate_tool_station"),
        "Milling resolved slot validator must reject shared ATC pocket T05 even with H05 vs H15:\n{}",
        crib_res.validation.format_human()
    );

    // Lathe twin holder sharing station 5 with distinct offsets (5 vs 15) MUST still be allowed!
    let src_lathe_twin = r#"
program "Lathe_Twin_Holder_Allowed" {
  flavor: lathe
  units: metric
  material: "1045"
}
stock { form: round_bar, dia: dia 40mm, length: 90mm, stick_out: 65mm }
tools {
  tool t_a { station: 5, offset: 5,  type: od_turn, insert: "CNMG120408", nose_rad: 0.8mm, hand: right }
  tool t_b { station: 5, offset: 15, type: od_turn, insert: "DNMG150404", nose_rad: 0.4mm, hand: right }
}
setup "Op 1" {
  workholding { chuck: hard_3jaw, grip_len: 25mm, jaw_face_z: -60mm }
  datum { work_offset: "G54" }
  safety { safe_index: (dia 140mm, z 40mm), max_spindle: 3000 rpm, jaw_margin: 3mm }
  step "Face" {
    face { tool: t_a, from_z: 1.0mm, to_z: 0mm, doc: 1.0mm, speed: 180 m/min, feed: 0.15 mm/rev, coolant: flood }
  }
}
"#;
    let rep_lathe = validate_with_machine(src_lathe_twin, None);
    assert!(
        !rep_lathe
            .diagnostics
            .iter()
            .any(|d| d.code == "CNC-T13" && d.rule == "duplicate_tool_station"),
        "Lathe twin holder with distinct offsets must stay valid:\n{}",
        rep_lathe.format_human()
    );
}

// =========================================================================
// Finding #11: CNC-T13 enforces MachineProfile.tool_capacity
// =========================================================================

#[test]
fn cnc_t13_enforces_machine_tool_capacity() {
    // Jyoti DX200 has 8-station turret (`tool_capacity: Some(8)`)
    let lathe_src = |station: usize, offset: usize| {
        format!(
            r#"
program "Lathe_Cap_Check" {{
  flavor: lathe
  units: metric
  material: "1045"
}}
stock {{ form: round_bar, dia: dia 40mm, length: 90mm, stick_out: 65mm }}
tools {{
  tool t1 {{ station: {station}, offset: {offset}, type: od_turn, insert: "CNMG120408", nose_rad: 0.8mm, hand: right }}
}}
setup "Op 1" {{
  workholding {{ chuck: hard_3jaw, grip_len: 25mm, jaw_face_z: -60mm }}
  datum {{ work_offset: "G54" }}
  safety {{ safe_index: (dia 140mm, z 40mm), max_spindle: 3000 rpm, jaw_margin: 3mm }}
  step "Face" {{
    face {{ tool: t1, from_z: 1.0mm, to_z: 0mm, doc: 1.0mm, speed: 180 m/min, feed: 0.15 mm/rev, coolant: flood }}
  }}
}}
"#
        )
    };
    let rep_over = validate_with_machine(&lathe_src(9, 9), Some("jyoti_dx200"));
    assert!(
        rep_over
            .diagnostics
            .iter()
            .any(|d| d.code == "CNC-T13" && d.rule == "invalid_tool_number"),
        "Station 9 on 8-station jyoti_dx200 must fail CNC-T13:\n{}",
        rep_over.format_human()
    );
    // Station 8 with offset 18 (twin-holder / secondary wear register) MUST pass!
    let rep_in = validate_with_machine(&lathe_src(8, 18), Some("jyoti_dx200"));
    assert!(
        rep_in.ok(),
        "Station 8 offset 18 on 8-station jyoti_dx200 must pass:\n{}",
        rep_in.format_human()
    );

    // BFW BMV45+ has 20-pocket ATC (`tool_capacity: Some(20)`)
    let mill_src = |pocket: usize, h_off: usize| {
        format!(
            r#"
program "Mill_Cap_Check" {{
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}}
stock {{ form: block, size: (100mm, 80mm, 20mm) }}
tools {{
  tool drl {{ pocket: {pocket}, h_offset: {h_off}, type: twist_drill, dia: 8mm, angle: 118deg, max_depth: 30mm }}
}}
points hole {{ (0mm, 0mm) }}
setup "Op 1" (axis: +Z) {{
  workholding {{ type: vise, jaw_top_z: -12mm }}
  datum {{ work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }}
  safety {{ retract_z: 30mm, clearance_z: 3mm }}
  step "Drill" {{
    drill {{ tool: drl, at: hole, depth: 8mm, speed: 2500 rpm, feed: 250 mm/min, coolant: flood }}
  }}
}}
"#
        )
    };
    let rep_mill_over = validate_with_machine(&mill_src(21, 21), Some("bfw_bmv45_plus"));
    assert!(
        rep_mill_over
            .diagnostics
            .iter()
            .any(|d| d.code == "CNC-T13" && d.rule == "invalid_tool_number"),
        "Pocket 21 on 20-pocket bfw_bmv45_plus must fail CNC-T13:\n{}",
        rep_mill_over.format_human()
    );
    let rep_mill_ok = validate_with_machine(&mill_src(20, 25), Some("bfw_bmv45_plus"));
    assert!(
        rep_mill_ok.ok(),
        "Pocket 20 h_offset 25 on 20-pocket bfw_bmv45_plus must pass:\n{}",
        rep_mill_ok.format_human()
    );

    // Declaring 21 tools on 20-pocket bfw_bmv45_plus fails CNC-T13 tool_capacity_exceeded
    let mut tool_decls = String::new();
    for i in 1..=21 {
        tool_decls.push_str(&format!(
            "  tool t{i} {{ type: twist_drill, dia: 6mm, angle: 118deg, max_depth: 25mm }}\n"
        ));
    }
    let mill_21 = format!(
        r#"
program "Mill_21_Tools" {{
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}}
stock {{ form: block, size: (100mm, 80mm, 20mm) }}
tools {{
{tool_decls}}}
points hole {{ (0mm, 0mm) }}
setup "Op 1" (axis: +Z) {{
  workholding {{ type: vise, jaw_top_z: -12mm }}
  datum {{ work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }}
  safety {{ retract_z: 30mm, clearance_z: 3mm }}
  step "Drill" {{
    drill {{ tool: t1, at: hole, depth: 8mm, speed: 2500 rpm, feed: 250 mm/min, coolant: flood }}
  }}
}}
"#
    );
    let rep_21 = validate_with_machine(&mill_21, Some("bfw_bmv45_plus"));
    assert!(
        rep_21
            .diagnostics
            .iter()
            .any(|d| d.code == "CNC-T13" && d.rule == "tool_capacity_exceeded"),
        "21 tools on 20-pocket bfw_bmv45_plus must fail CNC-T13 tool_capacity_exceeded:\n{}",
        rep_21.format_human()
    );
}

// =========================================================================
// Finding #12 & #13: emit_helix_entry ramp angle (>40 turns) & curved pocket
// =========================================================================

#[test]
fn helix_entry_respects_shallow_ramp_angle_beyond_40_turns() {
    // Ø10mm tool in Ø14mm circular pocket -> max helix radius <= 2.0mm (circumference <= 12.57mm).
    // At ramp_deg = 1deg, max pitch <= 0.219mm/turn.
    // Over a 12.5mm helical descent (z_ramp_start=+0.5mm to z_next=-12mm),
    // required turns >= 58 (> old silent 40-turn cap!).
    let src = r#"
program "Deep_Shallow_Helix_Check" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (60mm, 60mm, 25mm) }
tools {
  tool em10 { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 35mm, center_cutting: true }
}
contour small_bore { circle center: (0mm, 0mm), dia: 14mm }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -20mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 3mm }
  step "Deep shallow helical pocket" {
    pocket {
      tool: em10
      boundary: small_bore
      z_top: 0mm
      z_bottom: -12mm
      step_down: 12mm
      step_over: 50%
      entry: helix(ramp: 1deg)
      speed: 6000 rpm
      feed: 700 mm/min
      plunge_feed: 250 mm/min
      coolant: flood
    }
  }
}
"#;
    let opts = CompileOptions::default();
    let res = compile_program_with_config(src, &opts);
    assert!(res.ok, "Compile failed:\n{}", res.validation.format_human());
    let plan = res.motion_plan.expect("motion plan");
    let moves = &plan.setups[0].moves;

    let mut helix_turns = 0usize;
    let mut prev_z: Option<f64> = None;
    for m in moves {
        if m.kind == "arc_ccw" {
            if let (Some(i), Some(j), Some(z)) = (m.i, m.j, m.z) {
                let hr = i.hypot(j);
                if let Some(pz) = prev_z {
                    let dz = pz - z;
                    if dz > 1e-4 {
                        helix_turns += 1;
                        let max_allowed_dz = 2.0 * std::f64::consts::PI * hr * 1.0_f64.to_radians().tan();
                        assert!(
                            dz <= max_allowed_dz + 0.005,
                            "Helical turn plunged {dz:.4}mm > max {max_allowed_dz:.4}mm at hr={hr:.3}mm (ramp_deg=1deg violated!)"
                        );
                    }
                }
                prev_z = Some(z);
            }
        } else if let Some(z) = m.z {
            prev_z = Some(z);
        }
    }
    assert!(
        helix_turns > 45,
        "Expected > 45 helical turns for 12.5mm descent at 1deg (old 40-turn cap would violate ramp_deg), got {helix_turns}"
    );
}

#[test]
fn curved_slot_and_concave_pocket_helix_entry_pass_gouge_verification() {
    // Tight obround curved slot (width 11mm with Ø8mm cutter) + concave L-pocket with helical entry.
    // Verifies helical entry shrinks/validates against boundary clearance with zero gouge.
    let src = r#"
program "Curved_Helix_Clearance" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (120mm, 100mm, 20mm) }
tools {
  tool em8 { type: flat_end_mill, dia: 8mm, flutes: 3, flute_len: 20mm, reach: 30mm, center_cutting: true }
}
contour tight_slot {
  slot center: (-25mm, 0mm), length: 34mm, width: 11mm, angle: 0deg
}
contour l_pocket {
  polygon points: [(5mm, -30mm), (45mm, -30mm), (45mm, -10mm), (25mm, -10mm), (25mm, 25mm), (5mm, 25mm)]
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -12mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 3mm }
  step "Tight curved slot pocket" {
    pocket {
      tool: em8
      boundary: tight_slot
      z_top: 0mm
      z_bottom: -5mm
      step_down: 2.5mm
      step_over: 45%
      entry: helix(ramp: 2deg)
      speed: 7000 rpm
      feed: 750 mm/min
      plunge_feed: 250 mm/min
      coolant: flood
    }
  }
  step "Concave L pocket" {
    pocket {
      tool: em8
      boundary: l_pocket
      z_top: 0mm
      z_bottom: -5mm
      step_down: 2.5mm
      step_over: 45%
      entry: helix(ramp: 2deg)
      speed: 7000 rpm
      feed: 750 mm/min
      plunge_feed: 250 mm/min
      coolant: flood
    }
  }
}
"#;
    let res = compile_program_with_config(src, &CompileOptions::default());
    assert!(res.ok, "Curved/concave pocket compile failed:\n{}", res.validation.format_human());
    if let Some(sim) = res.simulation.as_ref() {
        assert_eq!(sim.collision_count, 0, "Simulation reported collisions: {:?}", sim);
    }
    assert!(
        res.gcode_verification.as_ref().is_some_and(|v| v.ok),
        "G-code verification failed: {:?}",
        res.gcode_verification
    );
}
