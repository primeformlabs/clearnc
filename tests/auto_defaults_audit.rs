//! Integration & unit tests for Auto-Defaults Transparency & Diff (`AutoDefaultsAudit`).

use clearnc::auto_params::{audit_program_defaults, AutoDefaultsAudit};
use clearnc::expander;
use clearnc::parser::parse;
use clearnc::wasm::compile_json as wasm_compile_json;
use clearnc::{compile_program_full, ValidationReport};
use serde_json::json;

/// Helper: compile a program and extract `AutoDefaultsAudit`.
fn compile_and_audit(src: &str, controller: Option<&str>) -> (clearnc::CompileResult, AutoDefaultsAudit) {
    let res = compile_program_full(src, controller, None, None, Some(false), Some("fast"));
    assert!(
        res.ok,
        "Program failed compilation:\n{}",
        res.validation.format_human()
    );
    let audit = res
        .auto_defaults_audit
        .clone()
        .expect("CompileResult::auto_defaults_audit must be populated");
    (res, audit)
}

#[test]
fn sus304_four_slot_step_flags_same_conservative_aggressive_custom_and_step_suggestions() {
    // First compile an intent-only reference of one slot so we know the exact physics auto values
    // and can verify 100% consistency between auto_params and AutoDefaultsAudit!
    let intent_ref_src = r#"clearnc v1
program "SUS304_Slot_Ref" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (160mm, 100mm, 20mm) }
tools {
  tool em_8 { pocket: 1, type: flat_end_mill, dia: 8mm, flutes: 3, flute_len: 20mm, reach: 24mm, center_cutting: true, max_step_over: 25%, material: coated_carbide }
}
contour slot_1 { rect center: (-45mm, 0mm), size: (24mm, 40mm), corner_rad: 6mm }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 8mm, jaw_top_z: -12mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }
  step "Slots" {
    pocket         { tool: em_8, boundary: slot_1, z_bottom: -8mm, leave_wall: 0.25mm }
    profile_inside { tool: em_8, contour: slot_1, z_bottom: -8mm }
  }
}
"#;
    let (ref_res, ref_audit) = compile_and_audit(intent_ref_src, Some("mitsubishi_m80"));
    assert_eq!(ref_audit.total_ops, 2);
    assert_eq!(ref_audit.redundant_count, 0);
    assert!(ref_audit.auto_applied_count >= 8);

    let ref_pocket = ref_res
        .auto_derived_ops
        .iter()
        .find(|o| o.op_kind == "pocket")
        .expect("ref pocket auto_derived");
    let ref_profile = ref_res
        .auto_derived_ops
        .iter()
        .find(|o| o.op_kind == "profile_inside")
        .expect("ref profile_inside auto_derived");

    let field_val = |op: &clearnc::AutoDerivedOp, name: &str| -> String {
        op.fields
            .iter()
            .find(|f| f.field == name)
            .unwrap_or_else(|| panic!("missing auto field '{name}' on {}: {:?}", op.op_kind, op.fields))
            .value
            .clone()
    };

    let auto_pocket_speed = field_val(ref_pocket, "speed");
    let auto_pocket_feed = field_val(ref_pocket, "feed");
    let auto_pocket_ap = field_val(ref_pocket, "step_down");
    let auto_pocket_ae = field_val(ref_pocket, "step_over");
    let auto_pocket_entry = field_val(ref_pocket, "entry");

    let auto_prof_speed = field_val(ref_profile, "speed");
    let auto_prof_feed = field_val(ref_profile, "feed");
    let auto_prof_ap = field_val(ref_profile, "step_down");

    // Compute a conservative step_down (-40%) and an aggressive speed (+20%) relative to exact auto values
    let auto_ap_num: f64 = auto_pocket_ap
        .trim_end_matches("mm")
        .trim()
        .parse()
        .expect("numeric auto step_down");
    let conservative_ap = ((auto_ap_num * 0.60) * 100.0).round() / 100.0;

    let auto_speed_num: f64 = auto_pocket_speed
        .trim_end_matches("rpm")
        .trim()
        .parse()
        .expect("numeric auto speed");
    let aggressive_speed = ((auto_speed_num * 1.20) / 10.0).round() * 10.0;

    // Rajesh's 4-slot SUS304 step example repeating pocket + profile_inside 4x with mixed params:
    // - pocket: speed (aggressive +20%), feed (same), step_down (conservative -40%),
    //   step_over (same = 25%), entry (same = auto helix), leave_wall (custom = 0.25mm),
    //   leave_floor (same = 0mm), comp_mode (custom = wear vs default cam), coolant (same = flood)
    // - profile_inside: speed (same), feed (same), step_down (same = 8mm full-flute skim),
    //   lead_in (custom = arc(rad: 0.45mm)), comp_mode (custom = wear), cut_direction (same = climb)
    let four_slot_src = format!(
        r#"clearnc v1
program "SUS304_Four_Slots" {{
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}}
stock {{ form: block, size: (160mm, 100mm, 20mm) }}
tools {{
  tool em_8 {{ pocket: 1, type: flat_end_mill, dia: 8mm, flutes: 3, flute_len: 20mm, reach: 24mm, center_cutting: true, max_step_over: 25%, material: coated_carbide }}
}}
contour slot_1 {{ rect center: (-54mm, 0mm), size: (24mm, 40mm), corner_rad: 6mm }}
contour slot_2 {{ rect center: (-18mm, 0mm), size: (24mm, 40mm), corner_rad: 6mm }}
contour slot_3 {{ rect center: ( 18mm, 0mm), size: (24mm, 40mm), corner_rad: 6mm }}
contour slot_4 {{ rect center: ( 54mm, 0mm), size: (24mm, 40mm), corner_rad: 6mm }}

setup "Op 1 - 4 Slots" (axis: +Z) {{
  workholding {{ type: vise, grip_z: 8mm, jaw_top_z: -12mm }}
  datum {{ work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }}
  safety {{ retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }}

  step "Rough & finish 4 slots" {{
    pocket         {{ tool: em_8, boundary: slot_1, z_bottom: -8mm, speed: {aggressive_speed:.0} rpm, feed: {auto_pocket_feed}, step_down: {conservative_ap}mm, step_over: {auto_pocket_ae}, entry: {auto_pocket_entry}, leave_wall: 0.25mm, leave_floor: 0mm, comp_mode: wear, coolant: flood }}
    profile_inside {{ tool: em_8, contour: slot_1, z_bottom: -8mm, speed: {auto_prof_speed}, feed: {auto_prof_feed}, step_down: {auto_prof_ap}, lead_in: arc(rad: 0.45mm), comp_mode: wear, coolant: flood }}
    pocket         {{ tool: em_8, boundary: slot_2, z_bottom: -8mm, speed: {aggressive_speed:.0} rpm, feed: {auto_pocket_feed}, step_down: {conservative_ap}mm, step_over: {auto_pocket_ae}, entry: {auto_pocket_entry}, leave_wall: 0.25mm, leave_floor: 0mm, comp_mode: wear, coolant: flood }}
    profile_inside {{ tool: em_8, contour: slot_2, z_bottom: -8mm, speed: {auto_prof_speed}, feed: {auto_prof_feed}, step_down: {auto_prof_ap}, lead_in: arc(rad: 0.45mm), comp_mode: wear, coolant: flood }}
    pocket         {{ tool: em_8, boundary: slot_3, z_bottom: -8mm, speed: {aggressive_speed:.0} rpm, feed: {auto_pocket_feed}, step_down: {conservative_ap}mm, step_over: {auto_pocket_ae}, entry: {auto_pocket_entry}, leave_wall: 0.25mm, leave_floor: 0mm, comp_mode: wear, coolant: flood }}
    profile_inside {{ tool: em_8, contour: slot_3, z_bottom: -8mm, speed: {auto_prof_speed}, feed: {auto_prof_feed}, step_down: {auto_prof_ap}, lead_in: arc(rad: 0.45mm), comp_mode: wear, coolant: flood }}
    pocket         {{ tool: em_8, boundary: slot_4, z_bottom: -8mm, speed: {aggressive_speed:.0} rpm, feed: {auto_pocket_feed}, step_down: {conservative_ap}mm, step_over: {auto_pocket_ae}, entry: {auto_pocket_entry}, leave_wall: 0.25mm, leave_floor: 0mm, comp_mode: wear, coolant: flood }}
    profile_inside {{ tool: em_8, contour: slot_4, z_bottom: -8mm, speed: {auto_prof_speed}, feed: {auto_prof_feed}, step_down: {auto_prof_ap}, lead_in: arc(rad: 0.45mm), comp_mode: wear, coolant: flood }}
  }}
}}
"#
    );

    let (_res, audit) = compile_and_audit(&four_slot_src, Some("mitsubishi_m80"));
    assert_eq!(audit.total_ops, 8, "Expected 8 audited ops (4 pocket + 4 profile_inside)");
    // Each of the 4 `profile_inside` ops omitted `z_top` and transparently auto-inherited it from the prior pocket.
    assert_eq!(audit.auto_applied_count, 4, "Expected 4 auto-inherited z_top entries on profile_inside");

    // Inspect first pocket op diffs in detail
    let p1 = audit
        .ops
        .iter()
        .find(|o| o.op_kind == "pocket")
        .expect("pocket audit");
    assert_eq!(p1.tool_name, "em_8");
    assert!(p1.source_line > 0);
    assert!(p1.auto_applied.is_empty());

    fn diff_of<'a>(op: &'a clearnc::OpDefaultsAudit, key: &str) -> &'a clearnc::ExplicitParamDiff {
        op.explicit_diffs
            .iter()
            .find(|d| d.key == key)
            .unwrap_or_else(|| panic!("missing diff for '{key}' on {}: {:?}", op.op_kind, op.explicit_diffs))
    }

    // Aggressive speed (+20%)
    let d_speed = diff_of(p1, "speed");
    assert_eq!(d_speed.verdict, "aggressive");
    assert_eq!(d_speed.auto_value, auto_pocket_speed);
    assert_eq!(d_speed.source_origin, "op");
    assert!(
        d_speed.delta_pct.is_some_and(|p| (p - 20.0).abs() < 2.0),
        "Expected ~+20% speed delta, got {:?}",
        d_speed.delta_pct
    );
    assert!(d_speed.reason.contains("SUS304 170 HB"), "reason: {}", d_speed.reason);
    assert!(d_speed.reason.contains("Ø8 3F carbide"), "reason: {}", d_speed.reason);

    // Conservative step_down (-40%)
    let d_ap = diff_of(p1, "step_down");
    assert_eq!(d_ap.verdict, "conservative");
    assert_eq!(d_ap.auto_value, auto_pocket_ap);
    assert!(
        d_ap.delta_pct.is_some_and(|p| p < -35.0 && p > -45.0),
        "Expected ~-40% step_down delta, got {:?}",
        d_ap.delta_pct
    );
    assert!(d_ap.reason.contains("25% ae"), "reason should include ae context: {}", d_ap.reason);

    // Same verdict params on pocket: feed, step_over, entry, leave_floor, coolant.
    // Closed-loop zero-drift lockdown: because pocket `speed` is +20% aggressive, stripping `feed`
    // would shift Auto feed +20% (speed<->feed coupling), so `feed` is NOT cleanable; keeping
    // speed+feed+step_down keeps `wants_auto_secondary == false`, so `step_over`, `entry`, and
    // `coolant` would not be restored by Auto and are ALSO `cleanable == false`!
    // Only `leave_floor: 0mm` (compiler default 0mm) is provably zero-drift `cleanable == true`.
    for same_key in ["feed", "step_over", "entry", "leave_floor", "coolant"] {
        let d = diff_of(p1, same_key);
        assert_eq!(
            d.verdict, "same",
            "Expected '{same_key}' on pocket to be 'same', got {d:?}"
        );
        assert_eq!(d.source_origin, "op");
        if same_key == "leave_floor" {
            assert!(d.cleanable, "leave_floor: 0mm on pocket must be cleanable");
        } else {
            assert!(
                !d.cleanable,
                "Expected '{same_key}' on aggressive-speed pocket to be cleanable=false (zero-drift lockdown), got {d:?}"
            );
        }
    }

    // Intentional non-zero `leave_wall: 0.25mm` on `pocket` is process intent (roughing stock
    // left for finishing) and must NOT emit an ExplicitParamDiff claiming Auto wants 0mm!
    assert!(
        p1.explicit_diffs.iter().all(|d| d.key != "leave_wall"),
        "Expected non-zero leave_wall: 0.25mm on pocket to be excluded from explicit_diffs, got: {:?}",
        p1.explicit_diffs
    );
    // Custom override on pocket: comp_mode (wear vs cam default)
    let d_cm = diff_of(p1, "comp_mode");
    assert_eq!(d_cm.verdict, "custom");
    assert_eq!(d_cm.user_value, "wear");
    assert_eq!(d_cm.auto_value, "cam");
    assert!(!d_cm.cleanable);

    // Inspect first profile_inside op diffs — all 4 matching params are provably zero-drift cleanable!
    let f1 = audit
        .ops
        .iter()
        .find(|o| o.op_kind == "profile_inside")
        .expect("profile_inside audit");
    for redundant_key in ["speed", "feed", "step_down", "coolant"] {
        let d = diff_of(f1, redundant_key);
        assert_eq!(
            d.verdict, "same",
            "Expected '{redundant_key}' on profile_inside to be 'same', got {d:?}"
        );
        assert!(
            d.cleanable,
            "Expected '{redundant_key}' on profile_inside to be cleanable=true, got {d:?}"
        );
    }
    let d_lead = diff_of(f1, "lead_in");
    assert_eq!(d_lead.verdict, "custom", "Custom lead_in arc(rad: 0.45mm) should differ from auto");
    assert_eq!(d_lead.user_value, "arc(rad: 0.45mm)");
    assert!(d_lead.auto_value.starts_with("arc(rad: "));
    assert!(!d_lead.cleanable);

    // Verify aggregate summary counts across all 8 ops:
    // `redundant_count` is driven 1:1 from `d.cleanable`:
    // Per pocket (x4): 1 cleanable (leave_floor: 0mm), 1 conservative, 1 aggressive, 1 custom (comp_mode; non-zero leave_wall excluded as process intent)
    // Per profile_inside (x4): 4 cleanable (speed, feed, step_down, coolant), 0 conservative, 0 aggressive, 2 custom
    assert_eq!(audit.redundant_count, 4 * 1 + 4 * 4);
    assert_eq!(audit.conservative_count, 4);
    assert_eq!(audit.aggressive_count, 4);
    assert_eq!(audit.custom_count, 4 * 1 + 4 * 2);

    // Verify step_suggestions catches BOTH the 4x repeated pocket ops and 4x repeated profile_inside ops!
    assert_eq!(
        audit.step_suggestions.len(),
        2,
        "Expected 2 step suggestions (pocket + profile_inside), got: {:?}",
        audit.step_suggestions
    );
    let pocket_sugg = audit
        .step_suggestions
        .iter()
        .find(|s| s.op_kind == "pocket")
        .expect("pocket step_suggestion");
    assert_eq!(pocket_sugg.repeat_count, 4);
    assert_eq!(pocket_sugg.source_lines.len(), 4);
    for k in ["step_down", "step_over", "entry", "comp_mode"] {
        assert!(
            pocket_sugg.keys.iter().any(|x| x == k),
            "Expected '{k}' in pocket step_suggestion keys: {:?}",
            pocket_sugg.keys
        );
    }
    assert!(
        pocket_sugg.message.contains("4 pocket ops repeat"),
        "Unexpected suggestion message: {}",
        pocket_sugg.message
    );
    assert!(
        pocket_sugg.message.contains("step defaults") && pocket_sugg.message.contains("Auto defaults"),
        "Suggestion should mention step defaults and Auto defaults: {}",
        pocket_sugg.message
    );

    let prof_sugg = audit
        .step_suggestions
        .iter()
        .find(|s| s.op_kind == "profile_inside")
        .expect("profile_inside step_suggestion");
    assert_eq!(prof_sugg.repeat_count, 4);
    assert_eq!(prof_sugg.source_lines.len(), 4);
    assert!(prof_sugg.keys.iter().any(|x| x == "lead_in"));
}

#[test]
fn intent_only_program_populates_auto_applied_has_zero_redundant_and_serializes_in_wasm() {
    let src = r#"clearnc v1
program "Intent_Only_Audit" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
}
stock { form: block, size: (120mm, 80mm, 20mm) }
tools {
  tool face_50 { pocket: 1, type: face_mill,     dia: 50mm, flutes: 5, reach: 40mm, max_step_over: 75% }
  tool em_10   { pocket: 2, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 30mm, center_cutting: true }
  tool dr_6    { pocket: 3, type: twist_drill,   dia: 6mm,  max_depth: 25mm }
}
contour pocket_c { rect center: (0mm, 0mm), size: (50mm, 34mm), corner_rad: 6mm }

setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 8mm, jaw_top_z: -12mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }

  step "Face, pocket & drill" {
    face_mill { tool: face_50, to_z: -0.5mm }
    pocket    { tool: em_10, boundary: pocket_c, z_bottom: -8mm }
    drill     { tool: dr_6, at: [(-35mm, 0mm), (35mm, 0mm)], depth: 12mm }
  }
}
"#;

    let (res, audit) = compile_and_audit(src, Some("mitsubishi_m80"));
    assert_eq!(audit.total_ops, 3);
    assert_eq!(audit.redundant_count, 0, "Intent-only program must have 0 redundant params");
    assert_eq!(audit.conservative_count, 0);
    assert_eq!(audit.aggressive_count, 0);
    assert!(audit.step_suggestions.is_empty());
    assert!(audit.auto_applied_count >= 10, "Expected rich auto_applied entries: {audit:#?}");

    for op in &audit.ops {
        assert!(
            !op.auto_applied.is_empty(),
            "Expected auto_applied entries on intent-only '{}'",
            op.op_kind
        );
        assert!(
            op.explicit_diffs.is_empty(),
            "Expected no explicit_diffs on intent-only '{}', got {:?}",
            op.op_kind,
            op.explicit_diffs
        );
        assert!(
            op.auto_applied.iter().any(|a| a.key == "speed")
                && op.auto_applied.iter().any(|a| a.key == "feed"),
            "Every intent-only op should report auto speed & feed: {:?}",
            op.auto_applied
        );
    }

    // Verify every auto_applied item matches CompileResult::auto_derived_ops 1:1
    let pocket_audit = audit.ops.iter().find(|o| o.op_kind == "pocket").unwrap();
    let pocket_derived = res.auto_derived_ops.iter().find(|o| o.op_kind == "pocket").unwrap();
    assert_eq!(pocket_audit.auto_applied.len(), pocket_derived.fields.len());
    for (ap, df) in pocket_audit.auto_applied.iter().zip(pocket_derived.fields.iter()) {
        assert_eq!(ap.key, df.field);
        assert_eq!(ap.value, df.value);
        assert_eq!(ap.reason, df.reason);
    }

    // Verify WASM compile_json surfaces `auto_defaults_audit` with exact JSON schema!
    let req = json!({
        "source": src,
        "controller": "mitsubishi_m80",
        "pickup_mode": "manual"
    });
    let bytes = wasm_compile_json(req.to_string().as_bytes()).expect("wasm compile_json");
    let v: serde_json::Value = serde_json::from_slice(&bytes).expect("valid JSON");
    assert_eq!(v["ok"], json!(true));
    let ja = &v["auto_defaults_audit"];
    assert_eq!(ja["total_ops"], json!(3));
    assert_eq!(ja["redundant_count"], json!(0));
    assert_eq!(ja["ops"].as_array().map(|a| a.len()), Some(3));
    assert_eq!(ja["step_suggestions"].as_array().map(|a| a.len()), Some(0));
    let first_auto = &ja["ops"][1]["auto_applied"][0];
    assert!(first_auto["key"].is_string());
    assert!(first_auto["value"].is_string());
    assert!(first_auto["reason"].is_string());

    // Verify #147 backend contract fields (`is_finishing` and `resolved_recipe`) serialize cleanly in WASM JSON:
    // ops[0] = face_mill to_z: -0.5mm (0.5mm finish skim), ops[1] = pocket (roughing), ops[2] = drill (roughing)
    assert_eq!(ja["ops"][0]["is_finishing"], json!(true));
    assert_eq!(ja["ops"][1]["is_finishing"], json!(false));
    assert_eq!(ja["ops"][2]["is_finishing"], json!(false));
    assert_eq!(ja["ops"][0]["resolved_recipe"]["strategy"], json!("Face Finish"));
    assert_eq!(ja["ops"][1]["resolved_recipe"]["strategy"], json!("Conventional Pocket"));
    assert!(ja["ops"][1]["resolved_recipe"]["z_levels"].as_u64().is_some());
    assert!(ja["ops"][1]["resolved_recipe"]["params"].as_array().is_some_and(|a| !a.is_empty()));
    assert_eq!(ja["ops"][1]["resolved_recipe"]["params"][0]["origin"], json!("auto"));
    assert_eq!(ja["ops"][1]["resolved_recipe"]["params"][0]["inline_removable"], json!(false));
}

#[test]
fn tracks_source_origin_for_op_step_default_and_setup_default_and_avoids_false_loop_suggestions() {
    let src = r#"clearnc v1
program "Origins_And_Loops" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
}
stock { form: block, size: (180mm, 100mm, 20mm) }
tools {
  tool em_8 { pocket: 1, type: flat_end_mill, dia: 8mm, flutes: 3, flute_len: 20mm, reach: 24mm, center_cutting: true, comp_mode: wear }
}
contour c1 { rect center: (-60mm, 0mm), size: (22mm, 30mm), corner_rad: 5mm }
contour c2 { rect center: (-20mm, 0mm), size: (22mm, 30mm), corner_rad: 5mm }
contour c3 { rect center: ( 20mm, 0mm), size: (22mm, 30mm), corner_rad: 5mm }
contour c4 { rect center: ( 60mm, 0mm), size: (22mm, 30mm), corner_rad: 5mm }

setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 8mm, jaw_top_z: -12mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }
  defaults { comp_mode: wear, step_over: 45% }

  step "Step defaults test" {
    defaults { step_down: 1.5mm, coolant: flood }
    pocket { tool: em_8, boundary: c1, z_bottom: -6mm, speed: 9500 rpm, feed: 1500 mm/min }
  }

  step "Multi-contour single line must not trigger boilerplate suggestion" {
    pocket { tool: em_8, boundary: [c1, c2, c3, c4], z_bottom: -6mm, step_down: 1.5mm, step_over: 45%, speed: 9500 rpm, feed: 1500 mm/min }
  }
}
"#;

    let (_res, audit) = compile_and_audit(src, Some("mitsubishi_m80"));
    assert_eq!(audit.total_ops, 5);

    let step1_op = &audit.ops[0];
    let origin_of = |key: &str| -> (&str, &str) {
        let d = step1_op
            .explicit_diffs
            .iter()
            .find(|d| d.key == key)
            .unwrap_or_else(|| panic!("missing diff for '{key}': {:?}", step1_op.explicit_diffs));
        (d.source_origin.as_str(), d.verdict.as_str())
    };

    assert_eq!(origin_of("speed").0, "op");
    assert_eq!(origin_of("feed").0, "op");
    assert_eq!(origin_of("step_down").0, "step_default");
    assert_eq!(origin_of("coolant"), ("step_default", "same"));
    assert_eq!(origin_of("step_over"), ("setup_default", "same"));
    // Tool `em_8` declares `comp_mode: wear`, so setup_default `comp_mode: wear` matches tool default -> "same"!
    assert_eq!(origin_of("comp_mode"), ("setup_default", "same"));

    // Verify resolved_recipe origin tags & inline_removable guard protect shared `defaults { ... }` blocks!
    let recipe0 = step1_op.resolved_recipe.as_ref().expect("step1_op resolved_recipe");
    let p_speed = recipe0.params.iter().find(|p| p.key == "speed").unwrap();
    assert_eq!(p_speed.origin, "manual");
    assert!(p_speed.inline_removable, "Inline op speed must be inline_removable");
    let p_sd = recipe0.params.iter().find(|p| p.key == "step_down").unwrap();
    assert_eq!(p_sd.origin, "step_default");
    assert!(!p_sd.inline_removable, "step_default step_down must NOT be inline_removable");
    let p_so = recipe0.params.iter().find(|p| p.key == "step_over").unwrap();
    assert_eq!(p_so.origin, "program_default");
    assert!(!p_so.inline_removable, "setup_default step_over must NOT be inline_removable");

    // Multi-contour single-line op expands to 4 ops on the SAME source line -> must NOT trigger boilerplate suggestion!
    assert!(
        audit.step_suggestions.is_empty(),
        "Single-line multi-contour expansion should not trigger step_suggestions: {:?}",
        audit.step_suggestions
    );
}

#[test]
fn lathe_direct_audit_program_defaults_is_deterministic_and_handles_turning_aliases() {
    let src = r#"clearnc v1
program "Lathe_Audit" {
  flavor:   lathe
  units:    metric
  material: "4140" (220 HB)
}
stock { form: round, dia: 40mm, length: 80mm, stick_out: 60mm }
tools {
  tool od_rough { station: 1, type: od_turn, insert: "CNMG120408", nose_rad: 0.8mm }
  tool od_fin   { station: 2, type: od_turn, insert: "VNMG160404", nose_rad: 0.4mm }
}
profile outer (side: od) {
  start dia 30mm, z 0mm
  line  dia 30mm, z -35mm
  line  dia 38mm, z -35mm
  line  dia 38mm, z -45mm
}
setup "Op 1" {
  workholding { type: chuck_3jaw, jaw_face_z: -55mm }
  datum { work_offset: "G54", z_zero: part_front_face }
  safety { max_spindle: 2600 rpm }

  step "Face & turn" {
    face        { tool: od_rough, from_z: 1.0mm, to_z: 0mm }
    turn_rough  { tool: od_rough, profile: outer, speed: 120 m/min, feed: 0.15 mm/rev, depth_of_cut: 1.0mm, leave_dia: 1.2mm, leave_z: 0.15mm, coolant: flood }
    turn_finish { tool: od_fin, profile: outer }
  }
}
"#;

    let ast = parse(src).expect("parse lathe src");
    let mut rep = ValidationReport::default();
    let expanded = expander::expand_program(&ast, &mut rep);
    assert!(rep.ok(), "expand failed: {}", rep.format_human());

    let audit1 = audit_program_defaults(&expanded);
    let audit2 = audit_program_defaults(&expanded);
    assert_eq!(audit1, audit2, "audit_program_defaults must be 100% deterministic");
    assert_eq!(audit1.total_ops, 3);

    // `face` and `turn_finish` omitted cutting params -> auto_applied populated
    let face_op = audit1.ops.iter().find(|o| o.op_kind == "face").unwrap();
    assert!(face_op.auto_applied.iter().any(|a| a.key == "speed"));
    assert!(face_op.auto_applied.iter().any(|a| a.key == "feed"));

    // `turn_rough` had explicit `depth_of_cut` alias, `leave_dia` (1.2mm > auto 0.5mm -> conservative), `coolant: flood` (same)
    let rough_op = audit1.ops.iter().find(|o| o.op_kind == "turn_rough").unwrap();
    let doc_diff = rough_op
        .explicit_diffs
        .iter()
        .find(|d| d.key == "depth_of_cut")
        .expect("depth_of_cut alias diff");
    assert_eq!(doc_diff.user_value, "1mm");
    assert!(doc_diff.delta_pct.is_some());

    let leave_dia_diff = rough_op
        .explicit_diffs
        .iter()
        .find(|d| d.key == "leave_dia")
        .expect("leave_dia diff");
    assert_eq!(
        leave_dia_diff.verdict, "conservative",
        "Larger leave_dia (1.2mm) than auto should be conservative: {leave_dia_diff:?}"
    );
    assert!(leave_dia_diff.delta_pct.is_some_and(|p| p > 5.0));

    let coolant_diff = rough_op
        .explicit_diffs
        .iter()
        .find(|d| d.key == "coolant")
        .expect("coolant diff");
    assert_eq!(coolant_diff.verdict, "same");

    // Verify turning `is_finishing` and `resolved_recipe` metadata
    assert!(!rough_op.is_finishing, "turn_rough must have is_finishing == false");
    assert_eq!(rough_op.resolved_recipe.as_ref().unwrap().strategy, "Turn Rough");
    let fin_op = audit1.ops.iter().find(|o| o.op_kind == "turn_finish").unwrap();
    assert!(fin_op.is_finishing, "turn_finish must have is_finishing == true");
    assert_eq!(fin_op.resolved_recipe.as_ref().unwrap().strategy, "Turn Finish");
}

#[test]
fn process_intent_allowances_excluded_from_auto_diffs_while_zero_and_rest_pocket_still_audit() {
    let src = r#"clearnc v1
program "Allowance_Intent_Audit" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
}
stock { form: block, size: (160mm, 100mm, 25mm) }
tools {
  tool em_12 { pocket: 1, type: flat_end_mill, dia: 12mm, flutes: 3, flute_len: 25mm, reach: 30mm, center_cutting: true }
  tool em_6  { pocket: 2, type: flat_end_mill, dia: 6mm,  flutes: 3, flute_len: 18mm, reach: 24mm, center_cutting: true }
}
contour left_cavity  { rect center: (-35mm, 0mm), size: (50mm, 40mm), corner_rad: 5mm }
contour right_cavity { rect center: ( 35mm, 0mm), size: (50mm, 40mm), corner_rad: 6mm }

setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 8mm, jaw_top_z: -17mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }

  step "Allowances" {
    pocket      { tool: em_12, boundary: left_cavity,  z_bottom: -8mm, leave_wall: 0.25mm, leave_floor: 0.1mm }
    rest_pocket { tool: em_6,  boundary: left_cavity,  z_bottom: -8mm, from_tool: em_12, leave_wall: 0.25mm, leave_floor: 0.2mm }
    pocket      { tool: em_12, boundary: right_cavity, z_bottom: -8mm, leave_wall: 0mm, leave_floor: 0mm }
  }
}
"#;
    let (_res, audit) = compile_and_audit(src, Some("mitsubishi_m80"));
    assert_eq!(audit.total_ops, 3);

    // 1. `pocket { leave_wall: 0.25mm, leave_floor: 0.1mm }` must NOT emit diffs claiming Auto wants 0mm!
    let p_left = &audit.ops[0];
    assert_eq!(p_left.op_kind, "pocket");
    assert!(
        p_left
            .explicit_diffs
            .iter()
            .all(|d| d.key != "leave_wall" && d.key != "leave_floor"),
        "Intentional non-zero leave_wall/leave_floor must NOT emit Auto diffs: {:?}",
        p_left.explicit_diffs
    );

    // 2. `rest_pocket` STILL audits against prior pocket's inherited allowance (0.25mm / 0.1mm)!
    let p_rest = &audit.ops[1];
    assert_eq!(p_rest.op_kind, "rest_pocket");
    let rp_lw = p_rest
        .explicit_diffs
        .iter()
        .find(|d| d.key == "leave_wall")
        .expect("rest_pocket leave_wall must still audit against inherited prior pocket allowance");
    assert_eq!(rp_lw.verdict, "same");
    assert_eq!(rp_lw.auto_value, "0.25mm");
    let rp_lf = p_rest
        .explicit_diffs
        .iter()
        .find(|d| d.key == "leave_floor")
        .expect("rest_pocket leave_floor must still audit against inherited prior pocket allowance");
    assert_eq!(rp_lf.verdict, "conservative");
    assert_eq!(rp_lf.auto_value, "0.1mm");

    // 3. `pocket { leave_wall: 0mm, leave_floor: 0mm }` still audits as `same` & `cleanable`!
    let p_right = &audit.ops[2];
    assert_eq!(p_right.op_kind, "pocket");
    let rz_lw = p_right
        .explicit_diffs
        .iter()
        .find(|d| d.key == "leave_wall")
        .expect("redundant leave_wall: 0mm must still audit as same");
    assert_eq!(rz_lw.verdict, "same");
    assert_eq!(rz_lw.auto_value, "0mm");
    assert!(rz_lw.cleanable);
    let rz_lf = p_right
        .explicit_diffs
        .iter()
        .find(|d| d.key == "leave_floor")
        .expect("redundant leave_floor: 0mm must still audit as same");
    assert_eq!(rz_lf.verdict, "same");
    assert_eq!(rz_lf.auto_value, "0mm");
    assert!(rz_lf.cleanable);
}

#[test]
fn validator_warns_when_finish_profile_inside_follows_zero_allowance_pocket_on_same_contour() {
    // Case 1: pocket omits leave_wall (0mm) -> profile_inside on same contour & overlapping Z -> WARNING!
    let warn_src = r#"clearnc v1
program "Zero_Wall_Stock_Warn" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
}
stock { form: block, size: (140mm, 90mm, 20mm) }
tools {
  tool em_10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 30mm, center_cutting: true }
}
contour left_cavity { rect center: (0mm, 0mm), size: (50mm, 34mm), corner_rad: 6mm }

setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 6mm, jaw_top_z: -14mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }

  step "Pocket then Finish" {
    pocket         { tool: em_10, boundary: left_cavity, z_bottom: -8mm }
    profile_inside { tool: em_10, contour:  left_cavity, z_bottom: -8mm }
  }
}
"#;
    let (res_warn, _) = compile_and_audit(warn_src, Some("mitsubishi_m80"));
    assert!(res_warn.ok, "Warning must be non-blocking");
    let warnings: Vec<_> = res_warn
        .validation
        .diagnostics
        .iter()
        .filter(|d| d.rule == "finish_profile_zero_wall_stock")
        .collect();
    assert_eq!(
        warnings.len(),
        1,
        "Expected 1 finish_profile_zero_wall_stock warning, got: {:?}",
        res_warn.validation.diagnostics
    );
    assert_eq!(warnings[0].severity, clearnc::Severity::Warning);
    assert!(
        warnings[0].message.contains("left_cavity")
            && warnings[0].message.contains("0 mm wall allowance"),
        "Unexpected warning message: {}",
        warnings[0].message
    );

    // Case 2: pocket leaves 0.25mm wall stock -> profile_inside on same contour -> 0 warnings!
    let ok_src = warn_src.replace(
        "pocket         { tool: em_10, boundary: left_cavity, z_bottom: -8mm }",
        "pocket         { tool: em_10, boundary: left_cavity, z_bottom: -8mm, leave_wall: 0.25mm }",
    );
    let (res_ok, _) = compile_and_audit(&ok_src, Some("mitsubishi_m80"));
    assert!(res_ok.ok);
    assert!(
        res_ok
            .validation
            .diagnostics
            .iter()
            .all(|d| d.rule != "finish_profile_zero_wall_stock"),
        "Expected 0 finish_profile_zero_wall_stock warnings when pocket has leave_wall: 0.25mm, got: {:?}",
        res_ok.validation.diagnostics
    );

    // Case 3: non-overlapping Z bands (pocket 0..-4mm, profile_inside -4..-8mm) -> 0 warnings!
    let stepped_z_src = warn_src
        .replace(
            "pocket         { tool: em_10, boundary: left_cavity, z_bottom: -8mm }",
            "pocket         { tool: em_10, boundary: left_cavity, z_top: 0mm, z_bottom: -4mm }",
        )
        .replace(
            "profile_inside { tool: em_10, contour:  left_cavity, z_bottom: -8mm }",
            "profile_inside { tool: em_10, contour:  left_cavity, z_top: -4mm, z_bottom: -8mm }",
        );
    let (res_step, _) = compile_and_audit(&stepped_z_src, Some("mitsubishi_m80"));
    assert!(res_step.ok);
    assert!(
        res_step
            .validation
            .diagnostics
            .iter()
            .all(|d| d.rule != "finish_profile_zero_wall_stock"),
        "Non-overlapping Z ranges must NOT trigger finish_profile_zero_wall_stock warning: {:?}",
        res_step.validation.diagnostics
    );

    // Case 4: explicit `leave_wall: 0mm` on pocket -> profile_inside on same contour -> WARNING!
    let explicit_zero_src = warn_src.replace(
        "pocket         { tool: em_10, boundary: left_cavity, z_bottom: -8mm }",
        "pocket         { tool: em_10, boundary: left_cavity, z_bottom: -8mm, leave_wall: 0mm }",
    );
    let (res_zero, _) = compile_and_audit(&explicit_zero_src, Some("mitsubishi_m80"));
    assert!(res_zero.ok);
    assert_eq!(
        res_zero
            .validation
            .diagnostics
            .iter()
            .filter(|d| d.rule == "finish_profile_zero_wall_stock")
            .count(),
        1,
        "Explicit pocket leave_wall: 0mm followed by profile_inside must warn"
    );
}

#[test]
fn all_19_builtin_examples_emit_zero_finish_profile_zero_wall_stock_warnings() {
    let examples_dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("examples");
    let mut entries: Vec<_> = std::fs::read_dir(&examples_dir)
        .expect("read examples/")
        .filter_map(|e| e.ok())
        .map(|e| e.path())
        .filter(|p| p.extension().and_then(|s| s.to_str()) == Some("cnc"))
        .collect();
    entries.sort();
    assert_eq!(entries.len(), 19, "Expected 19 built-in examples");

    for path in entries {
        let src = std::fs::read_to_string(&path).expect("read example");
        let res = compile_program_full(&src, None, None, None, Some(false), Some("fast"));
        assert!(
            res.ok,
            "Example {} failed compilation:\n{}",
            path.display(),
            res.validation.format_human()
        );
        let spurious: Vec<_> = res
            .validation
            .diagnostics
            .iter()
            .filter(|d| d.rule == "finish_profile_zero_wall_stock")
            .collect();
        assert!(
            spurious.is_empty(),
            "Example {} emitted spurious finish_profile_zero_wall_stock warning(s): {:?}",
            path.display(),
            spurious
        );
    }
}
