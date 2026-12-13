//! Closed-Loop Zero-Drift `Clean Redundant` Lockdown & Explicit `strategy` Auditing Tests.
//!
//! Verifies all 7 root causes from board #168 + live v77->v78 smoking guns + explicit `strategy`
//! auditing & `surface_finish` scallop hygiene fix for ClearNC v0.24.12.

use std::collections::{HashMap, HashSet};

use clearnc::auto_params::{AutoDefaultsAudit, AutoDerivedOp, ExplicitParamDiff, OpDefaultsAudit};
use clearnc::{compile_program_full, CompileResult};

fn compile_and_audit(src: &str, controller: Option<&str>) -> (CompileResult, AutoDefaultsAudit) {
    let res = compile_program_full(src, controller, None, None, Some(false), Some("fast"));
    assert!(
        res.ok,
        "Program failed compilation:\n{}\n--- SOURCE ---\n{src}",
        res.validation.format_human()
    );
    let audit = res
        .auto_defaults_audit
        .clone()
        .expect("auto_defaults_audit must be populated");
    (res, audit)
}

fn auto_field(op: &AutoDerivedOp, key: &str) -> String {
    op.fields
        .iter()
        .find(|f| f.field == key)
        .unwrap_or_else(|| panic!("missing auto field '{key}' on {}: {:?}", op.op_kind, op.fields))
        .value
        .clone()
}

fn diff_of<'a>(op: &'a OpDefaultsAudit, key: &str) -> &'a ExplicitParamDiff {
    op.explicit_diffs
        .iter()
        .find(|d| d.key == key)
        .unwrap_or_else(|| {
            panic!(
                "missing diff for '{key}' on {} (line {}): {:?}",
                op.op_kind, op.source_line, op.explicit_diffs
            )
        })
}

/// Source-level Clean Redundant simulator matching ClearNC Studio's `cleanRedundantParamsInSource`:
/// removes inline `key: value` entries on each op's `source_line` ONLY when `d.cleanable == true`
/// across ALL ops sharing that `(source_line, op_kind)`.
fn strip_cleanable_from_source(src: &str, audit: &AutoDefaultsAudit) -> String {
    let mut keys_by_line: HashMap<usize, HashSet<String>> = HashMap::new();
    for op in &audit.ops {
        for d in &op.explicit_diffs {
            if d.cleanable && op.source_line > 0 {
                keys_by_line
                    .entry(op.source_line)
                    .or_default()
                    .insert(d.key.clone());
            }
        }
    }

    let mut out_lines: Vec<String> = Vec::new();
    for (idx, line) in src.lines().enumerate() {
        let line_no = idx + 1;
        let Some(keys) = keys_by_line.get(&line_no) else {
            out_lines.push(line.to_string());
            continue;
        };
        if let (Some(open), Some(close)) = (line.find('{'), line.rfind('}')) {
            if open < close {
                let prefix = &line[..=open];
                let body = &line[open + 1..close];
                let suffix = &line[close..];
                let kept_entries: Vec<&str> = split_top_level_commas(body)
                    .into_iter()
                    .filter(|entry| {
                        let trimmed = entry.trim();
                        if trimmed.is_empty() {
                            return false;
                        }
                        if let Some(colon) = trimmed.find(':') {
                            let k = trimmed[..colon].trim();
                            !keys.contains(k)
                        } else {
                            true
                        }
                    })
                    .map(|s| s.trim())
                    .collect();
                out_lines.push(format!("{prefix} {} {suffix}", kept_entries.join(", ")));
                continue;
            }
        }
        out_lines.push(line.to_string());
    }
    out_lines.join("\n") + "\n"
}

fn split_top_level_commas(s: &str) -> Vec<&str> {
    let mut out = Vec::new();
    let mut depth_paren = 0i32;
    let mut depth_brack = 0i32;
    let mut in_str = false;
    let mut start = 0usize;
    for (i, ch) in s.char_indices() {
        match ch {
            '"' => in_str = !in_str,
            '(' if !in_str => depth_paren += 1,
            ')' if !in_str => depth_paren -= 1,
            '[' if !in_str => depth_brack += 1,
            ']' if !in_str => depth_brack -= 1,
            ',' if !in_str && depth_paren == 0 && depth_brack == 0 => {
                out.push(&s[start..i]);
                start = i + 1;
            }
            _ => {}
        }
    }
    if start <= s.len() {
        out.push(&s[start..]);
    }
    out
}

#[test]
fn milling_clean_redundant_end_to_end_zero_drift_protects_secondary_vars_comp_and_z_levels() {
    // Step 1: compile an intent-only reference to get exact Auto parameters for each op.
    let ref_src = r#"clearnc v1
program "Milling_Ref" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (180mm, 120mm, 25mm) }
tools {
  tool face_50 { pocket: 1, type: face_mill,     dia: 50mm, flutes: 5, reach: 40mm, max_step_over: 75%, material: coated_carbide }
  tool em_10   { pocket: 2, type: flat_end_mill, dia: 10mm, flutes: 4, flute_len: 25mm, reach: 30mm, center_cutting: true, material: coated_carbide }
  tool dr_8    { pocket: 3, type: twist_drill,   dia: 8mm,  max_depth: 35mm, material: hss }
}
contour p_legacy   { rect center: (-45mm,  25mm), size: (34mm, 34mm), corner_rad: 6mm }
contour p_coupled  { rect center: (  0mm,  25mm), size: (34mm, 34mm), corner_rad: 6mm }
contour p_zcliff   { rect center: ( 45mm,  25mm), size: (34mm, 34mm), corner_rad: 6mm }
contour p_clean    { rect center: (  0mm, -25mm), size: (34mm, 34mm), corner_rad: 6mm }

setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 8mm, jaw_top_z: -17mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 35mm, clearance_z: 3mm, cut_direction: climb }

  step "Ref" {
    face_mill      { tool: face_50, from_z: 1.0mm, to_z: 0mm }
    pocket         { tool: em_10, boundary: p_legacy,  z_bottom: -10mm, leave_wall: 0.25mm }
    pocket         { tool: em_10, boundary: p_coupled, z_bottom: -10mm, leave_wall: 0.25mm }
    pocket         { tool: em_10, boundary: p_zcliff,  z_bottom: -10mm, leave_wall: 0.25mm }
    pocket         { tool: em_10, boundary: p_clean,   z_bottom: -10mm, leave_wall: 0.25mm }
    profile_inside { tool: em_10, contour:  p_clean,   z_bottom: -10mm }
    drill          { tool: dr_8,  at: [(-60mm, -30mm)], depth: 18mm }
  }
}
"#;
    let (ref_res, _) = compile_and_audit(ref_src, Some("mitsubishi_m80"));
    let ref_face = &ref_res.auto_derived_ops[0];
    let ref_pocket = &ref_res.auto_derived_ops[1];
    let ref_prof = &ref_res.auto_derived_ops[5];
    let ref_drill = &ref_res.auto_derived_ops[6];

    let face_s = auto_field(ref_face, "speed");
    let face_f = auto_field(ref_face, "feed");
    let face_ap = auto_field(ref_face, "step_down");
    let face_ae = auto_field(ref_face, "step_over");

    let pkt_s = auto_field(ref_pocket, "speed");
    let pkt_f = auto_field(ref_pocket, "feed");
    let pkt_ap = auto_field(ref_pocket, "step_down");
    let pkt_ae = auto_field(ref_pocket, "step_over");
    let pkt_entry = auto_field(ref_pocket, "entry");
    let pkt_s_num: f64 = pkt_s.trim_end_matches("rpm").trim().parse().unwrap();
    let pkt_f_num: f64 = pkt_f.trim_end_matches("mm/min").trim().parse().unwrap();
    let pkt_ap_num: f64 = pkt_ap.trim_end_matches("mm").trim().parse().unwrap();

    let prof_s = auto_field(ref_prof, "speed");
    let prof_f = auto_field(ref_prof, "feed");
    let prof_ap = auto_field(ref_prof, "step_down");
    let prof_lead = auto_field(ref_prof, "lead_in");

    let dr_s = auto_field(ref_drill, "speed");
    let dr_f = auto_field(ref_drill, "feed");
    let dr_peck = auto_field(ref_drill, "peck");
    let dr_s_num: f64 = dr_s.trim_end_matches("rpm").trim().parse().unwrap();
    let dr_f_num: f64 = dr_f.trim_end_matches("mm/min").trim().parse().unwrap();

    // Pick a `step_down` within +4% of Auto ("same" verdict) that crosses a discrete Z-level cliff
    // (or exceeds 0.5% tolerance):
    let zcliff_ap = ((pkt_ap_num * 1.04) * 100.0).round() / 100.0;
    let coupled_speed = ((pkt_s_num * 0.75) / 10.0).round() * 10.0; // -25% conservative speed
    let coupled_ap = ((pkt_ap_num * 0.60) * 100.0).round() / 100.0; // -40% conservative step_down (all 3 core params kept!)
    let compound_feed = (pkt_f_num * 1.04).round(); // +4% ("same" verdict, > 0.5%!)
    let custom_dr_s = ((dr_s_num * 0.80) / 10.0).round() * 10.0;
    let custom_dr_f = (dr_f_num * 0.80).round();

    // Build a realistic multi-op program exercising EVERY smoking gun:
    let src = format!(
        r#"clearnc v1
program "Milling_Zero_Drift_Lockdown" {{
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}}
params {{
  face_fin = {face_ap}
  spot_rpm = {dr_s}
  hss8_peck = {dr_peck}
}}
stock {{ form: block, size: (180mm, 120mm, 25mm) }}
tools {{
  tool face_50 {{ pocket: 1, type: face_mill,     dia: 50mm, flutes: 5, reach: 40mm, max_step_over: 75%, material: coated_carbide }}
  tool em_10   {{ pocket: 2, type: flat_end_mill, dia: 10mm, flutes: 4, flute_len: 25mm, reach: 30mm, center_cutting: true, material: coated_carbide }}
  tool dr_8    {{ pocket: 3, type: twist_drill,   dia: 8mm,  max_depth: 35mm, material: hss }}
}}
contour p_legacy   {{ rect center: (-45mm,  25mm), size: (34mm, 34mm), corner_rad: 6mm }}
contour p_coupled  {{ rect center: (  0mm,  25mm), size: (34mm, 34mm), corner_rad: 6mm }}
contour p_zcliff   {{ rect center: ( 45mm,  25mm), size: (34mm, 34mm), corner_rad: 6mm }}
contour p_clean    {{ rect center: (  0mm, -25mm), size: (34mm, 34mm), corner_rad: 6mm }}

setup "Op 1" (axis: +Z) {{
  workholding {{ type: vise, grip_z: 8mm, jaw_top_z: -17mm }}
  datum {{ work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }}
  safety {{ retract_z: 35mm, clearance_z: 3mm, cut_direction: climb }}

  step "Full lockdown matrix" {{
    face_mill      {{ tool: face_50, from_z: 1.0mm, to_z: 0mm, speed: {face_s}, feed: {face_f}, step_down: face_fin, step_over: {face_ae}, coolant: flood }}
    pocket         {{ tool: em_10, boundary: p_legacy,  z_bottom: -10mm, speed: {pkt_s}, feed: {pkt_f}, step_down: {pkt_ap}, leave_wall: 0.25mm, comp_mode: cam }}
    pocket         {{ tool: em_10, boundary: p_coupled, z_bottom: -10mm, speed: {coupled_speed:.0} rpm, feed: {pkt_f}, step_down: {coupled_ap}mm, step_over: {pkt_ae}, entry: {pkt_entry}, leave_wall: 0.25mm, coolant: flood }}
    pocket         {{ tool: em_10, boundary: p_zcliff,  z_bottom: -10mm, speed: {pkt_s}, feed: {compound_feed:.0} mm/min, step_down: {zcliff_ap}mm, step_over: {pkt_ae}, entry: {pkt_entry}, leave_wall: 0.25mm, coolant: flood }}
    pocket         {{ tool: em_10, boundary: p_clean,   z_bottom: -10mm, speed: {pkt_s}, feed: {pkt_f}, step_down: {pkt_ap}, step_over: {pkt_ae}, entry: {pkt_entry}, leave_wall: 0.25mm, leave_floor: 0mm, comp_mode: cam, coolant: flood }}
    profile_inside {{ tool: em_10, contour:  p_clean,   z_bottom: -10mm, speed: {prof_s}, feed: {prof_f}, step_down: {prof_ap}, lead_in: {prof_lead}, comp_mode: cam, coolant: flood }}
    drill          {{ tool: dr_8,  at: [(-60mm, -30mm)], depth: 18mm, speed: {custom_dr_s:.0} rpm, feed: {custom_dr_f:.0} mm/min, peck: {dr_peck}, coolant: flood }}
    drill          {{ tool: dr_8,  at: [( 60mm, -30mm)], depth: 18mm, speed: spot_rpm, feed: {dr_f}, peck: hss8_peck, coolant: flood }}
    drill          {{ tool: dr_8,  at: [(  0mm, -45mm)], depth: 18mm, speed: {dr_s}, feed: {dr_f}, coolant: flood }}
  }}
}}
"#
    );

    let (orig_res, orig_audit) = compile_and_audit(&src, Some("mitsubishi_m80"));
    assert_eq!(orig_audit.total_ops, 9);

    // 1. Named `params` variable preservation (face_fin, spot_rpm, hss8_peck)
    let op_face = &orig_audit.ops[0];
    assert!(
        !diff_of(op_face, "step_down").cleanable,
        "Named params var `step_down: face_fin` must NEVER be cleanable"
    );
    assert!(
        diff_of(op_face, "speed").cleanable && diff_of(op_face, "feed").cleanable,
        "Literal exact Auto speed & feed on face_mill should be cleanable"
    );

    // 2. Forward `wants_auto_secondary` cliff on p_legacy (omitted step_over & entry!) + comp_mode guard
    let op_legacy = &orig_audit.ops[1];
    assert!(
        !diff_of(op_legacy, "speed").cleanable
            && !diff_of(op_legacy, "feed").cleanable
            && !diff_of(op_legacy, "step_down").cleanable,
        "Stripping core params on p_legacy would flip wants_auto_secondary and inject step_over/entry!"
    );
    assert!(
        !diff_of(op_legacy, "comp_mode").cleanable,
        "comp_mode must NEVER be cleanable even when matching default 'cam'"
    );

    // 3. Coupled speed (-25%) <-> feed drift on p_coupled
    let op_coupled = &orig_audit.ops[2];
    assert!(
        !diff_of(op_coupled, "feed").cleanable,
        "Coupled feed on conservative-speed pocket must NOT be cleanable"
    );
    assert!(
        !diff_of(op_coupled, "step_over").cleanable && !diff_of(op_coupled, "entry").cleanable,
        "Secondary params on kept-core pocket must NOT be stripped when Auto won't restore them"
    );

    // 4. Strict <= 0.5% numeric tolerance & discrete Z-level cliff on p_zcliff (+4% feed & step_down)
    let op_zcliff = &orig_audit.ops[3];
    assert_eq!(diff_of(op_zcliff, "feed").verdict, "same");
    assert!(!diff_of(op_zcliff, "feed").cleanable, "+4% feed (>0.5%) must NOT be cleanable");
    assert_eq!(diff_of(op_zcliff, "step_down").verdict, "same");
    assert!(
        !diff_of(op_zcliff, "step_down").cleanable,
        "+4% step_down (>0.5% / Z-level cliff) must NOT be cleanable"
    );

    // 5. Fully exact Auto pocket (p_clean) & profile_inside CAN be cleaned (except comp_mode!)
    let op_clean = &orig_audit.ops[4];
    for k in ["speed", "feed", "step_down", "step_over", "entry", "leave_floor", "coolant"] {
        assert!(
            diff_of(op_clean, k).cleanable,
            "Exact Auto '{k}' on p_clean should be cleanable: {:?}",
            diff_of(op_clean, k)
        );
    }
    assert!(
        !diff_of(op_clean, "comp_mode").cleanable,
        "comp_mode: cam on p_clean must NEVER be cleanable"
    );
    let op_prof = &orig_audit.ops[5];
    for k in ["speed", "feed", "step_down", "lead_in", "coolant"] {
        assert!(
            diff_of(op_prof, k).cleanable,
            "Exact Auto '{k}' on profile_inside should be cleanable"
        );
    }
    assert!(!diff_of(op_prof, "comp_mode").cleanable);

    // 6. Drill #1: custom speed + custom feed + matching peck -> must NOT drop `peck`!
    let op_drill_keep_peck = &orig_audit.ops[6];
    assert!(
        !diff_of(op_drill_keep_peck, "peck").cleanable,
        "drill with explicit speed+feed must NOT drop peck (Auto won't restore it!)"
    );

    // 7. Drill #2: named params `speed: spot_rpm` and `peck: hss8_peck` preserved!
    let op_drill_vars = &orig_audit.ops[7];
    assert!(!diff_of(op_drill_vars, "speed").cleanable, "speed: spot_rpm must NOT be cleanable");
    assert!(!diff_of(op_drill_vars, "peck").cleanable, "peck: hss8_peck must NOT be cleanable");

    // 8. Drill #3: single-pass deep drill (omitted peck) with matching speed+feed -> must NOT flip wants_auto_secondary & inject peck!
    let op_drill_no_peck = &orig_audit.ops[8];
    assert!(
        !diff_of(op_drill_no_peck, "speed").cleanable && !diff_of(op_drill_no_peck, "feed").cleanable,
        "Single-pass deep drill must NOT strip speed/feed and silently inject peck!"
    );

    // 9. Verify `audit.redundant_count` == exact sum of `d.cleanable`
    let exact_cleanable_count: usize = orig_audit
        .ops
        .iter()
        .flat_map(|o| o.explicit_diffs.iter())
        .filter(|d| d.cleanable)
        .count();
    assert_eq!(orig_audit.redundant_count, exact_cleanable_count);
    assert!(exact_cleanable_count >= 14, "Expected at least 14 genuinely cleanable params, got {exact_cleanable_count}");

    // 10. END-TO-END SOURCE STRIP + RECOMPILE ZERO-DRIFT CHECK!
    let cleaned_src = strip_cleanable_from_source(&src, &orig_audit);
    assert!(cleaned_src.contains("step_down: face_fin"), "Named param face_fin must remain in cleaned source");
    assert!(cleaned_src.contains("speed: spot_rpm"), "Named param spot_rpm must remain in cleaned source");
    assert!(cleaned_src.contains("peck: hss8_peck"), "Named param hss8_peck must remain in cleaned source");
    assert_eq!(
        cleaned_src.matches("comp_mode: cam").count(),
        src.matches("comp_mode: cam").count(),
        "0 comp_mode occurrences may be stripped!"
    );

    let (clean_res, clean_audit) = compile_and_audit(&cleaned_src, Some("mitsubishi_m80"));
    assert_eq!(clean_audit.total_ops, orig_audit.total_ops);

    let t_orig = orig_res.estimated_cycle_seconds.expect("orig cycle time");
    let t_clean = clean_res.estimated_cycle_seconds.expect("clean cycle time");
    let drift_pct = ((t_clean - t_orig).abs() / t_orig.max(1e-6)) * 100.0;
    assert!(
        drift_pct <= 0.5,
        "Cycle-time drift after Clean Redundant MUST be <= 0.5%! orig={t_orig:.2}s, clean={t_clean:.2}s, drift={drift_pct:.3}%"
    );

    // Identical Z-levels & identical secondary params (peck presence) on every single op!
    for (o1, o2) in orig_audit.ops.iter().zip(clean_audit.ops.iter()) {
        let r1 = o1.resolved_recipe.as_ref().unwrap();
        let r2 = o2.resolved_recipe.as_ref().unwrap();
        assert_eq!(
            r1.z_levels, r2.z_levels,
            "Z-levels changed on {} (line {}): {:?} -> {:?}",
            o1.op_kind, o1.source_line, r1.z_levels, r2.z_levels
        );
        assert_eq!(
            r1.strategy, r2.strategy,
            "Strategy changed on {} (line {}): {} -> {}",
            o1.op_kind, o1.source_line, r1.strategy, r2.strategy
        );
        let p1_peck = r1.params.iter().find(|p| p.key == "peck").map(|p| &p.value);
        let p2_peck = r2.params.iter().find(|p| p.key == "peck").map(|p| &p.value);
        assert_eq!(
            p1_peck, p2_peck,
            "Peck changed on {} (line {}): {:?} -> {:?}",
            o1.op_kind, o1.source_line, p1_peck, p2_peck
        );
    }
}

#[test]
fn turning_clean_redundant_end_to_end_zero_drift_protects_g97_mode_and_secondary_cliffs() {
    let ref_src = r#"clearnc v1
program "Turning_Ref" {
  flavor:   lathe
  units:    metric
  material: "4140" (220 HB)
}
stock { form: round, dia: 40mm, length: 80mm, stick_out: 60mm }
tools {
  tool od_rough { station: 1, type: od_turn, insert: "CNMG120408", nose_rad: 0.8mm }
  tool od_fin   { station: 2, type: od_turn, insert: "VNMG160404", nose_rad: 0.4mm }
  tool part_t   { station: 3, type: part_off, width: 3mm, max_depth: 22mm }
}
profile outer (side: od) {
  start dia 30mm, z 0mm
  line  dia 30mm, z -35mm
  line  dia 38mm, z -35mm
  line  dia 38mm, z -45mm
}
setup "Op 1" {
  workholding { type: chuck_3jaw, jaw_face_z: -55mm }
  datum { work_offset: "G54", z_zero: finished_front_face }
  safety { max_spindle: 2600 rpm, safe_index: (dia 100mm, z 20mm) }
  step "Turn" {
    face        { tool: od_rough, from_z: 1.0mm, to_z: 0mm }
    turn_rough  { tool: od_rough, profile: outer }
    turn_finish { tool: od_fin, profile: outer }
    part_off    { tool: part_t, at_z: -48mm, to_dia: 0mm }
  }
}
"#;
    let (ref_res, _) = compile_and_audit(ref_src, Some("fanuc_lathe"));
    let ref_rough = &ref_res.auto_derived_ops[1];
    let ref_fin = &ref_res.auto_derived_ops[2];
    let ref_po = &ref_res.auto_derived_ops[3];

    let rough_vc_str = auto_field(ref_rough, "speed");
    let rough_vc: f64 = rough_vc_str.trim_end_matches("m/min").trim().parse().unwrap();
    // Equivalent G97 RPM at 40mm stock dia: RPM = 1000 * Vc / (pi * 40)
    let g97_equiv_rpm = ((1000.0 * rough_vc) / (std::f64::consts::PI * 40.0)).round();
    let rough_f = auto_field(ref_rough, "feed");
    let rough_doc = auto_field(ref_rough, "doc");
    let rough_ld = auto_field(ref_rough, "leave_dia");
    let rough_lz = auto_field(ref_rough, "leave_z");

    let fin_s = auto_field(ref_fin, "speed");
    let fin_f = auto_field(ref_fin, "feed");

    let po_s = auto_field(ref_po, "speed");
    let po_f = auto_field(ref_po, "feed");

    let src = format!(
        r#"clearnc v1
program "Turning_Zero_Drift" {{
  flavor:   lathe
  units:    metric
  material: "4140" (220 HB)
}}
stock {{ form: round, dia: 40mm, length: 80mm, stick_out: 60mm }}
tools {{
  tool od_rough {{ station: 1, type: od_turn, insert: "CNMG120408", nose_rad: 0.8mm }}
  tool od_fin   {{ station: 2, type: od_turn, insert: "VNMG160404", nose_rad: 0.4mm }}
  tool part_t   {{ station: 3, type: part_off, width: 3mm, max_depth: 22mm }}
}}
profile outer (side: od) {{
  start dia 30mm, z 0mm
  line  dia 30mm, z -35mm
  line  dia 38mm, z -35mm
  line  dia 38mm, z -45mm
}}
setup "Op 1" {{
  workholding {{ type: chuck_3jaw, jaw_face_z: -55mm }}
  datum {{ work_offset: "G54", z_zero: finished_front_face }}
  safety {{ max_spindle: 2600 rpm, safe_index: (dia 100mm, z 20mm) }}
  step "Turn" {{
    face        {{ tool: od_rough, from_z: 1.0mm, to_z: 0mm }}
    turn_rough  {{ tool: od_rough, profile: outer, speed: {g97_equiv_rpm:.0} rpm, feed: {rough_f}, doc: {rough_doc}, leave_dia: {rough_ld}, leave_z: {rough_lz}, coolant: flood }}
    turn_finish {{ tool: od_fin, profile: outer, speed: {fin_s}, feed: {fin_f}, coolant: flood }}
    part_off    {{ tool: part_t, at_z: -48mm, to_dia: 0mm, speed: {po_s}, feed: {po_f}, coolant: flood }}
  }}
}}
"#
    );

    let (orig_res, orig_audit) = compile_and_audit(&src, Some("fanuc_lathe"));
    let op_rough = &orig_audit.ops[1];
    let op_fin = &orig_audit.ops[2];
    let op_po = &orig_audit.ops[3];

    // 1. G97 rpm vs G96 CSS m/min (different Dimension!) MUST NOT be cleanable!
    assert!(
        !diff_of(op_rough, "speed").cleanable,
        "G97 rpm must NEVER be cleaned into G96 CSS m/min: {:?}",
        diff_of(op_rough, "speed")
    );

    // 2. `part_off` omitted `slow_feed_below`, so stripping `speed`/`feed` would flip
    //    `wants_auto_secondary` false -> true and silently inject `slow_feed_below`!
    assert!(
        !diff_of(op_po, "speed").cleanable && !diff_of(op_po, "feed").cleanable,
        "part_off with omitted slow_feed_below must NOT strip speed/feed and inject slow_feed_below!"
    );

    // 3. `turn_finish` exact matching CSS speed + feed + coolant IS cleanable!
    assert!(diff_of(op_fin, "speed").cleanable);
    assert!(diff_of(op_fin, "feed").cleanable);
    assert!(diff_of(op_fin, "coolant").cleanable);

    // 4. End-to-end strip & recompile zero-drift check
    let cleaned_src = strip_cleanable_from_source(&src, &orig_audit);
    let (clean_res, _) = compile_and_audit(&cleaned_src, Some("fanuc_lathe"));
    let t_orig = orig_res.estimated_cycle_seconds.expect("orig lathe time");
    let t_clean = clean_res.estimated_cycle_seconds.expect("clean lathe time");
    let drift_pct = ((t_clean - t_orig).abs() / t_orig.max(1e-6)) * 100.0;
    assert!(
        drift_pct <= 0.5,
        "Turning cycle-time drift after Clean Redundant MUST be <= 0.5%! orig={t_orig:.2}s, clean={t_clean:.2}s, drift={drift_pct:.3}%"
    );
}

#[test]
fn shadowed_defaults_and_macro_body_ops_are_never_cleanable() {
    let ref_src = r#"clearnc v1
program "Shadow_Ref" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
}
stock { form: block, size: (140mm, 100mm, 20mm) }
tools {
  tool em_10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 30mm, center_cutting: true }
}
contour c1 { rect center: (-30mm, 0mm), size: (30mm, 30mm), corner_rad: 6mm }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 8mm, jaw_top_z: -12mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }
  step "Ref" {
    pocket { tool: em_10, boundary: c1, z_bottom: -8mm }
  }
}
"#;
    let (ref_res, _) = compile_and_audit(ref_src, Some("mitsubishi_m80"));
    let rp = &ref_res.auto_derived_ops[0];
    let s = auto_field(rp, "speed");
    let f = auto_field(rp, "feed");
    let ap = auto_field(rp, "step_down");
    let ae = auto_field(rp, "step_over");
    let en = auto_field(rp, "entry");

    let src = format!(
        r#"clearnc v1
program "Shadow_And_Macro" {{
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
}}
stock {{ form: block, size: (140mm, 100mm, 20mm) }}
tools {{
  tool em_10 {{ pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 30mm, center_cutting: true }}
}}
contour c1 {{ rect center: (-30mm, 0mm), size: (30mm, 30mm), corner_rad: 6mm }}
contour c2 {{ rect center: ( 30mm, 0mm), size: (30mm, 30mm), corner_rad: 6mm }}

macro cut_pocket(bnd) {{
  pocket {{ tool: em_10, boundary: bnd, z_bottom: -8mm, speed: {s}, feed: {f}, step_down: {ap}, step_over: {ae}, entry: {en}, coolant: flood }}
}}

setup "Op 1" (axis: +Z) {{
  workholding {{ type: vise, grip_z: 8mm, jaw_top_z: -12mm }}
  datum {{ work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }}
  safety {{ retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }}
  defaults {{ feed: 180 mm/min }}

  step "Shadowed default & macro" {{
    pocket {{ tool: em_10, boundary: c1, z_bottom: -8mm, speed: {s}, feed: {f}, step_down: {ap}, step_over: {ae}, entry: {en}, coolant: flood }}
    cut_pocket(c2)
  }}
}}
"#
    );

    let (_, audit) = compile_and_audit(&src, Some("mitsubishi_m80"));
    assert_eq!(audit.total_ops, 2);

    // Op 0: `feed` shadows setup `defaults { feed: 180 mm/min }`!
    let op_shadow = &audit.ops[0];
    let d_feed = diff_of(op_shadow, "feed");
    assert_eq!(d_feed.verdict, "same");
    assert_eq!(d_feed.source_origin, "op");
    assert!(
        !d_feed.cleanable,
        "Op param shadowing enclosing `defaults {{ feed: 180 mm/min }}` MUST NOT be cleanable!"
    );
    // Non-shadowed exact params on the same op (e.g. speed) CAN still be cleanable!
    assert!(
        diff_of(op_shadow, "speed").cleanable,
        "Non-shadowed exact speed should be cleanable! All diffs: {:#?}",
        op_shadow.explicit_diffs
    );

    // Op 1: inside `macro cut_pocket` -> ZERO keys cleanable!
    let op_macro = &audit.ops[1];
    assert!(
        op_macro.explicit_diffs.iter().all(|d| !d.cleanable),
        "Macro body ops must NEVER have cleanable keys: {:?}",
        op_macro.explicit_diffs
    );
}

#[test]
fn multi_contour_shared_source_line_uses_strict_intersection() {
    // Open pocket (`open_p1`) in SUS304 -> Auto HEM 15% step_over;
    // Closed shallow pocket (`closed_p2`) in SUS304 -> Auto 35% step_over.
    // Both share ONE `pocket { boundary: [open_p1, closed_p2], step_over: 15% }` source line!
    let src = r#"clearnc v1
program "Shared_Line_Intersection" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (140mm, 100mm, 20mm) }
tools {
  tool em_10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 4, flute_len: 25mm, reach: 30mm, center_cutting: true, material: coated_carbide }
}
contour open_p1   { rect center: (-55mm, 0mm), size: (34mm, 34mm), corner_rad: 6mm }
contour closed_p2 { rect center: ( 25mm, 0mm), size: (34mm, 34mm), corner_rad: 6mm }

setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 8mm, jaw_top_z: -12mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }

  step "Shared line" {
    pocket { tool: em_10, boundary: [open_p1, closed_p2], z_bottom: -6mm, step_over: 15% }
  }
}
"#;

    let (_, audit) = compile_and_audit(src, Some("mitsubishi_m80"));
    assert_eq!(audit.total_ops, 2);
    assert_eq!(audit.ops[0].source_line, audit.ops[1].source_line);

    let d0 = diff_of(&audit.ops[0], "step_over");
    let d1 = diff_of(&audit.ops[1], "step_over");
    assert_eq!(d0.verdict, "same", "open_p1 should match Auto HEM 15%");
    assert_eq!(d1.verdict, "conservative", "closed_p2 should be conservative vs Auto 35%");
    assert!(
        !d0.cleanable && !d1.cleanable,
        "Shared source_line intersection MUST set cleanable=false on BOTH ops! d0={d0:?}, d1={d1:?}"
    );
    assert_eq!(audit.redundant_count, 0);
}

#[test]
fn unsafe_allowances_leave_stock_and_rest_pocket_are_protected() {
    let src = r#"clearnc v1
program "Allowance_Guards" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
}
stock { form: block, size: (140mm, 100mm, 25mm) }
tools {
  tool em_12 { pocket: 1, type: flat_end_mill, dia: 12mm, flutes: 3, flute_len: 25mm, reach: 30mm, center_cutting: true }
  tool em_6  { pocket: 2, type: flat_end_mill, dia: 6mm,  flutes: 3, flute_len: 18mm, reach: 22mm, center_cutting: true }
}
contour c1 { rect center: (0mm, 0mm), size: (60mm, 40mm), corner_rad: 5mm }

setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 8mm, jaw_top_z: -17mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }

  step "Rest & 3D" {
    pocket      { tool: em_12, boundary: c1, z_bottom: -8mm, leave_wall: 0.25mm, leave_floor: 0.1mm }
    rest_pocket { tool: em_6,  boundary: c1, z_bottom: -8mm, from_tool: em_12, speed: 6000 rpm, feed: 900 mm/min, step_down: 2.0mm, leave_wall: 0.25mm, leave_floor: 0.1mm }
    level_rough { tool: em_12, boundary: c1, z_top: 0mm, z_bottom: -6mm, leave_stock: 0.5mm, leave_floor: 0mm }
  }
}
"#;
    let (_, audit) = compile_and_audit(src, Some("mitsubishi_m80"));
    assert_eq!(audit.total_ops, 3);

    // rest_pocket has explicit speed+feed+step_down+z_bottom -> wants_auto_secondary == false!
    // Stripping leave_wall / leave_floor would drop them to 0mm because Auto won't restore them!
    let op_rest = &audit.ops[1];
    assert_eq!(diff_of(op_rest, "leave_wall").verdict, "same");
    assert!(
        !diff_of(op_rest, "leave_wall").cleanable,
        "rest_pocket leave_wall must NOT be cleanable when Auto won't restore it"
    );
    assert_eq!(diff_of(op_rest, "leave_floor").verdict, "same");
    assert!(
        !diff_of(op_rest, "leave_floor").cleanable,
        "rest_pocket leave_floor must NOT be cleanable when Auto won't restore it"
    );

    // level_rough has `leave_stock: 0.5mm` and explicit `leave_floor: 0mm` -> stripping would fall back to 0.5mm!
    let op_lr = &audit.ops[2];
    let d_lf = diff_of(op_lr, "leave_floor");
    assert!(
        !d_lf.cleanable,
        "leave_floor: 0mm MUST NEVER be cleanable when leave_stock is present!"
    );
}

#[test]
fn explicit_strategy_overrides_are_audited_and_gated_by_closed_loop_verification() {
    let src = r#"clearnc v1
program "Strategy_Audit_SUS304" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (180mm, 120mm, 25mm) }
tools {
  tool em_10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 4, flute_len: 25mm, reach: 30mm, center_cutting: true, material: coated_carbide }
}
contour open_hem_only { rect center: (-75mm,  30mm), size: (34mm, 34mm), corner_rad: 6mm }
contour open_hem_15   { rect center: (-75mm, -30mm), size: (34mm, 34mm), corner_rad: 6mm }
contour open_conc     { rect center: ( 75mm,  30mm), size: (34mm, 34mm), corner_rad: 6mm }

setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 8mm, jaw_top_z: -17mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }

  step "Strategy overrides" {
    pocket { tool: em_10, boundary: open_hem_only, z_bottom: -8mm, strategy: hem }
    pocket { tool: em_10, boundary: open_hem_15,   z_bottom: -8mm, strategy: hem, step_over: 15% }
    pocket { tool: em_10, boundary: open_conc,     z_bottom: -8mm, strategy: concentric }
  }
}
"#;
    let (orig_res, audit) = compile_and_audit(src, Some("mitsubishi_m80"));
    assert_eq!(audit.total_ops, 3);

    // Op 0: ONLY `strategy: hem` on open SUS304 pocket.
    // Auto also runs HEM, so verdict == "same", source_origin == "op", AND `resolved_recipe.params` contains `strategy`.
    // Crucially: explicit `strategy: hem` uses 10% step_over whereas Auto-HEM uses 15%, so
    // closed-loop shadow verification MUST mark `cleanable == false` (zero drift!).
    let op0 = &audit.ops[0];
    let d0 = diff_of(op0, "strategy");
    assert_eq!(d0.user_value, "hem");
    assert_eq!(d0.auto_value, "hem");
    assert_eq!(d0.verdict, "same");
    assert_eq!(d0.source_origin, "op");
    assert!(
        !d0.cleanable,
        "Explicit `strategy: hem` without step_over runs 10% vs Auto 15% -> closed-loop verify must set cleanable=false!"
    );
    let r0_strat = op0
        .resolved_recipe
        .as_ref()
        .unwrap()
        .params
        .iter()
        .find(|p| p.key == "strategy")
        .expect("resolved_recipe.params must include explicit strategy");
    assert_eq!(r0_strat.origin, "manual");
    assert!(r0_strat.inline_removable);

    // Op 1: `strategy: hem, step_over: 15%` on open SUS304 pocket -> stripping BOTH yields
    // identical Auto-HEM 15% + RCT -> BOTH `cleanable == true`!
    let op1 = &audit.ops[1];
    let d1_strat = diff_of(op1, "strategy");
    let d1_so = diff_of(op1, "step_over");
    assert_eq!(d1_strat.verdict, "same");
    assert!(d1_strat.cleanable, "strategy: hem with step_over: 15% matches Auto-HEM 15% identically -> cleanable=true");
    assert!(d1_so.cleanable, "step_over: 15% matches Auto-HEM 15% -> cleanable=true");

    // Op 2: `strategy: concentric` when Auto runs HEM -> `verdict: "custom"`, `cleanable: false`, increments `custom_count`!
    let op2 = &audit.ops[2];
    let d2 = diff_of(op2, "strategy");
    assert_eq!(d2.user_value, "concentric");
    assert_eq!(d2.auto_value, "hem");
    assert_eq!(d2.verdict, "custom");
    assert!(!d2.cleanable);
    assert_eq!(audit.custom_count, 1);

    // Stripping cleanable params on this program must yield <= 0.5% cycle-time drift!
    let cleaned_src = strip_cleanable_from_source(src, &audit);
    let (clean_res, _) = compile_and_audit(&cleaned_src, Some("mitsubishi_m80"));
    let t_orig = orig_res.estimated_cycle_seconds.unwrap();
    let t_clean = clean_res.estimated_cycle_seconds.unwrap();
    let drift_pct = ((t_clean - t_orig).abs() / t_orig.max(1e-6)) * 100.0;
    assert!(
        drift_pct <= 0.5,
        "Strategy clean drift MUST be <= 0.5%! orig={t_orig:.2}s, clean={t_clean:.2}s, drift={drift_pct:.3}%"
    );

    // Also verify 6061-T6 closed pocket: Auto runs `concentric`, so `strategy: hem` is `"custom"`
    // while `strategy: concentric` is `"same"` and `cleanable: true`.
    let al_src = r#"clearnc v1
program "Strategy_Audit_6061" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
}
stock { form: block, size: (140mm, 100mm, 20mm) }
tools {
  tool em_10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 30mm, center_cutting: true }
}
contour c1 { rect center: (-30mm, 0mm), size: (30mm, 30mm), corner_rad: 6mm }
contour c2 { rect center: ( 30mm, 0mm), size: (30mm, 30mm), corner_rad: 6mm }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 8mm, jaw_top_z: -12mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }
  step "Al strategies" {
    pocket { tool: em_10, boundary: c1, z_bottom: -6mm, strategy: hem }
    pocket { tool: em_10, boundary: c2, z_bottom: -6mm, strategy: concentric }
  }
}
"#;
    let (_, al_audit) = compile_and_audit(al_src, Some("mitsubishi_m80"));
    let d_hem = diff_of(&al_audit.ops[0], "strategy");
    assert_eq!(d_hem.verdict, "custom");
    assert_eq!(d_hem.auto_value, "concentric");
    assert!(!d_hem.cleanable);
    assert_eq!(al_audit.custom_count, 1);

    let d_conc = diff_of(&al_audit.ops[1], "strategy");
    assert_eq!(d_conc.verdict, "same");
    assert_eq!(d_conc.auto_value, "concentric");
    assert!(d_conc.cleanable);
}

#[test]
fn surface_finish_with_scallop_does_not_inject_step_over() {
    let src = r#"clearnc v1
program "Surface_Finish_Scallop_Hygiene" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
}
stock { form: block, size: (120mm, 80mm, 25mm) }
tools {
  tool ball_6 { pocket: 1, type: ball_end_mill, dia: 6mm, flutes: 2, flute_len: 18mm, reach: 24mm }
}
contour dome_b { rect center: (0mm, 0mm), size: (50mm, 40mm), corner_rad: 6mm }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 8mm, jaw_top_z: -17mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }
  step "3D finish" {
    surface_finish { tool: ball_6, boundary: dome_b, z_top: 0mm, z_bottom: -6mm, scallop: 0.01mm }
  }
}
"#;
    let (res, audit) = compile_and_audit(src, Some("mitsubishi_m80"));
    assert_eq!(audit.total_ops, 1);

    let derived = &res.auto_derived_ops[0];
    assert!(
        !derived.fields.iter().any(|f| f.field == "step_over"),
        "surface_finish with explicit `scallop` MUST NOT auto-inject `step_over: 15%`! Got: {:?}",
        derived.fields
    );
    assert!(
        !audit.ops[0].auto_applied.iter().any(|a| a.key == "step_over"),
        "auto_applied must not contain step_over when scallop is specified"
    );
}
