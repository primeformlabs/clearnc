//! Comprehensive regression suite for ClearNC v0.27.1:
//! Deep-Flute HEM Outside Profiling (`profile_outside` `strategy: auto | conventional | hem`,
//! Radial Chip Thinning (RCT), Distributed-Flute Deflection & Multi-Tool Support).

use clearnc::exact_session::{
    parse_exact_frame_binary, ExactSessionOptions, ExactSimSession, FLAG_WATERTIGHT,
};
use clearnc::{compile_program_full, CompiledGcode, Severity};

fn extract_gcode_text(res: &clearnc::CompileResult) -> String {
    match res.gcode.as_ref().expect("gcode missing") {
        CompiledGcode::Single(s) => s.clone(),
        CompiledGcode::Setups(m) => m.values().cloned().collect::<Vec<_>>().join("\n"),
    }
}

fn extract_profile_outside_cut_z_levels(res: &clearnc::CompileResult) -> Vec<f64> {
    let plan = res.motion_plan.as_ref().expect("motion_plan missing");
    let mut levels: Vec<f64> = Vec::new();
    let mut cur_z = 100.0_f64;
    for mv in &plan.setups[0].moves {
        if let Some(z) = mv.z {
            cur_z = z;
        }
        let is_repo = mv
            .meta
            .get("hem_reposition")
            .and_then(|v| v.as_bool())
            .unwrap_or(false);
        if mv.op_kind == "profile_outside"
            && matches!(mv.kind.as_str(), "linear" | "arc_cw" | "arc_ccw")
            && !is_repo
            && (mv.x.is_some() || mv.y.is_some())
            && cur_z < -1e-4
        {
            if !levels.iter().any(|&z| (z - cur_z).abs() < 1e-2) {
                levels.push(cur_z);
            }
        }
    }
    levels.sort_by(|a, b| b.partial_cmp(a).unwrap());
    levels
}

fn count_profile_outside_passes_at_z(res: &clearnc::CompileResult, target_z: f64) -> usize {
    let plan = res.motion_plan.as_ref().expect("motion_plan missing");
    let mut cur_z = 100.0_f64;
    let mut lead_ins = 0usize;
    for mv in &plan.setups[0].moves {
        if let Some(z) = mv.z {
            cur_z = z;
        }
        if mv.op_kind == "profile_outside"
            && (cur_z - target_z).abs() < 0.05
            && mv.meta.get("hem_lead_in").and_then(|v| v.as_bool()).unwrap_or(false)
        {
            lead_ins += 1;
        }
    }
    lead_ins
}

/// Inspect HEM lead-in/lead-out arc radii, max |X|/|Y| bounds, and vertical Z retract count
/// (upward transitions to `z >= clearance_z - 0.1`) for `profile_outside` moves.
fn inspect_profile_outside_hem_envelope_and_retracts(
    res: &clearnc::CompileResult,
    clearance_z: f64,
) -> (f64, f64, f64, f64, usize) {
    let plan = res.motion_plan.as_ref().expect("motion_plan missing");
    let mut max_lead_r = 0.0_f64;
    let mut min_lead_r = f64::INFINITY;
    let mut max_abs_x = 0.0_f64;
    let mut max_abs_y = 0.0_f64;
    let mut z_retracts = 0usize;
    let mut prev_z: Option<f64> = None;

    for mv in &plan.setups[0].moves {
        if mv.op_kind != "profile_outside" {
            if let Some(z) = mv.z {
                prev_z = Some(z);
            }
            continue;
        }
        if let Some(x) = mv.x {
            max_abs_x = max_abs_x.max(x.abs());
        }
        if let Some(y) = mv.y {
            max_abs_y = max_abs_y.max(y.abs());
        }
        let is_lead = mv.meta.get("hem_lead_in").and_then(|v| v.as_bool()).unwrap_or(false)
            || mv.meta.get("hem_lead_out").and_then(|v| v.as_bool()).unwrap_or(false);
        if is_lead && matches!(mv.kind.as_str(), "arc_cw" | "arc_ccw") {
            let r = mv.i.unwrap_or(0.0).hypot(mv.j.unwrap_or(0.0));
            max_lead_r = max_lead_r.max(r);
            min_lead_r = min_lead_r.min(r);
        }
        if let Some(z) = mv.z {
            let was_cutting_depth = prev_z.is_some_and(|pz| pz < clearance_z - 0.1);
            if z >= clearance_z - 0.1 && (was_cutting_depth || prev_z.is_none()) {
                z_retracts += 1;
            }
            prev_z = Some(z);
        }
    }
    (max_lead_r, min_lead_r, max_abs_x, max_abs_y, z_retracts)
}

fn sus304_22mm_outside_profile_program(reach_mm: f64, extra_fields: &str) -> String {
    // Stock 100×80×35mm -> outer contour 56×36mm (corner_rad: 6mm) => exact 22.0mm radial overhang
    // on X and Y, 22.0mm axial depth (`z_top: 0mm, z_bottom: -22mm`), jaw_top_z: -24mm.
    format!(
        r#"clearnc v1
program "SUS304_22mm_Outside_Profile_HEM" {{
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}}
stock {{ form: block, size: (100mm, 80mm, 35mm) }}
tools {{
  tool rough_12 {{ pocket: 1, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 45mm, reach: {reach_mm:.1}mm, shank_dia: 12mm, holder_dia: 40mm, center_cutting: true }}
}}
contour outer {{
  rect center: (0mm, 0mm), size: (56mm, 36mm), corner_rad: 6mm
}}
setup "Op 1 - Outside Profile 22mm SUS304" (axis: +Z) {{
  workholding {{ type: vise, grip_z: 10mm, jaw_top_z: -24mm }}
  datum {{ work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }}
  safety {{ retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }}
  step "1.1 Rough Outside Profile (22mm radial x 22mm deep SUS304)" {{
    profile_outside {{ tool: rough_12, contour: outer, z_top: 0mm, z_bottom: -22mm{extra_fields} }}
  }}
}}
"#
    )
}

fn assert_safety_certified(src: &str, res: &clearnc::CompileResult, label: &str) {
    assert!(
        res.ok,
        "{label}: Compile failed:\n{}",
        res.validation.format_human()
    );
    let sim = res.simulation.as_ref().expect("simulation missing");
    assert!(
        sim.collisions.is_empty(),
        "{label}: Expected 0 collisions (CNC-SIM01..09), got {:?}",
        sim.collisions
    );
    let sim_warns = sim.all_warnings();
    assert!(
        sim_warns.is_empty(),
        "{label}: Expected 0 sim physics warnings (CNC-SIM05..08), got {sim_warns:?}"
    );
    let gv = res
        .gcode_verification
        .as_ref()
        .expect("gcode_verification missing");
    assert!(
        gv.ok && gv.sim_collisions_total == 0 && gv.part_gouges_total == 0,
        "{label}: gcode_verify failed (crashes={}, gouges={}): {:?}",
        gv.sim_collisions_total,
        gv.part_gouges_total,
        gv.issues
    );
    let cert_req: clearnc::certify::CertifyRequest = serde_json::from_value(serde_json::json!({
        "source": src,
        "controller": "mitsubishi_m80",
        "optimize_tool_changes": false
    }))
    .unwrap();
    let cert = clearnc::certify::certify_program(&cert_req, &clearnc::certify::CertifyExecOptions::default());
    assert!(
        cert.ok && cert.status == "certified",
        "{label}: Expected Safety Certified verdict, got '{}' (failures: {:?})",
        cert.status,
        cert.failures
    );
}

#[test]
fn test1_sus304_22mm_outside_profile_auto_and_hem_vs_conventional() {
    // 1A. Auto (default) and explicit `strategy: hem` on 22mm SUS304 with Ø12mm (flute_len 45mm, reach 45mm & 60mm)
    let mut hem_flute_45_mm = 0.0_f64;
    let mut hem_cycle_45_s = 0.0_f64;

    for (label, reach_mm, extra) in [
        ("auto reach=45mm", 45.0_f64, ""),
        ("explicit hem reach=45mm", 45.0_f64, ", strategy: hem"),
        ("auto reach=54mm", 54.0_f64, ""),
    ] {
        let src = sus304_22mm_outside_profile_program(reach_mm, extra);
        let res = compile_program_full(&src, Some("mitsubishi_m80"), None, Some(2710), Some(false), None);
        assert_safety_certified(&src, &res, label);

        // Zero warnings!
        let warns: Vec<_> = res
            .validation
            .diagnostics
            .iter()
            .filter(|d| d.severity == Severity::Warning)
            .collect();
        assert!(
            warns.is_empty(),
            "{label}: Expected 0 warnings, got {warns:?}"
        );

        // Deep axial engagement: 1-2 deep Z-passes (ap >= 11.0mm!)
        let levels = extract_profile_outside_cut_z_levels(&res);
        assert!(
            !levels.is_empty() && levels.len() <= 2,
            "{label}: Expected 1-2 deep Z-passes, got {} ({levels:?})",
            levels.len()
        );
        let ap_used = 22.0 / (levels.len() as f64);
        assert!(
            ap_used >= 10.95,
            "{label}: Expected deep ap >= 11.0mm, got {ap_used:.2}mm"
        );
        assert!(
            (*levels.last().unwrap() - (-22.0)).abs() < 1e-2,
            "{label}: Final Z level must reach -22.0mm, got {:?}",
            levels.last()
        );

        // Multiple climb-only outside-in radial peel rings with open-air arc lead-in!
        let lead_in_count = count_profile_outside_passes_at_z(&res, levels[0]);
        assert!(
            lead_in_count >= 12,
            "{label}: Expected >= 12 concentric outside-in HEM peel rings with open-air arc lead-in across 22mm overhang, got {lead_in_count}"
        );

        // Strict HEM lead-in/lead-out arc radius, compact X/Y envelope & minimal vertical Z retracts
        let (max_lead_r, min_lead_r, max_abs_x, max_abs_y, z_retracts) =
            inspect_profile_outside_hem_envelope_and_retracts(&res, 2.0);
        assert!(
            min_lead_r >= 1.5 - 1e-6 && max_lead_r <= 6.0 + 1e-6,
            "{label}: Expected every hem_lead_in/hem_lead_out arc radius in [1.5, 6.0]mm, got [{min_lead_r:.3}, {max_lead_r:.3}]mm"
        );
        let max_env_x = 100.0 * 0.5 + 12.0 + 15.0;
        let max_env_y = 80.0 * 0.5 + 12.0 + 15.0;
        assert!(
            max_abs_x <= max_env_x + 1e-6 && max_abs_y <= max_env_y + 1e-6,
            "{label}: Toolpath exceeded compact envelope (max |x|={max_abs_x:.2} <= {max_env_x:.1}, max |y|={max_abs_y:.2} <= {max_env_y:.1})"
        );
        let max_retracts = 8 * levels.len();
        assert!(
            z_retracts <= max_retracts,
            "{label}: Expected <= {max_retracts} vertical Z retracts across {} Z-level(s), got {z_retracts}",
            levels.len()
        );

        // ResolvedOpRecipe: "HEM Outside Peel + RCT", 12% step_over, rct_active == true, effective_value feed!
        let audit = res.auto_defaults_audit.as_ref().expect("auto_defaults_audit missing");
        let recipe = audit.ops[0].resolved_recipe.as_ref().expect("resolved_recipe missing");
        assert_eq!(recipe.strategy, "HEM Outside Peel + RCT", "{label}");
        assert!(recipe.rct_active, "{label}: Expected rct_active == true");
        let rct_f = recipe.rct_factor.expect("rct_factor missing");
        assert!(
            (1.45..=1.60).contains(&rct_f),
            "{label}: Expected ~1.54x RCT factor in [1.45, 1.60], got {rct_f}"
        );
        let so_param = recipe
            .params
            .iter()
            .find(|p| p.key == "step_over")
            .expect("step_over param missing");
        assert!(
            so_param.value.starts_with("12%"),
            "{label}: Expected 12% radial step_over for SUS304 HEM outside peel, got {}",
            so_param.value
        );
        let feed_param = recipe
            .params
            .iter()
            .find(|p| p.key == "feed")
            .expect("feed param missing");
        let eff_feed_str = feed_param
            .effective_value
            .as_deref()
            .expect("Expected RCT effective_value feed");
        let eff_feed_num: f64 = eff_feed_str
            .split_whitespace()
            .next()
            .unwrap()
            .parse()
            .unwrap();
        let nom_feed_num: f64 = feed_param
            .value
            .split_whitespace()
            .next()
            .unwrap()
            .parse()
            .unwrap();
        assert!(
            eff_feed_num > nom_feed_num * 1.40,
            "{label}: Expected RCT effective feed ({eff_feed_num}) > 1.4x nominal ({nom_feed_num})"
        );

        // Verify RCT-boosted feed actually appears in emitted G-code!
        let gcode = extract_gcode_text(&res);
        let f_tok_int = format!("F{:.0}", eff_feed_num.round());
        assert!(
            gcode.contains(&f_tok_int) || gcode.contains(&format!("F{eff_feed_num:.1}")),
            "{label}: Expected RCT-boosted feed {f_tok_int} in G-code!"
        );

        // Process Health: Optimal green ap, defl <= 22 um, overall Optimal!
        let ph = res.process_health.as_ref().expect("process_health missing");
        let op_h = &ph.ops[0];
        let doc_g = op_h.doc.as_ref().expect("doc gauge missing");
        assert_eq!(
            doc_g.status, "optimal",
            "{label}: HEM ap ({:.2}mm) must be optimal green, got {} ({:?})",
            doc_g.prog_value, doc_g.status, doc_g.note
        );
        assert!(
            op_h.deflection_um <= 22.5,
            "{label}: Expected HEM deflection <= 22.5um, got {:.2}um",
            op_h.deflection_um
        );
        assert_eq!(
            op_h.deflection_status, "optimal",
            "{label}: Expected deflection_status optimal, got {}",
            op_h.deflection_status
        );
        assert_eq!(
            op_h.overall_status, "optimal",
            "{label}: Expected overall_status optimal, got {} ({})",
            op_h.overall_status, op_h.summary_note
        );

        let cycle_s = res.estimated_cycle_seconds.unwrap_or(ph.total_cycle_s);
        println!(
            "[HEM {label}] z_levels={} ap={ap_used:.2}mm ae={} rct={rct_f:.2}x feed={nom_feed_num:.0}->{eff_feed_num:.0}mm/min defl={:.1}um lead_r=[{min_lead_r:.2},{max_lead_r:.2}]mm maxXY=({max_abs_x:.2},{max_abs_y:.2})mm z_retracts={z_retracts} cycle={cycle_s:.1}s",
            levels.len(),
            so_param.value,
            op_h.deflection_um
        );

        if label == "auto reach=45mm" {
            hem_flute_45_mm = ap_used;
            hem_cycle_45_s = cycle_s;

            // Exact 3D verification (plan & gcode modes): 100% watertight & exact volume removed!
            for mode in ["plan", "gcode"] {
                let opts = ExactSessionOptions {
                    mode: Some(mode.to_string()),
                    ..Default::default()
                };
                let mut session = ExactSimSession::from_source(&src, &opts)
                    .expect("ExactSimSession creation failed");
                let n_segs = session.segment_count(0);
                let f_start =
                    parse_exact_frame_binary(&session.eval_frame(0, 0, 0.0, false)).unwrap();
                let f_end =
                    parse_exact_frame_binary(&session.eval_frame(0, n_segs, 0.0, false)).unwrap();
                assert_ne!(
                    f_end.flags & FLAG_WATERTIGHT,
                    0,
                    "{label} [{mode}]: Final 3D solid must be watertight!"
                );
                // Expected outer removed area = 100*80 - (56*36 - (4 - pi)*6^2) = 8000 - 1985.097 = 6014.903 mm²
                // Volume drop at 22mm depth = 132.328 cm³
                let part_area = 56.0 * 36.0 - (4.0 - std::f64::consts::PI) * 36.0;
                let expected_vol_drop = ((100.0 * 80.0 - part_area) * 22.0) / 1000.0;
                let actual_vol_drop = (f_start.volume_cm3 - f_end.volume_cm3) as f64;
                assert!(
                    (actual_vol_drop - expected_vol_drop).abs() <= 1.5,
                    "{label} [{mode}]: Expected Exact 3D volume drop ~{expected_vol_drop:.2}cm³, got {actual_vol_drop:.2}cm³"
                );
            }
        }
    }

    // 1B. Explicit `chip_thinning: false` disables RCT boost cleanly
    let src_no_rct = sus304_22mm_outside_profile_program(45.0, ", strategy: hem, chip_thinning: false");
    let res_no_rct =
        compile_program_full(&src_no_rct, Some("mitsubishi_m80"), None, Some(2711), Some(false), None);
    assert_safety_certified(&src_no_rct, &res_no_rct, "hem chip_thinning=false");
    let recipe_no_rct = res_no_rct
        .auto_defaults_audit
        .as_ref()
        .unwrap()
        .ops[0]
        .resolved_recipe
        .as_ref()
        .unwrap();
    assert_eq!(recipe_no_rct.strategy, "HEM Outside Peel");
    assert!(!recipe_no_rct.rct_active);
    let feed_no_rct = recipe_no_rct.params.iter().find(|p| p.key == "feed").unwrap();
    assert!(feed_no_rct.effective_value.is_none());

    // 1C. Compare against explicit `strategy: conventional`: HEM uses >= 2x flute length and runs faster!
    let src_conv = sus304_22mm_outside_profile_program(45.0, ", strategy: conventional");
    let res_conv =
        compile_program_full(&src_conv, Some("mitsubishi_m80"), None, Some(2712), Some(false), None);
    assert_safety_certified(&src_conv, &res_conv, "conventional reach=45mm");
    let conv_levels = extract_profile_outside_cut_z_levels(&res_conv);
    let conv_ap = 22.0 / (conv_levels.len() as f64);
    let conv_ph = res_conv.process_health.as_ref().unwrap();
    let conv_cycle_s = res_conv.estimated_cycle_seconds.unwrap_or(conv_ph.total_cycle_s);
    println!(
        "[CONVENTIONAL reach=45mm] z_levels={} ap={conv_ap:.2}mm defl={:.1}um cycle={conv_cycle_s:.1}s",
        conv_levels.len(),
        conv_ph.ops[0].deflection_um
    );
    assert!(
        conv_levels.len() >= 5,
        "Conventional SUS304 22mm must stay shallow (>= 5 Z-levels), got {}",
        conv_levels.len()
    );
    assert!(
        hem_flute_45_mm >= conv_ap * 2.0,
        "HEM flute engagement ({hem_flute_45_mm:.2}mm) must be >= 2x conventional ({conv_ap:.2}mm)"
    );
    assert!(
        hem_cycle_45_s < conv_cycle_s,
        "HEM cycle time ({hem_cycle_45_s:.1}s) must be faster than conventional ({conv_cycle_s:.1}s)"
    );
}

#[test]
fn test2_thin_0_25mm_wall_finish_skim_stays_single_pass_full_depth() {
    // Case A: Tight stock (56.5 x 36.5mm vs 56 x 36mm contour => 0.25mm finish skim per side)
    let src_tight = r#"clearnc v1
program "SUS304_Thin_Finish_Skim" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (56.5mm, 36.5mm, 35mm) }
tools {
  tool fin_12 { pocket: 1, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 45mm, reach: 45mm, shank_dia: 12mm, center_cutting: true }
}
contour outer {
  rect center: (0mm, 0mm), size: (56mm, 36mm)
}
setup "Op 1 - Finish Wall" (axis: +Z) {
  workholding { type: vise, grip_z: 10mm, jaw_top_z: -24mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }
  step "Finish 0.25mm Outer Wall" {
    profile_outside { tool: fin_12, contour: outer, z_top: 0mm, z_bottom: -22mm, leave_wall: 0mm, comp_mode: wear }
  }
}
"#;
    let res = compile_program_full(src_tight, Some("mitsubishi_m80"), None, Some(2713), Some(false), None);
    assert_safety_certified(src_tight, &res, "thin 0.25mm finish skim");

    let levels = extract_profile_outside_cut_z_levels(&res);
    assert_eq!(
        levels.len(),
        1,
        "0.25mm wall finish skim must execute in 1 clean full-depth Z-pass, got {} ({levels:?})",
        levels.len()
    );
    assert!(
        (levels[0] - (-22.0)).abs() < 1e-2,
        "Expected full depth -22.0mm, got {}",
        levels[0]
    );

    // Must NOT emit bogus HEM multi-pass radial roughing!
    let hem_leads = count_profile_outside_passes_at_z(&res, levels[0]);
    assert_eq!(
        hem_leads, 0,
        "Thin 0.25mm finish skim must NOT emit HEM roughing passes, got {hem_leads}"
    );
    let recipe = res
        .auto_defaults_audit
        .as_ref()
        .unwrap()
        .ops[0]
        .resolved_recipe
        .as_ref()
        .unwrap();
    assert_eq!(recipe.strategy, "Profile Finish");
    assert!(!recipe.rct_active);
    assert!(
        !recipe.params.iter().any(|p| p.key == "step_over"),
        "Finish skim must NOT auto-inject radial roughing step_over!"
    );

    let ph = res.process_health.as_ref().unwrap();
    assert_eq!(ph.ops[0].overall_status, "optimal");
    assert_eq!(ph.ops[0].doc.as_ref().unwrap().status, "optimal");

    // Case B: Roughing pass (leave_wall: 0.25mm) followed by finish pass (leave_wall: 0mm) on heavy 22mm stock
    let src_two_op = r#"clearnc v1
program "SUS304_Rough_Then_Finish_Skim" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (100mm, 80mm, 35mm) }
tools {
  tool rough_12 { pocket: 1, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 45mm, reach: 45mm, shank_dia: 12mm, center_cutting: true }
  tool fin_12 { pocket: 2, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 45mm, reach: 45mm, shank_dia: 12mm, center_cutting: true }
}
contour outer {
  rect center: (0mm, 0mm), size: (56mm, 36mm), corner_rad: 6mm
}
setup "Op 1 - Rough + Finish" (axis: +Z) {
  workholding { type: vise, grip_z: 10mm, jaw_top_z: -24mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }
  step "Rough Outside" {
    profile_outside { tool: rough_12, contour: outer, z_top: 0mm, z_bottom: -22mm, leave_wall: 0.25mm }
  }
  step "Finish Outside" {
    profile_outside { tool: fin_12, contour: outer, z_top: 0mm, z_bottom: -22mm, leave_wall: 0mm, comp_mode: wear }
  }
}
"#;
    let res2 = compile_program_full(src_two_op, Some("mitsubishi_m80"), None, Some(2714), Some(false), None);
    assert_safety_certified(src_two_op, &res2, "rough + 0.25mm finish pass");
    let audit2 = res2.auto_defaults_audit.as_ref().unwrap();
    let r_rough = audit2.ops[0].resolved_recipe.as_ref().unwrap();
    let r_fin = audit2.ops[1].resolved_recipe.as_ref().unwrap();
    assert_eq!(r_rough.strategy, "HEM Outside Peel + RCT");
    assert_eq!(r_fin.strategy, "Profile Finish");
    assert_eq!(r_fin.z_levels, Some(1), "Post-rough finish skim must be 1 single full-depth pass!");
}

#[test]
fn test3_multi_tool_profile_outside_explicit_and_auto() {
    // 3A. Explicit `tools: [rough_12, finish_6], finish: true` on 16mm SUS304 outside profile
    let src_explicit = r#"clearnc v1
program "SUS304_MultiTool_Profile_Outside" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (100mm, 80mm, 30mm) }
tools {
  tool rough_12 { pocket: 1, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 36mm, reach: 40mm, shank_dia: 12mm, center_cutting: true }
  tool finish_6 { pocket: 2, type: flat_end_mill, dia: 6mm, flutes: 4, flute_len: 20mm, reach: 24mm, shank_dia: 6mm, center_cutting: true }
}
contour outer {
  rect center: (0mm, 0mm), size: (56mm, 36mm), corner_rad: 6mm
}
setup "Op 1 - Multi-Tool Outer" (axis: +Z) {
  workholding { type: vise, grip_z: 10mm, jaw_top_z: -18mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }
  step "Rough & Finish Outer Profile" {
    profile_outside { tools: [rough_12, finish_6], finish: true, contour: outer, z_top: 0mm, z_bottom: -16mm }
  }
}
"#;
    let res = compile_program_full(src_explicit, Some("mitsubishi_m80"), None, Some(2715), Some(false), None);
    assert_safety_certified(src_explicit, &res, "multi-tool explicit profile_outside");

    assert_eq!(
        res.multi_tool_plans.len(),
        1,
        "Expected 1 multi_tool_plans summary for profile_outside"
    );
    let plan = &res.multi_tool_plans[0];
    assert_eq!(plan.boundary, "outer");
    assert!(plan.total_volume_cm3 > 80.0);
    assert!(
        plan.dispatched
            .iter()
            .any(|d| d.tool == "rough_12" && d.role == "hem_rough"),
        "Expected rough_12 dispatched as hem_rough, got {:?}",
        plan.dispatched
    );
    assert!(
        plan.dispatched
            .iter()
            .any(|d| d.tool == "finish_6" && d.role == "finish_wall"),
        "Expected finish_6 dispatched as finish_wall, got {:?}",
        plan.dispatched
    );

    // 3B. `tools: auto, finish: true` with face_63 + rough_12 + finish_6 in crib (skips face_63 cleanly!)
    let src_auto = r#"clearnc v1
program "SUS304_MultiTool_Auto_Profile_Outside" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (100mm, 80mm, 30mm) }
tools {
  tool face_63 { pocket: 1, type: face_mill, dia: 63mm, flutes: 5, reach: 45mm, max_step_over: 65%, material: indexable_carbide }
  tool rough_12 { pocket: 2, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 36mm, reach: 40mm, shank_dia: 12mm, center_cutting: true }
  tool finish_6 { pocket: 3, type: flat_end_mill, dia: 6mm, flutes: 4, flute_len: 20mm, reach: 24mm, shank_dia: 6mm, center_cutting: true }
}
contour outer {
  rect center: (0mm, 0mm), size: (56mm, 36mm), corner_rad: 6mm
}
setup "Op 1 - Auto Multi-Tool Outer" (axis: +Z) {
  workholding { type: vise, grip_z: 10mm, jaw_top_z: -18mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }
  step "Auto Rough & Finish Outer Profile" {
    profile_outside { tools: auto, optimize: balanced, finish: true, contour: outer, z_top: 0mm, z_bottom: -16mm }
  }
}
"#;
    let res_auto = compile_program_full(src_auto, Some("mitsubishi_m80"), None, Some(2716), Some(false), None);
    assert_safety_certified(src_auto, &res_auto, "multi-tool auto profile_outside");
    assert_eq!(res_auto.multi_tool_plans.len(), 1);
    let plan_auto = &res_auto.multi_tool_plans[0];
    assert!(
        plan_auto.skipped.iter().any(|s| s.tool == "face_63"),
        "Expected indexable face_63 skipped cleanly on profile_outside, got {:?}",
        plan_auto.skipped
    );
    assert!(
        plan_auto
            .dispatched
            .iter()
            .any(|d| d.tool == "rough_12" && d.role == "hem_rough"),
        "Expected rough_12 dispatched as hem_rough"
    );
    assert!(
        plan_auto
            .dispatched
            .iter()
            .any(|d| d.tool == "finish_6" && d.role == "finish_wall"),
        "Expected finish_6 dispatched as finish_wall"
    );
}

#[test]
fn test4_validation_guards_and_all_builtin_examples_zero_spurious_warnings() {
    // 4A. Invalid strategy on profile_outside -> invalid_profile_strategy
    let src_bad_strat = sus304_22mm_outside_profile_program(45.0, ", strategy: turbo_spiral");
    let res_bad = compile_program_full(&src_bad_strat, Some("mitsubishi_m80"), None, Some(2717), Some(false), None);
    assert!(!res_bad.ok, "Unknown profile strategy must fail validation!");
    assert!(
        res_bad
            .validation
            .diagnostics
            .iter()
            .any(|d| d.rule == "invalid_profile_strategy"),
        "Expected invalid_profile_strategy diagnostic, got {:?}",
        res_bad.validation.diagnostics
    );

    // 4B. Ambiguous `tool` + `tools` -> multi_tool_ambiguous_tool_field
    let src_ambig = r#"clearnc v1
program "Bad_Ambiguous" { flavor: mill_3axis, units: metric, material: "SUS304" (170 HB) }
stock { form: block, size: (100mm, 80mm, 30mm) }
tools {
  tool rough_12 { pocket: 1, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 36mm, reach: 40mm, center_cutting: true }
}
contour outer { rect center: (0mm, 0mm), size: (60mm, 40mm) }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 10mm, jaw_top_z: -18mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }
  step "Bad" {
    profile_outside { tool: rough_12, tools: [rough_12], contour: outer, z_top: 0mm, z_bottom: -12mm }
  }
}
"#;
    let res_ambig = compile_program_full(src_ambig, None, None, Some(2718), Some(false), None);
    assert!(!res_ambig.ok, "Ambiguous tool + tools must fail validation!");
    assert!(
        res_ambig
            .validation
            .diagnostics
            .iter()
            .any(|d| d.rule == "multi_tool_ambiguous_tool_field"),
        "Expected multi_tool_ambiguous_tool_field, got {:?}",
        res_ambig.validation.diagnostics
    );

    // 4C. Incompatible drill / tap in `tools: [...]` -> multi_tool_incompatible_cutter
    let src_bad_tool = r#"clearnc v1
program "Bad_Cutter" { flavor: mill_3axis, units: metric, material: "SUS304" (170 HB) }
stock { form: block, size: (100mm, 80mm, 30mm) }
tools {
  tool rough_12 { pocket: 1, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 36mm, reach: 40mm, center_cutting: true }
  tool d8 { pocket: 2, type: twist_drill, dia: 8mm, flutes: 2, flute_len: 50mm, reach: 60mm }
  tool tap_m8 { pocket: 3, type: rigid_tap, dia: 8mm, pitch: 1.25mm, flutes: 3, reach: 40mm }
}
contour outer { rect center: (0mm, 0mm), size: (60mm, 40mm) }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 10mm, jaw_top_z: -18mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }
  step "Bad" {
    profile_outside { tools: [rough_12, d8, tap_m8], contour: outer, z_top: 0mm, z_bottom: -12mm }
  }
}
"#;
    let res_bad_tool = compile_program_full(src_bad_tool, None, None, Some(2719), Some(false), None);
    assert!(!res_bad_tool.ok, "Drill/tap in profile_outside tools must fail validation!");
    assert!(
        res_bad_tool
            .validation
            .diagnostics
            .iter()
            .any(|d| d.rule == "multi_tool_incompatible_cutter"),
        "Expected multi_tool_incompatible_cutter, got {:?}",
        res_bad_tool.validation.diagnostics
    );

    // 4D. All 19+ built-in examples compile cleanly with zero spurious warnings!
    let examples_dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("examples");
    let mut entries: Vec<_> = std::fs::read_dir(&examples_dir)
        .expect("read examples/")
        .filter_map(|e| e.ok())
        .map(|e| e.path())
        .filter(|p| p.extension().and_then(|s| s.to_str()) == Some("cnc"))
        .collect();
    entries.sort();
    assert!(
        entries.len() >= 19,
        "Expected at least 19 built-in examples, found {}",
        entries.len()
    );

    for path in entries {
        let src = std::fs::read_to_string(&path).expect("read example");
        let name = path.file_name().unwrap().to_string_lossy().to_string();
        let res = compile_program_full(&src, None, None, Some(2720), Some(false), None);
        assert!(
            res.ok,
            "Built-in example {name} failed to compile:\n{}",
            res.validation.format_human()
        );
        let sim_warns = res
            .simulation
            .as_ref()
            .map(|s| s.all_warnings())
            .unwrap_or_default();
        assert!(
            sim_warns.is_empty(),
            "Built-in example {name} emitted sim physics warnings: {sim_warns:?}"
        );
    }
}

#[test]
fn test5_hem_lead_arcs_compact_envelope_and_corner_wrap_retracts() {
    // 22mm SUS304 100x80 -> 56x36 R8 outside profile:
    // Verifies normalized unit tangents (tight R~3mm lead-in/lead-out arcs, never R66mm),
    // compact open-air envelope around stock, smooth 2-segment corner-wrap linking, and <= 8 Z retracts.
    let src = r#"clearnc v1
program "SUS304_22mm_Outside_Profile_R8_HEM" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (100mm, 80mm, 35mm) }
tools {
  tool rough_12 { pocket: 1, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 45mm, reach: 45mm, shank_dia: 12mm, holder_dia: 40mm, center_cutting: true }
}
contour outer {
  rect center: (0mm, 0mm), size: (56mm, 36mm), corner_rad: 8mm
}
setup "Op 1 - Outside Profile 22mm R8 SUS304" (axis: +Z) {
  workholding { type: vise, grip_z: 10mm, jaw_top_z: -24mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }
  step "1.1 Rough Outside Profile R8" {
    profile_outside { tool: rough_12, contour: outer, z_top: 0mm, z_bottom: -22mm }
  }
}
"#;

    let res = compile_program_full(src, Some("mitsubishi_m80"), None, Some(2721), Some(false), None);
    assert_safety_certified(src, &res, "R8 22mm SUS304 HEM");

    let levels = extract_profile_outside_cut_z_levels(&res);
    assert_eq!(
        levels.len(),
        1,
        "Expected single full-depth 22mm HEM pass for reach=45mm, got {levels:?}"
    );
    let lead_in_count = count_profile_outside_passes_at_z(&res, levels[0]);
    assert!(
        lead_in_count >= 14,
        "Expected >= 14 concentric HEM rings with tangential arc lead-in, got {lead_in_count}"
    );

    let (max_lead_r, min_lead_r, max_abs_x, max_abs_y, z_retracts) =
        inspect_profile_outside_hem_envelope_and_retracts(&res, 2.0);
    let ph = res.process_health.as_ref().expect("process_health missing");
    let cycle_s = res.estimated_cycle_seconds.unwrap_or(ph.total_cycle_s);
    println!(
        "[HEM R8 100x80->56x36] rings={lead_in_count} lead_r=[{min_lead_r:.2},{max_lead_r:.2}]mm maxXY=({max_abs_x:.2},{max_abs_y:.2})mm z_retracts={z_retracts} cycle={cycle_s:.1}s"
    );

    // Every hem_lead_in / hem_lead_out arc radius strictly in [1.5, 6.0] mm
    assert!(
        min_lead_r >= 1.5 - 1e-6 && max_lead_r <= 6.0 + 1e-6,
        "Every hem_lead_in/hem_lead_out arc radius must be in [1.5, 6.0]mm, got [{min_lead_r:.3}, {max_lead_r:.3}]mm"
    );
    // Every move stays strictly inside |x| <= sx/2 + tdia + 15.0 and |y| <= sy/2 + tdia + 15.0
    let max_env_x = 100.0 * 0.5 + 12.0 + 15.0; // 77.0mm
    let max_env_y = 80.0 * 0.5 + 12.0 + 15.0; // 67.0mm
    assert!(
        max_abs_x <= max_env_x + 1e-6,
        "Max |X| ({max_abs_x:.2}mm) exceeded compact envelope {max_env_x:.1}mm"
    );
    assert!(
        max_abs_y <= max_env_y + 1e-6,
        "Max |Y| ({max_abs_y:.2}mm) exceeded compact envelope {max_env_y:.1}mm"
    );
    // Total vertical Z retracts across 4-corner peel + 16 concentric rings <= 8!
    assert!(
        z_retracts <= 8,
        "Expected <= 8 vertical Z retracts across 4-corner + concentric rings pass, got {z_retracts}"
    );

    // Exact 3D watertight check in both plan and gcode modes
    for mode in ["plan", "gcode"] {
        let opts = ExactSessionOptions {
            mode: Some(mode.to_string()),
            ..Default::default()
        };
        let mut session = ExactSimSession::from_source(src, &opts)
            .expect("ExactSimSession creation failed");
        let n_segs = session.segment_count(0);
        let f_end = parse_exact_frame_binary(&session.eval_frame(0, n_segs, 0.0, false)).unwrap();
        assert_ne!(
            f_end.flags & FLAG_WATERTIGHT,
            0,
            "R8 HEM [{mode}]: Final Exact 3D solid must be watertight!"
        );
    }
}

fn split_stage_sus304_plate_program(extra_profile_fields: &str, stage_split_two_ops: bool) -> String {
    // 660x147x20mm SUS304 plate from 668x155x20mm raw block (4mm radial stock per side on Front/Rear,
    // yielding 3 concentric 12% Auto-HEM radial passes per split segment).
    // Stage 1A end clamps hold X = ±260mm; Stage 1B middle strap clamps hold X = 0mm on ±Y edges.
    let steps_block = if stage_split_two_ops {
        format!(
            r#"  step "Stage 1A Clear Front/Rear Spans" {{
    profile_outside {{
      tool: rough_12,
      contour: plate_outer,
      stages: ["1A"],
      sides: ["front", "rear"],
      z_top: 0mm,
      z_bottom: -20mm,
      leave_wall: 0.25mm{extra_profile_fields}
    }}
  }}
  step "Stage 1B Finish Under Stage 1A Clamps (skip_stages 1A)" {{
    profile_outside {{
      tool: rough_12,
      contour: plate_outer,
      skip_stages: ["1A"],
      sides: ["front", "rear"],
      z_top: 0mm,
      z_bottom: -20mm,
      leave_wall: 0.25mm{extra_profile_fields}
    }}
  }}"#
        )
    } else {
        format!(
            r#"  step "Split Stage Front/Rear Outside Profile" {{
    profile_outside {{
      tool: rough_12,
      contour: plate_outer,
      sides: ["front", "rear"],
      z_top: 0mm,
      z_bottom: -20mm,
      leave_wall: 0.25mm{extra_profile_fields}
    }}
  }}"#
        )
    };
    format!(
        r#"clearnc v1
program "SUS304_Split_Stage_Climb_Only" {{
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}}
stock {{ form: block, size: (668mm, 155mm, 20mm) }}
tools {{
  tool rough_12 {{ pocket: 1, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 30mm, reach: 36mm, shank_dia: 12mm, holder_dia: 40mm, center_cutting: true, material: coated_carbide }}
}}
contour plate_outer (coords: centered) {{
  rect center: (0mm, 0mm), size: (660mm, 147mm)
}}
setup "Op 1 - Split Stage SUS304 Plate" (axis: +Z) {{
  workholding {{
    type: strap_clamps
    clamp_clearance: 3.0mm
    blend_overlap: 4.0mm
    stages: [
      stage(name: "1A", keep_out: [
        clamp(name: "end_clamp", edge: "+y", at: 260mm, width: 60mm, bite: 35mm, overhang: 40mm, z_top: 22mm, mirror: [x, y])
      ]),
      stage(name: "1B", keep_out: [
        clamp(name: "mid_clamp", edge: "+y", at: 0mm, width: 60mm, bite: 35mm, overhang: 40mm, z_top: 22mm, mirror: [y])
      ])
    ]
  }}
  datum {{ work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }}
  safety {{ retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }}
{steps_block}
}}
"#
    )
}

/// Inspect horizontal linear cutting passes (`|dx| > 20mm`, `|dy| < 0.5mm`, `z < -0.1mm`, excluding
/// open-air return repositions) on Front (`y < -70`) and Rear (`y > 70`) edges.
/// Returns `(front_neg_x, front_pos_x, rear_pos_x, rear_neg_x)`.
fn count_front_rear_x_cut_directions(res: &clearnc::CompileResult) -> (usize, usize, usize, usize) {
    let plan = res.motion_plan.as_ref().expect("motion_plan missing");
    let mut cur_x = 0.0_f64;
    let mut cur_y = 0.0_f64;
    let mut cur_z = 100.0_f64;
    let mut front_neg_x = 0usize;
    let mut front_pos_x = 0usize;
    let mut rear_pos_x = 0usize;
    let mut rear_neg_x = 0usize;

    for mv in &plan.setups[0].moves {
        let nx = mv.x.unwrap_or(cur_x);
        let ny = mv.y.unwrap_or(cur_y);
        let nz = mv.z.unwrap_or(cur_z);

        let is_open_air_repo = mv
            .meta
            .get("open_air_reposition")
            .and_then(|v| v.as_bool())
            .unwrap_or(false)
            || mv
                .meta
                .get("hem_reposition")
                .and_then(|v| v.as_bool())
                .unwrap_or(false);

        if mv.op_kind == "profile_outside" && mv.kind == "linear" && nz < -0.1 && cur_z < -0.1 {
            let dx = nx - cur_x;
            let dy = ny - cur_y;
            if is_open_air_repo {
                // Any open-air reposition move MUST stay strictly outside raw stock (in X or Y)!
                let outside_x = nx.abs() >= 668.0 * 0.5 + 6.0 + 1.4
                    && cur_x.abs() >= 668.0 * 0.5 + 6.0 + 1.4;
                let outside_y = ny.abs() >= 155.0 * 0.5 + 6.0 + 1.4;
                assert!(
                    outside_x || outside_y,
                    "Open-air reposition move ({cur_x:.2}, {cur_y:.2}) -> ({nx:.2}, {ny:.2}) is not strictly outside stock!"
                );
            } else if dx.abs() > 20.0 && dy.abs() < 0.5 {
                if ny < -70.0 {
                    if dx < 0.0 {
                        front_neg_x += 1;
                    } else {
                        front_pos_x += 1;
                    }
                } else if ny > 70.0 {
                    if dx > 0.0 {
                        rear_pos_x += 1;
                    } else {
                        rear_neg_x += 1;
                    }
                }
            }
        }

        cur_x = nx;
        cur_y = ny;
        cur_z = nz;
    }
    (front_neg_x, front_pos_x, rear_pos_x, rear_neg_x)
}

#[test]
fn test6_split_stage_sus304_auto_hem_defaults_to_strict_one_way_climb_only() {
    // Split-stage SUS304 660x147x20 plate, middle strap clamps, `sides: ["front", "rear"]`,
    // `step_down: 22mm`, NO `climb_only: true` and NO `strategy: hem` — tested both as automatic
    // 2-stage split AND with explicit `stages: ["1A"]` + `skip_stages: ["1A"]`!
    for (label, two_ops) in [
        ("auto 2-stage split SUS304 Auto-HEM", false),
        ("explicit skip_stages 1A SUS304 Auto-HEM", true),
    ] {
        let src = split_stage_sus304_plate_program(", step_down: 22mm", two_ops);
        let res = compile_program_full(&src, Some("mitsubishi_m80"), None, Some(2730), Some(false), None);
        assert_safety_certified(&src, &res, label);

        // Verify Auto-HEM activated automatically (without explicit `strategy: hem`)
        let audit = res.auto_defaults_audit.as_ref().expect("auto_defaults_audit missing");
        let recipe = audit
            .ops
            .iter()
            .find_map(|o| o.resolved_recipe.as_ref())
            .expect("resolved_recipe missing");
        assert!(
            recipe.strategy.contains("HEM"),
            "{label}: Expected Auto-HEM to activate on deep SUS304 split profile_outside, got '{}'",
            recipe.strategy
        );
        assert!(recipe.rct_active, "{label}: Expected RCT active under Auto-HEM");

        // Every single cutting pass on Front moves strictly -X (Right->Left, climb) and
        // every single cutting pass on Rear moves strictly +X (Left->Right, climb) — ZERO conventional returns!
        let (front_neg, front_pos, rear_pos, rear_neg) = count_front_rear_x_cut_directions(&res);
        println!(
            "[{label}] front_climb(-X)={front_neg} front_conv(+X)={front_pos} rear_climb(+X)={rear_pos} rear_conv(-X)={rear_neg}"
        );
        assert!(
            front_neg >= 10,
            "{label}: Expected multiple climb (-X) cutting passes on Front edges, got {front_neg}"
        );
        assert!(
            rear_pos >= 10,
            "{label}: Expected multiple climb (+X) cutting passes on Rear edges, got {rear_pos}"
        );
        assert_eq!(
            front_pos, 0,
            "{label}: Auto-HEM split SUS304 Front edges must have ZERO conventional (+X) return cuts, got {front_pos}"
        );
        assert_eq!(
            rear_neg, 0,
            "{label}: Auto-HEM split SUS304 Rear edges must have ZERO conventional (-X) return cuts, got {rear_neg}"
        );
    }
}

#[test]
fn test7_split_stage_sus304_conventional_shallow_auto_climb_only_work_hardening() {
    // Split-stage SUS304 conventional shallow (`strategy: conventional`, `step_down: 2mm`, NO `climb_only`):
    // Must stay 100% one-way climb-only automatically due to work-hardening stainless steel!
    let src = split_stage_sus304_plate_program(", strategy: conventional, step_down: 2mm", false);
    let res = compile_program_full(&src, Some("mitsubishi_m80"), None, Some(2731), Some(false), None);
    assert_safety_certified(&src, &res, "split-stage SUS304 conventional work-hardening climb-only");

    let (front_neg, front_pos, rear_pos, rear_neg) = count_front_rear_x_cut_directions(&res);
    println!(
        "[Split SUS304 Conventional 2mm] front_climb(-X)={front_neg} front_conv(+X)={front_pos} rear_climb(+X)={rear_pos} rear_conv(-X)={rear_neg}"
    );
    assert!(
        front_neg >= 20,
        "Expected multiple shallow climb (-X) passes on Front edges, got {front_neg}"
    );
    assert!(
        rear_pos >= 20,
        "Expected multiple shallow climb (+X) passes on Rear edges, got {rear_pos}"
    );
    assert_eq!(
        front_pos, 0,
        "Work-hardening SUS304 split Front edges must have ZERO conventional (+X) cuts, got {front_pos}"
    );
    assert_eq!(
        rear_neg, 0,
        "Work-hardening SUS304 split Rear edges must have ZERO conventional (-X) cuts, got {rear_neg}"
    );
}

#[test]
fn test8_split_stage_sus304_explicit_zigzag_opt_out_honored() {
    // Explicit opt-out via `climb_only: false` AND via `pattern: zigzag` must honor bidirectional zig-zag!
    for (label, opt_out) in [
        ("climb_only: false", ", strategy: conventional, step_down: 4mm, climb_only: false"),
        ("pattern: zigzag", ", strategy: conventional, step_down: 4mm, pattern: zigzag"),
    ] {
        let src = split_stage_sus304_plate_program(opt_out, false);
        let res = compile_program_full(&src, Some("mitsubishi_m80"), None, Some(2732), Some(false), None);
        assert!(
            res.ok,
            "{label}: Compile failed:\n{}",
            res.validation.format_human()
        );
        let (front_neg, front_pos, rear_pos, rear_neg) = count_front_rear_x_cut_directions(&res);
        println!(
            "[Split SUS304 Opt-Out {label}] front(-X)={front_neg} front(+X)={front_pos} rear(+X)={rear_pos} rear(-X)={rear_neg}"
        );
        assert!(
            front_neg > 0 && front_pos > 0,
            "{label}: Expected bidirectional (-X and +X) cuts on Front edges, got -X={front_neg}, +X={front_pos}"
        );
        assert!(
            rear_pos > 0 && rear_neg > 0,
            "{label}: Expected bidirectional (+X and -X) cuts on Rear edges, got +X={rear_pos}, -X={rear_neg}"
        );
    }
}
