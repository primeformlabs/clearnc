//! Comprehensive regression suite for ClearNC v0.25.6:
//! Deep-Flute HEM Side-Facing & End-Mill Bottom-Tip Wear Protection.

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

fn frame_max_z(frame: &clearnc::exact_session::DecodedExactFrame) -> f64 {
    let mut max_z = f64::NEG_INFINITY;
    for t in 0..(frame.tri_count as usize) {
        let b = t * 27;
        for off in [2usize, 11, 20] {
            max_z = max_z.max(frame.tri_data[b + off] as f64);
        }
    }
    max_z
}

fn sus304_facing_program(tool_reach_mm: f64, face_extra: &str) -> String {
    format!(
        r#"clearnc v1
program "SUS304_LBracket_TopFace_HEM" {{
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}}
params {{
  base_alw = 10.0mm
  face_fin = 0.8mm
}}
stock {{ form: block, size: (110mm, 80mm, 45mm) }}
tools {{
  tool rough_12 {{ pocket: 1, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 44mm, reach: {tool_reach_mm:.1}mm, shank_dia: 12mm, holder_dia: 40mm, center_cutting: true }}
}}
setup "Op 1 - Face Top" (axis: +Z) {{
  workholding {{ type: vise, grip_z: 10mm, jaw_top_z: -24mm }}
  datum {{ work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }}
  safety {{ retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }}
  step "1.1 Face Top Stock (9.20mm SUS304)" {{
    face_mill {{ tool: rough_12, from_z: base_alw, to_z: face_fin{face_extra} }}
  }}
}}
"#
    )
}

fn extract_face_mill_cut_z_levels(res: &clearnc::CompileResult, from_z: f64) -> Vec<f64> {
    let plan = res.motion_plan.as_ref().expect("motion_plan missing");
    let mut levels: Vec<f64> = Vec::new();
    let mut cur_z = 100.0_f64;
    for mv in &plan.setups[0].moves {
        if let Some(z) = mv.z {
            cur_z = z;
        }
        let is_micro_lift = mv.meta.get("micro_lift").and_then(|v| v.as_bool()).unwrap_or(false)
            || mv.meta.get("reposition_chord").and_then(|v| v.as_bool()).unwrap_or(false);
        if mv.op_kind == "face_mill"
            && mv.kind == "linear"
            && !is_micro_lift
            && (mv.x.is_some() || mv.y.is_some())
            && cur_z < from_z - 1e-4
        {
            if !levels.iter().any(|&z| (z - cur_z).abs() < 1e-3) {
                levels.push(cur_z);
            }
        }
    }
    levels.sort_by(|a, b| b.partial_cmp(a).unwrap());
    levels
}

#[test]
fn sus304_9_2mm_explicit_75pct_fires_tip_wear_warning_and_stays_safe() {
    let src = sus304_facing_program(50.0, ", step_over: 75%");
    let res = compile_program_full(&src, Some("mitsubishi_m80"), None, Some(2561), Some(false), None);
    assert!(res.ok, "Compile failed:\n{}", res.validation.format_human());

    // Must keep safe shallow conventional step-down (never overload 75% radial cut!)
    let levels = extract_face_mill_cut_z_levels(&res, 10.0);
    assert!(
        levels.len() >= 5,
        "75% radial cut in SUS304 must stay safe shallow conventional (>= 5 Z-levels), got {} ({levels:?})",
        levels.len()
    );
    let ap_used = 9.20 / (levels.len() as f64);
    assert!(
        ap_used <= 2.0 + 1e-4,
        "75% radial cut must not exceed conventional SUS304 ap cap, got {ap_used:.2}mm"
    );

    // Must emit the plain-machinist bottom-tip wear advisory warning!
    let tip_warn = res
        .validation
        .diagnostics
        .iter()
        .find(|i| i.severity == Severity::Warning && i.rule == "endmill_tip_wear_shallow_facing")
        .unwrap_or_else(|| {
            panic!(
                "Expected endmill_tip_wear_shallow_facing warning on 75% shallow facing! Diagnostics:\n{}",
                res.validation.format_human()
            )
        });
    assert!(
        tip_warn.code.starts_with("CNC-W"),
        "Expected CNC-W* code, got {}",
        tip_warn.code
    );
    assert!(
        tip_warn.message.contains("Bottom-tip wear risk")
            && tip_warn.message.contains("44mm")
            && tip_warn.message.contains("75%"),
        "Unexpected warning text: {}",
        tip_warn.message
    );

    // Must NOT falsely switch recipe to HEM when step_over: 75% is explicit
    let audit = res.auto_defaults_audit.as_ref().expect("auto_defaults_audit missing");
    let recipe = audit.ops[0]
        .resolved_recipe
        .as_ref()
        .expect("resolved_recipe missing");
    assert_eq!(recipe.strategy, "Face Mill");
    assert!(!recipe.rct_active);

    let ph = res.process_health.as_ref().expect("process_health missing");
    let op_h = &ph.ops[0];
    let sim_cycle_s = res.estimated_cycle_seconds.unwrap_or(ph.total_cycle_s);
    println!(
        "[BEFORE 75% conventional] z_levels={} ap={ap_used:.2}mm flute_used={:.1}% defl={:.1}um cycle={sim_cycle_s:.1}s",
        levels.len(),
        (ap_used / 44.0) * 100.0,
        op_h.deflection_um
    );
}

#[test]
fn sus304_9_2mm_omitted_step_over_auto_hem_single_and_two_pass_with_rct_and_exact3d() {
    // Case A: reach 48mm -> picks 1 single full-depth 9.20mm pass!
    // Case B: reach 55mm -> long stickout Euler-Bernoulli coupling picks 2 clean 4.60mm passes!
    for (reach_mm, expected_max_z_levels, min_ap_mm) in [(48.0_f64, 1usize, 9.15_f64), (55.0_f64, 2usize, 4.55_f64)] {
        let src = sus304_facing_program(reach_mm, "");
        let res = compile_program_full(&src, Some("mitsubishi_m80"), None, Some(2562), Some(false), None);
        assert!(res.ok, "reach={reach_mm}: Compile failed:\n{}", res.validation.format_human());

        // 1. ZERO endmill_tip_wear_shallow_facing warnings!
        let tip_warns: Vec<_> = res
            .validation
            .diagnostics
            .iter()
            .filter(|i| i.rule == "endmill_tip_wear_shallow_facing")
            .collect();
        assert!(
            tip_warns.is_empty(),
            "reach={reach_mm}: HEM side-facing must emit 0 tip-wear warnings, got {tip_warns:?}"
        );

        // 2. ZERO simulation collisions (CNC-SIM01..09) & ZERO CNC-SIM05 engagement spikes!
        let sim = res.simulation.as_ref().expect("simulation missing");
        assert!(
            sim.collisions.is_empty(),
            "reach={reach_mm}: Expected 0 collisions, got {:?}",
            sim.collisions
        );
        let sim_warns = sim.all_warnings();
        assert!(
            sim_warns.is_empty(),
            "reach={reach_mm}: Expected 0 sim physics warnings (CNC-SIM05..08), got {sim_warns:?}"
        );

        // 3. Deep axial engagement (1 pass at 9.20mm or 2 passes at 4.60mm) + 12-15% radial step-over
        let levels = extract_face_mill_cut_z_levels(&res, 10.0);
        assert!(
            !levels.is_empty() && levels.len() <= expected_max_z_levels,
            "reach={reach_mm}: Expected <= {expected_max_z_levels} Z-levels, got {} ({levels:?})",
            levels.len()
        );
        let ap_used = 9.20 / (levels.len() as f64);
        assert!(
            ap_used >= min_ap_mm,
            "reach={reach_mm}: Expected ap >= {min_ap_mm:.2}mm, got {ap_used:.2}mm"
        );
        assert!(
            (*levels.last().unwrap() - 0.80).abs() < 1e-3,
            "reach={reach_mm}: Final Z level must reach 0.80mm, got {:?}",
            levels.last()
        );

        // 4. ResolvedOpRecipe: "HEM Side-Facing + RCT", rct_active == true, effective_value feed!
        let audit = res.auto_defaults_audit.as_ref().expect("auto_defaults_audit missing");
        let op_audit = &audit.ops[0];
        let recipe = op_audit.resolved_recipe.as_ref().expect("resolved_recipe missing");
        assert_eq!(recipe.strategy, "HEM Side-Facing + RCT");
        assert!(recipe.rct_active, "Expected rct_active == true");
        let rct_f = recipe.rct_factor.expect("rct_factor missing");
        assert!(
            rct_f >= 1.30 && rct_f <= 1.60,
            "Expected RCT factor in [1.30, 1.60], got {rct_f}"
        );
        assert_eq!(recipe.z_levels, Some(levels.len() as u32));
        let feed_param = recipe.params.iter().find(|p| p.key == "feed").expect("feed param");
        assert!(
            feed_param.effective_value.is_some(),
            "Expected RCT-boosted effective_value on feed param: {feed_param:?}"
        );
        let so_param = recipe
            .params
            .iter()
            .find(|p| p.key == "step_over")
            .expect("step_over param");
        assert!(
            so_param.value.starts_with("12%")
                || so_param.value.starts_with("13%")
                || so_param.value.starts_with("14%")
                || so_param.value.starts_with("15%"),
            "Expected 12-15% auto step_over for SUS304 HEM side-facing, got {}",
            so_param.value
        );

        // 5. Verify climb-only outside-in side-peel motion plan & RCT feed boost + micro-lift returns!
        let plan = res.motion_plan.as_ref().expect("motion_plan missing");
        let mut cur_x = 0.0_f64;
        let mut cur_y = 0.0_f64;
        let mut cur_z = 100.0_f64;
        let mut cut_strokes = 0usize;
        let mut micro_lift_returns = 0usize;
        let mut cut_feeds: Vec<f64> = Vec::new();
        let mut repo_feeds: Vec<f64> = Vec::new();
        let mut last_cut_y: Option<f64> = None;
        let mut prev_lvl_z = 100.0_f64;

        for mv in &plan.setups[0].moves {
            let nx = mv.x.unwrap_or(cur_x);
            let ny = mv.y.unwrap_or(cur_y);
            let nz = mv.z.unwrap_or(cur_z);

            if mv.op_kind == "face_mill" {
                let is_hem_cut = mv
                    .meta
                    .get("hem_side_face")
                    .and_then(|v| v.as_bool())
                    .unwrap_or(false);
                let is_repo = mv
                    .meta
                    .get("reposition_chord")
                    .and_then(|v| v.as_bool())
                    .unwrap_or(false);

                // Every Z-drop into cutting depth must occur strictly in open air outside stock X!
                if mv.kind == "linear" && nz < cur_z - 0.1 && nz < 10.0 {
                    assert!(
                        cur_x.abs() >= 55.0 + 6.0 - 1e-3,
                        "reach={reach_mm}: Z-drop at X={cur_x:.2} must be in open air outside +/-61mm!"
                    );
                }

                if is_hem_cut {
                    cut_strokes += 1;
                    // True climb along +X (moving from -X to +X, stepping Y from +Y down to -Y!)
                    assert!(
                        nx > cur_x + 50.0,
                        "reach={reach_mm}: Expected unidirectional +X climb cut, got X {cur_x:.2} -> {nx:.2}"
                    );
                    if (nz - prev_lvl_z).abs() < 1e-3 {
                        if let Some(py) = last_cut_y {
                            assert!(
                                ny < py - 0.5,
                                "reach={reach_mm}: Expected monotonic +Y -> -Y climb step-over, got {py:.2} -> {ny:.2}"
                            );
                        }
                    }
                    prev_lvl_z = nz;
                    last_cut_y = Some(ny);
                    if let Some(f) = mv.feed {
                        cut_feeds.push(f);
                    }
                }
                if is_repo {
                    micro_lift_returns += 1;
                    if let Some(f) = mv.feed {
                        repo_feeds.push(f);
                    }
                }
            }

            cur_x = nx;
            cur_y = ny;
            cur_z = nz;
        }

        assert!(
            cut_strokes >= 40,
            "reach={reach_mm}: Expected >= 40 climb side-peel slices across 80mm stock at 14% D, got {cut_strokes}"
        );
        assert!(
            micro_lift_returns >= cut_strokes,
            "reach={reach_mm}: Expected fast micro-lift returns between slices, got {micro_lift_returns}"
        );
        let min_cut_f = cut_feeds.iter().copied().fold(f64::INFINITY, f64::min);
        let min_repo_f = repo_feeds.iter().copied().fold(f64::INFINITY, f64::min);
        assert!(
            min_repo_f >= 3000.0 - 1e-3,
            "reach={reach_mm}: Expected reposition_feed >= 3000 mm/min, got {min_repo_f}"
        );

        // Verify RCT-boosted feed actually appears in emitted G-code!
        let gcode = extract_gcode_text(&res);
        let f_token = format!("F{:.0}", min_cut_f.round());
        assert!(
            gcode.contains(&f_token) || gcode.contains(&format!("F{min_cut_f:.1}")),
            "reach={reach_mm}: Expected RCT cutting feed {min_cut_f} in G-code"
        );

        // 6. Process Health: deep HEM ap must be GREEN optimal (NOT falsely flagged as risk/aggressive!)
        let ph = res.process_health.as_ref().expect("process_health missing");
        let op_h = &ph.ops[0];
        let doc_g = op_h.doc.as_ref().expect("doc_gauge missing");
        assert_eq!(
            doc_g.status, "optimal",
            "reach={reach_mm}: HEM deep ap ({:.2}mm) must be optimal in process_health, got {} ({:?})",
            doc_g.prog_value, doc_g.status, doc_g.note
        );
        assert_eq!(
            op_h.deflection_status, "optimal",
            "reach={reach_mm}: HEM deflection ({:.1}um) must be optimal (<= 25um)",
            op_h.deflection_um
        );
        assert_eq!(
            op_h.overall_status, "optimal",
            "reach={reach_mm}: HEM overall health must be optimal, got {} ({})",
            op_h.overall_status, op_h.summary_note
        );

        // 7. Exact 3D verification (BOTH plan & gcode modes): 100% full top face cleared to to_z=0.80mm!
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
                "reach={reach_mm} [{mode}]: Final faced solid must be watertight!"
            );

            // Check max Z of all vertices on machined top face (stock top started at +10.0mm, must now be 0.80mm!)
            let max_z = frame_max_z(&f_end);
            assert!(
                (max_z - 0.80).abs() <= 0.02,
                "reach={reach_mm} [{mode}]: Expected 100% top face cleared cleanly to Z=0.80mm, got max_z={max_z:.4}mm!"
            );

            // Check exact volume removed: 110mm * 80mm * 9.20mm = 80.96 cm3
            let expected_vol_drop = 110.0 * 80.0 * 9.20 / 1000.0;
            let actual_vol_drop = (f_start.volume_cm3 - f_end.volume_cm3) as f64;
            assert!(
                (actual_vol_drop - expected_vol_drop).abs() <= 0.5,
                "reach={reach_mm} [{mode}]: Expected volume drop {expected_vol_drop:.2}cm3, got {actual_vol_drop:.2}cm3"
            );
        }

        let cycle_s = res.estimated_cycle_seconds.unwrap_or(ph.total_cycle_s);
        println!(
            "[AFTER HEM reach={reach_mm:.0}mm] z_levels={} ap={ap_used:.2}mm flute_used={:.1}% cut_feed={min_cut_f:.0}mm/min (RCT {rct_f:.2}x) defl={:.1}um cycle={cycle_s:.1}s",
            levels.len(),
            (ap_used / 44.0) * 100.0,
            op_h.deflection_um
        );
    }
}

#[test]
fn explicit_strategy_hem_conventional_and_validation_guards() {
    // 1. Explicit `strategy: hem` works on solid endmill
    let src_hem = sus304_facing_program(48.0, ", strategy: hem");
    let res_hem =
        compile_program_full(&src_hem, Some("mitsubishi_m80"), None, Some(2563), Some(false), None);
    assert!(res_hem.ok, "strategy: hem failed:\n{}", res_hem.validation.format_human());
    let recipe = res_hem
        .auto_defaults_audit
        .as_ref()
        .unwrap()
        .ops[0]
        .resolved_recipe
        .as_ref()
        .unwrap();
    assert_eq!(recipe.strategy, "HEM Side-Facing + RCT");
    assert_eq!(recipe.z_levels, Some(1));

    // 2. Explicit `strategy: conventional` keeps conventional facing (no HEM)
    let src_conv = sus304_facing_program(48.0, ", strategy: conventional");
    let res_conv = compile_program_full(
        &src_conv,
        Some("mitsubishi_m80"),
        None,
        Some(2564),
        Some(false),
        None,
    );
    assert!(
        res_conv.ok,
        "strategy: conventional failed:\n{}",
        res_conv.validation.format_human()
    );
    let recipe_c = res_conv
        .auto_defaults_audit
        .as_ref()
        .unwrap()
        .ops[0]
        .resolved_recipe
        .as_ref()
        .unwrap();
    assert_eq!(recipe_c.strategy, "Face Mill");
    assert!(!recipe_c.rct_active);

    // 3. Invalid strategy string produces blocking CNC-U12 error
    let src_bad = sus304_facing_program(48.0, ", strategy: spiral_magic");
    let res_bad =
        compile_program_full(&src_bad, Some("mitsubishi_m80"), None, Some(2565), Some(false), None);
    assert!(!res_bad.ok, "Invalid face_mill strategy must fail validation");
    assert!(
        res_bad
            .validation
            .diagnostics
            .iter()
            .any(|i| i.severity == Severity::Error && i.rule == "invalid_face_mill_strategy"),
        "Expected invalid_face_mill_strategy error, got:\n{}",
        res_bad.validation.format_human()
    );

    // 4. `strategy: hem` with indexable `face_63` emits advisory warning and stays conventional
    let src_idx_hem = r#"clearnc v1
program "Indexable_HEM_Advisory" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (110mm, 80mm, 45mm) }
tools {
  tool face_63 { pocket: 1, type: face_mill, dia: 63mm, flutes: 5, reach: 45mm, max_step_over: 60%, material: indexable_carbide }
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 10mm, jaw_top_z: -24mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }
  step "Face Top" {
    face_mill { tool: face_63, from_z: 10.0mm, to_z: 0.8mm, strategy: hem }
  }
}
"#;
    let res_idx = compile_program_full(
        src_idx_hem,
        Some("mitsubishi_m80"),
        None,
        Some(2566),
        Some(false),
        None,
    );
    assert!(res_idx.ok, "Indexable HEM advisory must be non-blocking warning");
    assert!(
        res_idx
            .validation
            .diagnostics
            .iter()
            .any(|i| i.severity == Severity::Warning
                && i.rule == "face_mill_hem_requires_solid_endmill"),
        "Expected face_mill_hem_requires_solid_endmill advisory, got:\n{}",
        res_idx.validation.format_human()
    );
    let idx_recipe = res_idx
        .auto_defaults_audit
        .as_ref()
        .unwrap()
        .ops[0]
        .resolved_recipe
        .as_ref()
        .unwrap();
    assert_eq!(idx_recipe.strategy, "Face Mill");
}

#[test]
fn indexable_face_63_and_shallow_endmill_skim_trigger_zero_tip_wear_warnings() {
    // 1. Indexable `face_63` facing 9.20mm SUS304 -> stays conventional 60% step-over, 0 tip-wear warnings!
    let src_face63 = r#"clearnc v1
program "SUS304_Face63_Thick" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (110mm, 80mm, 45mm) }
tools {
  tool face_63 { pocket: 1, type: face_mill, dia: 63mm, flutes: 5, reach: 45mm, max_step_over: 60%, material: indexable_carbide }
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 10mm, jaw_top_z: -24mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }
  step "Face Top with face_63" {
    face_mill { tool: face_63, from_z: 10.0mm, to_z: 0.8mm }
  }
}
"#;
    let res_f63 = compile_program_full(
        src_face63,
        Some("mitsubishi_m80"),
        None,
        Some(2567),
        Some(false),
        None,
    );
    assert!(res_f63.ok, "face_63 failed:\n{}", res_f63.validation.format_human());
    assert!(
        !res_f63
            .validation
            .diagnostics
            .iter()
            .any(|i| i.rule == "endmill_tip_wear_shallow_facing"),
        "Indexable face_63 must NEVER trigger endmill_tip_wear_shallow_facing!"
    );
    let f63_recipe = res_f63
        .auto_defaults_audit
        .as_ref()
        .unwrap()
        .ops[0]
        .resolved_recipe
        .as_ref()
        .unwrap();
    assert_eq!(f63_recipe.strategy, "Face Mill");
    let f63_so = f63_recipe
        .params
        .iter()
        .find(|p| p.key == "step_over")
        .expect("step_over");
    assert!(
        f63_so.value.starts_with("60%"),
        "Expected face_63 to stay at 60% step-over, got {}",
        f63_so.value
    );

    // 2. Shallow 0.8mm endmill finish skim -> 0 tip-wear warnings, optimal health!
    let src_skim = r#"clearnc v1
program "SUS304_Endmill_FinishSkim" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (110mm, 80mm, 45mm) }
tools {
  tool rough_12 { pocket: 1, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 44mm, reach: 48mm, shank_dia: 12mm, center_cutting: true }
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 10mm, jaw_top_z: -24mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }
  step "Finish Skim 0.80mm" {
    face_mill { tool: rough_12, from_z: 0.80mm, to_z: 0mm, step_over: 70% }
  }
}
"#;
    let res_skim = compile_program_full(
        src_skim,
        Some("mitsubishi_m80"),
        None,
        Some(2568),
        Some(false),
        None,
    );
    assert!(res_skim.ok, "Finish skim failed:\n{}", res_skim.validation.format_human());
    assert!(
        !res_skim
            .validation
            .diagnostics
            .iter()
            .any(|i| i.rule == "endmill_tip_wear_shallow_facing"),
        "Shallow 0.8mm finish skim must NEVER trigger endmill_tip_wear_shallow_facing!"
    );
    let ph_skim = res_skim.process_health.as_ref().unwrap();
    let doc_skim = ph_skim.ops[0].doc.as_ref().unwrap();
    assert_eq!(
        doc_skim.status, "optimal",
        "0.80mm finish skim with solid endmill must stay optimal, got {} ({:?})",
        doc_skim.status, doc_skim.note
    );
}

#[test]
fn auto_defaults_step_down_coupled_preview_matches_hem_and_conventional_1to1() {
    // When user specifies explicit step_down alongside step_over: 14%, stripping step_down
    // must preview deep HEM ap; alongside step_over: 75%, stripping step_down must preview safe shallow ap!
    let src_hem = sus304_facing_program(48.0, ", step_over: 14%, step_down: 1.5mm");
    let res_hem =
        compile_program_full(&src_hem, Some("mitsubishi_m80"), None, Some(2569), Some(false), None);
    assert!(res_hem.ok);
    let sd_diff_hem = res_hem
        .auto_defaults_audit
        .as_ref()
        .unwrap()
        .ops[0]
        .explicit_diffs
        .iter()
        .find(|d| d.key == "step_down")
        .expect("step_down diff missing");
    assert!(
        sd_diff_hem.auto_value.contains("9.2"),
        "Expected context-coupled step_down auto preview 9.2mm for 14% HEM, got {}",
        sd_diff_hem.auto_value
    );

    let src_conv = sus304_facing_program(50.0, ", step_over: 75%, step_down: 1.5mm");
    let res_conv = compile_program_full(
        &src_conv,
        Some("mitsubishi_m80"),
        None,
        Some(2570),
        Some(false),
        None,
    );
    assert!(res_conv.ok);
    let sd_diff_conv = res_conv
        .auto_defaults_audit
        .as_ref()
        .unwrap()
        .ops[0]
        .explicit_diffs
        .iter()
        .find(|d| d.key == "step_down")
        .expect("step_down diff missing");
    assert!(
        !sd_diff_conv.auto_value.contains("9.2"),
        "Context-coupled step_down preview for 75% step_over must NOT suggest 9.2mm HEM depth, got {}",
        sd_diff_conv.auto_value
    );
}

#[test]
fn all_builtin_examples_trigger_zero_spurious_hem_or_tip_wear_warnings() {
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
        let res = compile_program_full(&src, None, None, Some(2571), Some(false), None);
        assert!(
            res.ok,
            "Built-in example {name} failed to compile:\n{}",
            res.validation.format_human()
        );
        let spurious: Vec<_> = res
            .validation
            .diagnostics
            .iter()
            .filter(|i| {
                matches!(
                    i.rule.as_str(),
                    "endmill_tip_wear_shallow_facing" | "face_mill_hem_requires_solid_endmill"
                )
            })
            .collect();
        assert!(
            spurious.is_empty(),
            "Built-in example {name} emitted spurious HEM/tip-wear warnings: {spurious:?}"
        );
    }
}
