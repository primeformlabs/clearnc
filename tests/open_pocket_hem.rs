//! Comprehensive regression suite for ClearNC v0.25.7:
//! Open-Pocket Deep-Flute HEM Physics, Unified Distributed-Flute Deflection & Open-Air Entry.

use clearnc::compile_program_full;
use clearnc::exact_session::{
    parse_exact_frame_binary, ExactSessionOptions, ExactSimSession, FLAG_WATERTIGHT,
};

fn extract_pocket_z_levels(res: &clearnc::CompileResult, z_top: f64) -> Vec<f64> {
    let mp = res.motion_plan.as_ref().expect("motion_plan missing");
    let mut levels: Vec<f64> = Vec::new();
    let mut cur_x = 0.0_f64;
    let mut cur_y = 0.0_f64;
    let mut cur_z = 100.0_f64;
    for mv in &mp.setups[0].moves {
        let nx = mv.x.unwrap_or(cur_x);
        let ny = mv.y.unwrap_or(cur_y);
        let nz = mv.z.unwrap_or(cur_z);
        let xy = (nx - cur_x).hypot(ny - cur_y);
        let dz = (nz - cur_z).abs();
        let is_micro_lift = mv.meta.get("micro_lift").and_then(|v| v.as_bool()) == Some(true)
            || mv.meta.get("micro_lift_reentry").and_then(|v| v.as_bool()) == Some(true);
        if mv.op_kind == "pocket"
            && matches!(mv.kind.as_str(), "linear" | "arc_cw" | "arc_ccw")
            && !is_micro_lift
            && xy > 0.2
            && dz < 1e-4
            && nz < z_top - 1e-4
        {
            let zr = (nz * 1000.0).round() / 1000.0;
            if !levels.iter().any(|&z| (z - zr).abs() < 0.005) {
                levels.push(zr);
            }
        }
        cur_x = nx;
        cur_y = ny;
        cur_z = nz;
    }
    levels.sort_by(|a, b| b.partial_cmp(a).unwrap());
    levels
}

fn count_helical_plunge_arcs(res: &clearnc::CompileResult) -> usize {
    let mp = res.motion_plan.as_ref().expect("motion_plan missing");
    let mut cur_z = 100.0_f64;
    let mut count = 0usize;
    for mv in &mp.setups[0].moves {
        let nz = mv.z.unwrap_or(cur_z);
        if mv.op_kind == "pocket"
            && matches!(mv.kind.as_str(), "arc_cw" | "arc_ccw")
            && nz < cur_z - 0.01
        {
            count += 1;
        }
        cur_z = nz;
    }
    count
}

fn sus304_base_a_front_trim_program(extra_pocket_fields: &str) -> String {
    // Reproduces Rajesh's live SUS304 L-Bracket Op 1 Step 1.1.2 `pocket base_a_front_trim`:
    // z_top: +0.8mm to z_bottom: -42.2mm = 43.0mm deep completely open/exposed front pocket,
    // rough_12 Ø12mm 4FL solid carbide (flute_len: 45mm, reach: 45mm, L/D = 3.75xD), flood coolant.
    // Stock: 110mm x 80mm x 55mm (top at +0.8mm -> bottom at -54.2mm, vise jaw_top_z: -45mm).
    format!(
        r#"clearnc v1
program "SUS304_LBracket_BaseA_FrontTrim" {{
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}}
stock {{ form: block, size: (110mm, 80mm, 55mm) }}
tools {{
  tool rough_12 {{ pocket: 1, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 45mm, reach: 45mm, shank_dia: 12mm, holder_dia: 40mm, center_cutting: true, material: coated_carbide }}
}}
contour base_a_front_trim {{
  rect center: (0mm, -29mm), size: (116mm, 28mm)
}}
setup "Op 1 - Front Trim" (axis: +Z) {{
  workholding {{ type: vise, grip_z: 10mm, jaw_top_z: -45mm }}
  datum {{ work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }}
  safety {{ retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }}
  step "1.1.2 Rough Open Front Trim (43.0mm SUS304)" {{
    pocket {{ tool: rough_12, boundary: base_a_front_trim, z_top: 0.8mm, z_bottom: -42.2mm, leave_wall: 0.25mm{extra_pocket_fields} }}
  }}
}}
"#
    )
}

#[test]
fn sus304_43mm_open_pocket_base_a_front_trim_deep_flute_hem_and_exact3d() {
    let src = sus304_base_a_front_trim_program("");
    let res = compile_program_full(&src, Some("mitsubishi_m80"), None, Some(2571), Some(false), None);
    assert!(
        res.ok,
        "base_a_front_trim compile failed:\n{}",
        res.validation.format_human()
    );

    // 1. Auto selects 2 deep passes (21.50mm) — NEVER 4 shallow passes (10.75mm) and NEVER unsafe 1 pass (43.0mm)!
    let levels = extract_pocket_z_levels(&res, 0.8);
    assert_eq!(
        levels.len(),
        2,
        "43mm open SUS304 HEM pocket must select 2 deep passes (~21.50mm), got {} ({levels:?})",
        levels.len()
    );
    let pocket_auto = res
        .auto_derived_ops
        .iter()
        .find(|o| o.op_kind == "pocket")
        .expect("pocket auto_derived_op");
    let sd_str = &pocket_auto
        .fields
        .iter()
        .find(|f| f.field == "step_down")
        .expect("auto step_down")
        .value;
    let ap_mm: f64 = sd_str.trim_end_matches("mm").trim().parse().unwrap();
    assert!(
        ap_mm >= 14.3 && ap_mm <= 24.0 && (ap_mm - 21.50).abs() < 0.05,
        "Expected deep-flute open HEM ap=21.50mm (strictly in [14.3, 24.0]), got {ap_mm:.2}mm"
    );
    assert!(
        (*levels.last().unwrap() - (-42.20)).abs() < 1e-3,
        "Final Z-level must reach -42.20mm, got {:?}",
        levels.last()
    );

    // 2. Auto step_over is 15% HEM + RCT active
    let so_str = &pocket_auto
        .fields
        .iter()
        .find(|f| f.field == "step_over")
        .expect("auto step_over")
        .value;
    assert_eq!(so_str, "15%");

    // 3. Distributed deflection matches auto_params physics 1:1 and stays strictly Optimal (<= 22 um)!
    let ph = res.process_health.as_ref().expect("process_health missing");
    let op_h = &ph.ops[0];
    assert!(
        op_h.deflection_um > 1.0 && op_h.deflection_um <= 22.0,
        "Open HEM pocket distributed deflection must be strictly Optimal (<= 22.0 um), got {:.2} um",
        op_h.deflection_um
    );
    assert_eq!(
        op_h.deflection_status, "optimal",
        "Deflection status must be optimal, got {} ({:.2} um)",
        op_h.deflection_status, op_h.deflection_um
    );
    let doc_g = op_h.doc.as_ref().expect("doc_gauge missing");
    assert_eq!(
        doc_g.status, "optimal",
        "21.50mm open HEM step_down must be Optimal (green) on Health card, got {} (opt {:.2}..{:.2}, note={:?})",
        doc_g.status, doc_g.opt_min, doc_g.opt_max, doc_g.note
    );
    assert!(
        (doc_g.opt_max - 24.0).abs() < 0.05,
        "Synced stickout-derated open HEM opt_max should be 24.0mm, got {:.2}mm",
        doc_g.opt_max
    );
    assert_eq!(
        op_h.overall_status, "optimal",
        "Overall Health card status must be Optimal (green), got {} ({})",
        op_h.overall_status, op_h.summary_note
    );

    // 4. Auto entry is OPEN-AIR (no synthetic helix/ramp injected in auto_derived_ops, recipe says "open-air")!
    assert!(
        pocket_auto.fields.iter().all(|f| f.field != "entry"),
        "Open pocket must NOT inject synthetic entry: helix/ramp into auto_derived_ops: {:?}",
        pocket_auto.fields
    );
    let audit = res.auto_defaults_audit.as_ref().expect("audit missing");
    let recipe = audit.ops[0]
        .resolved_recipe
        .as_ref()
        .expect("resolved_recipe missing");
    assert_eq!(recipe.strategy, "HEM Adaptive + RCT");
    assert!(recipe.rct_active);
    assert_eq!(recipe.z_levels, Some(2));
    let entry_param = recipe
        .params
        .iter()
        .find(|p| p.key == "entry")
        .expect("resolved_recipe must report open-air entry");
    assert_eq!(entry_param.value, "open-air");
    assert_eq!(entry_param.origin, "auto");
    assert!(!entry_param.inline_removable);

    // 5. Motion plan: 0 helical plunge arcs, 0 collisions, 0 sim physics warnings
    assert_eq!(
        count_helical_plunge_arcs(&res),
        0,
        "Open pocket must emit 0 helical plunge arcs"
    );
    let sim = res.simulation.as_ref().expect("simulation missing");
    assert!(
        sim.collisions.is_empty(),
        "Expected 0 collisions, got {:?}",
        sim.collisions
    );
    assert!(
        sim.all_warnings().is_empty(),
        "Expected 0 sim warnings, got {:?}",
        sim.all_warnings()
    );

    // 6. Exact 3D verification (BOTH plan & gcode modes): watertight & 100% open pocket material removed!
    // Expected volume removed: width 110mm (X -55..+55), front Y from -40mm to -15mm - 0.25mm leave_wall = 24.75mm,
    // depth 43.0mm -> 110 * 24.75 * 43.0 / 1000 = 117.0675 cm³.
    let expected_vol_cm3 = 110.0 * 24.75 * 43.0 / 1000.0;
    for mode in ["plan", "gcode"] {
        let opts = ExactSessionOptions {
            mode: Some(mode.to_string()),
            ..Default::default()
        };
        let mut session =
            ExactSimSession::from_source(&src, &opts).expect("ExactSimSession creation failed");
        let n_segs = session.segment_count(0);
        let f_start = parse_exact_frame_binary(&session.eval_frame(0, 0, 0.0, false)).unwrap();
        let f_end = parse_exact_frame_binary(&session.eval_frame(0, n_segs, 0.0, false)).unwrap();
        assert_ne!(
            f_end.flags & FLAG_WATERTIGHT,
            0,
            "[{mode}] Final solid must be watertight!"
        );
        let vol_removed = (f_start.volume_cm3 - f_end.volume_cm3) as f64;
        assert!(
            (vol_removed - expected_vol_cm3).abs() <= 1.2,
            "[{mode}] Expected ~{expected_vol_cm3:.2} cm³ removed, got {vol_removed:.2} cm³"
        );
    }

    // Compare against old 4-pass 10.75mm baseline for metrics visibility
    let old_4pass_src = sus304_base_a_front_trim_program(", step_down: 10.75mm");
    let old_res =
        compile_program_full(&old_4pass_src, Some("mitsubishi_m80"), None, Some(2572), Some(false), None);
    assert!(old_res.ok);
    let old_ph = &old_res.process_health.as_ref().unwrap().ops[0];
    let old_cycle = old_res.estimated_cycle_seconds.unwrap_or(0.0);
    let new_cycle = res.estimated_cycle_seconds.unwrap_or(0.0);
    assert!(
        new_cycle < old_cycle * 0.65,
        "2-pass deep-flute open HEM ({new_cycle:.1}s) must be substantially faster than 4-pass 10.75mm ({old_cycle:.1}s)"
    );
    println!(
        "[43mm SUS304 Open Pocket BEFORE 10.75mm 4-pass] z_levels=4 ap=10.75mm flute={:.1}% defl={:.1}um mrr={:.2} cycle={old_cycle:.1}s",
        (10.75 / 45.0) * 100.0,
        old_ph.deflection_um,
        old_ph.mrr_cm3_min
    );
    println!(
        "[43mm SUS304 Open Pocket AFTER  AUTO 2-pass]    z_levels={} ap={ap_mm:.2}mm flute={:.1}% defl={:.1}um mrr={:.2} cycle={new_cycle:.1}s entry={}",
        levels.len(),
        (ap_mm / 45.0) * 100.0,
        op_h.deflection_um,
        op_h.mrr_cm3_min,
        entry_param.value
    );
}

#[test]
fn sus304_43mm_closed_blind_pocket_stays_conservative_with_helix_entry() {
    // Same 43.0mm deep Ø12mm 4FL SUS304 pocket (flute_len: 45mm, reach: 45mm, flood coolant),
    // but COMPLETELY ENCLOSED inside stock (!is_open_pocket):
    // Must stay conservative (~1.0xD flood chip-flush target, <= 14.5mm, NOT 21.5mm!)
    // AND must still get safe helical auto-entry (`helix(...)`)!
    let src = r#"clearnc v1
program "SUS304_43mm_Closed_Blind_Guard" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (140mm, 110mm, 55mm) }
tools {
  tool rough_12 { pocket: 1, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 45mm, reach: 45mm, shank_dia: 12mm, holder_dia: 40mm, center_cutting: true, material: coated_carbide }
}
contour blind_cavity {
  rect center: (0mm, 0mm), size: (60mm, 44mm), corner_rad: 8mm
}
setup "Op 1 - Blind Cavity" (axis: +Z) {
  workholding { type: vise, grip_z: 10mm, jaw_top_z: -45mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }
  step "Blind 43mm SUS304 Pocket" {
    pocket { tool: rough_12, boundary: blind_cavity, z_top: 0.8mm, z_bottom: -42.2mm, leave_wall: 0.25mm }
  }
}
"#;

    let res = compile_program_full(src, Some("mitsubishi_m80"), None, Some(2573), Some(false), None);
    assert!(
        res.ok,
        "Blind 43mm SUS304 pocket failed:\n{}",
        res.validation.format_human()
    );

    let pocket_auto = res
        .auto_derived_ops
        .iter()
        .find(|o| o.op_kind == "pocket")
        .expect("pocket auto_derived_op");
    let sd_str = &pocket_auto
        .fields
        .iter()
        .find(|f| f.field == "step_down")
        .expect("auto step_down")
        .value;
    let ap_mm: f64 = sd_str.trim_end_matches("mm").trim().parse().unwrap();
    assert!(
        ap_mm <= 14.5 && ap_mm >= 8.0,
        "Closed/blind 43mm SUS304 flood pocket must stay conservative (~1.0xD, <= 14.5mm), got {ap_mm:.2}mm"
    );

    let levels = extract_pocket_z_levels(&res, 0.8);
    assert!(
        levels.len() >= 3,
        "Closed/blind 43mm pocket must use >= 3 chip-flushing Z-levels (never 2 deep open passes), got {} ({levels:?})",
        levels.len()
    );

    // Closed pocket MUST still get safe helical auto-entry!
    let entry_auto = pocket_auto
        .fields
        .iter()
        .find(|f| f.field == "entry")
        .expect("Closed pocket MUST still auto-derive helix entry");
    assert!(
        entry_auto.value.starts_with("helix("),
        "Expected helix(...) auto entry on closed pocket, got {}",
        entry_auto.value
    );
    let recipe = res
        .auto_defaults_audit
        .as_ref()
        .unwrap()
        .ops[0]
        .resolved_recipe
        .as_ref()
        .unwrap();
    let entry_recipe = recipe.params.iter().find(|p| p.key == "entry").expect("recipe entry");
    assert!(
        entry_recipe.value.starts_with("helix("),
        "Closed pocket recipe must show helix(...), got {}",
        entry_recipe.value
    );
    assert_eq!(entry_recipe.origin, "auto");
    assert!(
        count_helical_plunge_arcs(&res) > 0,
        "Closed pocket motion plan must emit helical entry arcs"
    );

    let ph = &res.process_health.as_ref().unwrap().ops[0];
    assert!(
        ph.deflection_um <= 22.0,
        "Closed HEM pocket deflection must stay Optimal (<= 22 um), got {:.2} um",
        ph.deflection_um
    );
    assert_eq!(ph.overall_status, "optimal");
    assert!(res.simulation.as_ref().unwrap().collisions.is_empty());

    println!(
        "[43mm SUS304 Closed Blind Guard] z_levels={} ap={ap_mm:.2}mm defl={:.1}um entry={}",
        levels.len(),
        ph.deflection_um,
        entry_auto.value
    );
}

#[test]
fn non_center_cutting_open_pocket_and_context_coupled_audit_zero_drift() {
    // 1. Non-center-cutting endmill on open pocket with omitted `entry` must pass CNC-M01
    //    because open pockets enter horizontally from open air outside the stock!
    let ncc_src = sus304_base_a_front_trim_program("")
        .replace("center_cutting: true", "center_cutting: false");
    let ncc_res = compile_program_full(&ncc_src, Some("mitsubishi_m80"), None, None, Some(false), Some("fast"));
    assert!(
        ncc_res.ok,
        "Non-center-cutting open pocket with omitted entry must compile cleanly:\n{}",
        ncc_res.validation.format_human()
    );
    assert_eq!(count_helical_plunge_arcs(&ncc_res), 0);

    // 2. Context-coupled Auto-Defaults audit for `step_down` on open HEM pocket:
    //    explicit `step_down: 10.75mm` must report `conservative` against `21.5mm` AND
    //    `auto_value` must match deleting `step_down` 1:1!
    let explicit_1075 = sus304_base_a_front_trim_program(", step_down: 10.75mm");
    let res_expl = compile_program_full(&explicit_1075, Some("mitsubishi_m80"), None, None, Some(false), Some("fast"));
    assert!(res_expl.ok);
    let sd_diff = res_expl
        .auto_defaults_audit
        .as_ref()
        .unwrap()
        .ops[0]
        .explicit_diffs
        .iter()
        .find(|d| d.key == "step_down")
        .expect("step_down explicit_diff");
    assert_eq!(sd_diff.verdict, "conservative");
    assert_eq!(sd_diff.auto_value, "21.5mm");

    // 3. Explicit `step_down: 21.5mm` matching Auto on open HEM pocket must be `same`!
    let explicit_215 = sus304_base_a_front_trim_program(", step_down: 21.5mm");
    let res_same = compile_program_full(&explicit_215, Some("mitsubishi_m80"), None, None, Some(false), Some("fast"));
    assert!(res_same.ok);
    let sd_same = res_same
        .auto_defaults_audit
        .as_ref()
        .unwrap()
        .ops[0]
        .explicit_diffs
        .iter()
        .find(|d| d.key == "step_down")
        .expect("step_down same diff");
    assert_eq!(sd_same.verdict, "same");
    assert!(sd_same.cleanable, "Exact-match open HEM step_down: 21.5mm must be cleanable=true!");

    // 4. Unified distributed deflection on `profile_inside` deep low-ae skim vs shallow skim:
    //    deep (20mm >= 0.40*D) uses distributed centroid (L_eff = 35mm, 0.45 radial) -> far lower
    //    deflection per mm of ap than tip-concentrated load!
    let prof_src = r#"clearnc v1
program "Distributed_Profile_Check" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (180mm, 110mm, 40mm) }
tools {
  tool em_12 { pocket: 1, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 45mm, reach: 45mm, center_cutting: true, material: coated_carbide }
}
contour cav1 { rect center: (-40mm, 0mm), size: (50mm, 44mm), corner_rad: 8mm }
contour cav2 { rect center: ( 40mm, 0mm), size: (50mm, 44mm), corner_rad: 8mm }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 8mm, jaw_top_z: -32mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 35mm, clearance_z: 2mm, cut_direction: climb }
  step "Deep vs shallow profile" {
    pocket         { tool: em_12, boundary: cav1, z_top: 0mm, z_bottom: -20mm, leave_wall: 0.25mm }
    profile_inside { tool: em_12, contour:  cav1, z_top: 0mm, z_bottom: -20mm, step_down: 20mm, speed: 2150 rpm, feed: 450 mm/min, coolant: flood }
    pocket         { tool: em_12, boundary: cav2, z_top: 0mm, z_bottom: -20mm, leave_wall: 0.25mm }
    profile_inside { tool: em_12, contour:  cav2, z_top: 0mm, z_bottom: -20mm, step_down: 4mm,  speed: 2150 rpm, feed: 450 mm/min, coolant: flood }
  }
}
"#;
    let res_prof = compile_program_full(prof_src, Some("mitsubishi_m80"), None, None, Some(false), Some("fast"));
    assert!(res_prof.ok, "prof_src failed:\n{}", res_prof.validation.format_human());
    let ph_ops = &res_prof.process_health.as_ref().unwrap().ops;
    let d_deep = ph_ops[1].deflection_um;
    let d_shallow = ph_ops[3].deflection_um;
    // Deep 20mm (5x axial depth of 4mm) has distributed centroid + 0.45 radial ratio,
    // so d_deep / d_shallow MUST be ~1.63 (< 2.2, vs 5.0 if tip-concentrated!).
    assert!(
        d_deep > 0.1 && d_shallow > 0.1 && (d_deep / d_shallow) < 2.2,
        "Expected distributed-flute deflection on 20mm profile_inside skim (d_deep={d_deep:.2}um vs d_shallow={d_shallow:.2}um)"
    );
}
