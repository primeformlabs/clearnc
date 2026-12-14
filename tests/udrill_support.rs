//! Comprehensive regression test suite for ClearNC v0.25.5:
//! 1. Full Production-Grade U-Drill (`u_drill` / `indexable_drill`) Support across:
//!    - Auto-Defaults & Process Health (milling & lathe: indexable carbide Vc, fn, NO auto-peck, TSC preference, L/D scaling)
//!    - Shop-Floor Validation Rules (`udrill_prior_spot_or_pilot`, `udrill_peck_discouraged`, `udrill_needs_tsc`, `udrill_ld_limit`)
//!    - Lathe & Mill-Turn Eccentric Offset Boring (`bore_rough` / `bore_finish`, radial shift bounds, `< tool_dia` error, 2D + Exact 3D flat-bottom bore)
//!    - Exact 3D Milling & Lathe flat-bottom cylindrical hole volume (`pi * R^2 * depth`, zero 118° cone loss, strict `0/0/0/0` watertightness)
//! 2. Conical chamfer / countersink vertical plunge fix (no full-diameter Ø10mm flat counterbore gouge in 9.10mm slots).

use std::collections::HashMap;
use std::f64::consts::PI;

use clearnc::exact_session::{
    parse_exact_frame_binary, DecodedExactFrame, ExactSessionOptions, ExactSimSession,
    FLAG_WATERTIGHT,
};
use clearnc::expander::EvalVal;

#[derive(Debug, Default, Clone, Copy)]
struct FrameTopology {
    _tris: usize,
    degen: usize,
    bnd: usize,
    nm: usize,
    wind: usize,
}

fn analyze_frame_topology(frame: &DecodedExactFrame) -> FrameTopology {
    let mut vmap: HashMap<[i64; 3], u32> = HashMap::new();
    let mut next_id = 0u32;
    let quant = |x: f32, y: f32, z: f32| -> [i64; 3] {
        [
            ((x as f64) * 1000.0).round() as i64,
            ((y as f64) * 1000.0).round() as i64,
            ((z as f64) * 1000.0).round() as i64,
        ]
    };
    let mut edges: HashMap<(u32, u32), (u32, u32)> = HashMap::new();
    let mut degen = 0usize;
    let tc = frame.tri_count as usize;
    for t in 0..tc {
        let b = t * 27;
        let pa = quant(frame.tri_data[b], frame.tri_data[b + 1], frame.tri_data[b + 2]);
        let pc = quant(frame.tri_data[b + 9], frame.tri_data[b + 10], frame.tri_data[b + 11]);
        let pd = quant(frame.tri_data[b + 18], frame.tri_data[b + 19], frame.tri_data[b + 20]);
        let a = *vmap.entry(pa).or_insert_with(|| {
            let id = next_id;
            next_id += 1;
            id
        });
        let c = *vmap.entry(pc).or_insert_with(|| {
            let id = next_id;
            next_id += 1;
            id
        });
        let d = *vmap.entry(pd).or_insert_with(|| {
            let id = next_id;
            next_id += 1;
            id
        });
        if a == c || c == d || d == a {
            degen += 1;
            continue;
        }
        let ab = [(pc[0] - pa[0]) as i128, (pc[1] - pa[1]) as i128, (pc[2] - pa[2]) as i128];
        let ac = [(pd[0] - pa[0]) as i128, (pd[1] - pa[1]) as i128, (pd[2] - pa[2]) as i128];
        let cx = ab[1] * ac[2] - ab[2] * ac[1];
        let cy = ab[2] * ac[0] - ab[0] * ac[2];
        let cz = ab[0] * ac[1] - ab[1] * ac[0];
        if cx == 0 && cy == 0 && cz == 0 {
            degen += 1;
            continue;
        }
        for (u, v) in [(a, c), (c, d), (d, a)] {
            if u < v {
                edges.entry((u, v)).or_insert((0, 0)).0 += 1;
            } else {
                edges.entry((v, u)).or_insert((0, 0)).1 += 1;
            }
        }
    }
    let mut bnd = 0usize;
    let mut nm = 0usize;
    let mut wind = 0usize;
    for &(fwd, rev) in edges.values() {
        if fwd == 1 && rev == 1 {
            continue;
        }
        if fwd + rev == 1 {
            bnd += 1;
        } else if fwd + rev == 2 {
            wind += 1;
        } else {
            nm += 1;
        }
    }
    FrameTopology {
        _tris: tc,
        degen,
        bnd,
        nm,
        wind,
    }
}

fn signed_mesh_volume_mm3(frame: &DecodedExactFrame) -> f64 {
    let mut sum6 = 0.0f64;
    let tc = frame.tri_count as usize;
    for t in 0..tc {
        let b = t * 27;
        let ax = frame.tri_data[b] as f64;
        let ay = frame.tri_data[b + 1] as f64;
        let az = frame.tri_data[b + 2] as f64;
        let bx = frame.tri_data[b + 9] as f64;
        let by = frame.tri_data[b + 10] as f64;
        let bz = frame.tri_data[b + 11] as f64;
        let cx = frame.tri_data[b + 18] as f64;
        let cy = frame.tri_data[b + 19] as f64;
        let cz = frame.tri_data[b + 20] as f64;
        let cross_x = by * cz - bz * cy;
        let cross_y = bz * cx - bx * cz;
        let cross_z = bx * cy - by * cx;
        sum6 += ax * cross_x + ay * cross_y + az * cross_z;
    }
    (sum6 / 6.0).abs()
}

fn has_warning(report: &clearnc::diagnostics::ValidationReport, rule: &str) -> bool {
    report
        .diagnostics
        .iter()
        .any(|d| d.severity == clearnc::diagnostics::Severity::Warning && d.rule == rule)
}

fn has_error(report: &clearnc::diagnostics::ValidationReport, rule: &str) -> bool {
    report
        .diagnostics
        .iter()
        .any(|d| d.severity == clearnc::diagnostics::Severity::Error && d.rule == rule)
}

// ============================================================================
// 1. Auto-Defaults & Process Health (Milling + Lathe, u_drill & indexable_drill)
// ============================================================================

#[test]
fn udrill_milling_auto_defaults_and_process_health() {
    let cases: &[(&str, &str, f64, f64)] = &[
        ("6061-T6 Aluminum", "u_drill", 180.0, 300.0),
        ("1045 Carbon Steel", "u_drill", 135.0, 205.0),
        ("304 Stainless Steel", "indexable_drill", 85.0, 135.0),
        ("Grey Cast Iron", "u_drill", 140.0, 200.0),
        ("Ti-6Al-4V Titanium", "indexable_drill", 35.0, 55.0),
    ];

    for &(mat, tool_type, vc_lo, vc_hi) in cases {
        let src = format!(
            r#"
clearnc v1
program "UDrill_Auto_Mill" {{
  flavor: mill_3axis
  units: metric
  material: "{mat}"
}}
stock {{ form: block, size: (100mm, 100mm, 60mm) }}
tools {{
  tool ud20 {{ pocket: 1, type: {tool_type}, dia: 20mm, max_depth: 80mm, reach: 85mm }}
}}
safety {{ retract_z: 30mm, clearance_z: 2mm }}
points holes {{ (0mm, 0mm) }}
setup "Op 1" (axis: +Z) {{
  workholding {{ type: vise, jaw_top_z: -48mm }}
  datum {{ work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }}
  step "U-Drill 3xD" {{
    drill {{ tool: ud20, at: holes, z_top: 0mm, depth: 50mm }}
  }}
}}
"#
        );

        // TSC-capable VMC (Haas VF-2SS) -> picks through_spindle, NO peck, high carbide Vc, proper fn
        let (rep, exp_opt) = clearnc::validate_source_for_controller(&src, Some("haas_vf2ss"));
        assert_eq!(rep.error_count(), 0, "Unexpected errors for {mat}: {:?}", rep.diagnostics);
        let exp = exp_opt.expect("expanded program");
        let op = &exp.setups[0].steps[0].ops[0];

        assert!(
            !op.fields.contains_key("peck"),
            "Auto-Defaults MUST NEVER inject peck on {tool_type} in {mat}!"
        );
        assert_eq!(
            op.fields.get("coolant").and_then(EvalVal::as_str),
            Some("through_spindle"),
            "U-drill on TSC-capable machine must auto-select through_spindle coolant in {mat}"
        );

        let rpm = op.fields.get("speed").and_then(EvalVal::as_qty).unwrap().value;
        let vf = op.fields.get("feed").and_then(EvalVal::as_qty).unwrap().value;
        let vc = PI * 20.0 * rpm / 1000.0;
        let fpr = vf / rpm;
        assert!(
            vc >= vc_lo * 0.95 && vc <= vc_hi * 1.05,
            "Auto Vc={vc:.1} m/min out of indexable U-drill window ({vc_lo}..{vc_hi}) for {mat}"
        );
        assert!(
            (0.05..=0.15).contains(&fpr),
            "Auto fn={fpr:.4} mm/rev out of U-drill feed range (0.05..0.15) for {mat}"
        );

        // Process Health must evaluate the auto-derived op as optimal with zero false high-Vc/missing-peck warnings
        let ph = clearnc::process_health::evaluate_process_health(&exp, None, None);
        assert_eq!(ph.ops.len(), 1);
        let ph_op = &ph.ops[0];
        assert_eq!(
            ph_op.overall_status, "optimal",
            "Process health should be optimal for U-drill in {mat}, got {} ({})",
            ph_op.overall_status, ph_op.summary_note
        );
        assert!(ph_op.power_kw > 0.0, "Expected positive drilling power for {mat}");
        assert!(ph_op.deflection_um > 0.0 && ph_op.deflection_um < 25.0, "Expected realistic U-drill deflection for {mat}, got {}", ph_op.deflection_um);

        // Non-TSC machine (Mitsubishi M80 has tsc_on_mcode: None) -> respects machine capability and falls back to flood
        let (_rep_notsc, exp_notsc) = clearnc::validate_source_for_controller(&src, Some("mitsubishi_m80"));
        let op_notsc = &exp_notsc.unwrap().setups[0].steps[0].ops[0];
        assert_eq!(
            op_notsc.fields.get("coolant").and_then(EvalVal::as_str),
            Some("flood"),
            "Non-TSC machine must fall back to flood coolant"
        );
    }

    // L/D > 3.5 gentle derating check (2xD vs 4.5xD in Mild Steel)
    let make_src = |depth_mm: f64| {
        format!(
            r#"
clearnc v1
program "UDrill_LD_Scale" {{
  flavor: mill_3axis
  units: metric
  material: "1045 Carbon Steel"
}}
stock {{ form: block, size: (100mm, 100mm, 120mm) }}
tools {{
  tool ud20 {{ pocket: 1, type: u_drill, dia: 20mm, max_depth: 100mm, reach: 105mm }}
}}
safety {{ retract_z: 30mm, clearance_z: 2mm }}
points holes {{ (0mm, 0mm) }}
setup "Op 1" (axis: +Z) {{
  datum {{ work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }}
  step "Drill" {{
    drill {{ tool: ud20, at: holes, z_top: 0mm, depth: {depth_mm}mm }}
  }}
}}
"#
        )
    };
    let (_, exp_2d) = clearnc::validate_source(&make_src(40.0));
    let (_, exp_45d) = clearnc::validate_source(&make_src(90.0));
    let op_2d = &exp_2d.unwrap().setups[0].steps[0].ops[0];
    let op_45d = &exp_45d.unwrap().setups[0].steps[0].ops[0];
    let rpm_2d = op_2d.fields.get("speed").and_then(EvalVal::as_qty).unwrap().value;
    let rpm_45d = op_45d.fields.get("speed").and_then(EvalVal::as_qty).unwrap().value;
    let fpr_2d = op_2d.fields.get("feed").and_then(EvalVal::as_qty).unwrap().value / rpm_2d;
    let fpr_45d = op_45d.fields.get("feed").and_then(EvalVal::as_qty).unwrap().value / rpm_45d;
    assert!(rpm_45d < rpm_2d, "4.5xD U-drill RPM ({rpm_45d}) should scale down gently vs 2xD ({rpm_2d})");
    assert!(fpr_45d < fpr_2d, "4.5xD U-drill fn ({fpr_45d:.4}) should scale down gently vs 2xD ({fpr_2d:.4})");
    assert!(!op_45d.fields.contains_key("peck"), "4.5xD U-drill must still NEVER auto-inject peck");
}

#[test]
fn udrill_lathe_auto_defaults_and_process_health() {
    let src = r#"
clearnc v1
program "UDrill_Lathe_Auto" {
  flavor: lathe
  units: metric
  material: "1045 Carbon Steel"
}
stock { form: round_bar, dia: 50mm, length: 90mm }
tools {
  tool ud20 { station: 1, type: u_drill, dia: 20mm, max_depth: 70mm, reach: 75mm }
}
safety { max_spindle: 3500 rpm, safe_index: (dia 120mm, z 30mm), clearance_rad: 2mm, clearance_z: 2mm }
setup "Op 1" {
  workholding { chuck: hard_3jaw, grip_len: 20mm, jaw_face_z: -75mm }
  datum { z_zero: finished_front_face }
  step "Centerline U-Drill" {
    drill { tool: ud20, depth: 50mm }
  }
}
"#;
    let (rep, exp_opt) = clearnc::validate_source_for_controller(src, Some("haas_st20"));
    assert_eq!(rep.error_count(), 0, "Unexpected errors: {:?}", rep.diagnostics);
    let exp = exp_opt.unwrap();
    let op = &exp.setups[0].steps[0].ops[0];
    assert!(!op.fields.contains_key("peck"), "Lathe U-drill must NEVER auto-inject peck");
    assert_eq!(
        op.fields.get("coolant").and_then(EvalVal::as_str),
        Some("through_spindle"),
        "Lathe U-drill on TSC-capable lathe must select through_spindle"
    );
    let rpm = op.fields.get("speed").and_then(EvalVal::as_qty).unwrap().value;
    let fpr = op.fields.get("feed").and_then(EvalVal::as_qty).unwrap().value;
    let vc = PI * 20.0 * rpm / 1000.0;
    assert!((130.0..=210.0).contains(&vc), "Lathe U-drill Vc={vc:.1} m/min out of steel range");
    assert!((0.06..=0.14).contains(&fpr), "Lathe U-drill fn={fpr:.3} mm/rev out of range");

    let ph = clearnc::process_health::evaluate_process_health(&exp, None, None);
    assert_eq!(ph.ops.len(), 1);
    assert_eq!(ph.ops[0].overall_status, "optimal", "Lathe U-drill health should be optimal: {}", ph.ops[0].summary_note);

    // Non-TSC lathe respects machine capability
    let (_, exp_notsc) = clearnc::validate_source_for_controller(src, Some("syntec_22ta"));
    assert_eq!(
        exp_notsc.unwrap().setups[0].steps[0].ops[0]
            .fields
            .get("coolant")
            .and_then(EvalVal::as_str),
        Some("flood")
    );
}

// ============================================================================
// 2. Shop-Floor U-Drill Safety & Validation Rules
// ============================================================================

#[test]
fn udrill_shop_floor_safety_warnings_milling_and_lathe() {
    // Milling: prior spot_drill, explicit peck, >2xD without TSC, >5xD depth -> all 4 non-blocking warnings fire!
    let bad_mill = r#"
clearnc v1
program "UDrill_Mill_Warnings" {
  flavor: mill_3axis
  units: metric
  material: "1045 Carbon Steel"
}
stock { form: block, size: (100mm, 100mm, 130mm) }
tools {
  tool spot10 { pocket: 1, type: spot_drill, dia: 10mm, angle: 90deg, reach: 30mm }
  tool ud20   { pocket: 2, type: u_drill, dia: 20mm, max_depth: 120mm, reach: 125mm }
}
safety { retract_z: 30mm, clearance_z: 2mm }
points holes { (0mm, 0mm) }
setup "Op 1" (axis: +Z) {
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  step "Spot + U-Drill with mistakes" {
    spot_drill { tool: spot10, at: holes, z_top: 0mm, depth: 2mm, speed: 2000 rpm, feed: 200 mm/min, coolant: flood }
    drill { tool: ud20, at: holes, z_top: 0mm, depth: 110mm, peck: 5mm, speed: 2400 rpm, feed: 220 mm/min, coolant: flood }
  }
}
"#;
    let (rep, _) = clearnc::validate_source(bad_mill);
    assert_eq!(rep.error_count(), 0, "Safety advisories must be non-blocking warnings: {:?}", rep.diagnostics);
    assert!(has_warning(&rep, "udrill_prior_spot_or_pilot"), "Expected udrill_prior_spot_or_pilot warning");
    assert!(has_warning(&rep, "udrill_peck_discouraged"), "Expected udrill_peck_discouraged warning");
    assert!(has_warning(&rep, "udrill_needs_tsc"), "Expected udrill_needs_tsc warning (>2*D without TSC)");
    assert!(has_warning(&rep, "udrill_ld_limit"), "Expected udrill_ld_limit warning (>5*D depth)");

    // Shallow hole with coolant: mist must also trigger udrill_needs_tsc
    let mist_mill = r#"
clearnc v1
program "UDrill_Mist" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6 Aluminum"
}
stock { form: block, size: (80mm, 80mm, 40mm) }
tools {
  tool ud20 { pocket: 1, type: indexable_drill, dia: 20mm, max_depth: 60mm, reach: 65mm }
}
safety { retract_z: 25mm, clearance_z: 2mm }
points holes { (0mm, 0mm) }
setup "Op 1" (axis: +Z) {
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  step "Mist U-Drill" {
    drill { tool: ud20, at: holes, z_top: 0mm, depth: 25mm, speed: 3800 rpm, feed: 420 mm/min, coolant: mist }
  }
}
"#;
    let (rep_mist, _) = clearnc::validate_source(mist_mill);
    assert!(has_warning(&rep_mist, "udrill_needs_tsc"), "Expected udrill_needs_tsc when coolant is mist");

    // Lathe: prior center_drill + explicit peck + flood >2*D + >5*D -> all 4 warnings fire!
    let bad_lathe = r#"
clearnc v1
program "UDrill_Lathe_Warnings" {
  flavor: lathe
  units: metric
  material: "1045 Carbon Steel"
}
stock { form: round_bar, dia: 60mm, length: 140mm }
tools {
  tool cd3  { station: 1, type: center_drill, dia: 3.15mm }
  tool ud20 { station: 2, type: u_drill, dia: 20mm, max_depth: 120mm, reach: 125mm }
}
safety { max_spindle: 3500 rpm, safe_index: (dia 120mm, z 30mm), clearance_rad: 2mm, clearance_z: 2mm }
setup "Op 1" {
  workholding { chuck: hard_3jaw, grip_len: 20mm, jaw_face_z: -125mm }
  datum { z_zero: finished_front_face }
  step "Center + U-Drill" {
    center_drill { tool: cd3, depth: 4mm, speed: 1500 rpm, feed: 0.06 mm/rev, coolant: flood }
    drill { tool: ud20, depth: 110mm, peck: 6mm, speed: 2400 rpm, feed: 0.09 mm/rev, coolant: flood }
  }
}
"#;
    let (rep_l, _) = clearnc::validate_source(bad_lathe);
    assert_eq!(rep_l.error_count(), 0, "Lathe U-drill advisories must be non-blocking: {:?}", rep_l.diagnostics);
    assert!(has_warning(&rep_l, "udrill_prior_spot_or_pilot"), "Lathe expected udrill_prior_spot_or_pilot");
    assert!(has_warning(&rep_l, "udrill_peck_discouraged"), "Lathe expected udrill_peck_discouraged");
    assert!(has_warning(&rep_l, "udrill_needs_tsc"), "Lathe expected udrill_needs_tsc");
    assert!(has_warning(&rep_l, "udrill_ld_limit"), "Lathe expected udrill_ld_limit");
}

// ============================================================================
// 3. Lathe & Mill-Turn Eccentric / Offset Boring with U-Drill
// ============================================================================

#[test]
fn udrill_lathe_eccentric_boring_validation_compile_2d_and_3d() {
    // Valid eccentric bore: Ø20 U-drill opening Ø21.5mm flat-bottom bore (+0.75mm radial offset <= 2.0mm limit)
    let src_valid = r#"
clearnc v1
program "UDrill_Eccentric_Bore_215" {
  flavor: lathe
  units: metric
  material: "1045 Carbon Steel"
}
stock { form: round_bar, dia: 50mm, length: 60mm }
tools {
  tool ud20 { station: 1, type: u_drill, dia: 20mm, max_depth: 60mm, reach: 65mm }
}
safety { max_spindle: 3500 rpm, safe_index: (dia 120mm, z 30mm), clearance_rad: 1.5mm, clearance_z: 2mm }
profile bore_215 (side: id) {
  start dia 21.5mm, z 0mm
  line  dia 21.5mm, z -30mm
}
setup "Op 1" {
  workholding { chuck: hard_3jaw, grip_len: 15mm, jaw_face_z: -50mm }
  datum { z_zero: finished_front_face }
  step "Eccentric U-Drill Bore Ø21.5" {
    bore_rough { tool: ud20, profile: bore_215, speed: 165 m/min, feed: 0.09 mm/rev, doc: 1.0mm, coolant: through_spindle }
  }
}
"#;
    let (rep, _) = clearnc::validate_source(src_valid);
    assert_eq!(rep.error_count(), 0, "Eccentric Ø21.5 bore with Ø20 U-drill should validate cleanly: {:?}", rep.diagnostics);
    assert!(!has_warning(&rep, "udrill_eccentric_oversize_limit"), "0.75mm radial offset must not warn");

    // 2D simulation: zero collisions, exact Ø21.5mm flat-bottomed bore all the way to Z=-30mm!
    let (sim_val, sim_res_opt, _) = clearnc::simulate_source(src_valid);
    assert_eq!(sim_val.error_count(), 0);
    let sim_res = sim_res_opt.expect("simulation output");
    let st0 = &sim_res.setups[0];
    assert!(
        sim_res.collisions.is_empty(),
        "Eccentric U-drill bore must simulate with 0 collisions, got: {:?}",
        sim_res.collisions
    );
    let lp = st0.lathe.as_ref().expect("2D lathe profile");
    let sample_at_z = |z_target: f64| -> f64 {
        lp.z_bins
            .iter()
            .enumerate()
            .min_by(|(_, a), (_, b)| ((*a - z_target).abs()).total_cmp(&((*b - z_target).abs())))
            .map(|(i, _)| lp.final_id_r[i] * 2.0)
            .unwrap()
    };
    let d_mouth = sample_at_z(-2.0);
    let d_mid = sample_at_z(-15.0);
    let d_bot = sample_at_z(-29.5);
    assert!((d_mouth - 21.5).abs() < 0.2, "2D bore mouth expected Ø21.5mm, got {d_mouth:.3}");
    assert!((d_mid - 21.5).abs() < 0.2, "2D bore mid expected Ø21.5mm, got {d_mid:.3}");
    assert!((d_bot - 21.5).abs() < 0.2, "2D bore flat bottom at Z=-29.5 expected Ø21.5mm (zero cone!), got {d_bot:.3}");
    assert!(sample_at_z(-32.0) < 0.1, "Solid stock below flat bottom Z=-30 must remain intact");

    // Exact 3D Lathe: exact flat-bottomed Ø21.5mm cylinder volume (270° cutaway = 0.75 * full) + watertight 0/0/0/0!
    let opts = ExactSessionOptions::default();
    let mut sess = ExactSimSession::from_source(src_valid, &opts).expect("exact lathe session");
    let f0 = parse_exact_frame_binary(&sess.eval_frame(0, 0, 0.0, false)).unwrap();
    let f_end = parse_exact_frame_binary(&sess.eval_frame(0, sess.segment_count(0), 1.0, false)).unwrap();
    let topo = analyze_frame_topology(&f_end);
    assert_eq!((topo.degen, topo.bnd, topo.nm, topo.wind), (0, 0, 0, 0), "Exact 3D lathe eccentric bore must be 0/0/0/0 watertight");
    assert_ne!(f_end.flags & FLAG_WATERTIGHT, 0, "FLAG_WATERTIGHT must be set");

    let v0 = signed_mesh_volume_mm3(&f0);
    let vend = signed_mesh_volume_mm3(&f_end);
    let removed_3d = v0 - vend;
    // Lathe Exact 3D revolves a 270° cutaway (0.75 of full 360° cylinder).
    let expected_removed = 0.75 * PI * 10.75_f64.powi(2) * 30.0;
    let rel_err = (removed_3d - expected_removed).abs() / expected_removed;
    assert!(
        rel_err < 0.005,
        "Exact 3D eccentric Ø21.5x30 bore removed volume {removed_3d:.1} mm³ vs expected flat-bottom {expected_removed:.1} mm³ (err {:.2}%)",
        rel_err * 100.0
    );

    // Target bore < tool_dia (Ø18mm < Ø20mm U-drill) MUST FAIL validation!
    let src_too_small = src_valid.replace("21.5mm", "18.0mm");
    let (rep_small, _) = clearnc::validate_source(&src_too_small);
    assert!(has_error(&rep_small, "udrill_bore_smaller_than_tool"), "Boring < Ø20 with Ø20 U-drill must fail validation");

    // Excessive eccentric oversize (Ø26mm = +3.0mm radial > 2.0mm safe limit) MUST WARN!
    let src_too_big = src_valid.replace("21.5mm", "26.0mm");
    let (rep_big, _) = clearnc::validate_source(&src_too_big);
    assert_eq!(rep_big.error_count(), 0, "Excessive eccentric oversize is a warning, not error");
    assert!(has_warning(&rep_big, "udrill_eccentric_oversize_limit"), "Expected udrill_eccentric_oversize_limit warning");

    // bore_finish with U-drill -> gentle tolerance advisory
    let src_finish = src_valid.replace("bore_rough", "bore_finish").replace(", doc: 1.0mm", "");
    let (rep_fin, _) = clearnc::validate_source(&src_finish);
    assert_eq!(rep_fin.error_count(), 0, "bore_finish with U-drill should be allowed: {:?}", rep_fin.diagnostics);
    assert!(has_warning(&rep_fin, "udrill_bore_finish_tolerance"), "Expected udrill_bore_finish_tolerance advisory");
}

// ============================================================================
// 4. Exact 3D Flat-Bottom Milling & Lathe Hole Volume (`pi * R^2 * depth`)
// ============================================================================

#[test]
fn udrill_exact_3d_flat_bottom_milling_and_lathe_volume_and_watertight() {
    // A. Milling: 80x80x40 block drilled Ø20 x 25mm deep with `u_drill` (`depth_ref: full_dia` = tip depth!)
    let mill_src = r#"
clearnc v1
program "UDrill_Mill_Exact3D" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6 Aluminum"
}
stock { form: block, size: (80mm, 80mm, 40mm) }
tools {
  tool ud20 { pocket: 1, type: u_drill, dia: 20mm, max_depth: 60mm, reach: 65mm }
}
safety { retract_z: 25mm, clearance_z: 2mm }
points holes { (0mm, 0mm) }
setup "Op 1" (axis: +Z) {
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  step "Flat-bottom U-Drill" {
    drill { tool: ud20, at: holes, z_top: 0mm, depth: 25mm, depth_ref: full_dia, speed: 3800 rpm, feed: 420 mm/min, coolant: through_spindle }
  }
}
"#;
    let compiled = clearnc::compile_program(mill_src, Some("haas_vf2ss"), None, None);
    assert!(compiled.ok, "compile mill u_drill failed: {:?}", compiled.validation.diagnostics);
    let drill_mv = compiled
        .motion_plan
        .as_ref()
        .unwrap()
        .setups[0]
        .moves
        .iter()
        .find(|m| m.kind == "cycle_drill")
        .expect("continuous cycle_drill (not cycle_peck)");
    assert!(
        (drill_mv.z.unwrap() - (-25.0)).abs() < 1e-4,
        "U-drill depth_ref: full_dia must equal tip depth -25.0mm (0 cone), got {:?}",
        drill_mv.z
    );
    assert_eq!(drill_mv.meta["cad_event"]["tip_angle_deg"].as_f64(), Some(180.0));

    let opts = ExactSessionOptions::default();
    let mut sess = ExactSimSession::from_source(mill_src, &opts).expect("exact mill session");
    let f0 = parse_exact_frame_binary(&sess.eval_frame(0, 0, 0.0, false)).unwrap();
    let f_end = parse_exact_frame_binary(&sess.eval_frame(0, sess.segment_count(0), 1.0, false)).unwrap();
    let topo = analyze_frame_topology(&f_end);
    assert_eq!((topo.degen, topo.bnd, topo.nm, topo.wind), (0, 0, 0, 0), "Exact 3D mill U-drill must be 0/0/0/0 watertight");
    assert_ne!(f_end.flags & FLAG_WATERTIGHT, 0);

    let removed_mill = signed_mesh_volume_mm3(&f0) - signed_mesh_volume_mm3(&f_end);
    let expected_cyl = PI * 10.0_f64.powi(2) * 25.0; // 7853.98 mm^3
    let err_mill = (removed_mill - expected_cyl).abs() / expected_cyl;
    assert!(
        err_mill < 0.01,
        "Exact 3D milling U-drill hole volume {removed_mill:.1} mm³ vs exact flat-bottom cylinder {expected_cyl:.1} mm³ (err {:.2}%)",
        err_mill * 100.0
    );

    // B. Lathe centerline U-drill: Ø50x60 bar drilled Ø20 x 30mm deep with `indexable_drill`
    let lathe_src = r#"
clearnc v1
program "UDrill_Lathe_Exact3D" {
  flavor: lathe
  units: metric
  material: "1045 Carbon Steel"
}
stock { form: round_bar, dia: 50mm, length: 60mm }
tools {
  tool ud20 { station: 1, type: indexable_drill, dia: 20mm, max_depth: 60mm, reach: 65mm }
}
safety { max_spindle: 3500 rpm, safe_index: (dia 120mm, z 30mm), clearance_rad: 2mm, clearance_z: 2mm }
setup "Op 1" {
  workholding { chuck: hard_3jaw, grip_len: 15mm, jaw_face_z: -50mm }
  datum { z_zero: finished_front_face }
  step "Centerline U-Drill" {
    drill { tool: ud20, depth: 30mm, depth_ref: full_dia, speed: 2700 rpm, feed: 0.10 mm/rev, coolant: through_spindle }
  }
}
"#;
    let compiled_l = clearnc::compile_program(lathe_src, Some("haas_st20"), None, None);
    assert!(compiled_l.ok, "compile lathe u_drill failed: {:?}", compiled_l.validation.diagnostics);
    let drill_mv_l = compiled_l
        .motion_plan
        .as_ref()
        .unwrap()
        .setups[0]
        .moves
        .iter()
        .find(|m| m.kind == "cycle_drill")
        .expect("lathe continuous cycle_drill");
    assert!(
        (drill_mv_l.z.unwrap() - (-30.0)).abs() < 1e-4,
        "Lathe U-drill depth_ref: full_dia must equal -30.0mm (0 cone), got {:?}",
        drill_mv_l.z
    );

    let mut sess_l = ExactSimSession::from_source(lathe_src, &opts).expect("exact lathe session");
    let lf0 = parse_exact_frame_binary(&sess_l.eval_frame(0, 0, 0.0, false)).unwrap();
    let lf_end = parse_exact_frame_binary(&sess_l.eval_frame(0, sess_l.segment_count(0), 1.0, false)).unwrap();
    let ltopo = analyze_frame_topology(&lf_end);
    assert_eq!((ltopo.degen, ltopo.bnd, ltopo.nm, ltopo.wind), (0, 0, 0, 0), "Exact 3D lathe U-drill must be 0/0/0/0 watertight");
    assert_ne!(lf_end.flags & FLAG_WATERTIGHT, 0);

    let lv0 = signed_mesh_volume_mm3(&lf0);
    let lvend = signed_mesh_volume_mm3(&lf_end);
    // Lathe Exact 3D revolves a 270° cutaway (0.75 of full 360° cylinder).
    let expected_l_removed = 0.75 * PI * 10.0_f64.powi(2) * 30.0;
    let actual_l_removed = lv0 - lvend;
    let err_l = (actual_l_removed - expected_l_removed).abs() / expected_l_removed;
    assert!(
        err_l < 0.005,
        "Exact 3D lathe U-drill volume {actual_l_removed:.1} mm³ vs exact flat-bottom {expected_l_removed:.1} mm³ (err {:.2}%)",
        err_l * 100.0
    );
}

// ============================================================================
// 5. Addendum #323: Conical chamfer/countersink vertical plunge in 9.10mm slots
// ============================================================================

#[test]
fn chamfer_csk10_plunge_in_910mm_slot_no_counterbore_gouge() {
    for (tool_type, tip_rad_clause) in [
        ("countersink", ", tip_rad: 0.0mm"),
        ("chamfer_mill", ", tip_rad: 0.0mm"),
        ("chamfer_mill", ", tip_rad: 0.2mm"),
    ] {
        let src = format!(
            r#"
clearnc v1
program "Slot_EdgeBreak_No_Plunge_Gouge" {{
  flavor: mill_3axis
  units: metric
  material: "6061-T6 Aluminum"
}}
stock {{ form: block, size: (112mm, 88mm, 30mm) }}
tools {{
  tool slot_8 {{ pocket: 1, type: flat_end_mill, dia: 8mm, flutes: 3, flute_len: 23mm, reach: 26mm, center_cutting: true }}
  tool csk_10 {{ pocket: 2, type: {tool_type}, dia: 10mm, angle: 90deg{tip_rad_clause}, reach: 32mm }}
}}
safety {{ retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }}
contour slot_rl {{ rect center: (-38mm,  18mm), size: (15mm, 9.10mm), corner_rad: 4.55mm }}
contour slot_rr {{ rect center: ( 38mm,  18mm), size: (15mm, 9.10mm), corner_rad: 4.55mm }}
contour slot_fl {{ rect center: (-38mm, -18mm), size: (15mm, 9.10mm), corner_rad: 4.55mm }}
contour slot_fr {{ rect center: ( 38mm, -18mm), size: (15mm, 9.10mm), corner_rad: 4.55mm }}
setup "Op 1" (axis: +Z) {{
  workholding {{ type: vise, jaw_top_z: -24mm }}
  datum {{ work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }}
  step "Mill 4x 9.10x15mm slots" {{
    defaults {{ tool: slot_8, z_top: 0mm, z_bottom: -15mm, speed: 3600 rpm }}
    pocket {{ boundary: slot_rl, step_down: 5mm, step_over: 25%, leave_wall: 0mm, entry: helix(dia: 0.7mm, ramp: 2deg), feed: 600 mm/min }}
    pocket {{ boundary: slot_rr, step_down: 5mm, step_over: 25%, leave_wall: 0mm, entry: helix(dia: 0.7mm, ramp: 2deg), feed: 600 mm/min }}
    pocket {{ boundary: slot_fl, step_down: 5mm, step_over: 25%, leave_wall: 0mm, entry: helix(dia: 0.7mm, ramp: 2deg), feed: 600 mm/min }}
    pocket {{ boundary: slot_fr, step_down: 5mm, step_over: 25%, leave_wall: 0mm, entry: helix(dia: 0.7mm, ramp: 2deg), feed: 600 mm/min }}
  }}
  step "Edge break 0.3mm on 4x slots" {{
    defaults {{ tool: csk_10, z_face: 0mm, tip_offset: 0.5mm, size: 0.3mm, speed: 3500 rpm, feed: 500 mm/min }}
    edge_break {{ contour: slot_rl, side: inside }}
    edge_break {{ contour: slot_rr, side: inside }}
    edge_break {{ contour: slot_fl, side: inside }}
    edge_break {{ contour: slot_fr, side: inside }}
  }}
}}
"#
        );

        let opts = ExactSessionOptions::default();
        let mut sess = ExactSimSession::from_source(&src, &opts).expect("slot edge_break session");
        let n_segs = sess.segment_count(0);
        let f_end = parse_exact_frame_binary(&sess.eval_frame(0, n_segs, 1.0, false)).unwrap();
        let topo = analyze_frame_topology(&f_end);
        assert_eq!(
            (topo.degen, topo.bnd, topo.nm, topo.wind),
            (0, 0, 0, 0),
            "{tool_type}{tip_rad_clause}: slot edge_break mesh must be 0/0/0/0 watertight"
        );
        assert_ne!(f_end.flags & FLAG_WATERTIGHT, 0);

        // Measure max slot opening half-width in Y at Z = 0.0mm around each of the 4 slot centers.
        // True opening is 9.10 + 2*0.30 = 9.70mm (half-width = 4.85mm).
        // With the old full-diameter plunge gouge bug, Ø10mm cylinder carved half-width >= 5.00mm!
        let slot_centers = [(-38.0f64, 18.0f64), (38.0, 18.0), (-38.0, -18.0), (38.0, -18.0)];
        let tc = f_end.tri_count as usize;
        for &(scx, scy) in &slot_centers {
            let mut max_dy_at_top = 0.0f64;
            for t in 0..tc {
                let b = t * 27;
                for vi in 0..3 {
                    let vx = f_end.tri_data[b + vi * 9] as f64;
                    let vy = f_end.tri_data[b + vi * 9 + 1] as f64;
                    let vz = f_end.tri_data[b + vi * 9 + 2] as f64;
                    // Look at chamfer / slot rim vertices near top face within local slot region
                    if vz.abs() < 0.02
                        && (vx - scx).abs() < 8.5
                        && (vy - scy).abs() < 6.0
                        && (vy - scy).abs() > 4.0
                    {
                        max_dy_at_top = max_dy_at_top.max((vy - scy).abs());
                    }
                }
            }
            let opening_w = 2.0 * max_dy_at_top;
            assert!(
                opening_w > 9.55 && opening_w < 9.85,
                "{tool_type}{tip_rad_clause} slot ({scx},{scy}): top Z=0 opening width {opening_w:.3}mm must be ~9.70mm (NOT >=10.0mm counterbore gouge!)"
            );
        }
    }
}

// ============================================================================
// 6. v0.25.7: Drill & U-Drill Peck-Greater-Than-Or-Equal-To-Depth Guard
// ============================================================================

fn all_gcode_text(res: &clearnc::CompileResult) -> String {
    match res.gcode.as_ref() {
        Some(clearnc::CompiledGcode::Single(s)) => s.clone(),
        Some(clearnc::CompiledGcode::Setups(map)) => map.values().cloned().collect::<Vec<_>>().join("\n"),
        None => String::new(),
    }
}

#[test]
fn udrill_lathe_peck_ge_depth_no_warning_and_single_pass_gcode() {
    let make_src = |depth_mm: f64, peck_mm: f64| {
        format!(
            r#"
clearnc v1
program "UDrill_Lathe_Peck_Guard" {{
  flavor: lathe
  units: metric
  material: "EN24T Steel"
}}
stock {{ form: round_bar, dia: 50mm, length: 60mm }}
tools {{
  tool drill_20 {{ station: 1, type: u_drill, dia: 20mm, max_depth: 60mm, reach: 65mm }}
}}
safety {{ max_spindle: 3000 rpm, safe_index: (dia 120mm, z 30mm), clearance_rad: 2mm, clearance_z: 2mm }}
setup "Op 1" {{
  workholding {{ chuck: hard_3jaw, grip_len: 18mm, jaw_face_z: -42mm }}
  datum {{ z_zero: finished_front_face }}
  step "Recess U-Drill" {{
    drill {{ tool: drill_20, depth: {depth_mm}mm, peck: {peck_mm}mm, speed: 880 rpm, feed: 0.29 mm/rev, coolant: flood }}
  }}
}}
"#
        )
    };

    // peck (7mm) > depth (4mm) and peck (4mm) == depth (4mm): single continuous pass, ZERO udrill_peck_discouraged, NO G74!
    for &(depth_mm, peck_mm) in &[(4.0, 7.0), (4.0, 4.0)] {
        for controller in ["fanuc_lathe", "haas_st20"] {
            let res = clearnc::compile_program(&make_src(depth_mm, peck_mm), Some(controller), None, None);
            assert!(res.ok, "Lathe U-drill depth={depth_mm} peck={peck_mm} ({controller}) failed: {:?}", res.validation.diagnostics);
            assert!(
                !has_warning(&res.validation, "udrill_peck_discouraged"),
                "depth={depth_mm}mm peck={peck_mm}mm ({controller}) must NOT emit udrill_peck_discouraged! Diagnostics: {:?}",
                res.validation.diagnostics
            );
            let plan = res.motion_plan.as_ref().expect("motion plan");
            let drill_mv = plan.setups[0]
                .moves
                .iter()
                .find(|m| matches!(m.kind.as_str(), "cycle_drill" | "cycle_peck"))
                .expect("drill cycle move");
            assert_eq!(
                drill_mv.kind, "cycle_drill",
                "depth={depth_mm}mm peck={peck_mm}mm must emit cycle_drill, not cycle_peck"
            );
            assert_eq!(drill_mv.meta["peck_mm"].as_f64().unwrap_or(0.0), 0.0);

            let gc = all_gcode_text(&res);
            assert!(
                !gc.contains("G74"),
                "Lathe single-pass U-drill (depth={depth_mm}, peck={peck_mm}, {controller}) must NOT emit G74 peck cycle!\n{gc}"
            );
            assert!(
                gc.contains("G01 Z-4."),
                "Lathe single-pass U-drill ({controller}) should emit clean G01 Z-4. continuous plunge!\n{gc}"
            );
            let health = res.process_health.as_ref().expect("lathe process_health");
            let op_h = health.ops.iter().find(|o| o.op_kind == "drill").expect("lathe drill health");
            let doc_g = op_h.doc.as_ref().expect("lathe peck gauge");
            assert_eq!(
                doc_g.status, "optimal",
                "Lathe U-drill single-pass (depth={depth_mm}, peck={peck_mm}) peck gauge must be optimal, got {:?} ({:?})",
                doc_g.status, doc_g.note
            );
        }
    }

    // Optimal U-drill speed/feed with depth=4mm, peck=7mm must report overall health "optimal" (green card!)
    let optimal_shallow = r#"
clearnc v1
program "UDrill_Lathe_Optimal_Health" {
  flavor: lathe
  units: metric
  material: "1045 Carbon Steel"
}
stock { form: round_bar, dia: 50mm, length: 60mm }
tools {
  tool drill_20 { station: 1, type: u_drill, dia: 20mm, max_depth: 60mm, reach: 65mm }
}
safety { max_spindle: 3500 rpm, safe_index: (dia 120mm, z 30mm), clearance_rad: 2mm, clearance_z: 2mm }
setup "Op 1" {
  workholding { chuck: hard_3jaw, grip_len: 18mm, jaw_face_z: -42mm }
  datum { z_zero: finished_front_face }
  step "Recess U-Drill" {
    drill { tool: drill_20, depth: 4mm, peck: 7mm, speed: 2400 rpm, feed: 0.10 mm/rev, coolant: through_spindle }
  }
}
"#;
    let res_opt = clearnc::compile_program(optimal_shallow, Some("fanuc_lathe"), None, None);
    assert!(res_opt.ok, "Optimal shallow U-drill failed: {:?}", res_opt.validation.diagnostics);
    let h_opt = res_opt.process_health.as_ref().expect("process_health");
    assert_eq!(
        h_opt.ops[0].overall_status, "optimal",
        "Lathe U-drill depth=4mm peck=7mm with optimal speed/feed must report overall_status == optimal, got {:?} (doc={:?})",
        h_opt.ops[0].overall_status, h_opt.ops[0].doc
    );

    // peck (7mm) < depth (20mm): actual multi-peck WILL occur -> MUST still warn udrill_peck_discouraged, flag health high & emit G74!
    let res_deep = clearnc::compile_program(&make_src(20.0, 7.0), Some("fanuc_lathe"), None, None);
    assert!(res_deep.ok);
    assert!(
        has_warning(&res_deep.validation, "udrill_peck_discouraged"),
        "Lathe U-drill depth=20mm peck=7mm MUST still emit udrill_peck_discouraged warning!"
    );
    let h_deep = res_deep.process_health.as_ref().expect("deep process_health");
    let doc_deep = h_deep.ops[0].doc.as_ref().expect("deep peck gauge");
    assert_eq!(
        doc_deep.status, "high",
        "Lathe U-drill depth=20mm peck=7mm peck gauge MUST still be flagged high, got {:?}",
        doc_deep.status
    );
    let gc_deep = all_gcode_text(&res_deep);
    assert!(
        gc_deep.contains("G74"),
        "Lathe multi-peck drill (depth=20mm, peck=7mm) must preserve G74 peck cycle!\n{gc_deep}"
    );
}

#[test]
fn udrill_mill_and_millturn_peck_ge_depth_no_warning_and_single_pass_gcode() {
    let make_mill_src = |depth_mm: f64, peck_mm: f64| {
        format!(
            r#"
clearnc v1
program "UDrill_Mill_Peck_Guard" {{
  flavor: mill_3axis
  units: metric
  material: "1045 Carbon Steel"
}}
stock {{ form: block, size: (100mm, 100mm, 40mm) }}
tools {{
  tool ud20 {{ pocket: 1, type: u_drill, dia: 20mm, max_depth: 60mm, reach: 65mm }}
}}
safety {{ retract_z: 30mm, clearance_z: 2mm }}
points holes {{ (0mm, 0mm) }}
setup "Op 1" (axis: +Z) {{
  datum {{ work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }}
  step "U-Drill" {{
    drill {{ tool: ud20, at: holes, z_top: 0mm, depth: {depth_mm}mm, peck: {peck_mm}mm, speed: 2400 rpm, feed: 240 mm/min, coolant: flood }}
  }}
}}
"#
        )
    };

    // Mill U-drill: depth=4mm, peck=7mm and depth=4mm, peck=4mm -> 0 udrill_peck_discouraged, G81 (no G83/G73)
    for &(depth_mm, peck_mm) in &[(4.0, 7.0), (4.0, 4.0)] {
        let res = clearnc::compile_program(&make_mill_src(depth_mm, peck_mm), Some("fanuc_mill"), None, None);
        assert!(res.ok, "Mill U-drill depth={depth_mm} peck={peck_mm} failed: {:?}", res.validation.diagnostics);
        assert!(
            !has_warning(&res.validation, "udrill_peck_discouraged"),
            "Mill U-drill depth={depth_mm}mm peck={peck_mm}mm must NOT emit udrill_peck_discouraged! Diagnostics: {:?}",
            res.validation.diagnostics
        );
        let plan = res.motion_plan.as_ref().expect("motion plan");
        let drill_mv = plan.setups[0]
            .moves
            .iter()
            .find(|m| matches!(m.kind.as_str(), "cycle_drill" | "cycle_peck"))
            .expect("mill drill move");
        assert_eq!(drill_mv.kind, "cycle_drill");
        assert_eq!(drill_mv.meta["peck_mm"].as_f64().unwrap_or(0.0), 0.0);

        let gc = all_gcode_text(&res);
        assert!(gc.contains("G81"), "Mill single-pass U-drill must emit G81!\n{gc}");
        assert!(!gc.contains("G83") && !gc.contains("G73"), "Mill single-pass U-drill must NOT emit G83/G73!\n{gc}");
        let h_mill = res.process_health.as_ref().expect("mill process_health");
        assert_eq!(
            h_mill.ops[0].doc.as_ref().expect("mill peck gauge").status,
            "optimal",
            "Mill U-drill single-pass (depth={depth_mm}, peck={peck_mm}) peck gauge must be optimal"
        );
        assert_eq!(
            h_mill.ops[0].overall_status,
            "optimal",
            "Mill U-drill single-pass (depth={depth_mm}, peck={peck_mm}) overall health must be optimal, got {:?}",
            h_mill.ops[0]
        );
    }

    // Mill U-drill: depth=20mm, peck=7mm -> MUST still warn udrill_peck_discouraged, flag health high & emit G83/G73
    let res_mill_deep = clearnc::compile_program(&make_mill_src(20.0, 7.0), Some("fanuc_mill"), None, None);
    assert!(res_mill_deep.ok);
    assert!(
        has_warning(&res_mill_deep.validation, "udrill_peck_discouraged"),
        "Mill U-drill depth=20mm peck=7mm MUST still emit udrill_peck_discouraged!"
    );
    let h_mill_deep = res_mill_deep.process_health.as_ref().expect("mill deep process_health");
    assert_eq!(
        h_mill_deep.ops[0].doc.as_ref().expect("mill deep peck gauge").status,
        "high",
        "Mill U-drill depth=20mm peck=7mm peck gauge MUST still be flagged high"
    );
    let gc_mill_deep = all_gcode_text(&res_mill_deep);
    assert!(
        gc_mill_deep.contains("G83") || gc_mill_deep.contains("G73"),
        "Mill multi-peck drill (depth=20mm, peck=7mm) must preserve G83/G73!\n{gc_mill_deep}"
    );

    // Mill-Turn centerline U-drill: depth=4mm, peck=7mm -> 0 udrill_peck_discouraged & single-pass (no G74)
    let make_mt_src = |depth_mm: f64, peck_mm: f64| {
        format!(
            r#"
clearnc v1
program "UDrill_MillTurn_Peck_Guard" {{
  flavor: mill_turn
  units: metric
  material: "1045 Carbon Steel"
}}
stock {{ form: round_bar, dia: 50mm, length: 60mm }}
tools {{
  tool ud20 {{ station: 1, type: u_drill, dia: 20mm, max_depth: 60mm, reach: 65mm }}
}}
safety {{ max_spindle: 3000 rpm, safe_index: (dia 120mm, z 30mm), clearance_rad: 2mm, clearance_z: 2mm }}
setup "Op 1" {{
  workholding {{ chuck: hard_3jaw, grip_len: 18mm, jaw_face_z: -42mm }}
  datum {{ z_zero: finished_front_face }}
  step "Centerline U-Drill" {{
    drill {{ tool: ud20, depth: {depth_mm}mm, peck: {peck_mm}mm, speed: 1200 rpm, feed: 0.12 mm/rev, coolant: flood }}
  }}
}}
"#
        )
    };
    let res_mt_shallow = clearnc::compile_program(&make_mt_src(4.0, 7.0), None, None, None);
    assert!(res_mt_shallow.ok, "Mill-Turn shallow U-drill failed: {:?}", res_mt_shallow.validation.diagnostics);
    assert!(
        !has_warning(&res_mt_shallow.validation, "udrill_peck_discouraged"),
        "Mill-Turn U-drill depth=4mm peck=7mm must NOT emit udrill_peck_discouraged!"
    );
    let gc_mt_shallow = all_gcode_text(&res_mt_shallow);
    assert!(!gc_mt_shallow.contains("G74"), "Mill-Turn single-pass U-drill must NOT emit G74!\n{gc_mt_shallow}");

    let res_mt_deep = clearnc::compile_program(&make_mt_src(20.0, 7.0), None, None, None);
    assert!(res_mt_deep.ok);
    assert!(
        has_warning(&res_mt_deep.validation, "udrill_peck_discouraged"),
        "Mill-Turn U-drill depth=20mm peck=7mm MUST still emit udrill_peck_discouraged!"
    );
    let gc_mt_deep = all_gcode_text(&res_mt_deep);
    assert!(gc_mt_deep.contains("G74"), "Mill-Turn multi-peck drill (depth=20mm, peck=7mm) must emit G74!\n{gc_mt_deep}");
}

#[test]
fn twist_drill_shallow_hole_peck_ge_depth_no_false_too_deep_and_clean_g81() {
    let make_src = |depth_mm: f64, peck_mm: f64| {
        format!(
            r#"
clearnc v1
program "TwistDrill_Shallow_Peck_Guard" {{
  flavor: mill_3axis
  units: metric
  material: "304 Stainless Steel"
}}
stock {{ form: block, size: (100mm, 100mm, 40mm) }}
tools {{
  tool d10 {{ pocket: 1, type: twist_drill, dia: 10mm, material: hss_co, angle: 135deg, max_depth: 50mm, reach: 55mm }}
}}
safety {{ retract_z: 30mm, clearance_z: 2mm }}
points holes {{ (0mm, 0mm) }}
setup "Op 1" (axis: +Z) {{
  datum {{ work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }}
  step "Drill Stainless" {{
    drill {{ tool: d10, at: holes, z_top: 0mm, depth: {depth_mm}mm, peck: {peck_mm}mm, speed: 450 rpm, feed: 45 mm/min, coolant: flood }}
  }}
}}
"#
        )
    };

    // Ø10mm HSS-Co in 304 Stainless: peck_max = 6.0mm (limit 6.9mm).
    // depth=4mm, peck=7mm -> effective single-pass depth is 4mm (<= 6.9mm): NO false "peck depth is too deep" & clean G81!
    let res_shallow = clearnc::compile_program(&make_src(4.0, 7.0), Some("fanuc_mill"), None, None);
    assert!(res_shallow.ok, "Shallow twist drill failed: {:?}", res_shallow.validation.diagnostics);
    assert!(
        !has_warning(&res_shallow.validation, "mill_drill_peck_too_deep"),
        "Shallow hole (depth=4mm, peck=7mm) must NOT emit false mill_drill_peck_too_deep warning! Diagnostics: {:?}",
        res_shallow.validation.diagnostics
    );
    let gc_shallow = all_gcode_text(&res_shallow);
    assert!(gc_shallow.contains("G81"), "Shallow twist drill (peck >= depth) must emit G81!\n{gc_shallow}");
    assert!(!gc_shallow.contains("G83") && !gc_shallow.contains("G73"), "Shallow twist drill (peck >= depth) must NOT emit G83/G73!\n{gc_shallow}");

    // Deep hole (depth=20mm, peck=7mm) -> actual 7mm peck (> 6.9mm limit): MUST still emit mill_drill_peck_too_deep & G83/G73!
    let res_deep = clearnc::compile_program(&make_src(20.0, 7.0), Some("fanuc_mill"), None, None);
    assert!(res_deep.ok);
    assert!(
        has_warning(&res_deep.validation, "mill_drill_peck_too_deep"),
        "Deep hole (depth=20mm, peck=7mm) MUST still emit mill_drill_peck_too_deep warning!"
    );
    let gc_deep = all_gcode_text(&res_deep);
    assert!(
        gc_deep.contains("G83") || gc_deep.contains("G73"),
        "Deep twist drill (depth=20mm, peck=7mm) must preserve G83/G73!\n{gc_deep}"
    );
}
