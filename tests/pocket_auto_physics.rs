//! Regression tests for Pocket Auto-Defaults & Cycle-Time Physics Fixes (v0.24.11):
//! 1. Context-coupled Auto-Defaults audit for `step_down` (deleting `step_down` matches the
//!    audited Auto preview value 1:1 even when explicit `step_over` / `strategy` triggers HEM).
//! 2. Auto-HEM (`15% D` low-ae) for deep / open / high-L/D work-hardening pockets when `step_over`
//!    is omitted, plus scoping the `0.14*D` clamp to full-slot / closed-pocket opening (`ae >= 0.85*D`).
//! 3. Zero phantom micro-sliver Z-levels (equal-pass `step_down` rounds UP to 0.01mm so `n * ap >= span`).
//! 4. Faster cleared-air `micro_lift` reposition feed (`>= 3000 mm/min` floor on slow alloys, capped
//!    by machine/tool `max_feed` and `6000 mm/min`).
//! 5. Zero `step_over` drift between `adaptive_mill` and `process_health` when `step_over` is omitted.

use clearnc::compile_program_full;

fn decode_b64_heights(b64: &str, scale: f64) -> Vec<f64> {
    const TABLE: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut lut = [255u8; 256];
    for (i, &c) in TABLE.iter().enumerate() {
        lut[c as usize] = i as u8;
    }
    let mut bytes = Vec::with_capacity(b64.len() * 3 / 4);
    let mut acc: u32 = 0;
    let mut bits: u32 = 0;
    for &b in b64.as_bytes() {
        if b == b'=' {
            break;
        }
        let v = lut[b as usize];
        if v == 255 {
            continue;
        }
        acc = (acc << 6) | (v as u32);
        bits += 6;
        if bits >= 8 {
            bits -= 8;
            bytes.push(((acc >> bits) & 0xff) as u8);
        }
    }
    bytes
        .chunks_exact(2)
        .map(|c| (i16::from_le_bytes([c[0], c[1]]) as f64) * scale)
        .collect()
}

fn removed_volume_cm3(res: &clearnc::CompileResult) -> f64 {
    let sim = res.simulation.as_ref().expect("simulation populated");
    let mill = sim.setups[0].mill.as_ref().expect("mill sim data");
    let init = decode_b64_heights(&mill.initial_z_b64, mill.height_scale);
    let fin = decode_b64_heights(&mill.final_z_b64, mill.height_scale);
    let dx = (mill.stock_max[0] - mill.stock_min[0]) / (mill.nx as f64);
    let dy = (mill.stock_max[1] - mill.stock_min[1]) / (mill.ny as f64);
    let cell_area = dx * dy;
    let vol_mm3: f64 = init
        .iter()
        .zip(fin.iter())
        .map(|(&z0, &z1)| (z0 - z1).max(0.0) * cell_area)
        .sum();
    vol_mm3 / 1000.0
}

#[derive(Debug)]
struct PocketMetrics {
    cycle_min: f64,
    cut_min: f64,
    repo_min: f64,
    z_levels: Vec<f64>,
    last_pass_mm: f64,
    min_cut_feed: f64,
    max_cut_feed: f64,
    min_repo_xy_feed: f64,
    max_repo_xy_feed: f64,
    micro_lift_xy_count: usize,
    ph_defl_um: f64,
    ph_mrr: f64,
    vol_cm3: f64,
    collisions: usize,
}

fn inspect_pocket_metrics(res: &clearnc::CompileResult) -> PocketMetrics {
    let mp = res.motion_plan.as_ref().expect("motion_plan");
    let moves = &mp.setups[0].moves;

    let mut cur_x = 0.0f64;
    let mut cur_y = 0.0f64;
    let mut cur_z = 50.0f64;
    let mut z_levels: Vec<f64> = Vec::new();
    let mut cut_min = 0.0f64;
    let mut repo_min = 0.0f64;
    let mut min_cut_feed = f64::INFINITY;
    let mut max_cut_feed = 0.0f64;
    let mut min_repo_xy_feed = f64::INFINITY;
    let mut max_repo_xy_feed = 0.0f64;
    let mut micro_lift_xy_count = 0usize;

    for m in moves {
        let nx = m.x.unwrap_or(cur_x);
        let ny = m.y.unwrap_or(cur_y);
        let nz = m.z.unwrap_or(cur_z);
        let dx = nx - cur_x;
        let dy = ny - cur_y;
        let dz = nz - cur_z;
        let xy = dx.hypot(dy);
        let dist = (xy * xy + dz * dz).sqrt();

        let is_micro_lift = m.meta.get("micro_lift").and_then(|v| v.as_bool()) == Some(true);
        let is_reentry = m.meta.get("micro_lift_reentry").and_then(|v| v.as_bool()) == Some(true);

        if matches!(m.kind.as_str(), "linear" | "arc_cw" | "arc_ccw") {
            let feed = m.feed.unwrap_or(430.0).max(1.0);
            if is_micro_lift {
                repo_min += dist / feed;
                if xy > 0.5 && dz.abs() < 1e-4 {
                    micro_lift_xy_count += 1;
                    min_repo_xy_feed = min_repo_xy_feed.min(feed);
                    max_repo_xy_feed = max_repo_xy_feed.max(feed);
                }
            } else if is_reentry {
                repo_min += dist / feed;
            } else if nz < -1e-4 && xy > 0.2 {
                // Record unique cutting Z levels (flat XY cutting passes)
                if dz.abs() < 1e-4 {
                    let zr = (nz * 1000.0).round() / 1000.0;
                    if !z_levels.iter().any(|&z| (z - zr).abs() < 0.005) {
                        z_levels.push(zr);
                    }
                    min_cut_feed = min_cut_feed.min(feed);
                    max_cut_feed = max_cut_feed.max(feed);
                }
                cut_min += dist / feed;
            }
        }
        cur_x = nx;
        cur_y = ny;
        cur_z = nz;
    }
    z_levels.sort_by(|a, b| b.partial_cmp(a).unwrap()); // descending: -7.4, -14.8, ..., -37.0
    let last_pass_mm = if z_levels.len() >= 2 {
        (z_levels[z_levels.len() - 2] - z_levels[z_levels.len() - 1]).abs()
    } else if z_levels.len() == 1 {
        z_levels[0].abs()
    } else {
        0.0
    };

    let ph_op = res
        .process_health
        .as_ref()
        .expect("process_health")
        .ops
        .iter()
        .find(|o| o.op_kind == "pocket")
        .expect("pocket process_health op");

    let sim = res.simulation.as_ref().expect("simulation");
    let cycle_min = res.estimated_cycle_seconds.unwrap_or(0.0) / 60.0;

    PocketMetrics {
        cycle_min,
        cut_min,
        repo_min,
        z_levels,
        last_pass_mm,
        min_cut_feed,
        max_cut_feed,
        min_repo_xy_feed,
        max_repo_xy_feed,
        micro_lift_xy_count,
        ph_defl_um: ph_op.deflection_um,
        ph_mrr: ph_op.mrr_cm3_min,
        vol_cm3: removed_volume_cm3(res),
        collisions: sim.collision_count,
    }
}

fn mocha03_open_l_cavity_src(sd_field: &str, so_field: &str, extra_tool_fields: &str) -> String {
    // SUS304 170 HB, rough_12 Ø12mm 4FL (flute_len: 44mm, reach: 45mm, L/D=3.75),
    // open L-cavity z: 0..-37.0mm (~381 cm³ removed), entry: ramp(3deg),
    // leave_wall: 0.25mm, comp_mode: cam, speed: 1800 rpm, feed: 430 mm/min.
    format!(
        r#"clearnc v1
program "MOCHA03_Pocket_4Variant" {{
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}}
stock {{ form: block, size: (160mm, 140mm, 55mm) }}
tools {{
  tool rough_12 {{ pocket: 1, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 44mm, reach: 45mm, center_cutting: true, material: coated_carbide{extra_tool_fields} }}
}}
contour open_l_cavity {{
  polygon points: [
    (-25mm, -50mm),
    ( 80mm, -50mm),
    ( 80mm,  70mm),
    ( 15mm,  70mm),
    ( 15mm,  10mm),
    (-25mm,  10mm)
  ]
}}
setup "Op 3 - Open L-Cavity" (axis: +Z) {{
  workholding {{ type: vise, grip_z: 10mm, jaw_top_z: -45mm }}
  datum {{ work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }}
  safety {{ retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }}
  step "Rough Open L-Cavity" {{
    pocket {{
      tool: rough_12
      boundary: open_l_cavity
      z_top: 0mm
      z_bottom: -37.0mm
      {sd_field}
      {so_field}
      entry: ramp(angle: 3deg)
      leave_wall: 0.25mm
      comp_mode: cam
      speed: 1800 rpm
      feed: 430 mm/min
      coolant: flood
    }}
  }}
}}
"#
    )
}

#[test]
fn mocha03_sus304_four_variants_audit_hem_sliver_reposition_and_volume_parity() {
    let src_a = mocha03_open_l_cavity_src("step_down: 4.4mm", "step_over: 15%", "");
    let src_b = mocha03_open_l_cavity_src("", "step_over: 15%", "");
    let src_c = mocha03_open_l_cavity_src("step_down: 4.4mm", "", "");
    let src_d = mocha03_open_l_cavity_src("", "", "");

    let res_a = compile_program_full(&src_a, Some("mitsubishi_m80"), None, None, Some(false), Some("fast"));
    let res_b = compile_program_full(&src_b, Some("mitsubishi_m80"), None, None, Some(false), Some("fast"));
    let res_c = compile_program_full(&src_c, Some("mitsubishi_m80"), None, None, Some(false), Some("fast"));
    let res_d = compile_program_full(&src_d, Some("mitsubishi_m80"), None, None, Some(false), Some("fast"));

    for (label, res) in [("A", &res_a), ("B", &res_b), ("C", &res_c), ("D", &res_d)] {
        assert!(
            res.ok,
            "Variant {label} failed compilation:\n{}",
            res.validation.format_human()
        );
    }

    let ma = inspect_pocket_metrics(&res_a);
    let mb = inspect_pocket_metrics(&res_b);
    let mc = inspect_pocket_metrics(&res_c);
    let md = inspect_pocket_metrics(&res_d);

    println!("=== 4-Variant SUS304 Open L-Cavity Post-Fix Metrics ===");
    println!("A (sd=4.4, so=15%):  cycle={:.1}m (cut={:.1}m, repo={:.1}m), z_lvls={} (last={:.2}mm), cutF={:.1}, repoF={:.1}, defl={:.1}um, mrr={:.2}, vol={:.2}cm3, coll={}",
        ma.cycle_min, ma.cut_min, ma.repo_min, ma.z_levels.len(), ma.last_pass_mm, ma.max_cut_feed, ma.max_repo_xy_feed, ma.ph_defl_um, ma.ph_mrr, ma.vol_cm3, ma.collisions);
    println!("B (sd=AUTO, so=15%): cycle={:.1}m (cut={:.1}m, repo={:.1}m), z_lvls={} (last={:.2}mm), cutF={:.1}, repoF={:.1}, defl={:.1}um, mrr={:.2}, vol={:.2}cm3, coll={}",
        mb.cycle_min, mb.cut_min, mb.repo_min, mb.z_levels.len(), mb.last_pass_mm, mb.max_cut_feed, mb.max_repo_xy_feed, mb.ph_defl_um, mb.ph_mrr, mb.vol_cm3, mb.collisions);
    println!("C (sd=4.4, so=AUTO): cycle={:.1}m (cut={:.1}m, repo={:.1}m), z_lvls={} (last={:.2}mm), cutF={:.1}, repoF={:.1}, defl={:.1}um, mrr={:.2}, vol={:.2}cm3, coll={}",
        mc.cycle_min, mc.cut_min, mc.repo_min, mc.z_levels.len(), mc.last_pass_mm, mc.max_cut_feed, mc.max_repo_xy_feed, mc.ph_defl_um, mc.ph_mrr, mc.vol_cm3, mc.collisions);
    println!("D (sd=AUTO, so=AUTO): cycle={:.1}m (cut={:.1}m, repo={:.1}m), z_lvls={} (last={:.2}mm), cutF={:.1}, repoF={:.1}, defl={:.1}um, mrr={:.2}, vol={:.2}cm3, coll={}",
        md.cycle_min, md.cut_min, md.repo_min, md.z_levels.len(), md.last_pass_mm, md.max_cut_feed, md.max_repo_xy_feed, md.ph_defl_um, md.ph_mrr, md.vol_cm3, md.collisions);

    // -------------------------------------------------------------------------
    // Fix 1 (P0): Context-Coupled Auto-Defaults Audit for `step_down`
    // -------------------------------------------------------------------------
    let audit_a = res_a.auto_defaults_audit.as_ref().expect("audit A");
    let op_a = &audit_a.ops[0];
    let sd_diff_a = op_a
        .explicit_diffs
        .iter()
        .find(|d| d.key == "step_down")
        .expect("Variant A step_down diff");
    let audit_b = res_b.auto_defaults_audit.as_ref().expect("audit B");
    let sd_applied_b = audit_b.ops[0]
        .auto_applied
        .iter()
        .find(|a| a.key == "step_down")
        .expect("Variant B auto_applied step_down");
    assert_eq!(
        sd_diff_a.auto_value, sd_applied_b.value,
        "Variant A audited auto step_down ({}) MUST exactly match Variant B actual auto step_down ({}) when step_down is deleted!",
        sd_diff_a.auto_value, sd_applied_b.value
    );
    assert_eq!(
        sd_diff_a.verdict, "conservative",
        "4.4mm vs coupled HEM 7.4mm must be 'conservative', not 'aggressive': {sd_diff_a:?}"
    );
    assert!(
        sd_diff_a.reason.contains("15% ae"),
        "Variant A step_down audit reason should reflect explicit 15% ae context: {}",
        sd_diff_a.reason
    );

    // Also verify Variant C's audited step_down matches Variant D's actual step_down when deleted!
    let audit_c = res_c.auto_defaults_audit.as_ref().expect("audit C");
    let sd_diff_c = audit_c.ops[0]
        .explicit_diffs
        .iter()
        .find(|d| d.key == "step_down")
        .expect("Variant C step_down diff");
    let audit_d = res_d.auto_defaults_audit.as_ref().expect("audit D");
    let sd_applied_d = audit_d.ops[0]
        .auto_applied
        .iter()
        .find(|a| a.key == "step_down")
        .expect("Variant D auto_applied step_down");
    assert_eq!(
        sd_diff_c.auto_value, sd_applied_d.value,
        "Variant C audited step_down ({}) must match Variant D ({}) when deleted!",
        sd_diff_c.auto_value, sd_applied_d.value
    );

    // -------------------------------------------------------------------------
    // Fix 2 (P0): Auto-HEM for Deep/Open Work-Hardening Pockets (Variant D)
    // -------------------------------------------------------------------------
    let so_applied_d = audit_d.ops[0]
        .auto_applied
        .iter()
        .find(|a| a.key == "step_over")
        .expect("Variant D auto_applied step_over");
    let so_pct_d: f64 = so_applied_d
        .value
        .trim_end_matches('%')
        .parse()
        .expect("numeric step_over%");
    assert!(
        so_pct_d <= 15.0 && so_pct_d >= 10.0,
        "Variant D must auto-select HEM step_over (12-15% D), got {}",
        so_applied_d.value
    );
    let sd_val_d: f64 = sd_applied_d
        .value
        .trim_end_matches("mm")
        .parse()
        .expect("numeric step_down");
    assert!(
        sd_val_d >= 14.0 && sd_val_d <= 24.0,
        "Variant D must select deep open-pocket distributed-deflection HEM step_down (~18.5mm), got {sd_val_d}mm"
    );
    // RCT 1.40x must be ON in Variant D (430 * 1.4003 ≈ 602.1 mm/min)
    assert!(
        md.max_cut_feed > 580.0,
        "Variant D must enable RCT (~602 mm/min), got {:.1} mm/min",
        md.max_cut_feed
    );
    assert!(
        md.ph_defl_um <= 22.5,
        "Variant D deflection must stay safe (<= 22.5um), got {:.1}um",
        md.ph_defl_um
    );
    // Realistic cycle time: Variant D must be dramatically faster than the old 243 min
    // AND faster than manual Variant A (4.4mm / 15%)!
    assert!(
        md.cycle_min < ma.cycle_min && md.cycle_min < 90.0,
        "Variant D cycle time ({:.1}m) must beat manual Variant A ({:.1}m) and stay realistic (< 90m)",
        md.cycle_min,
        ma.cycle_min
    );
    assert!(
        (md.cycle_min - mb.cycle_min).abs() < 1.0,
        "Variant D ({:.1}m) and Variant B ({:.1}m) should match closely at auto-HEM 15%",
        md.cycle_min,
        mb.cycle_min
    );

    // -------------------------------------------------------------------------
    // Fix 3 (P1): Zero Phantom Micro-Sliver Z-Levels
    // -------------------------------------------------------------------------
    assert_eq!(mb.z_levels.len(), 2, "Variant B should have 2 clean deep-flute HEM Z-levels: {:?}", mb.z_levels);
    assert_eq!(md.z_levels.len(), 2, "Variant D should have 2 clean deep-flute HEM Z-levels: {:?}", md.z_levels);
    assert!(
        mb.last_pass_mm >= 14.0 && md.last_pass_mm >= 14.0,
        "No micro-sliver last pass allowed: B={:.3}mm, D={:.3}mm",
        mb.last_pass_mm,
        md.last_pass_mm
    );

    // -------------------------------------------------------------------------
    // Fix 4 (P1): Faster Cleared-Air micro_lift Reposition Feed (>= 3000 mm/min)
    // -------------------------------------------------------------------------
    for (label, m) in [("A", &ma), ("B", &mb), ("C", &mc), ("D", &md)] {
        assert!(
            m.micro_lift_xy_count > 0,
            "Variant {label} expected micro-lift XY return chords"
        );
        assert!(
            m.min_repo_xy_feed >= 3000.0 && m.max_repo_xy_feed <= 6000.0,
            "Variant {label} open-air micro-lift XY feed must be floored at 3000 mm/min (<= 6000), got min={:.1}, max={:.1}",
            m.min_repo_xy_feed,
            m.max_repo_xy_feed
        );
    }
    // Cutting feed itself must remain untouched (RCT 602.1 on A/B/D, nominal 430 on C)
    assert!(
        (ma.min_cut_feed - 602.1).abs() < 1.0 && (ma.max_cut_feed - 602.1).abs() < 1.0,
        "Variant A cutting feed drifted: min={}, max={}",
        ma.min_cut_feed,
        ma.max_cut_feed
    );
    assert!(
        (mc.min_cut_feed - 430.0).abs() < 1.0 && (mc.max_cut_feed - 430.0).abs() < 1.0,
        "Variant C cutting feed drifted: min={}, max={}",
        mc.min_cut_feed,
        mc.max_cut_feed
    );

    // -------------------------------------------------------------------------
    // Fix 5 (P2): Zero step_over Drift Between adaptive_mill & process_health
    // -------------------------------------------------------------------------
    // Variant C omits step_over while keeping speed/feed/step_down explicit.
    // adaptive_mill uses 50% D (6.0mm), so process_health MRR must use 6.0mm:
    // 4.4mm * 6.0mm * 430 mm/min / 1000 = 11.352 cm³/min (NOT 45% = 10.22 cm³/min!).
    let expected_mrr_c = (4.4 * 6.0 * 430.0) / 1000.0;
    assert!(
        (mc.ph_mrr - expected_mrr_c).abs() < 0.05,
        "Variant C process_health MRR ({:.2}) must match adaptive_mill 50% D ({:.2}), not stale 45% D (10.22)!",
        mc.ph_mrr,
        expected_mrr_c
    );

    // -------------------------------------------------------------------------
    // Backend Contract (#147): is_finishing + resolved_recipe across all 4 variants
    // -------------------------------------------------------------------------
    assert!(!op_a.is_finishing, "Roughing pocket Variant A must have is_finishing == false");
    assert!(!audit_b.ops[0].is_finishing, "Roughing pocket Variant B must have is_finishing == false");
    assert!(!audit_c.ops[0].is_finishing, "Roughing pocket Variant C must have is_finishing == false");
    assert!(!audit_d.ops[0].is_finishing, "Roughing pocket Variant D must have is_finishing == false");

    let recipe_a = op_a.resolved_recipe.as_ref().expect("Variant A resolved_recipe");
    assert_eq!(recipe_a.strategy, "HEM Adaptive + RCT");
    assert!(recipe_a.rct_active);
    assert_eq!(recipe_a.rct_factor, Some(1.4));
    assert_eq!(recipe_a.z_levels, Some(9));
    let feed_a = recipe_a.params.iter().find(|p| p.key == "feed").expect("feed param A");
    assert_eq!(feed_a.origin, "manual");
    assert!(feed_a.inline_removable);
    assert_eq!(feed_a.effective_value.as_deref(), Some("602 mm/min"));

    let recipe_d = audit_d.ops[0]
        .resolved_recipe
        .as_ref()
        .expect("Variant D resolved_recipe");
    assert_eq!(recipe_d.strategy, "HEM Adaptive + RCT");
    assert!(recipe_d.rct_active);
    assert_eq!(recipe_d.rct_factor, Some(1.4));
    assert_eq!(recipe_d.z_levels, Some(2));
    let so_d = recipe_d.params.iter().find(|p| p.key == "step_over").expect("step_over param D");
    assert_eq!(so_d.origin, "auto");
    assert!(!so_d.inline_removable);
    assert_eq!(so_d.value, "15% (1.8 mm)");
    let sd_d = recipe_d.params.iter().find(|p| p.key == "step_down").expect("step_down param D");
    assert_eq!(sd_d.origin, "auto");
    assert!(!sd_d.inline_removable);
    assert_eq!(sd_d.value, "18.50 mm");

    let recipe_c = audit_c.ops[0]
        .resolved_recipe
        .as_ref()
        .expect("Variant C resolved_recipe");
    assert_eq!(recipe_c.strategy, "Adaptive Pocket");
    assert!(!recipe_c.rct_active);
    assert_eq!(recipe_c.rct_factor, None);
    assert_eq!(recipe_c.z_levels, Some(9));
    let so_c = recipe_c.params.iter().find(|p| p.key == "step_over").expect("step_over param C");
    assert_eq!(so_c.origin, "auto");
    assert!(!so_c.inline_removable);
    assert_eq!(so_c.value, "50% (6 mm)");

    // -------------------------------------------------------------------------
    // 3D Removed Volume Parity & Zero Collisions Across All 4 Variants
    // -------------------------------------------------------------------------
    for (label, m) in [("A", &ma), ("B", &mb), ("C", &mc), ("D", &md)] {
        assert_eq!(m.collisions, 0, "Variant {label} must have 0 collisions");
        assert!(m.vol_cm3 > 250.0, "Variant {label} removed volume too small: {:.2}cm3", m.vol_cm3);
        let rel_diff = (m.vol_cm3 - ma.vol_cm3).abs() / ma.vol_cm3.max(1.0);
        assert!(
            rel_diff < 0.01,
            "Variant {label} removed volume ({:.2}cm3) diverged from Variant A ({:.2}cm3) by {:.2}%",
            m.vol_cm3,
            ma.vol_cm3,
            rel_diff * 100.0
        );
    }
}

#[test]
fn context_coupled_audit_matches_single_key_deletion_even_when_baseline_is_conventional() {
    // 6061-T6 aluminum pocket: pure-auto baseline selects step_over = 45%,
    // while user explicitly writes step_over: 15% and step_down: 4.0mm.
    // Deleting step_down keeps step_over: 15% and triggers HEM deep step_down!
    let with_sd = r#"clearnc v1
program "Alu_Coupled_Audit" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
}
stock { form: block, size: (140mm, 100mm, 40mm) }
tools {
  tool em_10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 30mm, reach: 32mm, center_cutting: true, material: coated_carbide }
}
contour open_pkt { rect center: (30mm, 0mm), size: (90mm, 60mm), corner_rad: 6mm }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 8mm, jaw_top_z: -32mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }
  step "Rough" {
    pocket { tool: em_10, boundary: open_pkt, z_top: 0mm, z_bottom: -24mm, step_over: 15%, step_down: 4.0mm, speed: 9000 rpm, feed: 1800 mm/min, coolant: flood }
  }
}
"#;
    let without_sd = with_sd.replace("step_down: 4.0mm, ", "");

    let res_with = compile_program_full(with_sd, Some("mitsubishi_m80"), None, None, Some(false), Some("fast"));
    let res_without = compile_program_full(&without_sd, Some("mitsubishi_m80"), None, None, Some(false), Some("fast"));
    assert!(res_with.ok, "with_sd failed: {}", res_with.validation.format_human());
    assert!(res_without.ok, "without_sd failed: {}", res_without.validation.format_human());

    let sd_diff = res_with
        .auto_defaults_audit
        .as_ref()
        .unwrap()
        .ops[0]
        .explicit_diffs
        .iter()
        .find(|d| d.key == "step_down")
        .expect("step_down diff");
    let sd_applied = res_without
        .auto_defaults_audit
        .as_ref()
        .unwrap()
        .ops[0]
        .auto_applied
        .iter()
        .find(|a| a.key == "step_down")
        .expect("step_down auto_applied");
    let so_diff = res_with
        .auto_defaults_audit
        .as_ref()
        .unwrap()
        .ops[0]
        .explicit_diffs
        .iter()
        .find(|d| d.key == "step_over")
        .expect("step_over diff");

    assert_eq!(so_diff.auto_value, "45%", "6061-T6 baseline step_over should stay 45%");
    assert_eq!(
        sd_diff.auto_value, sd_applied.value,
        "Audited step_down ({}) must equal actual deleted-step_down HEM value ({})",
        sd_diff.auto_value, sd_applied.value
    );
    assert!(
        sd_diff.reason.contains("15% ae"),
        "Reason must reference explicit 15% ae: {}",
        sd_diff.reason
    );
}

#[test]
fn clamp_014d_scoped_to_full_slot_closed_pockets_not_partial_ae_open_pockets() {
    // 1) Partial-ae open SUS304 pocket with explicit step_over: 35% and L/D = 3.75:
    //    Should NOT be slammed down to 0.14*D (1.68mm), since ae = 4.2mm < 0.85*D (10.2mm).
    let open_35 = mocha03_open_l_cavity_src("", "step_over: 35%", "");
    let res_open = compile_program_full(&open_35, Some("mitsubishi_m80"), None, None, Some(false), Some("fast"));
    assert!(res_open.ok, "open_35 failed: {}", res_open.validation.format_human());
    let open_sd: f64 = res_open
        .auto_derived_ops[0]
        .fields
        .iter()
        .find(|f| f.field == "step_down")
        .expect("open_35 step_down")
        .value
        .trim_end_matches("mm")
        .parse()
        .unwrap();
    assert!(
        open_sd > 1.68 + 0.3,
        "Partial-ae (35%) open pocket must NOT hit 0.14*D (1.68mm) full-slot clamp, got {open_sd}mm"
    );

    // 2) Closed SUS304 pocket with explicit step_over: 35% (causes 100% full-width opening pass)
    //    and L/D = 3.75: MUST still be protected by the 0.14*D (<= 1.68mm) full-slot clamp,
    //    AND must NOT emit a phantom 0.01mm micro-sliver Z-level on 37.0mm depth!
    let closed_35 = r#"clearnc v1
program "SUS304_Closed_FullSlot_Clamp" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (160mm, 140mm, 55mm) }
tools {
  tool rough_12 { pocket: 1, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 44mm, reach: 45mm, center_cutting: true, material: coated_carbide }
}
contour closed_cav { rect center: (0mm, 0mm), size: (60mm, 50mm), corner_rad: 8mm }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 10mm, jaw_top_z: -45mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }
  step "Closed 35% Rough" {
    pocket { tool: rough_12, boundary: closed_cav, z_top: 0mm, z_bottom: -37.0mm, step_over: 35%, entry: helix(dia: 8mm, ramp: 2deg), speed: 1800 rpm, feed: 430 mm/min, coolant: flood }
  }
}
"#;
    let res_closed = compile_program_full(closed_35, Some("mitsubishi_m80"), None, None, Some(false), Some("fast"));
    assert!(res_closed.ok, "closed_35 failed: {}", res_closed.validation.format_human());
    let closed_sd: f64 = res_closed
        .auto_derived_ops[0]
        .fields
        .iter()
        .find(|f| f.field == "step_down")
        .expect("closed_35 step_down")
        .value
        .trim_end_matches("mm")
        .parse()
        .unwrap();
    assert!(
        closed_sd <= 1.68 + 1e-6,
        "Full-slot closed pocket at L/D=3.75 must still respect 0.14*D (<= 1.68mm) clamp, got {closed_sd}mm"
    );

    // Verify ZERO phantom micro-sliver Z-level on 37.0mm depth (previously 27*1.37=36.99 -> 28th 0.01mm pass!)
    let mc = inspect_pocket_metrics(&res_closed);
    assert!(
        mc.last_pass_mm >= 0.30 * closed_sd,
        "Closed 37mm pocket must NOT spawn a phantom micro-sliver final pass! sd={closed_sd}mm, z_levels={}, last_pass={:.4}mm",
        mc.z_levels.len(),
        mc.last_pass_mm
    );
    let expected_n = (37.0 / closed_sd).ceil() as usize;
    assert_eq!(
        mc.z_levels.len(),
        expected_n,
        "Z-level count must equal ceil(37.0 / {closed_sd}) = {expected_n}, got {}",
        mc.z_levels.len()
    );
}

#[test]
fn non_divisible_depths_never_produce_phantom_micro_sliver_z_levels() {
    for depth in [11.0_f64, 19.0, 23.0, 31.0, 37.0] {
        let src = format!(
            r#"clearnc v1
program "Sliver_Check_{depth}" {{
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}}
stock {{ form: block, size: (140mm, 120mm, 55mm) }}
tools {{
  tool rough_12 {{ pocket: 1, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 44mm, reach: 45mm, center_cutting: true, material: coated_carbide }}
}}
contour cav {{ rect center: (0mm, 0mm), size: (50mm, 44mm), corner_rad: 8mm }}
setup "Op 1" (axis: +Z) {{
  workholding {{ type: vise, grip_z: 10mm, jaw_top_z: -45mm }}
  datum {{ work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }}
  safety {{ retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }}
  step "Check" {{
    pocket {{ tool: rough_12, boundary: cav, z_top: 0mm, z_bottom: -{depth:.1}mm, step_over: 35%, entry: helix(dia: 8mm, ramp: 2deg), speed: 1800 rpm, feed: 430 mm/min, coolant: flood }}
  }}
}}
"#
        );
        let res = compile_program_full(&src, Some("mitsubishi_m80"), None, None, Some(false), Some("fast"));
        assert!(res.ok, "depth {depth} failed: {}", res.validation.format_human());
        let sd: f64 = res.auto_derived_ops[0]
            .fields
            .iter()
            .find(|f| f.field == "step_down")
            .unwrap()
            .value
            .trim_end_matches("mm")
            .parse()
            .unwrap();
        let m = inspect_pocket_metrics(&res);
        assert!(
            m.last_pass_mm >= 0.30 * sd,
            "Depth {depth}mm with auto sd={sd}mm emitted micro-sliver final pass {:.4}mm (z_levels={:?})",
            m.last_pass_mm,
            m.z_levels
        );
    }
}

#[test]
fn reposition_feed_respects_tool_and_machine_max_feed_caps() {
    let capped_src = mocha03_open_l_cavity_src("step_down: 7.4mm", "step_over: 15%", ", max_feed: 1800 mm/min");
    let res = compile_program_full(&capped_src, Some("mitsubishi_m80"), None, None, Some(false), Some("fast"));
    assert!(res.ok, "capped_src failed: {}", res.validation.format_human());
    let m = inspect_pocket_metrics(&res);
    assert!(m.micro_lift_xy_count > 0);
    assert!(
        (m.max_repo_xy_feed - 1800.0).abs() < 1.0,
        "micro_lift reposition feed must respect tool max_feed=1800 mm/min, got {:.1}",
        m.max_repo_xy_feed
    );
}

#[test]
fn auto_hem_engages_for_deep_closed_work_hardening_pocket_but_stays_conventional_when_shallow() {
    // Deep closed SUS304 pocket (depth = 20mm >= 1.5 * 10mm = 15mm) with omitted step_over -> auto-HEM 15%
    let deep_closed = r#"clearnc v1
program "SUS304_Deep_Closed_HEM" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}
stock { form: block, size: (140mm, 100mm, 35mm) }
tools {
  tool em_10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 4, flute_len: 26mm, reach: 30mm, center_cutting: true, material: coated_carbide }
}
contour cav { rect center: (0mm, 0mm), size: (54mm, 44mm), corner_rad: 7mm }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 8mm, jaw_top_z: -27mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }
  step "Deep Closed" {
    pocket { tool: em_10, boundary: cav, z_bottom: -20mm }
  }
}
"#;
    let res_deep = compile_program_full(deep_closed, Some("mitsubishi_m80"), None, None, Some(false), Some("fast"));
    assert!(res_deep.ok, "deep_closed failed: {}", res_deep.validation.format_human());
    let deep_so = res_deep.auto_derived_ops[0]
        .fields
        .iter()
        .find(|f| f.field == "step_over")
        .expect("deep step_over")
        .value
        .clone();
    assert_eq!(deep_so, "15%", "Deep closed SUS304 pocket (>= 1.5*D) should auto-select 15% HEM, got {deep_so}");

    // Shallow closed SUS304 pocket (depth = 8mm < 1.5 * 10mm, L/D = 3.0 < 3.5) -> stays conventional 35%
    let shallow_closed = deep_closed.replace("z_bottom: -20mm", "z_bottom: -8mm");
    let res_shallow = compile_program_full(&shallow_closed, Some("mitsubishi_m80"), None, None, Some(false), Some("fast"));
    assert!(res_shallow.ok, "shallow_closed failed: {}", res_shallow.validation.format_human());
    let shallow_so = res_shallow.auto_derived_ops[0]
        .fields
        .iter()
        .find(|f| f.field == "step_over")
        .expect("shallow step_over")
        .value
        .clone();
    assert_eq!(shallow_so, "35%", "Shallow closed SUS304 pocket (< 1.5*D, L/D < 3.5) should stay 35%, got {shallow_so}");
}
