//! Comprehensive integration tests for Native Multi-Contour Lists:
//! - Unified singular (`contour: [a, b]`, `boundary: [p1, p2]`) & plural (`contours: [...]`, `boundaries: [...]`) expansion
//! - Shortest-travel nearest-neighbor sequencing vs `order: strict` / `tool_order: strict`
//! - Neighbor-boss keep-out protection & CNC-M25 clearance safety check on multi-contour `profile_outside`
//! - Multi-tool rescue (`tools: [rough_12, finish_6], finish: true`) on tight inter-boss channels
//! - Multi-pocket with `tools: auto` + `finish: true` minimizing tool changes
//! - Process health `contour` metadata & strict validation error coverage

use clearnc::exact_geom2d::{
    contour_from_mm, diff_shapes, intersect_shapes, rect_region, region_area_mm2,
    region_from_contour, swept_arc_capsule_tol, swept_capsule_tol, swept_disk_tol,
    union_many_shapes, IntRegion,
};
use clearnc::exact_session::{
    parse_exact_frame_binary, ExactSessionOptions, ExactSimSession, FLAG_WATERTIGHT,
};
use clearnc::{compile_program_full, validate_source, CompileResult, Severity};

fn assert_safety_certified(src: &str, res: &CompileResult, optimize_tools: bool, label: &str) {
    assert!(
        res.ok,
        "{label}: compile failed:\n{}",
        res.validation.format_human()
    );
    let sim = res.simulation.as_ref().expect("simulation missing");
    assert_eq!(
        sim.collision_count, 0,
        "{label}: expected 0 simulation collisions, got {:?}",
        sim.collisions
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
        "optimize_tool_changes": optimize_tools
    }))
    .unwrap();
    let cert = clearnc::certify::certify_program(
        &cert_req,
        &clearnc::certify::CertifyExecOptions::default(),
    );
    assert!(
        cert.ok && cert.status == "certified",
        "{label}: expected Safety Certified verdict, got '{}' (failures: {:?})",
        cert.status,
        cert.failures
    );
}

/// Compute exact 2D union of all cutting moves reaching `z <= target_z + 0.05` across setup 0.
fn exact_swept_cleared_at_z(res: &CompileResult, target_z: f64) -> IntRegion {
    let mp = res.motion_plan.as_ref().expect("motion_plan missing");
    let setup = &mp.setups[0];
    let mut swept_regions: Vec<IntRegion> = Vec::new();
    let mut cur_x = 0.0_f64;
    let mut cur_y = 0.0_f64;
    let mut cur_z = 100.0_f64;
    let mut cur_r = 0.0_f64;
    let tool_r_by_name = |name: &str| -> Option<f64> {
        match name {
            "rough_12" | "em_12" => Some(6.0),
            "finish_6" | "em_6" => Some(3.0),
            "chamfer_10" => Some(5.0),
            _ => None,
        }
    };

    for mv in &setup.moves {
        if mv.kind == "tool_change" {
            if let Some(d) = mv.meta.get("tool_dia_mm").and_then(|v| v.as_f64()) {
                cur_r = d * 0.5;
            } else if let Some(r_lookup) = mv.tool_name.as_deref().and_then(tool_r_by_name) {
                cur_r = r_lookup;
            }
        }
        let nx = mv.x.unwrap_or(cur_x);
        let ny = mv.y.unwrap_or(cur_y);
        let nz = mv.z.unwrap_or(cur_z);
        let r = mv
            .meta
            .get("tool_dia_mm")
            .and_then(|v| v.as_f64())
            .map(|d| d * 0.5)
            .or_else(|| mv.tool_name.as_deref().and_then(tool_r_by_name))
            .unwrap_or(cur_r);
        let at_depth = cur_z.min(nz) <= target_z + 0.05;
        if at_depth && r > 0.1 {
            match mv.kind.as_str() {
                "linear" => {
                    let cap = swept_capsule_tol(cur_x, cur_y, nx, ny, r, 0.02);
                    if !cap.is_empty() {
                        swept_regions.push(region_from_contour(cap));
                    }
                }
                "arc_cw" | "arc_ccw" => {
                    let cx = cur_x + mv.i.unwrap_or(0.0);
                    let cy = cur_y + mv.j.unwrap_or(0.0);
                    let cw = mv.kind == "arc_cw";
                    let reg = swept_arc_capsule_tol(cur_x, cur_y, nx, ny, cx, cy, cw, r, 0.02);
                    if !reg.is_empty() {
                        swept_regions.push(reg);
                    }
                }
                _ => {}
            }
        } else if mv.kind == "linear" && nz <= target_z + 0.05 && r > 0.1 {
            let d = swept_disk_tol(nx, ny, r, 0.02);
            if !d.is_empty() {
                swept_regions.push(region_from_contour(d));
            }
        }
        cur_x = nx;
        cur_y = ny;
        cur_z = nz;
        if r > 0.1 {
            cur_r = r;
        }
    }
    union_many_shapes(&swept_regions)
}

/// Build an exact rounded-rectangle 2D region (centered at `(cx, cy)`, size `(w, h)`, corner radius `cr`).
fn rounded_rect_region(cx: f64, cy: f64, w: f64, h: f64, cr: f64) -> IntRegion {
    let hx = w * 0.5;
    let hy = h * 0.5;
    let r = cr.clamp(0.0, hx.min(hy) - 0.01);
    if r < 1e-3 {
        return rect_region(cx - hx, cy - hy, cx + hx, cy + hy);
    }
    let segs = 16usize;
    let mut pts = Vec::with_capacity(4 * (segs + 1));
    let corners = [
        (cx + hx - r, cy - hy + r, -std::f64::consts::FRAC_PI_2, 0.0),
        (cx + hx - r, cy + hy - r, 0.0, std::f64::consts::FRAC_PI_2),
        (cx - hx + r, cy + hy - r, std::f64::consts::FRAC_PI_2, std::f64::consts::PI),
        (cx - hx + r, cy - hy + r, std::f64::consts::PI, 1.5 * std::f64::consts::PI),
    ];
    for (acx, acy, a0, a1) in corners {
        for s in 0..=segs {
            let a = a0 + (a1 - a0) * (s as f64) / (segs as f64);
            pts.push((acx + r * a.cos(), acy + r * a.sin()));
        }
    }
    region_from_contour(contour_from_mm(&pts))
}

/// Measure total XY rapid travel distance in setup 0.
fn total_rapid_xy_distance(res: &CompileResult) -> f64 {
    let mp = res.motion_plan.as_ref().expect("motion_plan missing");
    let mut dist = 0.0_f64;
    let mut cur_x = 0.0_f64;
    let mut cur_y = 0.0_f64;
    for mv in &mp.setups[0].moves {
        let nx = mv.x.unwrap_or(cur_x);
        let ny = mv.y.unwrap_or(cur_y);
        if mv.kind == "rapid" {
            dist += (nx - cur_x).hypot(ny - cur_y);
        }
        cur_x = nx;
        cur_y = ny;
    }
    dist
}

#[test]
fn test1_two_boss_profile_outside_rough_and_finish_zero_gouge() {
    // 140x80x30 stock, boss_l (X:-52..-12, Y:-20..+20) + boss_r (X:+12..+52, Y:-20..+20)
    // Exact inter-boss separation = 24.0mm, Ø12 endmill, z_top: 0mm, z_bottom: -15mm.
    let src = r#"clearnc v1
program "TwoBoss_Rough_Finish" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6"
}
stock { form: block, size: (140mm, 80mm, 30mm) }
tools {
  tool rough_12 { pocket: 1, type: flat_end_mill, dia: 12mm, flutes: 3, flute_len: 30mm, reach: 38mm, shank_dia: 12mm, holder_dia: 38mm, center_cutting: true }
}
contour boss_l {
  rect center: (-32mm, 0mm), size: (40mm, 40mm), corner_rad: 5mm
}
contour boss_r {
  rect center: (32mm, 0mm), size: (40mm, 40mm), corner_rad: 5mm
}
setup "Op 1 - Dual Bosses" (axis: +Z) {
  workholding { type: vise, grip_z: 8mm, jaw_top_z: -22mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }
  step "1.1 Rough Dual Bosses" {
    profile_outside {
      tool: rough_12
      contour: [boss_l, boss_r]
      z_top: 0mm
      z_bottom: -15mm
      leave_wall: 0.3mm
    }
  }
  step "1.2 Finish Dual Bosses" {
    profile_outside {
      tool: rough_12
      contour: [boss_l, boss_r]
      z_top: 0mm
      z_bottom: -15mm
      leave_wall: 0mm
    }
  }
}
"#;

    let res = compile_program_full(src, Some("mitsubishi_m80"), None, Some(2801), Some(false), None);
    assert_safety_certified(src, &res, false, "test1_two_boss_rough_and_finish");

    // Verify Exact 2D swept toolpath at Z = -15mm:
    // 1. ZERO encroachment inside EITHER rounded-rect boss (inset 0.15mm inside each 40x40 R5 boss!)
    let cleared = exact_swept_cleared_at_z(&res, -15.0);
    let boss_l_core = rounded_rect_region(-32.0, 0.0, 39.7, 39.7, 4.85);
    let boss_r_core = rounded_rect_region(32.0, 0.0, 39.7, 39.7, 4.85);
    let gouge_l = region_area_mm2(&intersect_shapes(&cleared, &boss_l_core));
    let gouge_r = region_area_mm2(&intersect_shapes(&cleared, &boss_r_core));
    assert!(
        gouge_l < 0.1 && gouge_r < 0.1,
        "Expected ZERO gouge on both bosses, got gouge_l={gouge_l:.3}mm², gouge_r={gouge_r:.3}mm²"
    );

    // 2. Inter-boss channel (X: -11.5..+11.5, Y: -18..+18) AND outer perimeter are cleanly cleared!
    let channel_box = rect_region(-11.5, -18.0, 11.5, 18.0);
    let channel_missed = region_area_mm2(&diff_shapes(&channel_box, &cleared));
    assert!(
        channel_missed < 1.0,
        "Expected 24mm inter-boss channel cleanly cleared to Z=-15mm, missed {channel_missed:.2}mm²"
    );

    // 3. Outer stock zones outside both bosses are cleanly cleared!
    let outer_left = rect_region(-69.5, -39.5, -52.5, 39.5);
    let outer_right = rect_region(52.5, -39.5, 69.5, 39.5);
    let outer_top = rect_region(-69.5, 20.5, 69.5, 39.5);
    let outer_missed = region_area_mm2(&diff_shapes(&outer_left, &cleared))
        + region_area_mm2(&diff_shapes(&outer_right, &cleared))
        + region_area_mm2(&diff_shapes(&outer_top, &cleared));
    assert!(
        outer_missed < 2.0,
        "Expected outer stock cleanly cleared around both bosses, missed {outer_missed:.2}mm²"
    );

    // 4. Verify Step 1.2 (finish) runs ONLY clean single perimeter finish passes (no redundant re-roughing)!
    let mp = res.motion_plan.as_ref().unwrap();
    let step2_cut_moves = mp.setups[0]
        .moves
        .iter()
        .filter(|m| {
            m.step_index == 2 && matches!(m.kind.as_str(), "linear" | "arc_cw" | "arc_ccw")
        })
        .count();
    assert!(
        step2_cut_moves > 10 && step2_cut_moves < 80,
        "Expected Step 1.2 finish to run only clean perimeter passes (no re-roughing), got {step2_cut_moves} cut moves"
    );

    // 5. Verify Exact 3D session evaluates watertight and preserves BOTH bosses intact at Z=0!
    // Expected volume: base (140*80*15 = 168 cm³) + 2 bosses (2 * 1578.54 * 15 = 47.36 cm³) = 215.36 cm³!
    let mut sess = ExactSimSession::from_source(
        src,
        &ExactSessionOptions {
            controller: Some("mitsubishi_m80".into()),
            optimize_tool_changes: Some(false),
            ..Default::default()
        },
    )
    .expect("ExactSimSession failed");
    let frame_bytes = sess.eval_frame(0, usize::MAX, 1.0, false);
    let frame = parse_exact_frame_binary(&frame_bytes).expect("parse exact frame");
    assert_ne!(
        frame.flags & FLAG_WATERTIGHT,
        0,
        "Expected watertight Exact 3D mesh for dual-boss part"
    );
    assert!(
        frame.volume_cm3 > 212.0 && frame.volume_cm3 < 219.0,
        "Expected Exact 3D final volume ~215.36 cm³ (base + BOTH bosses intact), got {:.2} cm³",
        frame.volume_cm3
    );

    // 6. Verify process_health op cards expose target contour names!
    let ph = res.process_health.as_ref().expect("process_health missing");
    let card_contours: Vec<Option<&str>> = ph.ops.iter().map(|o| o.contour.as_deref()).collect();
    assert!(
        card_contours.contains(&Some("boss_l")) && card_contours.contains(&Some("boss_r")),
        "Expected process_health cards labeled with boss_l and boss_r, got {card_contours:?}"
    );
}

#[test]
fn test2_tight_gap_two_boss_clearance_safety_and_multi_tool_rescue() {
    // 140x80x30 stock, boss_l right edge at X=-4.5mm, boss_r left edge at X=+4.5mm -> EXACT 9.0mm gap!
    let single_tool_src = r#"clearnc v1
program "TwoBoss_TightGap_SingleTool" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6"
}
stock { form: block, size: (140mm, 80mm, 30mm) }
tools {
  tool rough_12 { pocket: 1, type: flat_end_mill, dia: 12mm, flutes: 3, flute_len: 30mm, reach: 38mm, shank_dia: 12mm, holder_dia: 38mm, center_cutting: true }
}
contour boss_l {
  rect center: (-24.5mm, 0mm), size: (40mm, 40mm), corner_rad: 5mm
}
contour boss_r {
  rect center: (24.5mm, 0mm), size: (40mm, 40mm), corner_rad: 5mm
}
setup "Op 1 - Tight Gap Single Tool" (axis: +Z) {
  workholding { type: vise, grip_z: 8mm, jaw_top_z: -22mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }
  step "1.1 Tight Gap Single Ø12" {
    profile_outside {
      tool: rough_12
      contour: [boss_l, boss_r]
      z_top: 0mm
      z_bottom: -15mm
      leave_wall: 0.25mm
    }
  }
}
"#;

    let (val_rep, _) = validate_source(single_tool_src);
    assert!(
        !val_rep.ok(),
        "Expected single Ø12 endmill on 9mm inter-boss gap to fail validation with CNC-M25"
    );
    let m25 = val_rep
        .diagnostics
        .iter()
        .find(|d| d.code == "CNC-M25" && d.rule == "mill_sibling_boss_clearance");
    assert!(
        m25.is_some(),
        "Expected CNC-M25 mill_sibling_boss_clearance diagnostic, got:\n{}",
        val_rep.format_human()
    );
    let m25_msg = &m25.unwrap().message;
    assert!(
        m25_msg.contains("boss_l") && m25_msg.contains("boss_r") && m25_msg.contains("9.00"),
        "Expected CNC-M25 message to name both bosses and 9.00mm gap, got: {m25_msg}"
    );

    // Now rescue the exact same 9mm gap with multi-tool pool `[rough_12, finish_6], finish: true`!
    let multi_tool_src = r#"clearnc v1
program "TwoBoss_TightGap_MultiToolRescue" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6"
}
stock { form: block, size: (140mm, 80mm, 30mm) }
tools {
  tool rough_12 { pocket: 1, type: flat_end_mill, dia: 12mm, flutes: 3, flute_len: 30mm, reach: 38mm, shank_dia: 12mm, holder_dia: 38mm, center_cutting: true }
  tool finish_6 { pocket: 2, type: flat_end_mill, dia: 6mm,  flutes: 3, flute_len: 24mm, reach: 30mm, shank_dia: 6mm,  holder_dia: 30mm, center_cutting: true }
}
contour boss_l {
  rect center: (-24.5mm, 0mm), size: (40mm, 40mm), corner_rad: 5mm
}
contour boss_r {
  rect center: (24.5mm, 0mm), size: (40mm, 40mm), corner_rad: 5mm
}
setup "Op 1 - Tight Gap Multi-Tool Rescue" (axis: +Z) {
  workholding { type: vise, grip_z: 8mm, jaw_top_z: -22mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }
  step "1.1 Multi-Tool Dual Bosses (9mm Channel)" {
    profile_outside {
      tools: [rough_12, finish_6]
      contour: [boss_l, boss_r]
      z_top: 0mm
      z_bottom: -15mm
      finish: true
    }
  }
}
"#;

    let res = compile_program_full(
        multi_tool_src,
        Some("mitsubishi_m80"),
        None,
        Some(2802),
        Some(true),
        None,
    );
    assert_safety_certified(multi_tool_src, &res, true, "test2_multi_tool_rescue");

    // Verify multi-tool plan dispatched rough_12 (hem_rough) + finish_6 (rest_rough + finish_wall)
    assert_eq!(
        res.multi_tool_plans.len(),
        1,
        "Expected 1 combined multi-boss MultiToolPlanSummary, got {:?}",
        res.multi_tool_plans
    );
    let roles: Vec<(&str, &str)> = res.multi_tool_plans[0]
        .dispatched
        .iter()
        .map(|d| (d.tool.as_str(), d.role.as_str()))
        .collect();
    assert_eq!(
        roles,
        vec![
            ("rough_12", "hem_rough"),
            ("finish_6", "rest_rough"),
            ("finish_6", "finish_wall"),
        ],
        "Expected rough_12 -> finish_6 rest -> finish_6 finish_wall, got {roles:?}"
    );

    // Verify exact 2D swept clearing:
    // - ZERO gouge inside BOTH rounded-rect boss_l and boss_r!
    // - 9mm inter-boss channel (X: -4.2..+4.2, Y: -18..+18) is cleanly cleared to Z=-15mm!
    let cleared = exact_swept_cleared_at_z(&res, -15.0);
    let boss_l_core = rounded_rect_region(-24.5, 0.0, 39.7, 39.7, 4.85);
    let boss_r_core = rounded_rect_region(24.5, 0.0, 39.7, 39.7, 4.85);
    let gouge_l = region_area_mm2(&intersect_shapes(&cleared, &boss_l_core));
    let gouge_r = region_area_mm2(&intersect_shapes(&cleared, &boss_r_core));
    assert!(
        gouge_l < 0.1 && gouge_r < 0.1,
        "Expected ZERO gouge on both tight-gap bosses, got gouge_l={gouge_l:.3}mm², gouge_r={gouge_r:.3}mm²"
    );
    let channel_box = rect_region(-4.2, -18.0, 4.2, 18.0);
    let channel_missed = region_area_mm2(&diff_shapes(&channel_box, &cleared));
    assert!(
        channel_missed < 1.0,
        "Expected finish_6 to cleanly clear the 9mm inter-boss channel to Z=-15mm, missed {channel_missed:.2}mm²"
    );
}

#[test]
fn test3_multi_pocket_singular_and_plural_with_tools_auto_and_finish() {
    for (label, field_syntax) in [
        ("singular boundary list", "boundary: [p1, p2, p3]"),
        ("plural boundaries alias", "boundaries: [p1, p2, p3]"),
        ("contours alias on pocket", "contours: [p1, p2, p3]"),
    ] {
        let src = format!(
            r#"clearnc v1
program "MultiPocket_AutoTools" {{
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6"
}}
stock {{ form: block, size: (180mm, 80mm, 30mm) }}
tools {{
  tool rough_12 {{ pocket: 1, type: flat_end_mill, dia: 12mm, flutes: 3, flute_len: 28mm, reach: 35mm, shank_dia: 12mm, holder_dia: 38mm, center_cutting: true }}
  tool finish_6 {{ pocket: 2, type: flat_end_mill, dia: 6mm,  flutes: 3, flute_len: 22mm, reach: 28mm, shank_dia: 6mm,  holder_dia: 30mm, center_cutting: true }}
}}
contour p1 {{ rect center: (-55mm, 0mm), size: (36mm, 36mm), corner_rad: 4mm }}
contour p2 {{ rect center: (0mm,   0mm), size: (36mm, 36mm), corner_rad: 4mm }}
contour p3 {{ rect center: (55mm,  0mm), size: (36mm, 36mm), corner_rad: 4mm }}
setup "Op 1 - Three Pockets" (axis: +Z) {{
  workholding {{ type: vise, grip_z: 8mm, jaw_top_z: -22mm }}
  datum {{ work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }}
  safety {{ retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }}
  step "1.1 Multi-Tool 3 Pockets" {{
    pocket {{
      tools: auto
      {field_syntax}
      z_top: 0mm
      z_bottom: -12mm
      finish: true
    }}
  }}
}}
"#
        );

        let res = compile_program_full(&src, Some("mitsubishi_m80"), None, Some(2803), Some(true), None);
        assert_safety_certified(&src, &res, true, label);

        // Verify optimizer minimized tool changes: only 2 tool_change events (rough_12 once, finish_6 once)
        let mp = res.motion_plan.as_ref().unwrap();
        let tool_changes: Vec<&str> = mp.setups[0]
            .moves
            .iter()
            .filter(|m| m.kind == "tool_change")
            .filter_map(|m| m.tool_name.as_deref())
            .collect();
        assert_eq!(
            tool_changes,
            vec!["rough_12", "finish_6"],
            "{label}: expected batched tool changes [rough_12, finish_6], got {tool_changes:?}"
        );

        // Verify process_health op cards expose p1, p2, p3 contour labels
        let ph = res.process_health.as_ref().unwrap();
        let labels: Vec<&str> = ph
            .ops
            .iter()
            .filter_map(|o| o.contour.as_deref())
            .collect();
        for expected in ["p1", "p2", "p3"] {
            assert!(
                labels.contains(&expected),
                "{label}: expected process_health contour '{expected}', got {labels:?}"
            );
        }
    }
}

#[test]
fn test4_multi_contour_edge_break_and_profile_inside() {
    let src = r#"clearnc v1
program "MultiContour_ProfileInside_EdgeBreak" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6"
}
stock { form: block, size: (120mm, 70mm, 25mm) }
tools {
  tool em_10      { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 32mm, shank_dia: 10mm, holder_dia: 36mm, center_cutting: true }
  tool chamfer_10 { pocket: 2, type: chamfer_mill,  dia: 10mm, tip_dia: 1.0mm, angle: 90deg, flutes: 2, flute_len: 12mm, reach: 28mm, shank_dia: 10mm, holder_dia: 32mm }
}
contour outer  { rect center: (0mm,   0mm), size: (110mm, 60mm), corner_rad: 6mm }
contour slot_l { rect center: (-28mm, 0mm), size: (30mm,  26mm), corner_rad: 6mm }
contour slot_r { rect center: (28mm,  0mm), size: (30mm,  26mm), corner_rad: 6mm }
setup "Op 1 - Slots & Chamfers" (axis: +Z) {
  workholding { type: vise, grip_z: 6mm, jaw_top_z: -19mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }
  step "1.1 Rough Outer & Pockets" {
    profile_outside { tool: em_10, contour: outer, z_top: 0mm, z_bottom: -12mm }
    pocket { tool: em_10, boundaries: [slot_l, slot_r], z_top: 0mm, z_bottom: -10mm, leave_wall: 0.25mm }
  }
  step "1.2 Finish Internal Contours" {
    profile_inside { tool: em_10, contour: [slot_l, slot_r], z_top: 0mm, z_bottom: -10mm, leave_wall: 0mm }
  }
  step "1.3 Chamfer All Edges" {
    edge_break { tool: chamfer_10, contours: [outer], side: outside, z_face: 0mm, size: 0.6mm }
    edge_break { tool: chamfer_10, contours: [slot_l, slot_r], side: inside, z_face: 0mm, size: 0.5mm }
  }
}
"#;

    let res = compile_program_full(src, Some("mitsubishi_m80"), None, Some(2804), Some(true), None);
    assert_safety_certified(src, &res, true, "test4_edge_break_and_profile_inside");

    let ph = res.process_health.as_ref().unwrap();
    let eb_contours: Vec<&str> = ph
        .ops
        .iter()
        .filter(|o| o.op_kind == "edge_break")
        .filter_map(|o| o.contour.as_deref())
        .collect();
    assert_eq!(eb_contours, vec!["outer", "slot_l", "slot_r"]);

    let pi_contours: Vec<&str> = ph
        .ops
        .iter()
        .filter(|o| o.op_kind == "profile_inside")
        .filter_map(|o| o.contour.as_deref())
        .collect();
    // Step 1.1 finished at `slot_r`, so Step 1.2 automatically sequences `slot_r -> slot_l`
    // (0mm travel from prior op instead of flying back to `slot_l`)!
    assert_eq!(pi_contours, vec!["slot_r", "slot_l"]);
}

#[test]
fn test5_shortest_travel_contour_sequencing_vs_order_strict() {
    let make_src = |order_clause: &str| {
        format!(
            r#"clearnc v1
program "Contour_Sequencing_Test" {{
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6"
}}
stock {{ form: block, size: (180mm, 140mm, 25mm) }}
tools {{
  tool em_10 {{ pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 32mm, shank_dia: 10mm, holder_dia: 36mm, center_cutting: true }}
}}
contour far_ne  {{ rect center: ( 55mm,  40mm), size: (24mm, 24mm), corner_rad: 6mm }}
contour far_sw  {{ rect center: (-55mm, -40mm), size: (24mm, 24mm), corner_rad: 6mm }}
contour near_ne {{ rect center: ( 20mm,  15mm), size: (24mm, 24mm), corner_rad: 6mm }}
contour near_sw {{ rect center: (-20mm, -15mm), size: (24mm, 24mm), corner_rad: 6mm }}
setup "Op 1 - Sequencing" (axis: +Z) {{
  workholding {{ type: vise, grip_z: 6mm, jaw_top_z: -19mm }}
  datum {{ work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }}
  safety {{ retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }}
  step "1.1 Four Zig-Zag Pockets" {{
    pocket {{
      tool: em_10
      boundary: [far_ne, far_sw, near_ne, near_sw]
      z_top: 0mm
      z_bottom: -8mm
      {order_clause}
    }}
  }}
}}
"#
        )
    };

    let auto_src = make_src("");
    let strict_src = make_src("order: strict");

    let (val_auto, exp_auto) = validate_source(&auto_src);
    assert!(val_auto.ok(), "{}", val_auto.format_human());
    let exp_auto = exp_auto.unwrap();
    let auto_order: Vec<&str> = exp_auto.setups[0].steps[0]
        .ops
        .iter()
        .filter_map(|o| o.fields.get("boundary").and_then(|v| v.as_str()))
        .collect();
    assert_eq!(
        auto_order,
        vec!["far_ne", "near_ne", "near_sw", "far_sw"],
        "Expected nearest-neighbor shortest-travel ordering, got {auto_order:?}"
    );

    let (val_strict, exp_strict) = validate_source(&strict_src);
    assert!(val_strict.ok(), "{}", val_strict.format_human());
    let exp_strict = exp_strict.unwrap();
    let strict_order: Vec<&str> = exp_strict.setups[0].steps[0]
        .ops
        .iter()
        .filter_map(|o| o.fields.get("boundary").and_then(|v| v.as_str()))
        .collect();
    assert_eq!(
        strict_order,
        vec!["far_ne", "far_sw", "near_ne", "near_sw"],
        "Expected exact written order under `order: strict`, got {strict_order:?}"
    );

    let res_auto = compile_program_full(&auto_src, Some("mitsubishi_m80"), None, Some(2805), Some(false), None);
    let res_strict = compile_program_full(&strict_src, Some("mitsubishi_m80"), None, Some(2806), Some(false), None);
    assert_safety_certified(&auto_src, &res_auto, false, "test5_auto_seq");
    assert_safety_certified(&strict_src, &res_strict, false, "test5_strict_seq");

    let dist_auto = total_rapid_xy_distance(&res_auto);
    let dist_strict = total_rapid_xy_distance(&res_strict);
    assert!(
        dist_auto + 80.0 < dist_strict,
        "Expected auto nearest-neighbor rapid travel ({dist_auto:.1}mm) to be significantly shorter than strict zig-zag ({dist_strict:.1}mm)"
    );

    // Also verify `tool_order: strict` on setup safety preserves exact written order!
    let setup_strict_src = auto_src.replace(
        "cut_direction: climb }",
        "cut_direction: climb, tool_order: strict }",
    );
    let (val_setup_strict, exp_setup_strict) = validate_source(&setup_strict_src);
    assert!(val_setup_strict.ok(), "{}", val_setup_strict.format_human());
    let exp_setup_strict = exp_setup_strict.unwrap();
    let setup_strict_order: Vec<&str> = exp_setup_strict.setups[0].steps[0]
        .ops
        .iter()
        .filter_map(|o| o.fields.get("boundary").and_then(|v| v.as_str()))
        .collect();
    assert_eq!(
        setup_strict_order,
        vec!["far_ne", "far_sw", "near_ne", "near_sw"],
        "Expected exact written order under setup `tool_order: strict`, got {setup_strict_order:?}"
    );
}

#[test]
fn test6_validation_errors_and_duplicate_contour_handling() {
    let base_header = r#"clearnc v1
program "MultiContour_Validation" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6"
}
stock { form: block, size: (120mm, 70mm, 25mm) }
tools {
  tool em_10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 32mm, shank_dia: 10mm, holder_dia: 36mm, center_cutting: true }
}
contour outer  { rect center: (0mm,   0mm), size: (100mm, 50mm), corner_rad: 5mm }
contour slot_l { rect center: (-24mm, 0mm), size: (24mm,  24mm), corner_rad: 5mm }
contour slot_r { rect center: (24mm,  0mm), size: (24mm,  24mm), corner_rad: 5mm }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 6mm, jaw_top_z: -19mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }
  step "1.1 Test" {
"#;
    let footer = "\n  }\n}\n";

    // 6a. Empty list (`contour: []`, `boundaries: []`) -> blocking error
    for op_stmt in [
        "profile_outside { tool: em_10, contour: [], z_top: 0mm, z_bottom: -10mm }",
        "pocket { tool: em_10, boundaries: [], z_top: 0mm, z_bottom: -10mm }",
    ] {
        let src = format!("{base_header}    {op_stmt}{footer}");
        let (rep, _) = validate_source(&src);
        assert!(
            !rep.ok()
                && rep
                    .diagnostics
                    .iter()
                    .any(|d| d.severity == Severity::Error && d.rule == "empty_contour_list"),
            "Expected empty_contour_list blocking error for `{op_stmt}`, got:\n{}",
            rep.format_human()
        );
    }

    // 6b. Conflicting singular + plural (`contour` + `contours`, `boundary` + `boundaries`)
    for op_stmt in [
        "profile_outside { tool: em_10, contour: outer, contours: [slot_l], z_top: 0mm, z_bottom: -10mm }",
        "pocket { tool: em_10, boundary: slot_l, boundaries: [slot_r], z_top: 0mm, z_bottom: -10mm }",
    ] {
        let src = format!("{base_header}    {op_stmt}{footer}");
        let (rep, _) = validate_source(&src);
        assert!(
            !rep.ok()
                && rep
                    .diagnostics
                    .iter()
                    .any(|d| d.severity == Severity::Error && d.rule == "conflicting_contour_fields"),
            "Expected conflicting_contour_fields blocking error for `{op_stmt}`, got:\n{}",
            rep.format_human()
        );
    }

    // 6c. Unknown contour inside list (`contour: [outer, missing_c]`)
    let unknown_src = format!(
        "{base_header}    profile_inside {{ tool: em_10, contour: [slot_l, missing_c], z_top: 0mm, z_bottom: -10mm }}{footer}"
    );
    let (rep_unk, _) = validate_source(&unknown_src);
    assert!(
        !rep_unk.ok()
            && rep_unk.diagnostics.iter().any(|d| {
                d.severity == Severity::Error
                    && d.rule == "unknown_contour"
                    && d.message.contains("missing_c")
            }),
        "Expected unknown_contour blocking error naming 'missing_c', got:\n{}",
        rep_unk.format_human()
    );

    // 6d. Non-identifier element inside list (`contour: [slot_l, 12mm]`)
    let bad_elem_src = format!(
        "{base_header}    profile_inside {{ tool: em_10, contour: [slot_l, 12mm], z_top: 0mm, z_bottom: -10mm }}{footer}"
    );
    let (rep_bad, _) = validate_source(&bad_elem_src);
    assert!(
        !rep_bad.ok()
            && rep_bad
                .diagnostics
                .iter()
                .any(|d| d.severity == Severity::Error && d.rule == "invalid_contour_list_entry"),
        "Expected invalid_contour_list_entry blocking error, got:\n{}",
        rep_bad.format_human()
    );

    // 6e. Duplicate contour in list (`boundaries: [slot_l, slot_r, slot_l]`) -> warning + deduplicated to 2 ops
    let dup_src = format!(
        "{base_header}    pocket {{ tool: em_10, boundaries: [slot_l, slot_r, slot_l], z_top: 0mm, z_bottom: -8mm }}{footer}"
    );
    let (rep_dup, exp_dup) = validate_source(&dup_src);
    assert!(
        rep_dup.ok(),
        "Expected duplicate contour warning (not fatal error), got:\n{}",
        rep_dup.format_human()
    );
    assert!(
        rep_dup
            .diagnostics
            .iter()
            .any(|d| d.severity == Severity::Warning
                && d.rule == "duplicate_contour_in_list"
                && d.message.contains("slot_l")),
        "Expected duplicate_contour_in_list warning naming 'slot_l', got:\n{}",
        rep_dup.format_human()
    );
    assert_eq!(
        exp_dup.unwrap().setups[0].steps[0].ops.len(),
        2,
        "Expected duplicate contour to be deduplicated so it is not machined twice"
    );
}
