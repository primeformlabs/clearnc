//! Integration & Formal Certification Tests for:
//! 1. Adaptive Intermediate Step-Up Z Slices in `level_rough`
//! 2. Steep-and-Shallow 3D Finishing in `surface_finish`
//! 3. 5-Axis In-Plane Short Linking (same-plane) vs. Full Clearance-Sphere Retract (cross-plane)
//!    certified via Lean 4 `certify_program` across `fanuc_5axis`, `haas_umc750`, and `siemens_840d`
//! 4. Minimum-Angle Rotary Indexing respecting machine axis limits & Lean 4 `ROTARY_SINGULARITY_JUMP`

use clearnc::surf3d_opt::{
    compute_safe_in_plane_link_z, plan_adaptive_z_slices, shortest_rotary_angle_in_limits, Aabb3D,
    SurfaceModel3D, SurfaceZone, DEFAULT_ADAPTIVE_GAP_RATIO,
};
use clearnc::{
    certify_program, compile_program_full, CertifyExecOptions, CertifyRequest, CompiledGcode,
};

fn flatten_nc(gc: &CompiledGcode) -> String {
    match gc {
        CompiledGcode::Single(s) => s.clone(),
        CompiledGcode::Setups(m) => m.values().cloned().collect::<Vec<_>>().join("\n"),
    }
}

fn certify_src(src: &str, controller: &str, optimize_tool_changes: Option<bool>) {
    let req = CertifyRequest {
        source: src.to_string(),
        controller: Some(controller.to_string()),
        tooling_map: None,
        tool_offsets: None,
        program_number: None,
        optimize_tool_changes,
        resolution: Some("standard".to_string()),
        mill3_post: None,
        lathe_post: None,
        has_probe: None,
        pickup_mode: None,
        gcode_override: None,
    };
    let rep = certify_program(&req, &CertifyExecOptions::default());
    assert!(
        rep.ok && rep.failures.is_empty(),
        "Lean 4 certify_program failed on {controller} ({}):\n{:#?}",
        rep.engine,
        rep.failures
    );
}

#[test]
fn test1_sloped_level_rough_inserts_adaptive_intermediate_z_slices_zero_collisions() {
    // A) End-to-end ClearNC compilation of `level_rough` with a ball end mill (`R = 6mm`):
    //    Primary step_down = 4mm (`-4`, `-8`), step_over = 25% (3.0mm -> threshold 4.5mm).
    //    Between -4mm and -8mm, the ball floor-fillet horizontal gap is ~5.66mm > 4.5mm,
    //    so `level_rough` must automatically insert adaptive intermediate Z slice(s) in (-4, -8)
    //    with 0 collisions, 0 gouges, and Lean 4 certification green!
    let src_ball = r#"clearnc v1
program "Adaptive_Level_Rough_Ball" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (120mm, 90mm, 30mm) }
tools {
  tool ball12 { type: ball_end_mill, dia: 12mm, flutes: 2, flute_len: 24mm, reach: 40mm, center_cutting: true }
}
contour cavity {
  rect center: (0mm, 0mm), size: (70mm, 50mm), corner_rad: 8mm
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 6mm, jaw_top_z: -24mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "Adaptive Z-level rough" {
    level_rough {
      tool: ball12
      boundary: cavity
      z_top: 0mm
      z_bottom: -8mm
      step_down: 4mm
      step_over: 25%
      leave_stock: 0.3mm
      entry: ramp(angle: 3deg)
      speed: 8000 rpm
      feed: 1200 mm/min
      coolant: flood
    }
  }
}
"#;
    let res = compile_program_full(src_ball, Some("fanuc_mill"), None, None, Some(false), Some("standard"));
    assert!(res.ok, "adaptive ball level_rough failed:\n{}", res.validation.format_human());
    let sim = res.simulation.as_ref().expect("simulation");
    assert_eq!(sim.collision_count, 0, "sim collisions: {:?}", sim.collisions);
    let gv = res.gcode_verification.as_ref().expect("gcode_verification");
    assert!(
        gv.ok && gv.sim_collisions_total == 0 && gv.part_gouges_total == 0,
        "gcode_verify issues: {:?}",
        gv.issues
    );

    let moves = &res.motion_plan.as_ref().expect("plan").setups[0].moves;
    let adaptive_cuts: Vec<_> = moves
        .iter()
        .filter(|m| {
            m.op_kind == "level_rough"
                && matches!(m.kind.as_str(), "linear" | "arc_cw" | "arc_ccw")
                && m.meta["adaptive_step_up"].as_bool() == Some(true)
        })
        .collect();
    assert!(
        !adaptive_cuts.is_empty(),
        "expected adaptive intermediate Z-slice cuts in shallow floor-fillet zone"
    );
    // Intermediate slice Z must sit strictly inside (-7.7, -4.0) (above target_bot=-7.7 and below primary -4.0)
    assert!(
        adaptive_cuts
            .iter()
            .any(|m| m.z.is_some_and(|z| z < -4.1 && z > -7.6)),
        "expected adaptive Z slice strictly between -4.0 and -7.7"
    );
    certify_src(src_ball, "fanuc_mill", Some(false));

    // B) Direct geometric verification on sloped 3D surfaces:
    //    Shallow 22-deg tapered wall (`gap = 2 / tan(22°) = 4.95mm > 1.5 * 2.0mm = 3.0mm`)
    //    inserts step-up intermediate Z slices, while steep 70-deg wall inserts zero extras.
    let shallow_wall = SurfaceModel3D::TaperedWall {
        z_top: 0.0,
        z_bottom: -8.0,
        wall_slope_deg: 22.0,
    };
    let slices = plan_adaptive_z_slices(0.0, -8.0, 2.0, 2.0, &shallow_wall, DEFAULT_ADAPTIVE_GAP_RATIO);
    let inter_count = slices.iter().filter(|s| s.is_adaptive_intermediate).count();
    assert!(inter_count >= 4, "expected >=4 step-up slices on 22deg slope, got {inter_count}");
    assert!(
        slices.iter().all(|s| s.horizontal_gap_mm <= 3.0 + 1e-3),
        "all adaptive terrace gaps must stay <= 1.5 * step_over"
    );

    let dome = SurfaceModel3D::DomedCavity {
        z_top: 0.0,
        z_bottom: -10.0,
        span_radius: 25.0,
    };
    let dome_slices = plan_adaptive_z_slices(0.0, -10.0, 2.5, 2.5, &dome, DEFAULT_ADAPTIVE_GAP_RATIO);
    assert!(
        dome_slices.iter().any(|s| s.is_adaptive_intermediate && s.zone == SurfaceZone::Shallow),
        "domed cavity must insert adaptive slices in shallow lower bowl"
    );
}

#[test]
fn test2_steep_and_shallow_surface_finish_emits_clean_contours_and_shallow_passes() {
    let src = r#"clearnc v1
program "Steep_And_Shallow_Finish" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (110mm, 80mm, 28mm) }
tools {
  tool ball6 { type: ball_end_mill, dia: 6mm, flutes: 2, flute_len: 18mm, reach: 34mm, center_cutting: true }
}
contour mold_cavity {
  rect center: (0mm, 0mm), size: (56mm, 38mm), corner_rad: 6mm
}
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 6mm, jaw_top_z: -22mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "Steep-and-shallow 3D finish" {
    surface_finish {
      tool: ball6
      boundary: mold_cavity
      z_top: 0mm
      z_bottom: -8mm
      scallop: 0.05mm
      speed: 10000 rpm
      feed: 1200 mm/min
      coolant: flood
    }
  }
}
"#;
    let res = compile_program_full(src, Some("fanuc_mill"), None, None, Some(false), Some("standard"));
    assert!(res.ok, "surface_finish failed:\n{}", res.validation.format_human());
    let sim = res.simulation.as_ref().expect("simulation");
    assert_eq!(sim.collision_count, 0, "sim collisions: {:?}", sim.collisions);
    let gv = res.gcode_verification.as_ref().expect("gcode_verification");
    assert!(
        gv.ok && gv.sim_collisions_total == 0 && gv.part_gouges_total == 0,
        "gcode_verify issues: {:?}",
        gv.issues
    );

    let moves = &res.motion_plan.as_ref().expect("plan").setups[0].moves;
    let sf_moves: Vec<_> = moves.iter().filter(|m| m.op_kind == "surface_finish").collect();

    // 1. Must emit multi-level constant-Z steep contour passes down the walls
    let steep_zs: Vec<f64> = sf_moves
        .iter()
        .filter(|m| {
            m.meta["surf3d_zone"].as_str() == Some("steep_contour")
                && matches!(m.kind.as_str(), "linear" | "arc_cw" | "arc_ccw")
        })
        .filter_map(|m| m.z)
        .collect();
    let mut distinct_steep_zs: Vec<i64> = steep_zs.iter().map(|&z| (z * 100.0).round() as i64).collect();
    distinct_steep_zs.sort_unstable();
    distinct_steep_zs.dedup();
    assert!(
        distinct_steep_zs.len() >= 5,
        "expected >=5 constant-Z steep wall contour passes, got {:?}",
        distinct_steep_zs
    );

    // 2. Must emit smooth constant-scallop shallow raster passes on floor
    let shallow_cuts: Vec<_> = sf_moves
        .iter()
        .filter(|m| {
            m.meta["surf3d_zone"].as_str() == Some("shallow_raster")
                && matches!(m.kind.as_str(), "linear" | "arc_cw" | "arc_ccw")
        })
        .collect();
    assert!(
        shallow_cuts.len() >= 20,
        "expected >=20 shallow raster passes, got {}",
        shallow_cuts.len()
    );

    // 3. Zero mid-surface full retracts to retract_z (only initial start + final end retract!)
    let full_retract_rapids = sf_moves
        .iter()
        .filter(|m| m.kind == "rapid" && m.z.is_some_and(|z| (z - 30.0).abs() < 0.01))
        .count();
    assert_eq!(
        full_retract_rapids, 2,
        "surface_finish must have zero mid-surface full retracts (only start & end), got {full_retract_rapids}"
    );

    certify_src(src, "fanuc_mill", Some(false));
}

#[test]
fn test3_mill5_same_plane_short_linking_and_cross_plane_clearance_sphere_certified() {
    // Two consecutive ops on the EXACT same tilted front plane (even across two work_plane blocks
    // with identical A=90, C=0, origin=(0,-38,-24) using the same tool `em8`), followed by a
    // cross-plane move to Right Face (A=90, C=90, origin=(45,0,-24)).
    let src = r#"clearnc v1
program "Mill5_ShortLink_And_CrossPlane" {
  flavor: mill_5axis
  units: metric
  material: "6061-T6"
}
machine {
  kinematics: trunnion_ac
  a_limits: -120deg..120deg
  b_limits: -30deg..30deg
  c_limits: -360deg..360deg
  clearance_sphere_rad: 130mm
}
stock {
  form: dovetail_block
  size: (90mm, 76mm, 62mm)
  dovetail_height: 10mm
  dovetail_angle: 45deg
}
tools {
  tool em8 { type: flat_end_mill, dia: 8mm, flutes: 3, flute_len: 20mm, reach: 38mm, shank_dia: 8mm, holder_dia: 32mm, holder_len: 42mm, gauge_len: 88mm, center_cutting: true }
}
contour left_port {
  circle center: (-18mm, 0mm), rad: 8mm
}
contour right_port {
  circle center: (18mm, 0mm), rad: 8mm
}
contour side_slot {
  slot center: (0mm, 0mm), length: 28mm, width: 10mm, angle: 0deg
}
setup "Op 1" (axis: +Z) {
  workholding {
    type: dovetail_vise
    grip_z: -52mm
    vise_top_z: -52mm
  }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 2mm, clearance_sphere_rad: 130mm, cut_direction: climb }

  step "Front Face Left & Right Ports (Same Tilted Plane, Same Tool)" {
    work_plane "Front Port A" (tilt_a: 90deg, rotate_c: 0deg, origin: (0mm, -38mm, -24mm)) {
      pocket {
        tool: em8
        boundary: left_port
        z_top: 0mm
        z_bottom: -6mm
        step_down: 3mm
        entry: helix
        speed: 10000 rpm
        feed: 1100 mm/min
        coolant: flood
      }
    }
    work_plane "Front Port B" (tilt_a: 90deg, rotate_c: 0deg, origin: (0mm, -38mm, -24mm)) {
      pocket {
        tool: em8
        boundary: right_port
        z_top: 0mm
        z_bottom: -6mm
        step_down: 3mm
        entry: helix
        speed: 10000 rpm
        feed: 1100 mm/min
        coolant: flood
      }
    }
  }

  step "Right Face Cross-Plane Index (A=90, C=90)" {
    work_plane "Right Face" (tilt_a: 90deg, rotate_c: 90deg, origin: (45mm, 0mm, -24mm)) {
      pocket {
        tool: em8
        boundary: side_slot
        z_top: 0mm
        z_bottom: -6mm
        step_down: 3mm
        entry: helix
        speed: 10000 rpm
        feed: 1100 mm/min
        coolant: flood
      }
    }
  }
}
"#;

    for ctrl in ["fanuc_5axis", "haas_umc750", "siemens_840d"] {
        let res = compile_program_full(src, Some(ctrl), None, None, Some(false), Some("standard"));
        assert!(res.ok, "{ctrl} compile failed:\n{}", res.validation.format_human());
        let sim = res.simulation.as_ref().expect("simulation");
        assert_eq!(sim.collision_count, 0, "{ctrl} sim collisions: {:?}", sim.collisions);
        let gv = res.gcode_verification.as_ref().expect("gcode_verification");
        assert!(
            gv.ok && gv.sim_collisions_total == 0 && gv.part_gouges_total == 0,
            "{ctrl} gcode_verify failed: {:?}",
            gv.issues
        );

        let moves = &res.motion_plan.as_ref().expect("plan").setups[0].moves;
        // Must have ONLY 2 work_plane_on events (1 for shared Front plane, 1 for Right plane),
        // NOT 3! (Zero redundant TWP cancel/re-establish between Front Port A and Front Port B!)
        let wp_on_count = moves.iter().filter(|m| m.kind == "work_plane_on").count();
        assert_eq!(
            wp_on_count, 2,
            "{ctrl}: expected exactly 2 work_plane_on (same-plane shared TWP), got {wp_on_count}"
        );

        // Must emit in-plane short link moves at local clearance height (< retract_z = 30mm)
        let short_links: Vec<_> = moves
            .iter()
            .filter(|m| m.meta["in_plane_short_link"].as_bool() == Some(true))
            .collect();
        assert!(
            !short_links.is_empty(),
            "{ctrl}: expected in_plane_short_link moves between same-plane ops"
        );
        assert!(
            short_links
                .iter()
                .all(|m| m.meta["local_z"].as_f64().is_some_and(|lz| lz >= 2.0 - 1e-4 && lz < 10.0)),
            "{ctrl}: in-plane short link must travel at local clearance height, got {:?}",
            short_links.iter().map(|m| m.meta["local_z"].as_f64()).collect::<Vec<_>>()
        );

        // Cross-plane rotary transition MUST still emit full safe Z-home retract!
        let nc = flatten_nc(res.gcode.as_ref().expect("gcode"));
        match ctrl {
            "fanuc_5axis" => {
                assert_eq!(nc.matches("G68.2 ").count(), 2, "fanuc_5axis should emit exactly 2 G68.2");
                assert!(nc.contains("G91 G28 Z0."), "fanuc_5axis must retract to Z home before rotary index");
            }
            "haas_umc750" => {
                assert_eq!(nc.matches("G254 ").count(), 2, "haas_umc750 should emit exactly 2 G254");
                assert!(nc.contains("G53 G00 Z0."), "haas_umc750 must retract G53 Z0 before rotary index");
            }
            "siemens_840d" => {
                assert_eq!(nc.matches("CYCLE800(1,").count(), 2, "siemens_840d should emit exactly 2 CYCLE800");
                assert!(nc.contains("SUPA G00 Z0."), "siemens_840d must retract SUPA Z0 before rotary index");
            }
            _ => unreachable!(),
        }

        // Formal Lean 4 safety gate certification across all 3 controllers!
        certify_src(src, ctrl, Some(false));
    }

    // Clamp obstacle guard: if a clamp sits between (-18,0) and (+18,0) on Front Face,
    // short-linking MUST lift above the clamp instead of traversing through it.
    let (u, v, w) = clearnc::compiler_mill5::work_plane_basis(90.0, 0.0, 0.0);
    let stock = Aabb3D { min: [-45.0, -38.0, -62.0], max: [45.0, 38.0, 0.0] };
    let clamp = Aabb3D { min: [-6.0, -52.0, -32.0], max: [6.0, -38.0, -16.0] };
    let lifted = compute_safe_in_plane_link_z(
        [0.0, -38.0, -24.0],
        u,
        v,
        w,
        (-18.0, 0.0),
        (18.0, 0.0),
        0.0,
        0.0,
        2.0,
        30.0,
        4.0,
        Some(&stock),
        &[clamp],
    );
    assert!(
        lifted.unwrap_or(30.0) >= 17.0,
        "must lift above 14mm protruding clamp, got {:?}",
        lifted
    );
}

#[test]
fn test4_minimum_angle_rotary_indexing_avoids_360_unwinds_and_respects_limits() {
    // Case A: 270deg from 0deg -> shortest delta is -90deg (NOT +270deg!)
    // Case B: Consecutive planes C=170deg -> C=-170deg (same tool) -> posts +170deg -> +190deg
    //         (+20deg delta instead of -340deg unwind!), within [-360, 360].
    let src_unwind = r#"clearnc v1
program "Mill5_MinAngle_Rotary" {
  flavor: mill_5axis
  units: metric
  material: "6061-T6"
}
machine {
  kinematics: trunnion_ac
  a_limits: -120deg..120deg
  b_limits: -30deg..30deg
  c_limits: -360deg..360deg
  clearance_sphere_rad: 130mm
}
stock {
  form: cylinder
  dia: 84mm
  height: 54mm
}
tools {
  tool d6 { type: twist_drill, dia: 6mm, flute_len: 30mm, reach: 42mm, max_depth: 32mm, shank_dia: 6mm, holder_dia: 30mm, holder_len: 40mm }
}
setup "Op 1" (axis: +Z) {
  workholding { type: five_axis_vise, grip_z: -44mm, vise_top_z: -44mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 2mm, clearance_sphere_rad: 130mm, cut_direction: climb }

  step "Radial C=270deg (should index -90deg)" {
    work_plane "Radial 270" (tilt_a: 90deg, rotate_c: 270deg, origin: (-42mm, 0mm, -22mm)) {
      drill { tool: d6, at: [(0mm, 0mm)], z_top: 0mm, depth: 12mm, peck: 4mm, speed: 4500 rpm, feed: 400 mm/min, coolant: flood }
    }
  }
  step "Radial C=170deg" {
    work_plane "Radial 170" (tilt_a: 90deg, rotate_c: 170deg, origin: (7.29mm, 41.36mm, -22mm)) {
      drill { tool: d6, at: [(0mm, 0mm)], z_top: 0mm, depth: 12mm, peck: 4mm, speed: 4500 rpm, feed: 400 mm/min, coolant: flood }
    }
  }
  step "Radial C=-170deg (should index +190deg, +20deg delta from 170deg)" {
    work_plane "Radial -170" (tilt_a: 90deg, rotate_c: -170deg, origin: (-7.29mm, 41.36mm, -22mm)) {
      drill { tool: d6, at: [(0mm, 0mm)], z_top: 0mm, depth: 12mm, peck: 4mm, speed: 4500 rpm, feed: 400 mm/min, coolant: flood }
    }
  }
}
"#;

    for ctrl in ["fanuc_5axis", "haas_umc750", "siemens_840d"] {
        let res = compile_program_full(src_unwind, Some(ctrl), None, None, Some(false), Some("standard"));
        assert!(res.ok, "{ctrl} compile failed:\n{}", res.validation.format_human());
        let sim = res.simulation.as_ref().expect("simulation");
        assert_eq!(sim.collision_count, 0, "{ctrl} sim collisions: {:?}", sim.collisions);
        let gv = res.gcode_verification.as_ref().expect("gcode_verification");
        assert!(
            gv.ok && gv.sim_collisions_total == 0 && gv.part_gouges_total == 0,
            "{ctrl} gcode_verify failed: {:?}",
            gv.issues
        );
        let nc = flatten_nc(res.gcode.as_ref().expect("gcode"));
        match ctrl {
            "fanuc_5axis" => {
                assert!(nc.contains("I-90. J90. K0."), "fanuc_5axis should index 270deg -> -90deg:\n{nc}");
                assert!(!nc.contains("I270."), "fanuc_5axis must not unwind to +270deg:\n{nc}");
                assert!(nc.contains("I-190. J90. K0.") || nc.contains("I190. J90. K0."),
                    "fanuc_5axis should take shortest delta across ±180deg:\n{nc}");
            }
            "siemens_840d" => {
                assert!(nc.contains(",-90.,0.,90.,"), "siemens_840d should index 270deg -> -90deg:\n{nc}");
                assert!(!nc.contains(",270.,0.,90.,"), "siemens_840d must not unwind to +270deg:\n{nc}");
                assert!(nc.contains(",-190.,0.,90.,") || nc.contains(",190.,0.,90.,"),
                    "siemens_840d should take shortest delta across ±180deg:\n{nc}");
            }
            "haas_umc750" => {
                // On B/C trunnion, A=90 C=270 has w=(1,0,0) -> B=90, C=0 (even shorter!)
                // and A=90 C=170 -> w=(-sin170, cos170, 0), A=90 C=-170 -> +20deg delta in C!
                assert!(!nc.contains("C270."), "haas_umc750 must avoid 270deg unwind:\n{nc}");
            }
            _ => unreachable!(),
        }
        certify_src(src_unwind, ctrl, Some(false));
    }

    // Case C: Unidirectional c_limits (0deg..360deg) MUST strictly respect limits (keep C=270deg, never negative!)
    let src_unidir = src_unwind
        .replace("c_limits: -360deg..360deg", "c_limits: 0deg..360deg")
        .replace("rotate_c: -170deg", "rotate_c: 190deg");
    let res_uni = compile_program_full(&src_unidir, Some("fanuc_5axis"), None, None, Some(false), Some("standard"));
    assert!(res_uni.ok, "unidirectional C limits compile failed:\n{}", res_uni.validation.format_human());
    let gv_uni = res_uni.gcode_verification.as_ref().expect("gv");
    assert!(gv_uni.ok && gv_uni.sim_collisions_total == 0, "unidir gv failed: {:?}", gv_uni.issues);
    let nc_uni = flatten_nc(res_uni.gcode.as_ref().expect("gcode"));
    assert!(
        nc_uni.contains("I270. J90. K0.") && !nc_uni.contains("I-90."),
        "unidirectional [0..360] machine must stay inside [0..360] and emit I270.:\n{nc_uni}"
    );
    certify_src(&src_unidir, "fanuc_5axis", Some(false));

    // Case D: Direct helper boundary check for simultaneous RTCP wraparound (`170° -> -170°` = `+20°` <= 45° singularity bound)
    let c_next = shortest_rotary_angle_in_limits(-170.0, 170.0, [-360.0, 360.0]);
    assert!((c_next - 190.0).abs() < 1e-6);
    assert!((c_next - 170.0).abs() <= 45.0, "must stay within Lean 4 ROTARY_SINGULARITY_JUMP bound");
}

#[test]
fn test5_mill5_same_plane_short_link_clears_2d_clamp_and_polygon_clamp_certified() {
    // End-to-end 5-axis program with a standard 2D `clamp(...)` (z_top: 18mm) sitting directly
    // between two consecutive same-plane (`+Z`) same-tool pockets (`left_pocket` at X=-28,
    // `right_pocket` at X=+28), plus a `polygon_clamp(...)` variant.
    // The link MUST lift strictly above `z_top: 18mm` (never short-linking through the clamp at Z=2mm!)
    // and pass simulation, gcode_verify, and Lean 4 `certify_program` across Fanuc, Haas, and Siemens!
    let src_2d_clamp = r#"clearnc v1
program "Mill5_Clamp_KeepOut_ShortLink" {
  flavor: mill_5axis
  units: metric
  material: "6061-T6"
}
machine {
  kinematics: trunnion_ac
  a_limits: -120deg..120deg
  b_limits: -30deg..30deg
  c_limits: -360deg..360deg
  clearance_sphere_rad: 130mm
}
stock {
  form: block
  size: (110mm, 76mm, 44mm)
}
tools {
  tool em8 { type: flat_end_mill, dia: 8mm, flutes: 3, flute_len: 20mm, reach: 38mm, shank_dia: 8mm, holder_dia: 32mm, holder_len: 42mm, gauge_len: 88mm, center_cutting: true }
}
contour left_pocket {
  circle center: (-30mm, 0mm), rad: 10mm
}
contour right_pocket {
  circle center: (30mm, 0mm), rad: 10mm
}
setup "Op 1" (axis: +Z) {
  workholding {
    type: five_axis_vise
    grip_z: -34mm
    vise_top_z: -34mm
    keep_out: [
      clamp(name: "mid_clamp", center: (0mm, 0mm), size: (16mm, 24mm), z_top: 18mm)
    ]
  }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 2mm, clearance_sphere_rad: 130mm, cut_direction: climb }

  step "Two pockets separated by mid_clamp" {
    pocket {
      tool: em8
      boundary: left_pocket
      z_top: 0mm
      z_bottom: -6mm
      step_down: 3mm
      entry: helix
      speed: 10000 rpm
      feed: 1100 mm/min
      coolant: flood
    }
    pocket {
      tool: em8
      boundary: right_pocket
      z_top: 0mm
      z_bottom: -6mm
      step_down: 3mm
      entry: helix
      speed: 10000 rpm
      feed: 1100 mm/min
      coolant: flood
    }
  }
}
"#;

    let src_poly_clamp = src_2d_clamp.replace(
        r#"clamp(name: "mid_clamp", center: (0mm, 0mm), size: (16mm, 24mm), z_top: 18mm)"#,
        r#"polygon_clamp(name: "mid_poly_clamp", polygon: [(-8mm, -12mm), (8mm, -12mm), (8mm, 12mm), (-8mm, 12mm)], z_top: 18mm)"#,
    );

    for (label, src) in [("2d_clamp", src_2d_clamp), ("polygon_clamp", src_poly_clamp.as_str())] {
        for ctrl in ["fanuc_5axis", "haas_umc750", "siemens_840d"] {
            let res = compile_program_full(src, Some(ctrl), None, None, Some(false), Some("standard"));
            assert!(res.ok, "{label}/{ctrl} compile failed:\n{}", res.validation.format_human());
            let sim = res.simulation.as_ref().expect("simulation");
            assert_eq!(sim.collision_count, 0, "{label}/{ctrl} sim collisions: {:?}", sim.collisions);
            let gv = res.gcode_verification.as_ref().expect("gcode_verification");
            assert!(
                gv.ok && gv.sim_collisions_total == 0 && gv.part_gouges_total == 0,
                "{label}/{ctrl} gcode_verify failed: {:?}",
                gv.issues
            );

            // Any in_plane_short_link between left_pocket and right_pocket MUST clear z_top = 18mm!
            let moves = &res.motion_plan.as_ref().expect("plan").setups[0].moves;
            for mv in moves
                .iter()
                .filter(|m| m.meta["in_plane_short_link"].as_bool() == Some(true))
            {
                let lz = mv.meta["local_z"].as_f64().unwrap_or(0.0);
                assert!(
                    lz > 18.0 + 1.0,
                    "{label}/{ctrl}: short link Z={lz}mm failed to clear z_top=18mm clamp!"
                );
            }

            // Formal Lean 4 safety gate (`RAPID_INTO_KEEPOUT_BOX`) certification!
            certify_src(src, ctrl, Some(false));
        }
    }
}
