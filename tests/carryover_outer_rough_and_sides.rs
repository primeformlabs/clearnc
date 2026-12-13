//! Regression tests for ClearNC v0.24.9 multi-setup profile carryover (compiler half):
//! 1. Asymmetric `rect` `profile_outside` (`cy = +10.1mm`, `front_alw = 22.2mm`, `back_alw = 2.0mm`)
//!    emits radial step-in roughing passes across the heavy front overhang with 0 collisions.
//! 2. `polygon` (L-bracket) and `circle` `profile_outside` on oversized stock emit radial step-in
//!    roughing passes (with `visual_margin_mm == 0`) and certify cleanly with 0 collisions / 0 gouges.
//! 3. Partial-side `profile_outside { sides: [front, left] }` emits a clipped-stock `outer_profile`
//!    `cad_event` trimming only the machined side(s) while keeping unmachined sides at raw stock extent.
//! 4. Side-rotated setup with `z_zero: finished_top_face` on a face previously trimmed by
//!    `profile_outside` (no `face_mill`) aligns compiler `ipw_vol_frame` Z-top exactly.

use clearnc::compile_program_full;
use clearnc::simulate::{CadContour2D, CadMillEvent};

fn assert_close(actual: f64, expected: f64, tol: f64, label: &str) {
    assert!(
        (actual - expected).abs() <= tol,
        "{label}: expected {expected:.3} +/- {tol:.3}, got {actual:.3}"
    );
}

#[test]
fn asymmetric_rect_profile_outside_roughs_heavy_front_overhang_cleanly() {
    // Stock: 114.5(X) x 114.2(Y) x 60(Z) -> Y in [-57.1, +57.1].
    // Part:  114.0(X) x 90.0(Y), back_alw = 2.0mm -> y_max = +55.1, y_min = -34.9,
    //        cy = (+55.1 - 34.9)/2 = +10.1mm, front_alw = 57.1 - 34.9 = 22.2mm!
    let src = r#"
clearnc v1
program "AsymmetricRect_OuterRough" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
  author:   engineer
}
stock {
  form: block
  size: (114.5mm, 114.2mm, 60mm)
}
tools {
  tool em12 { pocket: 1, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 35mm, reach: 45mm, center_cutting: true }
}
safety {
  retract_z:     35mm
  clearance_z:   2.0mm
  cut_direction: climb
}
contour base_a_outer {
  rect center: (0mm, 10.1mm), size: (114.0mm, 90.0mm), corner_rad: 5mm
}
setup "Op 1 - Asymmetric Outer Profile" (axis: +Z) {
  workholding {
    type:      vise
    jaw_top_z: -40mm
  }
  datum {
    work_offset: "G54"
    x_zero:      stock_center
    y_zero:      stock_center
    z_zero:      stock_top
  }
  step "Rough asymmetric base_a_outer" {
    profile_outside {
      tool:      em12
      contour:   base_a_outer
      z_top:     0mm
      z_bottom:  -15mm
      step_down: 5mm
      speed:     6000 rpm
      feed:      1200 mm/min
      coolant:   flood
    }
  }
}
"#;
    let res = compile_program_full(
        src,
        Some("mitsubishi_m80"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    assert!(
        res.ok,
        "asymmetric rect should compile cleanly: {:?}",
        res.validation.diagnostics
    );
    let sim = res.simulation.as_ref().expect("simulation present");
    assert!(
        sim.ok && sim.collision_count == 0,
        "expected 0 collisions, got: {:?}",
        sim.collisions
    );
    let gcv = res
        .gcode_verification
        .as_ref()
        .expect("gcode_verification present");
    assert!(
        gcv.ok && gcv.sim_collisions_total == 0 && gcv.part_gouges_total == 0,
        "gcode verification failed: {:?}",
        gcv.issues
    );

    // Verify radial roughing actually sweeps out across the 22.2mm front overhang!
    // Finish pass tool center on front wall (-34.9mm) is at Y = -34.9 - 6.0 = -40.9mm.
    // Outermost roughing pass must reach well past Y = -55mm to peel the raw front edge at Y = -57.1mm.
    let prof_ys: Vec<f64> = sim.setups[0]
        .segments
        .iter()
        .filter(|s| s.op_kind == "profile_outside" && matches!(s.kind.as_str(), "cut" | "arc_cw" | "arc_ccw"))
        .flat_map(|s| [s.from[1], s.to[1]])
        .collect();
    assert!(!prof_ys.is_empty(), "profile_outside should emit cutting segments");
    let min_cut_y = prof_ys.iter().copied().fold(f64::INFINITY, f64::min);
    assert!(
        min_cut_y <= -55.0,
        "asymmetric front overhang (22.2mm) must be radially roughed out to <= -55mm, got min_cut_y={min_cut_y:.2}"
    );
}

#[test]
fn polygon_l_bracket_and_circle_outer_profiles_emit_radial_roughing_and_certify() {
    // 1. Concave L-bracket polygon on oversized rectangular stock (NO manual waste pocket).
    let poly_src = r#"
clearnc v1
program "Polygon_LBracket_OuterRough" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
  author:   engineer
}
stock {
  form: block
  size: (120mm, 100mm, 30mm)
}
tools {
  tool em12 { pocket: 1, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 26mm, reach: 38mm, center_cutting: true }
}
safety {
  retract_z:     30mm
  clearance_z:   2.0mm
  cut_direction: climb
}
contour l_bracket {
  polygon points: [
    (-50mm, -40mm),
    ( 50mm, -40mm),
    ( 50mm,   0mm),
    (  0mm,   0mm),
    (  0mm,  40mm),
    (-50mm,  40mm)
  ]
}
setup "Op 1 - L-Bracket Outer Profile" (axis: +Z) {
  workholding {
    type:      vise
    jaw_top_z: -20mm
  }
  datum {
    work_offset: "G54"
    x_zero:      stock_center
    y_zero:      stock_center
    z_zero:      stock_top
  }
  step "Rough L-bracket perimeter" {
    profile_outside {
      tool:       em12
      contour:    l_bracket
      z_top:      0mm
      z_bottom:   -12mm
      step_down:  4mm
      leave_wall: 0.2mm
      speed:      6500 rpm
      feed:       1300 mm/min
      coolant:    flood
    }
  }
}
"#;
    let poly_res = compile_program_full(
        poly_src,
        Some("fanuc_mill"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    assert!(
        poly_res.ok,
        "polygon L-bracket should compile cleanly: {:?}",
        poly_res.validation.diagnostics
    );
    let poly_sim = poly_res.simulation.as_ref().expect("poly sim");
    assert!(
        poly_sim.ok && poly_sim.collision_count == 0,
        "polygon L-bracket sim collisions: {:?}",
        poly_sim.collisions
    );
    let poly_gcv = poly_res.gcode_verification.as_ref().expect("poly gcv");
    assert!(
        poly_gcv.ok && poly_gcv.sim_collisions_total == 0 && poly_gcv.part_gouges_total == 0,
        "polygon L-bracket gcv failed: {:?}",
        poly_gcv.issues
    );
    // Outermost radial roughing ring must reach well outside the final finish pass (X = -56.2mm),
    // stepping inward from the oversized raw corner at (+60, +50) (distance ~50mm from L-bracket)!
    let poly_max_x = poly_sim.setups[0]
        .segments
        .iter()
        .filter(|s| s.op_kind == "profile_outside" && matches!(s.kind.as_str(), "cut" | "arc_cw" | "arc_ccw"))
        .flat_map(|s| [s.from[0], s.to[0]])
        .fold(f64::NEG_INFINITY, f64::max);
    assert!(
        poly_max_x >= 68.0,
        "polygon L-bracket must emit radial roughing passes well outside final wall (+56.2mm), got max_x={poly_max_x:.2}"
    );

    // 2. Circle outer profile on oversized square stock (100x100 stock, Ø70mm part -> corner overhang ~35.7mm!).
    let circle_src = r#"
clearnc v1
program "Circle_OuterRough" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
  author:   engineer
}
stock {
  form: block
  size: (100mm, 100mm, 25mm)
}
tools {
  tool em12 { pocket: 1, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 25mm, reach: 38mm, center_cutting: true }
}
safety {
  retract_z:     30mm
  clearance_z:   2.0mm
  cut_direction: climb
}
contour outer_disk {
  circle center: (0mm, 0mm), dia: 70mm
}
setup "Op 1 - Circular Outer Profile" (axis: +Z) {
  workholding {
    type:      vise
    jaw_top_z: -18mm
  }
  datum {
    work_offset: "G54"
    x_zero:      stock_center
    y_zero:      stock_center
    z_zero:      stock_top
  }
  step "Rough circular perimeter" {
    profile_outside {
      tool:       em12
      contour:    outer_disk
      z_top:      0mm
      z_bottom:   -10mm
      step_down:  5mm
      leave_wall: 0.2mm
      speed:      6500 rpm
      feed:       1300 mm/min
      coolant:    flood
    }
  }
}
"#;
    let circ_res = compile_program_full(
        circle_src,
        Some("fanuc_mill"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    assert!(
        circ_res.ok,
        "circle outer profile should compile cleanly: {:?}",
        circ_res.validation.diagnostics
    );
    let circ_sim = circ_res.simulation.as_ref().expect("circle sim");
    assert!(
        circ_sim.ok && circ_sim.collision_count == 0,
        "circle outer profile sim collisions: {:?}",
        circ_sim.collisions
    );
    let circ_gcv = circ_res.gcode_verification.as_ref().expect("circle gcv");
    assert!(
        circ_gcv.ok && circ_gcv.sim_collisions_total == 0 && circ_gcv.part_gouges_total == 0,
        "circle outer profile gcv failed: {:?}",
        circ_gcv.issues
    );
    // Final pass radius is 35 + 6 + 0.2 = 41.2mm. Corner distance is 50*sqrt(2) = 70.71mm,
    // so outermost roughing ring must exceed R >= 65mm!
    let circ_max_r = circ_sim.setups[0]
        .segments
        .iter()
        .filter(|s| s.op_kind == "profile_outside" && matches!(s.kind.as_str(), "cut" | "arc_cw" | "arc_ccw"))
        .flat_map(|s| [s.from[0].hypot(s.from[1]), s.to[0].hypot(s.to[1])])
        .fold(0.0f64, f64::max);
    assert!(
        circ_max_r >= 65.0,
        "circle outer profile must emit radial roughing passes covering raw corners (R>=65mm), got max_r={circ_max_r:.2}"
    );
}

#[test]
fn partial_side_profile_outside_emits_clipped_outer_profile_cad_event() {
    // Stock: 120(X) x 100(Y) x 25(Z) -> [-60, +60] x [-50, +50].
    // Contour: 100(X) x 80(Y) centered at (0, 0) -> [-50, +50] x [-40, +40].
    // `sides: [front, left]` trims ONLY `-Y` (to -40) and `-X` (to -50),
    // leaving `+X` at +60 and `+Y` at +50 -> clipped rect X in [-50, +60] (w=110, cx=+5),
    // Y in [-40, +50] (h=90, cy=+5)!
    let sharp_src = r#"
clearnc v1
program "PartialSides_SharpCadEvent" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6"
  author:   engineer
}
stock { form: block, size: (120mm, 100mm, 25mm) }
tools {
  tool em10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 4, flute_len: 25mm, reach: 35mm, center_cutting: true }
}
safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
contour part_box { rect center: (0mm, 0mm), size: (100mm, 80mm) }
setup "Op 1 - Front & Left Sides Only" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -18mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  step "Trim front and left" {
    profile_outside {
      tool:      em10
      contour:   part_box
      sides:     [front, left]
      z_top:     0mm
      z_bottom:  -10mm
      step_down: 5mm
      speed:     6000 rpm
      feed:      1000 mm/min
      coolant:   flood
    }
  }
}
"#;
    let sharp_res = compile_program_full(
        sharp_src,
        Some("fanuc_mill"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    assert!(sharp_res.ok, "sharp partial-side failed: {:?}", sharp_res.validation.diagnostics);
    let sharp_cad = sharp_res
        .simulation
        .as_ref()
        .and_then(|s| s.setups[0].mill.as_ref())
        .and_then(|m| m.cad.as_ref())
        .expect("CAD model present");
    let outer_evs: Vec<_> = sharp_cad
        .events
        .iter()
        .filter_map(|ev| match ev {
            CadMillEvent::OuterProfile {
                contour,
                z_top,
                z_bottom,
                ..
            } => Some((contour, *z_top, *z_bottom)),
            _ => None,
        })
        .collect();
    assert!(
        !outer_evs.is_empty(),
        "partial-side profile_outside [front, left] MUST emit outer_profile cad_event"
    );
    let (contour, zt, zb) = outer_evs.last().unwrap();
    assert_close(*zt, 0.0, 0.05, "partial-side z_top");
    assert_close(*zb, -10.0, 0.05, "partial-side z_bottom");
    match contour {
        CadContour2D::Rect {
            cx,
            cy,
            w,
            h,
            corner_rad,
        } => {
            assert_close(*cx, 5.0, 0.05, "clipped rect cx");
            assert_close(*cy, 5.0, 0.05, "clipped rect cy");
            assert_close(*w, 110.0, 0.05, "clipped rect w (left trimmed to -50, right kept at +60)");
            assert_close(*h, 90.0, 0.05, "clipped rect h (front trimmed to -40, rear kept at +50)");
            assert_close(*corner_rad, 0.0, 0.05, "sharp clipped rect corner_rad");
        }
        other => panic!("expected clipped Rect contour for sharp partial sides, got {other:?}"),
    }

    // Also verify rounded-rect partial-side `[front, left]` emits a clipped Polygon with SW fillet!
    let rounded_src = sharp_src.replace(
        "rect center: (0mm, 0mm), size: (100mm, 80mm)",
        "rect center: (0mm, 0mm), size: (100mm, 80mm), corner_rad: 8mm",
    );
    let rounded_res = compile_program_full(
        &rounded_src,
        Some("fanuc_mill"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    assert!(rounded_res.ok, "rounded partial-side failed: {:?}", rounded_res.validation.diagnostics);
    let rounded_cad = rounded_res
        .simulation
        .as_ref()
        .and_then(|s| s.setups[0].mill.as_ref())
        .and_then(|m| m.cad.as_ref())
        .expect("rounded CAD model present");
    let rounded_ev = rounded_cad
        .events
        .iter()
        .rev()
        .find_map(|ev| match ev {
            CadMillEvent::OuterProfile { contour, .. } => Some(contour),
            _ => None,
        })
        .expect("rounded partial-side must emit outer_profile cad_event");
    match rounded_ev {
        CadContour2D::Polygon { pts } => {
            assert!(pts.len() >= 10, "expected rounded SW corner arc points, got {} pts", pts.len());
            let min_x = pts.iter().map(|p| p[0]).fold(f64::INFINITY, f64::min);
            let max_x = pts.iter().map(|p| p[0]).fold(f64::NEG_INFINITY, f64::max);
            let min_y = pts.iter().map(|p| p[1]).fold(f64::INFINITY, f64::min);
            let max_y = pts.iter().map(|p| p[1]).fold(f64::NEG_INFINITY, f64::max);
            assert_close(min_x, -50.0, 0.05, "rounded clipped poly min_x");
            assert_close(max_x, 60.0, 0.05, "rounded clipped poly max_x (raw stock right)");
            assert_close(min_y, -40.0, 0.05, "rounded clipped poly min_y");
            assert_close(max_y, 50.0, 0.05, "rounded clipped poly max_y (raw stock rear)");
            // Unmachined NE corner (+60, +50) must stay sharp; machined SW corner (-50, -40) must be rounded off!
            assert!(
                pts.iter().any(|p| (p[0] - 60.0).abs() < 0.05 && (p[1] - 50.0).abs() < 0.05),
                "unmachined NE stock corner must remain sharp at (+60, +50)"
            );
            assert!(
                !pts.iter().any(|p| (p[0] - (-50.0)).abs() < 0.5 && (p[1] - (-40.0)).abs() < 0.5),
                "machined SW corner (-50, -40) must be filleted by R8"
            );
        }
        other => panic!("expected clipped Polygon contour for rounded [front, left], got {other:?}"),
    }
}

#[test]
fn side_rotated_finished_top_face_after_profile_outside_keeps_exact_ipw_z_alignment() {
    // Raw stock: 120(X) x 100(Y) x 80(Z) -> canonical Y in [-50, +50], Z in [-40, +40].
    // Op 1 (+Z):
    //   - `profile_outside` trims +Y face from +50mm to +44mm (6.0mm removal on +Y via profile_outside, NO face_mill on +Y!)
    //   - Optional `pocket` cuts a 15mm-deep recess into the finished +Y face (`Y in [+29, +44]`, `Z in [-35, 0]`).
    // Op 2 (+Y, `stand_back_up`, `z_zero: finished_top_face`, NO `face_mill`):
    //   - In Op 2, `Z = 0` IS canonical `Y = +44mm` (so `raw_top_z` MUST be `+6.0mm`, NOT `0.0mm`!).
    //   - Op 1's recess `Y in [+29, +44]` maps to Op 2 `Z in [-15, 0]`.
    //   - Op 2 cuts a pocket from `z_top: 0mm` to `z_bottom: -30mm` (`step_down: 5mm`):
    //     * Upper levels `Z = -5, -10` sit inside Op 1's recess (`Z in [-15, 0]`) -> skipped by 3D IPW!
    //     * Deeper levels `Z = -20, -25, -30` are solid metal below `Z = -15` -> MUST NOT be skipped!
    //     (Under the old `raw_top_z = 0.0` bug, Op 1's recess shifted by -6mm to `Z in [-21, -6]`,
    //      erroneously skipping `Z = -20` and leaving a 6mm uncarved shift!)
    let make_src = |include_op1_recess: bool| -> String {
        let recess = if include_op1_recess {
            r#"
  step "Cut 15mm recess behind finished +Y wall (+29..+46mm)" {
    pocket {
      tool: em12
      boundary: back_recess
      z_top: 0mm
      z_bottom: -35mm
      step_down: 5mm
      step_over: 45%
      entry: ramp(angle: 3deg)
      speed: 5500 rpm
      feed: 1100 mm/min
    }
  }
"#
        } else {
            ""
        };
        format!(
            r#"
clearnc v1
program "IpwVolFrame_ProfileTrimmedZTop" {{
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
  author:   engineer
}}
stock {{ form: block, size: (120mm, 100mm, 80mm) }}
tools {{
  tool em12 {{ pocket: 1, type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 42mm, reach: 48mm, center_cutting: true }}
}}
safety {{ retract_z: 35mm, clearance_z: 2.0mm, cut_direction: climb }}

// Trims +Y from +50mm to +44mm (6.0mm removal on +Y)
contour op1_outer {{ rect center: (0mm, -3mm), size: (116mm, 94mm) }}
// Recess inside +Y finished face: Y in [+29, +48] (15mm deep from Y=+44mm finished face)
contour back_recess {{ rect center: (0mm, 38.5mm), size: (80mm, 19mm) }}
// Op 2 pocket centered in the recess XY footprint (Op 1 Z in [-35, 0] -> Op 2 Y in [-40, -5])
contour op2_pocket {{ rect center: (0mm, -22.5mm), size: (48mm, 22mm), corner_rad: 7mm }}

setup "Op 1 - Top (+Z)" (axis: +Z) {{
  workholding {{ type: vise, jaw_top_z: -55mm }}
  datum {{ work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }}
  defaults {{ coolant: flood }}
  step "Profile outer (+Y -> +44mm)" {{
    profile_outside {{ tool: em12, contour: op1_outer, z_top: 0mm, z_bottom: -35mm, step_down: 7mm, speed: 5500 rpm, feed: 1100 mm/min }}
  }}
  {recess}
}}

setup "Op 2 - Back (+Y, finished_top_face, no face_mill)" (axis: +Y) {{
  workholding {{ type: vise, from_setup: 1, flip: "stand_back_up", jaw_top_z: -65mm }}
  datum {{ work_offset: "G55", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }}
  defaults {{ coolant: flood }}
  step "Pocket from finished +Y face (Z=0 -> -30mm)" {{
    pocket {{
      tool: em12
      boundary: op2_pocket
      z_top: 0mm
      z_bottom: -30mm
      step_down: 5mm
      step_over: 45%
      entry: helix(dia: 6mm, ramp: 2deg)
      speed: 5500 rpm
      feed: 1100 mm/min
    }}
  }}
}}
"#
        )
    };

    let base = compile_program_full(
        &make_src(false),
        Some("mitsubishi_m80"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    assert!(base.ok, "baseline failed: {:?}", base.validation.diagnostics);

    let trimmed = compile_program_full(
        &make_src(true),
        Some("mitsubishi_m80"),
        None,
        None,
        Some(false),
        Some("standard"),
    );
    assert!(trimmed.ok, "trimmed failed: {:?}", trimmed.validation.diagnostics);

    let sim_base = base.simulation.as_ref().expect("base sim");
    let sim_trim = trimmed.simulation.as_ref().expect("trim sim");
    assert!(
        sim_trim.ok && sim_trim.collision_count == 0,
        "trimmed sim must have 0 collisions: {:?}",
        sim_trim.collisions
    );

    let base_cuts = sim_base.setups[1]
        .segments
        .iter()
        .filter(|s| s.op_kind == "pocket" && matches!(s.kind.as_str(), "cut" | "arc_cw" | "arc_ccw"))
        .count();
    let trim_cuts = sim_trim.setups[1]
        .segments
        .iter()
        .filter(|s| s.op_kind == "pocket" && matches!(s.kind.as_str(), "cut" | "arc_cw" | "arc_ccw"))
        .count();
    assert!(
        trim_cuts > 0 && trim_cuts < base_cuts,
        "3D IPW must skip pure-air upper levels in Op 2 (base={base_cuts}, trim={trim_cuts})"
    );

    // Check exact Z-level alignment: Z = -20mm is 5mm deep in SOLID metal below the 15mm Op 1 recess!
    // Under the old bug (raw_top_z = 0 instead of +6), the recess shifted to [-21, -6] and Z = -20 was skipped!
    let has_cut_at_z20 = sim_trim.setups[1].segments.iter().any(|s| {
        s.op_kind == "pocket"
            && matches!(s.kind.as_str(), "cut" | "arc_cw" | "arc_ccw")
            && (s.from[2] - (-20.0)).abs() < 0.2
            && (s.to[2] - (-20.0)).abs() < 0.2
    });
    assert!(
        has_cut_at_z20,
        "Op 2 pocket MUST cut solid metal at Z = -20mm (exact ipw_vol_frame alignment at raw_top_z = +6.0mm)"
    );
    // Meanwhile Z = -5mm is 100% air inside Op 1's 15mm recess and must be skipped!
    let has_cut_at_z5 = sim_trim.setups[1].segments.iter().any(|s| {
        s.op_kind == "pocket"
            && matches!(s.kind.as_str(), "cut" | "arc_cw" | "arc_ccw")
            && (s.from[2] - (-5.0)).abs() < 0.2
            && (s.to[2] - (-5.0)).abs() < 0.2
    });
    assert!(
        !has_cut_at_z5,
        "Op 2 pocket Z = -5mm sits inside Op 1's 15mm recess and should be skipped by 3D IPW"
    );
}
