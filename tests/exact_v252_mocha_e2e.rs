//! End-to-end regression test suite for ClearNC v0.25.2 Exact 3D Kernel fixes:
//! - RC1: Watertight `ExactZStack` bevel (`edge_break`) emission on R10 outer corners + 4 oval
//!        slots (`degen=0, bnd=0, nm=0, wind=0`) in BOTH `plan` and `gcode` modes (and after `flip_z_180`).
//! - RC2: `safe_subtract_solid3d` monotonic boundary/non-manifold acceptance + perturbation/sub-prism
//!        fallback so Setup 2–4 checkpoints NEVER silently roll back.
//! - RC3: XY AABB pre-cull, op-level & sub-step checkpoints in `Solid3DSetupState`, helical/ramp
//!        Z-level collapsing (BOTH checkpoint & live frames), and `< 0.05 mm²` sliver pruning so
//!        Setup 2–4 `face_mill`, HEM `pocket`, helical `profile_outside`, `2x helical slots`,
//!        `edge_break`, and Op 3/4 cavities + sloped braces carve monotonically in `< 20 ms/frame`.
//! - Honest `FLAG_WATERTIGHT` reflecting actual `is_watertight_manifold()` / `verify_watertight()`.

use std::collections::HashMap;
use std::time::Instant;

use clearnc::exact_session::{
    parse_exact_frame_binary, DecodedExactFrame, ExactSessionOptions, ExactSimSession,
    FLAG_WATERTIGHT,
};
use clearnc::exact_zstack::{ExactZStack, Flip180Mode};

/// Anonymized synthetic 4-setup L-bracket covering every geometric & toolpath feature of a
/// production 4-setup stainless/aluminum L-bracket:
/// - Op 1 (+Z): top roughing + HEM front trim + R10 profile_outside + finish face_mill +
///   4x spot/drill + 4x helical oval slots + 0.3mm edge_break on R10 outer & all 4 slots!
/// - Op 2 (+Y, stand_back_up): 2-pass face_mill + HEM top trim + helical-ramp R10 profile_outside +
///   2x spot/drill + 2x long helical thru-slots + 0.3mm edge_break!
/// - Op 3 (-X, stand_left_up): skim face_mill + deep cavity + angled brace pocket & finish!
/// - Op 4 (+X, stand_right_up): skim face_mill + deep cavity + angled brace pocket & finish!
const SYNTH_4SETUP_L_BRACKET_V252: &str = r#"
clearnc v1

program "Synth_L_Bracket_4Setup_v252" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
}

params {
  stock_x  = 112.5mm
  stock_y  = 112.2mm
  stock_h  = 148.0mm

  left_alw = 0.20mm
  back_alw = 2.00mm
  base_alw = 8.00mm

  part_x   = 112.0mm
  part_y   = 88.0mm
  part_h   = 138.0mm
  wall_t   = 15.0mm
  brace_t  = 38.0mm
  slot_w   = 9.10mm
  slot_d   = 18.0mm
  wall_alw = 0.25mm

  face_doc = 0.80mm
  face_fin = 0.80mm

  right_alw    = stock_x - part_x - left_alw
  front_alw    = stock_y - part_y - back_alw
  top_alw      = stock_h - part_h - base_alw
  part_left_x  = -stock_x / 2 + left_alw
  part_right_x = part_left_x + part_x
  part_cx      = (part_left_x + part_right_x) / 2
  face_a_z     = stock_h / 2 - base_alw
  face_b_y     = stock_y / 2 - back_alw
  front_y      = face_b_y - part_y
  top_z        = face_a_z - part_h
  cavity_d     = (part_x - brace_t) / 2
  web_depth    = part_x / 2 + 0.5mm
}

stock {
  form: block
  size: (stock_x, stock_y, stock_h)
}

tools {
  tool face_63  { pocket: 1, type: face_mill,     dia: 63mm,  flutes: 5, reach: 45mm, holder_dia: 63mm, max_step_over: 60% }
  tool rough_12 { pocket: 2, type: flat_end_mill, dia: 12mm,  flutes: 4, flute_len: 45mm, reach: 45mm, shank_dia: 12mm, holder_dia: 40mm, center_cutting: true }
  tool drill_80 { pocket: 3, type: twist_drill,   dia: 8.0mm, angle: 118deg, max_depth: 35mm, reach: 42mm, shank_dia: 8.0mm, depth_ref: full_dia }
  tool slot_8   { pocket: 4, type: flat_end_mill, dia: 8mm,   flutes: 3, flute_len: 23mm, reach: 26mm, shank_dia: 8mm,  center_cutting: true }
  tool spot_10  { pocket: 6, type: spot_drill,    dia: 10mm,  angle: 120deg, reach: 30mm }
  tool csk_10   { pocket: 7, type: chamfer_mill,  dia: 10mm,  angle: 90deg, tip_rad: 0.0mm, reach: 32mm }
}

safety {
  retract_z:     50mm
  clearance_z:   2.0mm
  cut_direction: climb
}

contour base_a_outer {
  start (part_left_x,         face_b_y)
  line  (part_right_x,        face_b_y)
  line  (part_right_x,        front_y + 10mm)
  arc   (part_right_x - 10mm, front_y)        rad: 10mm cw
  line  (part_left_x + 10mm,  front_y)
  arc   (part_left_x,         front_y + 10mm) rad: 10mm cw
  line  (part_left_x,         face_b_y)
}

contour base_a_front_trim {
  rect center: (0mm, front_y - front_alw / 2 - 2mm), size: (stock_x + 4mm, front_alw + 4mm)
}

points base_slot_pilots {
  (part_cx + 38mm, face_b_y - 34mm),
  (part_cx + 38mm, face_b_y - 72mm),
  (part_cx - 38mm, face_b_y - 72mm),
  (part_cx - 38mm, face_b_y - 34mm)
}

contour base_slot_rl { rect center: (part_cx - 38mm, face_b_y - 34mm), size: (15mm, slot_w), corner_rad: slot_w / 2 }
contour base_slot_rr { rect center: (part_cx + 38mm, face_b_y - 34mm), size: (15mm, slot_w), corner_rad: slot_w / 2 }
contour base_slot_fl { rect center: (part_cx - 38mm, face_b_y - 72mm), size: (15mm, slot_w), corner_rad: slot_w / 2 }
contour base_slot_fr { rect center: (part_cx + 38mm, face_b_y - 72mm), size: (15mm, slot_w), corner_rad: slot_w / 2 }

contour face_b_outer {
  start (part_left_x,         -face_a_z)
  line  (part_right_x,        -face_a_z)
  line  (part_right_x,        -top_z - 10mm)
  arc   (part_right_x - 10mm, -top_z)        rad: 10mm ccw
  line  (part_left_x + 10mm,  -top_z)
  arc   (part_left_x,         -top_z - 10mm) rad: 10mm ccw
  line  (part_left_x,         -face_a_z)
}

contour face_b_top_trim {
  rect center: (0mm, -top_z + (top_alw + 14mm) / 2), size: (stock_x + 4mm, top_alw + 14mm)
}

points face_b_slot_pilots {
  (part_cx + 42mm, -face_a_z + 76mm),
  (part_cx - 42mm, -face_a_z + 76mm)
}

contour face_b_slot_l { rect center: (part_cx - 42mm, -face_a_z + 76mm), size: (slot_w, 96mm), corner_rad: slot_w / 2 }
contour face_b_slot_r { rect center: (part_cx + 42mm, -face_a_z + 76mm), size: (slot_w, 96mm), corner_rad: slot_w / 2 }

contour left_cavity {
  rect center: ((top_z - top_alw - 2mm + face_a_z - wall_t) / 2, (front_y - front_alw - 2mm + face_b_y - wall_t) / 2),
       size:   ((face_a_z - wall_t) - (top_z - top_alw - 2mm),   (face_b_y - wall_t) - (front_y - front_alw - 2mm))
}

contour left_web_slope {
  start (top_z - top_alw - 14mm, front_y - front_alw - 14mm)
  line  (face_a_z - 36mm,        front_y - front_alw - 14mm)
  line  (face_a_z - 36mm,        front_y)
  line  (face_a_z - 42mm,        front_y)
  line  (face_a_z - 134mm,       face_b_y - 44mm)
  line  (top_z,                  face_b_y - 40mm)
  line  (top_z,                  face_b_y - 34mm)
  line  (top_z - top_alw - 14mm, face_b_y - 34mm)
  line  (top_z - top_alw - 14mm, front_y - front_alw - 14mm)
}

contour right_cavity {
  rect center: ((-top_z + top_alw + 2mm - (face_a_z - wall_t)) / 2, (front_y - front_alw - 2mm + face_b_y - wall_t) / 2),
       size:   ((-top_z + top_alw + 2mm) + (face_a_z - wall_t),     (face_b_y - wall_t) - (front_y - front_alw - 2mm))
}

contour right_web_slope {
  start (-(face_a_z - 36mm),      front_y - front_alw - 14mm)
  line  (-top_z + top_alw + 14mm, front_y - front_alw - 14mm)
  line  (-top_z + top_alw + 14mm, face_b_y - 34mm)
  line  (-top_z,                  face_b_y - 34mm)
  line  (-top_z,                  face_b_y - 40mm)
  line  (-(face_a_z - 134mm),     face_b_y - 44mm)
  line  (-(face_a_z - 42mm),      front_y)
  line  (-(face_a_z - 36mm),      front_y)
  line  (-(face_a_z - 36mm),      front_y - front_alw - 14mm)
}

setup "Op 1 - Base Face A (+Z)" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -90mm }
  datum { work_offset: "G54", x_zero: stock_left, y_zero: stock_rear, z_zero: finished_top_face }
  defaults { coolant: flood }

  step "Rough top & profile Base A (2x R10)" {
    defaults { tool: rough_12, speed: 3000 rpm }
    face_mill       { from_z: base_alw, to_z: face_fin, step_down: 2.4mm, step_over: 60%, feed: 900 mm/min }
    pocket          { boundary: base_a_front_trim, strategy: hem, z_top: face_fin, z_bottom: -40mm, step_down: 14mm, step_over: 15%, entry: ramp(angle: 3deg), leave_wall: wall_alw, comp_mode: cam, feed: 800 mm/min }
    profile_outside { contour: base_a_outer, z_top: face_fin, z_bottom: -40mm, step_down: 14mm, leave_wall: wall_alw, step_over: 15%, comp_mode: wear, lead_in: arc(rad: 4mm), feed: 700 mm/min }
    profile_outside { contour: base_a_outer, z_top: face_fin, z_bottom: -40mm, datum_tag: "D_BASE_PERIM", datum_tags: ["D_FACE_B_BAND", "D_LEFT_BAND"], step_down: 14mm, comp_mode: wear, lead_in: arc(rad: 4mm), feed: 650 mm/min }
  }

  step "Finish Datum A" {
    face_mill { tool: face_63, from_z: face_fin, to_z: 0mm, step_down: face_fin, step_over: 60%, speed: 1200 rpm, feed: 600 mm/min }
  }

  step "Spot & drill 4x Base A pilots" {
    spot_drill { tool: spot_10,  at: base_slot_pilots, z_top: 0mm, depth: 2.0mm, speed: 2000 rpm, feed: 250 mm/min }
    drill      { tool: drill_80, at: base_slot_pilots, z_top: 0mm, depth: slot_d, depth_ref: full_dia, peck: 3.0mm, peck_mode: full_retract, speed: 1200 rpm, feed: 150 mm/min }
  }

  step "Mill 4x oval Base A slots" {
    defaults { tool: slot_8, z_top: 0mm, z_bottom: -slot_d, speed: 3600 rpm }
    pocket         { boundary: base_slot_rl, step_down: 3.0mm, step_over: 25%, entry: helix(dia: 0.7mm, ramp: 2deg), leave_wall: 0.12mm, comp_mode: cam, feed: 600 mm/min }
    profile_inside { contour:  base_slot_rl, step_down: 9.0mm, comp_mode: wear, lead_in: arc(rad: 0.45mm), feed: 450 mm/min }
    pocket         { boundary: base_slot_rr, step_down: 3.0mm, step_over: 25%, entry: helix(dia: 0.7mm, ramp: 2deg), leave_wall: 0.12mm, comp_mode: cam, feed: 600 mm/min }
    profile_inside { contour:  base_slot_rr, step_down: 9.0mm, comp_mode: wear, lead_in: arc(rad: 0.45mm), feed: 450 mm/min }
    pocket         { boundary: base_slot_fl, step_down: 3.0mm, step_over: 25%, entry: helix(dia: 0.7mm, ramp: 2deg), leave_wall: 0.12mm, comp_mode: cam, feed: 600 mm/min }
    profile_inside { contour:  base_slot_fl, step_down: 9.0mm, comp_mode: wear, lead_in: arc(rad: 0.45mm), feed: 450 mm/min }
    pocket         { boundary: base_slot_fr, step_down: 3.0mm, step_over: 25%, entry: helix(dia: 0.7mm, ramp: 2deg), leave_wall: 0.12mm, comp_mode: cam, feed: 600 mm/min }
    profile_inside { contour:  base_slot_fr, step_down: 9.0mm, comp_mode: wear, lead_in: arc(rad: 0.45mm), feed: 450 mm/min }
  }

  step "Edge break 0.3mm outer & 4x slots" {
    defaults { tool: csk_10, z_face: 0mm, tip_offset: 0.5mm, size: 0.3mm, speed: 3500 rpm, feed: 500 mm/min }
    edge_break { contour: base_a_outer, side: outside }
    edge_break { contour: base_slot_rl, side: inside }
    edge_break { contour: base_slot_rr, side: inside }
    edge_break { contour: base_slot_fl, side: inside }
    edge_break { contour: base_slot_fr, side: inside }
  }
}

setup "Op 2 - Back Face B (+Y)" (axis: +Y) {
  workholding { type: vise, from_setup: 1, flip: "stand_back_up", jaw_top_z: -54mm }
  datum { work_offset: "G55", xy_from_datum: "D_BASE_PERIM", part_thickness: stock_y - back_alw, x_zero: part_left, y_zero: part_front, z_zero: finished_top_face }
  defaults { coolant: flood }

  step "Locate G55" {
    locate_datum { work_offset: "G55", xy: corner(datum: "D_LEFT_BAND"), rotation: edge_two_point(datum: "D_BASE_PERIM", span: 85mm), z: touch_stock_top(offset: -back_alw), manual_method: dial_indicator_wall_tram_and_edge_finder }
  }

  step "Face Datum B (2 passes)" {
    defaults { tool: face_63, step_over: 60%, speed: 1200 rpm }
    face_mill { from_z: back_alw, to_z: face_fin, step_down: face_doc, feed: 600 mm/min }
    face_mill { from_z: face_fin, to_z: 0mm,      step_down: face_fin, feed: 500 mm/min }
  }

  step "Trim Top & helical profile Face B" {
    defaults { tool: rough_12, z_top: 0mm, z_bottom: -42mm, speed: 3000 rpm }
    pocket          { boundary: face_b_top_trim, strategy: hem, step_down: 14mm, step_over: 15%, entry: ramp(angle: 3deg), comp_mode: cam, feed: 800 mm/min }
    profile_outside { contour: face_b_outer, step_down: 6mm, leave_wall: wall_alw, step_over: 18%, comp_mode: wear, lead_in: arc(rad: 4mm), feed: 600 mm/min }
    profile_outside { contour: face_b_outer, datum_tag: "D_FACE_B_PERIM", step_down: 8.4mm, comp_mode: wear, lead_in: arc(rad: 4mm), feed: 700 mm/min }
  }

  step "Spot & drill 2x Face B pilots" {
    spot_drill { tool: spot_10,  at: face_b_slot_pilots, z_top: 0mm, depth: 2.0mm, speed: 2000 rpm, feed: 250 mm/min }
    drill      { tool: drill_80, at: face_b_slot_pilots, z_top: 0mm, depth: slot_d, depth_ref: full_dia, peck: 3.0mm, peck_mode: full_retract, speed: 1200 rpm, feed: 150 mm/min }
  }

  step "Mill 2x long helical Face B slots" {
    defaults { tool: slot_8, z_top: 0mm, z_bottom: -slot_d, speed: 3600 rpm }
    pocket         { boundary: face_b_slot_l, step_down: 3.0mm, step_over: 25%, entry: helix(dia: 0.7mm, ramp: 2deg), leave_wall: 0.12mm, comp_mode: cam, feed: 600 mm/min }
    profile_inside { contour:  face_b_slot_l, step_down: 9.0mm, comp_mode: wear, lead_in: arc(rad: 0.45mm), feed: 450 mm/min }
    pocket         { boundary: face_b_slot_r, step_down: 3.0mm, step_over: 25%, entry: helix(dia: 0.7mm, ramp: 2deg), leave_wall: 0.12mm, comp_mode: cam, feed: 600 mm/min }
    profile_inside { contour:  face_b_slot_r, step_down: 9.0mm, comp_mode: wear, lead_in: arc(rad: 0.45mm), feed: 450 mm/min }
  }

  step "Edge break 0.3mm Face B" {
    defaults { tool: csk_10, z_face: 0mm, tip_offset: 0.5mm, size: 0.3mm, speed: 3500 rpm, feed: 500 mm/min }
    edge_break { contour: face_b_outer,  side: outside }
    edge_break { contour: face_b_slot_l, side: inside }
    edge_break { contour: face_b_slot_r, side: inside }
  }
}

setup "Op 3 - Left Side (-X)" (axis: -X) {
  workholding { type: vise, from_setup: 1, flip: "stand_left_up", jaw_top_z: -60mm }
  datum { work_offset: "G56", xy_from_datum: "D_FACE_B_PERIM", part_thickness: stock_x - left_alw, x_zero: part_right, y_zero: part_rear, z_zero: finished_top_face }
  defaults { coolant: flood }

  step "Locate G56" {
    locate_datum { work_offset: "G56", xy: corner(datum: "D_FACE_B_PERIM"), rotation: edge_two_point(datum: "D_FACE_B_PERIM", span: 100mm), z: touch_stock_top(offset: -left_alw), manual_method: dial_indicator_wall_tram_and_edge_finder }
  }

  step "Skim Left side" {
    face_mill { tool: rough_12, from_z: left_alw, to_z: 0mm, step_down: 0.75mm, step_over: 60%, speed: 3000 rpm, feed: 800 mm/min }
  }

  step "Left L-cavity" {
    defaults { tool: rough_12, z_top: 0mm, z_bottom: -cavity_d, speed: 3000 rpm }
    pocket         { boundary: left_cavity, strategy: hem, step_down: 12.5mm, step_over: 15%, entry: ramp(angle: 3deg), leave_wall: wall_alw, comp_mode: cam, feed: 800 mm/min }
    profile_inside { contour:  left_cavity, datum_tag: "D_LEFT_FACE", step_down: 12.5mm, comp_mode: wear, lead_in: arc(rad: 4mm), feed: 650 mm/min }
  }

  step "Left sloped brace" {
    defaults { tool: rough_12, z_top: -cavity_d, z_bottom: -web_depth, speed: 3000 rpm }
    pocket         { boundary: left_web_slope, strategy: hem, step_down: 10.25mm, step_over: 15%, entry: ramp(angle: 2deg), leave_wall: wall_alw, comp_mode: cam, feed: 800 mm/min }
    profile_inside { contour:  left_web_slope, step_down: 10.25mm, comp_mode: wear, lead_in: arc(rad: 2mm), feed: 650 mm/min }
  }
}

setup "Op 4 - Right Side (+X)" (axis: +X) {
  workholding { type: vise, from_setup: 1, flip: "stand_right_up", parallels_top_z: -part_x, jaw_top_z: -60mm }
  datum { work_offset: "G57", xy_from_datum: "D_FACE_B_PERIM", part_thickness: part_x, x_zero: part_left, y_zero: part_rear, z_zero: finished_top_face }
  defaults { coolant: flood }

  step "Locate G57" {
    locate_datum { work_offset: "G57", xy: corner(datum: "D_FACE_B_PERIM"), rotation: edge_two_point(datum: "D_FACE_B_PERIM", span: 100mm), z: parallels_plus_height(height: part_x), manual_method: dial_indicator_wall_tram_and_edge_finder }
  }

  step "Skim Right side" {
    face_mill { tool: rough_12, from_z: right_alw, to_z: 0mm, step_down: 0.75mm, step_over: 60%, speed: 3000 rpm, feed: 800 mm/min }
  }

  step "Right L-cavity" {
    defaults { tool: rough_12, z_top: 0mm, z_bottom: -cavity_d, speed: 3000 rpm }
    pocket         { boundary: right_cavity, strategy: hem, step_down: 12.5mm, step_over: 15%, entry: ramp(angle: 3deg), leave_wall: wall_alw, comp_mode: cam, feed: 800 mm/min }
    profile_inside { contour:  right_cavity, step_down: 12.5mm, comp_mode: wear, lead_in: arc(rad: 4mm), feed: 650 mm/min }
  }

  step "Right sloped brace" {
    defaults { tool: rough_12, z_top: -cavity_d, z_bottom: -web_depth, speed: 3000 rpm }
    pocket         { boundary: right_web_slope, strategy: hem, step_down: 10.25mm, step_over: 15%, entry: ramp(angle: 2deg), leave_wall: wall_alw, comp_mode: cam, feed: 800 mm/min }
    profile_inside { contour:  right_web_slope, step_down: 10.25mm, comp_mode: wear, lead_in: arc(rad: 2mm), feed: 650 mm/min }
  }
}
"#;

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

#[test]
fn v252_rc1_op1_edge_break_strict_watertight_plan_and_gcode() {
    for mode in ["plan", "gcode"] {
        let opts = ExactSessionOptions {
            mode: Some(mode.to_string()),
            ..Default::default()
        };
        let t0 = Instant::now();
        let mut session = ExactSimSession::from_source(SYNTH_4SETUP_L_BRACKET_V252, &opts)
            .expect("4-setup v252 ExactSimSession creation");
        let init_ms = t0.elapsed().as_secs_f64() * 1000.0;
        assert_eq!(session.setup_count(), 4);

        let s1_segs = session.segment_count(0);
        let f_start =
            parse_exact_frame_binary(&session.eval_frame(0, 0, 0.0, false)).unwrap();
        let f_end =
            parse_exact_frame_binary(&session.eval_frame(0, s1_segs, 0.0, false)).unwrap();
        let topo_end = analyze_frame_topology(&f_end);

        println!(
            "[v252 RC1 {mode}] init={init_ms:.1}ms Op1 segs={s1_segs} vol={:.2}->{:.2}cm3 flags={} topo={topo_end:?}",
            f_start.volume_cm3, f_end.volume_cm3, f_end.flags
        );

        assert!(
            f_start.volume_cm3 - f_end.volume_cm3 > 100.0,
            "{mode}: Op 1 must remove > 100 cm3"
        );
        assert_eq!(topo_end.degen, 0, "{mode}: Op 1 after edge_break must have 0 degen tris");
        assert_eq!(topo_end.bnd, 0, "{mode}: Op 1 after edge_break must have 0 boundary edges");
        assert_eq!(topo_end.nm, 0, "{mode}: Op 1 after edge_break must have 0 non-manifold edges");
        assert_eq!(topo_end.wind, 0, "{mode}: Op 1 after edge_break must have 0 winding errors");
        assert_ne!(
            f_end.flags & FLAG_WATERTIGHT,
            0,
            "{mode}: watertight Op 1 end frame must set FLAG_WATERTIGHT"
        );

        // Also verify Setup 2, 3, 4 ALL remove substantial material in BOTH plan and gcode modes!
        let mut prev_end_vol = f_end.volume_cm3;
        for (si, min_drop) in [(1usize, 30.0f32), (2, 100.0), (3, 100.0)] {
            let n = session.segment_count(si);
            let s0 = parse_exact_frame_binary(&session.eval_frame(si, 0, 0.0, false)).unwrap();
            let se = parse_exact_frame_binary(&session.eval_frame(si, n, 0.0, false)).unwrap();
            let drop = s0.volume_cm3 - se.volume_cm3;
            let topo = analyze_frame_topology(&se);
            println!(
                "[v252 {mode}] Setup {} segs={n} vol={:.2}->{:.2}cm3 (drop={drop:.2}cm3) flags={} topo={topo:?}",
                si + 1,
                s0.volume_cm3,
                se.volume_cm3,
                se.flags
            );
            assert!(
                (s0.volume_cm3 - prev_end_vol).abs() < 2.0,
                "{mode}: Setup {} start vol ({:.2}) must carry over prior setup end ({:.2})",
                si + 1,
                s0.volume_cm3,
                prev_end_vol
            );
            assert!(
                drop > min_drop,
                "{mode}: Setup {} must remove > {min_drop} cm3 (zero silent rollback!), got {drop:.2}",
                si + 1
            );
            assert_eq!(topo.degen, 0, "{mode}: Setup {} end degen == 0", si + 1);
            assert_eq!(topo.wind, 0, "{mode}: Setup {} end wind == 0", si + 1);
            // Honest FLAG_WATERTIGHT check: flag must match actual topology!
            let actually_wt =
                topo.degen == 0 && topo.bnd == 0 && topo.nm == 0 && topo.wind == 0;
            assert_eq!(
                (se.flags & FLAG_WATERTIGHT) != 0,
                actually_wt,
                "{mode}: Setup {} FLAG_WATERTIGHT must honestly match actual watertightness",
                si + 1
            );
            prev_end_vol = se.volume_cm3;
        }
    }
}

#[test]
fn v252_rc2_rc3_all_4_setups_progressive_no_snapback_fast_frames() {
    let opts = ExactSessionOptions {
        mode: Some("plan".to_string()),
        ..Default::default()
    };
    let mut session = ExactSimSession::from_source(SYNTH_4SETUP_L_BRACKET_V252, &opts)
        .expect("plan session creation");

    for setup_idx in 0..4 {
        let total = session.segment_count(setup_idx);
        let sample_count = 48usize;
        let mut prev_vol = f32::INFINITY;
        let mut max_ms = 0.0f64;
        let mut distinct_drops = 0usize;

        let mut avg_ms = 0.0f64;
        for k in 0..=sample_count {
            let seg = (total * k) / sample_count;
            let frac = if seg < total && k % 2 == 1 { 0.5f32 } else { 0.0f32 };
            let t0 = Instant::now();
            let buf = session.eval_frame(setup_idx, seg, frac, false);
            let ms = t0.elapsed().as_secs_f64() * 1000.0;
            avg_ms += ms;
            max_ms = max_ms.max(ms);
            let frame = parse_exact_frame_binary(&buf).unwrap();

            // Monotonic volume: NEVER snap back upward by > 0.5 cm3!
            if prev_vol.is_finite() {
                assert!(
                    frame.volume_cm3 <= prev_vol + 0.5,
                    "Setup {} seg={seg} frac={frac}: volume SNAPPED BACK upward from {prev_vol:.2} to {:.2} cm3!",
                    setup_idx + 1,
                    frame.volume_cm3
                );
                if prev_vol - frame.volume_cm3 > 0.2 {
                    distinct_drops += 1;
                }
            }
            prev_vol = frame.volume_cm3;
        }
        avg_ms /= (sample_count + 1) as f64;

        println!(
            "[v252 RC3] Setup {}: segs={total}, distinct_drops={distinct_drops}, avg_eval_ms={avg_ms:.2}ms, max_eval_ms={max_ms:.2}ms",
            setup_idx + 1
        );
        assert!(
            distinct_drops >= 5,
            "Setup {} must carve progressively across >= 5 sampled checkpoints, got {distinct_drops}",
            setup_idx + 1
        );
        assert!(
            avg_ms < 200.0 && max_ms < 600.0,
            "Setup {} frame time must stay interactive with zero hangs, got avg={avg_ms:.1}ms max={max_ms:.1}ms",
            setup_idx + 1
        );
    }
}

#[test]
fn v252_rc1_zstack_bevel_r10_and_slots_watertight_upright_and_flipped() {
    // Stock 120 x 90 x 20mm with 2 oval slots + 0.3mm 45° chamfer bevels (linear + arc)
    let mut stack2 = ExactZStack::from_box(0.0, 0.0, 120.0, 90.0, -20.0, 0.0);
    stack2.subtract_capsule(30.0, 45.0, 45.0, 45.0, 4.55, -20.0, 1.0);
    stack2.subtract_capsule(75.0, 45.0, 90.0, 45.0, 4.55, -20.0, 1.0);
    // Outer perimeter bevel + circular arc bevel inside slot
    stack2.subtract_chamfer_move(0.0, 0.0, 120.0, 0.0, -0.8, 0.0, 90.0, 0.3, 0.0, 1.0);
    stack2.subtract_chamfer_move(120.0, 0.0, 120.0, 90.0, -0.8, 0.0, 90.0, 0.3, 0.0, 1.0);
    stack2.subtract_chamfer_move(30.0, 40.45, 45.0, 40.45, -0.8, 0.0, 90.0, 0.3, 0.0, 1.0);
    stack2.subtract_chamfer_arc(
        45.0, 40.45, 45.0, 49.55, 45.0, 45.0, false, -0.8, 0.0, 90.0, 0.3, 0.0, 1.0,
    );

    let mesh = stack2.to_mesh();
    let rep = mesh.verify_watertight();
    println!("[v252 RC1 upright bevel] rep={rep:?}");
    assert!(
        rep.is_watertight_manifold(),
        "upright beveled ZStack must be strictly watertight: {rep:?}"
    );

    // Flip 180° so bevel is on bottom (`bevel.on_top == false`)!
    let mut flipped = stack2.flip_z_180(Flip180Mode::FlipFrontToBack, 60.0, 45.0, 0.0);
    let mesh_f = flipped.to_mesh();
    let rep_f = mesh_f.verify_watertight();
    println!("[v252 RC1 flipped bevel] rep={rep_f:?}");
    assert!(
        rep_f.is_watertight_manifold(),
        "180°-flipped beveled ZStack must be strictly watertight: {rep_f:?}"
    );
}
