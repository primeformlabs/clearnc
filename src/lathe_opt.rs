//! Lathe toolpath optimization helpers:
//!
//! 1. **Wide Groove Plunge-and-Turn Roughing + Continuous Wall-and-Floor Finish Pass (`groove`):**
//!    When an OD or ID groove has `width > tool_width * 1.35`, replaces repeated full-depth
//!    vertical plunge-and-retract stations with:
//!    - Staged zig-zag plunge-then-turn roughing layers leaving uniform wall & floor finish stock
//!      (eliminating repeated full retracts while respecting `peck` and insert lateral DOC limits).
//!    - A single continuous wall-and-floor finishing pass: clean Wall 1 (preserving optional
//!      `edge_chamfer`), one unbroken full-floor sweep across the entire groove width (zero floor
//!      witness ridges), clean relief retract, and Wall 2 down to the floor corner.
//!
//! 2. **Profile-Following Roughing Cleanup Pass (`turn_rough`, `bore_rough`):**
//!    Appends a CNC `G71`-style final profile-following cleanup pass after cylindrical box
//!    roughing whenever the profile contains tapers, chamfers, or fillets/arcs (or when
//!    explicitly enabled via `cleanup_pass: true`), leaving uniform `leave_dia` / `leave_z`
//!    stock for finishing while respecting insert-wedge clearances (`CNC-L15`), chuck jaw
//!    keep-out, and Lean 4 `SafetyGate.lean` rapid-safety invariants.

use std::f64::consts::TAU;

use serde_json::Value;

use crate::expander::EvaluatedProfile;
use crate::lathe_path::{self, Seg, P};
use crate::motion::Move;
use crate::turning_geom::{
    check_insert_wedge_gouge_at_pose, HeadstockSide, TurningHand, TurningToolEnvelope,
};

/// Minimum groove-width / tool-width ratio above which wide plunge-and-turn grooving activates.
/// Narrow grooves (`width <= tool_width * 1.35`) remain byte-identical to single/two-plunge behavior.
pub const WIDE_GROOVE_RATIO: f64 = 1.35;

/// Returns `true` when `width_mm` qualifies for wide plunge-and-turn grooving.
pub fn is_wide_groove(width_mm: f64, tool_width_mm: f64) -> bool {
    tool_width_mm > 1e-6 && width_mm > tool_width_mm * WIDE_GROOVE_RATIO
}

/// Parameters for generating an optimized wide OD or ID groove toolpath.
#[derive(Debug, Clone)]
pub struct WideGrooveParams {
    pub z_start: f64,
    pub width: f64,
    pub tool_width: f64,
    pub to_dia: f64,
    pub local_surface_dia: f64,
    pub clearance_dia: f64,
    pub safe_dia: f64,
    pub front_clr_z: f64,
    pub peck: f64,
    pub edge_chamfer: f64,
    pub blade_z_shift: f64,
    pub feed: f64,
    pub feed_mode: String,
    pub jaw_face_z: Option<f64>,
    pub jaw_margin: f64,
    /// For ID grooves: deepest safe axial Z inside the existing cleared bore (if known).
    pub bore_min_z: Option<f64>,
}

fn r3(v: f64) -> f64 {
    (v * 1000.0).round() / 1000.0
}

/// Emit optimized wide OD groove moves (staged plunge-then-turn roughing + continuous
/// Wall 1 -> unbroken Floor -> Wall 2 finishing pass).
///
/// Returns `true` if moves were emitted, or `false` if the groove is degenerate and the caller
/// should fall back to standard narrow grooving.
pub fn emit_wide_od_groove_moves(
    p: &WideGrooveParams,
    base: &Move,
    blade_meta: &Value,
    moves: &mut Vec<Move>,
) -> bool {
    let radial_depth = (p.local_surface_dia - p.to_dia) * 0.5;
    let axial_span = p.width - p.tool_width;
    // Blade rigidity guardrail: never side-turn slender parting/grooving blades (< 2.5mm wide)
    // or deep narrow grooves (depth / tool_width > 3.0) — fall back safely to radial peck plunging.
    if radial_depth <= 1e-3
        || axial_span <= 1e-3
        || p.tool_width < 2.5 - 1e-6
        || radial_depth > p.tool_width * 3.0 + 1e-6
    {
        return false;
    }

    // Uniform radial floor (<= 0.15mm) and axial wall (<= 0.10mm) finishing allowances.
    let fin_rad = (radial_depth * 0.20).min(0.15);
    let fin_z = (axial_span * 0.15).min(0.10);
    let rough_floor_dia = p.to_dia + 2.0 * fin_rad;

    let z_w1_phys = p.z_start;
    let z_w2_phys = p.z_start - axial_span;
    let z_rf_phys = z_w1_phys - fin_z;
    let z_rr_phys = z_w2_phys + fin_z;

    let z_w1_prog = z_w1_phys + p.blade_z_shift;
    let z_w2_prog = z_w2_phys + p.blade_z_shift;
    let z_rf_prog = z_rf_phys + p.blade_z_shift;
    let z_rr_prog = z_rr_phys + p.blade_z_shift;

    // Conservative radial DOC & feed for lateral groove-turning passes (<= 35% of insert width,
    // capped at 1.0mm and <= peck; never overspeed sideways beyond programmed groove feed).
    let ap_turn = (p.tool_width * 0.35).clamp(0.3, 1.0).min(p.peck.max(0.2));
    let turn_feed = r3(p.feed);

    // ---- Phase 1: Staged Zig-Zag Plunge-Then-Turn Roughing ----
    // Safe axis-separated approach above raw stock OD to front rough station.
    moves.push(Move {
        kind: "rapid".into(),
        dia: Some(p.safe_dia),
        z: None,
        meta: blade_meta.clone(),
        ..base.clone()
    });
    moves.push(Move {
        kind: "rapid".into(),
        dia: None,
        z: Some(z_rf_prog),
        meta: blade_meta.clone(),
        ..base.clone()
    });
    moves.push(Move {
        kind: "rapid".into(),
        dia: Some(p.clearance_dia),
        z: Some(z_rf_prog),
        meta: blade_meta.clone(),
        ..base.clone()
    });

    let mut cur_d = p.local_surface_dia;
    let mut layer_idx = 0usize;
    let mut cur_z_prog = z_rf_prog;
    while cur_d > rough_floor_dia + 1e-6 && layer_idx < 200 {
        let next_d = (cur_d - 2.0 * ap_turn).max(rough_floor_dia);
        let target_z_prog = if layer_idx % 2 == 0 { z_rr_prog } else { z_rf_prog };
        // Plunge one safe radial increment at current end of rough cavity.
        moves.push(Move {
            kind: "linear".into(),
            dia: Some(next_d),
            z: Some(cur_z_prog),
            feed: Some(p.feed),
            feed_mode: Some(p.feed_mode.clone()),
            meta: blade_meta.clone(),
            ..base.clone()
        });
        // Widen axially in one smooth controlled turning sweep across rough cavity.
        if (target_z_prog - cur_z_prog).abs() > 1e-5 {
            moves.push(Move {
                kind: "linear".into(),
                dia: Some(next_d),
                z: Some(target_z_prog),
                feed: Some(turn_feed),
                feed_mode: Some(p.feed_mode.clone()),
                meta: blade_meta.clone(),
                ..base.clone()
            });
            cur_z_prog = target_z_prog;
        }
        cur_d = next_d;
        layer_idx += 1;
    }

    // Single clean radial retract out of rough cavity (purely radial at constant Z).
    moves.push(Move {
        kind: "rapid".into(),
        dia: Some(p.safe_dia),
        z: Some(cur_z_prog),
        meta: blade_meta.clone(),
        ..base.clone()
    });

    // ---- Phase 2: Continuous Wall 1 + Unbroken Full Floor Finish Pass ----
    let ec = p.edge_chamfer.min(radial_depth.max(0.0));
    if ec > 1e-4 {
        let z_ch1 = z_w1_prog + ec;
        moves.push(Move {
            kind: "rapid".into(),
            dia: Some(p.safe_dia),
            z: Some(z_ch1),
            meta: blade_meta.clone(),
            ..base.clone()
        });
        moves.push(Move {
            kind: "rapid".into(),
            dia: Some(p.clearance_dia),
            z: Some(z_ch1),
            meta: blade_meta.clone(),
            ..base.clone()
        });
        moves.push(Move {
            kind: "linear".into(),
            dia: Some(p.local_surface_dia),
            z: Some(z_ch1),
            feed: Some(p.feed),
            feed_mode: Some(p.feed_mode.clone()),
            meta: blade_meta.clone(),
            ..base.clone()
        });
        moves.push(Move {
            kind: "linear".into(),
            dia: Some(p.local_surface_dia - 2.0 * ec),
            z: Some(z_w1_prog),
            feed: Some(p.feed),
            feed_mode: Some(p.feed_mode.clone()),
            meta: blade_meta.clone(),
            ..base.clone()
        });
    } else {
        moves.push(Move {
            kind: "rapid".into(),
            dia: Some(p.safe_dia),
            z: Some(z_w1_prog),
            meta: blade_meta.clone(),
            ..base.clone()
        });
        moves.push(Move {
            kind: "rapid".into(),
            dia: Some(p.clearance_dia),
            z: Some(z_w1_prog),
            meta: blade_meta.clone(),
            ..base.clone()
        });
    }
    // Feed cleanly down Wall 1 to final groove root diameter.
    moves.push(Move {
        kind: "linear".into(),
        dia: Some(p.to_dia),
        z: Some(z_w1_prog),
        feed: Some(p.feed),
        feed_mode: Some(p.feed_mode.clone()),
        meta: blade_meta.clone(),
        ..base.clone()
    });
    // Single unbroken floor finishing sweep from Wall 1 all the way to Wall 2 corner.
    moves.push(Move {
        kind: "linear".into(),
        dia: Some(p.to_dia),
        z: Some(z_w2_prog),
        feed: Some(p.feed),
        feed_mode: Some(p.feed_mode.clone()),
        meta: blade_meta.clone(),
        ..base.clone()
    });
    // Relief pull-off away from Wall 2 rough stock, then purely radial retract to safe_dia.
    let pull_d = (p.to_dia + 1.0).min(p.clearance_dia);
    let pull_z = (z_w2_prog + fin_z + 0.2).min(z_w1_prog);
    moves.push(Move {
        kind: "linear".into(),
        dia: Some(pull_d),
        z: Some(pull_z),
        feed: Some(p.feed),
        feed_mode: Some(p.feed_mode.clone()),
        meta: blade_meta.clone(),
        ..base.clone()
    });
    moves.push(Move {
        kind: "rapid".into(),
        dia: Some(p.safe_dia),
        z: Some(pull_z),
        meta: blade_meta.clone(),
        ..base.clone()
    });

    // ---- Phase 3: Finish Wall 2 Down to Floor Corner ----
    let rear_chamfer_safe = ec > 1e-4
        && p.jaw_face_z
            .is_none_or(|jfz| (z_w2_phys - p.tool_width - ec) > jfz + p.jaw_margin + 0.2);
    if rear_chamfer_safe {
        let z_ch2 = z_w2_prog - ec;
        moves.push(Move {
            kind: "rapid".into(),
            dia: Some(p.safe_dia),
            z: Some(z_ch2),
            meta: blade_meta.clone(),
            ..base.clone()
        });
        moves.push(Move {
            kind: "rapid".into(),
            dia: Some(p.clearance_dia),
            z: Some(z_ch2),
            meta: blade_meta.clone(),
            ..base.clone()
        });
        moves.push(Move {
            kind: "linear".into(),
            dia: Some(p.local_surface_dia),
            z: Some(z_ch2),
            feed: Some(p.feed),
            feed_mode: Some(p.feed_mode.clone()),
            meta: blade_meta.clone(),
            ..base.clone()
        });
        moves.push(Move {
            kind: "linear".into(),
            dia: Some(p.local_surface_dia - 2.0 * ec),
            z: Some(z_w2_prog),
            feed: Some(p.feed),
            feed_mode: Some(p.feed_mode.clone()),
            meta: blade_meta.clone(),
            ..base.clone()
        });
    } else {
        moves.push(Move {
            kind: "rapid".into(),
            dia: Some(p.safe_dia),
            z: Some(z_w2_prog),
            meta: blade_meta.clone(),
            ..base.clone()
        });
        moves.push(Move {
            kind: "rapid".into(),
            dia: Some(p.clearance_dia),
            z: Some(z_w2_prog),
            meta: blade_meta.clone(),
            ..base.clone()
        });
    }
    // Feed cleanly down Wall 2 to the finished floor corner.
    moves.push(Move {
        kind: "linear".into(),
        dia: Some(p.to_dia),
        z: Some(z_w2_prog),
        feed: Some(p.feed),
        feed_mode: Some(p.feed_mode.clone()),
        meta: blade_meta.clone(),
        ..base.clone()
    });
    // Short floor blend wipe + relief lift + radial retract to safe_dia.
    let blend_z = (z_w2_prog + 0.3).min(z_w1_prog);
    moves.push(Move {
        kind: "linear".into(),
        dia: Some(p.to_dia),
        z: Some(blend_z),
        feed: Some(p.feed),
        feed_mode: Some(p.feed_mode.clone()),
        meta: blade_meta.clone(),
        ..base.clone()
    });
    let exit_z = (z_w2_prog + 0.5).min(z_w1_prog);
    moves.push(Move {
        kind: "linear".into(),
        dia: Some(pull_d),
        z: Some(exit_z),
        feed: Some(p.feed),
        feed_mode: Some(p.feed_mode.clone()),
        meta: blade_meta.clone(),
        ..base.clone()
    });
    moves.push(Move {
        kind: "rapid".into(),
        dia: Some(p.safe_dia),
        z: Some(exit_z),
        meta: blade_meta.clone(),
        ..base.clone()
    });
    true
}

/// Emit optimized wide ID groove moves (staged plunge-then-turn roughing + continuous
/// Wall 1 -> unbroken Floor -> Wall 2 finishing pass) inside a cleared bore.
///
/// Every axial rapid stays strictly at `safe_dia` inside the cleared bore so Lean 4
/// `SafetyGate.lean` (`in_cleared_bore`) and `CNC-SIM01` pass cleanly.
pub fn emit_wide_id_groove_moves(
    p: &WideGrooveParams,
    base: &Move,
    blade_meta: &Value,
    moves: &mut Vec<Move>,
) -> bool {
    let radial_depth = (p.to_dia - p.local_surface_dia) * 0.5;
    let axial_span = p.width - p.tool_width;
    // Blade rigidity guardrail for ID grooving bars: avoid side-turning slender blades (< 2.5mm)
    // or deep narrow grooves (depth / tool_width > 3.0).
    if radial_depth <= 1e-3
        || axial_span <= 1e-3
        || p.tool_width < 2.5 - 1e-6
        || radial_depth > p.tool_width * 3.0 + 1e-6
    {
        return false;
    }

    let fin_rad = (radial_depth * 0.20).min(0.15);
    let fin_z = (axial_span * 0.15).min(0.10);
    let rough_floor_dia = p.to_dia - 2.0 * fin_rad;

    let z_w1_phys = p.z_start;
    let z_w2_phys = p.z_start - axial_span;
    let z_rf_phys = z_w1_phys - fin_z;
    let z_rr_phys = z_w2_phys + fin_z;

    let z_w1_prog = z_w1_phys + p.blade_z_shift;
    let z_w2_prog = z_w2_phys + p.blade_z_shift;
    let z_rf_prog = z_rf_phys + p.blade_z_shift;
    let z_rr_prog = z_rr_phys + p.blade_z_shift;

    let ap_turn = (p.tool_width * 0.35).clamp(0.3, 1.0).min(p.peck.max(0.2));
    let turn_feed = r3(p.feed);

    // ---- Phase 1: Staged Zig-Zag Plunge-Then-Turn Roughing ----
    moves.push(Move {
        kind: "rapid".into(),
        dia: Some(p.safe_dia),
        z: Some(p.front_clr_z),
        meta: blade_meta.clone(),
        ..base.clone()
    });
    moves.push(Move {
        kind: "rapid".into(),
        dia: Some(p.safe_dia),
        z: Some(z_rf_prog),
        meta: blade_meta.clone(),
        ..base.clone()
    });

    let mut cur_d = p.local_surface_dia;
    let mut layer_idx = 0usize;
    let mut cur_z_prog = z_rf_prog;
    while cur_d < rough_floor_dia - 1e-6 && layer_idx < 200 {
        let next_d = (cur_d + 2.0 * ap_turn).min(rough_floor_dia);
        let target_z_prog = if layer_idx % 2 == 0 { z_rr_prog } else { z_rf_prog };
        moves.push(Move {
            kind: "linear".into(),
            dia: Some(next_d),
            z: Some(cur_z_prog),
            feed: Some(p.feed),
            feed_mode: Some(p.feed_mode.clone()),
            meta: blade_meta.clone(),
            ..base.clone()
        });
        if (target_z_prog - cur_z_prog).abs() > 1e-5 {
            moves.push(Move {
                kind: "linear".into(),
                dia: Some(next_d),
                z: Some(target_z_prog),
                feed: Some(turn_feed),
                feed_mode: Some(p.feed_mode.clone()),
                meta: blade_meta.clone(),
                ..base.clone()
            });
            cur_z_prog = target_z_prog;
        }
        cur_d = next_d;
        layer_idx += 1;
    }

    // Single radial retract inward to safe_dia inside cleared bore.
    moves.push(Move {
        kind: "rapid".into(),
        dia: Some(p.safe_dia),
        z: Some(cur_z_prog),
        meta: blade_meta.clone(),
        ..base.clone()
    });

    // ---- Phase 2: Continuous Wall 1 + Unbroken Full Floor Finish Pass ----
    let ec = p.edge_chamfer.min(radial_depth.max(0.0));
    if ec > 1e-4 {
        let z_ch1 = z_w1_prog + ec;
        moves.push(Move {
            kind: "rapid".into(),
            dia: Some(p.safe_dia),
            z: Some(z_ch1),
            meta: blade_meta.clone(),
            ..base.clone()
        });
        moves.push(Move {
            kind: "linear".into(),
            dia: Some(p.local_surface_dia),
            z: Some(z_ch1),
            feed: Some(p.feed),
            feed_mode: Some(p.feed_mode.clone()),
            meta: blade_meta.clone(),
            ..base.clone()
        });
        moves.push(Move {
            kind: "linear".into(),
            dia: Some(p.local_surface_dia + 2.0 * ec),
            z: Some(z_w1_prog),
            feed: Some(p.feed),
            feed_mode: Some(p.feed_mode.clone()),
            meta: blade_meta.clone(),
            ..base.clone()
        });
    } else {
        moves.push(Move {
            kind: "rapid".into(),
            dia: Some(p.safe_dia),
            z: Some(z_w1_prog),
            meta: blade_meta.clone(),
            ..base.clone()
        });
    }
    // Feed radially outward along Wall 1 to final ID groove root diameter.
    moves.push(Move {
        kind: "linear".into(),
        dia: Some(p.to_dia),
        z: Some(z_w1_prog),
        feed: Some(p.feed),
        feed_mode: Some(p.feed_mode.clone()),
        meta: blade_meta.clone(),
        ..base.clone()
    });
    // Single unbroken floor finish sweep from Wall 1 to Wall 2 corner.
    moves.push(Move {
        kind: "linear".into(),
        dia: Some(p.to_dia),
        z: Some(z_w2_prog),
        feed: Some(p.feed),
        feed_mode: Some(p.feed_mode.clone()),
        meta: blade_meta.clone(),
        ..base.clone()
    });
    // Relief pull-off inward away from Wall 2 rough stock, then radial retract to safe_dia.
    let pull_d = (p.to_dia - 1.0).max(p.safe_dia);
    let pull_z = (z_w2_prog + fin_z + 0.2).min(z_w1_prog);
    moves.push(Move {
        kind: "linear".into(),
        dia: Some(pull_d),
        z: Some(pull_z),
        feed: Some(p.feed),
        feed_mode: Some(p.feed_mode.clone()),
        meta: blade_meta.clone(),
        ..base.clone()
    });
    moves.push(Move {
        kind: "rapid".into(),
        dia: Some(p.safe_dia),
        z: Some(pull_z),
        meta: blade_meta.clone(),
        ..base.clone()
    });

    // ---- Phase 3: Finish Wall 2 Outward to Floor Corner ----
    let rear_chamfer_safe = ec > 1e-4
        && p.jaw_face_z
            .is_none_or(|jfz| (z_w2_phys - p.tool_width - ec) > jfz + p.jaw_margin + 0.2)
        && p.bore_min_z
            .is_none_or(|bmz| (z_w2_prog - ec) >= bmz + 0.5 && (z_w2_phys - p.tool_width - ec) >= bmz + 0.2);
    if rear_chamfer_safe {
        let z_ch2 = z_w2_prog - ec;
        moves.push(Move {
            kind: "rapid".into(),
            dia: Some(p.safe_dia),
            z: Some(z_ch2),
            meta: blade_meta.clone(),
            ..base.clone()
        });
        moves.push(Move {
            kind: "linear".into(),
            dia: Some(p.local_surface_dia),
            z: Some(z_ch2),
            feed: Some(p.feed),
            feed_mode: Some(p.feed_mode.clone()),
            meta: blade_meta.clone(),
            ..base.clone()
        });
        moves.push(Move {
            kind: "linear".into(),
            dia: Some(p.local_surface_dia + 2.0 * ec),
            z: Some(z_w2_prog),
            feed: Some(p.feed),
            feed_mode: Some(p.feed_mode.clone()),
            meta: blade_meta.clone(),
            ..base.clone()
        });
    } else {
        moves.push(Move {
            kind: "rapid".into(),
            dia: Some(p.safe_dia),
            z: Some(z_w2_prog),
            meta: blade_meta.clone(),
            ..base.clone()
        });
    }
    // Feed cleanly outward along Wall 2 to the finished floor corner.
    moves.push(Move {
        kind: "linear".into(),
        dia: Some(p.to_dia),
        z: Some(z_w2_prog),
        feed: Some(p.feed),
        feed_mode: Some(p.feed_mode.clone()),
        meta: blade_meta.clone(),
        ..base.clone()
    });
    // Short floor blend wipe + relief pull-off + radial retract + axial exit out of bore.
    let blend_z = (z_w2_prog + 0.3).min(z_w1_prog);
    moves.push(Move {
        kind: "linear".into(),
        dia: Some(p.to_dia),
        z: Some(blend_z),
        feed: Some(p.feed),
        feed_mode: Some(p.feed_mode.clone()),
        meta: blade_meta.clone(),
        ..base.clone()
    });
    let exit_z = (z_w2_prog + 0.5).min(z_w1_prog);
    moves.push(Move {
        kind: "linear".into(),
        dia: Some(pull_d),
        z: Some(exit_z),
        feed: Some(p.feed),
        feed_mode: Some(p.feed_mode.clone()),
        meta: blade_meta.clone(),
        ..base.clone()
    });
    moves.push(Move {
        kind: "rapid".into(),
        dia: Some(p.safe_dia),
        z: Some(exit_z),
        meta: blade_meta.clone(),
        ..base.clone()
    });
    moves.push(Move {
        kind: "rapid".into(),
        dia: Some(p.safe_dia),
        z: Some(p.front_clr_z),
        meta: blade_meta.clone(),
        ..base.clone()
    });
    true
}

// ============================================================================
// Profile-Following Roughing Cleanup Pass (`turn_rough`, `bore_rough`)
// ============================================================================

/// Returns `true` when the expanded lathe profile contains at least one taper, chamfer, or
/// fillet/arc segment (i.e. anything other than pure axis-aligned cylinders and vertical faces).
pub fn profile_has_taper_chamfer_or_fillet(prof: &EvaluatedProfile) -> bool {
    let segs = lathe_path::explicit(prof);
    segs.iter().any(|s| {
        s.arc.is_some()
            || ((s.b.r - s.a.r).abs() > 1e-4 && (s.b.z - s.a.z).abs() > 1e-4)
    })
}

/// Sample an explicit profile finely into `(rad_mm, z_mm)` pairs for `turning_geom` wedge checks.
fn fine_profile_rz(prof: &EvaluatedProfile) -> Vec<(f64, f64)> {
    let segs = lathe_path::explicit(prof);
    if segs.is_empty() {
        return Vec::new();
    }
    let mut pts = Vec::with_capacity(segs.len() * 8);
    pts.push((segs[0].a.r, segs[0].a.z));
    for s in &segs {
        if let Some((c, rad, cw)) = s.arc {
            let a0 = (s.a.r - c.r).atan2(s.a.z - c.z);
            let a1 = (s.b.r - c.r).atan2(s.b.z - c.z);
            let sweep = if cw {
                -(a0 - a1).rem_euclid(TAU)
            } else {
                (a1 - a0).rem_euclid(TAU)
            };
            let n = (sweep.abs() / 0.5_f64.to_radians()).ceil().clamp(1.0, 360.0) as usize;
            for k in 1..n {
                let t = a0 + sweep * (k as f64) / (n as f64);
                pts.push((c.r + rad * t.sin(), c.z + rad * t.cos()));
            }
        }
        pts.push((s.b.r, s.b.z));
    }
    pts
}

fn orient_front_to_back(segs: Vec<Seg>) -> Vec<Seg> {
    if segs.is_empty() {
        return segs;
    }
    let z_first = segs.first().unwrap().a.z;
    let z_last = segs.last().unwrap().b.z;
    if z_first < z_last - 1e-6 {
        segs.into_iter()
            .rev()
            .map(|s| Seg {
                a: s.b,
                b: s.a,
                arc: s.arc.map(|(c, rad, cw)| (c, rad, !cw)),
            })
            .collect()
    } else {
        segs
    }
}

fn seg_is_monotonic_od(s: &Seg) -> bool {
    if s.b.z > s.a.z + 1e-4 || s.b.r < s.a.r - 1e-4 {
        return false;
    }
    if let Some((c, rad, cw)) = s.arc {
        let a0 = (s.a.r - c.r).atan2(s.a.z - c.z);
        let a1 = (s.b.r - c.r).atan2(s.b.z - c.z);
        let sweep = if cw {
            -(a0 - a1).rem_euclid(TAU)
        } else {
            (a1 - a0).rem_euclid(TAU)
        };
        let n = 12usize;
        let mut prev = s.a;
        for k in 1..=n {
            let t = a0 + sweep * (k as f64) / (n as f64);
            let cur = P {
                z: c.z + rad * t.cos(),
                r: c.r + rad * t.sin(),
            };
            if cur.z > prev.z + 1e-3 || cur.r < prev.r - 1e-3 {
                return false;
            }
            prev = cur;
        }
    }
    true
}

fn seg_is_monotonic_id(s: &Seg) -> bool {
    if s.b.z > s.a.z + 1e-4 || s.b.r > s.a.r + 1e-4 {
        return false;
    }
    if let Some((c, rad, cw)) = s.arc {
        let a0 = (s.a.r - c.r).atan2(s.a.z - c.z);
        let a1 = (s.b.r - c.r).atan2(s.b.z - c.z);
        let sweep = if cw {
            -(a0 - a1).rem_euclid(TAU)
        } else {
            (a1 - a0).rem_euclid(TAU)
        };
        let n = 12usize;
        let mut prev = s.a;
        for k in 1..=n {
            let t = a0 + sweep * (k as f64) / (n as f64);
            let cur = P {
                z: c.z + rad * t.cos(),
                r: c.r + rad * t.sin(),
            };
            if cur.z > prev.z + 1e-3 || cur.r > prev.r + 1e-3 {
                return false;
            }
            prev = cur;
        }
    }
    true
}

fn sample_seg_pts(s: &Seg) -> Vec<P> {
    if let Some((c, rad, cw)) = s.arc {
        let a0 = (s.a.r - c.r).atan2(s.a.z - c.z);
        let a1 = (s.b.r - c.r).atan2(s.b.z - c.z);
        let sweep = if cw {
            -(a0 - a1).rem_euclid(TAU)
        } else {
            (a1 - a0).rem_euclid(TAU)
        };
        let n = (sweep.abs() / 5f64.to_radians()).ceil().max(2.0) as usize;
        let mut pts = Vec::with_capacity(n + 1);
        pts.push(s.a);
        for k in 1..n {
            let t = a0 + sweep * (k as f64) / (n as f64);
            pts.push(P {
                z: c.z + rad * t.cos(),
                r: c.r + rad * t.sin(),
            });
        }
        pts.push(s.b);
        pts
    } else {
        let dist = (s.b.z - s.a.z).hypot(s.b.r - s.a.r);
        let n = (dist / 0.5).ceil().clamp(1.0, 200.0) as usize;
        (0..=n)
            .map(|k| {
                let f = (k as f64) / (n as f64);
                P {
                    z: s.a.z + (s.b.z - s.a.z) * f,
                    r: s.a.r + (s.b.r - s.a.r) * f,
                }
            })
            .collect()
    }
}

/// Evaluate the extreme profile radius (max for OD, min for ID) across the window `[z_lo, z_hi]`.
fn poly_extreme_r_in_z_window(poly: &[P], z_lo: f64, z_hi: f64, take_max: bool) -> Option<f64> {
    let mut best: Option<f64> = None;
    let mut update = |r: f64| {
        best = Some(match best {
            None => r,
            Some(cur) => if take_max { cur.max(r) } else { cur.min(r) },
        });
    };
    for w in poly.windows(2) {
        let (a, b) = (w[0], w[1]);
        let seg_lo = a.z.min(b.z);
        let seg_hi = a.z.max(b.z);
        if seg_hi < z_lo - 1e-6 || seg_lo > z_hi + 1e-6 {
            continue;
        }
        if (b.z - a.z).abs() <= 1e-6 {
            update(a.r);
            update(b.r);
        } else {
            let za = z_lo.max(seg_lo);
            let zb = z_hi.min(seg_hi);
            let ta = ((za - a.z) / (b.z - a.z)).clamp(0.0, 1.0);
            let tb = ((zb - a.z) / (b.z - a.z)).clamp(0.0, 1.0);
            update(a.r + (b.r - a.r) * ta);
            update(a.r + (b.r - a.r) * tb);
        }
    }
    best
}

fn simplify_zr_polyline(pts: &[(f64, f64)], tol: f64) -> Vec<(f64, f64)> {
    if pts.len() <= 2 {
        return pts.to_vec();
    }
    let mut out = Vec::with_capacity(pts.len());
    out.push(pts[0]);
    for i in 1..pts.len() - 1 {
        let prev = *out.last().unwrap();
        let cur = pts[i];
        let next = pts[i + 1];
        if (cur.0 - prev.0).hypot(cur.1 - prev.1) < 1e-4 {
            continue;
        }
        let dz = next.0 - prev.0;
        let dr = next.1 - prev.1;
        let len = dz.hypot(dr);
        if len < 1e-6 {
            continue;
        }
        let dist = ((cur.0 - prev.0) * dr - (cur.1 - prev.1) * dz).abs() / len;
        if dist > tol {
            out.push(cur);
        }
    }
    let last = *pts.last().unwrap();
    if out.last().is_none_or(|p| (last.0 - p.0).hypot(last.1 - p.1) > 1e-4) {
        out.push(last);
    }
    out
}

/// Parameters for `emit_od_rough_cleanup_pass`.
pub struct OdCleanupParams<'a> {
    pub prof: &'a EvaluatedProfile,
    pub leave_dia: f64,
    pub leave_z: f64,
    pub stock_dia: f64,
    pub front_z: f64,
    pub front_clr_z: f64,
    pub clr_r: f64,
    pub jaw_face_z: Option<f64>,
    pub jaw_margin: f64,
    pub raw_nose_r: f64,
    pub tip_dir: i64,
    pub is_nose_centre: bool,
    pub tool_env: Option<&'a TurningToolEnvelope>,
    pub headstock: HeadstockSide,
    pub feed: f64,
    pub feed_mode: &'a str,
}

#[derive(Clone, Copy)]
struct CleanupStep {
    to: P,
    arc: Option<(f64, bool)>,
}

/// Emit a final `G71`-style profile-following rough cleanup pass at the end of `turn_rough`.
///
/// Updates `at_safe_od` and `at_front_clr_z` to reflect the tool's final retracted position.
pub fn emit_od_rough_cleanup_pass(
    p: &OdCleanupParams<'_>,
    base: &Move,
    at_safe_od: &mut bool,
    at_front_clr_z: &mut bool,
    moves: &mut Vec<Move>,
) -> bool {
    let raw_segs = orient_front_to_back(lathe_path::explicit(p.prof));
    if raw_segs.is_empty() {
        return false;
    }

    // Skip leading front-face centerline segments (`r=0 -> r=outer` at constant Z) since
    // `face` already faced the bar end and `turn_rough` turns the OD contour.
    let mut start_idx = 0usize;
    while start_idx < raw_segs.len() {
        let s = &raw_segs[start_idx];
        if s.arc.is_none() && s.a.r <= 1e-3 && (s.b.z - s.a.z).abs() < 1e-4 {
            start_idx += 1;
        } else {
            break;
        }
    }
    let segs = &raw_segs[start_idx..];
    if segs.is_empty() {
        return false;
    }

    let leave_r = p.leave_dia * 0.5;
    let leave_z = p.leave_z;
    let z_jaw_limit = p.jaw_face_z.map(|jfz| jfz + p.jaw_margin + 0.15);

    // Extra axial/radial safety clearance when the roughing tool is not standard Tip 3.
    let r_extra = if p.is_nose_centre { p.raw_nose_r } else { 0.0 };
    let z_extra = if p.is_nose_centre || p.tip_dir == 8 {
        p.raw_nose_r
    } else if p.tip_dir == 4 {
        2.0 * p.raw_nose_r
    } else {
        0.0
    };
    let eff_r_off = leave_r + r_extra;
    let eff_z_off = leave_z + z_extra;

    let fine_rz = fine_profile_rz(p.prof);
    let is_monotonic = segs.iter().all(seg_is_monotonic_od);

    // Helper: check whether a proposed point `(r, z)` is clear of the insert wedge.
    let wedge_clear = |r: f64, z: f64| -> bool {
        let Some(env) = p.tool_env else {
            return true;
        };
        if fine_rz.len() < 2 {
            return true;
        }
        let (tip_r, tip_z) = if p.is_nose_centre {
            let feed_z = match env.hand {
                TurningHand::Right | TurningHand::Neutral => -1.0,
                TurningHand::Left => 1.0,
            };
            let tz = match env.hand {
                TurningHand::Neutral => z,
                TurningHand::Right | TurningHand::Left => z + feed_z * env.nose_rad_mm,
            };
            (r - env.nose_rad_mm, tz)
        } else {
            (r, z)
        };
        check_insert_wedge_gouge_at_pose(tip_r, tip_z, "od", env, &fine_rz, p.headstock)
            .is_none_or(|d| d <= 0.015)
    };

    // Attempt Path A (exact G71-style translated segments preserving true G02/G03 arcs)
    // whenever the profile is monotonic non-decreasing in radius.
    let mut plan: Option<(P, Vec<CleanupStep>)> = None;
    if is_monotonic {
        let mut translated: Vec<Seg> = Vec::with_capacity(segs.len());
        let last_idx = segs.len() - 1;
        for (idx, s) in segs.iter().enumerate() {
            let mut a = P {
                z: s.a.z + eff_z_off,
                r: s.a.r + eff_r_off,
            };
            let mut b = P {
                z: s.b.z + eff_z_off,
                r: s.b.r + eff_r_off,
            };
            // On an open terminal horizontal cylinder (no rear wall), finish to nominal back Z
            // (clamped by chuck jaw limit) so no axial burr remains at the rear end of the part.
            let is_open_rear_cyl = idx == last_idx
                && s.arc.is_none()
                && (s.b.r - s.a.r).abs() < 1e-4
                && s.b.z < s.a.z - 1e-4;
            if is_open_rear_cyl {
                b.z = s.b.z;
            }
            let arc = s.arc.map(|(c, rad, cw)| {
                (
                    P {
                        z: c.z + eff_z_off,
                        r: c.r + eff_r_off,
                    },
                    rad,
                    cw,
                )
            });

            if let Some(jlim) = z_jaw_limit {
                if a.z < jlim - 1e-6 && b.z < jlim - 1e-6 {
                    break;
                }
                if a.z < jlim {
                    a.z = jlim;
                }
                if b.z < jlim {
                    if arc.is_none() && (s.b.z - s.a.z).abs() > 1e-6 {
                        let t = ((jlim - a.z) / (b.z - a.z)).clamp(0.0, 1.0);
                        b.r = a.r + (b.r - a.r) * t;
                        b.z = jlim;
                    } else if arc.is_some() {
                        // Drop an arc that crosses the jaw limit; Path B will clip cleanly.
                        translated.clear();
                        break;
                    } else {
                        b.z = jlim;
                    }
                }
            }

            if (b.z - a.z).hypot(b.r - a.r) > 1e-5 {
                translated.push(Seg { a, b, arc });
            }
        }

        if !translated.is_empty() {
            // Verify every sampled point along the translated path against the insert wedge.
            let all_clear = translated
                .iter()
                .all(|s| sample_seg_pts(s).into_iter().all(|pt| wedge_clear(pt.r, pt.z)));
            if all_clear {
                let start = translated[0].a;
                let steps = translated
                    .iter()
                    .map(|s| CleanupStep {
                        to: s.b,
                        arc: s.arc.map(|(_, rad, cw)| (rad, cw)),
                    })
                    .collect();
                plan = Some((start, steps));
            }
        }
    }

    // Path B: General non-monotonic / back-taper / insert-wedge-clamped safe cleanup polyline.
    if plan.is_none() {
        let poly = lathe_path::polyline(segs);
        if poly.len() < 2 {
            return false;
        }
        let z_max = poly.iter().map(|pt| pt.z).fold(f64::NEG_INFINITY, f64::max);
        let z_min_raw = poly.iter().map(|pt| pt.z).fold(f64::INFINITY, f64::min);
        let z_min = z_jaw_limit.map_or(z_min_raw, |j| z_min_raw.max(j));
        if z_max <= z_min + 1e-4 {
            return false;
        }

        // Right/neutral-hand Tip-3 circular insert nose trailing edge extends `2 * nose_rad` in +Z
        // (symmetrically in -Z for left-hand tools); include it in both Z sampling and window lift.
        let nose_z_right = p
            .tool_env
            .filter(|e| e.hand != TurningHand::Left)
            .map_or(0.0, |e| 2.0 * e.nose_rad_mm);
        let nose_z_left = p
            .tool_env
            .filter(|e| e.hand == TurningHand::Left)
            .map_or(0.0, |e| 2.0 * e.nose_rad_mm);

        // Collect all critical Z samples (vertices + offset/nose shifts + 0.5mm interior grid).
        let mut zs: Vec<f64> = Vec::with_capacity(poly.len() * 5 + 64);
        for pt in &poly {
            for cand in [
                pt.z + eff_z_off + nose_z_left,
                pt.z + eff_z_off,
                pt.z,
                pt.z - eff_z_off,
                pt.z - eff_z_off - nose_z_right,
            ] {
                if cand >= z_min - 1e-5 && cand <= z_max + eff_z_off + nose_z_left + 1e-5 {
                    zs.push(cand.max(z_min));
                }
            }
        }
        let n_grid = (((z_max - z_min) / 0.5).ceil() as usize).clamp(8, 600);
        for k in 0..=n_grid {
            let z = z_max - (z_max - z_min) * (k as f64) / (n_grid as f64);
            zs.push(z);
        }
        zs.sort_by(|a, b| b.partial_cmp(a).unwrap_or(std::cmp::Ordering::Equal));
        zs.dedup_by(|a, b| (*a - *b).abs() < 0.02);

        let dense_pts: Vec<P> = segs.iter().flat_map(sample_seg_pts).collect();
        let mut pts: Vec<(f64, f64)> = Vec::with_capacity(zs.len());
        for &z in &zs {
            let Some(base_r) = poly_extreme_r_in_z_window(
                &poly,
                z - eff_z_off - nose_z_left,
                z + eff_z_off + nose_z_right,
                true,
            ) else {
                continue;
            };
            let mut r = base_r + eff_r_off;

            // Lift radially for upstream back-wall trailing-edge clearance when tool_env is known.
            if let Some(env) = p.tool_env {
                if env.hand != TurningHand::Left {
                    let trail_tan = env.trailing_clearance_deg.clamp(1.0, 89.0).to_radians().tan();
                    let nose_z = 2.0 * env.nose_rad_mm;
                    for up in &dense_pts {
                        if up.z >= z - 1e-3 && up.r > r + 1e-4 {
                            let dz_up = up.z - z;
                            if dz_up < eff_z_off + nose_z {
                                r = r.max(up.r + eff_r_off);
                            } else {
                                let avail_z = (dz_up - eff_z_off).max(0.0);
                                let max_drop = avail_z * trail_tan;
                                r = r.max(up.r - max_drop + 0.05);
                            }
                        }
                    }
                    // Final exact 2D wedge verification loop.
                    for _ in 0..4 {
                        if let Some(d) = check_insert_wedge_gouge_at_pose(
                            r, z, "od", env, &fine_rz, p.headstock,
                        ) {
                            if d > 0.01 {
                                r += d + 0.025;
                            } else {
                                break;
                            }
                        } else {
                            break;
                        }
                    }
                }
            }
            pts.push((z, r));
        }

        let simplified = simplify_zr_polyline(&pts, 0.005);
        if simplified.len() < 2 {
            return false;
        }
        let start = P {
            z: simplified[0].0,
            r: simplified[0].1,
        };
        let steps = simplified[1..]
            .iter()
            .map(|&(z, r)| CleanupStep {
                to: P { z, r },
                arc: None,
            })
            .collect();
        plan = Some((start, steps));
    }

    let Some((start, steps)) = plan else {
        return false;
    };
    if steps.is_empty() {
        return false;
    }

    let max_cleanup_d = steps
        .iter()
        .map(|s| 2.0 * s.to.r)
        .fold(2.0 * start.r, f64::max);
    let safe_od = (p.stock_dia + 2.0 * p.clr_r).max(max_cleanup_d + 2.0 * p.clr_r);
    let d0 = 2.0 * start.r;
    let z0 = start.z;
    let mid_shaft_start = z0 < p.front_z - 1e-3;

    // Safe axis-separated approach: always clear above stock OD before any axial rapid.
    if mid_shaft_start {
        if !*at_safe_od {
            moves.push(Move {
                kind: "rapid".into(),
                dia: Some(safe_od),
                z: None,
                ..base.clone()
            });
        }
        moves.push(Move {
            kind: "rapid".into(),
            dia: Some(safe_od),
            z: Some(z0),
            ..base.clone()
        });
        moves.push(Move {
            kind: "linear".into(),
            dia: Some(d0),
            z: Some(z0),
            feed: Some(p.feed),
            feed_mode: Some(p.feed_mode.to_string()),
            ..base.clone()
        });
    } else {
        let app_z = p.front_clr_z.max(z0 + 0.5);
        if !*at_front_clr_z || (app_z - p.front_clr_z).abs() > 1e-4 {
            if !*at_safe_od {
                moves.push(Move {
                    kind: "rapid".into(),
                    dia: Some(safe_od),
                    z: None,
                    ..base.clone()
                });
            }
            moves.push(Move {
                kind: "rapid".into(),
                dia: Some(safe_od),
                z: Some(app_z),
                ..base.clone()
            });
        }
        moves.push(Move {
            kind: "rapid".into(),
            dia: Some(d0.min(safe_od)),
            z: Some(app_z),
            ..base.clone()
        });
        moves.push(Move {
            kind: "linear".into(),
            dia: Some(d0),
            z: Some(z0),
            feed: Some(p.feed),
            feed_mode: Some(p.feed_mode.to_string()),
            ..base.clone()
        });
    }

    for st in &steps {
        let (kind, r) = match st.arc {
            Some((rad, true)) => ("arc_cw", Some(rad)),
            Some((rad, false)) => ("arc_ccw", Some(rad)),
            None => ("linear", None),
        };
        moves.push(Move {
            kind: kind.into(),
            dia: Some(2.0 * st.to.r),
            z: Some(st.to.z),
            r,
            feed: Some(p.feed),
            feed_mode: Some(p.feed_mode.to_string()),
            ..base.clone()
        });
    }

    let last = steps.last().unwrap().to;
    moves.push(Move {
        kind: "linear".into(),
        dia: Some(safe_od),
        z: Some(last.z),
        feed: Some(p.feed),
        feed_mode: Some(p.feed_mode.to_string()),
        ..base.clone()
    });
    moves.push(Move {
        kind: "rapid".into(),
        dia: Some(safe_od),
        z: Some(p.front_clr_z),
        ..base.clone()
    });
    *at_safe_od = true;
    *at_front_clr_z = true;
    true
}

/// Parameters for `emit_id_rough_cleanup_pass`.
pub struct IdCleanupParams<'a> {
    pub prof: &'a EvaluatedProfile,
    pub leave_dia: f64,
    pub leave_z: f64,
    pub front_z: f64,
    pub front_clr_z: f64,
    pub clr_r: f64,
    pub start_d: f64,
    pub drilled_bore_depth: f64,
    pub jaw_face_z: Option<f64>,
    pub jaw_margin: f64,
    pub tool_max_reach: Option<f64>,
    pub tool_env: Option<&'a TurningToolEnvelope>,
    pub headstock: HeadstockSide,
    pub feed: f64,
    pub feed_mode: &'a str,
}

/// Emit a final `G71`-style profile-following rough cleanup pass at the end of `bore_rough`.
pub fn emit_id_rough_cleanup_pass(
    p: &IdCleanupParams<'_>,
    base: &Move,
    moves: &mut Vec<Move>,
) -> bool {
    let raw_segs = orient_front_to_back(lathe_path::explicit(p.prof));
    if raw_segs.is_empty() {
        return false;
    }

    // Skip any leading radial face lead-in at the bore mouth (`z == mouth.z` moving outward).
    let mouth_z = raw_segs[0].a.z;
    let mut start_idx = 0usize;
    while start_idx < raw_segs.len() {
        let s = &raw_segs[start_idx];
        if s.arc.is_none()
            && (s.a.z - mouth_z).abs() < 1e-4
            && (s.b.z - mouth_z).abs() < 1e-4
            && s.b.r >= s.a.r - 1e-6
        {
            start_idx += 1;
        } else {
            break;
        }
    }
    let segs = &raw_segs[start_idx..];
    if segs.is_empty() {
        return false;
    }

    let leave_r = p.leave_dia * 0.5;
    let leave_z = p.leave_z;

    let mut z_min_limit = f64::NEG_INFINITY;
    if let Some(jfz) = p.jaw_face_z {
        z_min_limit = z_min_limit.max(jfz + p.jaw_margin + 0.15);
    }
    if let Some(mr) = p.tool_max_reach {
        z_min_limit = z_min_limit.max(-mr + 0.05);
    }
    if p.drilled_bore_depth.is_finite() && p.drilled_bore_depth > 0.1 {
        z_min_limit = z_min_limit.max(p.front_z - p.drilled_bore_depth + 0.05);
    }

    let fine_rz = fine_profile_rz(p.prof);
    let is_monotonic = segs.iter().all(seg_is_monotonic_id);

    let wedge_clear = |r: f64, z: f64| -> bool {
        let Some(env) = p.tool_env else {
            return true;
        };
        if fine_rz.len() < 2 {
            return true;
        }
        check_insert_wedge_gouge_at_pose(r, z, "id", env, &fine_rz, p.headstock)
            .is_none_or(|d| d <= 0.015)
    };

    let mut plan: Option<(P, Vec<CleanupStep>)> = None;
    if is_monotonic {
        let mut translated: Vec<Seg> = Vec::with_capacity(segs.len());
        for s in segs {
            let mut a = P {
                z: s.a.z + leave_z,
                r: (s.a.r - leave_r).max(0.25),
            };
            let mut b = P {
                z: s.b.z + leave_z,
                r: (s.b.r - leave_r).max(0.25),
            };
            let arc = s.arc.map(|(c, rad, cw)| {
                (
                    P {
                        z: c.z + leave_z,
                        r: c.r - leave_r,
                    },
                    rad,
                    cw,
                )
            });

            if a.z < z_min_limit - 1e-6 && b.z < z_min_limit - 1e-6 {
                break;
            }
            if a.z < z_min_limit {
                a.z = z_min_limit;
            }
            if b.z < z_min_limit {
                if arc.is_none() && (s.b.z - s.a.z).abs() > 1e-6 {
                    let t = ((z_min_limit - a.z) / (b.z - a.z)).clamp(0.0, 1.0);
                    b.r = a.r + (b.r - a.r) * t;
                    b.z = z_min_limit;
                } else if arc.is_some() {
                    translated.clear();
                    break;
                } else {
                    b.z = z_min_limit;
                }
            }

            if (b.z - a.z).hypot(b.r - a.r) > 1e-5 {
                translated.push(Seg { a, b, arc });
            }
        }

        if !translated.is_empty() {
            let all_clear = translated
                .iter()
                .all(|s| sample_seg_pts(s).into_iter().all(|pt| wedge_clear(pt.r, pt.z)));
            if all_clear {
                let start = translated[0].a;
                let steps = translated
                    .iter()
                    .map(|s| CleanupStep {
                        to: s.b,
                        arc: s.arc.map(|(_, rad, cw)| (rad, cw)),
                    })
                    .collect();
                plan = Some((start, steps));
            }
        }
    }

    if plan.is_none() {
        let poly = lathe_path::polyline(segs);
        if poly.len() < 2 {
            return false;
        }
        let z_max = poly.iter().map(|pt| pt.z).fold(f64::NEG_INFINITY, f64::max);
        let z_min_raw = poly.iter().map(|pt| pt.z).fold(f64::INFINITY, f64::min);
        let z_min = z_min_raw.max(z_min_limit);
        if z_max <= z_min + 1e-4 {
            return false;
        }

        let mut zs: Vec<f64> = Vec::with_capacity(poly.len() * 3 + 64);
        for pt in &poly {
            for cand in [pt.z + leave_z, pt.z, pt.z - leave_z] {
                if cand >= z_min - 1e-5 && cand <= z_max + leave_z + 1e-5 {
                    zs.push(cand.max(z_min));
                }
            }
        }
        let n_grid = (((z_max - z_min) / 0.5).ceil() as usize).clamp(8, 600);
        for k in 0..=n_grid {
            let z = z_max - (z_max - z_min) * (k as f64) / (n_grid as f64);
            zs.push(z);
        }
        zs.sort_by(|a, b| b.partial_cmp(a).unwrap_or(std::cmp::Ordering::Equal));
        zs.dedup_by(|a, b| (*a - *b).abs() < 0.02);

        let mut pts: Vec<(f64, f64)> = Vec::with_capacity(zs.len());
        for &z in &zs {
            let Some(base_r) = poly_extreme_r_in_z_window(&poly, z - leave_z, z + leave_z, false)
            else {
                continue;
            };
            let mut r = (base_r - leave_r).max(0.25);
            if let Some(env) = p.tool_env {
                for _ in 0..4 {
                    if let Some(d) =
                        check_insert_wedge_gouge_at_pose(r, z, "id", env, &fine_rz, p.headstock)
                    {
                        if d > 0.01 {
                            r = (r - d - 0.025).max(0.25);
                        } else {
                            break;
                        }
                    } else {
                        break;
                    }
                }
            }
            pts.push((z, r));
        }

        let simplified = simplify_zr_polyline(&pts, 0.005);
        if simplified.len() < 2 {
            return false;
        }
        let start = P {
            z: simplified[0].0,
            r: simplified[0].1,
        };
        let steps = simplified[1..]
            .iter()
            .map(|&(z, r)| CleanupStep {
                to: P { z, r },
                arc: None,
            })
            .collect();
        plan = Some((start, steps));
    }

    let Some((start, steps)) = plan else {
        return false;
    };
    if steps.is_empty() {
        return false;
    }

    let d0 = 2.0 * start.r;
    let z0 = start.z;
    let min_cleanup_d = steps
        .iter()
        .map(|s| 2.0 * s.to.r)
        .fold(d0.min(p.start_d), f64::min);
    let safe_id_retract = (min_cleanup_d - 2.0 * p.clr_r).max(0.5);
    let entry_z = p.front_clr_z.max(z0 + 0.5);

    // Position at bore mouth diameter on front clearance plane (always >= stock_front_z).
    moves.push(Move {
        kind: "rapid".into(),
        dia: Some(d0),
        z: Some(entry_z),
        ..base.clone()
    });
    moves.push(Move {
        kind: "linear".into(),
        dia: Some(d0),
        z: Some(z0),
        feed: Some(p.feed),
        feed_mode: Some(p.feed_mode.to_string()),
        ..base.clone()
    });

    for st in &steps {
        let (kind, r) = match st.arc {
            Some((rad, true)) => ("arc_cw", Some(rad)),
            Some((rad, false)) => ("arc_ccw", Some(rad)),
            None => ("linear", None),
        };
        moves.push(Move {
            kind: kind.into(),
            dia: Some(2.0 * st.to.r),
            z: Some(st.to.z),
            r,
            feed: Some(p.feed),
            feed_mode: Some(p.feed_mode.to_string()),
            ..base.clone()
        });
    }

    let last = steps.last().unwrap().to;
    moves.push(Move {
        kind: "linear".into(),
        dia: Some(safe_id_retract),
        z: Some(last.z),
        feed: Some(p.feed),
        feed_mode: Some(p.feed_mode.to_string()),
        ..base.clone()
    });
    moves.push(Move {
        kind: "rapid".into(),
        dia: Some(safe_id_retract),
        z: Some(p.front_clr_z),
        ..base.clone()
    });
    true
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::diagnostics::SourceSpan;
    use crate::expander::EvaluatedProfileSeg;

    fn seg(dia: f64, z: f64) -> EvaluatedProfileSeg {
        EvaluatedProfileSeg {
            kind: "line".into(),
            dia_mm: dia,
            z_mm: z,
            radius_mm: None,
            chamfer_mm: None,
            fillet_mm: None,
            direction: None,
        }
    }

    #[test]
    fn wide_groove_threshold_respects_ratio() {
        assert!(!is_wide_groove(3.0, 3.0));
        assert!(!is_wide_groove(4.05, 3.0));
        assert!(is_wide_groove(4.1, 3.0));
        assert!(is_wide_groove(12.0, 3.0));
    }

    #[test]
    fn detects_taper_chamfer_and_fillet_only_when_present() {
        let straight = EvaluatedProfile {
            name: "s".into(),
            side: "od".into(),
            segments: vec![
                EvaluatedProfileSeg { kind: "start".into(), ..seg(0.0, 0.0) },
                seg(20.0, 0.0),
                seg(20.0, -25.0),
                seg(30.0, -25.0),
                seg(30.0, -50.0),
            ],
            span: SourceSpan::default(),
        };
        assert!(!profile_has_taper_chamfer_or_fillet(&straight));

        let tapered = EvaluatedProfile {
            name: "t".into(),
            side: "od".into(),
            segments: vec![
                EvaluatedProfileSeg { kind: "start".into(), ..seg(0.0, 0.0) },
                seg(20.0, 0.0),
                seg(30.0, -25.0),
                seg(30.0, -50.0),
            ],
            span: SourceSpan::default(),
        };
        assert!(profile_has_taper_chamfer_or_fillet(&tapered));

        let mut with_fillet = straight.clone();
        with_fillet.segments[2].fillet_mm = Some(1.5);
        assert!(profile_has_taper_chamfer_or_fillet(&with_fillet));
    }
}
