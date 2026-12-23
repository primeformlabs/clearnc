//! 3-Axis Mill Cycle-Time Optimization Helpers:
//! 1. **Live-Z Rapid-to-Feed Approach** over already-cleared XY space (`pocket`, `rest_pocket`,
//!    `slot`, stepped drilling), strictly preserving lateral XY rapids `>= clearance_z`
//!    (Lean 4 `RAPID_LATERAL_BELOW_CLEARANCE` & `RAPID_PLUNGE_INTO_UNCUT_STOCK`).
//! 2. **Smart Deep-Hole Peck Selection** (`G73` chip-breaking vs `G83` full-retract, and
//!    Siemens `CYCLE83` `_VARI=0` vs `_VARI=1`) based on `depth/D` ratio and material chip
//!    morphology, with optional explicit `peck_mode: chip_break | full_retract` override.
//! 3. **Dynamic Controller Smoothing** (`G05.1 Q1/Q0`, `G187 P1/P2`, `CYCLE832`, `G05 P2/P0`,
//!    `G131/G130`, `M298/M299`) engaging for adaptive/HEM roughing and 3D surfacing and
//!    cancelling cleanly before precision finish bores, probing, tool changes (`M06`),
//!    rigid tapping (`G84`), and program end (`M30`).

use crate::expander::EvalVal;
use crate::machines::{ControllerDialect, MachineProfile};
use crate::motion::Move;
use crate::rest_stock2d::RestStock2D;

/// Maximum vertical air-gap (mm) above `z_cur` before switching from vertical rapid (`G00 Z..`)
/// to cutting/plunge feed (`G01`) over already-cleared XY space.
pub const LIVE_Z_APPROACH_GAP_MM: f64 = 1.5;

/// Minimum vertical safety gap (mm) above `z_cur` on a vertical-only rapid (`G00 Z..`),
/// matching Lean 4 `SafetyGate.lean` `plungeMarginZ = 500um` (0.500mm).
pub const LIVE_Z_MIN_GAP_MM: f64 = 0.5;

/// Maximum `depth / dia` aspect ratio eligible for automatic high-speed chip-breaking (`G73`).
/// Holes deeper than `4.0xD` automatically switch to full-retract peck evacuation (`G83`).
pub const CHIP_BREAK_MAX_DEPTH_RATIO: f64 = 4.0;

// ============================================================================
// 1. LIVE-Z RAPID-TO-FEED APPROACH
// ============================================================================

/// Compute the live-Z vertical rapid-to-feed approach height above `z_cur`.
///
/// - When `z_cur` is over **already-cleared** space (`z_cur < z_top - 1e-4` on deeper Z levels
///   of the same op, or `z_cur < -1e-4` inside a previously cleared stepped cavity), tightens
///   the vertical approach gap to `min(clearance_z, 1.5mm)` while preserving at least
///   `min(clearance_z, 0.5mm)` above `z_cur` (strictly satisfying Lean 4 `plungeMarginZ = 0.5mm`).
/// - On the untouched top pass (`z_cur >= z_top` and `z_cur >= 0.0`), preserves `z_cur + clearance_z`.
/// - Always clamped to `<= upper_bound_z` so downward approach never rapids upward.
///
/// **CRITICAL SAFETY:** Callers MUST emit this ONLY as a vertical Z-only `G00 Z..` rapid AFTER
/// lateral XY positioning has completed at `>= clearance_z` (Lean 4 `RAPID_LATERAL_BELOW_CLEARANCE`).
pub fn live_z_approach(z_cur: f64, z_top: f64, clearance_z: f64, upper_bound_z: f64) -> f64 {
    let over_cleared = z_cur < z_top - 1e-4 || z_cur < -1e-4;
    let gap = if over_cleared {
        live_z_gap(clearance_z)
    } else {
        clearance_z
    };
    round4((z_cur + gap).min(upper_bound_z))
}

/// Compute the live-Z vertical rapid-to-feed approach height above `z_cur` when the caller
/// already knows the XY region is cleared down to `z_cur` (e.g. `rest_pocket` inside a
/// roughed cavity, or a verified cleared follow-up pass).
pub fn live_z_cleared_approach(z_cur: f64, clearance_z: f64, upper_bound_z: f64) -> f64 {
    let gap = live_z_gap(clearance_z);
    round4((z_cur + gap).min(upper_bound_z))
}

/// Vertical rapid-to-feed air gap over already-cleared XY space: `min(clearance_z, 1.5mm)`,
/// never below `min(clearance_z, 0.5mm)` so Lean 4 `plungeMarginZ = 500um` is always respected.
#[inline]
pub fn live_z_gap(clearance_z: f64) -> f64 {
    let c = clearance_z.max(0.0);
    c.min(LIVE_Z_APPROACH_GAP_MM).max(c.min(LIVE_Z_MIN_GAP_MM))
}

/// Conservatively query `rest_stock` to find the deepest Z floor `< z_top - 0.5mm` where the
/// ENTIRE disk `(center, radius)` has already been cleared by prior operations in this setup.
///
/// Uses an extra radial safety pad (`+0.35mm`) so wall stock or corner cusps never trigger
/// a false positive. Returns `None` if any portion of the padded disk is uncut.
pub fn cleared_floor_under_disk(
    rest_stock: &RestStock2D,
    center: (f64, f64),
    radius: f64,
    z_top: f64,
) -> Option<f64> {
    if rest_stock.records.is_empty() || radius <= 0.05 {
        return None;
    }
    let probe_r = radius + 0.35;
    let mut cand_zs: Vec<f64> = Vec::new();
    for rec in &rest_stock.records {
        if rec.z_bottom >= z_top - 0.5 || rec.z_top < z_top - 0.05 {
            continue;
        }
        if center.0 + probe_r < rec.bbox.0
            || center.0 - probe_r > rec.bbox.1
            || center.1 + probe_r < rec.bbox.2
            || center.1 - probe_r > rec.bbox.3
        {
            continue;
        }
        if !cand_zs.iter().any(|&z| (z - rec.z_bottom).abs() < 0.02) {
            cand_zs.push(rec.z_bottom);
        }
    }
    if cand_zs.is_empty() {
        return None;
    }
    // Sort deepest (most negative Z) first; pick the deepest floor where the entire
    // padded disk is 100% cleared continuously from `z_top` down to `z_cand`.
    cand_zs.sort_by(f64::total_cmp);
    let query_bbox = (
        center.0 - probe_r,
        center.0 + probe_r,
        center.1 - probe_r,
        center.1 + probe_r,
    );
    for z_cand in cand_zs {
        // Verify both at `z_cand` and midpoint `(z_top + z_cand) / 2` to guarantee no overhanging uncut shelf.
        let z_mid = 0.5 * (z_top + z_cand);
        let slice_bot = rest_stock.slice_at_z(z_cand, query_bbox, 1.0);
        if slice_bot.is_empty() || slice_bot.uncut_stock_at_cutter(center, probe_r, 0.04) > 0.0 {
            continue;
        }
        let slice_mid = rest_stock.slice_at_z(z_mid, query_bbox, 1.0);
        if slice_mid.is_empty() || slice_mid.uncut_stock_at_cutter(center, probe_r, 0.04) > 0.0 {
            continue;
        }
        return Some(z_cand);
    }
    None
}

/// Resolve an effective live-Z surface top for a drilling operation when every hole in `pts`
/// lies inside an already-cleared pocket cavity below `z_top` (and safely above `z_bot`).
///
/// Returns `Some(cleared_z)` (the shallowest cleared floor among all holes, guaranteeing
/// every hole is 100% cleared down to at least `cleared_z`), or `None` if any hole starts
/// in uncut stock at `z_top`.
pub fn cleared_drill_surface_z(
    rest_stock: &RestStock2D,
    pts: &[(f64, f64)],
    hole_dia: f64,
    z_top: f64,
    z_bot: f64,
) -> Option<f64> {
    if rest_stock.records.is_empty() || pts.is_empty() || hole_dia <= 0.1 {
        return None;
    }
    let hole_r = hole_dia * 0.5;
    let mut shallowest_floor = f64::NEG_INFINITY;
    for &pt in pts {
        let floor = cleared_floor_under_disk(rest_stock, pt, hole_r, z_top)?;
        if floor <= z_bot + 0.5 {
            return None;
        }
        shallowest_floor = shallowest_floor.max(floor);
    }
    if shallowest_floor.is_finite() && shallowest_floor < z_top - 0.5 && shallowest_floor > z_bot + 0.5 {
        Some(round4(shallowest_floor))
    } else {
        None
    }
}

/// Compute the live-Z drill R-plane height for a hole starting at `eff_z_top`.
///
/// - When `eff_z_top` is below `0.0` (inside a stepped cavity or cleared pocket floor),
///   rapids down to `eff_z_top + min(clearance_z, 1.5mm)` instead of slow-feeding from
///   original `z_top` or full `clearance_z`.
/// - When `eff_z_top >= 0.0` (top stock face), preserves exact `eff_z_top + clearance_z`.
pub fn live_z_drill_r_plane(eff_z_top: f64, clearance_z: f64) -> f64 {
    if eff_z_top < -1e-4 {
        round4(eff_z_top + live_z_gap(clearance_z))
    } else {
        round4(eff_z_top + clearance_z)
    }
}

fn round4(v: f64) -> f64 {
    (v * 10000.0).round() / 10000.0
}

// ============================================================================
// 2. SMART DEEP-HOLE PECK SELECTION (G73 CHIP-BREAK vs G83 FULL-RETRACT)
// ============================================================================

/// Drilling peck retraction mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PeckMode {
    /// High-speed chip-breaking peck (`G73` on ISO/Fanuc/Haas/Mitsubishi/Mazak/Okuma,
    /// `CYCLE83` `_VARI=0` on Siemens): short chip-break retract between pecks.
    ChipBreak,
    /// Full-retract deep-hole peck (`G83` on ISO/Fanuc/Haas/Mitsubishi/Mazak/Okuma,
    /// `CYCLE83` `_VARI=1` on Siemens): full retract to R-plane to clear flutes.
    FullRetract,
}

impl PeckMode {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::ChipBreak => "chip_break",
            Self::FullRetract => "full_retract",
        }
    }

    pub fn iso_gcode(self) -> &'static str {
        match self {
            Self::ChipBreak => "G73",
            Self::FullRetract => "G83",
        }
    }

    pub fn siemens_cycle83_vari(self) -> u8 {
        match self {
            Self::ChipBreak => 0,
            Self::FullRetract => 1,
        }
    }

    pub fn parse_str(s: &str) -> Option<Self> {
        match s.trim().to_ascii_lowercase().as_str() {
            "chip_break" => Some(Self::ChipBreak),
            "full_retract" => Some(Self::FullRetract),
            _ => None,
        }
    }
}

/// Parse an optional `peck_mode` field from an expanded operation.
pub fn parse_peck_mode_val(val: Option<&EvalVal>) -> Result<Option<PeckMode>, String> {
    let Some(v) = val else {
        return Ok(None);
    };
    let Some(s) = v.as_str() else {
        return Err("peck_mode must be 'chip_break' or 'full_retract'".into());
    };
    PeckMode::parse_str(s).map(Some).ok_or_else(|| {
        format!(
            "Unknown peck_mode '{}'. Expected 'chip_break' or 'full_retract'.",
            s
        )
    })
}

/// Returns `true` for gummy, stringy, or work-hardening materials that require full-retract
/// chip evacuation (`G83` / `CYCLE83` `VARI=1`) rather than chip-breaking (`G73`).
///
/// Covers:
/// - Stainless steels (`SUS304`/`316`/`17-4`/`303`/`410`/`420`)
/// - Titanium alloys (`Ti-6Al-4V`, Grade 5)
/// - Nickel/cobalt superalloys (`Inconel`, `Monel`, `Hastelloy`, `Waspaloy`)
/// - Aluminum alloys (`6061`, `7075`, `2024`, `5052`)
/// - Pure copper (`C110`, `copper`)
/// - Engineering polymers/plastics (`Acetal`, `Delrin`, `Nylon`, `PEEK`, `PTFE`, `UHMW`, `Acrylic`)
pub fn is_gummy_or_work_hardening_material(material: &str) -> bool {
    let m = material.to_ascii_lowercase();
    if m.contains("inconel")
        || m.contains("monel")
        || m.contains("hastelloy")
        || m.contains("waspaloy")
        || m.contains("nimonic")
        || m.contains("sus")
        || m.contains("304")
        || m.contains("316")
        || m.contains("17-4")
        || m.contains("stainless")
        || m.contains("ss304")
        || m.contains("ss316")
        || m.contains("303")
        || m.contains("410")
        || m.contains("420")
        || m.contains("ti-6al-4v")
        || m.contains("ti6al4v")
        || m.contains("ti-6")
        || m.contains("titanium")
        || m.contains("grade 5")
        || m.contains("6061")
        || m.contains("7075")
        || m.contains("2024")
        || m.contains("5052")
        || m.contains("alum")
        || m.contains("al6061")
        || m.contains("al7075")
        || m.contains("copper")
        || m.contains("c110")
        || m.contains("acetal")
        || m.contains("delrin")
        || m.contains("pom")
        || m.contains("nylon")
        || m.contains("peek")
        || m.contains("uhmw")
        || m.contains("ptfe")
        || m.contains("teflon")
        || m.contains("acrylic")
        || m.contains("polycarbonate")
        || m.contains("plastic")
    {
        return true;
    }
    let env = crate::turning_geom::material_cutting_envelope(material);
    env.work_hardening
}

/// Automatically select `G73` chip-breaking vs `G83` full-retract peck mode for a drilling op.
///
/// Rule when `explicit` is `None`:
/// - `depth / dia <= 4.0` AND free-machining/clean-chipping metal (mild/carbon/alloy steels,
///   cast iron, brass, bronze) -> [`PeckMode::ChipBreak`] (`G73` / `CYCLE83` `_VARI=0`).
/// - `depth / dia > 4.0` OR gummy/work-hardening alloy (`SUS304`/`316`, `Ti-6Al-4V`, `Inconel`,
///   `6061`/`7075` aluminum, copper, polymers) -> [`PeckMode::FullRetract`] (`G83` / `CYCLE83` `_VARI=1`).
pub fn resolve_peck_mode(
    explicit: Option<PeckMode>,
    material: &str,
    depth_mm: f64,
    drill_dia_mm: f64,
) -> PeckMode {
    if let Some(mode) = explicit {
        return mode;
    }
    let dia = drill_dia_mm.max(0.1);
    let ratio = depth_mm.abs() / dia;
    if ratio > CHIP_BREAK_MAX_DEPTH_RATIO + 1e-6 || is_gummy_or_work_hardening_material(material) {
        PeckMode::FullRetract
    } else {
        PeckMode::ChipBreak
    }
}

/// Read the resolved [`PeckMode`] stored in a `cycle_peck` move's metadata (defaults to `FullRetract`).
pub fn peck_mode_from_move(mv: &Move) -> PeckMode {
    mv.meta["peck_mode"]
        .as_str()
        .and_then(PeckMode::parse_str)
        .unwrap_or(PeckMode::FullRetract)
}

// ============================================================================
// 3. DYNAMIC CONTROLLER SMOOTHING (G05.1 / G187 / CYCLE832 / G05 / G131 / M298)
// ============================================================================

/// High-speed contour smoothing intensity level.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SmoothingMode {
    /// Aggressive roughing smoothing for adaptive/HEM pockets and 3D `level_rough`.
    Rough,
    /// Medium/finishing smoothing for 3D `surface_finish` and profile/pocket finishing.
    Finish,
    /// Tight-tolerance finishing smoothing for simultaneous 5-axis `sampled_5axis` (Haas `G187 P3`).
    Fine,
}

/// Resolved dialect-native smoothing engagement/cancellation commands.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SmoothingCommands {
    pub mode: SmoothingMode,
    pub on_cmd: String,
    pub off_cmd: String,
}

/// Resolve the desired controller smoothing mode & dialect-native on/off commands for a
/// cutting move (`linear` / `arc_cw` / `arc_ccw`).
///
/// - Adaptive/HEM roughing (`mv.meta["adaptive_rough"] == true`) and 3D `level_rough`:
///   ALWAYS engage roughing smoothing (`G05.1 Q1` on Fanuc/Mitsubishi/Syntec, `G187 P1` on Haas,
///   `CYCLE832(0.05, _ROUGH, 1)` on Siemens, `G05 P2` on Mazak, `G131` on Okuma, `M298 L2` on Brother).
/// - Simultaneous 5-axis `sampled_5axis`:
///   engage fine finishing smoothing (`G187 P3` on Haas NGC, precision finish on other dialects).
/// - 3D `surface_finish`:
///   ALWAYS engage finishing smoothing (`G05.1 Q1`, `G187 P2`, `CYCLE832(0.01, _FINISH, 1)`, etc.).
/// - Classic 2D `profile_outside` / `profile_inside` / `pocket` / `rest_pocket` / `slot`:
///   engage the machine profile's configured `smoothing_on` / `smoothing_off` when present
///   (preserving exact behavior on machines with configured smoothing and avoiding unsolicited
///   smoothing on legacy profiles with `smoothing_on: None`).
/// - Precision finish bores (`bore`, `ream`), `thread_mill`, `face_mill`, `edge_break`, and
///   all drilling/tapping/probing operations:
///   return `None` so any active smoothing is cancelled cleanly BEFORE cutting!
pub fn desired_smoothing_for_move(
    mv: &Move,
    machine: &MachineProfile,
) -> Option<SmoothingCommands> {
    let is_adaptive_rough = mv.meta["adaptive_rough"].as_bool() == Some(true);
    let op = mv.op_kind.as_str();

    // Precision hole-finishing / threading / facing / chamfering must NEVER run under smoothing.
    if matches!(
        op,
        "bore"
            | "circle_mill"
            | "ream"
            | "thread_mill"
            | "spot_drill"
            | "drill"
            | "countersink"
            | "tap"
            | "face_mill"
            | "edge_break"
            | "engrave"
            | "t_slot"
            | "probe"
            | "inprocess_probe"
            | "check_tool"
    ) {
        return None;
    }

    // Gate dynamic smoothing strictly to machines whose profile explicitly declares smoothing
    // support (`smoothing_on` & `smoothing_off`). Paid controller options like Fanuc/Mitsubishi
    // AICC (`G05.1 Q1`) will alarm (`PS010`) on base controls without the option installed.
    if machine.options.smoothing_on.is_none() || machine.options.smoothing_off.is_none() {
        return None;
    }

    if is_adaptive_rough || op == "level_rough" {
        return Some(dialect_smoothing_commands(machine, SmoothingMode::Rough));
    }

    if op == "sampled_5axis" {
        return Some(dialect_smoothing_commands(machine, SmoothingMode::Fine));
    }

    if op == "surface_finish" {
        return Some(dialect_smoothing_commands(machine, SmoothingMode::Finish));
    }

    if matches!(
        op,
        "profile_outside" | "profile_inside" | "pocket" | "rest_pocket" | "slot"
    ) {
        if let (Some(on), Some(off)) = (
            machine.options.smoothing_on.as_deref(),
            machine.options.smoothing_off.as_deref(),
        ) {
            return Some(SmoothingCommands {
                mode: SmoothingMode::Finish,
                on_cmd: on.to_string(),
                off_cmd: off.to_string(),
            });
        }
    }

    None
}

/// Build dialect-native smoothing ON/OFF commands for a requested [`SmoothingMode`].
pub fn dialect_smoothing_commands(
    machine: &MachineProfile,
    mode: SmoothingMode,
) -> SmoothingCommands {
    let custom_on = machine.options.smoothing_on.as_deref();
    let custom_off = machine.options.smoothing_off.as_deref();

    match machine.dialect {
        ControllerDialect::HaasNgc => {
            let off = custom_off
                .unwrap_or("G187 (RESET HAAS SMOOTHING)")
                .to_string();
            let on = match mode {
                SmoothingMode::Rough => "G187 P1 (HAAS SMOOTHING ROUGH)".to_string(),
                SmoothingMode::Finish => custom_on
                    .unwrap_or("G187 P2 (HAAS SMOOTHING MEDIUM)")
                    .to_string(),
                SmoothingMode::Fine => "G187 P3 (HAAS SMOOTHING FINISH)".to_string(),
            };
            SmoothingCommands {
                mode,
                on_cmd: on,
                off_cmd: off,
            }
        }
        ControllerDialect::Siemens840d => {
            let off = custom_off.unwrap_or("CYCLE832()").to_string();
            let on = match mode {
                SmoothingMode::Rough => "CYCLE832(0.05, _ROUGH, 1)".to_string(),
                SmoothingMode::Finish | SmoothingMode::Fine => custom_on
                    .unwrap_or("CYCLE832(0.01, _FINISH, 1)")
                    .to_string(),
            };
            SmoothingCommands {
                mode,
                on_cmd: on,
                off_cmd: off,
            }
        }
        ControllerDialect::MazakEia => SmoothingCommands {
            mode,
            on_cmd: custom_on
                .unwrap_or("G05 P2 (MAZAK HIGH-SPEED SMOOTHING ON)")
                .to_string(),
            off_cmd: custom_off
                .unwrap_or("G05 P0 (CANCEL HIGH-SPEED SMOOTHING)")
                .to_string(),
        },
        ControllerDialect::OkumaOsp => {
            let off = custom_off
                .unwrap_or("G130 (CANCEL OKUMA SUPER-NURBS)")
                .to_string();
            let on = match mode {
                SmoothingMode::Rough => "G131 F5000. E0.05 J1 (OKUMA SUPER-NURBS ROUGH)".to_string(),
                SmoothingMode::Finish | SmoothingMode::Fine => custom_on
                    .unwrap_or("G131 F5000. E0.01 J1 (OKUMA SUPER-NURBS ON)")
                    .to_string(),
            };
            SmoothingCommands {
                mode,
                on_cmd: on,
                off_cmd: off,
            }
        }
        ControllerDialect::BrotherSpeedio => SmoothingCommands {
            mode,
            on_cmd: custom_on
                .unwrap_or("M298 L2 (BROTHER HIGH-ACCURACY MODE ON)")
                .to_string(),
            off_cmd: custom_off
                .unwrap_or("M299 (CANCEL BROTHER HIGH-ACCURACY MODE)")
                .to_string(),
        },
        ControllerDialect::FanucIso
        | ControllerDialect::MitsubishiM80
        | ControllerDialect::SyntecMill
        | ControllerDialect::SyntecTurn => SmoothingCommands {
            mode,
            on_cmd: custom_on
                .unwrap_or("G05.1 Q1 (AICC HIGH-SPEED SMOOTHING ON)")
                .to_string(),
            off_cmd: custom_off
                .unwrap_or("G05.1 Q0 (CANCEL AICC HIGH-SPEED SMOOTHING)")
                .to_string(),
        },
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::machines::resolve_machine;
    use crate::rest_stock2d::{ClearedRecord, ClearedShape};
    use serde_json::json;

    #[test]
    fn live_z_approach_tightens_over_cleared_levels_and_respects_lean4_margin() {
        // First pass at z_top = 0 preserves clearance_z = 2.0
        assert!((live_z_approach(0.0, 0.0, 2.0, 25.0) - 2.0).abs() < 1e-6);
        // Deeper level z_cur = -5.0 over cleared space tightens 5.0mm clearance down to 1.5mm
        assert!((live_z_approach(-5.0, 0.0, 5.0, 25.0) - -3.5).abs() < 1e-6);
        // Deeper level z_cur = -5.0 with 2.0mm clearance tightens to 1.5mm
        assert!((live_z_approach(-5.0, 0.0, 2.0, 25.0) - -3.5).abs() < 1e-6);
        // Small clearance_z = 1.0 stays 1.0 (>= 0.5mm Lean 4 plungeMarginZ)
        assert!((live_z_approach(-5.0, 0.0, 1.0, 25.0) - -4.0).abs() < 1e-6);
        // Stepped pocket starting below Z0 (z_top = -10, z_cur = -10) tightens to -8.5
        assert!((live_z_approach(-10.0, -10.0, 5.0, 25.0) - -8.5).abs() < 1e-6);
        // Never rapids upward past upper_bound_z
        assert!((live_z_approach(-1.0, 0.0, 5.0, 0.0) - 0.0).abs() < 1e-6);
    }

    #[test]
    fn smart_peck_mode_classification() {
        // Clean-chipping steels/iron/brass <= 4xD -> G73 chip_break
        assert_eq!(resolve_peck_mode(None, "EN8", 24.0, 8.0), PeckMode::ChipBreak);
        assert_eq!(resolve_peck_mode(None, "4140", 32.0, 8.0), PeckMode::ChipBreak);
        assert_eq!(resolve_peck_mode(None, "Cast Iron GG25", 20.0, 10.0), PeckMode::ChipBreak);
        assert_eq!(resolve_peck_mode(None, "C360 Brass", 25.0, 8.0), PeckMode::ChipBreak);
        assert_eq!(resolve_peck_mode(None, "Phosphor Bronze", 20.0, 8.0), PeckMode::ChipBreak);

        // Deep holes > 4xD even in steel -> G83 full_retract
        assert_eq!(resolve_peck_mode(None, "EN8", 48.0, 8.0), PeckMode::FullRetract);
        assert_eq!(resolve_peck_mode(None, "4140", 33.0, 8.0), PeckMode::FullRetract);

        // Gummy / work-hardening alloys even at 3xD -> G83 full_retract
        assert_eq!(resolve_peck_mode(None, "SUS304", 24.0, 8.0), PeckMode::FullRetract);
        assert_eq!(resolve_peck_mode(None, "316L Stainless", 20.0, 8.0), PeckMode::FullRetract);
        assert_eq!(resolve_peck_mode(None, "Ti-6Al-4V", 20.0, 8.0), PeckMode::FullRetract);
        assert_eq!(resolve_peck_mode(None, "Inconel 718", 16.0, 8.0), PeckMode::FullRetract);
        assert_eq!(resolve_peck_mode(None, "6061-T6", 24.0, 8.0), PeckMode::FullRetract);
        assert_eq!(resolve_peck_mode(None, "7075-T6", 20.0, 8.0), PeckMode::FullRetract);

        // Explicit overrides always win
        assert_eq!(
            resolve_peck_mode(Some(PeckMode::FullRetract), "EN8", 20.0, 8.0),
            PeckMode::FullRetract
        );
        assert_eq!(
            resolve_peck_mode(Some(PeckMode::ChipBreak), "6061-T6", 50.0, 8.0),
            PeckMode::ChipBreak
        );
    }

    #[test]
    fn cleared_floor_under_disk_detects_prior_pocket_cavity() {
        let mut rs = RestStock2D::new();
        rs.records.push(ClearedRecord::new(
            ClearedShape::Disk {
                cx: 0.0,
                cy: 0.0,
                r: 20.0,
            },
            0.0,
            -10.0,
        ));
        // Ø8mm drill at origin is well inside R20mm cleared pocket
        assert_eq!(cleared_floor_under_disk(&rs, (0.0, 0.0), 4.0, 0.0), Some(-10.0));
        // Drill near pocket wall (outside R20mm cleared zone) returns None
        assert_eq!(cleared_floor_under_disk(&rs, (18.0, 0.0), 4.0, 0.0), None);
    }

    #[test]
    fn dynamic_smoothing_engages_for_adaptive_and_3d_and_cancels_for_precision_bores() {
        let fanuc_base = resolve_machine("fanuc_mill").unwrap();
        let fanuc_aicc = resolve_machine("fanuc_robodrill_d21lib5").unwrap();
        let haas = resolve_machine("haas_vf2ss").unwrap();
        let siemens = resolve_machine("siemens_828d_mill").unwrap();

        let adaptive_mv = Move {
            kind: "linear".into(),
            op_kind: "pocket".into(),
            meta: json!({ "adaptive_rough": true }),
            ..Default::default()
        };
        // Un-optioned base Fanuc (`smoothing_on: None`) must NOT emit paid-option G05.1 Q1
        assert!(desired_smoothing_for_move(&adaptive_mv, &fanuc_base).is_none());
        assert!(
            desired_smoothing_for_move(&adaptive_mv, &fanuc_aicc)
                .unwrap()
                .on_cmd
                .starts_with("G05.1 Q1")
        );
        assert_eq!(
            desired_smoothing_for_move(&adaptive_mv, &haas).unwrap().on_cmd,
            "G187 P1 (HAAS SMOOTHING ROUGH)"
        );
        assert_eq!(
            desired_smoothing_for_move(&adaptive_mv, &siemens).unwrap().on_cmd,
            "CYCLE832(0.05, _ROUGH, 1)"
        );

        let level_rough_mv = Move {
            kind: "linear".into(),
            op_kind: "level_rough".into(),
            ..Default::default()
        };
        assert!(desired_smoothing_for_move(&level_rough_mv, &fanuc_base).is_none());
        assert!(desired_smoothing_for_move(&level_rough_mv, &fanuc_aicc).is_some());
        assert_eq!(
            desired_smoothing_for_move(&level_rough_mv, &haas).unwrap().on_cmd,
            "G187 P1 (HAAS SMOOTHING ROUGH)"
        );

        let surf_fin_mv = Move {
            kind: "linear".into(),
            op_kind: "surface_finish".into(),
            ..Default::default()
        };
        assert_eq!(
            desired_smoothing_for_move(&surf_fin_mv, &haas).unwrap().on_cmd,
            "G187 P2 (HAAS SMOOTHING MEDIUM)"
        );
        assert_eq!(
            desired_smoothing_for_move(&surf_fin_mv, &siemens).unwrap().on_cmd,
            "CYCLE832(0.01, _FINISH, 1)"
        );

        let haas_umc = resolve_machine("haas_umc750ss").unwrap();
        let sim5_mv = Move {
            kind: "linear".into(),
            op_kind: "sampled_5axis".into(),
            ..Default::default()
        };
        assert_eq!(
            desired_smoothing_for_move(&sim5_mv, &haas_umc).unwrap().on_cmd,
            "G187 P3 (HAAS SMOOTHING FINISH)"
        );

        // Precision finish bores, reaming, thread milling never get smoothing
        for op in ["bore", "ream", "thread_mill", "face_mill"] {
            let mv = Move {
                kind: "linear".into(),
                op_kind: op.into(),
                ..Default::default()
            };
            assert!(
                desired_smoothing_for_move(&mv, &haas).is_none(),
                "expected smoothing OFF for {op}"
            );
        }
    }
}
