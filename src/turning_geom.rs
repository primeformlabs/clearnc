//! Single Source of Truth for Turning Tool Geometry, ISO 1832 Insert Parsing,
//! Insert-Wedge & Holder-Shank Collision/Accessibility Math, Spindle Handedness,
//! Lathe Cantilever Beam Deflection Physics, and Blind-Hole Drill/Tap Clearance.
//!
//! ## Coordinate Convention
//! All 2D turning geometry in this module uses **`(rad_mm, z_mm)`** tuples:
//! - `rad_mm` (`r >= 0`): radial distance from the spindle centerline (half of diameter `X`).
//! - `z_mm` (`z`): axial position along the spindle centerline.
//!   - For [`HeadstockSide::Left`] (standard CNC lathe / main spindle), the chuck is in `-Z`
//!     and the open front face is toward `+Z`.
//!   - For [`HeadstockSide::Right`] (mirrored / mill-turn sub-spindle Op 2), the chuck is in `+Z`
//!     and the open face is toward `-Z`.

use std::collections::HashMap;
use std::f64::consts::PI;

use serde::{Deserialize, Serialize};

use crate::expander::EvalVal;
pub use crate::machines::{HeadstockSide, MachineProfile, TailstockMode, ToolMounting, TurretPosition};

/// Angular tolerance (degrees) applied when checking leading/trailing cutting-edge clearance.
pub const EDGE_ANGLE_TOL_DEG: f64 = 0.5;

/// Radial penetration tolerance (mm) above which insert-wedge / holder contact counts as a gouge.
/// Matches `gouge_verify::GOUGE_TOL_MM`.
pub const WEDGE_GOUGE_TOL_MM: f64 = 0.025;

/// Axial margin (mm) at the open ends of a profile to avoid boundary-touch noise at front/back faces.
const PROFILE_Z_END_MARGIN_MM: f64 = 0.05;

/// Default holder shank radial/axial projection (mm) behind the insert pocket.
const DEFAULT_SHANK_LEN_MM: f64 = 30.0;

// ============================================================================
// Handedness & Spindle Rotation Direction
// ============================================================================

/// Turning toolholder cutting hand (`right`, `left`, or `neutral`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum TurningHand {
    /// Standard right-hand turning tool (feeds toward the chuck; Tip 3 OD / Tip 2 ID on left headstock).
    #[default]
    Right,
    /// Left-hand turning tool (feeds away from the chuck / back-turning; Tip 4 OD / Tip 1 ID on left headstock).
    Left,
    /// Neutral / symmetric profiling tool (Tip 8 OD / Tip 6 ID; radial-only nose compensation).
    Neutral,
}

impl TurningHand {
    /// Strictly parse a turning tool `hand` value (`"right"`, `"left"`, or `"neutral"`).
    /// Rejects typos and unknown strings such as `"rigth"` or `"banana"`.
    pub fn parse(s: &str) -> Result<Self, String> {
        match s.trim().to_ascii_lowercase().as_str() {
            "right" => Ok(Self::Right),
            "left" => Ok(Self::Left),
            "neutral" => Ok(Self::Neutral),
            other => Err(format!(
                "Invalid turning tool hand '{}'. Expected 'right', 'left', or 'neutral'.",
                other
            )),
        }
    }

    pub fn as_str(&self) -> &'static str {
        match self {
            Self::Right => "right",
            Self::Left => "left",
            Self::Neutral => "neutral",
        }
    }
}

/// Compute the physically required spindle rotation direction (`"cw"` -> `M03` or `"ccw"` -> `M04`)
/// so the rotating workpiece surface presses onto the insert rake face rather than rubbing the flank.
///
/// Verified physical truth table:
/// - `Left` + `RearSlant` + `Inverted` (rake down) -> `"cw"` (`M03`)
/// - `Left` + `RearSlant` + `Upright` (rake up) -> `"ccw"` (`M04`)
/// - `Left` + `FrontFlat` + `Upright` (rake up) -> `"cw"` (`M03`)
/// - `Left` + `FrontFlat` + `Inverted` (rake down) -> `"ccw"` (`M04`)
/// - `Right` headstock (sub-spindle Op 2) mirrors spindle viewing direction, flipping `"cw"` <-> `"ccw"`.
///
/// Note: `_hand` controls the axial feed direction of the cutting edge, while the rake-face
/// normal (`mounting`), turret side (`turret`), and spindle viewer orientation (`headstock`)
/// uniquely dictate whether `M03` (`"cw"`) or `M04` (`"ccw"`) cuts on the rake face.
pub fn required_spindle_dir(
    headstock: HeadstockSide,
    turret: TurretPosition,
    _hand: TurningHand,
    mounting: ToolMounting,
) -> &'static str {
    let flip_headstock = matches!(headstock, HeadstockSide::Right);
    let flip_turret = matches!(turret, TurretPosition::FrontFlat);
    let flip_mounting = matches!(mounting, ToolMounting::Upright);
    if flip_headstock ^ flip_turret ^ flip_mounting {
        "ccw"
    } else {
        "cw"
    }
}

/// Resolve the **effective axial cutting hand** (whether the leading cutting edge faces toward
/// the chuck `-Z` like a Tip-3/Tip-2 tool, or away from the chuck `+Z` like a Tip-4/Tip-1 tool)
/// from the physical ISO 5608 toolholder hand (`right`/`left`/`neutral`), turret position
/// (`rear_slant`/`front_flat`), and insert rake-face mounting (`inverted`/`upright`).
///
/// Verified 3D ISO turning physics (Left headstock, chuck at `-Z`):
/// - `FrontFlat` + `Upright` (`M03`): `Right` (`PCLNR`) feeds `-Z`, `Left` (`PCLNL`) feeds `+Z`.
/// - `RearSlant` + `Inverted` (`M03`): `Right` (`PCLNR`) feeds `-Z`, `Left` (`PCLNL`) feeds `+Z`.
/// - `RearSlant` + `Upright` (`M04`): `Left` (`PCLNL`) feeds `-Z`, `Right` (`PCLNR`) feeds `+Z`.
/// - `FrontFlat` + `Inverted` (`M04`): `Left` (`PCLNL`) feeds `-Z`, `Right` (`PCLNR`) feeds `+Z`.
pub fn effective_cutting_hand(
    physical_hand: TurningHand,
    turret: TurretPosition,
    mounting: ToolMounting,
) -> TurningHand {
    let flip = matches!(turret, TurretPosition::RearSlant)
        ^ matches!(mounting, ToolMounting::Inverted);
    if !flip {
        return physical_hand;
    }
    match physical_hand {
        TurningHand::Right => TurningHand::Left,
        TurningHand::Left => TurningHand::Right,
        TurningHand::Neutral => TurningHand::Neutral,
    }
}

/// Resolve lathe physical layout `(headstock, turret, default_tool_mounting)` by layering any
/// explicit `machine { headstock, turret, tool_mounting }` overrides on top of the selected
/// machine profile defaults (`Left`, `RearSlant`, `Inverted`).
pub fn resolve_lathe_machine_layout(
    machine_fields: &HashMap<String, EvalVal>,
    profile: Option<&MachineProfile>,
) -> (HeadstockSide, TurretPosition, ToolMounting) {
    let default_headstock = profile
        .map(|m| m.options.headstock_side)
        .unwrap_or(HeadstockSide::Left);
    let default_turret = profile
        .map(|m| m.options.turret_position)
        .unwrap_or(TurretPosition::RearSlant);
    let default_mounting = profile
        .map(|m| m.options.default_tool_mounting)
        .unwrap_or(ToolMounting::Inverted);

    let headstock = machine_fields
        .get("headstock")
        .or_else(|| machine_fields.get("headstock_side"))
        .and_then(EvalVal::as_str)
        .and_then(|s| HeadstockSide::parse(s).ok())
        .unwrap_or(default_headstock);
    let turret = machine_fields
        .get("turret")
        .or_else(|| machine_fields.get("turret_position"))
        .and_then(EvalVal::as_str)
        .and_then(|s| TurretPosition::parse(s).ok())
        .unwrap_or(default_turret);
    let mounting = machine_fields
        .get("tool_mounting")
        .or_else(|| machine_fields.get("default_tool_mounting"))
        .and_then(EvalVal::as_str)
        .and_then(|s| ToolMounting::parse(s).ok())
        .unwrap_or(default_mounting);

    (headstock, turret, mounting)
}

/// Resolve tailstock actuation mode override from `machine { tailstock | tailstock_mode }` if set.
pub fn resolve_tailstock_mode(
    machine_fields: &HashMap<String, EvalVal>,
    profile: Option<&MachineProfile>,
) -> TailstockMode {
    let default_mode = profile
        .map(|m| m.options.tailstock_mode)
        .unwrap_or(TailstockMode::ProgrammableHydraulic);
    machine_fields
        .get("tailstock")
        .or_else(|| machine_fields.get("tailstock_mode"))
        .and_then(EvalVal::as_str)
        .and_then(|s| TailstockMode::parse(s).ok())
        .unwrap_or(default_mode)
}

/// Resolve effective tool mounting (`tool.mounting` override or machine default).
pub fn resolve_tool_mounting(
    tool: &HashMap<String, EvalVal>,
    default_mounting: ToolMounting,
) -> ToolMounting {
    tool.get("mounting")
        .and_then(EvalVal::as_str)
        .and_then(|m| ToolMounting::parse(m).ok())
        .unwrap_or(default_mounting)
}

/// Resolve effective cutting hand for a turning tool on a given turret & machine default mounting.
pub fn resolve_effective_tool_hand(
    tool: &HashMap<String, EvalVal>,
    turret: TurretPosition,
    default_mounting: ToolMounting,
) -> TurningHand {
    let physical = tool
        .get("hand")
        .and_then(EvalVal::as_str)
        .and_then(|h| TurningHand::parse(h).ok())
        .unwrap_or(TurningHand::Right);
    let mounting = resolve_tool_mounting(tool, default_mounting);
    effective_cutting_hand(physical, turret, mounting)
}

// ============================================================================
// ISO 1832 Turning Insert Specification Parser
// ============================================================================

/// Parsed ISO 1832 (or ANSI equivalent) indexable turning insert geometry.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct IsoInsertSpec {
    pub code: String,
    pub shape_char: char,
    pub included_angle_deg: f64,
    pub edge_len_mm: f64,
    pub is_round: bool,
}

impl IsoInsertSpec {
    /// Default OD turning insert (`CNMG120408`: 80° rhombic, 12.9 mm edge).
    pub fn default_od_turn() -> Self {
        Self {
            code: "CNMG120408".into(),
            shape_char: 'C',
            included_angle_deg: 80.0,
            edge_len_mm: 12.9,
            is_round: false,
        }
    }

    /// Default ID boring insert (`CCMT09T304`: 80° rhombic, 9.7 mm edge).
    pub fn default_id_bore() -> Self {
        Self {
            code: "CCMT09T304".into(),
            shape_char: 'C',
            included_angle_deg: 80.0,
            edge_len_mm: 9.7,
            is_round: false,
        }
    }

    /// Parse a standard ISO 1832 (or 3-digit ANSI) indexable turning insert designation.
    ///
    /// Examples accepted: `CNMG120408`, `DNMG150604`, `VNMG160404`, `CCMT09T304`,
    /// `DCMT11T304`, `WNMG080408`, `TNMG160404`, `SNMG120408`, `RCMT120400`,
    /// `CNMG120408-PM`, `CNMG432`.
    ///
    /// Bogus strings like `"HELLO"`, `"banana"`, `"12345"`, or `"XZMG120408"` are rejected.
    pub fn parse(raw: &str) -> Result<Self, String> {
        let trimmed = raw.trim();
        if trimmed.is_empty() {
            return Err("Empty insert designation; expected ISO 1832 code (e.g. 'CNMG120408').".into());
        }

        // Split off optional manufacturer chipbreaker/grade suffix after '-' or '/' (e.g., CNMG120408-PM).
        let upper = trimmed.to_ascii_uppercase();
        let core_raw = upper
            .split(['-', '/'])
            .next()
            .unwrap_or("")
            .replace(' ', "");
        let chars: Vec<char> = core_raw.chars().collect();
        if chars.len() < 7 || !chars.iter().all(|c| c.is_ascii_alphanumeric() || *c == '.') {
            return Err(format!(
                "Invalid ISO 1832 turning insert '{}'. Expected 4 shape/grade letters + numeric size code (e.g. 'CNMG120408', 'VNMG160404', 'CCMT09T304').",
                trimmed
            ));
        }

        let shape_char = chars[0];
        let clearance_char = chars[1];
        let tol_char = chars[2];
        let type_char = chars[3];

        let (included_angle_deg, is_round) = match shape_char {
            'C' => (80.0, false),
            'D' => (55.0, false),
            'V' => (35.0, false),
            'W' => (80.0, false),
            'T' => (60.0, false),
            'S' => (90.0, false),
            'R' => (360.0, true),
            'K' => (55.0, false),
            'L' => (90.0, false),
            'E' => (75.0, false),
            'M' => (86.0, false),
            'O' => (135.0, false),
            'H' => (120.0, false),
            'P' => (108.0, false),
            'A' => (85.0, false),
            'B' => (82.0, false),
            _ => {
                return Err(format!(
                    "Invalid ISO 1832 insert shape '{}' in '{}'. Valid shapes: C, D, V, W, T, S, R, K, L, E, M, O, H, P, A, B.",
                    shape_char, trimmed
                ));
            }
        };

        if !matches!(
            clearance_char,
            'A' | 'B' | 'C' | 'D' | 'E' | 'F' | 'G' | 'N' | 'O' | 'P'
        ) {
            return Err(format!(
                "Invalid ISO 1832 clearance angle code '{}' in '{}'. Valid codes: A..G, N, O, P.",
                clearance_char, trimmed
            ));
        }

        if !matches!(
            tol_char,
            'A' | 'B' | 'C' | 'D' | 'E' | 'F' | 'G' | 'H' | 'I' | 'J' | 'K' | 'L' | 'M' | 'N' | 'U'
        ) {
            return Err(format!(
                "Invalid ISO 1832 tolerance class '{}' in '{}'. Valid codes: A..N, U.",
                tol_char, trimmed
            ));
        }

        if !matches!(
            type_char,
            'A' | 'B' | 'C' | 'F' | 'G' | 'H' | 'J' | 'M' | 'N' | 'Q' | 'R' | 'T' | 'U' | 'W' | 'X'
        ) {
            return Err(format!(
                "Invalid ISO 1832 chipbreaker/hole code '{}' in '{}'.",
                type_char, trimmed
            ));
        }

        let num_part = &core_raw[4..];
        let edge_len_mm = parse_iso_or_ansi_edge_len(shape_char, num_part, trimmed)?;

        Ok(Self {
            code: upper,
            shape_char,
            included_angle_deg,
            edge_len_mm,
            is_round,
        })
    }
}

fn parse_iso_or_ansi_edge_len(shape_char: char, num_part: &str, raw: &str) -> Result<f64, String> {
    let bytes = num_part.as_bytes();
    if bytes.is_empty() || !bytes[0].is_ascii_digit() {
        return Err(format!(
            "Invalid ISO 1832 insert size code '{}' in '{}': expected numeric size digits after 4-letter prefix.",
            num_part, raw
        ));
    }

    // ANSI 3-digit (e.g. CNMG432, VNMG331) or 3-digit with decimal (e.g. CCMT32.51 -> 5 chars)
    let is_ansi_3digit = num_part.len() == 3 && bytes.iter().all(|b| b.is_ascii_digit());
    let is_ansi_half_thick = num_part.len() == 5
        && bytes[0].is_ascii_digit()
        && bytes[1].is_ascii_digit()
        && bytes[2] == b'.'
        && bytes[3].is_ascii_digit()
        && bytes[4].is_ascii_digit();

    if is_ansi_3digit || is_ansi_half_thick {
        let ic_eighths = (bytes[0] - b'0') as u32;
        if ic_eighths == 0 || ic_eighths > 8 {
            return Err(format!(
                "Invalid ANSI insert IC size '{}' in '{}'.",
                num_part, raw
            ));
        }
        let ic_mm = (ic_eighths as f64) * 3.175;
        return Ok(edge_len_from_ic(shape_char, ic_mm));
    }

    // Standard ISO metric: 2-digit size code + thickness + nose radius (4..=8 chars total, e.g. 120408, 09T304, 160404, 1204).
    if num_part.len() < 4 || num_part.len() > 8 || !bytes[1].is_ascii_digit() {
        return Err(format!(
            "Invalid ISO 1832 numeric block '{}' in '{}': expected 4..8 size/thickness/radius characters (e.g. '120408', '09T304').",
            num_part, raw
        ));
    }

    // Validate the remaining thickness/radius characters after the 2-digit size code:
    // Allow digits plus standard ISO markers ('T' in T3/T1, 'M'/'0' in M0, 'X'/'E'/'F'/'S' for wiper/special, '.').
    let tail = &num_part[2..];
    let has_digit_in_tail = tail.bytes().any(|b| b.is_ascii_digit());
    let valid_tail_chars = tail.bytes().all(|b| {
        b.is_ascii_digit() || matches!(b, b'T' | b'M' | b'X' | b'E' | b'F' | b'S' | b'W' | b'.')
    });
    if !has_digit_in_tail || !valid_tail_chars {
        return Err(format!(
            "Invalid ISO 1832 thickness/radius code '{}' in '{}'.",
            tail, raw
        ));
    }

    let size_code: u32 = num_part[0..2].parse().map_err(|_| {
        format!(
            "Invalid ISO 1832 size digits '{}' in '{}'.",
            &num_part[0..2],
            raw
        )
    })?;
    if size_code == 0 || size_code > 50 {
        return Err(format!(
            "Out-of-range ISO 1832 insert size code {:02} in '{}'.",
            size_code, raw
        ));
    }

    Ok(iso_metric_edge_len_mm(shape_char, size_code))
}

fn edge_len_from_ic(shape_char: char, ic_mm: f64) -> f64 {
    let raw = match shape_char {
        'C' => ic_mm / 80.0_f64.to_radians().sin(),
        'D' => ic_mm / 55.0_f64.to_radians().sin(),
        'V' => ic_mm / 35.0_f64.to_radians().sin(),
        'W' => ic_mm * 0.68404,
        'T' => ic_mm * 3.0_f64.sqrt(),
        'S' | 'R' => ic_mm,
        _ => ic_mm,
    };
    (raw * 10.0).round() / 10.0
}

fn iso_metric_edge_len_mm(shape_char: char, size_code: u32) -> f64 {
    match (shape_char, size_code) {
        // C: 80° rhombic
        ('C', 6) => 6.5,
        ('C', 9) => 9.7,
        ('C', 12) => 12.9,
        ('C', 16) => 16.1,
        ('C', 19) => 19.3,
        ('C', 25) => 25.8,
        // D: 55° rhombic
        ('D', 7) => 7.8,
        ('D', 11) => 11.6,
        ('D', 15) => 15.5,
        ('D', 19) => 19.4,
        // V: 35° rhombic
        ('V', 11) => 11.1,
        ('V', 16) => 16.6,
        ('V', 22) => 22.1,
        // W: 80° trigon
        ('W', 4) => 4.3,
        ('W', 6) => 6.5,
        ('W', 8) => 8.7,
        ('W', 10) => 10.9,
        ('W', 13) => 13.0,
        // T: 60° triangle
        ('T', 9) => 9.6,
        ('T', 11) => 11.0,
        ('T', 16) => 16.5,
        ('T', 22) => 22.0,
        ('T', 27) => 27.5,
        // S: 90° square
        ('S', 9) => 9.5,
        ('S', 12) => 12.7,
        ('S', 15) => 15.9,
        ('S', 19) => 19.1,
        ('S', 25) => 25.4,
        // R: round (size code == insert diameter in mm)
        ('R', sz) => sz as f64,
        // Generic ISO fallback
        (_, sz) => (sz as f64).max(3.0),
    }
}

// ============================================================================
// Turning Tool Envelope & 2D Wedge + Holder-Shank Kinematics
// ============================================================================

/// Complete 2D turning insert + toolholder clearance envelope.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TurningToolEnvelope {
    pub insert: IsoInsertSpec,
    pub hand: TurningHand,
    /// Leading cutting-edge approach (entering) angle $\kappa_r$ in degrees (`15.0..=165.0`).
    pub approach_deg: f64,
    /// Trailing (end) cutting-edge clearance angle $\kappa_r' = 180^\circ - \kappa_r - \varepsilon_r$ (degrees).
    pub trailing_clearance_deg: f64,
    /// Active cutting edge length (mm) (for round inserts, the insert diameter).
    pub edge_len_mm: f64,
    /// Programmed insert nose radius (mm).
    pub nose_rad_mm: f64,
    /// Modeled holder shank projection behind the insert pocket (mm).
    pub shank_len_mm: f64,
}

impl TurningToolEnvelope {
    /// Construct a validated [`TurningToolEnvelope`] from a parsed [`IsoInsertSpec`].
    ///
    /// - Validates explicit `approach_deg` within `15.0..=165.0`.
    /// - Default `approach_deg`:
    ///   - Round inserts (`R`): `90.0°` (`trailing_clearance_deg` clamped to `45.0..=85.0`, default `85.0°`).
    ///   - Neutral hand: symmetric `(90.0 - included_angle_deg / 2.0)` (e.g. `72.5°` for `VNMG` 35°, `50.0°` for `CNMG` 80°).
    ///   - Right/Left hand: `95.0°` for `C`/`D`/`V`/`W`/`T` (standard `PCLNR`/`MVJNR`/`MDJNR` holders),
    ///     `75.0°` for `S`/`L` (90° square/rect), `45.0°` for `O`/`H`/`P` (>= 108°).
    pub fn from_parts(
        insert: IsoInsertSpec,
        hand: TurningHand,
        approach_deg: Option<f64>,
        nose_rad_mm: f64,
    ) -> Result<Self, String> {
        let default_approach = if insert.is_round {
            90.0
        } else if hand == TurningHand::Neutral {
            (90.0 - insert.included_angle_deg * 0.5).clamp(15.0, 165.0)
        } else if insert.included_angle_deg >= 105.0 {
            45.0
        } else if insert.included_angle_deg >= 89.0 {
            75.0
        } else {
            95.0
        };

        let approach = approach_deg.unwrap_or(default_approach);
        if !approach.is_finite() || !(15.0..=165.0).contains(&approach) {
            return Err(format!(
                "Invalid turning approach angle {:.2}deg. Expected range 15deg..=165deg.",
                approach
            ));
        }

        let trailing_clearance_deg = if insert.is_round {
            (180.0 - approach).clamp(45.0, 85.0)
        } else {
            180.0 - approach - insert.included_angle_deg
        };

        let edge_len_mm = insert.edge_len_mm.max(1.0);
        let nose_rad = nose_rad_mm.max(0.0);

        Ok(Self {
            insert,
            hand,
            approach_deg: approach,
            trailing_clearance_deg,
            edge_len_mm,
            nose_rad_mm: nose_rad,
            shank_len_mm: DEFAULT_SHANK_LEN_MM,
        })
    }

    /// Convenience constructor directly from optional tool DSL parameters (`insert`, `hand`, `approach`, `nose_rad`).
    pub fn from_tool_params(
        insert_code: Option<&str>,
        hand_str: Option<&str>,
        approach_deg: Option<f64>,
        nose_rad_mm: f64,
        is_id: bool,
    ) -> Result<Self, String> {
        let insert = match insert_code {
            Some(c) if !c.trim().is_empty() => IsoInsertSpec::parse(c)?,
            _ => {
                if is_id {
                    IsoInsertSpec::default_id_bore()
                } else {
                    IsoInsertSpec::default_od_turn()
                }
            }
        };
        let hand = match hand_str {
            Some(h) if !h.trim().is_empty() => TurningHand::parse(h)?,
            _ => TurningHand::Right,
        };
        Self::from_parts(insert, hand, approach_deg, nose_rad_mm)
    }

    /// Return the nose-circle center `(c_rad, c_z)` corresponding to the programmed imaginary tip
    /// `(tip_rad, tip_z)` for the given `side` (`"od"` / `"id"`) and `headstock`.
    ///
    /// - `Right` (Tip 3 OD / Tip 2 ID on Left headstock): `c_rad = tip_rad + radial_out * R`, `c_z = tip_z - feed_z * R`.
    /// - `Left` (Tip 4 OD / Tip 1 ID on Left headstock): `c_rad = tip_rad + radial_out * R`, `c_z = tip_z - feed_z * R`.
    /// - `Neutral` (Tip 8 OD / Tip 6 ID): `c_rad = tip_rad + radial_out * R`, `c_z = tip_z` (zero Z-shift).
    pub fn nose_center_at(
        &self,
        tip_rad: f64,
        tip_z: f64,
        side: &str,
        headstock: HeadstockSide,
    ) -> (f64, f64) {
        let radial_out = radial_out_sign(side);
        let feed_z = feed_z_sign(self.hand, headstock);
        let r = self.nose_rad_mm;
        let c_rad = tip_rad + radial_out * r;
        let c_z = match self.hand {
            TurningHand::Neutral => tip_z,
            TurningHand::Right | TurningHand::Left => tip_z - feed_z * r,
        };
        (c_rad, c_z)
    }

    /// Return the axial clearance setback (mm) required behind a roughing cut of radial depth
    /// `radial_step_mm` so the trailing cutting edge clears a back wall without gouging.
    pub fn roughing_trailing_clearance_z(&self, radial_step_mm: f64) -> f64 {
        let base = 2.0 * self.nose_rad_mm;
        let radial = radial_step_mm.max(0.0);
        if radial <= 1e-6 {
            return base;
        }
        let trail_deg = self.trailing_clearance_deg.clamp(1.0, 89.0);
        let needed = radial / trail_deg.to_radians().tan();
        base.max(needed)
    }

    /// Build the 2D insert-wedge + holder-shank polygon in **`(rad_mm, z_mm)`** coordinates
    /// for a tool whose programmed tip is at `(tip_rad, tip_z)`.
    pub fn wedge_polygon_at(
        &self,
        tip_rad: f64,
        tip_z: f64,
        side: &str,
        headstock: HeadstockSide,
    ) -> Vec<(f64, f64)> {
        let geom = self.wedge_geometry_at(tip_rad, tip_z, side, headstock, self.nose_rad_mm);
        let mut poly = Vec::with_capacity(16);
        match geom {
            WedgeGeom::Polygonal {
                t_lead,
                p_lead,
                h_lead,
                t_trail,
                p_trail,
                h_trail,
                nose_arc,
            } => {
                poly.push(h_lead);
                poly.push(p_lead);
                poly.push(t_lead);
                poly.extend(nose_arc);
                poly.push(t_trail);
                poly.push(p_trail);
                poly.push(h_trail);
            }
            WedgeGeom::Round {
                arc_pts,
                h_lead,
                h_trail,
            } => {
                poly.push(h_lead);
                poly.extend(arc_pts);
                poly.push(h_trail);
            }
        }
        poly
    }

    fn wedge_geometry_at(
        &self,
        tip_rad: f64,
        tip_z: f64,
        side: &str,
        headstock: HeadstockSide,
        effective_nose_r: f64,
    ) -> WedgeGeom {
        let radial_out = radial_out_sign(side);
        let is_id = radial_out < 0.0;
        let feed_z = feed_z_sign(self.hand, headstock);

        if self.insert.is_round {
            let ins_r = (self.edge_len_mm * 0.5).max(effective_nose_r).max(0.5);
            let c_rad = tip_rad + radial_out * ins_r;
            let c_z = match self.hand {
                TurningHand::Neutral => tip_z,
                TurningHand::Right | TurningHand::Left => tip_z - feed_z * ins_r,
            };
            // Sample the cutting hemisphere facing `-radial_out` from leading side to trailing side.
            let steps = 16usize;
            let mut arc_pts = Vec::with_capacity(steps + 1);
            for i in 0..=steps {
                // phi = 0 -> leading side (+feed_z), phi = PI/2 -> radial tip (-radial_out), phi = PI -> trailing side (-feed_z)
                let phi = PI * (i as f64) / (steps as f64);
                let pr = c_rad - radial_out * ins_r * phi.sin();
                let pz = c_z + feed_z * ins_r * phi.cos();
                arc_pts.push((pr, pz));
            }
            let p_lead = arc_pts[0];
            let p_trail = *arc_pts.last().unwrap();
            let (h_lead, h_trail) = if is_id {
                let shank_r = (c_rad).max(0.0);
                (
                    (shank_r, p_lead.1 - feed_z * self.shank_len_mm),
                    (shank_r, p_trail.1 - feed_z * self.shank_len_mm),
                )
            } else {
                (
                    (p_lead.0 + self.shank_len_mm, p_lead.1),
                    (p_trail.0 + self.shank_len_mm, p_trail.1),
                )
            };
            return WedgeGeom::Round {
                arc_pts,
                h_lead,
                h_trail,
            };
        }

        let r = effective_nose_r.max(0.0);
        let c_rad = tip_rad + radial_out * r;
        let c_z = match self.hand {
            TurningHand::Neutral => tip_z,
            TurningHand::Right | TurningHand::Left => tip_z - feed_z * r,
        };

        let kr = self.approach_deg.to_radians();
        let trail_angle_from_feed = (self.approach_deg + self.insert.included_angle_deg).to_radians();
        let kr_prime = PI - trail_angle_from_feed; // == trailing_clearance_deg in radians

        // Unit vectors along the leading and trailing cutting edges moving away from the nose tip:
        let u_lead = (radial_out * kr.sin(), feed_z * kr.cos());
        let u_trail = (radial_out * kr_prime.sin(), -feed_z * kr_prime.cos());

        // Outward unit normals pointing toward the workpiece material (tangent points on the nose circle):
        let n_lead = (-radial_out * kr.cos(), feed_z * kr.sin());
        let n_trail = (-radial_out * kr_prime.cos(), -feed_z * kr_prime.sin());

        let t_lead = (c_rad + r * n_lead.0, c_z + r * n_lead.1);
        let t_trail = (c_rad + r * n_trail.0, c_z + r * n_trail.1);

        let p_lead = (
            t_lead.0 + self.edge_len_mm * u_lead.0,
            t_lead.1 + self.edge_len_mm * u_lead.1,
        );
        let p_trail = (
            t_trail.0 + self.edge_len_mm * u_trail.0,
            t_trail.1 + self.edge_len_mm * u_trail.1,
        );

        // Sample nose arc between n_lead and n_trail (for polygon completeness)
        let mut nose_arc = Vec::new();
        if r > 1e-6 {
            let a0 = n_lead.0.atan2(n_lead.1);
            let a1 = n_trail.0.atan2(n_trail.1);
            let mut da = a1 - a0;
            while da > PI {
                da -= 2.0 * PI;
            }
            while da < -PI {
                da += 2.0 * PI;
            }
            for k in 1..4 {
                let frac = (k as f64) / 4.0;
                let a = a0 + da * frac;
                nose_arc.push((c_rad + r * a.sin(), c_z + r * a.cos()));
            }
        }

        // Holder shank behind the insert:
        // - OD turning holder extends radially outward (+r) from both insert back corners.
        // - ID boring bar extends axially out the mouth of the bore (-feed_z) staying inside centerline clearance.
        let (h_lead, h_trail) = if is_id {
            let lead_r = p_lead.0.max(0.0);
            let trail_r = p_trail.0.max(0.0);
            (
                (lead_r, p_lead.1 - feed_z * self.shank_len_mm),
                (trail_r, p_trail.1 - feed_z * self.shank_len_mm),
            )
        } else {
            (
                (p_lead.0 + self.shank_len_mm, p_lead.1),
                (p_trail.0 + self.shank_len_mm, p_trail.1),
            )
        };

        WedgeGeom::Polygonal {
            t_lead,
            p_lead,
            h_lead,
            t_trail,
            p_trail,
            h_trail,
            nose_arc,
        }
    }
}

enum WedgeGeom {
    Polygonal {
        t_lead: (f64, f64),
        p_lead: (f64, f64),
        h_lead: (f64, f64),
        t_trail: (f64, f64),
        p_trail: (f64, f64),
        h_trail: (f64, f64),
        nose_arc: Vec<(f64, f64)>,
    },
    Round {
        arc_pts: Vec<(f64, f64)>,
        h_lead: (f64, f64),
        h_trail: (f64, f64),
    },
}

#[inline]
fn radial_out_sign(side: &str) -> f64 {
    if side.eq_ignore_ascii_case("id") {
        -1.0
    } else {
        1.0
    }
}

#[inline]
fn chuck_z_sign(headstock: HeadstockSide) -> f64 {
    match headstock {
        HeadstockSide::Left => -1.0,
        HeadstockSide::Right => 1.0,
    }
}

#[inline]
fn feed_z_sign(hand: TurningHand, headstock: HeadstockSide) -> f64 {
    let chuck = chuck_z_sign(headstock);
    match hand {
        TurningHand::Right | TurningHand::Neutral => chuck,
        TurningHand::Left => -chuck,
    }
}

// ============================================================================
// Profile Accessibility & 2D Insert-Wedge Gouge Verification
// ============================================================================

/// A geometric accessibility or insert/holder collision violation on a turning profile.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AccessibilityViolation {
    /// 0-based index of the violating profile segment (`segments[i] -> segments[i + 1]`).
    pub segment_index: usize,
    /// Classification: `"trailing_clearance"`, `"leading_clearance"`, or `"wedge_overlap"`.
    pub kind: &'static str,
    /// Axial Z coordinate (mm) of the violating wall or collision point.
    pub z_mm: f64,
    /// Radial coordinate (mm) at the violating corner/tip.
    pub rad_mm: f64,
    /// Profile wall/shoulder angle (degrees) measured from the spindle axis.
    pub required_angle_deg: f64,
    /// Available tool cutting-edge clearance angle (degrees).
    pub tool_clearance_deg: f64,
    /// Estimated radial penetration / overlap depth into the finished part (mm).
    pub radial_overlap_mm: f64,
    /// Human-readable explanation suitable for `CNC-L15` diagnostics.
    pub message: String,
    /// Actionable shop-floor fix recommendation.
    pub hint: String,
}

/// A prior cleared relief zone (e.g. from an earlier OD or ID `groove` step or earlier turn)
/// that removes workpiece stock along `[z_lo, z_hi]` down to `rad_mm` (OD) or out to `rad_mm` (ID).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ClearedReliefZone {
    pub z_lo: f64,
    pub z_hi: f64,
    pub rad_mm: f64,
    pub is_id: bool,
}

/// Live workpiece envelope in front of (or overlapping) a sub-profile so mid-shaft turning
/// profiles (e.g. starting at `Ø24mm, Z=-165mm` behind a `Ø32mm` flange) are still checked
/// for back-edge collisions against the real remaining bar & prior turned shoulders.
#[derive(Debug, Clone, Copy)]
pub struct LiveWorkpieceContext<'a> {
    /// Prior turned profile `(rad_mm, z_mm)` already machined earlier in the setup (if any).
    pub prior_profile_pts: &'a [(f64, f64)],
    /// Front face Z of the bar (mm, e.g. `0.0`).
    pub bar_front_z: f64,
    /// Raw bar stock radius (mm) for OD checks.
    pub stock_rad: Option<f64>,
    /// Prior cleared relief zones (e.g. from earlier `groove` ops).
    pub relief_zones: &'a [ClearedReliefZone],
}

/// Check every segment and non-local 2D insert/holder clearance of a turning profile polyline
/// (`segments` in **`(rad_mm, z_mm)`** space) against `tool` and `headstock`.
///
/// - Checks leading-edge approach clearance (`approach_deg`) on rising shoulders.
/// - Checks trailing-edge end-cutting clearance (`trailing_clearance_deg`) on falling recesses/tapers.
/// - Checks 2D insert cutting-edge + holder-shank overlap against the full profile polyline.
pub fn check_turning_profile_accessibility(
    segments: &[(f64, f64)],
    side: &str,
    tool: &TurningToolEnvelope,
    headstock: HeadstockSide,
) -> Vec<AccessibilityViolation> {
    let empty_ctx = LiveWorkpieceContext {
        prior_profile_pts: &[],
        bar_front_z: f64::NEG_INFINITY,
        stock_rad: None,
        relief_zones: &[],
    };
    check_turning_profile_accessibility_with_relief(segments, side, tool, headstock, &empty_ctx)
}

/// Live-workpiece-aware variant of [`check_turning_profile_accessibility`]: checks the turning
/// insert against BOTH the commanded profile AND the real remaining workpiece (prior turned
/// shoulders + raw stock minus prior relief grooves) so mid-shaft profiles behind a flange
/// catch true back-edge clashes while wide relief grooves clear cleanly.
pub fn check_turning_profile_accessibility_with_relief(
    segments: &[(f64, f64)],
    side: &str,
    tool: &TurningToolEnvelope,
    headstock: HeadstockSide,
    live: &LiveWorkpieceContext<'_>,
) -> Vec<AccessibilityViolation> {
    if segments.len() < 2 {
        return Vec::new();
    }

    let radial_out = radial_out_sign(side);
    let is_id = radial_out < 0.0;
    let side_label = if is_id { "ID" } else { "OD" };
    let feed_z = feed_z_sign(tool.hand, headstock);

    // Determine the profile's net axial traversal direction so vertical walls (dz == 0)
    // are oriented consistently regardless of whether the profile is listed front-to-back or back-to-front.
    let net_dz = segments.last().unwrap().1 - segments.first().unwrap().1;
    let prof_z_sign = if net_dz.abs() > 1e-6 {
        net_dz.signum()
    } else {
        chuck_z_sign(headstock)
    };
    let reverse_order = (prof_z_sign * feed_z) < 0.0;

    let mut violations: Vec<AccessibilityViolation> = Vec::new();
    let mut flagged_z: Vec<f64> = Vec::new();

    // Pre-build a sharp-tip clone of the tool for exact uncompensated vertex wedge overlap queries.
    let sharp_tool = TurningToolEnvelope {
        nose_rad_mm: 0.0,
        ..tool.clone()
    };

    // 1. Negative trailing clearance check (impossible holder + insert combination, e.g. SNMG 90° at 95° approach)
    if !tool.insert.is_round && tool.trailing_clearance_deg < -EDGE_ANGLE_TOL_DEG {
        let (r0, z0) = segments[0];
        violations.push(AccessibilityViolation {
            segment_index: 0,
            kind: "trailing_clearance",
            z_mm: z0,
            rad_mm: r0,
            required_angle_deg: 0.0,
            tool_clearance_deg: tool.trailing_clearance_deg,
            radial_overlap_mm: tool.edge_len_mm * (-tool.trailing_clearance_deg).to_radians().sin(),
            message: format!(
                "Insert {} ({:.0}deg included) at {:.1}deg approach has negative trailing clearance ({:.1}deg) and rubs even a straight cylinder.",
                tool.insert.code,
                tool.insert.included_angle_deg,
                tool.approach_deg,
                tool.trailing_clearance_deg
            ),
            hint: format!(
                "Reduce approach angle below {:.0}deg or select a narrower insert angle (e.g. DNMG 55deg or VNMG 35deg).",
                180.0 - tool.insert.included_angle_deg
            ),
        });
        return violations;
    }

    // 2. Per-segment leading & trailing edge clearance angle check
    let seg_count = segments.len() - 1;
    for raw_idx in 0..seg_count {
        let (p0, p1) = if reverse_order {
            (segments[raw_idx + 1], segments[raw_idx])
        } else {
            (segments[raw_idx], segments[raw_idx + 1])
        };

        let dr = p1.0 - p0.0;
        let dz = p1.1 - p0.1;
        if dr.hypot(dz) < 1e-6 {
            continue;
        }

        let dz_f = dz * feed_z; // positive when moving in tool's primary feed direction
        let dr_o = dr * radial_out; // positive when stepping outward toward air/tool; negative when plunging into part

        if dr_o > 1e-4 {
            // Rising shoulder / face facing `-feed_z` -> checked against leading approach_deg
            let seg_angle_deg = dr_o.atan2(dz_f).to_degrees();
            if seg_angle_deg > tool.approach_deg + EDGE_ANGLE_TOL_DEG {
                let corner = p0;
                let overlap = check_insert_wedge_gouge_at_pose(
                    corner.0, corner.1, side, &sharp_tool, segments, headstock,
                )
                .unwrap_or_else(|| {
                    let excess = (seg_angle_deg - tool.approach_deg).clamp(0.0, 90.0);
                    (dr_o.abs()).min(tool.edge_len_mm * excess.to_radians().sin())
                });
                flagged_z.push(corner.1);
                violations.push(AccessibilityViolation {
                    segment_index: raw_idx,
                    kind: "leading_clearance",
                    z_mm: corner.1,
                    rad_mm: corner.0,
                    required_angle_deg: round1(seg_angle_deg),
                    tool_clearance_deg: round1(tool.approach_deg),
                    radial_overlap_mm: round3(overlap),
                    message: format!(
                        "Insert {} ({:.0}deg included, {:.1}deg approach, {}-hand) cannot cut the {:.1}deg {} shoulder at Z{:.2}mm (leading approach {:.1}deg < {:.1}deg required; est. {:.2}mm radial overlap).",
                        tool.insert.code,
                        tool.insert.included_angle_deg,
                        tool.approach_deg,
                        tool.hand.as_str(),
                        seg_angle_deg,
                        side_label,
                        corner.1,
                        tool.approach_deg,
                        seg_angle_deg,
                        overlap
                    ),
                    hint: format!(
                        "Use a holder with approach >= {:.0}deg (e.g. 93deg-95deg PCLNR/MVJNR) or reduce the {} shoulder angle below {:.1}deg.",
                        seg_angle_deg.ceil().min(95.0),
                        side_label,
                        tool.approach_deg
                    ),
                });
            }
        } else if dr_o < -1e-4 {
            // Falling wall / back-taper / recess facing `+feed_z` -> checked against trailing_clearance_deg
            let wall_angle_deg = (-dr_o).atan2(dz_f).to_degrees();
            if wall_angle_deg > tool.trailing_clearance_deg + EDGE_ANGLE_TOL_DEG {
                let bottom = p1;
                // Compute radial overlap at both sharp corner and nose-compensated pose (accounting for live stock & prior relief grooves).
                let sharp_overlap = check_insert_wedge_gouge_at_pose_with_relief(
                    bottom.0, bottom.1, side, &sharp_tool, segments, headstock, live,
                );
                let comp_z = bottom.1 + feed_z * tool.nose_rad_mm;
                let comp_overlap = check_insert_wedge_gouge_at_pose_with_relief(
                    bottom.0, comp_z, side, tool, segments, headstock, live,
                );
                // If an earlier relief groove already cleared this falling wall down to (or past) `bottom.0`
                // AND the insert wedge clears all remaining material on the trailing side, there is no physical clash!
                let wall_cleared_by_relief = live.relief_zones.iter().any(|rz| {
                    if rz.is_id != is_id {
                        return false;
                    }
                    let probe_z = bottom.1 - feed_z * 0.1;
                    let covers_wall = probe_z >= rz.z_lo - 0.15 && probe_z <= rz.z_hi + 0.15;
                    let deep_enough = if is_id {
                        rz.rad_mm >= bottom.0 - 0.15
                    } else {
                        rz.rad_mm <= bottom.0 + 0.15
                    };
                    covers_wall && deep_enough
                });
                if wall_cleared_by_relief && sharp_overlap.is_none() && comp_overlap.is_none() {
                    continue;
                }
                let fallback_overlap = {
                    let drop = dr_o.abs();
                    let trail_rise = tool.edge_len_mm * tool.trailing_clearance_deg.max(0.0).to_radians().sin();
                    (drop - trail_rise * 0.1).max(0.0).min(drop)
                };
                let overlap = comp_overlap
                    .or(sharp_overlap)
                    .unwrap_or(fallback_overlap);

                flagged_z.push(bottom.1);
                let hint = if wall_angle_deg >= 85.0 {
                    format!(
                        "Use a {} grooving tool, start the profile at the bottom of a pre-cut relief groove, or split into opposite-hand passes.",
                        side_label
                    )
                } else if wall_angle_deg <= 52.0 {
                    "Switch to a narrower insert (35° VNMG gives 52° back clearance; 55° DNMG gives 32°), or use a grooving tool.".to_string()
                } else {
                    format!(
                        "Use a {} grooving tool, neutral profiling insert (VNMG neutral: 72.5° clearance), round RCMT insert, or opposite-hand turning.",
                        side_label
                    )
                };

                violations.push(AccessibilityViolation {
                    segment_index: raw_idx,
                    kind: "trailing_clearance",
                    z_mm: bottom.1,
                    rad_mm: bottom.0,
                    required_angle_deg: round1(wall_angle_deg),
                    tool_clearance_deg: round1(tool.trailing_clearance_deg),
                    radial_overlap_mm: round3(overlap),
                    message: format!(
                        "Insert {} ({:.0}deg included, {:.1}deg approach, {}-hand) has only {:.1}deg trailing clearance and cannot cut the {:.1}deg {} wall at Z{:.2}mm (est. {:.2}mm radial insert overlap into part).",
                        tool.insert.code,
                        tool.insert.included_angle_deg,
                        tool.approach_deg,
                        tool.hand.as_str(),
                        tool.trailing_clearance_deg,
                        wall_angle_deg,
                        side_label,
                        bottom.1,
                        overlap
                    ),
                    hint,
                });
            }
        }
    }

    // 3. Non-local 2D insert-wedge + holder-shank overlap check at every vertex & midpoint
    // Catches bosses/flanges separated from the current segment that collide with the insert edge or shank.
    let mut worst_nonlocal: Option<(usize, f64, f64, f64)> = None; // (seg_idx, depth, rad, z)
    for seg_idx in 0..seg_count {
        let a = segments[seg_idx];
        let b = segments[seg_idx + 1];
        for frac in [0.0, 0.5, 1.0] {
            let pr = a.0 + (b.0 - a.0) * frac;
            let pz = a.1 + (b.1 - a.1) * frac;
            if flagged_z.iter().any(|&fz| (fz - pz).abs() < 1.0) {
                continue;
            }
            if let Some(depth) = check_insert_wedge_gouge_at_pose_with_relief(
                pr,
                pz,
                side,
                &sharp_tool,
                segments,
                headstock,
                live,
            ) {
                if depth > 0.10 {
                    let is_worse = worst_nonlocal.is_none_or(|(_, d, _, _)| depth > d);
                    if is_worse {
                        worst_nonlocal = Some((seg_idx, depth, pr, pz));
                    }
                }
            }
        }
    }

    if let Some((seg_idx, depth, pr, pz)) = worst_nonlocal {
        violations.push(AccessibilityViolation {
            segment_index: seg_idx,
            kind: "wedge_overlap",
            z_mm: pz,
            rad_mm: pr,
            required_angle_deg: 90.0,
            tool_clearance_deg: round1(tool.trailing_clearance_deg),
            radial_overlap_mm: round3(depth),
            message: format!(
                "Insert {} + holder shank ({}-hand, {:.1}deg approach, {:.1}deg trailing clearance) collides with {} profile by {:.2}mm radially when cutting at Z{:.2}mm Ø{:.2}mm.",
                tool.insert.code,
                tool.hand.as_str(),
                tool.approach_deg,
                tool.trailing_clearance_deg,
                side_label,
                depth,
                pz,
                pr * 2.0
            ),
            hint: format!(
                "Widen the relief groove to clear the insert's back angle, switch to a narrower profiling insert (e.g. 35° VNMG), or use a {} grooving tool.",
                side_label
            ),
        });
    }

    violations
}

/// Check whether the physical 2D insert cutting edges (leading + trailing) or holder shank
/// at programmed tip pose `(tip_rad, tip_z)` penetrate the finished part solid defined by
/// `profile_pts` (in **`(rad_mm, z_mm)`** space).
///
/// Returns `Some(max_radial_penetration_mm)` if penetration exceeds [`WEDGE_GOUGE_TOL_MM`],
/// or `None` if the insert and holder clear the finished profile.
pub fn check_insert_wedge_gouge_at_pose(
    tip_rad: f64,
    tip_z: f64,
    side: &str,
    tool: &TurningToolEnvelope,
    profile_pts: &[(f64, f64)],
    headstock: HeadstockSide,
) -> Option<f64> {
    let empty_ctx = LiveWorkpieceContext {
        prior_profile_pts: &[],
        bar_front_z: f64::NEG_INFINITY,
        stock_rad: None,
        relief_zones: &[],
    };
    check_insert_wedge_gouge_at_pose_with_relief(
        tip_rad,
        tip_z,
        side,
        tool,
        profile_pts,
        headstock,
        &empty_ctx,
    )
}

#[allow(clippy::too_many_arguments)]
pub fn check_insert_wedge_gouge_at_pose_with_relief(
    tip_rad: f64,
    tip_z: f64,
    side: &str,
    tool: &TurningToolEnvelope,
    profile_pts: &[(f64, f64)],
    headstock: HeadstockSide,
    live: &LiveWorkpieceContext<'_>,
) -> Option<f64> {
    if profile_pts.len() < 2 {
        return None;
    }

    let is_id = side.eq_ignore_ascii_case("id");
    let mut z_min = f64::INFINITY;
    let mut z_max = f64::NEG_INFINITY;
    for &(_, z) in profile_pts {
        if z < z_min {
            z_min = z;
        }
        if z > z_max {
            z_max = z;
        }
    }
    if z_max - z_min <= 2.0 * PROFILE_Z_END_MARGIN_MM {
        return None;
    }

    let z_lo = z_min + PROFILE_Z_END_MARGIN_MM;
    // For OD sub-profiles starting mid-shaft behind the front face (z_max < bar_front_z),
    // extend the collision check window forward to `bar_front_z` so back-edge clashes against
    // real upstream flanges/stock are caught even when the sub-profile starts at the groove bottom!
    let has_front_stock = !is_id && live.bar_front_z.is_finite() && live.bar_front_z > z_max + 0.1;
    let z_hi = if has_front_stock {
        live.bar_front_z - PROFILE_Z_END_MARGIN_MM
    } else {
        z_max - PROFILE_Z_END_MARGIN_MM
    };

    // Collect distinct axial coordinates of profile vertices, upstream prior-profile shoulders,
    // and prior relief groove walls (for exact step-crossing sampling).
    let mut step_zs: Vec<f64> = Vec::with_capacity(
        profile_pts.len() + live.prior_profile_pts.len() + live.relief_zones.len() * 2,
    );
    for &(_, z) in profile_pts {
        if !step_zs.iter().any(|&ez| (ez - z).abs() < 1e-4) {
            step_zs.push(z);
        }
    }
    if has_front_stock {
        for &(_, z) in live.prior_profile_pts {
            if z >= z_max - 0.1 && z <= live.bar_front_z + 0.1 && !step_zs.iter().any(|&ez| (ez - z).abs() < 1e-4) {
                step_zs.push(z);
            }
        }
    }
    for rz in live.relief_zones {
        if rz.is_id == is_id {
            for z in [rz.z_lo, rz.z_hi] {
                if !step_zs.iter().any(|&ez| (ez - z).abs() < 1e-4) {
                    step_zs.push(z);
                }
            }
        }
    }

    let mut max_penetration = 0.0_f64;

    let mut test_point = |qr: f64, qz: f64| {
        if qz <= z_lo || qz >= z_hi {
            return;
        }
        let base_r = if let Some(r) = profile_solid_radius_at_z(profile_pts, qz, is_id) {
            Some(r)
        } else if has_front_stock && qz > z_max - 1e-4 {
            profile_solid_radius_at_z(live.prior_profile_pts, qz, false).or(live.stock_rad)
        } else {
            None
        };
        if let Some(mut part_r) = base_r {
            if !is_id {
                if let Some(sr) = live.stock_rad {
                    part_r = part_r.min(sr);
                }
            }
            for rz in live.relief_zones {
                if rz.is_id == is_id && qz >= rz.z_lo - 1e-4 && qz <= rz.z_hi + 1e-4 {
                    if is_id {
                        part_r = part_r.max(rz.rad_mm);
                    } else {
                        part_r = part_r.min(rz.rad_mm);
                    }
                }
            }
            let pen = if is_id {
                // Bore solid occupies r >= part_r; tool must stay inside r <= part_r
                qr - part_r
            } else {
                // OD solid occupies 0 <= r <= part_r; tool must stay outside r >= part_r
                part_r - qr.max(0.0)
            };
            if pen > max_penetration {
                max_penetration = pen;
            }
        }
    };

    let mut test_segment = |a: (f64, f64), b: (f64, f64)| {
        let len = (b.0 - a.0).hypot(b.1 - a.1);
        if len < 1e-6 {
            test_point(a.0, a.1);
            return;
        }
        // Uniform samples (~0.5 mm spacing, min 8, max 48)
        let n = ((len / 0.5).ceil() as usize).clamp(8, 48);
        for i in 0..=n {
            let t = (i as f64) / (n as f64);
            test_point(a.0 + (b.0 - a.0) * t, a.1 + (b.1 - a.1) * t);
        }
        // Exact crossings just on either side of every profile step Z
        let dz = b.1 - a.1;
        if dz.abs() > 1e-6 {
            for &vz in &step_zs {
                for offset in [-0.02, 0.02] {
                    let target_z = vz + offset;
                    let t = (target_z - a.1) / dz;
                    if t > 0.0 && t < 1.0 {
                        let qr = a.0 + (b.0 - a.0) * t;
                        test_point(qr, target_z);
                    }
                }
            }
        }
    };

    let geom = tool.wedge_geometry_at(tip_rad, tip_z, side, headstock, tool.nose_rad_mm);
    match geom {
        WedgeGeom::Polygonal {
            t_lead,
            p_lead,
            h_lead,
            t_trail,
            p_trail,
            h_trail,
            ..
        } => {
            // Check physical leading edge, trailing edge, and holder-shank boundaries
            test_segment(t_lead, p_lead);
            test_segment(t_trail, p_trail);
            test_segment(p_lead, h_lead);
            test_segment(p_trail, h_trail);
        }
        WedgeGeom::Round {
            arc_pts,
            h_lead,
            h_trail,
        } => {
            for w in arc_pts.windows(2) {
                test_segment(w[0], w[1]);
            }
            if let (Some(&first), Some(&last)) = (arc_pts.first(), arc_pts.last()) {
                test_segment(first, h_lead);
                test_segment(last, h_trail);
            }
        }
    }

    if max_penetration > WEDGE_GOUGE_TOL_MM {
        Some(max_penetration)
    } else {
        None
    }
}

/// Evaluate the finished part boundary radius at axial position `qz` from `profile_pts` (`(rad_mm, z_mm)`).
///
/// Only non-vertical segments (`|z1 - z0| > 1e-6`) define the boundary over an axial interval;
/// at an exact vertex tie between two segments, takes the conservative side (`min` for OD, `max` for ID)
/// so tangent boundary touches never trigger false positives while true step crossings at `vz ± 0.02`
/// always see the full step radius.
fn profile_solid_radius_at_z(profile_pts: &[(f64, f64)], qz: f64, is_id: bool) -> Option<f64> {
    let mut best: Option<f64> = None;
    for w in profile_pts.windows(2) {
        let (r0, z0) = w[0];
        let (r1, z1) = w[1];
        let dz = z1 - z0;
        if dz.abs() < 1e-6 {
            continue;
        }
        let lo = z0.min(z1);
        let hi = z0.max(z1);
        if qz >= lo - 1e-7 && qz <= hi + 1e-7 {
            let t = ((qz - z0) / dz).clamp(0.0, 1.0);
            let r = r0 + (r1 - r0) * t;
            best = Some(match best {
                None => r,
                Some(prev) => {
                    if is_id {
                        prev.max(r)
                    } else {
                        prev.min(r)
                    }
                }
            });
        }
    }
    best
}

// ============================================================================
// Beam Deflection & Chatter Physics
// ============================================================================

/// Engineering mechanics constants for radial cutting-force and beam-deflection estimation.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct MaterialMechanics {
    pub name: &'static str,
    /// Young's modulus $E$ in GPa (`1 GPa = 1000 N/mm²`).
    pub youngs_modulus_gpa: f64,
    /// Specific cutting force $K_c$ in $\text{N/mm}^2$.
    pub specific_cutting_force_n_mm2: f64,
}

/// Resolve elastic modulus and specific cutting force from a ClearNC `material` string.
///
/// Covers Aluminum (6061/7075), Mild/Carbon Steel (EN8/1018/1045), Alloy Steel (4140/4340),
/// Stainless Steel (304/316/17-4), Titanium (Ti-6Al-4V), Brass/Copper/Bronze, Cast Iron,
/// and Engineering Polymers (Acetal/Delrin/Nylon/PEEK).
pub fn material_mechanics(material_str: &str) -> MaterialMechanics {
    let m = material_str.to_ascii_lowercase();
    if m.contains("6061")
        || m.contains("7075")
        || m.contains("2024")
        || m.contains("5052")
        || m.contains("alum")
        || m.contains("al6061")
        || m.contains("al7075")
    {
        MaterialMechanics {
            name: "Aluminum Alloy",
            youngs_modulus_gpa: 69.0,
            specific_cutting_force_n_mm2: 750.0,
        }
    } else if m.contains("ti-6al-4v")
        || m.contains("ti6al4v")
        || m.contains("ti-6")
        || m.contains("titanium")
        || m.contains("grade 5")
    {
        MaterialMechanics {
            name: "Titanium Alloy (Ti-6Al-4V)",
            youngs_modulus_gpa: 114.0,
            specific_cutting_force_n_mm2: 1700.0,
        }
    } else if m.contains("304")
        || m.contains("316")
        || m.contains("17-4")
        || m.contains("stainless")
        || m.contains("ss304")
        || m.contains("ss316")
        || m.contains("303")
        || m.contains("410")
        || m.contains("420")
    {
        MaterialMechanics {
            name: "Stainless Steel",
            youngs_modulus_gpa: 193.0,
            specific_cutting_force_n_mm2: 2400.0,
        }
    } else if m.contains("4140")
        || m.contains("4340")
        || m.contains("8620")
        || m.contains("en24")
        || m.contains("en19")
        || m.contains("chromoly")
        || m.contains("alloy steel")
        || m.contains("tool steel")
        || m.contains("h13")
        || m.contains("d2")
        || m.contains("p20")
    {
        MaterialMechanics {
            name: "Alloy Steel",
            youngs_modulus_gpa: 205.0,
            specific_cutting_force_n_mm2: 2200.0,
        }
    } else if m.contains("cast iron")
        || m.contains("ductile iron")
        || m.contains("grey iron")
        || m.contains("gray iron")
        || m.contains("gg25")
        || m.contains("ggg")
    {
        MaterialMechanics {
            name: "Cast Iron",
            youngs_modulus_gpa: 120.0,
            specific_cutting_force_n_mm2: 1250.0,
        }
    } else if m.contains("brass")
        || m.contains("c360")
        || m.contains("copper")
        || m.contains("c110")
        || m.contains("bronze")
    {
        MaterialMechanics {
            name: "Brass / Copper Alloy",
            youngs_modulus_gpa: 105.0,
            specific_cutting_force_n_mm2: 900.0,
        }
    } else if m.contains("acetal")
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
        MaterialMechanics {
            name: "Engineering Polymer (Acetal/Delrin)",
            youngs_modulus_gpa: 3.1,
            specific_cutting_force_n_mm2: 180.0,
        }
    } else {
        // EN8, 1018, 1045, C45, S45C, A36, E250, IS2062, mild/carbon steel default
        MaterialMechanics {
            name: "Carbon / Mild Steel",
            youngs_modulus_gpa: 205.0,
            specific_cutting_force_n_mm2: 1900.0,
        }
    }
}

/// Returns `true` for ductile low-carbon (< 0.25% C) structural/mild steels
/// (`E250`, `IS2062`, `1018`, `1020`, `A36`, `S235`, `S275`, `SS400`, `mild steel`)
/// that form long stringy/gummy ribbons under thin-feed HSS drilling (unlike medium-carbon
/// `EN8` / `1045` / `C45` which break chips cleanly).
pub fn is_low_carbon_gummy_steel(material_str: &str) -> bool {
    let m = material_str.to_ascii_lowercase();
    m.contains("e250")
        || m.contains("is2062")
        || m.contains("is 2062")
        || m.contains("1018")
        || m.contains("1020")
        || m.contains("1010")
        || m.contains("1015")
        || m.contains("1022")
        || m.contains("a36")
        || m.contains("s235")
        || m.contains("s275")
        || m.contains("ss400")
        || m.contains("st37")
        || m.contains("mild")
}

/// Evaluated Euler-Bernoulli radial deflection and slenderness ($L/D$) result for a lathe workpiece.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct BeamDeflectionResult {
    pub overhang_mm: f64,
    pub eff_od_mm: f64,
    pub bore_mm: f64,
    pub ld_ratio: f64,
    pub radial_force_n: f64,
    pub deflection_mm: f64,
    pub tailstock_supported: bool,
}

/// Deflection under a point load on a fixed–pinned beam (chuck jaws fixed, tailstock centre
/// pinned), as a fraction of the worst case along the span. `u` is the load position from the
/// jaws as a fraction of the span: $\delta(u) \propto u^3 (1-u)^2 (4-u)$, zero at both supports and
/// 1.0 at $u = 2 - \sqrt{2} \approx 0.586$.
pub fn tailstock_compliance_scale(u: f64) -> f64 {
    let u = u.clamp(0.0, 1.0);
    let shape = |u: f64| u.powi(3) * (1.0 - u).powi(2) * (4.0 - u);
    let peak = shape(2.0 - std::f64::consts::SQRT_2);
    (shape(u) / peak).clamp(0.0, 1.0)
}

/// Evaluate radial push-off deflection and overhang $L/D$ ratio for a rotating bar/tube on a lathe:
/// - $I = \pi (D^4 - d^4) / 64$ ($\text{mm}^4$)
/// - $F_r = 0.35 \cdot K_c \cdot a_p \cdot f$ ($\text{N}$)
/// - $\delta_{\text{cantilever}} = F_r L^3 / (3 E I)$ ($\text{mm}$), reduced by $10\times$ when `tailstock_supported`.
pub fn evaluate_lathe_beam_deflection(
    overhang_mm: f64,
    eff_od_mm: f64,
    bore_mm: f64,
    doc_mm: f64,
    feed_mm_rev: f64,
    material: &MaterialMechanics,
    tailstock_supported: bool,
) -> BeamDeflectionResult {
    let l = overhang_mm.max(0.0);
    let d_od = eff_od_mm.max(0.5);
    let d_id = bore_mm.clamp(0.0, d_od * 0.95);
    let ld_ratio = l / d_od;

    let inertia_mm4 = (PI * (d_od.powi(4) - d_id.powi(4)) / 64.0).max(1e-6);
    let radial_force_n = 0.35 * material.specific_cutting_force_n_mm2 * doc_mm.max(0.0) * feed_mm_rev.max(0.0);
    let e_mpa = (material.youngs_modulus_gpa * 1000.0).max(1.0);

    let cantilever_deflection = (radial_force_n * l.powi(3)) / (3.0 * e_mpa * inertia_mm4);
    let deflection_mm = if tailstock_supported {
        cantilever_deflection / 10.0
    } else {
        cantilever_deflection
    };

    BeamDeflectionResult {
        overhang_mm: l,
        eff_od_mm: d_od,
        bore_mm: d_id,
        ld_ratio,
        radial_force_n,
        deflection_mm,
        tailstock_supported,
    }
}

// ============================================================================
// Blind-Hole Tap & Drill Point-Cone Geometry
// ============================================================================

/// Axial length (mm) of a twist drill's conical tip: $h = D / (2 \tan(\theta / 2))$.
///
/// For a standard 118° twist drill, $h \approx 0.3004 \cdot D$.
/// Returns `0.0` for flat-bottom drills (`tip_angle_deg >= 179.9`).
pub fn drill_point_cone_mm(dia_mm: f64, tip_angle_deg: f64) -> f64 {
    let d = dia_mm.max(0.0);
    if d <= 0.0 || tip_angle_deg >= 179.9 {
        return 0.0;
    }
    let half_rad = (tip_angle_deg.clamp(1.0, 179.9) * 0.5).to_radians();
    d / (2.0 * half_rad.tan())
}

/// Check blind-hole cylindrical pilot drill depth against a tap's required thread + lead depth.
///
/// - Cylindrical full-diameter drill depth = `drill_depth_mm - drill_point_cone_mm(drill_dia_mm, drill_angle_deg)`.
/// - Required cylindrical depth = `tap_depth_mm + lead_threads * pitch_mm`.
/// - Returns `Ok(remaining_clearance_mm)` when `cyl_depth >= required_cyl`,
///   or `Err(shortfall_mm)` (positive shortfall in mm) when the tap chamfer encroaches past the cylindrical wall.
pub fn blind_tap_clearance_check(
    drill_depth_mm: f64,
    drill_dia_mm: f64,
    drill_angle_deg: f64,
    tap_depth_mm: f64,
    pitch_mm: f64,
    lead_threads: f64,
) -> Result<f64, f64> {
    let cone = drill_point_cone_mm(drill_dia_mm, drill_angle_deg);
    let cyl_depth = drill_depth_mm - cone;
    let required_cyl = tap_depth_mm + lead_threads.max(0.0) * pitch_mm.max(0.0);
    let clearance = cyl_depth - required_cyl;
    if clearance >= 0.0 {
        Ok(clearance)
    } else {
        Err(-clearance)
    }
}

#[inline]
fn round1(v: f64) -> f64 {
    (v * 10.0).round() / 10.0
}

#[inline]
fn round3(v: f64) -> f64 {
    (v * 1000.0).round() / 1000.0
}

// ============================================================================
// Cutting-Load, Spindle Power, Surface Finish & Milling Clearance Physics
// ============================================================================

/// Material-aware recommended cutting-parameter envelope for Tier 2 warnings.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct MaterialCuttingEnvelope {
    pub name: &'static str,
    pub specific_cutting_force_n_mm2: f64,
    /// Recommended carbide turning surface speed range `(min, max)` in m/min.
    pub turn_vc_m_min: (f64, f64),
    /// Soft warning ceiling for standard turning roughing feed (mm/rev).
    pub turn_feed_rough_max: f64,
    /// Soft warning ceiling for standard turning finishing feed (mm/rev).
    pub turn_feed_finish_max: f64,
    /// Recommended carbide milling surface speed range `(min, max)` in m/min.
    pub mill_vc_m_min: (f64, f64),
    /// Recommended milling chip-load per tooth as a fraction of cutter diameter `(min_ratio, max_ratio)`.
    pub mill_fz_dia_ratio: (f64, f64),
    /// True for work-hardening alloys (stainless, titanium) where rubbing/tiny chip load is hazardous.
    pub work_hardening: bool,
}

/// Resolve material-aware carbide cutting-parameter bands from a ClearNC `material` string.
pub fn material_cutting_envelope(material_str: &str) -> MaterialCuttingEnvelope {
    let mech = material_mechanics(material_str);
    match mech.name {
        "Aluminum Alloy" => MaterialCuttingEnvelope {
            name: mech.name,
            specific_cutting_force_n_mm2: mech.specific_cutting_force_n_mm2,
            turn_vc_m_min: (80.0, 950.0),
            turn_feed_rough_max: 0.75,
            turn_feed_finish_max: 0.40,
            mill_vc_m_min: (60.0, 1200.0),
            mill_fz_dia_ratio: (0.001, 0.045),
            work_hardening: false,
        },
        "Titanium Alloy (Ti-6Al-4V)" => MaterialCuttingEnvelope {
            name: mech.name,
            specific_cutting_force_n_mm2: mech.specific_cutting_force_n_mm2,
            turn_vc_m_min: (20.0, 120.0),
            turn_feed_rough_max: 0.40,
            turn_feed_finish_max: 0.25,
            mill_vc_m_min: (18.0, 110.0),
            mill_fz_dia_ratio: (0.0025, 0.020),
            work_hardening: true,
        },
        "Stainless Steel" => MaterialCuttingEnvelope {
            name: mech.name,
            specific_cutting_force_n_mm2: mech.specific_cutting_force_n_mm2,
            turn_vc_m_min: (40.0, 260.0),
            turn_feed_rough_max: 0.50,
            turn_feed_finish_max: 0.30,
            mill_vc_m_min: (35.0, 240.0),
            mill_fz_dia_ratio: (0.0025, 0.025),
            work_hardening: true,
        },
        "Alloy Steel" => MaterialCuttingEnvelope {
            name: mech.name,
            specific_cutting_force_n_mm2: mech.specific_cutting_force_n_mm2,
            turn_vc_m_min: (50.0, 340.0),
            turn_feed_rough_max: 0.60,
            turn_feed_finish_max: 0.35,
            mill_vc_m_min: (40.0, 320.0),
            mill_fz_dia_ratio: (0.0015, 0.030),
            work_hardening: false,
        },
        "Cast Iron" => MaterialCuttingEnvelope {
            name: mech.name,
            specific_cutting_force_n_mm2: mech.specific_cutting_force_n_mm2,
            turn_vc_m_min: (60.0, 380.0),
            turn_feed_rough_max: 0.65,
            turn_feed_finish_max: 0.35,
            mill_vc_m_min: (50.0, 360.0),
            mill_fz_dia_ratio: (0.0015, 0.035),
            work_hardening: false,
        },
        "Brass / Copper Alloy" => MaterialCuttingEnvelope {
            name: mech.name,
            specific_cutting_force_n_mm2: mech.specific_cutting_force_n_mm2,
            turn_vc_m_min: (80.0, 750.0),
            turn_feed_rough_max: 0.70,
            turn_feed_finish_max: 0.40,
            mill_vc_m_min: (60.0, 800.0),
            mill_fz_dia_ratio: (0.001, 0.040),
            work_hardening: false,
        },
        "Engineering Polymer (Acetal/Delrin)" => MaterialCuttingEnvelope {
            name: mech.name,
            specific_cutting_force_n_mm2: mech.specific_cutting_force_n_mm2,
            turn_vc_m_min: (60.0, 700.0),
            turn_feed_rough_max: 0.85,
            turn_feed_finish_max: 0.45,
            mill_vc_m_min: (50.0, 900.0),
            mill_fz_dia_ratio: (0.001, 0.055),
            work_hardening: false,
        },
        _ => MaterialCuttingEnvelope {
            name: mech.name,
            specific_cutting_force_n_mm2: mech.specific_cutting_force_n_mm2,
            turn_vc_m_min: (60.0, 400.0),
            turn_feed_rough_max: 0.65,
            turn_feed_finish_max: 0.35,
            mill_vc_m_min: (45.0, 380.0),
            mill_fz_dia_ratio: (0.0015, 0.032),
            work_hardening: false,
        },
    }
}

/// Unified milling chip-load operating window and diagnostic safety thresholds (mm/tooth).
///
/// Single source of truth shared between `process_health` (Load & Health optimal band)
/// and `validator` (`CNC-M14` work-hardening rubbing and aggressive chip-load checks).
///
/// Invariant: `diag_rubbing_min < opt_min * 0.97` and `diag_aggressive_max > opt_max * 1.38`,
/// guaranteeing that any feed inside Load & Health's green optimal window (including presets)
/// never triggers a conflicting `CNC-M14` chip-load warning.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct MillingChipLoadBounds {
    /// Shop-floor optimal green window lower bound (mm/tooth).
    pub opt_min: f64,
    /// Shop-floor optimal green window upper bound (mm/tooth).
    pub opt_max: f64,
    /// Work-hardening rubbing warning threshold (mm/tooth).
    pub diag_rubbing_min: f64,
    /// Aggressive chip-load warning threshold (mm/tooth).
    pub diag_aggressive_max: f64,
}

/// Default flute count when a milling/drilling tool definition omits `flutes`.
pub fn default_milling_flutes(op_kind: &str) -> f64 {
    if matches!(op_kind, "drill" | "spot_drill" | "countersink") {
        2.0
    } else {
        3.0
    }
}

/// Compute unified milling chip-load optimal window and diagnostic thresholds (mm/tooth)
/// for a given material cutting envelope, operation kind, tool type, and cutter diameter.
pub fn milling_chip_load_bounds_for_envelope(
    env: &MaterialCuttingEnvelope,
    op_kind: &str,
    tool_type: &str,
    tdia_mm: f64,
) -> MillingChipLoadBounds {
    let d = tdia_mm.max(1.0);
    let is_solid_endmill_type = matches!(
        tool_type,
        "flat_end_mill"
            | "flat_endmill"
            | "roughing_end_mill"
            | "roughing_endmill"
            | "bull_nose_end_mill"
            | "bullnose_end_mill"
            | "bullnose_endmill"
            | "ball_end_mill"
            | "ball_endmill"
            | "end_mill"
    );
    let is_face_mill = (op_kind == "face_mill" && !is_solid_endmill_type)
        || matches!(tool_type, "face_mill" | "shell_mill" | "fly_cutter");
    let is_thread_mill = op_kind == "thread_mill" || tool_type == "thread_mill";

    let (opt_min, opt_max) = if is_thread_mill {
        crate::thread_mill::thread_mill_fz_window(env.name, d)
    } else if is_face_mill {
        // Indexable face mills are governed by insert edge geometry, not cutter body diameter.
        match env.name {
            "Aluminum Alloy"
            | "Brass / Copper Alloy"
            | "Engineering Polymer (Acetal/Delrin)" => (0.05, 0.18),
            "Stainless Steel" => (0.05, 0.15),
            "Titanium Alloy (Ti-6Al-4V)" => (0.05, 0.12),
            "Alloy Steel" => (0.05, 0.14),
            _ => (0.06, 0.16),
        }
    } else {
        let is_finish = matches!(
            op_kind,
            "profile_outside" | "profile_inside" | "surface_finish" | "chamfer" | "edge_break"
        );
        let (r_min, r_max) = match env.name {
            "Aluminum Alloy"
            | "Brass / Copper Alloy"
            | "Engineering Polymer (Acetal/Delrin)" => (0.0035, 0.012),
            "Stainless Steel" => (0.0028, 0.0070),
            "Titanium Alloy (Ti-6Al-4V)" => (0.0025, 0.0060),
            "Alloy Steel" => (0.0025, 0.0075),
            _ => (0.0030, 0.0090),
        };
        let scale = if is_finish { 0.80 } else { 1.0 };
        let f_min = (r_min * d * scale).clamp(0.015, 0.08);
        let f_max = (r_max * d * scale).clamp(f_min + 0.025, 0.18);
        (f_min, f_max)
    };

    // Keep rubbing warning strictly below Load & Health's green lower band (opt_min * 0.97)
    // with rounding headroom, while still scaling down for micro-diameter end mills.
    let diag_rubbing_min = (opt_min * 0.80).min(env.mill_fz_dia_ratio.0 * tdia_mm.max(0.5));

    // Keep aggressive chip-load warning strictly above Load & Health's risk band (opt_max * 1.38)
    // while preventing uncapped linear blow-up on large-diameter face mills / end mills.
    let diag_aggressive_max = if is_face_mill {
        (opt_max * 2.0).max(0.24)
    } else {
        (env.mill_fz_dia_ratio.1 * d)
            .clamp(opt_max * 1.6, opt_max * 2.5)
            .max(0.06)
    };

    MillingChipLoadBounds {
        opt_min,
        opt_max,
        diag_rubbing_min,
        diag_aggressive_max,
    }
}

/// Resolve unified milling chip-load bounds directly from a ClearNC `material` string.
pub fn milling_chip_load_bounds(
    material_str: &str,
    op_kind: &str,
    tool_type: &str,
    tdia_mm: f64,
) -> MillingChipLoadBounds {
    let env = material_cutting_envelope(material_str);
    milling_chip_load_bounds_for_envelope(&env, op_kind, tool_type, tdia_mm)
}

/// Estimate required lathe spindle power (kW): $P = (K_c \cdot a_p \cdot f \cdot V_c) / (60{,}000 \cdot \eta)$.
pub fn estimate_turning_power_kw(
    kc_n_mm2: f64,
    doc_mm: f64,
    feed_mm_rev: f64,
    vc_m_min: f64,
    efficiency: f64,
) -> f64 {
    let eff = efficiency.clamp(0.4, 1.0);
    (kc_n_mm2.max(0.0) * doc_mm.max(0.0) * feed_mm_rev.max(0.0) * vc_m_min.max(0.0))
        / (60_000.0 * eff)
}

/// Estimate required milling spindle power (kW): $P = (K_c \cdot a_p \cdot a_e \cdot V_f) / (60 \times 10^6 \cdot \eta)$.
pub fn estimate_milling_power_kw(
    kc_n_mm2: f64,
    ap_mm: f64,
    ae_mm: f64,
    vf_mm_min: f64,
    efficiency: f64,
) -> f64 {
    let eff = efficiency.clamp(0.4, 1.0);
    (kc_n_mm2.max(0.0) * ap_mm.max(0.0) * ae_mm.max(0.0) * vf_mm_min.max(0.0))
        / (60_000_000.0 * eff)
}

/// Estimate required rigid-tapping spindle motor power (kW) and volumetric MRR (cm³/min)
/// for cutting an ISO 60° internal metric thread into a pre-drilled minor-diameter pilot hole.
///
/// Geometry:
/// - ISO minor diameter $D_1 = D - 1.082532 P$, mean thread diameter $D_m = D - 0.541266 P$.
/// - Axial trapezoidal 60° thread groove area:
///   $A_{\text{groove}} = \frac{0.75 P + 0.125 P}{2} \cdot 0.541266 P = 0.236804 P^2$.
/// - Volume removed per revolution: $V_{\text{rev}} = \pi D_m A_{\text{groove}}$ ($\text{mm}^3/\text{rev}$).
/// - $\text{MRR} = V_{\text{rev}} \cdot N / 1000$ ($\text{cm}^3/\text{min}$).
/// - Cutting power includes a 1.85× tapping factor (`K_tap`) accounting for thin-chip Kienzle
///   size effect on chamfer teeth, flank/land friction, and flute chip-evacuation drag:
///   $P_{\text{kW}} = (K_c \cdot K_{\text{tap}} \cdot V_{\text{rev}} \cdot N) / (60 \times 10^6 \cdot \eta)$.
pub fn estimate_tapping_power_and_mrr(
    kc_n_mm2: f64,
    major_dia_mm: f64,
    pitch_mm: f64,
    rpm: f64,
    efficiency: f64,
) -> (f64, f64) {
    const TAP_FRICTION_FACTOR: f64 = 1.85;
    let eff = efficiency.clamp(0.4, 1.0);
    let d = major_dia_mm.max(0.5);
    let p = pitch_mm.max(0.2);
    let n = rpm.max(0.0);
    let d_mean = (d - 0.541266 * p).max(d * 0.5);
    let groove_area_mm2 = 0.236804 * p * p;
    let vol_per_rev_mm3 = std::f64::consts::PI * d_mean * groove_area_mm2;
    let mrr_cm3_min = (vol_per_rev_mm3 * n) / 1000.0;
    let power_kw =
        (kc_n_mm2.max(0.0) * TAP_FRICTION_FACTOR * vol_per_rev_mm3 * n) / (60_000_000.0 * eff);
    (power_kw, mrr_cm3_min)
}

/// Theoretical turned surface roughness $R_a$ in micrometers: $R_a \approx \frac{f^2}{32 r_\varepsilon} \times 1000$.
pub fn theoretical_turning_ra_um(feed_mm_rev: f64, nose_rad_mm: f64) -> f64 {
    if nose_rad_mm <= 1e-4 {
        return 0.0;
    }
    ((feed_mm_rev.max(0.0).powi(2)) / (32.0 * nose_rad_mm)) * 1000.0
}

/// Chamfer mill cone collision evaluation for an edge chamfer at `edge_z` with optional floor/wall obstacles.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ChamferClearanceResult {
    /// Axial Z coordinate of the chamfer mill's bottom tip (mm).
    pub tip_z_mm: f64,
    /// Required radial distance from the chamfered edge to the tool center (mm).
    pub tool_center_offset_mm: f64,
    /// Maximum cone radius of the chamfer mill (mm).
    pub major_rad_mm: f64,
    /// Axial penetration into a floor below (mm), if colliding (`> 0`).
    pub floor_penetration_mm: f64,
    /// Radial penetration of the upper cone into an adjacent vertical wall (mm), if colliding (`> 0`).
    pub wall_penetration_mm: f64,
}

/// Evaluate chamfer mill tip-to-floor and upper-cone-to-wall clearance.
///
/// For a chamfer mill with included angle $\theta$ (typically `90°`), flat tip diameter `tip_dia_mm`,
/// major diameter `major_dia_mm`, chamfer width `chamfer_size_mm`, and extra tip immersion `tip_offset_mm`:
/// - `tip_z = edge_z - chamfer_size - tip_offset`
/// - `tool_center_offset = tip_dia/2 + tip_offset * tan(theta/2)` (measured outward from the chamfered edge)
/// - `major_rad = major_dia / 2`
/// - If an adjacent vertical wall sits at `wall_clearance_from_edge_mm` away from the edge (e.g., inside a
///   pocket or adjacent to a boss) and rises higher than `edge_z`, the cone collides if
///   `tool_center_offset + major_rad_at_wall > wall_clearance_from_edge_mm` (for outer side) or
///   `major_rad > wall_clearance_from_edge_mm` (for tight slot/hole).
pub fn evaluate_chamfer_cone_clearance(
    edge_z_mm: f64,
    chamfer_size_mm: f64,
    tip_offset_mm: f64,
    tip_dia_mm: f64,
    major_dia_mm: f64,
    included_angle_deg: f64,
    floor_z_below_mm: Option<f64>,
    adjacent_wall_gap_mm: Option<f64>,
) -> ChamferClearanceResult {
    let half_rad = (included_angle_deg.clamp(10.0, 170.0) * 0.5).to_radians();
    let tan_half = half_rad.tan();
    let c_size = chamfer_size_mm.max(0.0);
    let t_off = tip_offset_mm.max(0.0);
    let tip_r = (tip_dia_mm.max(0.0)) * 0.5;
    let major_r = (major_dia_mm.max(tip_dia_mm.max(0.1))) * 0.5;

    let tip_z_mm = edge_z_mm - c_size - t_off;
    let tool_center_offset_mm = (tip_r + t_off * tan_half).min(major_r);

    let floor_penetration_mm = match floor_z_below_mm {
        Some(fz) if tip_z_mm < fz - 1e-4 => fz - tip_z_mm,
        _ => 0.0,
    };

    // If an adjacent vertical wall rises above `edge_z` at distance `gap` from the chamfered edge
    // on the same side as the tool center, the cutter cone reaches `tool_center_offset + major_r`
    // across the gap (or `2 * major_r` inside a narrow slot/pocket).
    let wall_penetration_mm = match adjacent_wall_gap_mm {
        Some(gap) => {
            let tool_reach_from_edge = tool_center_offset_mm + major_r;
            if tool_reach_from_edge > gap + 1e-4 {
                tool_reach_from_edge - gap
            } else {
                0.0
            }
        }
        None => 0.0,
    };

    ChamferClearanceResult {
        tip_z_mm,
        tool_center_offset_mm,
        major_rad_mm: major_r,
        floor_penetration_mm,
        wall_penetration_mm,
    }
}

/// Stepped tool-holder stage for 3-axis and 5-axis radial clearance verification.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SteppedHolderStage {
    /// Outer diameter of this holder/collet/arbor stage (mm).
    pub dia_mm: f64,
    /// Axial height of the bottom of this stage measured upward from the tool cutting tip (mm).
    pub z_from_tip_mm: f64,
}

/// Check whether any stepped holder stage collides radially with a surrounding wall or nearby obstacle.
///
/// `immersion_mm` is the vertical distance from the tool tip up to the top of the surrounding wall/boss/jaw.
/// `min_radial_clearance_mm` is the minimum horizontal distance from the tool centerline to the obstacle wall.
/// Returns `Some((stage, radial_penetration_mm))` for the worst colliding stage.
pub fn check_stepped_holder_radial_clearance(
    stages: &[SteppedHolderStage],
    immersion_mm: f64,
    min_radial_clearance_mm: f64,
) -> Option<(SteppedHolderStage, f64)> {
    let mut worst: Option<(SteppedHolderStage, f64)> = None;
    for &st in stages {
        if st.z_from_tip_mm < immersion_mm - 1e-4 {
            let pen = st.dia_mm * 0.5 - min_radial_clearance_mm;
            if pen > 1e-3 && worst.map_or(true, |(_, wp)| pen > wp) {
                worst = Some((st, pen));
            }
        }
    }
    worst
}

/// Transform a workpiece bounding box `(x_min..x_max, y_min..y_max, z_min..z_max)` by a 5-axis
/// rotary tilt `(a_deg, b_deg, c_deg)` (using ClearNC's `Rz(C) * Ry(B) * Rx(A)` convention) and
/// return the resulting machine-frame axis spans `(span_x_mm, span_y_mm, span_z_mm)`.
pub fn tilted_bbox_machine_span(
    x_min: f64,
    x_max: f64,
    y_min: f64,
    y_max: f64,
    z_min: f64,
    z_max: f64,
    a_deg: f64,
    b_deg: f64,
    c_deg: f64,
) -> (f64, f64, f64) {
    let (sa, ca) = a_deg.to_radians().sin_cos();
    let (sb, cb) = b_deg.to_radians().sin_cos();
    let (sc, cc) = c_deg.to_radians().sin_cos();

    let mut mx_min = f64::INFINITY;
    let mut mx_max = f64::NEG_INFINITY;
    let mut my_min = f64::INFINITY;
    let mut my_max = f64::NEG_INFINITY;
    let mut mz_min = f64::INFINITY;
    let mut mz_max = f64::NEG_INFINITY;

    for &x in &[x_min, x_max] {
        for &y in &[y_min, y_max] {
            for &z in &[z_min, z_max] {
                // Rx(A)
                let y1 = ca * y - sa * z;
                let z1 = sa * y + ca * z;
                let x1 = x;
                // Ry(B)
                let x2 = cb * x1 + sb * z1;
                let z2 = -sb * x1 + cb * z1;
                let y2 = y1;
                // Rz(C)
                let x3 = cc * x2 - sc * y2;
                let y3 = sc * x2 + cc * y2;
                let z3 = z2;

                mx_min = mx_min.min(x3);
                mx_max = mx_max.max(x3);
                my_min = my_min.min(y3);
                my_max = my_max.max(y3);
                mz_min = mz_min.min(z3);
                mz_max = mz_max.max(z3);
            }
        }
    }

    ((mx_max - mx_min).max(0.0), (my_max - my_min).max(0.0), (mz_max - mz_min).max(0.0))
}

// ============================================================================
// Turning Stock Geometry (Round Bar, Tube & Hexagonal Bar Stock)
// ============================================================================

/// Resolved turning/mill-turn bar stock geometry shared across compiler, validator,
/// simulator, G-code verifier, and process health.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TurningStockSpec {
    /// True when `stock { form: hex_bar, ... }` is declared.
    pub is_hex_bar: bool,
    /// True when `stock { form: round_blank | plate_blank | disc, ... }` is declared
    /// (a short circular blank cut from plate/sawing rather than continuous bar stock).
    pub is_round_blank: bool,
    /// True when `stock { form: tube, ... }` is declared (hollow bar / pipe blank).
    pub is_tube: bool,
    /// Flat-to-flat width (`AF`) in mm for `hex_bar`; equals `envelope_dia_mm` for round stock.
    pub across_flats_mm: f64,
    /// Circumscribed rotating outer envelope diameter (`AC`) in mm:
    /// `(2 / sqrt(3)) * AF` for `hex_bar`, or `dia`/`od` for round bar / tube / blank.
    pub envelope_dia_mm: f64,
    /// Bending-stiffness equivalent round diameter (`D_eq`) in mm having the same area moment
    /// of inertia as a regular hexagon: `D_eq = AF * (20 * sqrt(3) / (9 * pi))^(1/4) ≈ 1.0521 * AF`.
    /// Equals `envelope_dia_mm` for round stock.
    pub stiffness_eq_dia_mm: f64,
    /// True if an explicit positive size (`across_flats`, `across_corners`, `dia`, or `od`) was declared.
    pub has_explicit_size: bool,
}

impl TurningStockSpec {
    /// Canonical ClearNC stock form label for turning simulation and setup cards.
    pub fn canonical_form_str(&self) -> &'static str {
        if self.is_hex_bar {
            "hex_bar"
        } else if self.is_round_blank {
            "round_blank"
        } else if self.is_tube {
            "tube"
        } else {
            "round_bar"
        }
    }
}

/// True when `form` denotes a plate-cut circular blank / disc (`round_blank`, `plate_blank`, `disc`).
#[inline]
pub fn is_round_blank_form(form: &str) -> bool {
    matches!(form, "round_blank" | "plate_blank" | "disc" | "flange_blank")
}

/// Exact circumscribed across-corners diameter (`AC`) from across-flats (`AF`) for a regular hexagon.
#[inline]
pub fn hex_across_corners_from_af(across_flats_mm: f64) -> f64 {
    (2.0 / 3.0_f64.sqrt()) * across_flats_mm
}

/// Exact across-flats width (`AF`) from across-corners (`AC`) for a regular hexagon.
#[inline]
pub fn hex_across_flats_from_ac(across_corners_mm: f64) -> f64 {
    across_corners_mm * (3.0_f64.sqrt() * 0.5)
}

/// Exact bending-stiffness equivalent round diameter (`D_eq`) from across-flats (`AF`)
/// for a regular hexagon: `I_hex = (5*sqrt(3)/144) * AF^4 = (pi/64) * D_eq^4`.
#[inline]
pub fn hex_stiffness_eq_dia_from_af(across_flats_mm: f64) -> f64 {
    let factor = ((20.0 * 3.0_f64.sqrt()) / (9.0 * PI)).powf(0.25);
    across_flats_mm * factor
}

/// Exact radial boundary `r_hex(theta)` of a regular hexagon with flat radius `flat_r = AF / 2`.
/// Flats occur at `theta = k * pi/3 + pi/6` (`r = flat_r`), corners at `theta = k * pi/3` (`r = AC/2`).
#[inline]
pub fn hex_radius_at_angle(theta: f64, flat_r: f64) -> f64 {
    let sector = PI / 3.0;
    let delta = theta.rem_euclid(sector) - (PI / 6.0);
    flat_r / delta.cos().max(1e-6)
}

#[inline]
fn stock_len_or_dia(v: Option<&EvalVal>) -> Option<f64> {
    let q = v?.as_qty()?;
    if matches!(
        q.dimension,
        crate::units::Dimension::Length | crate::units::Dimension::Diameter
    ) {
        Some(q.value)
    } else {
        None
    }
}

/// Resolve raw turning/mill-turn stock geometry (supporting `round_bar`, `round_blank`/`disc`/`plate_blank`,
/// `tube`, and `hex_bar`) into a single source of truth for clearances, roughing start, beam stiffness, and simulation.
pub fn resolve_turning_stock(
    stock: &HashMap<String, EvalVal>,
    default_dia: f64,
) -> TurningStockSpec {
    let form = stock.get("form").and_then(EvalVal::as_str).unwrap_or("");
    let is_hex_bar = form == "hex_bar";
    let is_round_blank = is_round_blank_form(form);
    let is_tube = form == "tube";
    let af = stock_len_or_dia(stock.get("across_flats")).filter(|&v| v > 0.0);
    let ac = stock_len_or_dia(stock.get("across_corners")).filter(|&v| v > 0.0);
    let dia = stock_len_or_dia(stock.get("dia"))
        .or_else(|| stock_len_or_dia(stock.get("od")))
        .filter(|&v| v > 0.0);

    if is_hex_bar {
        if let Some(af_mm) = af {
            let env = hex_across_corners_from_af(af_mm);
            TurningStockSpec {
                is_hex_bar: true,
                is_round_blank: false,
                is_tube: false,
                across_flats_mm: af_mm,
                envelope_dia_mm: env,
                stiffness_eq_dia_mm: hex_stiffness_eq_dia_from_af(af_mm),
                has_explicit_size: true,
            }
        } else if let Some(ac_mm) = ac.or(dia) {
            let af_mm = hex_across_flats_from_ac(ac_mm);
            TurningStockSpec {
                is_hex_bar: true,
                is_round_blank: false,
                is_tube: false,
                across_flats_mm: af_mm,
                envelope_dia_mm: ac_mm,
                stiffness_eq_dia_mm: hex_stiffness_eq_dia_from_af(af_mm),
                has_explicit_size: true,
            }
        } else {
            let af_mm = hex_across_flats_from_ac(default_dia);
            TurningStockSpec {
                is_hex_bar: true,
                is_round_blank: false,
                is_tube: false,
                across_flats_mm: af_mm,
                envelope_dia_mm: default_dia,
                stiffness_eq_dia_mm: hex_stiffness_eq_dia_from_af(af_mm),
                has_explicit_size: false,
            }
        }
    } else if let Some(d) = dia {
        TurningStockSpec {
            is_hex_bar: false,
            is_round_blank,
            is_tube,
            across_flats_mm: d,
            envelope_dia_mm: d,
            stiffness_eq_dia_mm: d,
            has_explicit_size: true,
        }
    } else {
        TurningStockSpec {
            is_hex_bar: false,
            is_round_blank,
            is_tube,
            across_flats_mm: default_dia,
            envelope_dia_mm: default_dia,
            stiffness_eq_dia_mm: default_dia,
            has_explicit_size: false,
        }
    }
}

// ============================================================================
// Multi-Standard Turning Thread Geometry (ISO Metric, UN, BSP/G/R, NPT, Tr, Acme, LH, Custom)
// ============================================================================

/// Standard thread profile family supported on lathe & mill-turn threading cycles.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ThreadForm {
    /// ISO 68-1 / ISO 261 metric 60° thread (`M24x1.5`, `M20x2.5-LH`).
    IsoMetric,
    /// ASME B1.1 Unified 60° inch thread (`1/4-20 UNC`, `#10-32 UNF`, `1/2-28 UNEF`).
    Unified,
    /// ISO 228-1 Whitworth 55° parallel pipe thread (`G1/2`, `BSPP 1/2`, `1/2-14 BSP`).
    BspParallel,
    /// ISO 7-1 Whitworth 55° tapered 1:16 pipe thread (`R1/2`, `Rc1/2`, `1/2 BSPT`).
    BspTaper,
    /// ASME B1.20.1 60° tapered 1:16 American pipe thread (`1/2-14 NPT`, `3/4 NPTF`).
    Npt,
    /// ISO 2901 / DIN 103 30° trapezoidal power thread (`Tr20x4`, `Tr32x6-LH`).
    Trapezoidal,
    /// ASME B1.5 29° Acme power thread (`1/2-10 ACME`, `3/4-6 ACME-LH`).
    Acme,
    /// Explicit geometric custom / worm / buttress thread (`major_dia` + `pitch` + optional overrides).
    Custom,
}

impl ThreadForm {
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::IsoMetric => "iso_metric",
            Self::Unified => "unified",
            Self::BspParallel => "bsp_parallel",
            Self::BspTaper => "bsp_taper",
            Self::Npt => "npt",
            Self::Trapezoidal => "trapezoidal",
            Self::Acme => "acme",
            Self::Custom => "custom",
        }
    }
}

/// Thread helix handedness (`right` or `left`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ThreadHand {
    #[default]
    Right,
    Left,
}

impl ThreadHand {
    pub fn parse(s: &str) -> Result<Self, String> {
        match s.trim().to_ascii_lowercase().as_str() {
            "right" | "rh" => Ok(Self::Right),
            "left" | "lh" => Ok(Self::Left),
            other => Err(format!(
                "Invalid thread hand '{}'. Expected 'right'/'rh' or 'left'/'lh'.",
                other
            )),
        }
    }

    pub fn as_str(&self) -> &'static str {
        match self {
            Self::Right => "right",
            Self::Left => "left",
        }
    }
}

/// Resolved single-point lathe/mill-turn thread specification in millimeters.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ThreadSpec {
    pub label: String,
    pub form: ThreadForm,
    pub hand: ThreadHand,
    pub major_dia_mm: f64,
    pub pitch_mm: f64,
    /// Optional explicit radial thread depth (mm), overriding the standard form formula.
    pub custom_depth_mm: Option<f64>,
    /// Included thread form angle in degrees (60° ISO/UN/NPT, 55° BSP, 30° Tr, 29° Acme).
    pub flank_angle_deg: f64,
    /// Radial taper per mm axial length (0.0 for straight; 1/32 = 0.03125 for 1:16 diametral pipe taper).
    pub taper_ratio: f64,
}

impl ThreadSpec {
    /// Standard radial thread depth in mm for external (`is_id = false`) or internal (`is_id = true`) cutting.
    pub fn thread_depth_mm(&self, is_id: bool) -> f64 {
        if let Some(d) = self.custom_depth_mm {
            return d.max(0.05);
        }
        let p = self.pitch_mm;
        match self.form {
            ThreadForm::IsoMetric | ThreadForm::Unified => {
                if is_id { 0.5413 * p } else { 0.6134 * p }
            }
            ThreadForm::BspParallel | ThreadForm::BspTaper => 0.6403 * p,
            ThreadForm::Npt => 0.80 * p,
            ThreadForm::Trapezoidal => {
                let ac = if p <= 5.0 {
                    0.25
                } else if p <= 12.0 {
                    0.5
                } else {
                    1.0
                };
                0.5 * p + ac
            }
            ThreadForm::Acme => {
                let clr = if p <= 2.54 { 0.127 } else { 0.254 };
                0.5 * p + clr
            }
            ThreadForm::Custom => {
                if is_id { 0.5413 * p } else { 0.6134 * p }
            }
        }
    }

    /// Standard minor diameter (mm) for external or internal thread.
    pub fn minor_dia_mm(&self, is_id: bool) -> f64 {
        (self.major_dia_mm - 2.0 * self.thread_depth_mm(is_id)).max(0.1)
    }

    /// Acceptable pre-bored minor diameter band `(major, min_bore, max_bore)` for internal threads.
    pub fn id_minor_band_mm(&self) -> (f64, f64, f64) {
        let d = self.major_dia_mm;
        let p = self.pitch_mm;
        if self.form == ThreadForm::IsoMetric && self.custom_depth_mm.is_none() {
            let d1 = d - 1.082532 * p;
            let td1 = (0.25 * p.powf(0.7)).max(0.15);
            return (d, d1 - 0.05, d1 + td1 + 0.05);
        }
        let d1 = self.minor_dia_mm(true);
        let td1 = (0.35 * p.powf(0.7)).max(0.25);
        // Tapered pipe threads (NPT/BSPT) are bored at the small end of the taper before threading.
        let taper_pad = if self.taper_ratio > 0.0 { 1.5 * p } else { 0.15 };
        (d, (d1 - taper_pad).max(0.1), d1 + td1 + 0.25)
    }

    /// Default tolerance class label for setup cards and viewer badges.
    pub fn default_class(&self, is_id: bool) -> &'static str {
        match self.form {
            ThreadForm::IsoMetric => if is_id { "6H" } else { "6g" },
            ThreadForm::Unified => if is_id { "2B" } else { "2A" },
            ThreadForm::BspParallel => if is_id { "G" } else { "A" },
            ThreadForm::BspTaper => if is_id { "Rc" } else { "R" },
            ThreadForm::Npt => "NPT",
            ThreadForm::Trapezoidal => if is_id { "7H" } else { "7e" },
            ThreadForm::Acme => "2G",
            ThreadForm::Custom => "custom",
        }
    }

    /// Default CNC G76 included infeed angle (integer degrees clamped to Fanuc/Okuma bounds).
    pub fn default_infeed_angle_deg(&self) -> i64 {
        (self.flank_angle_deg.round() as i64).clamp(0, 80)
    }

    /// Compute signed Fanuc/Syntec/Haas radial taper `R` (mm) over an axial stroke `stroke_len_mm`
    /// when `taper_ratio > 0.0` (1:16 pipe threads). Negative for OD (grows toward chuck),
    /// positive for ID (narrows toward chuck) when cutting in `-Z`; flips sign when cutting `+Z`.
    pub fn default_radial_taper_mm(&self, stroke_len_mm: f64, is_id: bool, cut_dir: f64) -> f64 {
        if self.taper_ratio <= 0.0 {
            return 0.0;
        }
        let mag = stroke_len_mm.abs() * self.taper_ratio;
        let base_sign = if is_id { 1.0 } else { -1.0 };
        let dir_sign = if cut_dir < 0.0 { 1.0 } else { -1.0 };
        ((mag * base_sign * dir_sign) * 1000.0).round() / 1000.0
    }
}

/// Strip optional trailing handedness (`-LH`, ` LH`, `(LH)`, `-RH`, ` RH`) from a thread spec string.
fn extract_thread_hand(raw: &str) -> (String, ThreadHand) {
    let mut s = raw.trim().to_string();
    let mut hand = ThreadHand::Right;
    loop {
        let up = s.to_ascii_uppercase();
        if up.ends_with("(LH)") {
            hand = ThreadHand::Left;
            s = s[..s.len() - 4].trim_end_matches([' ', '-']).to_string();
        } else if up.ends_with("(RH)") {
            s = s[..s.len() - 4].trim_end_matches([' ', '-']).to_string();
        } else if up.ends_with("-LH") || up.ends_with(" LH") {
            hand = ThreadHand::Left;
            s = s[..s.len() - 3].trim_end_matches([' ', '-']).to_string();
        } else if up.ends_with("-RH") || up.ends_with(" RH") {
            s = s[..s.len() - 3].trim_end_matches([' ', '-']).to_string();
        } else {
            break;
        }
    }
    (s, hand)
}

/// Strip trailing standard tolerance class tokens such as `-6g`, `-6H`, `-2A`, `-2B`, `-3A`, `-7e`, `-2G`.
fn strip_thread_class_suffix(s: &str) -> &str {
    let trimmed = s.trim();
    if let Some((head, tail)) = trimmed.rsplit_once('-') {
        let t = tail.trim();
        let is_class = !t.is_empty()
            && t.len() <= 4
            && t.chars().next().is_some_and(|c| c.is_ascii_digit())
            && t.chars().any(|c| c.is_ascii_alphabetic())
            && t.chars().all(|c| c.is_ascii_alphanumeric());
        if is_class {
            return head.trim();
        }
    }
    trimmed
}

/// Parse an inch nominal size like `"#10"`, `"10"`, `"1/4"`, `"3/8"`, `"1-1/2"`, `"1.25"`, `"2"`.
fn parse_inch_nominal(raw: &str, allow_screw_number: bool) -> Option<f64> {
    let s = raw.trim().trim_end_matches('"').trim();
    if s.is_empty() {
        return None;
    }
    if let Some(num_str) = s.strip_prefix('#') {
        let n = num_str.parse::<i32>().ok()?;
        if !(0..=12).contains(&n) {
            return None;
        }
        return Some(0.060 + 0.013 * (n as f64));
    }
    // Compound fraction like "1-1/4" or "1 1/2"
    if let Some((whole_s, frac_s)) = s.split_once('-').or_else(|| s.split_once(' ')) {
        if let Some((num_s, den_s)) = frac_s.trim().split_once('/') {
            let whole = whole_s.trim().parse::<f64>().ok()?;
            let num = num_s.trim().parse::<f64>().ok()?;
            let den = den_s.trim().parse::<f64>().ok()?;
            if whole >= 0.0 && num > 0.0 && den > 0.0 {
                return Some(whole + num / den);
            }
        }
    }
    if let Some((num_s, den_s)) = s.split_once('/') {
        let num = num_s.trim().parse::<f64>().ok()?;
        let den = den_s.trim().parse::<f64>().ok()?;
        if num > 0.0 && den > 0.0 {
            return Some(num / den);
        }
        return None;
    }
    let v = s.parse::<f64>().ok()?;
    if v <= 0.0 {
        return None;
    }
    if allow_screw_number && v >= 2.0 && v <= 12.0 && (v - v.round()).abs() < 1e-6 && !s.contains('.') {
        return Some(0.060 + 0.013 * v);
    }
    Some(v)
}

/// Normalize pipe trade size strings such as `"1/2"`, `"1-1/4"`, `"1 1/4"`, `"1"`, `"3/4"`.
fn normalize_pipe_trade_size(raw: &str) -> String {
    let s = raw.trim().trim_end_matches('"').trim();
    // Collapse whitespace between whole and fraction into '-'
    let parts: Vec<&str> = s.split_whitespace().collect();
    if parts.len() == 2 && parts[1].contains('/') {
        format!("{}-{}", parts[0], parts[1])
    } else {
        s.to_string()
    }
}

/// ISO 228-1 / ISO 7-1 BSP (G / R / Rp / Rc) major diameter (mm) and TPI lookup by nominal pipe size.
fn bsp_pipe_lookup(trade: &str) -> Option<(f64, f64)> {
    match normalize_pipe_trade_size(trade).as_str() {
        "1/16" => Some((7.723, 28.0)),
        "1/8" => Some((9.728, 28.0)),
        "1/4" => Some((13.157, 19.0)),
        "3/8" => Some((16.662, 19.0)),
        "1/2" => Some((20.955, 14.0)),
        "5/8" => Some((22.911, 14.0)),
        "3/4" => Some((26.441, 14.0)),
        "7/8" => Some((30.201, 14.0)),
        "1" => Some((33.249, 11.0)),
        "1-1/8" => Some((37.897, 11.0)),
        "1-1/4" => Some((41.910, 11.0)),
        "1-1/2" => Some((47.803, 11.0)),
        "1-3/4" => Some((53.746, 11.0)),
        "2" => Some((59.614, 11.0)),
        "2-1/4" => Some((65.710, 11.0)),
        "2-1/2" => Some((75.184, 11.0)),
        "2-3/4" => Some((81.534, 11.0)),
        "3" => Some((87.884, 11.0)),
        "3-1/2" => Some((100.330, 11.0)),
        "4" => Some((113.030, 11.0)),
        _ => None,
    }
}

/// ASME B1.20.1 NPT / NPTF nominal outer diameter (mm) and TPI lookup by pipe trade size.
fn npt_pipe_lookup(trade: &str) -> Option<(f64, f64)> {
    match normalize_pipe_trade_size(trade).as_str() {
        "1/16" => Some((7.938, 27.0)),
        "1/8" => Some((10.287, 27.0)),
        "1/4" => Some((13.716, 18.0)),
        "3/8" => Some((17.145, 18.0)),
        "1/2" => Some((21.336, 14.0)),
        "3/4" => Some((26.670, 14.0)),
        "1" => Some((33.401, 11.5)),
        "1-1/4" => Some((42.164, 11.5)),
        "1-1/2" => Some((48.260, 11.5)),
        "2" => Some((60.325, 11.5)),
        "2-1/2" => Some((73.025, 8.0)),
        "3" => Some((88.900, 8.0)),
        "3-1/2" => Some((101.600, 8.0)),
        "4" => Some((114.300, 8.0)),
        _ => None,
    }
}

/// Parse a multi-standard lathe/mill-turn thread specification string into exact millimeter geometry.
///
/// Supported standards:
/// - **ISO Metric** (60°): `"M24x1.5"`, `"M20x2.5-LH"`, `"M16x1.5-6g"`
/// - **Trapezoidal** (30°): `"Tr20x4"`, `"Tr32x6-LH"`, `"TR24x5-7e"`
/// - **BSP Parallel** (55°): `"G1/2"`, `"Rp3/4"`, `"1/2 BSP"`, `"1/2-14 BSPP"`, `"BSPP 1/4"`
/// - **BSP Taper 1:16** (55°): `"R1/2"`, `"Rc3/4"`, `"1/2 BSPT"`, `"1/2-14 BSPT"`, `"BSPT 3/8"`
/// - **NPT / NPTF 1:16** (60°): `"1/2-14 NPT"`, `"3/4 NPT"`, `"NPT 1/4"`, `"1/2-14 NPTF"`
/// - **Acme** (29°): `"1/2-10 ACME"`, `"3/4-6 ACME-2G"`, `"ACME 1-5 LH"`, `"ACME 20x4"`
/// - **Unified Inch** (60°): `"1/4-20 UNC"`, `"#10-32 UNF"`, `"3/4-16 UNF-2A"`, `"1-1/2-12 UNF-LH"`, `"5/8-11"`
pub fn parse_thread_spec(raw: &str) -> Option<ThreadSpec> {
    let trimmed = raw.trim();
    if trimmed.is_empty() {
        return None;
    }
    let (without_hand, hand) = extract_thread_hand(trimmed);
    let clean = strip_thread_class_suffix(&without_hand);
    let up = clean.to_ascii_uppercase();

    // 1. Trapezoidal: Tr<D>x<P> (e.g. "Tr20x4", "TR32x6")
    if let Some(rest) = up.strip_prefix("TR") {
        let rest = rest.trim_start();
        if let Some((d_s, p_s)) = rest.split_once('X').or_else(|| rest.split_once('*')) {
            let d = d_s.trim().parse::<f64>().ok()?;
            let p = p_s.trim().split_whitespace().next()?.parse::<f64>().ok()?;
            if d > 0.0 && p > 0.0 {
                return Some(ThreadSpec {
                    label: trimmed.to_string(),
                    form: ThreadForm::Trapezoidal,
                    hand,
                    major_dia_mm: d,
                    pitch_mm: p,
                    custom_depth_mm: None,
                    flank_angle_deg: 30.0,
                    taper_ratio: 0.0,
                });
            }
        }
    }

    // 2. ISO Metric: M<D>x<P> (e.g. "M24x1.5", "M20x2.5-LH")
    if let Some(rest) = up.strip_prefix('M') {
        if let Some((d_s, p_s)) = rest.split_once('X') {
            let p_tok = p_s.trim().split([' ', '-']).next().unwrap_or("");
            if let (Ok(d), Ok(p)) = (d_s.trim().parse::<f64>(), p_tok.parse::<f64>()) {
                if d > 0.0 && p > 0.0 {
                    return Some(ThreadSpec {
                        label: trimmed.to_string(),
                        form: ThreadForm::IsoMetric,
                        hand,
                        major_dia_mm: d,
                        pitch_mm: p,
                        custom_depth_mm: None,
                        flank_angle_deg: 60.0,
                        taper_ratio: 0.0,
                    });
                }
            }
        }
    }

    // 3. NPT / NPTF tapered pipe threads (60°, 1:16 taper)
    if up.contains("NPT") {
        let stripped = up
            .replace("NPTF", "")
            .replace("NPT", "")
            .trim()
            .to_string();
        // Either "<trade>-<tpi>" (e.g. "1/2-14", "1-1/4-11.5") or "<trade>" (e.g. "1/2")
        if let Some((major_mm, std_tpi)) = npt_pipe_lookup(&stripped) {
            return Some(ThreadSpec {
                label: trimmed.to_string(),
                form: ThreadForm::Npt,
                hand,
                major_dia_mm: major_mm,
                pitch_mm: 25.4 / std_tpi,
                custom_depth_mm: None,
                flank_angle_deg: 60.0,
                taper_ratio: 1.0 / 32.0,
            });
        }
        if let Some((trade_part, tpi_part)) = stripped.rsplit_once('-') {
            if let Ok(tpi) = tpi_part.trim().parse::<f64>() {
                if tpi > 0.0 {
                    if let Some((major_mm, _)) = npt_pipe_lookup(trade_part) {
                        return Some(ThreadSpec {
                            label: trimmed.to_string(),
                            form: ThreadForm::Npt,
                            hand,
                            major_dia_mm: major_mm,
                            pitch_mm: 25.4 / tpi,
                            custom_depth_mm: None,
                            flank_angle_deg: 60.0,
                            taper_ratio: 1.0 / 32.0,
                        });
                    }
                }
            }
        }
    }

    // 4. BSP Taper (R / Rc / BSPT, 55°, 1:16 taper) and BSP Parallel (G / Rp / BSPP / BSP, 55°)
    let bsp_match: Option<(ThreadForm, String)> = if up.contains("BSPT") {
        Some((ThreadForm::BspTaper, up.replace("BSPT", "").trim().to_string()))
    } else if up.contains("BSPP") {
        Some((ThreadForm::BspParallel, up.replace("BSPP", "").trim().to_string()))
    } else if up.contains("BSP") {
        Some((ThreadForm::BspParallel, up.replace("BSP", "").trim().to_string()))
    } else if let Some(rest) = up.strip_prefix("RC") {
        Some((ThreadForm::BspTaper, rest.trim().to_string()))
    } else if let Some(rest) = up.strip_prefix("RP") {
        Some((ThreadForm::BspParallel, rest.trim().to_string()))
    } else if let Some(rest) = up.strip_prefix('R') {
        if rest.trim_start().chars().next().is_some_and(|c| c.is_ascii_digit()) {
            Some((ThreadForm::BspTaper, rest.trim().to_string()))
        } else {
            None
        }
    } else if let Some(rest) = up.strip_prefix('G') {
        if rest.trim_start().chars().next().is_some_and(|c| c.is_ascii_digit()) {
            Some((ThreadForm::BspParallel, rest.trim().to_string()))
        } else {
            None
        }
    } else {
        None
    };

    if let Some((form, body)) = bsp_match {
        let taper_ratio = if form == ThreadForm::BspTaper { 1.0 / 32.0 } else { 0.0 };
        if let Some((major_mm, std_tpi)) = bsp_pipe_lookup(&body) {
            return Some(ThreadSpec {
                label: trimmed.to_string(),
                form,
                hand,
                major_dia_mm: major_mm,
                pitch_mm: 25.4 / std_tpi,
                custom_depth_mm: None,
                flank_angle_deg: 55.0,
                taper_ratio,
            });
        }
        if let Some((trade_part, tpi_part)) = body.rsplit_once('-') {
            if let Ok(tpi) = tpi_part.trim().parse::<f64>() {
                if tpi > 0.0 {
                    if let Some((major_mm, _)) = bsp_pipe_lookup(trade_part) {
                        return Some(ThreadSpec {
                            label: trimmed.to_string(),
                            form,
                            hand,
                            major_dia_mm: major_mm,
                            pitch_mm: 25.4 / tpi,
                            custom_depth_mm: None,
                            flank_angle_deg: 55.0,
                            taper_ratio,
                        });
                    }
                }
            }
        }
    }

    // 5. Acme (29°): e.g. "1/2-10 ACME", "ACME 3/4-6", "ACME 20x4"
    if up.contains("ACME") {
        let body = up.replace("ACME", "").trim().to_string();
        if let Some((d_s, p_s)) = body.split_once('X') {
            if let (Ok(d), Ok(p)) = (d_s.trim().parse::<f64>(), p_s.trim().parse::<f64>()) {
                if d > 0.0 && p > 0.0 {
                    return Some(ThreadSpec {
                        label: trimmed.to_string(),
                        form: ThreadForm::Acme,
                        hand,
                        major_dia_mm: d,
                        pitch_mm: p,
                        custom_depth_mm: None,
                        flank_angle_deg: 29.0,
                        taper_ratio: 0.0,
                    });
                }
            }
        }
        if let Some((dia_part, tpi_part)) = body.rsplit_once('-') {
            if let (Some(dia_in), Ok(tpi)) = (
                parse_inch_nominal(dia_part, false),
                tpi_part.trim().parse::<f64>(),
            ) {
                if dia_in > 0.0 && tpi > 0.0 {
                    return Some(ThreadSpec {
                        label: trimmed.to_string(),
                        form: ThreadForm::Acme,
                        hand,
                        major_dia_mm: dia_in * 25.4,
                        pitch_mm: 25.4 / tpi,
                        custom_depth_mm: None,
                        flank_angle_deg: 29.0,
                        taper_ratio: 0.0,
                    });
                }
            }
        }
    }

    // 6. Unified Imperial (UNC / UNF / UNEF / UN / bare "<size>-<tpi>"): 60°
    let un_body = up
        .replace("UNEF", "")
        .replace("UNC", "")
        .replace("UNF", "")
        .replace("UNS", "")
        .replace("UNJ", "")
        .replace("UN", "");
    let un_body = un_body.trim();
    if let Some((dia_part, tpi_part)) = un_body.rsplit_once('-') {
        let tpi_tok = tpi_part.trim().split_whitespace().next().unwrap_or("");
        if let (Some(dia_in), Ok(tpi)) = (
            parse_inch_nominal(dia_part, true),
            tpi_tok.parse::<f64>(),
        ) {
            if dia_in > 0.0 && tpi >= 2.0 && tpi <= 100.0 {
                return Some(ThreadSpec {
                    label: trimmed.to_string(),
                    form: ThreadForm::Unified,
                    hand,
                    major_dia_mm: dia_in * 25.4,
                    pitch_mm: 25.4 / tpi,
                    custom_depth_mm: None,
                    flank_angle_deg: 60.0,
                    taper_ratio: 0.0,
                });
            }
        }
    }

    None
}

/// Resolve a lathe / mill-turn `thread` operation's full geometry from `spec` and/or explicit
/// geometric fields (`major_dia`, `pitch`, `minor_dia`, `thread_depth`, `flank_angle`, `hand`, `taper`).
///
/// Supports every standard form parsed by [`parse_thread_spec`] AND arbitrary custom / worm / buttress
/// threads when explicit `major_dia` and `pitch` are given.
pub fn resolve_lathe_thread_spec(fields: &HashMap<String, EvalVal>) -> Option<ThreadSpec> {
    let spec_str = fields.get("spec").and_then(EvalVal::as_str);
    let explicit_hand = fields
        .get("hand")
        .and_then(EvalVal::as_str)
        .and_then(|h| ThreadHand::parse(h).ok());
    let explicit_major = stock_len_or_dia(fields.get("major_dia"))
        .filter(|&v| v > 0.0);
    let explicit_pitch = fields
        .get("pitch")
        .and_then(EvalVal::as_qty)
        .filter(|q| q.value > 0.0 && matches!(q.dimension, crate::units::Dimension::Length | crate::units::Dimension::FeedPerRev))
        .map(|q| q.value);
    let explicit_minor = stock_len_or_dia(fields.get("minor_dia"))
        .filter(|&v| v > 0.0);
    let explicit_depth = stock_len_or_dia(fields.get("thread_depth"))
        .filter(|&v| v > 0.0);
    let explicit_flank = fields
        .get("flank_angle")
        .or_else(|| fields.get("infeed_angle"))
        .or_else(|| fields.get("angle"))
        .and_then(EvalVal::as_qty)
        .map(|q| q.value)
        .filter(|&v| v >= 0.0 && v <= 80.0);

    let mut resolved = if let Some(s) = spec_str {
        if let Some(parsed) = parse_thread_spec(s) {
            parsed
        } else if let (Some(major), Some(pitch)) = (explicit_major, explicit_pitch) {
            ThreadSpec {
                label: s.trim().to_string(),
                form: ThreadForm::Custom,
                hand: extract_thread_hand(s).1,
                major_dia_mm: major,
                pitch_mm: pitch,
                custom_depth_mm: None,
                flank_angle_deg: explicit_flank.unwrap_or(60.0),
                taper_ratio: 0.0,
            }
        } else {
            return None;
        }
    } else if let (Some(major), Some(pitch)) = (explicit_major, explicit_pitch) {
        ThreadSpec {
            label: format!("Custom Ø{major:.2}x{pitch:.3}"),
            form: ThreadForm::Custom,
            hand: ThreadHand::Right,
            major_dia_mm: major,
            pitch_mm: pitch,
            custom_depth_mm: None,
            flank_angle_deg: explicit_flank.unwrap_or(60.0),
            taper_ratio: 0.0,
        }
    } else {
        return None;
    };

    if let Some(h) = explicit_hand {
        resolved.hand = h;
    }
    if let Some(m) = explicit_major {
        resolved.major_dia_mm = m;
    }
    if let Some(p) = explicit_pitch {
        resolved.pitch_mm = p;
    }
    if let Some(d) = explicit_depth {
        resolved.custom_depth_mm = Some(d);
    } else if let Some(min_d) = explicit_minor {
        if min_d < resolved.major_dia_mm {
            resolved.custom_depth_mm = Some((resolved.major_dia_mm - min_d) * 0.5);
        }
    }
    if let Some(fa) = explicit_flank {
        resolved.flank_angle_deg = fa;
    }

    Some(resolved)
}

// ============================================================================
// Stepped Revolved Blank Stock (Turn -> Mill Stock Handoff & Standalone VMC)
// ============================================================================

/// True when a `stock { form: ... }` declares a stepped revolved blank for downstream milling.
#[inline]
pub fn is_revolved_stock_form(form: &str) -> bool {
    matches!(
        form,
        "revolved" | "revolved_blank" | "turned_blank" | "stepped_cylinder" | "stepped_bar"
    )
}

/// Exact single-point axial mismatch reported when cross-checking upstream turned output
/// against a downstream milling program's declared revolved blank.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct StockMismatchPoint {
    pub axial_mm: f64,
    pub upstream_od_mm: f64,
    pub expected_od_mm: f64,
    pub upstream_id_mm: f64,
    pub expected_id_mm: f64,
    pub od_diff_mm: f64,
    pub id_diff_mm: f64,
}

/// Result of cross-checking upstream finished lathe stock against downstream expected milling stock.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct StockHandoffCheck {
    pub source_stage_id: String,
    pub target_stage_id: String,
    pub source_program: String,
    pub target_program: String,
    pub checked: bool,
    pub matched: bool,
    pub tolerance_mm: f64,
    pub upstream_length_mm: f64,
    pub expected_length_mm: Option<f64>,
    pub length_deviation_mm: f64,
    pub max_od_deviation_mm: f64,
    pub max_id_deviation_mm: f64,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub warnings: Vec<String>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub mismatches: Vec<StockMismatchPoint>,
}

/// Canonical stepped revolved workpiece blank (Turn -> Mill handoff or standalone VMC stock).
///
/// Axial coordinate `u` spans `[0.0, length_mm]` from the `-axis` end (`z_min_mm`) to the
/// `+axis` end (`z_max_mm`). `od_bins` and `id_bins` hold uniform radial samples `(r_mm)` at
/// `n = od_bins.len()` stations across `[0.0, length_mm]`, preserving sharp vertical shoulders,
/// grooves, tapers, and circular arcs with sub-millimeter accuracy.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RevolvedBlankSpec {
    /// Symmetry axis in canonical Op 1 milling frame: `'x'`, `'y'`, or `'z'`.
    pub axis: char,
    /// Original lathe axial minimum Z (mm).
    pub z_min_mm: f64,
    /// Original lathe axial maximum Z (mm).
    pub z_max_mm: f64,
    /// Total axial length `z_max_mm - z_min_mm` (mm).
    pub length_mm: f64,
    /// Maximum outer diameter across the entire revolved profile (mm).
    pub max_od_mm: f64,
    /// Uniform axial stations in `[0.0, length_mm]`.
    pub u_bins: Vec<f64>,
    /// Outer radius (mm) at each station in `u_bins`.
    pub od_r: Vec<f64>,
    /// Inner bore radius (mm) at each station in `u_bins` (`0.0` where solid).
    pub id_r: Vec<f64>,
    /// Optional upstream turning program name for traceability.
    pub from_program: Option<String>,
}

impl RevolvedBlankSpec {
    /// Axis-aligned bounding box `(sx, sy, sz)` in canonical Op 1 milling coordinates.
    pub fn bounding_box_dims(&self) -> (f64, f64, f64) {
        let l = self.length_mm.max(1.0);
        let d = self.max_od_mm.max(1.0);
        match self.axis {
            'y' => (d, l, d),
            'z' => (d, d, l),
            _ => (l, d, d),
        }
    }

    /// Flip the revolved blank end-for-end along its symmetry axis (`u -> length_mm - u`).
    pub fn flipped_axial(&self) -> Self {
        let mut od_r = self.od_r.clone();
        let mut id_r = self.id_r.clone();
        od_r.reverse();
        id_r.reverse();
        Self {
            axis: self.axis,
            z_min_mm: self.z_min_mm,
            z_max_mm: self.z_max_mm,
            length_mm: self.length_mm,
            max_od_mm: self.max_od_mm,
            u_bins: self.u_bins.clone(),
            od_r,
            id_r,
            from_program: self.from_program.clone(),
        }
    }

    /// Re-orient the revolved blank onto a target symmetry axis (`'x'`, `'y'`, or `'z'`).
    pub fn with_axis(&self, axis: char) -> Self {
        let mut out = self.clone();
        out.axis = match axis.to_ascii_lowercase() {
            'y' => 'y',
            'z' => 'z',
            _ => 'x',
        };
        out
    }

    /// Sample `(od_r_mm, id_r_mm)` at axial coordinate `u in [0.0, length_mm]`.
    /// Returns `(0.0, 0.0)` outside `[0.0, length_mm]`.
    pub fn radii_at_u(&self, u: f64) -> (f64, f64) {
        let n = self.u_bins.len();
        if n == 0 || u < -1e-4 || u > self.length_mm + 1e-4 {
            return (0.0, 0.0);
        }
        if n == 1 {
            return (self.od_r[0], self.id_r[0]);
        }
        let u_clamped = u.clamp(0.0, self.length_mm);
        let step = self.length_mm / ((n - 1) as f64);
        if step <= 1e-9 {
            return (self.od_r[0], self.id_r[0]);
        }
        let f = (u_clamped / step).clamp(0.0, (n - 1) as f64);
        let i0 = (f.floor() as usize).min(n - 1);
        let i1 = (i0 + 1).min(n - 1);
        let t = f - (i0 as f64);
        // Preserve sharp vertical steps cleanly (if jump > 2*step, snap at midpoint instead of smearing).
        let od = if (self.od_r[i1] - self.od_r[i0]).abs() > step * 2.5 {
            if t < 0.5 { self.od_r[i0] } else { self.od_r[i1] }
        } else {
            self.od_r[i0] + (self.od_r[i1] - self.od_r[i0]) * t
        };
        let id = if (self.id_r[i1] - self.id_r[i0]).abs() > step * 2.5 {
            if t < 0.5 { self.id_r[i0] } else { self.id_r[i1] }
        } else {
            self.id_r[i0] + (self.id_r[i1] - self.id_r[i0]) * t
        };
        (od.max(0.0), id.max(0.0).min(od.max(0.0)))
    }

    /// Build a `RevolvedBlankSpec` directly from a finished lathe simulation's binned `(z_bins, od_r, id_r)`,
    /// automatically trimming empty air bins (e.g. beyond parting kerf or chuck stub).
    pub fn from_lathe_bins(
        z_bins: &[f64],
        od_r: &[f64],
        id_r: &[f64],
        axis: char,
        from_program: Option<String>,
    ) -> Option<Self> {
        let n = z_bins.len().min(od_r.len()).min(id_r.len());
        if n < 2 {
            return None;
        }
        // Find contiguous solid span (take the frontmost solid piece if parted off so we hand off the finished part,
        // not the leftover chuck bar stub!).
        let mut runs: Vec<(usize, usize)> = Vec::new();
        let mut run_start: Option<usize> = None;
        for i in 0..n {
            let solid = od_r[i] - id_r[i] > 0.05 && od_r[i] > 0.1;
            if solid && run_start.is_none() {
                run_start = Some(i);
            } else if !solid {
                if let Some(s) = run_start.take() {
                    runs.push((s, i - 1));
                }
            }
        }
        if let Some(s) = run_start {
            runs.push((s, n - 1));
        }
        let (i_lo, i_hi) = *runs.last()?;
        if i_hi <= i_lo {
            return None;
        }
        // Each lathe Z bin represents a cell centered at `z_bins[i]` of width `dz`, so the true
        // physical solid span extends half a bin past the outermost solid bin centers.
        let dz = if n >= 2 {
            ((z_bins[n - 1] - z_bins[0]).abs() / ((n - 1) as f64)).max(0.0)
        } else {
            0.0
        };
        let z_min_mm = z_bins[i_lo] - 0.5 * dz;
        let z_max_mm = z_bins[i_hi] + 0.5 * dz;
        let length_mm = (z_max_mm - z_min_mm).abs();
        if length_mm < 0.5 {
            return None;
        }

        // Resample onto a clean uniform grid (0.25mm nominal spacing, 64..600 bins)
        let out_n = ((length_mm / 0.25).ceil() as usize).clamp(64, 600);
        let mut u_bins = Vec::with_capacity(out_n);
        let mut out_od = Vec::with_capacity(out_n);
        let mut out_id = Vec::with_capacity(out_n);
        let mut max_r = 0.0f64;

        let src_z = &z_bins[i_lo..=i_hi];
        let src_od = &od_r[i_lo..=i_hi];
        let src_id = &id_r[i_lo..=i_hi];
        let src_len = src_z.len();

        for k in 0..out_n {
            let u = length_mm * (k as f64) / ((out_n - 1) as f64);
            let z = z_min_mm + u;
            // Binary search in monotonically increasing src_z
            let pos = src_z.partition_point(|&zv| zv < z);
            let (od_val, id_val) = if pos == 0 {
                (src_od[0], src_id[0])
            } else if pos >= src_len {
                (src_od[src_len - 1], src_id[src_len - 1])
            } else {
                let z0 = src_z[pos - 1];
                let z1 = src_z[pos];
                let t = if (z1 - z0).abs() > 1e-9 {
                    ((z - z0) / (z1 - z0)).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                let o = src_od[pos - 1] + (src_od[pos] - src_od[pos - 1]) * t;
                let idv = src_id[pos - 1] + (src_id[pos] - src_id[pos - 1]) * t;
                (o, idv)
            };
            max_r = max_r.max(od_val);
            u_bins.push(u);
            out_od.push(od_val.max(0.0));
            out_id.push(id_val.max(0.0).min(od_val.max(0.0)));
        }
        if max_r < 0.2 {
            return None;
        }
        Some(Self {
            axis: match axis.to_ascii_lowercase() {
                'y' => 'y',
                'z' => 'z',
                _ => 'x',
            },
            z_min_mm,
            z_max_mm,
            length_mm,
            max_od_mm: max_r * 2.0,
            u_bins,
            od_r: out_od,
            id_r: out_id,
            from_program,
        })
    }

    /// Build a `RevolvedBlankSpec` from a ClearNC OD `EvaluatedProfile` and optional ID `EvaluatedProfile`
    /// (plus optional constant `pre_bore_mm`).
    pub fn from_profiles(
        od_prof: &crate::expander::EvaluatedProfile,
        id_prof: Option<&crate::expander::EvaluatedProfile>,
        pre_bore_mm: f64,
        axis: char,
        from_program: Option<String>,
    ) -> Option<Self> {
        let od_poly = crate::lathe_path::polyline(&crate::lathe_path::explicit(od_prof));
        if od_poly.len() < 2 {
            return None;
        }
        let mut z_min = f64::INFINITY;
        let mut z_max = f64::NEG_INFINITY;
        let mut max_r = 0.0f64;
        for p in &od_poly {
            z_min = z_min.min(p.z);
            z_max = z_max.max(p.z);
            max_r = max_r.max(p.r);
        }
        let length_mm = z_max - z_min;
        if !length_mm.is_finite() || length_mm < 0.5 || max_r < 0.2 {
            return None;
        }

        let id_poly = id_prof
            .map(|ip| crate::lathe_path::polyline(&crate::lathe_path::explicit(ip)))
            .unwrap_or_default();

        // Sample outer radius envelope at axial Z across all non-vertical segments of `poly`
        let sample_envelope = |poly: &[crate::lathe_path::P], z: f64, take_max: bool| -> Option<f64> {
            let mut best: Option<f64> = None;
            for w in poly.windows(2) {
                let (a, b) = (w[0], w[1]);
                let za = a.z.min(b.z);
                let zb = a.z.max(b.z);
                if z < za - 1e-4 || z > zb + 1e-4 {
                    continue;
                }
                let r_here = if (b.z - a.z).abs() < 1e-6 {
                    if take_max { a.r.max(b.r) } else { a.r.min(b.r) }
                } else {
                    let t = ((z - a.z) / (b.z - a.z)).clamp(0.0, 1.0);
                    a.r + (b.r - a.r) * t
                };
                best = Some(match best {
                    None => r_here,
                    Some(prev) => if take_max { prev.max(r_here) } else { prev.min(r_here) },
                });
            }
            best
        };

        let out_n = ((length_mm / 0.25).ceil() as usize).clamp(64, 600);
        let mut u_bins = Vec::with_capacity(out_n);
        let mut out_od = Vec::with_capacity(out_n);
        let mut out_id = Vec::with_capacity(out_n);
        let const_bore_r = (pre_bore_mm * 0.5).max(0.0);

        for k in 0..out_n {
            let u = length_mm * (k as f64) / ((out_n - 1) as f64);
            let z = z_min + u;
            // For OD profiles, grooves/steps drop inward; taking the minimum positive non-zero radius
            // on non-vertical segments handles front/back face lines cleanly while preserving recessed grooves.
            let mut od_r = 0.0f64;
            let mut has_nonvert = false;
            let mut min_nonvert = f64::INFINITY;
            for w in od_poly.windows(2) {
                let (a, b) = (w[0], w[1]);
                if (b.z - a.z).abs() < 1e-5 {
                    continue;
                }
                let za = a.z.min(b.z);
                let zb = a.z.max(b.z);
                if z >= za - 1e-4 && z <= zb + 1e-4 {
                    let t = ((z - a.z) / (b.z - a.z)).clamp(0.0, 1.0);
                    let r_here = a.r + (b.r - a.r) * t;
                    has_nonvert = true;
                    min_nonvert = min_nonvert.min(r_here);
                }
            }
            if has_nonvert && min_nonvert.is_finite() {
                od_r = min_nonvert.max(0.0);
            } else if let Some(r_any) = sample_envelope(&od_poly, z, true) {
                od_r = r_any.max(0.0);
            }

            let id_r = if id_poly.len() >= 2 {
                let mut max_id = const_bore_r;
                for w in id_poly.windows(2) {
                    let (a, b) = (w[0], w[1]);
                    if (b.z - a.z).abs() < 1e-5 {
                        continue;
                    }
                    let za = a.z.min(b.z);
                    let zb = a.z.max(b.z);
                    if z >= za - 1e-4 && z <= zb + 1e-4 {
                        let t = ((z - a.z) / (b.z - a.z)).clamp(0.0, 1.0);
                        max_id = max_id.max(a.r + (b.r - a.r) * t);
                    }
                }
                max_id.min(od_r)
            } else {
                const_bore_r.min(od_r)
            };

            u_bins.push(u);
            out_od.push(od_r);
            out_id.push(id_r.max(0.0));
        }

        Some(Self {
            axis: match axis.to_ascii_lowercase() {
                'y' => 'y',
                'z' => 'z',
                _ => 'x',
            },
            z_min_mm: z_min,
            z_max_mm: z_max,
            length_mm,
            max_od_mm: max_r * 2.0,
            u_bins,
            od_r: out_od,
            id_r: out_id,
            from_program,
        })
    }

    /// Cross-check this upstream finished blank against an expected downstream blank (`expected`)
    /// within `tolerance_mm` (comparing both straight and axially-flipped alignments if needed,
    /// using the exact alignment specified).
    pub fn compare_with(
        &self,
        expected: &RevolvedBlankSpec,
        source_stage_id: &str,
        target_stage_id: &str,
        source_program: &str,
        target_program: &str,
        tolerance_mm: f64,
    ) -> StockHandoffCheck {
        let tol = tolerance_mm.max(0.02);
        let len_dev = (self.length_mm - expected.length_mm).abs();
        let cmp_len = self.length_mm.min(expected.length_mm);
        let samples = 48usize;
        let mut max_od_dev = 0.0f64;
        let mut max_id_dev = 0.0f64;
        let mut mismatches: Vec<StockMismatchPoint> = Vec::new();
        // Skip extreme end-face shoulder transition tolerance (0.5mm inset at ends)
        let inset = (cmp_len * 0.02).min(0.5);
        // Allow small axial quantization slop around vertical 90° shoulders (e.g. lathe bin width)
        // so matching stepped profiles don't false-alarm on sub-millimeter bin edges while real
        // diameter errors or shifted shoulders are still caught accurately.
        let axial_slop = tol.max(0.55);
        for k in 0..=samples {
            let u = inset + ((cmp_len - 2.0 * inset).max(0.0)) * (k as f64) / (samples as f64);
            let (up_od_r, up_id_r) = self.radii_at_u(u);
            let (ex_od_r, ex_id_r) = expected.radii_at_u(u);
            let mut od_diff = (up_od_r - ex_od_r).abs() * 2.0;
            let mut id_diff = (up_id_r - ex_id_r).abs() * 2.0;
            if od_diff > tol || id_diff > tol {
                for &du in &[-axial_slop, -0.5 * axial_slop, 0.5 * axial_slop, axial_slop] {
                    let u_probe = (u + du).clamp(0.0, expected.length_mm);
                    let (p_od_r, p_id_r) = expected.radii_at_u(u_probe);
                    od_diff = od_diff.min((up_od_r - p_od_r).abs() * 2.0);
                    id_diff = id_diff.min((up_id_r - p_id_r).abs() * 2.0);
                }
            }
            max_od_dev = max_od_dev.max(od_diff);
            max_id_dev = max_id_dev.max(id_diff);
            if (od_diff > tol || id_diff > tol) && mismatches.len() < 12 {
                mismatches.push(StockMismatchPoint {
                    axial_mm: (u * 100.0).round() / 100.0,
                    upstream_od_mm: (up_od_r * 200.0).round() / 100.0,
                    expected_od_mm: (ex_od_r * 200.0).round() / 100.0,
                    upstream_id_mm: (up_id_r * 200.0).round() / 100.0,
                    expected_id_mm: (ex_id_r * 200.0).round() / 100.0,
                    od_diff_mm: (od_diff * 100.0).round() / 100.0,
                    id_diff_mm: (id_diff * 100.0).round() / 100.0,
                });
            }
        }
        let mut warnings = Vec::new();
        if len_dev > tol {
            warnings.push(format!(
                "Turned blank length ({:.2}mm) differs from downstream expected blank length ({:.2}mm) by {:.2}mm (tol {:.2}mm).",
                self.length_mm, expected.length_mm, len_dev, tol
            ));
        }
        if max_od_dev > tol {
            warnings.push(format!(
                "Turned OD deviates from downstream expected revolved blank by up to {:.2}mm (tol {:.2}mm).",
                max_od_dev, tol
            ));
        }
        if max_id_dev > tol {
            warnings.push(format!(
                "Turned ID bore deviates from downstream expected revolved blank by up to {:.2}mm (tol {:.2}mm).",
                max_id_dev, tol
            ));
        }
        let matched = len_dev <= tol && max_od_dev <= tol && max_id_dev <= tol;
        StockHandoffCheck {
            source_stage_id: source_stage_id.to_string(),
            target_stage_id: target_stage_id.to_string(),
            source_program: source_program.to_string(),
            target_program: target_program.to_string(),
            checked: true,
            matched,
            tolerance_mm: tol,
            upstream_length_mm: (self.length_mm * 100.0).round() / 100.0,
            expected_length_mm: Some((expected.length_mm * 100.0).round() / 100.0),
            length_deviation_mm: (len_dev * 100.0).round() / 100.0,
            max_od_deviation_mm: (max_od_dev * 100.0).round() / 100.0,
            max_id_deviation_mm: (max_id_dev * 100.0).round() / 100.0,
            warnings,
            mismatches,
        }
    }
}

/// Extract a declared stepped revolved blank from `prog.stock` + `prog.profiles` if present.
pub fn extract_revolved_stock(prog: &crate::expander::ExpandedProgram) -> Option<RevolvedBlankSpec> {
    let form = prog.stock.get("form").and_then(EvalVal::as_str).unwrap_or("");
    let prof_name = prog
        .stock
        .get("profile")
        .or_else(|| prog.stock.get("od_profile"))
        .and_then(EvalVal::as_str);
    if !is_revolved_stock_form(form) && prof_name.is_none() {
        return None;
    }
    let pname = prof_name?;
    let od_prof = prog.profiles.get(pname)?;
    let bore_prof = prog
        .stock
        .get("bore_profile")
        .or_else(|| prog.stock.get("id_profile"))
        .and_then(EvalVal::as_str)
        .and_then(|bn| prog.profiles.get(bn));
    let pre_bore = stock_len_or_dia(
        prog.stock
            .get("pre_bore")
            .or_else(|| prog.stock.get("id"))
            .or_else(|| prog.stock.get("bore")),
    )
    .unwrap_or(0.0);
    let axis = prog
        .stock
        .get("axis")
        .and_then(EvalVal::as_str)
        .and_then(|s| s.trim().chars().next())
        .map(|c| c.to_ascii_lowercase())
        .or_else(|| {
            prog.stock
                .get("orientation")
                .and_then(EvalVal::as_str)
                .map(|o| {
                    if o.contains("_y") {
                        'y'
                    } else if o.contains("_z") {
                        'z'
                    } else {
                        'x'
                    }
                })
        })
        .unwrap_or('x');
    let from_program = prog
        .stock
        .get("from_program")
        .and_then(EvalVal::as_str)
        .map(str::to_string);
    RevolvedBlankSpec::from_profiles(od_prof, bore_prof, pre_bore, axis, from_program)
}

// ============================================================================
// Unit Tests
// ============================================================================

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn turning_hand_strict_parsing() {
        assert_eq!(TurningHand::parse("right").unwrap(), TurningHand::Right);
        assert_eq!(TurningHand::parse("RIGHT").unwrap(), TurningHand::Right);
        assert_eq!(TurningHand::parse("left").unwrap(), TurningHand::Left);
        assert_eq!(TurningHand::parse("neutral").unwrap(), TurningHand::Neutral);
        assert!(TurningHand::parse("rigth").is_err());
        assert!(TurningHand::parse("banana").is_err());
        assert!(TurningHand::parse("").is_err());
    }

    #[test]
    fn required_spindle_dir_truth_table() {
        // Rear slant-bed, left headstock (standard CNC lathe)
        assert_eq!(
            required_spindle_dir(
                HeadstockSide::Left,
                TurretPosition::RearSlant,
                TurningHand::Right,
                ToolMounting::Inverted
            ),
            "cw"
        );
        assert_eq!(
            required_spindle_dir(
                HeadstockSide::Left,
                TurretPosition::RearSlant,
                TurningHand::Right,
                ToolMounting::Upright
            ),
            "ccw"
        );
        // Front flat-bed, left headstock (manual/gang lathe)
        assert_eq!(
            required_spindle_dir(
                HeadstockSide::Left,
                TurretPosition::FrontFlat,
                TurningHand::Right,
                ToolMounting::Upright
            ),
            "cw"
        );
        assert_eq!(
            required_spindle_dir(
                HeadstockSide::Left,
                TurretPosition::FrontFlat,
                TurningHand::Right,
                ToolMounting::Inverted
            ),
            "ccw"
        );
        // Sub-spindle Op 2 (Right headstock) mirrors rotation
        assert_eq!(
            required_spindle_dir(
                HeadstockSide::Right,
                TurretPosition::RearSlant,
                TurningHand::Right,
                ToolMounting::Inverted
            ),
            "ccw"
        );
        assert_eq!(
            required_spindle_dir(
                HeadstockSide::Right,
                TurretPosition::RearSlant,
                TurningHand::Right,
                ToolMounting::Upright
            ),
            "cw"
        );
    }

    #[test]
    fn iso_insert_parser_valid_and_invalid_codes() {
        let cases = [
            ("CNMG120408", 'C', 80.0, 12.9, false),
            ("DNMG150604", 'D', 55.0, 15.5, false),
            ("VNMG160404", 'V', 35.0, 16.6, false),
            ("CCMT09T304", 'C', 80.0, 9.7, false),
            ("DCMT11T304", 'D', 55.0, 11.6, false),
            ("WNMG080408", 'W', 80.0, 8.7, false),
            ("TNMG160404", 'T', 60.0, 16.5, false),
            ("SNMG120408", 'S', 90.0, 12.7, false),
            ("RCMT120400", 'R', 360.0, 12.0, true),
            ("CNMG120408-PM", 'C', 80.0, 12.9, false),
            ("CNMG432", 'C', 80.0, 12.9, false),
        ];
        for (code, shape, angle, edge, is_round) in cases {
            let parsed = IsoInsertSpec::parse(code)
                .unwrap_or_else(|e| panic!("Expected '{}' to parse, got error: {}", code, e));
            assert_eq!(parsed.shape_char, shape, "shape for {code}");
            assert!((parsed.included_angle_deg - angle).abs() < 1e-6, "angle for {code}");
            assert!((parsed.edge_len_mm - edge).abs() < 0.15, "edge for {code}: {}", parsed.edge_len_mm);
            assert_eq!(parsed.is_round, is_round, "is_round for {code}");
        }

        for bogus in ["HELLO", "banana", "", "12345678", "XZMG120408", "CNMG12HELLO", "CZMG120408"] {
            assert!(
                IsoInsertSpec::parse(bogus).is_err(),
                "Bogus insert '{}' must be rejected",
                bogus
            );
        }
    }

    #[test]
    fn issue20_square_recess_caught_with_exact_geometry() {
        // Exact Issue #20 reproduction profile:
        // dia 40 -> square drop to dia 24 at Z=-15 -> dia 24 to Z=-35 -> dia 40 to Z=-55
        let waist: Vec<(f64, f64)> = vec![
            (0.0, 0.0),
            (20.0, 0.0),
            (20.0, -15.0),
            (12.0, -15.0),
            (12.0, -35.0),
            (20.0, -35.0),
            (20.0, -55.0),
        ];

        let cnmg = TurningToolEnvelope::from_tool_params(
            Some("CNMG120408"),
            Some("right"),
            Some(95.0),
            0.8,
            false,
        )
        .unwrap();
        assert!((cnmg.trailing_clearance_deg - 5.0).abs() < 1e-6);

        let violations =
            check_turning_profile_accessibility(&waist, "od", &cnmg, HeadstockSide::Left);
        assert!(
            !violations.is_empty(),
            "Issue #20 square recess must be rejected for CNMG 95deg right-hand"
        );
        let v = &violations[0];
        assert_eq!(v.kind, "trailing_clearance");
        assert!((v.z_mm - (-15.0)).abs() < 1e-6);
        assert!((v.tool_clearance_deg - 5.0).abs() < 1e-6);
        assert!((v.required_angle_deg - 90.0).abs() < 1e-6);
        assert!(
            v.radial_overlap_mm >= 6.8 && v.radial_overlap_mm <= 8.05,
            "Expected radial overlap ~6.9..8.0mm, got {:.3}mm",
            v.radial_overlap_mm
        );

        // Direct G-code replay pose check at Issue #20 finish move `X24. Z-15.8` (CNMG120404 R0.4)
        let cnmg_fin = TurningToolEnvelope::from_tool_params(
            Some("CNMG120404"),
            Some("right"),
            Some(95.0),
            0.4,
            false,
        )
        .unwrap();
        let gouge = check_insert_wedge_gouge_at_pose(
            12.0,
            -15.8,
            "od",
            &cnmg_fin,
            &waist,
            HeadstockSide::Left,
        )
        .expect("Finish pose at X24 Z-15.8 must detect trailing-edge gouge into Z-15 step");
        assert!(
            gouge >= 6.8 && gouge <= 8.05,
            "Expected ~6.9..8.0mm radial gouge at X24 Z-15.8, got {:.3}mm",
            gouge
        );

        // Roughing plunge pose at `X24.5 Z-16.75` (CNMG120408 R0.8)
        let rough_gouge = check_insert_wedge_gouge_at_pose(
            12.25,
            -16.75,
            "od",
            &cnmg,
            &waist,
            HeadstockSide::Left,
        )
        .expect("Roughing pose at X24.5 Z-16.75 must detect trailing-edge gouge");
        assert!(
            rough_gouge >= 6.5 && rough_gouge <= 7.8,
            "Expected ~6.8..7.7mm radial roughing gouge, got {:.3}mm",
            rough_gouge
        );
    }

    #[test]
    fn vnmg_passes_35deg_back_taper_and_rejects_90deg_wall() {
        let vnmg = TurningToolEnvelope::from_tool_params(
            Some("VNMG160404"),
            Some("right"),
            Some(93.0),
            0.4,
            false,
        )
        .unwrap();
        assert!((vnmg.trailing_clearance_deg - 52.0).abs() < 1e-6);

        // 35° back-taper from dia 40 (r=20, z=-15) to dia 24 (r=12, z=-26.425)
        let dz_35 = 8.0 / 35.0_f64.to_radians().tan();
        let taper_35 = vec![
            (0.0, 0.0),
            (20.0, 0.0),
            (20.0, -15.0),
            (12.0, -15.0 - dz_35),
            (12.0, -40.0),
            (20.0, -40.0),
            (20.0, -55.0),
        ];

        // VNMG (52° trailing clearance) MUST PASS 35° back-taper cleanly
        let vnmg_v =
            check_turning_profile_accessibility(&taper_35, "od", &vnmg, HeadstockSide::Left);
        assert!(
            vnmg_v.is_empty(),
            "VNMG 35deg (52deg clearance) should clear 35deg back-taper, got: {:?}",
            vnmg_v
        );

        // CNMG (5° trailing clearance) MUST FAIL the exact same 35° back-taper
        let cnmg = TurningToolEnvelope::from_tool_params(
            Some("CNMG120404"),
            Some("right"),
            Some(95.0),
            0.4,
            false,
        )
        .unwrap();
        let cnmg_v =
            check_turning_profile_accessibility(&taper_35, "od", &cnmg, HeadstockSide::Left);
        assert!(
            !cnmg_v.is_empty(),
            "CNMG 80deg (5deg clearance) must reject 35deg back-taper"
        );

        // VNMG MUST REJECT a 90° square wall
        let square_wall = vec![
            (0.0, 0.0),
            (20.0, 0.0),
            (20.0, -15.0),
            (12.0, -15.0),
            (12.0, -35.0),
            (20.0, -35.0),
            (20.0, -55.0),
        ];
        let vnmg_sq =
            check_turning_profile_accessibility(&square_wall, "od", &vnmg, HeadstockSide::Left);
        assert!(
            !vnmg_sq.is_empty(),
            "VNMG 35deg (52deg clearance) must reject 90deg square wall"
        );
    }

    #[test]
    fn standard_monotonic_shafts_and_id_bores_pass_cleanly() {
        // drive_shaft_lathe.cnc OD profile
        let drive_shaft_od = vec![
            (0.0, 0.0),
            (10.5, 0.0),
            (12.0, -1.5),
            (12.0, -24.5),
            (13.5, -26.0),
            (17.0, -26.0),
            (17.0, -57.0),
            (18.0, -58.0),
            (21.0, -58.0),
            (21.0, -85.0),
        ];
        let cnmg = TurningToolEnvelope::from_tool_params(
            Some("CNMG120408"),
            Some("right"),
            Some(95.0),
            0.8,
            false,
        )
        .unwrap();
        let vnmg = TurningToolEnvelope::from_tool_params(
            Some("VNMG160404"),
            Some("right"),
            Some(93.0),
            0.4,
            false,
        )
        .unwrap();
        assert!(
            check_turning_profile_accessibility(&drive_shaft_od, "od", &cnmg, HeadstockSide::Left)
                .is_empty()
        );
        assert!(
            check_turning_profile_accessibility(&drive_shaft_od, "od", &vnmg, HeadstockSide::Left)
                .is_empty()
        );
        // Zero gouge at valid profile poses on drive_shaft_lathe
        assert!(check_insert_wedge_gouge_at_pose(
            12.0,
            -24.5,
            "od",
            &cnmg,
            &drive_shaft_od,
            HeadstockSide::Left
        )
        .is_none());
        assert!(check_insert_wedge_gouge_at_pose(
            13.5,
            -26.0,
            "od",
            &cnmg,
            &drive_shaft_od,
            HeadstockSide::Left
        )
        .is_none());
        assert!(check_insert_wedge_gouge_at_pose(
            17.0,
            -57.0,
            "od",
            &vnmg,
            &drive_shaft_od,
            HeadstockSide::Left
        )
        .is_none());
        // Zero gouge at a true 90° square OD shoulder corner
        let square_shaft = vec![(0.0, 0.0), (12.0, 0.0), (12.0, -26.0), (17.0, -26.0), (17.0, -58.0)];
        assert!(check_insert_wedge_gouge_at_pose(
            12.0,
            -26.0,
            "od",
            &cnmg,
            &square_shaft,
            HeadstockSide::Left
        )
        .is_none());

        // drive_shaft_lathe.cnc ID bearing bore (steps inward from dia 18 -> dia 14 at bottom)
        let id_bore = vec![(9.0, 0.0), (9.0, -32.0), (7.0, -32.0)];
        let bore_tool = TurningToolEnvelope::from_tool_params(
            Some("CCMT09T304"),
            Some("right"),
            Some(95.0),
            0.4,
            true,
        )
        .unwrap();
        assert!(
            check_turning_profile_accessibility(&id_bore, "id", &bore_tool, HeadstockSide::Left)
                .is_empty()
        );
        assert!(check_insert_wedge_gouge_at_pose(
            9.0,
            -32.0,
            "id",
            &bore_tool,
            &id_bore,
            HeadstockSide::Left
        )
        .is_none());

        // ID internal undercut (dia 14 neck -> dia 22 recess) MUST BE CAUGHT!
        let id_recess = vec![(7.0, 0.0), (7.0, -10.0), (11.0, -10.0), (11.0, -30.0)];
        let id_v =
            check_turning_profile_accessibility(&id_recess, "id", &bore_tool, HeadstockSide::Left);
        assert!(
            !id_v.is_empty(),
            "ID internal square undercut must be flagged for 95deg CCMT boring bar"
        );
    }

    #[test]
    fn approach_angle_validation_and_wedge_polygon() {
        assert!(TurningToolEnvelope::from_tool_params(
            Some("CNMG120408"),
            Some("right"),
            Some(1.0),
            0.8,
            false
        )
        .is_err());
        assert!(TurningToolEnvelope::from_tool_params(
            Some("CNMG120408"),
            Some("right"),
            Some(720.0),
            0.8,
            false
        )
        .is_err());

        // 75° lead angle holder cannot cut a 90° square OD shoulder
        let lead_75 = TurningToolEnvelope::from_tool_params(
            Some("CNMG120408"),
            Some("right"),
            Some(75.0),
            0.8,
            false,
        )
        .unwrap();
        let shoulder = vec![(12.0, 0.0), (12.0, -26.0), (17.0, -26.0), (17.0, -50.0)];
        let v = check_turning_profile_accessibility(&shoulder, "od", &lead_75, HeadstockSide::Left);
        assert!(!v.is_empty() && v[0].kind == "leading_clearance");

        // Wedge polygon has finite coordinates for all hands
        for hand in ["right", "left", "neutral"] {
            let env = TurningToolEnvelope::from_tool_params(
                Some("VNMG160404"),
                Some(hand),
                None,
                0.4,
                false,
            )
            .unwrap();
            let poly = env.wedge_polygon_at(12.0, -15.0, "od", HeadstockSide::Left);
            assert!(poly.len() >= 6);
            assert!(poly.iter().all(|(r, z)| r.is_finite() && z.is_finite()));
        }
    }

    #[test]
    fn beam_deflection_and_material_mechanics_physics() {
        let steel = material_mechanics("4140 Alloy Steel");
        assert!((steel.youngs_modulus_gpa - 205.0).abs() < 1e-6);
        assert!((material_mechanics("6061-T6 Aluminum").youngs_modulus_gpa - 69.0).abs() < 1e-6);
        assert!((material_mechanics("Ti-6Al-4V").youngs_modulus_gpa - 114.0).abs() < 1e-6);
        assert!((material_mechanics("304 Stainless").youngs_modulus_gpa - 193.0).abs() < 1e-6);
        assert!((material_mechanics("Delrin Acetal").youngs_modulus_gpa - 3.1).abs() < 1e-6);

        // Slender unsupported 20mm bar, 140mm overhang (L/D = 7.0), doc 2mm, feed 0.25mm/rev
        let unsupported = evaluate_lathe_beam_deflection(140.0, 20.0, 0.0, 2.0, 0.25, &steel, false);
        assert!((unsupported.ld_ratio - 7.0).abs() < 1e-6);
        assert!(unsupported.deflection_mm > 0.20, "got {}", unsupported.deflection_mm);

        // Same cut with tailstock support reduces deflection by 10x (< 0.05mm)
        let supported = evaluate_lathe_beam_deflection(140.0, 20.0, 0.0, 2.0, 0.25, &steel, true);
        assert!((supported.deflection_mm * 10.0 - unsupported.deflection_mm).abs() < 1e-9);
        assert!(supported.deflection_mm < 0.05);

        // Hollow tube deflects more than solid bar of same OD
        let tube = evaluate_lathe_beam_deflection(140.0, 20.0, 14.0, 2.0, 0.25, &steel, false);
        assert!(tube.deflection_mm > unsupported.deflection_mm);
    }

    #[test]
    fn drill_point_cone_and_blind_tap_clearance() {
        // 118° twist drill: h = D / (2 tan 59°) ≈ 0.30043 * D
        let cone5 = drill_point_cone_mm(5.0, 118.0);
        assert!((cone5 - 1.50215).abs() < 1e-3, "got {cone5}");
        assert_eq!(drill_point_cone_mm(10.0, 180.0), 0.0);

        // M8x1.25 tap (depth 15mm, lead 2.5 threads = 3.125mm) in Ø6.8mm 118° hole (cone = 2.043mm):
        // Needs drill_depth >= 15 + 3.125 + 2.043 = 20.168mm
        let safe = blind_tap_clearance_check(21.0, 6.8, 118.0, 15.0, 1.25, 2.5);
        assert!(safe.is_ok());
        assert!((safe.unwrap() - 0.832).abs() < 0.01);

        // Shallow 18mm drill bottoms out by ~2.168mm!
        let bottoming = blind_tap_clearance_check(18.0, 6.8, 118.0, 15.0, 1.25, 2.5);
        assert!(bottoming.is_err());
        assert!((bottoming.unwrap_err() - 2.168).abs() < 0.01);
    }
}
