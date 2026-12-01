//! ClearNC 4-Layer Composable Machine Architecture Registry (Layers 2, 3 & 4).
//!
//! - Layer 1 (Built-in Kinematic & Machining Archetypes): `mill_3axis`, `mill_5axis`, `lathe`, `mill_turn`
//! - Layer 2 (First-Class Controller Dialects + Paired Verifiers): `ControllerDialect`
//! - Layer 3 (Declarative Machine Definition Profiles): `MachineProfile` (Single Source of Truth)
//! - Layer 4 (Certification Tiers & Onboarding Validation): `CertificationTier` + `validate_machine_profile`

pub mod lathe;
pub mod mill3;
pub mod mill5;
pub mod millturn;

use serde::{Deserialize, Serialize};

/// Known Layer 1 kinematic archetype identifiers enforced by `validate_machine_profile`.
pub const KNOWN_ARCHETYPES: &[&str] = &[
    "vmc_3axis",
    "trunnion_ac",
    "trunnion_bc",
    "head_table_bc",
    "lathe_2axis",
    "integrex_mill_turn_bc",
    "hmc_4axis_b",
    "mill_turn_bc",
    "trunnion_ac_turn",
];

fn default_file_extension() -> String {
    ".nc".into()
}

/// Layer 2: First-class controller dialect families paired with independent post-G-code verifiers.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ControllerDialect {
    MitsubishiM80,
    FanucIso,
    MazakEia,
    Siemens840d,
    SyntecTurn,
    HaasNgc,
    SyntecMill,
    BrotherSpeedio,
    OkumaOsp,
}

impl ControllerDialect {
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::MitsubishiM80 => "mitsubishi_m80",
            Self::FanucIso => "fanuc_iso",
            Self::MazakEia => "mazak_eia",
            Self::Siemens840d => "siemens_840d",
            Self::SyntecTurn => "syntec_turn",
            Self::HaasNgc => "haas_ngc",
            Self::SyntecMill => "syntec_mill",
            Self::BrotherSpeedio => "brother_speedio",
            Self::OkumaOsp => "okuma_osp",
        }
    }

    pub fn display_name(&self) -> &'static str {
        match self {
            Self::MitsubishiM80 => "Mitsubishi M80 ISO",
            Self::FanucIso => "FANUC ISO",
            Self::MazakEia => "Mazak EIA/ISO",
            Self::Siemens840d => "Siemens SINUMERIK",
            Self::SyntecTurn => "Syntec ISO Turning",
            Self::HaasNgc => "Haas NGC",
            Self::SyntecMill => "Syntec 21MA ISO",
            Self::BrotherSpeedio => "Brother CNC-D00",
            Self::OkumaOsp => "Okuma OSP-P300/P500",
        }
    }

    /// Native controller NC file extension for Studio export and post-processor artifacts.
    pub fn file_extension(&self) -> &'static str {
        match self {
            Self::Siemens840d => ".mpf",
            Self::OkumaOsp => ".min",
            _ => ".nc",
        }
    }
}

/// Layer 4: Transparent machine trust & verification tier displayed in Studio and catalog.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CertificationTier {
    SpecVerified,
    ControllerVerified,
    ShopFloorProven,
}

impl CertificationTier {
    pub fn label(&self) -> &'static str {
        match self {
            Self::SpecVerified => "Spec-Verified",
            Self::ControllerVerified => "Controller-Verified",
            Self::ShopFloorProven => "Shop-Floor Proven",
        }
    }
}

/// Controller-native rigid tapping protocol (Layer 2 dialect invariant).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RigidTapStyle {
    /// Mitsubishi M80: `G99 G84 ... ,R1 S.. ,S..`
    MitsubishiCommaR1,
    /// Fanuc / Mazak EIA / Syntec 21MA: standalone `M29 S..` followed by `G99 G84 ...`
    FanucM29,
    /// Haas NGC: native synchronous `G99 G84 ...` (no preceding `M29` required)
    HaasDirectG84,
    /// Siemens SINUMERIK: native `MCALL CYCLE84(...)` + `MCALL` (no `M29`)
    SiemensCycle84,
    /// Brother Speedio: native `G99 G77 ... I<pitch> [Q<peck>]` with `S > 0` + `G80` (NO `M29`, NO `F`)
    BrotherG77,
    /// Okuma OSP: `G71 Z<ret>` + `G284 ... F<feed> M53` + `G80` (no `M29`)
    OkumaG284,
}

/// Controller-native safe Z / machine-home retract style.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SafeHomeStyle {
    /// Standard ISO / Fanuc / Mitsubishi / Mazak: `G91 G28 Z0.` / `G90`
    #[default]
    G91G28Z0,
    /// Haas NGC: `G53 G00 Z0.`
    HaasG53Z0,
    /// Siemens SINUMERIK: `SUPA G00 Z0. D0`
    SiemensSupaZ0,
    /// Okuma OSP: `G30 P1`
    OkumaG30P1,
    /// Heidenhain TNC: `L Z+0 R0 FMAX M91`
    HeidenhainM91,
}

/// Physical kinematics & machine work-envelope metadata (Layer 3).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MachineKinematics {
    /// Archetype key (`vmc_3axis`, `trunnion_ac`, `trunnion_bc`, `head_table_bc`, `lathe_2axis`, `integrex_mill_turn_bc`, etc.).
    pub archetype: String,
    pub x_travel_mm: f64,
    pub y_travel_mm: f64,
    pub z_travel_mm: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub a_limits_deg: Option<[f64; 2]>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub b_limits_deg: Option<[f64; 2]>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub c_limits_deg: Option<[f64; 2]>,
    pub max_spindle_rpm: u32,
    pub taper: String,
    pub has_sub_spindle: bool,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub clearance_sphere_rad_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tool_capacity: Option<u16>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub chuck_size_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rapid_xyz_m_min: Option<[f64; 3]>,
}

/// Declarative controller option flags and M/G-code mappings (Layer 3).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MachineOptions {
    pub emit_g52_reset: bool,
    pub prestage_next_tool: bool,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub smoothing_on: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub smoothing_off: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub tsc_on_mcode: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub tsc_off_mcode: Option<String>,
    pub rigid_tap_style: RigidTapStyle,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub rotary_unclamp_mcode: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub rotary_clamp_mcode: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub c_axis_unclamp_mcode: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub c_axis_clamp_mcode: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub work_plane_code: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub rtcp_code: Option<String>,
    /// Exact controller banner string emitted in NC header comments (preserves golden baselines).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub header_controller_label: Option<String>,
    /// Native Siemens hole cycles instead of ISO `G81/G83/G84`: `MCALL CYCLE81/83/84` on 3-axis,
    /// one `CYCLE81/83/84` call per hole in the tilted plane on 5-axis. On for every Siemens profile.
    #[serde(default)]
    pub emit_siemens_native_cycles: bool,
    /// Opt-in flag enabling rotary limit remapping (e.g., asymmetric `trunnion_ac` flips)
    /// without disturbing legacy `trunnion_ac` golden hashes.
    #[serde(default)]
    pub remap_rotary_to_limits: bool,
    #[serde(default)]
    pub safe_home_style: SafeHomeStyle,
    #[serde(default)]
    pub use_concurrent_atc: bool,
}

impl Default for MachineOptions {
    fn default() -> Self {
        Self {
            emit_g52_reset: false,
            prestage_next_tool: false,
            smoothing_on: None,
            smoothing_off: None,
            tsc_on_mcode: None,
            tsc_off_mcode: None,
            rigid_tap_style: RigidTapStyle::FanucM29,
            rotary_unclamp_mcode: None,
            rotary_clamp_mcode: None,
            c_axis_unclamp_mcode: None,
            c_axis_clamp_mcode: None,
            work_plane_code: None,
            rtcp_code: None,
            header_controller_label: None,
            emit_siemens_native_cycles: false,
            remap_rotary_to_limits: false,
            safe_home_style: SafeHomeStyle::G91G28Z0,
            use_concurrent_atc: false,
        }
    }
}

/// Constrained, verifier-checked custom shop hook slots (Layer 3).
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct CustomMachineHooks {
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub program_header_lines: Vec<String>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub program_footer_lines: Vec<String>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub tool_change_prefix_lines: Vec<String>,
}

/// Layer 3: Declarative Machine Definition Profile (Single Source of Truth across engine, verifier & UI).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MachineProfile {
    pub id: String,
    pub name: String,
    pub manufacturer: String,
    pub model: String,
    pub controller_display: String,
    pub flavor: String,
    pub default: bool,
    pub dialect: ControllerDialect,
    #[serde(default = "default_file_extension")]
    pub file_extension: String,
    pub certification: CertificationTier,
    pub certification_label: String,
    pub summary: String,
    pub kinematics: MachineKinematics,
    pub options: MachineOptions,
    #[serde(default)]
    pub hooks: CustomMachineHooks,
}

impl MachineProfile {
    pub fn header_label(&self) -> String {
        self.options
            .header_controller_label
            .clone()
            .unwrap_or_else(|| self.id.to_ascii_uppercase())
    }

    pub fn file_extension(&self) -> &str {
        if self.file_extension.is_empty() {
            self.dialect.file_extension()
        } else {
            &self.file_extension
        }
    }
}

/// Return the canonical declarative machine catalog aggregated across all flavor modules.
pub fn builtin_machines() -> Vec<MachineProfile> {
    let mut all = Vec::with_capacity(64);
    all.extend(mill3::machines());
    all.extend(mill5::machines());
    all.extend(lathe::machines());
    all.extend(millturn::machines());
    all
}

/// Resolve a machine profile by exact ID (case-insensitive fallback).
pub fn resolve_machine(id: &str) -> Option<MachineProfile> {
    builtin_machines()
        .into_iter()
        .find(|m| m.id == id || m.id.eq_ignore_ascii_case(id))
}

/// Resolve a machine profile restricted to a specific machining flavor.
pub fn resolve_machine_for_flavor(id: &str, flavor: &str) -> Result<MachineProfile, String> {
    match resolve_machine(id) {
        Some(m) if m.flavor == flavor => Ok(m),
        Some(m) => Err(format!(
            "Machine '{}' belongs to flavor '{}', not '{}'.",
            m.id, m.flavor, flavor
        )),
        None => {
            let valid: Vec<String> = machines_for_flavor(flavor).into_iter().map(|m| m.id).collect();
            Err(format!(
                "Unsupported {} machine/controller '{}'. Supported: {}",
                flavor,
                id,
                valid.join(", ")
            ))
        }
    }
}

/// Return all machines belonging to a machining flavor.
pub fn machines_for_flavor(flavor: &str) -> Vec<MachineProfile> {
    builtin_machines()
        .into_iter()
        .filter(|m| m.flavor == flavor)
        .collect()
}

/// Return the default machine ID for a machining flavor.
pub fn default_machine_id(flavor: &str) -> &'static str {
    match flavor {
        "lathe" => "syntec_22ta",
        "mill_3axis" => "mitsubishi_m80",
        "mill_5axis" => "fanuc_5axis",
        "mill_turn" => "mazak_integrex_i200st",
        _ => "mitsubishi_m80",
    }
}

/// Layer 4 onboarding validator: enforces structural and safety invariants on any declarative MachineProfile.
pub fn validate_machine_profile(p: &MachineProfile) -> Result<(), Vec<String>> {
    let mut errs = Vec::new();
    if p.id.trim().is_empty() {
        errs.push("machine.id must not be empty".into());
    }
    if p.manufacturer.trim().is_empty() || p.model.trim().is_empty() {
        errs.push(format!("machine '{}' must declare manufacturer and model", p.id));
    }
    if !matches!(p.flavor.as_str(), "mill_3axis" | "mill_5axis" | "lathe" | "mill_turn") {
        errs.push(format!("machine '{}' has unsupported flavor '{}'", p.id, p.flavor));
    }
    if !KNOWN_ARCHETYPES.contains(&p.kinematics.archetype.as_str()) {
        errs.push(format!(
            "machine '{}' has unsupported kinematic archetype '{}'",
            p.id, p.kinematics.archetype
        ));
    }
    if !p.file_extension.starts_with('.') || p.file_extension.len() < 2 {
        errs.push(format!(
            "machine '{}' file_extension '{}' must start with '.' (e.g. '.nc', '.mpf')",
            p.id, p.file_extension
        ));
    }
    if p.kinematics.max_spindle_rpm == 0 {
        errs.push(format!("machine '{}' max_spindle_rpm must be > 0", p.id));
    }
    if p.kinematics.x_travel_mm <= 0.0 || p.kinematics.z_travel_mm <= 0.0 {
        errs.push(format!("machine '{}' must have positive X and Z travel limits", p.id));
    }
    if p.options.smoothing_on.is_some() != p.options.smoothing_off.is_some() {
        errs.push(format!(
            "machine '{}' must pair smoothing_on and smoothing_off together for safe cancellation",
            p.id
        ));
    }
    if p.options.rotary_unclamp_mcode.is_some() != p.options.rotary_clamp_mcode.is_some() {
        errs.push(format!(
            "machine '{}' must pair rotary_unclamp_mcode and rotary_clamp_mcode together",
            p.id
        ));
    }
    if p.options.c_axis_unclamp_mcode.is_some() != p.options.c_axis_clamp_mcode.is_some() {
        errs.push(format!(
            "machine '{}' must pair c_axis_unclamp_mcode and c_axis_clamp_mcode together",
            p.id
        ));
    }
    if p.dialect == ControllerDialect::HaasNgc && p.flavor == "lathe" && p.options.smoothing_on.is_some() {
        errs.push(format!(
            "machine '{}' is a Haas NGC lathe and must not set smoothing_on (G187 is mill-only)",
            p.id
        ));
    }
    if p.dialect == ControllerDialect::OkumaOsp
        && p.flavor == "lathe"
        && p.options
            .tsc_on_mcode
            .as_deref()
            .is_some_and(|m| m.eq_ignore_ascii_case("M51"))
    {
        errs.push(format!(
            "machine '{}' is an Okuma OSP-L lathe and must not set tsc_on_mcode to M51 (air blower/aux on OSP-L, not TSC)",
            p.id
        ));
    }
    if p.kinematics.archetype == "hmc_4axis_b" && !matches!(p.flavor.as_str(), "mill_3axis" | "mill_5axis") {
        errs.push(format!(
            "machine '{}' with archetype 'hmc_4axis_b' must belong to flavor 'mill_3axis' or 'mill_5axis'",
            p.id
        ));
    }
    if p.flavor == "mill_5axis" {
        match p.kinematics.archetype.as_str() {
            "trunnion_ac" | "trunnion_ac_turn" => {
                if p.kinematics.a_limits_deg.is_none() || p.kinematics.c_limits_deg.is_none() {
                    errs.push(format!(
                        "machine '{}' ({}) must declare both a_limits_deg and c_limits_deg",
                        p.id, p.kinematics.archetype
                    ));
                }
            }
            "trunnion_bc" | "head_table_bc" => {
                if p.kinematics.b_limits_deg.is_none() || p.kinematics.c_limits_deg.is_none() {
                    errs.push(format!(
                        "machine '{}' ({}) must declare both b_limits_deg and c_limits_deg",
                        p.id, p.kinematics.archetype
                    ));
                }
            }
            _ => {
                let axis_count = [
                    p.kinematics.a_limits_deg.is_some(),
                    p.kinematics.b_limits_deg.is_some(),
                    p.kinematics.c_limits_deg.is_some(),
                ]
                .into_iter()
                .filter(|&b| b)
                .count();
                if axis_count < 2 {
                    errs.push(format!(
                        "machine '{}' (mill_5axis) must declare at least two rotary axis limits",
                        p.id
                    ));
                }
            }
        }
        if !p.kinematics.clearance_sphere_rad_mm.is_some_and(|r| r > 0.0) {
            errs.push(format!(
                "machine '{}' (mill_5axis) must declare a positive clearance_sphere_rad_mm",
                p.id
            ));
        }
    }
    for (name, lim) in [
        ("A", p.kinematics.a_limits_deg),
        ("B", p.kinematics.b_limits_deg),
        ("C", p.kinematics.c_limits_deg),
    ] {
        if let Some([lo, hi]) = lim {
            if lo >= hi {
                errs.push(format!(
                    "machine '{}' rotary {}_limits_deg must satisfy min < max (got [{}, {}])",
                    p.id, name, lo, hi
                ));
            }
        }
    }
    if errs.is_empty() { Ok(()) } else { Err(errs) }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn wave2_dialects_metadata_and_validation_rules() {
        assert_eq!(ControllerDialect::BrotherSpeedio.as_str(), "brother_speedio");
        assert_eq!(ControllerDialect::BrotherSpeedio.display_name(), "Brother CNC-D00");
        assert_eq!(ControllerDialect::BrotherSpeedio.file_extension(), ".nc");

        assert_eq!(ControllerDialect::OkumaOsp.as_str(), "okuma_osp");
        assert_eq!(ControllerDialect::OkumaOsp.display_name(), "Okuma OSP-P300/P500");
        assert_eq!(ControllerDialect::OkumaOsp.file_extension(), ".min");

        // hmc_4axis_b on mill_3axis with optional B-axis limits validates cleanly
        let hmc = MachineProfile {
            id: "test_hmc".into(),
            name: "Test HMC".into(),
            manufacturer: "Makino".into(),
            model: "a51nx".into(),
            controller_display: "FANUC 31i-B".into(),
            flavor: "mill_3axis".into(),
            default: false,
            dialect: ControllerDialect::FanucIso,
            file_extension: ".nc".into(),
            certification: CertificationTier::ControllerVerified,
            certification_label: CertificationTier::ControllerVerified.label().into(),
            summary: "4-axis HMC test".into(),
            kinematics: MachineKinematics {
                archetype: "hmc_4axis_b".into(),
                x_travel_mm: 560.0,
                y_travel_mm: 640.0,
                z_travel_mm: 640.0,
                a_limits_deg: None,
                b_limits_deg: Some([-360.0, 360.0]),
                c_limits_deg: None,
                max_spindle_rpm: 14000,
                taper: "BT40".into(),
                has_sub_spindle: false,
                clearance_sphere_rad_mm: None,
                tool_capacity: Some(60),
                chuck_size_mm: None,
                rapid_xyz_m_min: Some([60.0, 60.0, 60.0]),
            },
            options: MachineOptions::default(),
            hooks: CustomMachineHooks::default(),
        };
        assert!(validate_machine_profile(&hmc).is_ok());

        // Okuma OSP-L lathe must reject M51 as tsc_on_mcode
        let bad_okuma_lathe = MachineProfile {
            id: "test_okuma_lathe".into(),
            name: "Test Okuma Lathe".into(),
            manufacturer: "Okuma".into(),
            model: "LB3000 EX II".into(),
            controller_display: "Okuma OSP-P300L".into(),
            flavor: "lathe".into(),
            default: false,
            dialect: ControllerDialect::OkumaOsp,
            file_extension: ".min".into(),
            certification: CertificationTier::ControllerVerified,
            certification_label: CertificationTier::ControllerVerified.label().into(),
            summary: "Okuma lathe M51 test".into(),
            kinematics: MachineKinematics {
                archetype: "lathe_2axis".into(),
                x_travel_mm: 260.0,
                y_travel_mm: 0.0,
                z_travel_mm: 510.0,
                a_limits_deg: None,
                b_limits_deg: None,
                c_limits_deg: None,
                max_spindle_rpm: 5000,
                taper: "V12".into(),
                has_sub_spindle: false,
                clearance_sphere_rad_mm: None,
                tool_capacity: Some(12),
                chuck_size_mm: Some(254.0),
                rapid_xyz_m_min: Some([25.0, 0.0, 30.0]),
            },
            options: MachineOptions {
                tsc_on_mcode: Some("M51".into()),
                tsc_off_mcode: Some("M09".into()),
                ..MachineOptions::default()
            },
            hooks: CustomMachineHooks::default(),
        };
        assert!(validate_machine_profile(&bad_okuma_lathe).is_err());
    }
}
