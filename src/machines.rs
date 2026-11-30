//! ClearNC 4-Layer Composable Machine Architecture Registry (Layers 2, 3 & 4).
//!
//! - Layer 1 (Built-in Kinematic & Machining Archetypes): `mill_3axis`, `mill_5axis`, `lathe`, `mill_turn`
//! - Layer 2 (First-Class Controller Dialects + Paired Verifiers): `ControllerDialect`
//! - Layer 3 (Declarative Machine Definition Profiles): `MachineProfile` (Single Source of Truth)
//! - Layer 4 (Certification Tiers & Onboarding Validation): `CertificationTier` + `validate_machine_profile`

use serde::{Deserialize, Serialize};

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
    /// Fanuc / Mazak EIA: `M29 S..` followed by `G99 G84 ...`
    FanucM29,
    /// Haas NGC: native synchronous `G99 G84 ...` (no preceding `M29` required)
    HaasDirectG84,
}

/// Physical kinematics & machine work-envelope metadata (Layer 3).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MachineKinematics {
    /// Archetype key (`vmc_3axis`, `trunnion_ac`, `head_table_bc`, `lathe_2axis`, `integrex_mill_turn_bc`).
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
    #[serde(skip_serializing_if = "Option::is_none")]
    pub work_plane_code: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub rtcp_code: Option<String>,
    /// Exact controller banner string emitted in NC header comments (preserves golden baselines).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub header_controller_label: Option<String>,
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
}

/// Return the canonical declarative machine catalog (18 verified machines across 9 OEMs and 4 flavors).
pub fn builtin_machines() -> Vec<MachineProfile> {
    vec![
        // ====================================================================
        // 3-AXIS MILLING (7 machines)
        // ====================================================================
        MachineProfile {
            id: "mitsubishi_m80".into(),
            name: "Mitsubishi M80".into(),
            manufacturer: "Mitsubishi Electric".into(),
            model: "M80 3-Axis VMC".into(),
            controller_display: "Mitsubishi M80".into(),
            flavor: "mill_3axis".into(),
            default: true,
            dialect: ControllerDialect::MitsubishiM80,
            certification: CertificationTier::ControllerVerified,
            certification_label: CertificationTier::ControllerVerified.label().into(),
            summary: "Mitsubishi M80 3-axis VMC with G52 safety resets, ,R1 rigid tapping, and Macro B/Renishaw pickup.".into(),
            kinematics: MachineKinematics {
                archetype: "vmc_3axis".into(),
                x_travel_mm: 800.0,
                y_travel_mm: 500.0,
                z_travel_mm: 500.0,
                a_limits_deg: None,
                b_limits_deg: None,
                c_limits_deg: None,
                max_spindle_rpm: 12000,
                taper: "BT40".into(),
                has_sub_spindle: false,
                clearance_sphere_rad_mm: None,
            },
            options: MachineOptions {
                emit_g52_reset: true,
                prestage_next_tool: false,
                smoothing_on: None,
                smoothing_off: None,
                tsc_on_mcode: None,
                tsc_off_mcode: None,
                rigid_tap_style: RigidTapStyle::MitsubishiCommaR1,
                rotary_unclamp_mcode: None,
                rotary_clamp_mcode: None,
                work_plane_code: None,
                rtcp_code: None,
                header_controller_label: None,
            },
            hooks: CustomMachineHooks::default(),
        },
        MachineProfile {
            id: "fanuc_mill".into(),
            name: "Fanuc ISO Mill".into(),
            manufacturer: "FANUC".into(),
            model: "0i-MF Plus VMC".into(),
            controller_display: "FANUC 0i-MF Plus".into(),
            flavor: "mill_3axis".into(),
            default: false,
            dialect: ControllerDialect::FanucIso,
            certification: CertificationTier::ControllerVerified,
            certification_label: CertificationTier::ControllerVerified.label().into(),
            summary: "Standard FANUC ISO 3-axis vertical machining center with M29 + G84 rigid tapping and compact modal output.".into(),
            kinematics: MachineKinematics {
                archetype: "vmc_3axis".into(),
                x_travel_mm: 1000.0,
                y_travel_mm: 550.0,
                z_travel_mm: 550.0,
                a_limits_deg: None,
                b_limits_deg: None,
                c_limits_deg: None,
                max_spindle_rpm: 12000,
                taper: "BT40".into(),
                has_sub_spindle: false,
                clearance_sphere_rad_mm: None,
            },
            options: MachineOptions {
                emit_g52_reset: false,
                prestage_next_tool: false,
                smoothing_on: None,
                smoothing_off: None,
                tsc_on_mcode: None,
                tsc_off_mcode: None,
                rigid_tap_style: RigidTapStyle::FanucM29,
                rotary_unclamp_mcode: None,
                rotary_clamp_mcode: None,
                work_plane_code: None,
                rtcp_code: None,
                header_controller_label: None,
            },
            hooks: CustomMachineHooks::default(),
        },
        MachineProfile {
            id: "mazak_matrix_nexus2".into(),
            name: "Mazak VCN-700D II (Matrix Nexus 2)".into(),
            manufacturer: "Mazak".into(),
            model: "VCN-700D II".into(),
            controller_display: "Mazatrol Matrix Nexus 2 (EIA)".into(),
            flavor: "mill_3axis".into(),
            default: false,
            dialect: ControllerDialect::MazakEia,
            certification: CertificationTier::SpecVerified,
            certification_label: CertificationTier::SpecVerified.label().into(),
            summary: "Heavy-duty CAT50 3-axis VMC with G05 P2 high-speed smoothing, M51 through-spindle coolant, and ATC tool pre-staging.".into(),
            kinematics: MachineKinematics {
                archetype: "vmc_3axis".into(),
                x_travel_mm: 1740.0,
                y_travel_mm: 700.0,
                z_travel_mm: 720.0,
                a_limits_deg: None,
                b_limits_deg: None,
                c_limits_deg: None,
                max_spindle_rpm: 10000,
                taper: "CAT50".into(),
                has_sub_spindle: false,
                clearance_sphere_rad_mm: None,
            },
            options: MachineOptions {
                emit_g52_reset: false,
                prestage_next_tool: true,
                smoothing_on: Some("G05 P2 (MAZAK HIGH-SPEED SMOOTHING ON)".into()),
                smoothing_off: Some("G05 P0 (CANCEL HIGH-SPEED SMOOTHING)".into()),
                tsc_on_mcode: Some("M51".into()),
                tsc_off_mcode: Some("M09".into()),
                rigid_tap_style: RigidTapStyle::FanucM29,
                rotary_unclamp_mcode: None,
                rotary_clamp_mcode: None,
                work_plane_code: None,
                rtcp_code: None,
                header_controller_label: None,
            },
            hooks: CustomMachineHooks::default(),
        },
        MachineProfile {
            id: "haas_vf2ss".into(),
            name: "Haas VF-2SS (NGC)".into(),
            manufacturer: "Haas".into(),
            model: "VF-2SS".into(),
            controller_display: "Haas NGC".into(),
            flavor: "mill_3axis".into(),
            default: false,
            dialect: ControllerDialect::HaasNgc,
            certification: CertificationTier::SpecVerified,
            certification_label: CertificationTier::SpecVerified.label().into(),
            summary: "Super-speed CAT40 3-axis VMC with G187 P2 smoothing, M88/M89 through-spindle coolant, ATC pre-staging, and native G84 rigid tapping.".into(),
            kinematics: MachineKinematics {
                archetype: "vmc_3axis".into(),
                x_travel_mm: 762.0,
                y_travel_mm: 406.0,
                z_travel_mm: 508.0,
                a_limits_deg: None,
                b_limits_deg: None,
                c_limits_deg: None,
                max_spindle_rpm: 12000,
                taper: "CAT40".into(),
                has_sub_spindle: false,
                clearance_sphere_rad_mm: None,
            },
            options: MachineOptions {
                emit_g52_reset: false,
                prestage_next_tool: true,
                smoothing_on: Some("G187 P2 (HAAS SMOOTHING MEDIUM)".into()),
                smoothing_off: Some("G187 (RESET HAAS SMOOTHING)".into()),
                tsc_on_mcode: Some("M88".into()),
                tsc_off_mcode: Some("M89".into()),
                rigid_tap_style: RigidTapStyle::HaasDirectG84,
                rotary_unclamp_mcode: None,
                rotary_clamp_mcode: None,
                work_plane_code: None,
                rtcp_code: None,
                header_controller_label: Some("HAAS VF-2SS NGC".into()),
            },
            hooks: CustomMachineHooks::default(),
        },
        MachineProfile {
            id: "fanuc_robodrill_d21lib5".into(),
            name: "FANUC ROBODRILL D21LiB5 (31i-B5)".into(),
            manufacturer: "FANUC".into(),
            model: "ROBODRILL a-D21LiB5".into(),
            controller_display: "FANUC 31i-B5".into(),
            flavor: "mill_3axis".into(),
            default: false,
            dialect: ControllerDialect::FanucIso,
            certification: CertificationTier::SpecVerified,
            certification_label: CertificationTier::SpecVerified.label().into(),
            summary: "High-speed BT30 drill/tap center with 24,000 RPM spindle, AICC II G05.1 Q1 smoothing, and fast M29 rigid tapping.".into(),
            kinematics: MachineKinematics {
                archetype: "vmc_3axis".into(),
                x_travel_mm: 700.0,
                y_travel_mm: 400.0,
                z_travel_mm: 330.0,
                a_limits_deg: None,
                b_limits_deg: None,
                c_limits_deg: None,
                max_spindle_rpm: 24000,
                taper: "BT30".into(),
                has_sub_spindle: false,
                clearance_sphere_rad_mm: None,
            },
            options: MachineOptions {
                emit_g52_reset: false,
                prestage_next_tool: false,
                smoothing_on: Some("G05.1 Q1 (AICC II HIGH-SPEED SMOOTHING)".into()),
                smoothing_off: Some("G05.1 Q0 (CANCEL AICC II SMOOTHING)".into()),
                tsc_on_mcode: Some("M07".into()),
                tsc_off_mcode: Some("M09".into()),
                rigid_tap_style: RigidTapStyle::FanucM29,
                rotary_unclamp_mcode: None,
                rotary_clamp_mcode: None,
                work_plane_code: None,
                rtcp_code: None,
                header_controller_label: Some("FANUC ROBODRILL D21LIB5 31I-B5".into()),
            },
            hooks: CustomMachineHooks::default(),
        },
        MachineProfile {
            id: "dn_solutions_dnm5700".into(),
            name: "DN Solutions DNM 5700 (Fanuc 0i-MF Plus)".into(),
            manufacturer: "DN Solutions".into(),
            model: "DNM 5700".into(),
            controller_display: "FANUC 0i-MF Plus".into(),
            flavor: "mill_3axis".into(),
            default: false,
            dialect: ControllerDialect::FanucIso,
            certification: CertificationTier::SpecVerified,
            certification_label: CertificationTier::SpecVerified.label().into(),
            summary: "Job-shop CAT40/BT40 3-axis VMC with AICC G05.1 Q1 contour control, M07 TSC, next-tool pre-staging, and M29 rigid tapping.".into(),
            kinematics: MachineKinematics {
                archetype: "vmc_3axis".into(),
                x_travel_mm: 1050.0,
                y_travel_mm: 570.0,
                z_travel_mm: 510.0,
                a_limits_deg: None,
                b_limits_deg: None,
                c_limits_deg: None,
                max_spindle_rpm: 12000,
                taper: "CAT40".into(),
                has_sub_spindle: false,
                clearance_sphere_rad_mm: None,
            },
            options: MachineOptions {
                emit_g52_reset: false,
                prestage_next_tool: true,
                smoothing_on: Some("G05.1 Q1 (AICC CONTOUR CONTROL)".into()),
                smoothing_off: Some("G05.1 Q0 (CANCEL AICC CONTOUR CONTROL)".into()),
                tsc_on_mcode: Some("M07".into()),
                tsc_off_mcode: Some("M09".into()),
                rigid_tap_style: RigidTapStyle::FanucM29,
                rotary_unclamp_mcode: None,
                rotary_clamp_mcode: None,
                work_plane_code: None,
                rtcp_code: None,
                header_controller_label: Some("DN SOLUTIONS DNM 5700 FANUC 0I-MF PLUS".into()),
            },
            hooks: CustomMachineHooks::default(),
        },
        MachineProfile {
            id: "makino_f5".into(),
            name: "Makino F5 (Pro 6 / Fanuc 31i)".into(),
            manufacturer: "Makino".into(),
            model: "F5".into(),
            controller_display: "Makino Pro 6 (FANUC 31i)".into(),
            flavor: "mill_3axis".into(),
            default: false,
            dialect: ControllerDialect::FanucIso,
            certification: CertificationTier::SpecVerified,
            certification_label: CertificationTier::SpecVerified.label().into(),
            summary: "High-precision HSK-A63 mold & aerospace VMC with 20,000 RPM spindle, SGI.5 G05.1 Q1 smoothing, and ATC pre-staging.".into(),
            kinematics: MachineKinematics {
                archetype: "vmc_3axis".into(),
                x_travel_mm: 900.0,
                y_travel_mm: 500.0,
                z_travel_mm: 450.0,
                a_limits_deg: None,
                b_limits_deg: None,
                c_limits_deg: None,
                max_spindle_rpm: 20000,
                taper: "HSK-A63".into(),
                has_sub_spindle: false,
                clearance_sphere_rad_mm: None,
            },
            options: MachineOptions {
                emit_g52_reset: false,
                prestage_next_tool: true,
                smoothing_on: Some("G05.1 Q1 (SGI.5 HIGH-SPEED SMOOTHING)".into()),
                smoothing_off: Some("G05.1 Q0 (CANCEL SGI.5 SMOOTHING)".into()),
                tsc_on_mcode: Some("M07".into()),
                tsc_off_mcode: Some("M09".into()),
                rigid_tap_style: RigidTapStyle::FanucM29,
                rotary_unclamp_mcode: None,
                rotary_clamp_mcode: None,
                work_plane_code: None,
                rtcp_code: None,
                header_controller_label: Some("MAKINO F5 PRO 6 FANUC 31I".into()),
            },
            hooks: CustomMachineHooks::default(),
        },
        // ====================================================================
        // 5-AXIS MILLING (6 machines)
        // ====================================================================
        MachineProfile {
            id: "fanuc_5axis".into(),
            name: "Fanuc 30i/31i-B5 (G68.2 / G43.4)".into(),
            manufacturer: "FANUC".into(),
            model: "30i/31i-B5 5-Axis".into(),
            controller_display: "FANUC 30i/31i-B5".into(),
            flavor: "mill_5axis".into(),
            default: true,
            dialect: ControllerDialect::FanucIso,
            certification: CertificationTier::ControllerVerified,
            certification_label: CertificationTier::ControllerVerified.label().into(),
            summary: "5-axis machining center with G68.2 + G53.1 tilted work planes, G43.4 RTCP, M11/M10 rotary brakes, and G93 inverse-time feed.".into(),
            kinematics: MachineKinematics {
                archetype: "trunnion_ac".into(),
                x_travel_mm: 750.0,
                y_travel_mm: 650.0,
                z_travel_mm: 560.0,
                a_limits_deg: Some([-120.0, 30.0]),
                b_limits_deg: None,
                c_limits_deg: Some([-360.0, 360.0]),
                max_spindle_rpm: 15000,
                taper: "HSK-A63".into(),
                has_sub_spindle: false,
                clearance_sphere_rad_mm: Some(180.0),
            },
            options: MachineOptions {
                emit_g52_reset: false,
                prestage_next_tool: false,
                smoothing_on: None,
                smoothing_off: None,
                tsc_on_mcode: None,
                tsc_off_mcode: None,
                rigid_tap_style: RigidTapStyle::FanucM29,
                rotary_unclamp_mcode: Some("M11".into()),
                rotary_clamp_mcode: Some("M10".into()),
                work_plane_code: Some("G68.2".into()),
                rtcp_code: Some("G43.4".into()),
                header_controller_label: None,
            },
            hooks: CustomMachineHooks::default(),
        },
        MachineProfile {
            id: "mitsubishi_m80_5axis".into(),
            name: "Mitsubishi M80 5-Axis".into(),
            manufacturer: "Mitsubishi Electric".into(),
            model: "M80 5-Axis Trunnion".into(),
            controller_display: "Mitsubishi M80 5-Axis".into(),
            flavor: "mill_5axis".into(),
            default: false,
            dialect: ControllerDialect::MitsubishiM80,
            certification: CertificationTier::ControllerVerified,
            certification_label: CertificationTier::ControllerVerified.label().into(),
            summary: "Mitsubishi M80 5-axis trunnion with G68.2 + G53.1 tilted planes, G43.4 TCP, and G52 safety resets.".into(),
            kinematics: MachineKinematics {
                archetype: "trunnion_ac".into(),
                x_travel_mm: 700.0,
                y_travel_mm: 600.0,
                z_travel_mm: 520.0,
                a_limits_deg: Some([-120.0, 30.0]),
                b_limits_deg: None,
                c_limits_deg: Some([-360.0, 360.0]),
                max_spindle_rpm: 15000,
                taper: "BT40".into(),
                has_sub_spindle: false,
                clearance_sphere_rad_mm: Some(170.0),
            },
            options: MachineOptions {
                emit_g52_reset: true,
                prestage_next_tool: false,
                smoothing_on: None,
                smoothing_off: None,
                tsc_on_mcode: None,
                tsc_off_mcode: None,
                rigid_tap_style: RigidTapStyle::MitsubishiCommaR1,
                rotary_unclamp_mcode: Some("M11".into()),
                rotary_clamp_mcode: Some("M10".into()),
                work_plane_code: Some("G68.2".into()),
                rtcp_code: Some("G43.4".into()),
                header_controller_label: None,
            },
            hooks: CustomMachineHooks::default(),
        },
        MachineProfile {
            id: "siemens_840d".into(),
            name: "Siemens 840D (CYCLE800 / TRAORI)".into(),
            manufacturer: "Siemens".into(),
            model: "SINUMERIK 840D 5-Axis".into(),
            controller_display: "Siemens SINUMERIK 840D".into(),
            flavor: "mill_5axis".into(),
            default: false,
            dialect: ControllerDialect::Siemens840d,
            certification: CertificationTier::ControllerVerified,
            certification_label: CertificationTier::ControllerVerified.label().into(),
            summary: "Native SINUMERIK 840D / ONE 5-axis dialect with CYCLE800 tilted work planes, TRAORI/TRAFOOF 5-axis transformation, and D1 tool offsets.".into(),
            kinematics: MachineKinematics {
                archetype: "trunnion_ac".into(),
                x_travel_mm: 750.0,
                y_travel_mm: 650.0,
                z_travel_mm: 560.0,
                a_limits_deg: Some([-120.0, 30.0]),
                b_limits_deg: None,
                c_limits_deg: Some([-360.0, 360.0]),
                max_spindle_rpm: 18000,
                taper: "HSK-A63".into(),
                has_sub_spindle: false,
                clearance_sphere_rad_mm: Some(180.0),
            },
            options: MachineOptions {
                emit_g52_reset: false,
                prestage_next_tool: false,
                smoothing_on: None,
                smoothing_off: None,
                tsc_on_mcode: None,
                tsc_off_mcode: None,
                rigid_tap_style: RigidTapStyle::FanucM29,
                rotary_unclamp_mcode: None,
                rotary_clamp_mcode: None,
                work_plane_code: Some("CYCLE800".into()),
                rtcp_code: Some("TRAORI".into()),
                header_controller_label: Some("SIEMENS 840D".into()),
            },
            hooks: CustomMachineHooks::default(),
        },
        MachineProfile {
            id: "dmg_mori_dmu50_siemens".into(),
            name: "DMG MORI DMU 50 3rd Gen (SINUMERIK 840D)".into(),
            manufacturer: "DMG MORI".into(),
            model: "DMU 50 3rd Gen".into(),
            controller_display: "Siemens SINUMERIK 840D / ONE".into(),
            flavor: "mill_5axis".into(),
            default: false,
            dialect: ControllerDialect::Siemens840d,
            certification: CertificationTier::SpecVerified,
            certification_label: CertificationTier::SpecVerified.label().into(),
            summary: "5-axis universal swivel-rotary machining center running CELOS / SINUMERIK CYCLE800 + TRAORI with 15,000 RPM speedMASTER spindle.".into(),
            kinematics: MachineKinematics {
                archetype: "trunnion_ac".into(),
                x_travel_mm: 650.0,
                y_travel_mm: 520.0,
                z_travel_mm: 475.0,
                a_limits_deg: Some([-35.0, 110.0]),
                b_limits_deg: None,
                c_limits_deg: Some([-360.0, 360.0]),
                max_spindle_rpm: 15000,
                taper: "HSK-A63".into(),
                has_sub_spindle: false,
                clearance_sphere_rad_mm: Some(165.0),
            },
            options: MachineOptions {
                emit_g52_reset: false,
                prestage_next_tool: false,
                smoothing_on: None,
                smoothing_off: None,
                tsc_on_mcode: Some("M07".into()),
                tsc_off_mcode: Some("M09".into()),
                rigid_tap_style: RigidTapStyle::FanucM29,
                rotary_unclamp_mcode: None,
                rotary_clamp_mcode: None,
                work_plane_code: Some("CYCLE800".into()),
                rtcp_code: Some("TRAORI".into()),
                header_controller_label: Some("DMG MORI DMU 50 SINUMERIK 840D".into()),
            },
            hooks: CustomMachineHooks::default(),
        },
        MachineProfile {
            id: "makino_d500_fanuc".into(),
            name: "Makino D500 5-Axis (Pro 6 / Fanuc 31i-B5)".into(),
            manufacturer: "Makino".into(),
            model: "D500".into(),
            controller_display: "Makino Pro 6 (FANUC 31i-B5)".into(),
            flavor: "mill_5axis".into(),
            default: false,
            dialect: ControllerDialect::FanucIso,
            certification: CertificationTier::SpecVerified,
            certification_label: CertificationTier::SpecVerified.label().into(),
            summary: "High-precision 5-axis trunnion center with 20,000 RPM HSK-A63 spindle, G68.2 + G53.1 tilted planes, and G43.4 RTCP.".into(),
            kinematics: MachineKinematics {
                archetype: "trunnion_ac".into(),
                x_travel_mm: 550.0,
                y_travel_mm: 1000.0,
                z_travel_mm: 500.0,
                a_limits_deg: Some([-120.0, 30.0]),
                b_limits_deg: None,
                c_limits_deg: Some([-360.0, 360.0]),
                max_spindle_rpm: 20000,
                taper: "HSK-A63".into(),
                has_sub_spindle: false,
                clearance_sphere_rad_mm: Some(175.0),
            },
            options: MachineOptions {
                emit_g52_reset: false,
                prestage_next_tool: true,
                smoothing_on: None,
                smoothing_off: None,
                tsc_on_mcode: Some("M07".into()),
                tsc_off_mcode: Some("M09".into()),
                rigid_tap_style: RigidTapStyle::FanucM29,
                rotary_unclamp_mcode: Some("M11".into()),
                rotary_clamp_mcode: Some("M10".into()),
                work_plane_code: Some("G68.2".into()),
                rtcp_code: Some("G43.4".into()),
                header_controller_label: Some("MAKINO D500 PRO 6 FANUC 31I-B5".into()),
            },
            hooks: CustomMachineHooks::default(),
        },
        MachineProfile {
            id: "mazak_variaxis_i600".into(),
            name: "Mazak VARIAXIS i-600 (SmoothX EIA)".into(),
            manufacturer: "Mazak".into(),
            model: "VARIAXIS i-600".into(),
            controller_display: "Mazatrol SmoothX (EIA)".into(),
            flavor: "mill_5axis".into(),
            default: false,
            dialect: ControllerDialect::MazakEia,
            certification: CertificationTier::SpecVerified,
            certification_label: CertificationTier::SpecVerified.label().into(),
            summary: "Done-in-One 5-axis trunnion VMC in EIA/ISO mode with G68.2 + G53.1, G43.4 TCP, M51 through-spindle coolant, and 18,000 RPM spindle.".into(),
            kinematics: MachineKinematics {
                archetype: "trunnion_ac".into(),
                x_travel_mm: 510.0,
                y_travel_mm: 910.0,
                z_travel_mm: 510.0,
                a_limits_deg: Some([-120.0, 30.0]),
                b_limits_deg: None,
                c_limits_deg: Some([-360.0, 360.0]),
                max_spindle_rpm: 18000,
                taper: "CAT40".into(),
                has_sub_spindle: false,
                clearance_sphere_rad_mm: Some(180.0),
            },
            options: MachineOptions {
                emit_g52_reset: false,
                prestage_next_tool: true,
                smoothing_on: None,
                smoothing_off: None,
                tsc_on_mcode: Some("M51".into()),
                tsc_off_mcode: Some("M09".into()),
                rigid_tap_style: RigidTapStyle::FanucM29,
                rotary_unclamp_mcode: Some("M11".into()),
                rotary_clamp_mcode: Some("M10".into()),
                work_plane_code: Some("G68.2".into()),
                rtcp_code: Some("G43.4".into()),
                header_controller_label: Some("MAZAK VARIAXIS I-600 SMOOTHX EIA".into()),
            },
            hooks: CustomMachineHooks::default(),
        },
        // ====================================================================
        // 2-AXIS CNC LATHE (3 machines)
        // ====================================================================
        MachineProfile {
            id: "syntec_22ta".into(),
            name: "Syntec 22TA".into(),
            manufacturer: "Syntec".into(),
            model: "22TA CNC Lathe".into(),
            controller_display: "Syntec 22TA".into(),
            flavor: "lathe".into(),
            default: true,
            dialect: ControllerDialect::SyntecTurn,
            certification: CertificationTier::ControllerVerified,
            certification_label: CertificationTier::ControllerVerified.label().into(),
            summary: "Production 2-axis slant-bed CNC lathe with G96 CSS, G50 speed clamp, compiler-side TNRC finishing, and G92 threading.".into(),
            kinematics: MachineKinematics {
                archetype: "lathe_2axis".into(),
                x_travel_mm: 210.0,
                y_travel_mm: 0.0,
                z_travel_mm: 520.0,
                a_limits_deg: None,
                b_limits_deg: None,
                c_limits_deg: None,
                max_spindle_rpm: 4000,
                taper: "VDI40".into(),
                has_sub_spindle: false,
                clearance_sphere_rad_mm: None,
            },
            options: MachineOptions {
                emit_g52_reset: false,
                prestage_next_tool: false,
                smoothing_on: None,
                smoothing_off: None,
                tsc_on_mcode: None,
                tsc_off_mcode: None,
                rigid_tap_style: RigidTapStyle::FanucM29,
                rotary_unclamp_mcode: None,
                rotary_clamp_mcode: None,
                work_plane_code: None,
                rtcp_code: None,
                header_controller_label: None,
            },
            hooks: CustomMachineHooks::default(),
        },
        MachineProfile {
            id: "fanuc_lathe".into(),
            name: "Fanuc ISO Lathe".into(),
            manufacturer: "FANUC".into(),
            model: "0i-TF Plus Lathe".into(),
            controller_display: "FANUC 0i-TF Plus".into(),
            flavor: "lathe".into(),
            default: false,
            dialect: ControllerDialect::FanucIso,
            certification: CertificationTier::ControllerVerified,
            certification_label: CertificationTier::ControllerVerified.label().into(),
            summary: "Standard FANUC ISO 2-axis turning center with modal G00/G01/G02/G03 output, TNRC finishing, and G74/G92 cycles.".into(),
            kinematics: MachineKinematics {
                archetype: "lathe_2axis".into(),
                x_travel_mm: 230.0,
                y_travel_mm: 0.0,
                z_travel_mm: 580.0,
                a_limits_deg: None,
                b_limits_deg: None,
                c_limits_deg: None,
                max_spindle_rpm: 4500,
                taper: "BMT55".into(),
                has_sub_spindle: false,
                clearance_sphere_rad_mm: None,
            },
            options: MachineOptions {
                emit_g52_reset: false,
                prestage_next_tool: false,
                smoothing_on: None,
                smoothing_off: None,
                tsc_on_mcode: None,
                tsc_off_mcode: None,
                rigid_tap_style: RigidTapStyle::FanucM29,
                rotary_unclamp_mcode: None,
                rotary_clamp_mcode: None,
                work_plane_code: None,
                rtcp_code: None,
                header_controller_label: None,
            },
            hooks: CustomMachineHooks::default(),
        },
        MachineProfile {
            id: "dn_solutions_lynx2100".into(),
            name: "DN Solutions Lynx 2100 (Fanuc 0i-TF Plus)".into(),
            manufacturer: "DN Solutions".into(),
            model: "Lynx 2100".into(),
            controller_display: "FANUC 0i-TF Plus".into(),
            flavor: "lathe".into(),
            default: false,
            dialect: ControllerDialect::FanucIso,
            certification: CertificationTier::SpecVerified,
            certification_label: CertificationTier::SpecVerified.label().into(),
            summary: "Compact 6-inch/8-inch chuck turning center with 4,500 RPM spindle, high-rigidity turret, and FANUC 0i-TF Plus ISO G-code.".into(),
            kinematics: MachineKinematics {
                archetype: "lathe_2axis".into(),
                x_travel_mm: 205.0,
                y_travel_mm: 0.0,
                z_travel_mm: 550.0,
                a_limits_deg: None,
                b_limits_deg: None,
                c_limits_deg: None,
                max_spindle_rpm: 4500,
                taper: "BMT45".into(),
                has_sub_spindle: false,
                clearance_sphere_rad_mm: None,
            },
            options: MachineOptions {
                emit_g52_reset: false,
                prestage_next_tool: false,
                smoothing_on: None,
                smoothing_off: None,
                tsc_on_mcode: None,
                tsc_off_mcode: None,
                rigid_tap_style: RigidTapStyle::FanucM29,
                rotary_unclamp_mcode: None,
                rotary_clamp_mcode: None,
                work_plane_code: None,
                rtcp_code: None,
                header_controller_label: Some("DN SOLUTIONS LYNX 2100 FANUC 0I-TF PLUS".into()),
            },
            hooks: CustomMachineHooks::default(),
        },
        // ====================================================================
        // MULTI-TASKING MILL-TURN (2 machines)
        // ====================================================================
        MachineProfile {
            id: "mazak_integrex_i200st".into(),
            name: "Mazak INTEGREX i-200ST (Matrix 2)".into(),
            manufacturer: "Mazak".into(),
            model: "INTEGREX i-200ST".into(),
            controller_display: "Mazatrol Matrix 2 (EIA)".into(),
            flavor: "mill_turn".into(),
            default: true,
            dialect: ControllerDialect::MazakEia,
            certification: CertificationTier::SpecVerified,
            certification_label: CertificationTier::SpecVerified.label().into(),
            summary: "Multi-tasking mill-turn center with B-axis milling head (-30°..210°), M202/M200 mode switching, G68.2 tilted planes, and M511/M306 sub-spindle handoff.".into(),
            kinematics: MachineKinematics {
                archetype: "integrex_mill_turn_bc".into(),
                x_travel_mm: 615.0,
                y_travel_mm: 260.0,
                z_travel_mm: 1585.0,
                a_limits_deg: None,
                b_limits_deg: Some([-30.0, 210.0]),
                c_limits_deg: Some([-360.0, 360.0]),
                max_spindle_rpm: 12000,
                taper: "CAPTO C6".into(),
                has_sub_spindle: true,
                clearance_sphere_rad_mm: Some(150.0),
            },
            options: MachineOptions {
                emit_g52_reset: false,
                prestage_next_tool: false,
                smoothing_on: None,
                smoothing_off: None,
                tsc_on_mcode: Some("M51".into()),
                tsc_off_mcode: Some("M09".into()),
                rigid_tap_style: RigidTapStyle::FanucM29,
                rotary_unclamp_mcode: Some("M212".into()),
                rotary_clamp_mcode: Some("M210".into()),
                work_plane_code: Some("G68.2".into()),
                rtcp_code: Some("G43.4".into()),
                header_controller_label: Some("MAZAK INTEGREX I-200ST MATRIX 2".into()),
            },
            hooks: CustomMachineHooks::default(),
        },
        MachineProfile {
            id: "mazak_integrex_i300s_smoothx".into(),
            name: "Mazak INTEGREX i-300S (SmoothX EIA)".into(),
            manufacturer: "Mazak".into(),
            model: "INTEGREX i-300S".into(),
            controller_display: "Mazatrol SmoothX (EIA)".into(),
            flavor: "mill_turn".into(),
            default: false,
            dialect: ControllerDialect::MazakEia,
            certification: CertificationTier::SpecVerified,
            certification_label: CertificationTier::SpecVerified.label().into(),
            summary: "Large-capacity 658mm swing multi-tasking mill-turn with SmoothX EIA, 12,000 RPM B-axis head (-30°..210°), and synchronized second-spindle transfer.".into(),
            kinematics: MachineKinematics {
                archetype: "integrex_mill_turn_bc".into(),
                x_travel_mm: 615.0,
                y_travel_mm: 260.0,
                z_travel_mm: 1585.0,
                a_limits_deg: None,
                b_limits_deg: Some([-30.0, 210.0]),
                c_limits_deg: Some([-360.0, 360.0]),
                max_spindle_rpm: 12000,
                taper: "CAPTO C6".into(),
                has_sub_spindle: true,
                clearance_sphere_rad_mm: Some(180.0),
            },
            options: MachineOptions {
                emit_g52_reset: false,
                prestage_next_tool: false,
                smoothing_on: None,
                smoothing_off: None,
                tsc_on_mcode: Some("M51".into()),
                tsc_off_mcode: Some("M09".into()),
                rigid_tap_style: RigidTapStyle::FanucM29,
                rotary_unclamp_mcode: Some("M212".into()),
                rotary_clamp_mcode: Some("M210".into()),
                work_plane_code: Some("G68.2".into()),
                rtcp_code: Some("G43.4".into()),
                header_controller_label: Some("MAZAK INTEGREX I-300S SMOOTHX EIA".into()),
            },
            hooks: CustomMachineHooks::default(),
        },
    ]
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
