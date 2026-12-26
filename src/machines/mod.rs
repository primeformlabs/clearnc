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

pub use crate::turning_geom::required_spindle_dir;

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

    /// Whether this controller dialect expects leading/trailing `%` tape framing by default.
    ///
    /// Mitsubishi M80/M80V memory `.NC` programs (`M01:\PRG2\USER\`) treat `%` as End-Of-Record (EOR),
    /// so a leading `%` line raises `P36` ("EOR has been read during tape and memory mode").
    /// Siemens SINUMERIK (`%_N_..._MPF`) and Okuma OSP (`$...MIN%`) use their own headers.
    pub fn default_include_tape_percent(&self) -> bool {
        !matches!(
            self,
            Self::MitsubishiM80 | Self::Siemens840d | Self::OkumaOsp
        )
    }

    /// Whether a leading `%` line causes an EOR alarm on this controller in normal memory mode.
    pub fn forbids_leading_tape_percent(&self) -> bool {
        matches!(self, Self::MitsubishiM80)
    }

    /// Resolve whether `%` tape framing should be emitted given an optional explicit override.
    pub fn resolve_include_tape_percent(&self, override_opt: Option<bool>) -> bool {
        override_opt.unwrap_or_else(|| self.default_include_tape_percent())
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

/// Tailstock actuation capability for lathe & mill-turn machine profiles (Layer 3).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum TailstockMode {
    /// Machine has no tailstock (e.g., mills or twin-spindle sub-spindle-only turning centers).
    #[default]
    None,
    /// Manual or foot-pedal tailstock: emits `M00` operator stop with engage/retract checklist.
    ManualOperator,
    /// Programmable hydraulic tailstock quill: emits OEM engage/retract M-codes automatically.
    ProgrammableHydraulic,
    /// Programmable servo / digital tailstock: emits OEM engage/retract M-codes + pressure dwell.
    ProgrammableServo,
}

impl TailstockMode {
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::None => "none",
            Self::ManualOperator => "manual_operator",
            Self::ProgrammableHydraulic => "programmable_hydraulic",
            Self::ProgrammableServo => "programmable_servo",
        }
    }

    pub fn is_programmable(&self) -> bool {
        matches!(self, Self::ProgrammableHydraulic | Self::ProgrammableServo)
    }

    pub fn parse(s: &str) -> Result<Self, String> {
        match s.trim().to_ascii_lowercase().as_str() {
            "none" | "disabled" => Ok(Self::None),
            "manual" | "manual_operator" => Ok(Self::ManualOperator),
            "programmable" | "programmable_hydraulic" | "hydraulic" | "auto" => {
                Ok(Self::ProgrammableHydraulic)
            }
            "programmable_servo" | "servo" => Ok(Self::ProgrammableServo),
            other => Err(format!(
                "Invalid tailstock mode '{}'. Expected 'programmable', 'programmable_hydraulic', 'programmable_servo', 'manual', or 'none'.",
                other
            )),
        }
    }
}

/// Which side the main headstock/chuck sits on (Layer 3 lathe & mill-turn kinematics).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum HeadstockSide {
    /// Standard CNC lathe / main spindle: headstock on the left (`-Z`), open end to the right (`+Z`).
    #[default]
    Left,
    /// Mirrored headstock or mill-turn sub-spindle (Op 2): headstock on the right (`+Z`), open end to the left (`-Z`).
    Right,
}

impl HeadstockSide {
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::Left => "left",
            Self::Right => "right",
        }
    }

    /// Return the mirrored headstock side (used when transferring to a mill-turn sub-spindle for Op 2).
    pub fn opposite(self) -> Self {
        match self {
            Self::Left => Self::Right,
            Self::Right => Self::Left,
        }
    }

    pub fn parse(s: &str) -> Result<Self, String> {
        match s.trim().to_ascii_lowercase().as_str() {
            "left" => Ok(Self::Left),
            "right" => Ok(Self::Right),
            other => Err(format!(
                "Invalid headstock side '{}'. Expected 'left' or 'right'.",
                other
            )),
        }
    }
}

/// Turret / toolpost position relative to the spindle centerline (Layer 3 turning kinematics).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum TurretPosition {
    /// Standard rear slant-bed turret (back/top of workpiece; `+X` away from operator).
    #[default]
    RearSlant,
    /// Front flat-bed / manual-style / front gang toolpost (`-X` toward operator).
    FrontFlat,
}

impl TurretPosition {
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::RearSlant => "rear_slant",
            Self::FrontFlat => "front_flat",
        }
    }

    pub fn parse(s: &str) -> Result<Self, String> {
        match s.trim().to_ascii_lowercase().as_str() {
            "rear_slant" | "rear" | "slant" | "slant_bed" => Ok(Self::RearSlant),
            "front_flat" | "front" | "flat" | "flat_bed" => Ok(Self::FrontFlat),
            other => Err(format!(
                "Invalid turret position '{}'. Expected 'rear_slant' or 'front_flat'.",
                other
            )),
        }
    }
}

/// Turning toolholder insert rake-face mounting orientation (Layer 3 turning kinematics).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ToolMounting {
    /// Insert rake face pointing downward (`-Y`), standard for rear slant-bed `M03` turning.
    #[default]
    Inverted,
    /// Insert rake face pointing upward (`+Y`), standard for front flat-bed `M03` or rear slant-bed `M04`.
    Upright,
}

impl ToolMounting {
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::Inverted => "inverted",
            Self::Upright => "upright",
        }
    }

    /// Strictly parse a turning tool `mounting` value (`"inverted"` or `"upright"`).
    pub fn parse(s: &str) -> Result<Self, String> {
        match s.trim().to_ascii_lowercase().as_str() {
            "inverted" => Ok(Self::Inverted),
            "upright" => Ok(Self::Upright),
            other => Err(format!(
                "Invalid tool mounting '{}'. Expected 'inverted' or 'upright'.",
                other
            )),
        }
    }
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

fn default_certification() -> CertificationTier {
    CertificationTier::SpecVerified
}

/// Declarative controller option flags and M/G-code mappings (Layer 3).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct MachineOptions {
    pub emit_g52_reset: bool,
    pub prestage_next_tool: bool,
    /// True when the machine has a double-arm / side-mount swing-arm ATC capable of
    /// concurrent next-tool pre-staging (`T{next}` right after `T{cur} M06`).
    #[serde(default)]
    pub has_double_arm_atc: bool,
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
    /// Tailstock actuation mode (`none`, `manual_operator`, `programmable_hydraulic`, `programmable_servo`).
    #[serde(default)]
    pub tailstock_mode: TailstockMode,
    /// OEM M-code to advance/engage tailstock quill (e.g., `M21`, `M78`, `M56`, `M25`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tailstock_engage_mcode: Option<String>,
    /// OEM M-code to retract tailstock quill (e.g., `M22`, `M79`, `M55`, `M26`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tailstock_retract_mcode: Option<String>,
    /// Optional hydraulic/servo pressure-confirmation dwell (seconds) after quill M-code (e.g., DMG MORI NLX `G04 U1.5`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tailstock_dwell_sec: Option<f64>,
    /// Main headstock side (`left` standard, `right` mirrored/sub-spindle).
    #[serde(default)]
    pub headstock_side: HeadstockSide,
    /// Turret location relative to the spindle centerline (`rear_slant` standard CNC, `front_flat` engine/gang lathe).
    #[serde(default)]
    pub turret_position: TurretPosition,
    /// Default turning toolholder rake-face orientation (`inverted` for rear slant-bed `M03`, `upright` for front-flat `M03` / rear `M04`).
    #[serde(default)]
    pub default_tool_mounting: ToolMounting,
    /// Optional continuous/30-min rated spindle power (kW) for cutting-load & spindle-power verification.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub spindle_power_kw: Option<f64>,
    /// Optional spindle base speed (RPM) marking the knee between constant-torque and constant-power zones.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub base_rpm: Option<f64>,
    /// Optional peak/30-min rated spindle torque (N·m) in the constant-torque zone (`rpm <= base_rpm`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_torque_nm: Option<f64>,
    /// Optional upper RPM knee of the constant-power zone (`base_rpm..=const_power_max_rpm`),
    /// above which field-weakening voltage limits cause power roll-off (`P(N) = P_rated * (N_cp / N)`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub const_power_max_rpm: Option<f64>,
    /// Optional structured high-speed machining / look-ahead mode (e.g., `"G05.1 Q1"`, `"G05 P10000"`, `"CYCLE832"`, `"G187 P2"`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub high_speed_mode: Option<String>,
    /// Optional structured rigid-tapping mode identifier (e.g., `"fanuc_m29"`, `"mitsubishi_comma_r1"`, `"haas_direct_g84"`, `"siemens_cycle84"`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rigid_tap_mode: Option<String>,
    /// Optional through-spindle coolant (TSC) pump pressure rating in bar (e.g., `20.0`, `70.0`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tsc_bar: Option<f64>,
    /// Optional probing macro dialect (e.g., `"renishaw_inspection_plus"`, `"blum"`, `"siemens_cycle977"`, `"okuma_touch_setter"`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub probe_macro_dialect: Option<String>,
    /// Optional bar feeder / bar-puller actuation M-code for lathe/mill-turn (e.g., `"M51"`, `"M68"`, `"M20"`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bar_feeder_mcode: Option<String>,
}

impl Default for MachineOptions {
    fn default() -> Self {
        Self {
            emit_g52_reset: false,
            prestage_next_tool: false,
            has_double_arm_atc: false,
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
            tailstock_mode: TailstockMode::None,
            tailstock_engage_mcode: None,
            tailstock_retract_mcode: None,
            tailstock_dwell_sec: None,
            headstock_side: HeadstockSide::Left,
            turret_position: TurretPosition::RearSlant,
            default_tool_mounting: ToolMounting::Inverted,
            spindle_power_kw: None,
            base_rpm: None,
            max_torque_nm: None,
            const_power_max_rpm: None,
            high_speed_mode: None,
            rigid_tap_mode: None,
            tsc_bar: None,
            probe_macro_dialect: None,
            bar_feeder_mcode: None,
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
    #[serde(default)]
    pub name: String,
    pub manufacturer: String,
    pub model: String,
    #[serde(default)]
    pub controller_display: String,
    pub flavor: String,
    #[serde(default)]
    pub default: bool,
    pub dialect: ControllerDialect,
    #[serde(default = "default_file_extension")]
    pub file_extension: String,
    #[serde(default = "default_certification")]
    pub certification: CertificationTier,
    #[serde(default)]
    pub certification_label: String,
    #[serde(default)]
    pub summary: String,
    pub kinematics: MachineKinematics,
    #[serde(default)]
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

    /// Whether this machine has a double-arm / side-mount ATC capable of pre-staging
    /// the next tool (`T{next}`) concurrently during cutting.
    pub fn has_double_arm_atc(&self) -> bool {
        self.options.has_double_arm_atc || self.options.prestage_next_tool
    }

    /// Rated spindle power (kW) for cutting-load and spindle-power verification.
    /// Uses explicit `options.spindle_power_kw` when set, otherwise a realistic OEM/class default.
    pub fn rated_spindle_power_kw(&self) -> f64 {
        if let Some(kw) = self.options.spindle_power_kw {
            return kw.max(0.5);
        }
        let id = self.id.as_str();
        if id.contains("brother") || id.contains("speedio") {
            return 7.5;
        }
        if id.contains("jyoti_dx") {
            return 7.5;
        }
        if id.contains("nlx2500") || id.contains("puma2600") || id.contains("lb3000") || id.contains("integrex") || id.contains("multus") {
            return 22.0;
        }
        if id.contains("haas_st") || id.contains("lynx") {
            return 15.0;
        }
        match self.flavor.as_str() {
            "lathe" => 11.0,
            "mill_turn" => 22.0,
            "mill_5axis" => 18.5,
            _ => 15.0,
        }
    }

    /// Spindle base speed (RPM) separating the low-RPM constant-torque zone from the
    /// high-RPM constant-power zone.
    pub fn spindle_base_rpm(&self) -> f64 {
        if let Some(rpm) = self.options.base_rpm {
            if rpm.is_finite() && rpm > 50.0 {
                return rpm;
            }
        }
        if let Some(tq) = self.options.max_torque_nm {
            if tq.is_finite() && tq > 1.0 {
                return (9549.3 * self.rated_spindle_power_kw() / tq).clamp(150.0, 8000.0);
            }
        }
        let taper_up = self.kinematics.taper.to_ascii_uppercase();
        match self.flavor.as_str() {
            "lathe" => 500.0,
            "mill_turn" => 600.0,
            _ => {
                if taper_up.contains("BT30") || taper_up.contains("CAT30") || self.kinematics.max_spindle_rpm >= 20000 {
                    3000.0
                } else if taper_up.contains("50") {
                    1200.0
                } else if self.kinematics.max_spindle_rpm <= 8000 {
                    1500.0
                } else {
                    1800.0
                }
            }
        }
    }

    /// Rated peak/30-min spindle torque (N·m) in the constant-torque zone (`rpm <= base_rpm`).
    pub fn rated_max_torque_nm(&self) -> f64 {
        if let Some(tq) = self.options.max_torque_nm {
            if tq.is_finite() && tq > 0.5 {
                return tq;
            }
        }
        9549.3 * self.rated_spindle_power_kw() / self.spindle_base_rpm().max(100.0)
    }

    /// Optional upper RPM knee separating the constant-power zone (`base_rpm..=const_power_max_rpm`)
    /// from the high-speed field-weakening power-droop zone (`rpm > const_power_max_rpm`).
    pub fn spindle_const_power_max_rpm(&self) -> Option<f64> {
        self.options
            .const_power_max_rpm
            .filter(|rpm| rpm.is_finite() && *rpm > 50.0)
    }

    /// Available spindle `(power_kw, torque_nm)` at a programmed `rpm` along the 3-zone
    /// constant-torque / constant-power / field-weakening spindle envelope:
    /// - Zone 1 (`rpm <= base_rpm`, constant torque):
    ///   `avail_torque_nm = max_torque_nm`, `avail_power_kw = min(max_power_kw, avail_torque_nm * rpm / 9549.3)`
    /// - Zone 2 (`base_rpm < rpm <= const_power_max_rpm`, constant power):
    ///   `avail_power_kw = max_power_kw`, `avail_torque_nm = 9549.3 * max_power_kw / rpm`
    /// - Zone 3 (`rpm > const_power_max_rpm`, field-weakening power roll-off):
    ///   `avail_power_kw = max_power_kw * (const_power_max_rpm / rpm)`, `avail_torque_nm = 9549.3 * avail_power_kw / rpm`
    pub fn available_spindle_envelope(&self, rpm: f64) -> (f64, f64) {
        let max_kw = self.rated_spindle_power_kw();
        let base_rpm = self.spindle_base_rpm();
        let max_tq = self.rated_max_torque_nm();
        let r = rpm.max(1.0);
        if r <= base_rpm {
            let avail_tq = max_tq;
            let avail_kw = (avail_tq * r / 9549.3).min(max_kw);
            (avail_kw, avail_tq)
        } else if let Some(cp_rpm) = self
            .spindle_const_power_max_rpm()
            .filter(|&cp| cp >= base_rpm && r > cp)
        {
            let avail_kw = max_kw * (cp_rpm / r);
            let avail_tq = 9549.3 * avail_kw / r;
            (avail_kw, avail_tq)
        } else {
            let avail_kw = max_kw;
            let avail_tq = 9549.3 * max_kw / r;
            (avail_kw, avail_tq)
        }
    }
}

static CUSTOM_MACHINES: std::sync::OnceLock<std::sync::RwLock<Vec<MachineProfile>>> =
    std::sync::OnceLock::new();

fn custom_machine_store() -> &'static std::sync::RwLock<Vec<MachineProfile>> {
    CUSTOM_MACHINES.get_or_init(|| std::sync::RwLock::new(Vec::new()))
}

/// Normalize optional derived metadata fields on a deserialized `MachineProfile`.
fn normalize_loaded_machine_profile(profile: &mut MachineProfile) {
    if profile.name.trim().is_empty() && !profile.model.trim().is_empty() {
        profile.name = format!("{} {}", profile.manufacturer.trim(), profile.model.trim())
            .trim()
            .to_string();
    }
    if profile.controller_display.trim().is_empty() {
        profile.controller_display = profile.dialect.display_name().into();
    }
    if profile.file_extension.trim().is_empty() {
        profile.file_extension = profile.dialect.file_extension().into();
    }
    if profile.certification_label.trim().is_empty() {
        profile.certification_label = profile.certification.label().into();
    }
}

/// Parse and validate a custom shop `MachineProfile` from a JSON string.
pub fn load_machine_from_json(json: &str) -> Result<MachineProfile, String> {
    let mut profile: MachineProfile = serde_json::from_str(json)
        .map_err(|e| format!("Failed to parse custom machine profile JSON: {e}"))?;
    normalize_loaded_machine_profile(&mut profile);
    validate_machine_profile(&profile).map_err(|errs| errs.join("; "))?;
    Ok(profile)
}

/// Register (or update) a validated custom shop `MachineProfile` in the process-wide registry.
pub fn register_custom_machine(mut profile: MachineProfile) -> Result<(), String> {
    normalize_loaded_machine_profile(&mut profile);
    validate_machine_profile(&profile).map_err(|errs| errs.join("; "))?;
    let mut guard = custom_machine_store()
        .write()
        .map_err(|_| "Custom machine registry lock poisoned".to_string())?;
    if let Some(existing) = guard
        .iter_mut()
        .find(|m| m.id == profile.id || m.id.eq_ignore_ascii_case(&profile.id))
    {
        *existing = profile;
    } else {
        guard.push(profile);
    }
    Ok(())
}

/// Convenience helper: parse, validate, and register a custom shop machine profile from JSON.
pub fn register_custom_machine_from_json(json: &str) -> Result<MachineProfile, String> {
    let profile = load_machine_from_json(json)?;
    register_custom_machine(profile.clone())?;
    Ok(profile)
}

/// Return all currently registered custom shop machine profiles.
pub fn custom_machines() -> Vec<MachineProfile> {
    custom_machine_store()
        .read()
        .map(|g| g.clone())
        .unwrap_or_default()
}

/// Resolve a machine profile by ID across both built-in machines and registered custom profiles.
pub fn resolve_machine_with_custom(id: &str) -> Option<MachineProfile> {
    if let Some(m) = resolve_machine(id) {
        return Some(m);
    }
    custom_machine_store().read().ok().and_then(|guard| {
        guard
            .iter()
            .find(|m| m.id == id || m.id.eq_ignore_ascii_case(id))
            .cloned()
    })
}

/// Resolve a machine profile restricted to a specific machining flavor, checking both built-in
/// and registered custom profiles.
pub fn resolve_machine_for_flavor_with_custom(
    id: &str,
    flavor: &str,
) -> Result<MachineProfile, String> {
    match resolve_machine_with_custom(id) {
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
/// Checks built-in profiles and registered custom shop machine profiles.
pub fn resolve_machine_for_flavor(id: &str, flavor: &str) -> Result<MachineProfile, String> {
    resolve_machine_for_flavor_with_custom(id, flavor)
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
    if p.options.tailstock_engage_mcode.is_some() != p.options.tailstock_retract_mcode.is_some() {
        errs.push(format!(
            "machine '{}' must pair tailstock_engage_mcode and tailstock_retract_mcode together",
            p.id
        ));
    }
    if p.options.tailstock_mode.is_programmable() {
        match (
            p.options.tailstock_engage_mcode.as_deref(),
            p.options.tailstock_retract_mcode.as_deref(),
        ) {
            (Some(eng), Some(ret)) if !eng.trim().is_empty() && !ret.trim().is_empty() => {
                if eng.eq_ignore_ascii_case(ret) {
                    errs.push(format!(
                        "machine '{}' tailstock_engage_mcode and tailstock_retract_mcode must be distinct (both '{}')",
                        p.id, eng
                    ));
                }
            }
            _ => {
                errs.push(format!(
                    "machine '{}' declares programmable tailstock_mode '{}' without both tailstock_engage_mcode and tailstock_retract_mcode",
                    p.id,
                    p.options.tailstock_mode.as_str()
                ));
            }
        }
    }
    if let Some(dw) = p.options.tailstock_dwell_sec {
        if dw < 0.0 || dw > 30.0 {
            errs.push(format!(
                "machine '{}' tailstock_dwell_sec ({dw}) must be within 0..30s",
                p.id
            ));
        }
    }
    if let Some(brpm) = p.options.base_rpm {
        if !brpm.is_finite() || brpm <= 0.0 {
            errs.push(format!(
                "machine '{}' base_rpm ({brpm}) must be strictly positive",
                p.id
            ));
        }
    }
    if let Some(tq) = p.options.max_torque_nm {
        if !tq.is_finite() || tq <= 0.0 {
            errs.push(format!(
                "machine '{}' max_torque_nm ({tq}) must be strictly positive",
                p.id
            ));
        }
    }
    if let Some(cprpm) = p.options.const_power_max_rpm {
        if !cprpm.is_finite() || cprpm <= 0.0 {
            errs.push(format!(
                "machine '{}' const_power_max_rpm ({cprpm}) must be strictly positive",
                p.id
            ));
        } else if let Some(brpm) = p.options.base_rpm.filter(|b| b.is_finite() && *b > 0.0) {
            if cprpm < brpm {
                errs.push(format!(
                    "machine '{}' const_power_max_rpm ({cprpm}) must be >= base_rpm ({brpm})",
                    p.id
                ));
            }
        }
    }
    if let Some(bar) = p.options.tsc_bar {
        if !bar.is_finite() || bar <= 0.0 || bar > 1000.0 {
            errs.push(format!(
                "machine '{}' tsc_bar ({bar}) must be within (0, 1000] bar",
                p.id
            ));
        }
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

    #[test]
    fn machine_handedness_defaults_and_profiles() {
        for m in builtin_machines() {
            if matches!(m.flavor.as_str(), "lathe" | "mill_turn") {
                assert_eq!(m.options.headstock_side, HeadstockSide::Left, "{}", m.id);
                assert_eq!(m.options.turret_position, TurretPosition::RearSlant, "{}", m.id);
                assert_eq!(m.options.default_tool_mounting, ToolMounting::Inverted, "{}", m.id);
            }
        }
        assert_eq!(HeadstockSide::Left.opposite(), HeadstockSide::Right);
        assert_eq!(HeadstockSide::Right.opposite(), HeadstockSide::Left);
        assert_eq!(ToolMounting::parse("inverted").unwrap(), ToolMounting::Inverted);
        assert_eq!(ToolMounting::parse("upright").unwrap(), ToolMounting::Upright);
        assert!(ToolMounting::parse("sideways").is_err());
        assert_eq!(
            required_spindle_dir(
                HeadstockSide::Left,
                TurretPosition::RearSlant,
                crate::turning_geom::TurningHand::Right,
                ToolMounting::Inverted
            ),
            "cw"
        );
        assert_eq!(
            required_spindle_dir(
                HeadstockSide::Left,
                TurretPosition::RearSlant,
                crate::turning_geom::TurningHand::Right,
                ToolMounting::Upright
            ),
            "ccw"
        );
        assert_eq!(
            required_spindle_dir(
                HeadstockSide::Left,
                TurretPosition::FrontFlat,
                crate::turning_geom::TurningHand::Right,
                ToolMounting::Upright
            ),
            "cw"
        );
    }

    #[test]
    fn vm11_mitsubishi_m80_sj_v15_01zt_three_zone_spindle_envelope() {
        let vm11 = resolve_machine("mitsubishi_m80").expect("mitsubishi_m80");
        assert_eq!(vm11.kinematics.x_travel_mm, 1018.0);
        assert_eq!(vm11.kinematics.y_travel_mm, 602.0);
        assert_eq!(vm11.kinematics.z_travel_mm, 612.0);
        assert_eq!(vm11.kinematics.max_spindle_rpm, 8000);
        assert_eq!(vm11.kinematics.tool_capacity, Some(24));
        assert_eq!(vm11.kinematics.rapid_xyz_m_min, Some([30.0, 30.0, 24.0]));
        assert_eq!(vm11.options.spindle_power_kw, Some(11.0));
        assert_eq!(vm11.options.base_rpm, Some(1500.0));
        assert_eq!(vm11.options.max_torque_nm, Some(70.0));
        assert_eq!(vm11.options.const_power_max_rpm, Some(4500.0));

        // Zone 1 (0..=1500 RPM): constant S1 continuous torque = 70.0 N·m (e.g. S480 -> ~3.52 kW)
        let (p_480, t_480) = vm11.available_spindle_envelope(480.0);
        assert!((t_480 - 70.0).abs() < 1e-6);
        assert!((p_480 - 3.5186).abs() < 0.01, "expected ~3.52 kW at 480 RPM, got {p_480}");

        // Zone 2 (1500..=4500 RPM): constant S1 continuous power = 11.0 kW (e.g. S2200 -> ~47.75 N·m)
        let (p_2200, t_2200) = vm11.available_spindle_envelope(2200.0);
        assert!((p_2200 - 11.0).abs() < 1e-6);
        assert!((t_2200 - 47.7465).abs() < 0.02, "expected ~47.75 N·m at 2200 RPM, got {t_2200}");

        // Zone 3 (4500..=8000 RPM): field-weakening power droop P(N) = 11.0 * (4500 / N)
        let (p_6000, t_6000) = vm11.available_spindle_envelope(6000.0);
        assert!((p_6000 - 8.25).abs() < 1e-6, "expected 8.25 kW at 6000 RPM, got {p_6000}");
        assert!((t_6000 - 13.1303).abs() < 0.02);

        let (p_8000, t_8000) = vm11.available_spindle_envelope(8000.0);
        assert!((p_8000 - 6.1875).abs() < 1e-6, "expected 6.1875 kW at 8000 RPM, got {p_8000}");
        assert!((t_8000 - 7.3858).abs() < 0.02);
    }
}
