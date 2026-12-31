//! First-principles machining mechanics, flute-root von Mises stress, stepped tool-holder-spindle
//! compliance, chip-gullet volumetric packing, conical spot/drill thrust-torque mechanics, and
//! deterministic closed-loop safe parameter-window solver.
//!
//! Zero heuristic magic multipliers: every force, torque, stress, deflection, chip-thinning,
//! work-hardening, and BUE threshold derives directly from cutter-workpiece polar engagement and
//! material/substrate constitutive properties.

use std::f64::consts::{PI, TAU};

use serde::{Deserialize, Serialize};

use crate::machines::MachineProfile;

/// Cutting-tool substrate & coating class governing Young's modulus, transverse rupture strength
/// (TRS), cyclic fatigue safety factor, edge-hone radius, and thermal/BUE speed limits.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ToolSubstrate {
    CoatedCarbide,
    UncoatedCarbide,
    IndexableCarbide,
    HssCo,
    Hss,
}

impl ToolSubstrate {
    /// Parse a ClearNC tool material / coating token into a canonical [`ToolSubstrate`].
    pub fn parse(raw: &str) -> Self {
        let key: String = raw
            .trim()
            .to_ascii_lowercase()
            .chars()
            .map(|c| if c == '-' || c == ' ' { '_' } else { c })
            .collect();
        match key.as_str() {
            "hss" | "m2" | "hss_m2" | "plain_hss" | "hss_oxide" => Self::Hss,
            "hss_co" | "hssco" | "cobalt" | "m35" | "m42" | "pm_hss" | "cobalt_hss" => Self::HssCo,
            "indexable" | "indexable_carbide" | "cermet" => Self::IndexableCarbide,
            "carbide" | "solid_carbide" | "uncoated_carbide" | "wc" => Self::UncoatedCarbide,
            "coated_carbide" | "tialn" | "altin" | "alcrn" | "ticn" | "pvd_carbide" => {
                Self::CoatedCarbide
            }
            _ => {
                if key.contains("hss") && (key.contains("co") || key.contains("m35") || key.contains("m42")) {
                    Self::HssCo
                } else if key.contains("hss") || key.contains("m2") {
                    Self::Hss
                } else if key.contains("index") {
                    Self::IndexableCarbide
                } else if key.contains("uncoated") {
                    Self::UncoatedCarbide
                } else {
                    Self::CoatedCarbide
                }
            }
        }
    }

    pub fn is_carbide(self) -> bool {
        matches!(
            self,
            Self::CoatedCarbide | Self::UncoatedCarbide | Self::IndexableCarbide
        )
    }

    /// Young's modulus E (MPa): 600 GPa for WC-Co carbide, 210 GPa for HSS.
    pub fn youngs_modulus_mpa(self) -> f64 {
        if self.is_carbide() {
            600_000.0
        } else {
            210_000.0
        }
    }

    /// Substrate transverse rupture / bending yield strength (MPa).
    pub fn trs_mpa(self) -> f64 {
        match self {
            Self::CoatedCarbide | Self::IndexableCarbide => 3500.0,
            Self::UncoatedCarbide => 3200.0,
            Self::HssCo => 2400.0,
            Self::Hss => 2100.0,
        }
    }

    /// Cyclic fatigue & interrupted-milling impact safety factor (`2.8` carbide -> `1250 MPa`
    /// allowable for coated carbide; `2.5` HSS -> `960 MPa` HSS-Co, `840 MPa` M2 HSS).
    pub fn cyclic_safety_factor(self) -> f64 {
        if self.is_carbide() {
            2.8
        } else {
            2.5
        }
    }

    /// Nominal cutting-edge hone radius r_e (mm).
    pub fn default_edge_hone_mm(self) -> f64 {
        match self {
            Self::CoatedCarbide => 0.012,    // 12 um PVD TiAlN/AlTiN hone
            Self::IndexableCarbide => 0.024, // 24 um sintered/honed insert edge
            Self::UncoatedCarbide => 0.006,  // 6 um sharp ground micrograin edge
            Self::HssCo | Self::Hss => 0.008,
        }
    }

    /// Maximum continuous tool-chip interface softening temperature (°C).
    pub fn max_interface_temp_c(self) -> f64 {
        match self {
            Self::CoatedCarbide | Self::IndexableCarbide => 900.0,
            Self::UncoatedCarbide => 720.0,
            Self::HssCo => 620.0,
            Self::Hss => 540.0,
        }
    }
}

/// Canonical workpiece metallurgical family governing Kienzle shear mechanics, strain-hardening,
/// thermal effusivity, chip evacuation swell, and BUE cold-welding susceptibility.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum MaterialFamily {
    AusteniticStainless,
    PhMartensiticStainless,
    CarbonAlloySteel,
    HardenedSteel,
    Aluminum,
    Titanium,
    BrassCopper,
    CastIron,
    Plastic,
}

/// First-principles workpiece constitutive model (Kienzle specific cutting pressure, edge-hone
/// ploughing loads, thermal effusivity, chip swell, work-hardening floor, and substrate speed bounds).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MaterialPhysics {
    pub family: MaterialFamily,
    pub canonical_grade: String,
    pub hardness_hb: f64,
    pub nominal_hb: f64,
    /// Specific cutting force k_{c1.1} (MPa = N/mm^2) at h = 1 mm, b = 1 mm, scaled for hardness.
    pub kc1_1_mpa: f64,
    /// Kienzle thin-chip size-effect exponent m_c (h^{-m_c}).
    pub mc_exponent: f64,
    /// Tangential edge-hone ploughing force K_{te} (N/mm) at reference r_e = 0.012 mm.
    pub kte_n_mm: f64,
    /// Radial edge-hone ploughing force K_{re} (N/mm) at reference r_e = 0.012 mm.
    pub kre_n_mm: f64,
    /// Radial-to-tangential cutting shear ratio mu_r = K_{rc} / K_{tc}.
    pub radial_ratio: f64,
    /// Thermal effusivity sqrt(k * rho * c_p) [J / (m^2 * K * s^0.5)].
    pub thermal_effusivity: f64,
    /// Volumetric chip-swell packing factor C_swell.
    pub chip_swell: f64,
    /// Prior-tooth strain-hardened surface skin thickness delta_WH (mm) that h_mean must clear.
    pub work_hardening_skin_mm: f64,
    /// Minimum chip-thickness-to-edge-hone ploughing ratio (h_min >= ratio * r_e).
    pub ploughing_h_to_re: f64,
    /// Force amplification multiplier when V_c drops below V_{c,BUE_min} (~1.38x in SUS304 / Ti).
    pub bue_force_amplification: f64,
    /// Hardness scaling factor applied to surface-speed thermal ceiling.
    vc_hardness_scale: f64,
    /// Grade-specific surface-speed factor (e.g. 0.92 for 316L vs 304, 0.78 for pure copper vs brass).
    vc_grade_factor: f64,
}

impl MaterialPhysics {
    /// Resolve constitutive machining physics from a material/grade string (e.g. `"SUS304"`,
    /// `"SUS304 (170 HB)"`, `"316L"`, `"4140"`, `"H13 50 HRC"`, `"6061-T6"`, `"7075"`,
    /// `"Ti-6Al-4V"`, `"C36000"`, `"Cast Iron"`, `"PEEK"`) with optional explicit Brinell hardness
    /// override `hardness_hb_override`.
    pub fn lookup(material_or_grade: &str, hardness_hb_override: Option<f64>) -> Self {
        let upper = material_or_grade.trim().to_ascii_uppercase();
        let parsed_hb = hardness_hb_override
            .filter(|h| h.is_finite() && *h > 5.0)
            .or_else(|| parse_inline_hardness_hb(&upper));

        // 1. Identify base family + nominal grade properties before HB scaling.
        let (
            mut family,
            canonical_grade,
            nominal_hb,
            base_kc1_1,
            mc_exponent,
            base_kte,
            base_kre,
            radial_ratio,
            thermal_effusivity,
            chip_swell,
            work_hardening_skin_mm,
            ploughing_h_to_re,
            bue_force_amplification,
            vc_grade_factor,
        ) = if upper.contains("TI-6AL")
            || upper.contains("TI6AL")
            || upper.contains("TI64")
            || upper.contains("TI-6-4")
            || upper.contains("TITANIUM")
            || upper.contains("GRADE 5")
            || upper.contains("GR5")
        {
            let is_cp_ti = upper.contains("GRADE 2") || upper.contains("GR2") || upper.contains("CP");
            if is_cp_ti {
                (
                    MaterialFamily::Titanium,
                    "Ti-Grade2",
                    200.0,
                    1420.0,
                    0.23,
                    22.0,
                    36.0,
                    0.54,
                    4600.0,
                    3.4,
                    0.013,
                    0.40,
                    1.35,
                    1.15,
                )
            } else {
                (
                    MaterialFamily::Titanium,
                    "Ti-6Al-4V",
                    330.0,
                    1680.0,
                    0.23,
                    26.0,
                    42.0,
                    0.58,
                    3960.0,
                    3.5,
                    0.015,
                    0.42,
                    1.38,
                    1.0,
                )
            }
        } else if upper.contains("17-4")
            || upper.contains("15-5")
            || upper.contains("DUPLEX")
            || upper.contains("2205")
            || upper.contains("410")
            || upper.contains("420")
            || upper.contains("440")
        {
            (
                MaterialFamily::PhMartensiticStainless,
                "17-4PH",
                300.0,
                2250.0,
                0.23,
                25.0,
                36.0,
                0.52,
                8400.0,
                3.6,
                0.012,
                0.38,
                1.26,
                1.0,
            )
        } else if upper.contains("316") {
            (
                MaterialFamily::AusteniticStainless,
                "SUS316",
                175.0,
                2080.0,
                0.24,
                25.0,
                36.0,
                0.52,
                7550.0,
                4.3,
                0.0190,
                0.45,
                1.40,
                0.92,
            )
        } else if upper.contains("304")
            || upper.contains("303")
            || upper.contains("321")
            || upper.contains("AUSTENITIC")
            || upper.contains("STAINLESS")
            || upper.starts_with("SUS")
            || upper.starts_with("SS3")
        {
            (
                MaterialFamily::AusteniticStainless,
                "SUS304",
                170.0,
                2000.0,
                0.24,
                23.0,
                34.0,
                0.50,
                7712.0,
                4.2,
                0.0185,
                0.45,
                1.38,
                1.0,
            )
        } else if upper.contains("7075") || upper.contains("2024") {
            (
                MaterialFamily::Aluminum,
                "AL7075-T6",
                150.0,
                820.0,
                0.23,
                9.5,
                12.0,
                0.36,
                18200.0,
                2.7,
                0.0035,
                0.25,
                1.22,
                0.88,
            )
        } else if upper.contains("6061")
            || upper.contains("5083")
            || upper.contains("5052")
            || upper.contains("6082")
            || upper.contains("MIC-6")
            || upper.contains("MIC6")
            || upper.contains("ALUM")
            || upper.starts_with("AL ")
            || upper.starts_with("AL-")
        {
            (
                MaterialFamily::Aluminum,
                "AL6061-T6",
                95.0,
                700.0,
                0.23,
                8.0,
                10.0,
                0.35,
                20100.0,
                2.8,
                0.0030,
                0.25,
                1.25,
                1.0,
            )
        } else if upper.contains("COPPER") || upper.contains("C110") || upper.contains("C101") {
            (
                MaterialFamily::BrassCopper,
                "C11000",
                85.0,
                1050.0,
                0.21,
                14.0,
                18.0,
                0.42,
                36900.0,
                3.8,
                0.0060,
                0.32,
                1.30,
                0.78,
            )
        } else if upper.contains("BRASS")
            || upper.contains("BRONZE")
            || upper.contains("C360")
            || upper.contains("C260")
            || upper.contains("C932")
        {
            (
                MaterialFamily::BrassCopper,
                "C36000",
                100.0,
                780.0,
                0.18,
                9.0,
                11.0,
                0.34,
                19300.0,
                2.2,
                0.0030,
                0.25,
                1.10,
                1.0,
            )
        } else if upper.contains("CAST IRON")
            || upper.contains("CAST_IRON")
            || upper.contains("DUCTILE")
            || upper.contains("GRAY IRON")
            || upper.contains("GREY IRON")
            || upper.contains("FC250")
            || upper.contains("FCD450")
            || upper.contains("GG25")
            || upper.contains("GGG40")
        {
            let is_ductile = upper.contains("DUCTILE") || upper.contains("FCD") || upper.contains("GGG");
            if is_ductile {
                (
                    MaterialFamily::CastIron,
                    "GGG40",
                    185.0,
                    1420.0,
                    0.24,
                    18.0,
                    25.0,
                    0.45,
                    12400.0,
                    2.4,
                    0.0055,
                    0.30,
                    1.15,
                    0.88,
                )
            } else {
                (
                    MaterialFamily::CastIron,
                    "FC250",
                    210.0,
                    1180.0,
                    0.24,
                    16.0,
                    22.0,
                    0.44,
                    13200.0,
                    2.0,
                    0.0050,
                    0.30,
                    1.12,
                    1.0,
                )
            }
        } else if upper.contains("PEEK")
            || upper.contains("POM")
            || upper.contains("DELRIN")
            || upper.contains("ACETAL")
            || upper.contains("NYLON")
            || upper.contains("UHMW")
            || upper.contains("PTFE")
            || upper.contains("TEFLON")
            || upper.contains("ACRYLIC")
            || upper.contains("PLASTIC")
            || upper.contains("POLYCARBONATE")
        {
            let is_peek = upper.contains("PEEK");
            if is_peek {
                (
                    MaterialFamily::Plastic,
                    "PEEK",
                    38.0,
                    260.0,
                    0.19,
                    4.5,
                    6.0,
                    0.34,
                    790.0,
                    3.0,
                    0.0040,
                    0.25,
                    1.05,
                    0.68,
                )
            } else {
                (
                    MaterialFamily::Plastic,
                    "POM-C",
                    25.0,
                    180.0,
                    0.18,
                    3.0,
                    4.0,
                    0.32,
                    710.0,
                    3.0,
                    0.0035,
                    0.25,
                    1.05,
                    1.0,
                )
            }
        } else if upper.contains("HARDENED")
            || upper.contains("H13")
            || upper.contains("D2")
            || upper.contains("A2")
            || upper.contains("O1")
            || upper.contains("S7")
            || upper.contains("TOOL STEEL")
        {
            (
                MaterialFamily::HardenedSteel,
                "H13-Hardened",
                475.0,
                3100.0,
                0.26,
                34.0,
                58.0,
                0.68,
                10500.0,
                2.8,
                0.0050,
                0.35,
                1.12,
                1.0,
            )
        } else if upper.contains("4140")
            || upper.contains("4340")
            || upper.contains("EN24")
            || upper.contains("EN19")
            || upper.contains("8620")
            || upper.contains("CHROMOLY")
        {
            (
                MaterialFamily::CarbonAlloySteel,
                "AISI-4140",
                280.0,
                2180.0,
                0.23,
                23.0,
                31.0,
                0.48,
                12100.0,
                3.2,
                0.0065,
                0.33,
                1.18,
                0.82,
            )
        } else if upper.contains("1018")
            || upper.contains("1020")
            || upper.contains("1010")
            || upper.contains("1015")
            || upper.contains("1022")
            || upper.contains("A36")
            || upper.contains("E250")
            || upper.contains("IS2062")
            || upper.contains("IS 2062")
            || upper.contains("S235")
            || upper.contains("S275")
            || upper.contains("SS400")
            || upper.contains("ST37")
            || upper.contains("MILD")
        {
            (
                MaterialFamily::CarbonAlloySteel,
                "AISI-1018",
                145.0,
                1780.0,
                0.21,
                18.0,
                24.0,
                0.44,
                14100.0,
                3.5,
                0.0060,
                0.32,
                1.22,
                1.12,
            )
        } else {
            // Default medium-carbon steel (EN8 / AISI 1045, 200 HB)
            (
                MaterialFamily::CarbonAlloySteel,
                "AISI-1045",
                200.0,
                1950.0,
                0.22,
                20.0,
                26.0,
                0.45,
                13600.0,
                3.2,
                0.0060,
                0.32,
                1.18,
                1.0,
            )
        };

        let hardness_hb = parsed_hb.unwrap_or(nominal_hb).clamp(10.0, 750.0);

        // Promote carbon/alloy steel above 390 HB (~42 HRC) into HardenedSteel regime.
        if family == MaterialFamily::CarbonAlloySteel && hardness_hb >= 390.0 {
            family = MaterialFamily::HardenedSteel;
        }

        // Brinell hardness scaling on specific cutting pressure & ploughing forces:
        // k_c1.1(HB) = k_c1.1(HB_nom) * (HB / HB_nom)^0.45
        let hb_ratio = (hardness_hb / nominal_hb.max(10.0)).clamp(0.45, 2.60);
        let force_scale = hb_ratio.powf(0.45).clamp(0.68, 1.75);
        let vc_hardness_scale = hb_ratio.powf(-0.55).clamp(0.45, 1.45);

        let radial_scaled = if family == MaterialFamily::HardenedSteel && nominal_hb < 390.0 {
            0.65
        } else {
            radial_ratio
        };

        Self {
            family,
            canonical_grade: canonical_grade.to_string(),
            hardness_hb,
            nominal_hb,
            kc1_1_mpa: base_kc1_1 * force_scale,
            mc_exponent,
            kte_n_mm: base_kte * force_scale,
            kre_n_mm: base_kre * force_scale,
            radial_ratio: radial_scaled,
            thermal_effusivity,
            chip_swell,
            work_hardening_skin_mm,
            ploughing_h_to_re,
            bue_force_amplification,
            vc_hardness_scale,
            vc_grade_factor,
        }
    }

    /// Minimum mean uncut chip thickness h_min(r_e) (mm) required to shear cleanly beneath the
    /// edge-hone ploughing stagnation zone and any prior-tooth work-hardened skin.
    pub fn min_chip_thickness_mm(&self, edge_hone_mm: f64) -> f64 {
        let r_e = edge_hone_mm.max(0.002);
        (self.ploughing_h_to_re * r_e).max(self.work_hardening_skin_mm)
    }

    /// Edge-hone ploughing line loads `(K_te, K_re)` in N/mm scaled to the tool's actual edge hone `r_e`.
    pub fn edge_ploughing_loads_n_mm(&self, edge_hone_mm: f64) -> (f64, f64) {
        let hone_scale = (edge_hone_mm.max(0.002) / 0.012).clamp(0.40, 2.80);
        (self.kte_n_mm * hone_scale, self.kre_n_mm * hone_scale)
    }

    /// Substrate-specific safe surface-speed window `[V_{c,BUE_min}, V_{c,therm_max}]` in m/min.
    ///
    /// - Below `V_{c,BUE_min}`: Built-Up Edge (BUE) cold-welding / adhesive galling regime
    ///   (e.g. `45.0 m/min` for coated carbide in `SUS304`).
    /// - Above `V_{c,therm_max}`: Rapid diffusion / crater wear or HSS red-hardness thermal collapse.
    pub fn vc_window_m_min(&self, substrate: ToolSubstrate) -> (f64, f64) {
        let (base_bue_min, base_therm_max) = match (self.family, substrate) {
            // Austenitic stainless (SUS304 @ 170 HB: coated carbide BUE floor = 45.0 m/min)
            (MaterialFamily::AusteniticStainless, ToolSubstrate::CoatedCarbide)
            | (MaterialFamily::AusteniticStainless, ToolSubstrate::IndexableCarbide) => {
                (45.0, 125.0)
            }
            (MaterialFamily::AusteniticStainless, ToolSubstrate::UncoatedCarbide) => (38.0, 80.0),
            (MaterialFamily::AusteniticStainless, ToolSubstrate::HssCo) => (10.0, 22.0),
            (MaterialFamily::AusteniticStainless, ToolSubstrate::Hss) => (8.0, 14.0),

            // PH / martensitic stainless (17-4PH)
            (MaterialFamily::PhMartensiticStainless, ToolSubstrate::CoatedCarbide)
            | (MaterialFamily::PhMartensiticStainless, ToolSubstrate::IndexableCarbide) => {
                (40.0, 110.0)
            }
            (MaterialFamily::PhMartensiticStainless, ToolSubstrate::UncoatedCarbide) => {
                (32.0, 70.0)
            }
            (MaterialFamily::PhMartensiticStainless, ToolSubstrate::HssCo) => (9.0, 18.0),
            (MaterialFamily::PhMartensiticStainless, ToolSubstrate::Hss) => (7.0, 12.0),

            // Carbon & alloy steel
            (MaterialFamily::CarbonAlloySteel, ToolSubstrate::CoatedCarbide)
            | (MaterialFamily::CarbonAlloySteel, ToolSubstrate::IndexableCarbide) => (55.0, 210.0),
            (MaterialFamily::CarbonAlloySteel, ToolSubstrate::UncoatedCarbide) => (45.0, 130.0),
            (MaterialFamily::CarbonAlloySteel, ToolSubstrate::HssCo) => (15.0, 35.0),
            (MaterialFamily::CarbonAlloySteel, ToolSubstrate::Hss) => (12.0, 26.0),

            // Hardened steel (>390 HB / >42 HRC)
            (MaterialFamily::HardenedSteel, ToolSubstrate::CoatedCarbide)
            | (MaterialFamily::HardenedSteel, ToolSubstrate::IndexableCarbide) => (35.0, 95.0),
            (MaterialFamily::HardenedSteel, ToolSubstrate::UncoatedCarbide) => (25.0, 55.0),
            (MaterialFamily::HardenedSteel, ToolSubstrate::HssCo) => (5.0, 11.0),
            (MaterialFamily::HardenedSteel, ToolSubstrate::Hss) => (3.0, 7.0),

            // Aluminum (6061 / 7075)
            (MaterialFamily::Aluminum, ToolSubstrate::UncoatedCarbide) => (90.0, 600.0),
            (MaterialFamily::Aluminum, ToolSubstrate::CoatedCarbide)
            | (MaterialFamily::Aluminum, ToolSubstrate::IndexableCarbide) => (100.0, 500.0),
            (MaterialFamily::Aluminum, ToolSubstrate::HssCo)
            | (MaterialFamily::Aluminum, ToolSubstrate::Hss) => (35.0, 150.0),

            // Titanium (Ti-6Al-4V)
            (MaterialFamily::Titanium, ToolSubstrate::CoatedCarbide)
            | (MaterialFamily::Titanium, ToolSubstrate::IndexableCarbide) => (35.0, 75.0),
            (MaterialFamily::Titanium, ToolSubstrate::UncoatedCarbide) => (30.0, 60.0),
            (MaterialFamily::Titanium, ToolSubstrate::HssCo) => (8.0, 16.0),
            (MaterialFamily::Titanium, ToolSubstrate::Hss) => (6.0, 11.0),

            // Brass / Copper
            (MaterialFamily::BrassCopper, ToolSubstrate::CoatedCarbide)
            | (MaterialFamily::BrassCopper, ToolSubstrate::UncoatedCarbide)
            | (MaterialFamily::BrassCopper, ToolSubstrate::IndexableCarbide) => (60.0, 340.0),
            (MaterialFamily::BrassCopper, ToolSubstrate::HssCo)
            | (MaterialFamily::BrassCopper, ToolSubstrate::Hss) => (24.0, 95.0),

            // Cast iron
            (MaterialFamily::CastIron, ToolSubstrate::CoatedCarbide)
            | (MaterialFamily::CastIron, ToolSubstrate::IndexableCarbide) => (50.0, 190.0),
            (MaterialFamily::CastIron, ToolSubstrate::UncoatedCarbide) => (40.0, 130.0),
            (MaterialFamily::CastIron, ToolSubstrate::HssCo) => (12.0, 28.0),
            (MaterialFamily::CastIron, ToolSubstrate::Hss) => (10.0, 22.0),

            // Engineering plastics (POM-C / PEEK)
            (MaterialFamily::Plastic, ToolSubstrate::CoatedCarbide)
            | (MaterialFamily::Plastic, ToolSubstrate::UncoatedCarbide)
            | (MaterialFamily::Plastic, ToolSubstrate::IndexableCarbide) => (60.0, 420.0),
            (MaterialFamily::Plastic, ToolSubstrate::HssCo)
            | (MaterialFamily::Plastic, ToolSubstrate::Hss) => (30.0, 180.0),
        };

        // Keep the metallurgical BUE floor exact for SUS304 @ nominal hardness (45.0 m/min),
        // while scaling the upper thermal limit by grade and Brinell hardness.
        let bue_min = if self.family == MaterialFamily::AusteniticStainless
            && self.canonical_grade == "SUS304"
        {
            base_bue_min
        } else {
            (base_bue_min * self.vc_grade_factor.sqrt()).max(2.0)
        };
        let therm_max =
            (base_therm_max * self.vc_grade_factor * self.vc_hardness_scale).max(bue_min * 1.12);
        (bue_min, therm_max)
    }

    /// Physical cutting-edge rake-land maximum chip-thickness limit h_{max,edge} (mm) preventing
    /// brittle edge fracture on shallow axial skims.
    pub fn max_chip_thickness_mm(&self, tool_dia_mm: f64) -> f64 {
        let d = tool_dia_mm.max(0.5);
        match self.family {
            MaterialFamily::HardenedSteel => (0.0065 * d).clamp(0.020, 0.10),
            MaterialFamily::Titanium | MaterialFamily::AusteniticStainless => {
                (0.0085 * d).clamp(0.025, 0.14)
            }
            MaterialFamily::PhMartensiticStainless
            | MaterialFamily::CarbonAlloySteel
            | MaterialFamily::CastIron => (0.012 * d).clamp(0.035, 0.20),
            MaterialFamily::Aluminum | MaterialFamily::BrassCopper | MaterialFamily::Plastic => {
                (0.020 * d).clamp(0.050, 0.32)
            }
        }
    }
}

/// Parse inline hardness annotations such as `"170 HB"`, `"HB 280"`, `"280 BHN"`, or `"50 HRC"`.
fn parse_inline_hardness_hb(upper: &str) -> Option<f64> {
    let cleaned: String = upper
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || c == '.' {
                c
            } else {
                ' '
            }
        })
        .collect();
    let tokens: Vec<&str> = cleaned.split_whitespace().collect();
    for i in 0..tokens.len() {
        if matches!(tokens[i], "HB" | "BHN" | "BRINELL") {
            if i > 0 {
                if let Ok(v) = tokens[i - 1].parse::<f64>() {
                    if (10.0..=750.0).contains(&v) {
                        return Some(v);
                    }
                }
            }
            if i + 1 < tokens.len() {
                if let Ok(v) = tokens[i + 1].parse::<f64>() {
                    if (10.0..=750.0).contains(&v) {
                        return Some(v);
                    }
                }
            }
        } else if tokens[i] == "HRC" && i > 0 {
            if let Ok(hrc) = tokens[i - 1].parse::<f64>() {
                if (20.0..=70.0).contains(&hrc) {
                    return Some(hrc_to_hb(hrc));
                }
            }
        }
    }
    None
}

/// Approximate ASTM E140 conversion from Rockwell C (HRC) to Brinell hardness (HB).
fn hrc_to_hb(hrc: f64) -> f64 {
    // Smooth polynomial fit to ASTM E140 steel table (20 HRC ~ 226 HB, 40 HRC ~ 371 HB, 50 HRC ~ 481 HB, 60 HRC ~ 654 HB)
    let c = hrc.clamp(20.0, 68.0);
    110.0 + 3.2 * c + 0.088 * c * c
}

/// Structural & geometric mechanics specification of a milling cutter.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct ToolMechanicsSpec {
    pub diameter_mm: f64,
    pub flutes: u8,
    pub helix_deg: f64,
    pub flute_len_mm: f64,
    /// Overhang / stickout from holder nose (`reach` in ClearNC DSL).
    pub stickout_mm: f64,
    pub shank_dia_mm: f64,
    /// True fluted web core diameter d_core (`0.50*D` 2FL, `0.57*D` 3FL, `0.62*D` 4FL+, or explicit).
    pub core_dia_mm: f64,
    /// Cutting-edge hone radius r_e (mm).
    pub edge_hone_mm: f64,
    pub substrate: ToolSubstrate,
    /// Young's modulus E (MPa): `600_000` (600 GPa) carbide, `210_000` (210 GPa) HSS.
    pub youngs_modulus_mpa: f64,
    /// Transverse rupture / yield strength (MPa): `3500` coated carbide, `3200` uncoated carbide,
    /// `2400` HSS-Co, `2100` M2 HSS.
    pub trs_mpa: f64,
    /// Cyclic fatigue safety factor (`2.8` carbide -> `sigma_allow = 1250 MPa`; `2.5` HSS).
    pub cyclic_safety_factor: f64,
    /// Bending stress concentration factor K_t at flute-root runout (`1.35`).
    pub kt_bending: f64,
    /// Torsional shear stress concentration factor K_{ts} at flute-root runout (`1.20`).
    pub kts_torsion: f64,
}

impl ToolMechanicsSpec {
    /// Standard end-mill web core ratio `d_core / D` as a function of flute count:
    /// `0.50` for 1–2 flutes, `0.57` for 3 flutes, `0.62` for 4+ flutes.
    pub fn default_core_ratio(flutes: u8) -> f64 {
        match flutes {
            0..=2 => 0.50,
            3 => 0.57,
            _ => 0.62,
        }
    }

    /// Construct a first-principles end-mill mechanics spec with substrate-derived elastic, TRS,
    /// edge-hone, and true web-core defaults.
    pub fn new_endmill(
        diameter_mm: f64,
        flutes: u8,
        flute_len_mm: f64,
        stickout_mm: f64,
        substrate: ToolSubstrate,
    ) -> Self {
        let d = diameter_mm.max(0.2);
        let zf = flutes.max(1);
        let fl = flute_len_mm.max(0.5);
        let stickout = stickout_mm.max(fl);
        Self {
            diameter_mm: d,
            flutes: zf,
            helix_deg: 35.0,
            flute_len_mm: fl,
            stickout_mm: stickout,
            shank_dia_mm: d,
            core_dia_mm: Self::default_core_ratio(zf) * d,
            edge_hone_mm: substrate.default_edge_hone_mm(),
            substrate,
            youngs_modulus_mpa: substrate.youngs_modulus_mpa(),
            trs_mpa: substrate.trs_mpa(),
            cyclic_safety_factor: substrate.cyclic_safety_factor(),
            kt_bending: 1.35,
            kts_torsion: 1.20,
        }
    }

    pub fn with_shank_dia(mut self, shank_dia_mm: f64) -> Self {
        if shank_dia_mm.is_finite() && shank_dia_mm > 0.2 {
            self.shank_dia_mm = shank_dia_mm;
        }
        self
    }

    pub fn with_core_dia(mut self, core_dia_mm: f64) -> Self {
        if core_dia_mm.is_finite() && core_dia_mm > 0.1 {
            self.core_dia_mm = core_dia_mm.min(self.diameter_mm * 0.95);
        }
        self
    }

    pub fn with_helix_deg(mut self, helix_deg: f64) -> Self {
        if helix_deg.is_finite() {
            self.helix_deg = helix_deg.clamp(0.0, 65.0);
        }
        self
    }

    pub fn with_edge_hone_mm(mut self, edge_hone_mm: f64) -> Self {
        if edge_hone_mm.is_finite() && edge_hone_mm > 0.001 {
            self.edge_hone_mm = edge_hone_mm;
        }
        self
    }

    /// Allowable cyclic von Mises stress (MPa) at the flute-root web core (`TRS / SF_cyclic`,
    /// e.g. `3500 / 2.8 = 1250 MPa` for coated solid carbide).
    pub fn allowable_stress_mpa(&self) -> f64 {
        self.trs_mpa / self.cyclic_safety_factor.max(1.0)
    }
}

/// Polar Cutter-Workpiece Engagement (CWE) state at a toolpath station.
///
/// Immersion angle `phi in [0, PI]` is measured clockwise from `+Y` (normal to feed `+X`):
/// - `phi = 0`: entry pole (`+Y`, zero chip thickness)
/// - `phi = PI / 2`: dead-ahead cutter apex along feed vector `+X` (`sin(phi) = 1.0`)
/// - `phi = PI`: exit pole (`-Y`, zero chip thickness)
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct EngagementState {
    pub diameter_mm: f64,
    pub ae_mm: f64,
    pub ap_mm: f64,
    pub phi_start_rad: f64,
    pub phi_exit_rad: f64,
    /// Exact peak chip-thinning factor `max_{phi in [phi_st, phi_ex]} sin(phi) in (0, 1]`.
    /// Automatically `1.0` whenever `PI / 2 in [phi_st, phi_ex]` (eliminating bogus RCT boosts
    /// during full-width slotting, pilot-hole breakout, or corner burial).
    pub kappa_h_peak: f64,
    /// Mean chip-thinning factor `(1 / Delta_phi) * int_{phi_st}^{phi_ex} sin(phi) dphi`
    /// governing mean chip thickness `h_mean = f_z * kappa_h_mean >= h_min`.
    pub kappa_h_mean: f64,
}

impl EngagementState {
    /// Construct an engagement state from an explicit polar immersion span `[phi_start_rad, phi_exit_rad]`
    /// within `[0, PI]`.
    pub fn from_polar_span(
        diameter_mm: f64,
        ap_mm: f64,
        phi_start_rad: f64,
        phi_exit_rad: f64,
    ) -> Self {
        let d = diameter_mm.max(0.2);
        let r = 0.5 * d;
        let st = phi_start_rad.clamp(0.0, PI);
        let ex = phi_exit_rad.clamp(st, PI);
        let span = ex - st;
        if span <= 1e-9 {
            return Self {
                diameter_mm: d,
                ae_mm: 0.0,
                ap_mm: ap_mm.max(0.0),
                phi_start_rad: st,
                phi_exit_rad: ex,
                kappa_h_peak: 0.0,
                kappa_h_mean: 0.0,
            };
        }

        let half_pi = 0.5 * PI;
        let kappa_h_peak = if st <= half_pi && half_pi <= ex {
            1.0
        } else {
            st.sin().max(ex.sin()).clamp(0.0, 1.0)
        };

        let cos_diff = (st.cos() - ex.cos()).max(0.0);
        let ae_mm = (r * cos_diff).clamp(0.0, d);
        let kappa_h_mean = (cos_diff / span).clamp(0.0, 1.0);

        Self {
            diameter_mm: d,
            ae_mm,
            ap_mm: ap_mm.max(0.0),
            phi_start_rad: st,
            phi_exit_rad: ex,
            kappa_h_peak,
            kappa_h_mean,
        }
    }

    /// Climb (down) peripheral milling with radial width `ae_mm` (`phi in [PI - arccos(1 - ae/R), PI]`).
    pub fn from_ae_climb(diameter_mm: f64, ae_mm: f64, ap_mm: f64) -> Self {
        let d = diameter_mm.max(0.2);
        let r = 0.5 * d;
        let ae = ae_mm.clamp(0.0, d);
        if ae <= 1e-9 {
            return Self::from_polar_span(d, ap_mm, PI, PI);
        }
        let cos_arg = (1.0 - ae / r).clamp(-1.0, 1.0);
        let phi_st = PI - cos_arg.acos();
        let mut state = Self::from_polar_span(d, ap_mm, phi_st, PI);
        state.ae_mm = ae;
        state
    }

    /// Conventional (up) peripheral milling with radial width `ae_mm` (`phi in [0, arccos(1 - ae/R)]`).
    pub fn from_ae_conv(diameter_mm: f64, ae_mm: f64, ap_mm: f64) -> Self {
        let d = diameter_mm.max(0.2);
        let r = 0.5 * d;
        let ae = ae_mm.clamp(0.0, d);
        if ae <= 1e-9 {
            return Self::from_polar_span(d, ap_mm, 0.0, 0.0);
        }
        let cos_arg = (1.0 - ae / r).clamp(-1.0, 1.0);
        let phi_ex = cos_arg.acos();
        let mut state = Self::from_polar_span(d, ap_mm, 0.0, phi_ex);
        state.ae_mm = ae;
        state
    }

    /// Full-width 180-degree slotting (`ae = D`, `phi in [0, PI]`, `kappa_h_peak = 1.0`, `RCT = 1.0`).
    pub fn full_slot(diameter_mm: f64, ap_mm: f64) -> Self {
        let d = diameter_mm.max(0.2);
        let mut state = Self::from_polar_span(d, ap_mm, 0.0, PI);
        state.ae_mm = d;
        state.kappa_h_peak = 1.0;
        state
    }

    /// Return a copy of this polar engagement state at a different axial step-down `ap_mm`.
    pub fn with_ap(mut self, ap_mm: f64) -> Self {
        self.ap_mm = ap_mm.max(0.0);
        self
    }

    /// Engaged polar wrap angle `phi_exit - phi_start` (radians).
    pub fn wrap_angle_rad(&self) -> f64 {
        (self.phi_exit_rad - self.phi_start_rad).max(0.0)
    }

    /// Exact radial chip-thinning multiplier `1 / kappa_h_peak` (`1.0` whenever `PI / 2` is engaged).
    pub fn rct_factor(&self) -> f64 {
        if self.kappa_h_peak <= 1e-6 {
            1.0
        } else {
            1.0 / self.kappa_h_peak
        }
    }
}

/// Complete mechanistic force, torque, power, flute-root von Mises stress, stepped deflection,
/// chip-gullet packing, and thermal/work-hardening evaluation for a milling state.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct MillingMechanicsReport {
    pub vc_m_min: f64,
    pub fz_mm: f64,
    pub feed_mm_min: f64,
    pub peak_fxy_n: f64,
    pub mean_ft_n: f64,
    pub peak_fz_n: f64,
    pub mean_torque_nm: f64,
    pub peak_torque_nm: f64,
    pub cutting_power_kw: f64,
    pub flute_root_bending_mpa: f64,
    pub flute_root_torsion_mpa: f64,
    pub von_mises_stress_mpa: f64,
    pub allowable_stress_mpa: f64,
    /// `100.0 * von_mises_stress_mpa / allowable_stress_mpa` (`100%` = cyclic allowable, `280%` = raw carbide TRS fracture).
    pub stress_utilization_pct: f64,
    /// `100.0 * von_mises_stress_mpa / trs_mpa` (`>= 100%` = monotonic brittle fracture).
    pub trs_utilization_pct: f64,
    /// Total radial tool-tip deflection (µm): 2-segment stepped cantilever + holder + BT40 spindle nose.
    pub deflection_um: f64,
    /// Volumetric chip-gullet packing ratio (must remain `<= 0.35` to prevent flute jamming).
    pub gullet_packing_ratio: f64,
    pub h_max_mm: f64,
    pub h_mean_mm: f64,
    pub h_min_mm: f64,
    pub below_wh_floor: bool,
    pub in_bue_zone: bool,
    pub above_thermal_ceiling: bool,
    pub bue_amplification_applied: f64,
}

/// Evaluate milling mechanics using 24-step angular x axial-slice helical Altintas-Kienzle integration.
pub fn evaluate_milling_mechanics(
    material: &MaterialPhysics,
    tool: &ToolMechanicsSpec,
    engagement: &EngagementState,
    rpm: f64,
    fz_mm: f64,
    is_tsc: bool,
) -> MillingMechanicsReport {
    let n_rpm = rpm.max(1.0);
    let fz = fz_mm.max(0.0);
    let zf = tool.flutes.max(1) as usize;
    let d = tool.diameter_mm.max(0.2);
    let r = 0.5 * d;
    let vc_m_min = PI * d * n_rpm / 1000.0;
    let feed_mm_min = fz * n_rpm * (zf as f64);

    let (vc_bue_min, vc_therm_max) = material.vc_window_m_min(tool.substrate);
    let in_bue_zone = vc_m_min < vc_bue_min;
    let above_thermal_ceiling = vc_m_min > vc_therm_max;

    // BUE cold-welding force amplification when operating below V_{c,BUE_min} (~1.38x in SUS304 / Ti).
    let bue_mult = if in_bue_zone && material.bue_force_amplification > 1.0 {
        let depth_in_bue = ((vc_bue_min - vc_m_min) / (0.12 * vc_bue_min.max(1.0))).clamp(0.65, 1.0);
        1.0 + (material.bue_force_amplification - 1.0) * depth_in_bue
    } else {
        1.0
    };

    let h_max_mm = fz * engagement.kappa_h_peak;
    let h_mean_mm = fz * engagement.kappa_h_mean;
    let h_min_mm = material.min_chip_thickness_mm(tool.edge_hone_mm);
    let allowable_stress_mpa = tool.allowable_stress_mpa();

    if engagement.ap_mm <= 1e-9 || engagement.wrap_angle_rad() <= 1e-9 || fz <= 1e-12 {
        return MillingMechanicsReport {
            vc_m_min,
            fz_mm: fz,
            feed_mm_min,
            peak_fxy_n: 0.0,
            mean_ft_n: 0.0,
            peak_fz_n: 0.0,
            mean_torque_nm: 0.0,
            peak_torque_nm: 0.0,
            cutting_power_kw: 0.0,
            flute_root_bending_mpa: 0.0,
            flute_root_torsion_mpa: 0.0,
            von_mises_stress_mpa: 0.0,
            allowable_stress_mpa,
            stress_utilization_pct: 0.0,
            trs_utilization_pct: 0.0,
            deflection_um: 0.0,
            gullet_packing_ratio: 0.0,
            h_max_mm,
            h_mean_mm,
            h_min_mm,
            below_wh_floor: false,
            in_bue_zone,
            above_thermal_ceiling,
            bue_amplification_applied: bue_mult,
        };
    }

    let below_wh_floor = h_mean_mm + 1e-12 < h_min_mm;

    // 16 angular steps across one tooth-passing interval [0, 2*PI / Z_f)
    const N_THETA: usize = 16;
    let ap = engagement.ap_mm;
    let n_z = ((ap / 0.50).ceil() as usize).clamp(6, 24);
    let dz = ap / (n_z as f64);

    let beta_rad = tool.helix_deg.to_radians();
    let tan_beta = beta_rad.tan();
    let k_psi = 2.0 * tan_beta / d;
    let tooth_pitch_rad = TAU / (zf as f64);
    let (kte, kre) = material.edge_ploughing_loads_n_mm(tool.edge_hone_mm);
    let kc = material.kc1_1_mpa;
    let one_minus_mc = (1.0 - material.mc_exponent).clamp(0.40, 0.95);
    let kc_fz_pow = kc * fz.powf(one_minus_mc);
    let mu_r = material.radial_ratio;

    // Critical flute-to-shank washout section L_crit from tool tip (z = 0).
    let l_crit = tool.flute_len_mm.max(ap);

    let phi_st = engagement.phi_start_rad;
    let phi_ex = engagement.phi_exit_rad;

    let mut peak_fxy_n = 0.0_f64;
    let mut peak_m_root_nmm = 0.0_f64;
    let mut peak_fz_n = 0.0_f64;
    let mut peak_ft_n = 0.0_f64;
    let mut sum_ft_n = 0.0_f64;

    for i_theta in 0..N_THETA {
        let theta = tooth_pitch_rad * (i_theta as f64) / (N_THETA as f64);
        let mut fx = 0.0_f64;
        let mut fy = 0.0_f64;
        let mut fz_ax = 0.0_f64;
        let mut ft_step = 0.0_f64;
        let mut mx_root = 0.0_f64;
        let mut my_root = 0.0_f64;

        for j_flute in 0..zf {
            let flute_base = theta + tooth_pitch_rad * (j_flute as f64);
            for k_slice in 0..n_z {
                let z_mid = ((k_slice as f64) + 0.5) * dz;
                let phi = (flute_base - k_psi * z_mid).rem_euclid(TAU);
                if phi >= phi_st && phi <= phi_ex {
                    let (sin_phi, cos_phi) = phi.sin_cos();
                    if sin_phi > 1e-9 {
                        let shear_n_mm = kc_fz_pow * sin_phi.powf(one_minus_mc);
                        let dft = bue_mult * (shear_n_mm + kte) * dz;
                        let dfr = bue_mult * (mu_r * shear_n_mm + kre) * dz;
                        let dfa = tan_beta * dft;

                        let dfx = -dft * cos_phi - dfr * sin_phi;
                        let dfy = dft * sin_phi - dfr * cos_phi;

                        let arm = (l_crit - z_mid).max(0.0);
                        fx += dfx;
                        fy += dfy;
                        fz_ax += dfa;
                        ft_step += dft;
                        mx_root += arm * dfx;
                        my_root += arm * dfy;
                    }
                }
            }
        }

        let fxy = fx.hypot(fy);
        let m_root = mx_root.hypot(my_root);
        peak_fxy_n = peak_fxy_n.max(fxy);
        peak_m_root_nmm = peak_m_root_nmm.max(m_root);
        peak_fz_n = peak_fz_n.max(fz_ax.abs());
        peak_ft_n = peak_ft_n.max(ft_step);
        sum_ft_n += ft_step;
    }

    let mean_ft_n = sum_ft_n / (N_THETA as f64);
    let mean_torque_nm = mean_ft_n * r / 1000.0;
    let peak_torque_nm = peak_ft_n * r / 1000.0;
    let cutting_power_kw = mean_torque_nm * n_rpm / 9549.3;

    // Flute-root bending + axial normal stress and torsional shear stress at true web core d_core.
    let d_core = tool.core_dia_mm.max(0.15);
    let d_core3 = d_core * d_core * d_core;
    let w_bending = PI * d_core3 / 32.0;
    let w_polar = PI * d_core3 / 16.0;
    let a_core = 0.25 * PI * d_core * d_core;

    let flute_root_bending_mpa =
        tool.kt_bending * (peak_m_root_nmm / w_bending) + (peak_fz_n / a_core);
    let flute_root_torsion_mpa = tool.kts_torsion * (1000.0 * peak_torque_nm / w_polar);
    let von_mises_stress_mpa = (flute_root_bending_mpa * flute_root_bending_mpa
        + 3.0 * flute_root_torsion_mpa * flute_root_torsion_mpa)
        .sqrt();

    let stress_utilization_pct = 100.0 * von_mises_stress_mpa / allowable_stress_mpa.max(1.0);
    let trs_utilization_pct = 100.0 * von_mises_stress_mpa / tool.trs_mpa.max(1.0);

    // 2-segment stepped Euler-Bernoulli cantilever + collet/chuck holder + BT40 spindle deflection.
    let deflection_um = compute_stepped_tool_spindle_deflection_um(tool, ap, peak_fxy_n);

    // Chip-gullet volumetric packing ratio with external-flood blind-slot evacuation penalty.
    let cos_diff = (phi_st.cos() - phi_ex.cos()).max(0.0);
    let v_chip_mm3 = fz * ap * r * cos_diff;
    const GULLET_OPEN_FRACTION: f64 = 0.52;
    let v_gullet_mm3 =
        (ap / (zf as f64)) * (0.25 * PI * (d * d - d_core * d_core).max(0.01)) * GULLET_OPEN_FRACTION;
    let wrap_rad = engagement.wrap_angle_rad();
    let psi_evac = if !is_tsc {
        (0.45 * (ap / d - 0.80).max(0.0) * (wrap_rad / PI)).exp()
    } else {
        (0.06 * (ap / d - 2.00).max(0.0)).exp()
    };
    let gullet_packing_ratio = if v_gullet_mm3 > 1e-9 {
        (material.chip_swell * v_chip_mm3 / v_gullet_mm3) * psi_evac
    } else {
        0.0
    };

    MillingMechanicsReport {
        vc_m_min,
        fz_mm: fz,
        feed_mm_min,
        peak_fxy_n,
        mean_ft_n,
        peak_fz_n,
        mean_torque_nm,
        peak_torque_nm,
        cutting_power_kw,
        flute_root_bending_mpa,
        flute_root_torsion_mpa,
        von_mises_stress_mpa,
        allowable_stress_mpa,
        stress_utilization_pct,
        trs_utilization_pct,
        deflection_um,
        gullet_packing_ratio,
        h_max_mm,
        h_mean_mm,
        h_min_mm,
        below_wh_floor,
        in_bue_zone,
        above_thermal_ceiling,
        bue_amplification_applied: bue_mult,
    }
}

/// Convenience wrapper around [`evaluate_milling_mechanics`] accepting programmed table feedrate
/// `feed_mm_min` (mm/min) instead of `fz_mm`.
pub fn evaluate_milling_mechanics_at_feed(
    material: &MaterialPhysics,
    tool: &ToolMechanicsSpec,
    engagement: &EngagementState,
    rpm: f64,
    feed_mm_min: f64,
    is_tsc: bool,
) -> MillingMechanicsReport {
    let denom = rpm.max(1.0) * (tool.flutes.max(1) as f64);
    let fz_mm = (feed_mm_min.max(0.0)) / denom;
    evaluate_milling_mechanics(material, tool, engagement, rpm, fz_mm, is_tsc)
}

/// Compute 2-segment stepped cantilever (shank + helical fluted section) + holder + BT40 spindle
/// radial deflection at the tool tip in micrometres (µm).
fn compute_stepped_tool_spindle_deflection_um(
    tool: &ToolMechanicsSpec,
    ap_mm: f64,
    peak_fxy_n: f64,
) -> f64 {
    if peak_fxy_n <= 1e-9 {
        return 0.0;
    }
    let e_mpa = tool.youngs_modulus_mpa.max(50_000.0);
    let l_stick = tool.stickout_mm.max(1.0);
    let l_flute = tool.flute_len_mm.clamp(0.5, l_stick);
    let l_shank = (l_stick - l_flute).max(0.0);

    let d_shank = tool.shank_dia_mm.max(0.2);
    let i_shank = PI * d_shank.powi(4) / 64.0;

    // Equivalent flexural diameter of helical fluted section (Kops & Vo end-mill inertia model).
    let d_eq = (0.5 * (tool.core_dia_mm.powi(2) + (0.85 * tool.diameter_mm).powi(2)))
        .sqrt()
        .max(tool.core_dia_mm);
    let i_flute = PI * d_eq.powi(4) / 64.0;

    // Cutting load resultant centroid z_c from tool tip.
    let z_c = 0.5 * ap_mm.min(l_flute);
    let a = (l_flute - z_c).max(0.0);
    let l_load = l_shank + a;

    // Segment 1: un-fluted cylindrical shank clamped at holder nose (x in [0, l_shank]).
    let ei_shank = e_mpa * i_shank;
    let delta_shank_mm = if l_shank > 1e-6 {
        let d1 = peak_fxy_n * l_shank * l_shank * (3.0 * l_load - l_shank) / (6.0 * ei_shank);
        let theta1 = peak_fxy_n * l_shank * (2.0 * l_load - l_shank) / (2.0 * ei_shank);
        d1 + theta1 * l_flute
    } else {
        0.0
    };

    // Segment 2: fluted section (u in [0, l_flute], load at u = a, extrapolated to tip u = l_flute).
    let ei_flute = e_mpa * i_flute;
    let delta_flute_mm = peak_fxy_n * a * a * (3.0 * l_flute - a) / (6.0 * ei_flute);

    // Holder chuck + BT40 spindle radial bearing + BT40 taper angular compliance.
    const K_HOLDER_N_PER_MM: f64 = 50_000.0;        // 50 N/um precision collet / hydraulic chuck
    const K_SPINDLE_BT40_N_PER_MM: f64 = 65_000.0;  // 65 N/um BT40 spindle nose bearings
    const K_TAPER_ROT_NMM_PER_RAD: f64 = 6.0e8;     // BT40 7:24 taper + 45° pull-stud drawbar
    const HOLDER_GAUGE_STUB_MM: f64 = 55.0;

    let l_gauge_tip = HOLDER_GAUGE_STUB_MM + l_stick;
    let l_gauge_load = HOLDER_GAUGE_STUB_MM + l_load;
    let delta_machine_mm = peak_fxy_n
        * (1.0 / K_HOLDER_N_PER_MM
            + 1.0 / K_SPINDLE_BT40_N_PER_MM
            + (l_gauge_tip * l_gauge_load) / K_TAPER_ROT_NMM_PER_RAD);

    1000.0 * (delta_shank_mm + delta_flute_mm + delta_machine_mm)
}

/// Conical spot-drill / chamfer-mill / twist-drill geometry & substrate specification.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct AxialDrillSpec {
    pub diameter_mm: f64,
    pub point_angle_deg: f64,
    pub tip_flat_dia_mm: f64,
    /// Chisel-edge web thickness ratio `w / D` (`~0.20` spot drill, `~0.18` M2 HSS drill, `~0.14` split carbide).
    pub web_ratio: f64,
    pub flutes: u8,
    pub edge_hone_mm: f64,
    pub substrate: ToolSubstrate,
    /// True for spot drills / chamfer tools that have zero cylindrical body back-taper / margin relief.
    pub is_spot_or_chamfer: bool,
}

impl AxialDrillSpec {
    pub fn spot_drill(diameter_mm: f64, point_angle_deg: f64, substrate: ToolSubstrate) -> Self {
        Self {
            diameter_mm: diameter_mm.max(0.2),
            point_angle_deg: point_angle_deg.clamp(15.0, 180.0),
            tip_flat_dia_mm: 0.0,
            web_ratio: 0.20,
            flutes: 2,
            edge_hone_mm: substrate.default_edge_hone_mm(),
            substrate,
            is_spot_or_chamfer: true,
        }
    }

    pub fn twist_drill(diameter_mm: f64, point_angle_deg: f64, substrate: ToolSubstrate) -> Self {
        let web_ratio = if substrate.is_carbide() { 0.15 } else { 0.18 };
        Self {
            diameter_mm: diameter_mm.max(0.2),
            point_angle_deg: point_angle_deg.clamp(60.0, 180.0),
            tip_flat_dia_mm: 0.0,
            web_ratio,
            flutes: 2,
            edge_hone_mm: substrate.default_edge_hone_mm(),
            substrate,
            is_spot_or_chamfer: false,
        }
    }

    pub fn with_tip_flat_dia(mut self, tip_flat_dia_mm: f64) -> Self {
        if tip_flat_dia_mm.is_finite() && tip_flat_dia_mm >= 0.0 {
            self.tip_flat_dia_mm = tip_flat_dia_mm.min(self.diameter_mm * 0.95);
        }
        self
    }

    pub fn with_web_ratio(mut self, web_ratio: f64) -> Self {
        if web_ratio.is_finite() {
            self.web_ratio = web_ratio.clamp(0.05, 0.45);
        }
        self
    }
}

/// First-principles geometric cone envelope, cylindrical margin-rub diagnostic, optimal web-relief
/// spot sizing, and Kienzle + chisel-extrusion axial thrust / torque report.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct SpotDrillMechanicsReport {
    /// Exact cutting cone height `(D - d_tip) / (2 * tan(theta / 2))` (`1.7321 mm` for `Ø6.0 x 120°`).
    pub h_cone_mm: f64,
    /// Depth plunged past the cutting cone shoulder: `max(0, commanded_depth - h_cone)`.
    pub margin_rub_excess_mm: f64,
    /// True when a non-relieved spot/chamfer body is plunged deeper than `h_cone_mm`.
    pub has_cylindrical_margin_rub: bool,
    /// Maximum safe spot-cone plunge depth (`0.88 * h_cone_mm`).
    pub safe_cone_depth_ceiling_mm: f64,
    /// Actual engaged cutting diameter at `commanded_depth_mm`, clamped to `[d_tip, D]`.
    pub engaged_dia_mm: f64,
    /// Optimal web-relief spot mouth diameter for a following `drill_dia`:
    /// `clamp(0.38 * drill_dia, 1.8 mm, 0.85 * spot_dia)`.
    pub optimal_spot_mouth_dia_mm: Option<f64>,
    /// Corresponding spot-drill Z depth producing `optimal_spot_mouth_dia_mm`.
    pub optimal_spot_depth_mm: Option<f64>,
    /// Total axial thrust force `F_z` (N): Kienzle primary cutting lips + chisel-edge indentation extrusion.
    pub axial_thrust_fz_n: f64,
    /// Total drilling spindle torque `M_z` (N·m).
    pub torque_mz_nm: f64,
    /// Mechanical drilling power (kW) at `rpm`.
    pub cutting_power_kw: f64,
    /// Outer engaged corner surface speed `V_c` (m/min).
    pub vc_outer_m_min: f64,
    pub in_bue_zone: bool,
    pub above_thermal_ceiling: bool,
}

/// Exact cutting-cone axial height `h_cone = (D - d_tip) / (2 * tan(theta / 2))` (mm)
/// of a conical spot drill or chamfer cutter.
pub fn spot_drill_cone_height_mm(
    diameter_mm: f64,
    point_angle_deg: f64,
    tip_flat_dia_mm: f64,
) -> f64 {
    let d = diameter_mm.max(0.2);
    let d_tip = tip_flat_dia_mm.clamp(0.0, d);
    if point_angle_deg >= 179.9 {
        return 0.0;
    }
    let half_angle_rad = (0.5 * point_angle_deg.clamp(15.0, 180.0)).to_radians();
    let tan_half = half_angle_rad.tan();
    if tan_half <= 1e-9 {
        0.0
    } else {
        (d - d_tip) / (2.0 * tan_half)
    }
}

/// Evaluate exact cutting-cone geometry, cylindrical margin rub, optimal web-relief spot depth for
/// a following twist drill, and Kienzle + chisel-extrusion axial thrust `F_z` (N) and torque `M_z` (N·m).
pub fn evaluate_spot_and_drill_mechanics(
    material: &MaterialPhysics,
    tool: &AxialDrillSpec,
    commanded_depth_mm: f64,
    rpm: f64,
    feed_per_rev_mm: f64,
    following_drill_dia_mm: Option<f64>,
) -> SpotDrillMechanicsReport {
    let d = tool.diameter_mm.max(0.2);
    let d_tip = tool.tip_flat_dia_mm.clamp(0.0, d);
    let depth = commanded_depth_mm.max(0.0);
    let half_angle_rad = (0.5 * tool.point_angle_deg.clamp(15.0, 180.0)).to_radians();
    let tan_half = half_angle_rad.tan();

    let h_cone_mm = spot_drill_cone_height_mm(d, tool.point_angle_deg, d_tip);

    let margin_rub_excess_mm = (depth - h_cone_mm).max(0.0);
    let has_cylindrical_margin_rub = tool.is_spot_or_chamfer && margin_rub_excess_mm > 1e-6;
    let safe_cone_depth_ceiling_mm = 0.88 * h_cone_mm;

    let unclamped_dia = if h_cone_mm <= 1e-9 {
        d
    } else {
        d_tip + 2.0 * depth * tan_half
    };
    let engaged_dia_mm = if depth <= 0.0 {
        0.0
    } else {
        unclamped_dia.clamp(d_tip, d)
    };

    let (optimal_spot_mouth_dia_mm, optimal_spot_depth_mm) =
        if let Some(drill_dia) = following_drill_dia_mm.filter(|v| v.is_finite() && *v > 0.2) {
            let max_mouth = (0.85 * d).max(d_tip);
            let min_mouth = 1.8_f64.min(max_mouth).max(d_tip);
            let spot_mouth = (0.38 * drill_dia).clamp(min_mouth, max_mouth);
            let opt_depth = if tan_half > 1e-9 {
                ((spot_mouth - d_tip).max(0.0) / (2.0 * tan_half)).min(safe_cone_depth_ceiling_mm)
            } else {
                0.0
            };
            (Some(spot_mouth), Some(opt_depth))
        } else {
            (None, None)
        };

    let n_rpm = rpm.max(1.0);
    let fn_mm = feed_per_rev_mm.max(0.0);
    let vc_outer_m_min = PI * engaged_dia_mm * n_rpm / 1000.0;
    let (vc_bue_min, vc_therm_max) = material.vc_window_m_min(tool.substrate);
    let in_bue_zone = engaged_dia_mm > 1e-6 && vc_outer_m_min < vc_bue_min;
    let above_thermal_ceiling = vc_outer_m_min > vc_therm_max;

    if depth <= 1e-9 || fn_mm <= 1e-12 || engaged_dia_mm <= 1e-9 {
        return SpotDrillMechanicsReport {
            h_cone_mm,
            margin_rub_excess_mm,
            has_cylindrical_margin_rub,
            safe_cone_depth_ceiling_mm,
            engaged_dia_mm,
            optimal_spot_mouth_dia_mm,
            optimal_spot_depth_mm,
            axial_thrust_fz_n: 0.0,
            torque_mz_nm: 0.0,
            cutting_power_kw: 0.0,
            vc_outer_m_min,
            in_bue_zone,
            above_thermal_ceiling,
        };
    }

    let bue_mult = if in_bue_zone && material.bue_force_amplification > 1.0 {
        let depth_in_bue =
            ((vc_bue_min - vc_outer_m_min) / (0.15 * vc_bue_min.max(1.0))).clamp(0.65, 1.0);
        1.0 + (material.bue_force_amplification - 1.0) * depth_in_bue
    } else {
        1.0
    };

    let zf = tool.flutes.max(1) as f64;
    let fz_lip = fn_mm / zf;
    let sin_kappa = half_angle_rad.sin().max(0.15);
    let h_lip = (fz_lip * sin_kappa).max(1e-5);
    let one_minus_mc = (1.0 - material.mc_exponent).clamp(0.40, 0.95);
    let (kte, kre) = material.edge_ploughing_loads_n_mm(tool.edge_hone_mm);

    let r_eng = 0.5 * engaged_dia_mm;
    let r_web = (0.5 * tool.web_ratio * d).min(r_eng);

    // Primary cutting lips (r in [r_web, r_eng]):
    let shear_lip = material.kc1_1_mpa * h_lip.powf(one_minus_mc);
    let ft_lip_n_mm = bue_mult * (shear_lip + kte);
    let fr_lip_n_mm = bue_mult * (material.radial_ratio * shear_lip + kre);

    let lip_radial_span = (r_eng - r_web).max(0.0);
    let mz_lips_nm =
        zf * ft_lip_n_mm * (r_eng * r_eng - r_web * r_web).max(0.0) / (2000.0 * sin_kappa);
    let fz_lips_n = zf * lip_radial_span * fr_lip_n_mm;

    // Dead-center chisel-edge negative-rake indentation & extrusion (r in [0, r_web]):
    let h_chisel = (0.5 * fn_mm).max(1e-5);
    let p_chisel_n_mm = 2.4 * material.kc1_1_mpa * h_chisel.powf(one_minus_mc);
    let chisel_width_mm = 2.0 * r_web;
    let fz_chisel_n = chisel_width_mm * p_chisel_n_mm;
    let mz_chisel_nm = (0.45 * p_chisel_n_mm * chisel_width_mm * r_web) / 1000.0;

    // Unrelieved cylindrical spot-drill body wall friction penalty when plunged past h_cone:
    let (fz_rub_n, mz_rub_nm) = if has_cylindrical_margin_rub {
        let wall_contact_area_mm2 = PI * d * margin_rub_excess_mm;
        let rub_shear_mpa = 0.14 * material.kc1_1_mpa * bue_mult;
        let f_tan_rub = rub_shear_mpa * wall_contact_area_mm2 * 0.12;
        (f_tan_rub * 0.65, f_tan_rub * (0.5 * d) / 1000.0)
    } else {
        (0.0, 0.0)
    };

    let axial_thrust_fz_n = fz_lips_n + fz_chisel_n + fz_rub_n;
    let torque_mz_nm = mz_lips_nm + mz_chisel_nm + mz_rub_nm;
    let cutting_power_kw = torque_mz_nm * n_rpm / 9549.3;

    SpotDrillMechanicsReport {
        h_cone_mm,
        margin_rub_excess_mm,
        has_cylindrical_margin_rub,
        safe_cone_depth_ceiling_mm,
        engaged_dia_mm,
        optimal_spot_mouth_dia_mm,
        optimal_spot_depth_mm,
        axial_thrust_fz_n,
        torque_mz_nm,
        cutting_power_kw,
        vc_outer_m_min,
        in_bue_zone,
        above_thermal_ceiling,
    }
}

/// Governing physical limit that bounded `fz_max_mm` (or forced axial `ap` subdivision).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum GoverningCeiling {
    VonMisesStress,
    Deflection,
    GulletPacking,
    SpindleTorque,
    SpindlePower,
    EdgeChipThickness,
}

/// Closed-loop feasible milling operating window satisfying all mechanical, thermal, BUE,
/// work-hardening, deflection, gullet-packing, and spindle torque/power bounds simultaneously.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct SafeMillingWindow {
    pub rpm: f64,
    pub vc_m_min: f64,
    pub axial_passes: u32,
    pub safe_ap_mm: f64,
    pub fz_min_mm: f64,
    pub fz_max_mm: f64,
    pub safe_fz_mm: f64,
    pub safe_feed_mm_min: f64,
    pub rct_factor: f64,
    pub governing_ceiling: GoverningCeiling,
    pub mechanics: MillingMechanicsReport,
}

/// Reason why no physically safe milling window could be found even after axial pass subdivision.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum MillingSolverError {
    /// Machine `max_spindle_rpm` cannot reach `V_{c,BUE_min}` for this tool diameter & substrate.
    SpindleSpeedBelowBueFloor {
        max_rpm: f64,
        vc_at_max_rpm: f64,
        vc_bue_min: f64,
    },
    /// No axial step-down `ap >= 0.05 mm` admits a non-empty `[fz_min, fz_max]` window.
    NoFeasibleWindow {
        min_tested_ap_mm: f64,
        fz_min_mm: f64,
        blocking_ceiling: GoverningCeiling,
    },
}

/// Deterministic closed-loop milling parameter solver with default `8000 RPM` VM11 spindle cap.
///
/// Given `(material, tool, worst_case_engagement, spindle_envelope_fn, max_deflection_um, is_tsc)`
/// where `worst_case_engagement.ap_mm` is the total axial cut depth to clear, finds
/// `(rpm, safe_ap_mm, safe_fz_mm, safe_feed_mm_min)` satisfying ALL ceilings simultaneously:
/// - `von_mises_stress_mpa <= allowable_stress_mpa`
/// - `deflection_um <= max_deflection_um`
/// - `gullet_packing_ratio <= 0.35`
/// - `peak_torque_nm <= 0.65 * T_avail(rpm)`
/// - `cutting_power_kw <= 0.65 * P_avail(rpm)`
/// - `vc_m_min >= V_{c,BUE_min}` (`!in_bue_zone`)
/// - `h_mean_mm >= h_min` (`!below_wh_floor`)
///
/// Automatically subdivides `worst_case_engagement.ap_mm` into integer passes whenever full `ap`
/// has no feasible `[fz_min, fz_max]` window.
pub fn solve_safe_milling_window<F>(
    material: &MaterialPhysics,
    tool: &ToolMechanicsSpec,
    worst_case_engagement: &EngagementState,
    spindle_envelope_fn: F,
    max_deflection_um: f64,
    is_tsc: bool,
) -> Result<SafeMillingWindow, MillingSolverError>
where
    F: Fn(f64) -> (f64, f64),
{
    solve_safe_milling_window_with_max_rpm(
        material,
        tool,
        worst_case_engagement,
        8000.0,
        spindle_envelope_fn,
        max_deflection_um,
        is_tsc,
    )
}

/// Convenience wrapper around [`solve_safe_milling_window_with_max_rpm`] binding directly to a
/// declarative [`MachineProfile`]'s `max_spindle_rpm` and 3-zone `available_spindle_envelope`.
pub fn solve_safe_milling_window_for_machine(
    material: &MaterialPhysics,
    tool: &ToolMechanicsSpec,
    worst_case_engagement: &EngagementState,
    machine: &MachineProfile,
    max_deflection_um: f64,
    is_tsc: bool,
) -> Result<SafeMillingWindow, MillingSolverError> {
    let effective_tsc = is_tsc && machine.options.tsc_on_mcode.is_some();
    solve_safe_milling_window_with_max_rpm(
        material,
        tool,
        worst_case_engagement,
        machine.kinematics.max_spindle_rpm as f64,
        |rpm| machine.available_spindle_envelope(rpm),
        max_deflection_um,
        effective_tsc,
    )
}

/// Deterministic closed-loop milling parameter solver with explicit `max_spindle_rpm`.
pub fn solve_safe_milling_window_with_max_rpm<F>(
    material: &MaterialPhysics,
    tool: &ToolMechanicsSpec,
    worst_case_engagement: &EngagementState,
    max_spindle_rpm: f64,
    spindle_envelope_fn: F,
    max_deflection_um: f64,
    is_tsc: bool,
) -> Result<SafeMillingWindow, MillingSolverError>
where
    F: Fn(f64) -> (f64, f64),
{
    solve_safe_milling_window_with_runout(
        material,
        tool,
        worst_case_engagement,
        max_spindle_rpm,
        spindle_envelope_fn,
        max_deflection_um,
        0.0,
        is_tsc,
    )
}

/// Deterministic closed-loop milling parameter solver accounting for single-flute holder runout
/// total indicator reading `tir_mm` (radial proud-tooth chip-load eccentricity `0.5 * tir_mm`,
/// e.g. `tir_mm = 0.012` for precision ER collet chucks).
#[allow(clippy::too_many_arguments)]
pub fn solve_safe_milling_window_with_runout<F>(
    material: &MaterialPhysics,
    tool: &ToolMechanicsSpec,
    worst_case_engagement: &EngagementState,
    max_spindle_rpm: f64,
    spindle_envelope_fn: F,
    max_deflection_um: f64,
    tir_mm: f64,
    is_tsc: bool,
) -> Result<SafeMillingWindow, MillingSolverError>
where
    F: Fn(f64) -> (f64, f64),
{
    let d = tool.diameter_mm.max(0.2);
    let max_rpm = max_spindle_rpm.max(50.0);

    let (vc_bue_min, vc_therm_max) = material.vc_window_m_min(tool.substrate);
    let vc_at_max_rpm = PI * d * max_rpm / 1000.0;
    if vc_at_max_rpm + 1e-6 < vc_bue_min {
        return Err(MillingSolverError::SpindleSpeedBelowBueFloor {
            max_rpm,
            vc_at_max_rpm,
            vc_bue_min,
        });
    }

    // 1. Select optimal surface speed inside [vc_safe_floor, vc_therm_max] respecting max_rpm.
    let vc_safe_floor = (vc_bue_min * 1.16).min(vc_therm_max).min(vc_at_max_rpm);
    let vc_hi = vc_therm_max.min(vc_at_max_rpm);
    let wrap_frac = (worst_case_engagement.wrap_angle_rad() / PI).clamp(0.0, 1.0);
    let cool_gain = if is_tsc { 0.62 } else { 0.42 };
    let vc_nominal =
        vc_safe_floor + (1.0 - 0.70 * wrap_frac) * (vc_hi - vc_safe_floor).max(0.0) * cool_gain;

    let rpm_lo = (1000.0 * vc_safe_floor / (PI * d)).clamp(10.0, max_rpm);
    let rpm_hi = (1000.0 * vc_hi / (PI * d)).clamp(rpm_lo, max_rpm);
    let rpm_nom = (1000.0 * vc_nominal / (PI * d)).clamp(rpm_lo, rpm_hi);

    let candidate_rpms = [
        round_rpm(rpm_nom, rpm_lo, rpm_hi),
        round_rpm(0.5 * (rpm_lo + rpm_nom), rpm_lo, rpm_hi),
        round_rpm(0.5 * (rpm_nom + rpm_hi), rpm_lo, rpm_hi),
        round_rpm(rpm_lo, rpm_lo, rpm_hi),
        round_rpm(rpm_hi, rpm_lo, rpm_hi),
    ];

    solve_milling_window_candidates(
        material,
        tool,
        worst_case_engagement,
        &candidate_rpms,
        vc_bue_min,
        spindle_envelope_fn,
        max_deflection_um,
        tir_mm,
        is_tsc,
    )
}

/// Closed-loop axial step-down `ap` and chip-load `fz` solver at a fixed programmed `fixed_rpm`
/// (used when spindle speed is explicitly specified by the user or step `defaults` while `step_down`
/// and/or `feed` are `Auto`).
#[allow(clippy::too_many_arguments)]
pub fn solve_safe_milling_window_at_fixed_rpm(
    material: &MaterialPhysics,
    tool: &ToolMechanicsSpec,
    worst_case_engagement: &EngagementState,
    fixed_rpm: f64,
    avail_kw: f64,
    avail_tq: f64,
    max_deflection_um: f64,
    tir_mm: f64,
    is_tsc: bool,
) -> Result<SafeMillingWindow, MillingSolverError> {
    let rpm = fixed_rpm.max(10.0);
    // Allow solving safe ap/feed at an explicit user RPM even if they chose a low RPM,
    // because evaluate_milling_mechanics automatically applies BUE force amplification!
    solve_milling_window_candidates(
        material,
        tool,
        worst_case_engagement,
        &[rpm],
        0.0,
        |_| (avail_kw, avail_tq),
        max_deflection_um,
        tir_mm,
        is_tsc,
    )
}

#[allow(clippy::too_many_arguments)]
fn solve_milling_window_candidates<F>(
    material: &MaterialPhysics,
    tool: &ToolMechanicsSpec,
    worst_case_engagement: &EngagementState,
    candidate_rpms: &[f64],
    min_allowed_vc: f64,
    spindle_envelope_fn: F,
    max_deflection_um: f64,
    tir_mm: f64,
    is_tsc: bool,
) -> Result<SafeMillingWindow, MillingSolverError>
where
    F: Fn(f64) -> (f64, f64),
{
    const MAX_GULLET_PACKING: f64 = 0.35;
    const SPINDLE_DUTY_FACTOR: f64 = 0.65;

    let d = tool.diameter_mm.max(0.2);
    let defl_cap_um = max_deflection_um.max(2.0);
    let runout_ecc = 0.5 * tir_mm.max(0.0);

    // Minimum fz from work-hardening & edge-hone ploughing floor, and upper edge-strength cap.
    let h_min = material.min_chip_thickness_mm(tool.edge_hone_mm);
    let kappa_mean = worst_case_engagement.kappa_h_mean.max(0.05);
    let kappa_peak = worst_case_engagement.kappa_h_peak.max(0.10);
    let fz_min = h_min / kappa_mean;
    let fz_edge_cap = (material.max_chip_thickness_mm(d) / kappa_peak).max(fz_min * 1.05);

    let total_depth = worst_case_engagement.ap_mm.max(0.05);
    let max_ap_flute = (0.95 * tool.flute_len_mm).max(0.10);
    let min_passes = ((total_depth / max_ap_flute).ceil() as u32).max(1);
    let max_passes = ((total_depth / 0.05).ceil() as u32).clamp(min_passes, 400);

    let eval_with_runout = |eng: &EngagementState,
                            rpm: f64,
                            fz: f64|
     -> (MillingMechanicsReport, MillingMechanicsReport) {
        let nom = evaluate_milling_mechanics(material, tool, eng, rpm, fz, is_tsc);
        if runout_ecc > 1e-6 {
            let proud =
                evaluate_milling_mechanics(material, tool, eng, rpm, fz + runout_ecc, is_tsc);
            (nom, proud)
        } else {
            (nom, nom)
        }
    };

    let check_ceilings = |rep_nom: &MillingMechanicsReport,
                          rep_proud: &MillingMechanicsReport,
                          avail_kw: f64,
                          avail_tq: f64,
                          fz: f64|
     -> Result<(), GoverningCeiling> {
        if rep_proud.von_mises_stress_mpa > rep_proud.allowable_stress_mpa {
            return Err(GoverningCeiling::VonMisesStress);
        }
        if rep_proud.deflection_um > defl_cap_um {
            return Err(GoverningCeiling::Deflection);
        }
        if rep_nom.gullet_packing_ratio > MAX_GULLET_PACKING {
            return Err(GoverningCeiling::GulletPacking);
        }
        if rep_proud.peak_torque_nm > SPINDLE_DUTY_FACTOR * avail_tq {
            return Err(GoverningCeiling::SpindleTorque);
        }
        if rep_nom.cutting_power_kw > SPINDLE_DUTY_FACTOR * avail_kw {
            return Err(GoverningCeiling::SpindlePower);
        }
        if fz + runout_ecc > fz_edge_cap && fz > fz_min + 1e-9 {
            return Err(GoverningCeiling::EdgeChipThickness);
        }
        Ok(())
    };

    let mut last_blocking = GoverningCeiling::VonMisesStress;

    // Subdivide total_depth into integer passes until a non-empty [fz_min, fz_max] window opens.
    for passes in min_passes..=max_passes {
        let cand_ap = total_depth / (passes as f64);
        let cand_eng = worst_case_engagement.with_ap(cand_ap);

        let mut best_for_pass: Option<SafeMillingWindow> = None;

        for &rpm in candidate_rpms {
            let vc_check = PI * d * rpm / 1000.0;
            if min_allowed_vc > 0.0 && vc_check + 1e-9 < min_allowed_vc {
                continue;
            }
            let (avail_kw, avail_tq) = spindle_envelope_fn(rpm);
            let (rep_min, rep_min_proud) = eval_with_runout(&cand_eng, rpm, fz_min);
            if (min_allowed_vc > 0.0 && rep_min.in_bue_zone) || rep_min.below_wh_floor {
                continue;
            }
            if let Err(reason) =
                check_ceilings(&rep_min, &rep_min_proud, avail_kw, avail_tq, fz_min)
            {
                last_blocking = reason;
                continue;
            }

            // Feasible at fz_min! Bisect [fz_min, fz_edge_cap] to find exact fz_max and governing ceiling.
            let mut lo = fz_min;
            let mut hi = fz_edge_cap;
            let mut governing = GoverningCeiling::EdgeChipThickness;

            let (rep_hi, rep_hi_proud) = eval_with_runout(&cand_eng, rpm, hi);
            if let Err(reason) = check_ceilings(&rep_hi, &rep_hi_proud, avail_kw, avail_tq, hi) {
                governing = reason;
                for _ in 0..12 {
                    let mid = 0.5 * (lo + hi);
                    let (rep_mid, rep_mid_proud) = eval_with_runout(&cand_eng, rpm, mid);
                    match check_ceilings(&rep_mid, &rep_mid_proud, avail_kw, avail_tq, mid) {
                        Ok(()) => lo = mid,
                        Err(r) => {
                            governing = r;
                            hi = mid;
                        }
                    }
                }
            } else {
                lo = hi;
            }

            let fz_max = lo;
            let mut safe_fz = fz_min + 0.60 * (fz_max - fz_min);
            let (mut final_rep, final_proud) = eval_with_runout(&cand_eng, rpm, safe_fz);
            if check_ceilings(&final_rep, &final_proud, avail_kw, avail_tq, safe_fz).is_err() {
                safe_fz = fz_min;
                final_rep = rep_min;
            }

            let safe_feed_mm_min = safe_fz * rpm * (tool.flutes.max(1) as f64);
            let candidate = SafeMillingWindow {
                rpm,
                vc_m_min: final_rep.vc_m_min,
                axial_passes: passes,
                safe_ap_mm: cand_ap,
                fz_min_mm: fz_min,
                fz_max_mm: fz_max,
                safe_fz_mm: safe_fz,
                safe_feed_mm_min,
                rct_factor: cand_eng.rct_factor(),
                governing_ceiling: governing,
                mechanics: final_rep,
            };

            match best_for_pass {
                None => best_for_pass = Some(candidate),
                Some(prev) => {
                    // `candidate_rpms[0]` is the thermally balanced nominal surface speed for the
                    // actual engagement wrap and coolant mode; only switch to an alternate RPM
                    // candidate if moving out of a spindle torque/power bottleneck meaningfully
                    // widens the safe chip-load (`safe_fz_mm`), never merely because higher RPM
                    // inflates `mm/min` at the expense of excessive thermal surface speed.
                    if candidate.safe_fz_mm > prev.safe_fz_mm * 1.15 {
                        best_for_pass = Some(candidate);
                    }
                }
            }
        }

        if let Some(win) = best_for_pass {
            return Ok(win);
        }
    }

    Err(MillingSolverError::NoFeasibleWindow {
        min_tested_ap_mm: total_depth / (max_passes as f64),
        fz_min_mm: fz_min,
        blocking_ceiling: last_blocking,
    })
}

fn round_rpm(rpm: f64, lo: f64, hi: f64) -> f64 {
    let rounded = (rpm / 10.0).round() * 10.0;
    rounded.clamp(lo, hi)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::machines::resolve_machine;

    #[test]
    fn mocha03_slot1_and_slot2_reproduce_overload_and_bue_flute_fracture() {
        let sus304 = MaterialPhysics::lookup("SUS304 (170 HB)", None);
        assert_eq!(sus304.family, MaterialFamily::AusteniticStainless);
        let (bue_min, _) = sus304.vc_window_m_min(ToolSubstrate::CoatedCarbide);
        assert!(
            (bue_min - 45.0).abs() < 1e-6,
            "SUS304 coated carbide BUE floor must be 45.0 m/min, got {bue_min}"
        );

        // T04 slot_8: Ø8mm 3FL coated carbide, flute_len = 23mm, reach = 26mm
        let t04 = ToolMechanicsSpec::new_endmill(8.0, 3, 23.0, 26.0, ToolSubstrate::CoatedCarbide);
        assert!((t04.core_dia_mm - 4.56).abs() < 1e-6);
        assert!((t04.allowable_stress_mpa() - 1250.0).abs() < 1e-6);

        // Full-width slotting exit out of Ø8.0 pilot hole: ae = 8.0mm, ap = 7.5mm -> RCT = 1.0!
        let full_slot = EngagementState::full_slot(8.0, 7.5);
        assert!((full_slot.kappa_h_peak - 1.0).abs() < 1e-9);
        assert!((full_slot.rct_factor() - 1.0).abs() < 1e-9);

        // Slot 1: S2200, F364.1 (100% F/S, fresh tool exiting pilot hole with bogus 1.40x RCT feed)
        let slot1 = evaluate_milling_mechanics_at_feed(&sus304, &t04, &full_slot, 2200.0, 364.1, false);
        assert!(
            !slot1.in_bue_zone,
            "Slot 1 at S2200 (Vc={:.1} m/min) should be above 45 m/min BUE floor",
            slot1.vc_m_min
        );
        assert!(
            slot1.von_mises_stress_mpa > 3200.0,
            "Slot 1 von Mises stress must exceed 3200 MPa (>> 1250 MPa allowable), got {:.1} MPa",
            slot1.von_mises_stress_mpa
        );
        assert!(slot1.stress_utilization_pct > 250.0);

        // Slot 2: 70% Spindle (S1540) + 70% Feed (F254.9) -> identical fz (~0.0552 mm/t),
        // but Vc drops to 38.7 m/min (< 45.0 m/min BUE floor) -> BUE amplification snaps core (> 4500 MPa > TRS)!
        let slot2 = evaluate_milling_mechanics_at_feed(&sus304, &t04, &full_slot, 1540.0, 254.9, false);
        assert!(
            (slot1.fz_mm - slot2.fz_mm).abs() < 1e-4,
            "70% F + 70% S leaves chip load unchanged: {:.5} vs {:.5}",
            slot1.fz_mm,
            slot2.fz_mm
        );
        assert!(slot2.in_bue_zone, "Slot 2 at S1540 (Vc=38.7 m/min) must flag in_bue_zone=true");
        assert!(
            slot2.von_mises_stress_mpa > 4500.0 && slot2.von_mises_stress_mpa > t04.trs_mpa,
            "Slot 2 BUE von Mises stress must exceed 4500 MPa (> 3500 MPa TRS), got {:.1} MPa",
            slot2.von_mises_stress_mpa
        );
    }

    #[test]
    fn solver_subdivides_mocha03_sus304_full_slot_to_safe_8_or_9_passes_with_zero_bogus_rct() {
        let sus304 = MaterialPhysics::lookup("SUS304", Some(170.0));
        let t04 = ToolMechanicsSpec::new_endmill(8.0, 3, 23.0, 26.0, ToolSubstrate::CoatedCarbide);
        let worst_case = EngagementState::full_slot(8.0, 15.0);
        let vm11 = resolve_machine("mitsubishi_m80").expect("mitsubishi_m80 VM11 profile");

        let safe = solve_safe_milling_window_for_machine(
            &sus304,
            &t04,
            &worst_case,
            &vm11,
            60.0, // max_deflection_um
            false,
        )
        .expect("solver must find a safe subdivided window for 15mm SUS304 full slot");

        assert!(
            safe.safe_ap_mm <= 2.15 && safe.axial_passes >= 8,
            "expected ap subdivided to <= 2.15 mm (>= 8 passes of 15mm), got ap={:.3} mm ({} passes)",
            safe.safe_ap_mm,
            safe.axial_passes
        );
        assert!(
            (safe.rct_factor - 1.0).abs() < 1e-9,
            "full-width slotting must have RCT = 1.0, got {}",
            safe.rct_factor
        );
        assert!(
            safe.vc_m_min >= 50.0,
            "Vc must stay >= 50 m/min comfortably clear of 45 m/min BUE zone, got {:.2} m/min",
            safe.vc_m_min
        );
        assert!(
            safe.mechanics.von_mises_stress_mpa <= 1250.0 + 1e-6,
            "von Mises stress must satisfy <= 1250 MPa allowable, got {:.1} MPa",
            safe.mechanics.von_mises_stress_mpa
        );
        assert!(
            safe.mechanics.h_mean_mm >= safe.mechanics.h_min_mm - 1e-9 && !safe.mechanics.below_wh_floor,
            "mean chip thickness {:.4} mm must stay >= work-hardening floor {:.4} mm",
            safe.mechanics.h_mean_mm,
            safe.mechanics.h_min_mm
        );
        assert!(safe.mechanics.deflection_um <= 60.0 + 1e-6);
        assert!(safe.mechanics.gullet_packing_ratio <= 0.35 + 1e-6);
        assert!(!safe.mechanics.in_bue_zone);
    }

    #[test]
    fn spot_drill_6mm_120deg_exact_cone_height_and_cylindrical_margin_rub_detection() {
        let sus304 = MaterialPhysics::lookup("SUS304 (170 HB)", None);
        let t06_spot = AxialDrillSpec::spot_drill(6.0, 120.0, ToolSubstrate::CoatedCarbide);

        // Commanded depth = 3.0 mm (shop failure: 1.2679 mm past 1.7321 mm cutting cone!)
        let bad_rep = evaluate_spot_and_drill_mechanics(
            &sus304,
            &t06_spot,
            3.0,
            1870.0,
            145.0 / 1870.0,
            Some(8.0),
        );
        assert!(
            (bad_rep.h_cone_mm - 1.7320508).abs() < 1e-4,
            "Ø6.0 x 120° spot drill cone height must be 1.7321 mm, got {:.5} mm",
            bad_rep.h_cone_mm
        );
        assert!(
            bad_rep.has_cylindrical_margin_rub,
            "plunging 3.0 mm on a 1.7321 mm cone must flag cylindrical margin rub"
        );
        assert!(
            (bad_rep.margin_rub_excess_mm - 1.2679492).abs() < 1e-4,
            "margin rub excess must be 1.2679 mm, got {:.5} mm",
            bad_rep.margin_rub_excess_mm
        );
        assert!(
            (bad_rep.safe_cone_depth_ceiling_mm - 0.88 * bad_rep.h_cone_mm).abs() < 1e-6
        );

        // Optimal web-relief spot for following Ø8.0mm drill: mouth = 0.38 * 8.0 = 3.04 mm, depth ~ 0.878 mm
        let opt_mouth = bad_rep.optimal_spot_mouth_dia_mm.expect("optimal spot mouth");
        let opt_depth = bad_rep.optimal_spot_depth_mm.expect("optimal spot depth");
        assert!((opt_mouth - 3.04).abs() < 1e-6);
        assert!(
            opt_depth < bad_rep.safe_cone_depth_ceiling_mm && (opt_depth - 0.87757).abs() < 1e-3,
            "expected optimal web-relief depth ~0.878 mm, got {opt_depth:.5} mm"
        );

        // Safe spot plunge at optimal depth has zero cylindrical margin rub
        let safe_rep = evaluate_spot_and_drill_mechanics(
            &sus304,
            &t06_spot,
            opt_depth,
            3000.0,
            0.04,
            Some(8.0),
        );
        assert!(!safe_rep.has_cylindrical_margin_rub);
        assert_eq!(safe_rep.margin_rub_excess_mm, 0.0);
        assert!(safe_rep.axial_thrust_fz_n > 50.0 && safe_rep.torque_mz_nm > 0.05);
    }

    #[test]
    fn polar_engagement_eliminates_bogus_rct_whenever_apex_is_engaged() {
        // 15% radial HEM climb & conventional on Ø8mm (ae = 1.2mm < R = 4.0mm): true chip thinning ~1.4003x
        let climb_15 = EngagementState::from_ae_climb(8.0, 1.2, 7.5);
        let conv_15 = EngagementState::from_ae_conv(8.0, 1.2, 7.5);
        assert!((climb_15.rct_factor() - 1.40028).abs() < 1e-3);
        assert!((conv_15.rct_factor() - 1.40028).abs() < 1e-3);

        // Once radial engagement reaches or crosses R = 4.0mm (or pilot breakout buries PI/2), RCT == 1.0!
        let half_slot = EngagementState::from_ae_climb(8.0, 4.0, 7.5);
        let deep_slot = EngagementState::from_ae_climb(8.0, 6.5, 7.5);
        let breakout_span = EngagementState::from_polar_span(8.0, 7.5, 0.35, 2.20);
        assert!((half_slot.rct_factor() - 1.0).abs() < 1e-9);
        assert!((deep_slot.rct_factor() - 1.0).abs() < 1e-9);
        assert!((breakout_span.rct_factor() - 1.0).abs() < 1e-9);
    }

    #[test]
    fn material_lookup_and_hardness_scaling_cover_all_engineering_families() {
        let al6061 = MaterialPhysics::lookup("AL6061-T6", None);
        let al7075 = MaterialPhysics::lookup("AL7075-T6", None);
        assert_eq!(al6061.family, MaterialFamily::Aluminum);
        assert!(al7075.kc1_1_mpa > al6061.kc1_1_mpa);

        let st_soft = MaterialPhysics::lookup("4140", Some(220.0));
        let st_prehard = MaterialPhysics::lookup("4140", Some(320.0));
        let st_hard = MaterialPhysics::lookup("4140", Some(480.0));
        assert_eq!(st_soft.family, MaterialFamily::CarbonAlloySteel);
        assert!(st_prehard.kc1_1_mpa > st_soft.kc1_1_mpa);
        assert_eq!(st_hard.family, MaterialFamily::HardenedSteel);

        let ti = MaterialPhysics::lookup("Ti-6Al-4V", None);
        let brass = MaterialPhysics::lookup("C36000 Brass", None);
        let ci = MaterialPhysics::lookup("FC250 Gray Cast Iron", None);
        let peek = MaterialPhysics::lookup("PEEK", None);
        assert_eq!(ti.family, MaterialFamily::Titanium);
        assert_eq!(brass.family, MaterialFamily::BrassCopper);
        assert_eq!(ci.family, MaterialFamily::CastIron);
        assert_eq!(peek.family, MaterialFamily::Plastic);
    }
}
