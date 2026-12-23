//! ClearNC Formal G-Code Safety Certification Engine (`lean4_kernel` + 1:1 `wasm_safety_gate`).
//!
//! Provides a unified JSON `CertificationReport` shared by:
//! - `clearnc certify` CLI (`src/main.rs`)
//! - `POST /api/certify` HTTP endpoint (`src/serve.rs`)
//! - `clearnc_certify` WebAssembly export (`src/wasm.rs`)
//!
//! On native targets, prefers the real Lean 4 `clearnc-certify` binary (`engine: "lean4_kernel"`).
//! On `wasm32-unknown-unknown` (or native hosts where the Lean 4 binary has not been built),
//! executes a faithful 1:1 exact-integer (micron / millidegree) Rust implementation of the
//! Lean 4 `SafetyGate`, `SafetyGateMill5`, and `SafetyGateMillTurn` semantics with honest
//! engine attribution (`engine: "wasm_safety_gate"`).

use std::collections::{BTreeMap, HashMap};
#[cfg(not(target_arch = "wasm32"))]
use std::io::Write;
#[cfg(not(target_arch = "wasm32"))]
use std::path::{Path, PathBuf};
#[cfg(not(target_arch = "wasm32"))]
use std::process::{Command, Stdio};

use serde::{Deserialize, Serialize};

use crate::expander::{EvalVal, ExpandedProgram, ExpandedSetup};
use crate::machines::{resolve_machine_with_custom, ControllerDialect, MachineProfile};
use crate::motion::{
    tooling_map_from_pockets, CompileOptions, LathePostOptions, Mill3PostOptions, ToolingMap,
};
use crate::{
    compile_program_with_config_and_pickup, validate_source_for_controller, CompiledGcode,
};

pub const ENGINE_LEAN4: &str = "lean4_kernel";
pub const ENGINE_WASM: &str = "wasm_safety_gate";
pub const ENGINE_LABEL_LEAN4: &str = "Lean 4 Proof Kernel (clearnc-certify)";
pub const ENGINE_LABEL_WASM: &str = "ClearNC Safety Gate (WASM 1:1 Lean 4 Semantics)";

#[derive(Debug, Clone, Deserialize)]
#[serde(untagged)]
pub enum GcodeOverride {
    Single(String),
    Setups(BTreeMap<String, String>),
}

#[derive(Debug, Clone, Deserialize)]
pub struct CertifyRequest {
    pub source: String,
    #[serde(default)]
    pub controller: Option<String>,
    #[serde(default)]
    pub tooling_map: Option<HashMap<String, usize>>,
    #[serde(default)]
    pub tool_offsets: Option<ToolingMap>,
    #[serde(default)]
    pub program_number: Option<u32>,
    #[serde(default)]
    pub optimize_tool_changes: Option<bool>,
    #[serde(default)]
    pub resolution: Option<String>,
    #[serde(default)]
    pub mill3_post: Option<Mill3PostOptions>,
    #[serde(default)]
    pub lathe_post: Option<LathePostOptions>,
    #[serde(default)]
    pub has_probe: Option<bool>,
    #[serde(default)]
    pub pickup_mode: Option<String>,
    #[serde(default)]
    pub gcode_override: Option<GcodeOverride>,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
pub struct VerifiedInvariant {
    pub theorem: String,
    pub module: String,
    pub summary: String,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
pub struct ContextLine {
    pub line: usize,
    pub text: String,
    pub is_error: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
pub struct CertificationFailure {
    pub setup: String,
    pub line: usize,
    pub code: String,
    pub message: String,
    pub gcode_line: String,
    pub context: Vec<ContextLine>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CertificationReport {
    pub ok: bool,
    pub status: String,
    pub engine: String,
    pub engine_label: String,
    pub clearnc_version: String,
    pub program_name: Option<String>,
    pub flavor: String,
    pub controller: String,
    pub sections_checked: usize,
    pub blocks_checked: usize,
    pub envelope_summary: String,
    pub invariants_verified: Vec<VerifiedInvariant>,
    pub failures: Vec<CertificationFailure>,
    pub cli_repro_cmd: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tool_setup_certified: Option<bool>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
}

#[derive(Debug, Clone, Default)]
pub struct CertifyExecOptions {
    pub explicit_certifier_bin: Option<String>,
    pub force_wasm_engine: bool,
    pub require_lean4_binary: bool,
}

/* ===== SAFETY ENVELOPE STRUCTURES (EXACT MICRONS / MILLIDEGREES) ===== */

#[derive(Debug, Clone)]
pub struct KeepOutBoxUm {
    pub name: String,
    pub x_min: i64,
    pub x_max: i64,
    pub y_min: i64,
    pub y_max: i64,
    pub z_min: i64,
    pub z_max: i64,
}

fn axis_slab_int(p0: i64, p1: i64, b_min: i64, b_max: i64) -> Option<(i128, i128, i128)> {
    if p1 == p0 {
        if b_min <= p0 && p0 <= b_max {
            Some((0, 1, 1))
        } else {
            None
        }
    } else if p1 > p0 {
        let d = (p1 as i128) - (p0 as i128);
        let lo = 0i128.max((b_min as i128) - (p0 as i128));
        let hi = d.min((b_max as i128) - (p0 as i128));
        if lo <= hi { Some((lo, hi, d)) } else { None }
    } else {
        let d = (p0 as i128) - (p1 as i128);
        let lo = 0i128.max((p0 as i128) - (b_max as i128));
        let hi = d.min((p0 as i128) - (b_min as i128));
        if lo <= hi { Some((lo, hi, d)) } else { None }
    }
}

const ARC_CONSISTENCY_TOL_UM: i64 = 50;

fn degenerate_arc_int(x0: i64, y0: i64, x1: i64, y1: i64, i_off: i64, j_off: i64) -> bool {
    let dx = (x1 as i128) - (x0 as i128);
    let dy = (y1 as i128) - (y0 as i128);
    let chord_sq = dx * dx + dy * dy;
    let r_sq = (i_off as i128) * (i_off as i128) + (j_off as i128) * (j_off as i128);
    0 < chord_sq && chord_sq <= 400 && 10_000 <= r_sq
}

fn has_prior_drilled_hole(holes: &[(i64, i64, i64)], tx: i64, ty: i64, tz: i64) -> bool {
    holes.iter().any(|&(hx, hy, hz)| {
        (hx - tx).abs() <= 500
            && (hy - ty).abs() <= 500
            && (!(hz < 0 && tz < 0) || hz <= tz + 500)
    })
}

fn has_prior_mill5_hole(
    holes: &[(i64, i64, i64, i64, i64, i64)],
    tx: i64,
    ty: i64,
    tz: i64,
    pa: i64,
    pb: i64,
    pc: i64,
) -> bool {
    holes.iter().any(|&(hx, hy, hz, hpa, hpb, hpc)| {
        (hx - tx).abs() <= 500
            && (hy - ty).abs() <= 500
            && (!(hz < 0 && tz < 0) || hz <= tz + 500)
            && hpa == pa
            && hpb == pb
            && hpc == pc
    })
}

fn clamp_i128(v: i128, lo: i128, hi: i128) -> i128 {
    if v < lo {
        lo
    } else if v > hi {
        hi
    } else {
        v
    }
}

fn arc_consistent_int(
    x0: i64,
    y0: i64,
    x1: i64,
    y1: i64,
    i_off: i64,
    j_off: i64,
    tol: i64,
) -> bool {
    let i_off = i_off as i128;
    let j_off = j_off as i128;
    let r_start_sq = i_off * i_off + j_off * j_off;
    let dx_end = (x1 as i128) - ((x0 as i128) + i_off);
    let dy_end = (y1 as i128) - ((y0 as i128) + j_off);
    let r_end_sq = dx_end * dx_end + dy_end * dy_end;
    let diff = if r_start_sq >= r_end_sq {
        r_start_sq - r_end_sq
    } else {
        r_end_sq - r_start_sq
    };
    let min_sq = r_start_sq.min(r_end_sq);
    let tol_sq = (tol as i128) * (tol as i128);
    if r_start_sq <= 0 {
        return false;
    }
    if diff <= tol_sq {
        return true;
    }
    let delta = diff - tol_sq;
    match (delta.checked_mul(delta), (4 * tol_sq).checked_mul(min_sq)) {
        (Some(lhs), Some(rhs)) => lhs <= rhs,
        _ => false,
    }
}

impl KeepOutBoxUm {
    #[allow(dead_code)]
    fn contains(&self, x: i64, y: i64, z: i64) -> bool {
        self.x_min <= x
            && x <= self.x_max
            && self.y_min <= y
            && y <= self.y_max
            && self.z_min <= z
            && z <= self.z_max
    }

    fn closest_xy_dist_sq(&self, tx: i64, ty: i64) -> i128 {
        let tx = tx as i128;
        let ty = ty as i128;
        let px = clamp_i128(tx, self.x_min as i128, self.x_max as i128);
        let py = clamp_i128(ty, self.y_min as i128, self.y_max as i128);
        (px - tx) * (px - tx) + (py - ty) * (py - ty)
    }

    fn segment_intersects(&self, x0: i64, y0: i64, z0: i64, x1: i64, y1: i64, z1: i64) -> bool {
        match (
            axis_slab_int(x0, x1, self.x_min, self.x_max),
            axis_slab_int(y0, y1, self.y_min, self.y_max),
            axis_slab_int(z0, z1, self.z_min, self.z_max),
        ) {
            (Some((ax0, ax1, ad)), Some((by0, by1, bd)), Some((cz0, cz1, cd))) => {
                ax0 * bd <= by1 * ad
                    && by0 * ad <= ax1 * bd
                    && ax0 * cd <= cz1 * ad
                    && cz0 * ad <= ax1 * cd
                    && by0 * cd <= cz1 * bd
                    && cz0 * bd <= by1 * cd
            }
            _ => false,
        }
    }

    fn arc_intersects(
        &self,
        x0: i64,
        y0: i64,
        z0: i64,
        _x1: i64,
        _y1: i64,
        z1: i64,
        i_off: i64,
        j_off: i64,
    ) -> bool {
        if !(self.x_min <= self.x_max && self.y_min <= self.y_max && self.z_min <= self.z_max) {
            return false;
        }
        let z_lo = z0.min(z1);
        let z_hi = z0.max(z1);
        if z_hi < self.z_min || self.z_max < z_lo {
            return false;
        }
        let cx = (x0 as i128) + (i_off as i128);
        let cy = (y0 as i128) + (j_off as i128);
        let r_sq = (i_off as i128) * (i_off as i128) + (j_off as i128) * (j_off as i128);
        let px = clamp_i128(cx, self.x_min as i128, self.x_max as i128);
        let py = clamp_i128(cy, self.y_min as i128, self.y_max as i128);
        let closest_dist_sq = (px - cx) * (px - cx) + (py - cy) * (py - cy);
        let dx_min = (self.x_min as i128) - cx;
        let dx_max = (self.x_max as i128) - cx;
        let dy_min = (self.y_min as i128) - cy;
        let dy_max = (self.y_max as i128) - cy;
        let far_dist_sq =
            (dx_min * dx_min).max(dx_max * dx_max) + (dy_min * dy_min).max(dy_max * dy_max);
        closest_dist_sq <= r_sq && r_sq <= far_dist_sq
    }

    fn holder_intersects(
        &self,
        tx: i64,
        ty: i64,
        tip_z: i64,
        holder_rad: i64,
        flute_len: i64,
    ) -> bool {
        if !(self.x_min <= self.x_max && self.y_min <= self.y_max && self.z_min <= self.z_max) {
            return false;
        }
        (tip_z as i128) + (flute_len as i128) <= (self.z_max as i128)
            && self.closest_xy_dist_sq(tx, ty) <= (holder_rad as i128) * (holder_rad as i128)
    }

    #[cfg(not(target_arch = "wasm32"))]
    fn to_cli_spec(&self) -> String {
        format!(
            "{}:{:.3},{:.3},{:.3},{:.3},{:.3},{:.3}",
            self.name,
            self.x_min as f64 / 1000.0,
            self.x_max as f64 / 1000.0,
            self.y_min as f64 / 1000.0,
            self.y_max as f64 / 1000.0,
            self.z_min as f64 / 1000.0,
            self.z_max as f64 / 1000.0,
        )
    }
}

#[derive(Debug, Clone)]
struct AxisBoundsUm {
    x_min: i64,
    x_max: i64,
    y_min: i64,
    y_max: i64,
    z_min: i64,
    z_max: i64,
}

impl AxisBoundsUm {
    fn contains(&self, x: i64, y: i64, z: i64) -> bool {
        self.x_min <= x
            && x <= self.x_max
            && self.y_min <= y
            && y <= self.y_max
            && self.z_min <= z
            && z <= self.z_max
    }
}

#[derive(Debug, Clone)]
struct RotaryBoundsMdeg {
    a_min: i64,
    a_max: i64,
    b_min: i64,
    b_max: i64,
    c_min: i64,
    c_max: i64,
}

impl RotaryBoundsMdeg {
    fn contains(&self, a: i64, b: i64, c: i64) -> bool {
        self.a_min <= a
            && a <= self.a_max
            && self.b_min <= b
            && b <= self.b_max
            && self.c_min <= c
            && c <= self.c_max
    }
}

#[derive(Debug, Clone)]
struct LatheEnvelope {
    bounds: AxisBoundsUm,
    chuck_jaw_z_um: i64,
    stock_od_um: i64,
    stock_front_z_um: i64,
    safe_x_um: i64,
    safe_z_um: i64,
    max_rpm: i64,
    keep_outs: Vec<KeepOutBoxUm>,
}

impl LatheEnvelope {
    #[cfg(not(target_arch = "wasm32"))]
    fn to_cli_args(&self) -> Vec<String> {
        let mut args = vec![
            "--stock-dia".into(),
            fmt_um_mm(self.stock_od_um),
            "--chuck-z".into(),
            fmt_um_mm(self.chuck_jaw_z_um),
            "--safe-x".into(),
            fmt_um_mm(self.safe_x_um),
            "--safe-z".into(),
            fmt_um_mm(self.safe_z_um),
            "--max-rpm".into(),
            self.max_rpm.to_string(),
        ];
        for ko in &self.keep_outs {
            args.push("--keep-out".into());
            args.push(ko.to_cli_spec());
        }
        args
    }

    fn summary(&self) -> String {
        format!(
            "chuck_z={}mm, stock_od={}mm, safe_x={}mm, safe_z={}mm, max_rpm={}, keep_outs={}",
            fmt_um_mm(self.chuck_jaw_z_um),
            fmt_um_mm(self.stock_od_um),
            fmt_um_mm(self.safe_x_um),
            fmt_um_mm(self.safe_z_um),
            self.max_rpm,
            self.keep_outs.len()
        )
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Mill3DialectKind {
    IsoGeneric,
    FanucIso,
    HaasNgc,
    Siemens840d,
    OkumaOsp,
}

impl Mill3DialectKind {
    fn cli_str(self) -> &'static str {
        match self {
            Self::IsoGeneric => "iso",
            Self::FanucIso => "fanuc",
            Self::HaasNgc => "haas",
            Self::Siemens840d => "siemens",
            Self::OkumaOsp => "okuma",
        }
    }
}

#[derive(Debug, Clone)]
struct CertStageSurface {
    surface: crate::workholding_stages::StageInitialSurface,
    stage_initial_z_um: Vec<i64>,
    datum_shift_x_mm: f64,
    datum_shift_y_mm: f64,
}

impl CertStageSurface {
    fn unshift_mm(&self, x_um: i64, y_um: i64) -> (f64, f64) {
        (
            (x_um as f64) / 1000.0 - self.datum_shift_x_mm,
            (y_um as f64) / 1000.0 - self.datum_shift_y_mm,
        )
    }

    fn is_open_air(&self, x_um: i64, y_um: i64) -> bool {
        let (ux, uy) = self.unshift_mm(x_um, y_um);
        self.surface.is_open_air_xy(ux, uy)
    }

    fn nearest_stage_index(&self, x_um: i64, y_um: i64) -> usize {
        let (ux, uy) = self.unshift_mm(x_um, y_um);
        let cx = ux.clamp(-self.surface.stock_half_x, self.surface.stock_half_x);
        let cy = uy.clamp(-self.surface.stock_half_y, self.surface.stock_half_y);
        self.surface.stage_index_at(cx, cy).unwrap_or(0)
    }
}

#[derive(Debug, Clone)]
struct Mill3Envelope {
    dialect: Mill3DialectKind,
    bounds: AxisBoundsUm,
    retract_z_um: i64,
    clearance_z_um: i64,
    base_clearance_z_um: i64,
    plunge_margin_z_um: i64,
    vise_z_um: i64,
    keep_outs: Vec<KeepOutBoxUm>,
    stage_keep_outs: Vec<Vec<KeepOutBoxUm>>,
    stage_surface: Option<CertStageSurface>,
    holder_rad_um: i64,
    flute_len_um: i64,
}

impl Mill3Envelope {
    #[cfg(not(target_arch = "wasm32"))]
    fn to_cli_args(&self) -> Vec<String> {
        let mut args = vec![
            "--retract-z".into(),
            fmt_um_mm(self.retract_z_um),
            "--clearance-z".into(),
            fmt_um_mm(self.clearance_z_um),
            "--vise-z".into(),
            fmt_um_mm(self.vise_z_um),
        ];
        if self.dialect != Mill3DialectKind::IsoGeneric {
            args.push("--dialect".into());
            args.push(self.dialect.cli_str().into());
        }
        if self.holder_rad_um > 0 {
            args.push("--holder-dia".into());
            args.push(fmt_um_mm(self.holder_rad_um * 2));
        }
        if self.flute_len_um > 0 {
            args.push("--flute-len".into());
            args.push(fmt_um_mm(self.flute_len_um));
        }
        if !self.stage_keep_outs.is_empty() {
            args.push("--stage-count".into());
            args.push(self.stage_keep_outs.len().to_string());
            for (stage_idx, boxes) in self.stage_keep_outs.iter().enumerate() {
                for ko in boxes {
                    args.push("--stage-keep-out".into());
                    args.push(format!("{stage_idx}:{}", ko.to_cli_spec()));
                }
            }
            if self.base_clearance_z_um < self.clearance_z_um {
                args.push("--base-clearance-z".into());
                args.push(fmt_um_mm(self.base_clearance_z_um));
            }
        } else {
            for ko in &self.keep_outs {
                args.push("--keep-out".into());
                args.push(ko.to_cli_spec());
            }
        }
        args
    }

    fn summary(&self) -> String {
        let holder_str = if self.holder_rad_um > 0 && self.flute_len_um > 0 {
            format!(
                ", holder_dia={}mm, flute_len={}mm",
                fmt_um_mm(self.holder_rad_um * 2),
                fmt_um_mm(self.flute_len_um)
            )
        } else {
            String::new()
        };
        let stage_str = if self.stage_keep_outs.len() > 1 {
            format!(", stages={}", self.stage_keep_outs.len())
        } else {
            String::new()
        };
        format!(
            "dialect={}, retract_z={}mm, clearance_z={}mm, vise_z={}mm, keep_outs={}{}{}",
            self.dialect.cli_str(),
            fmt_um_mm(self.retract_z_um),
            fmt_um_mm(self.clearance_z_um),
            fmt_um_mm(self.vise_z_um),
            self.keep_outs.len(),
            stage_str,
            holder_str
        )
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Mill5DialectKind {
    FanucIso,
    HaasNgc,
    Siemens840d,
    OkumaOsp,
}

impl Mill5DialectKind {
    fn cli_str(self) -> &'static str {
        match self {
            Self::FanucIso => "fanuc",
            Self::HaasNgc => "haas",
            Self::Siemens840d => "siemens",
            Self::OkumaOsp => "okuma",
        }
    }

    fn to_mill3_dialect(self) -> Mill3DialectKind {
        match self {
            Self::FanucIso => Mill3DialectKind::FanucIso,
            Self::HaasNgc => Mill3DialectKind::HaasNgc,
            Self::Siemens840d => Mill3DialectKind::Siemens840d,
            Self::OkumaOsp => Mill3DialectKind::OkumaOsp,
        }
    }
}

#[derive(Debug, Clone)]
struct Mill5Envelope {
    dialect: Mill5DialectKind,
    bounds: AxisBoundsUm,
    rot_bounds: RotaryBoundsMdeg,
    retract_z_um: i64,
    clearance_z_um: i64,
    safe_rotary_z_um: i64,
    plunge_margin_z_um: i64,
    vise_floor_z_um: i64,
    keep_outs: Vec<KeepOutBoxUm>,
    max_simul_rotary_step_mdeg: i64,
    singularity_pole_band_mdeg: i64,
    max_pole_c_step_mdeg: i64,
    clearance_sphere_rad_um: i64,
    holder_rad_um: i64,
    flute_len_um: i64,
    allow_a: bool,
    allow_b: bool,
    allow_c: bool,
}

impl Mill5Envelope {
    #[cfg(not(target_arch = "wasm32"))]
    fn to_cli_args(&self) -> Vec<String> {
        let mut args = vec![
            "--dialect".into(),
            self.dialect.cli_str().into(),
            "--retract-z".into(),
            fmt_um_mm(self.retract_z_um),
            "--clearance-z".into(),
            fmt_um_mm(self.clearance_z_um),
            "--safe-rotary-z".into(),
            fmt_um_mm(self.safe_rotary_z_um),
            "--vise-z".into(),
            fmt_um_mm(self.vise_floor_z_um),
            "--a-min".into(),
            fmt_um_mm(self.rot_bounds.a_min),
            "--a-max".into(),
            fmt_um_mm(self.rot_bounds.a_max),
            "--b-min".into(),
            fmt_um_mm(self.rot_bounds.b_min),
            "--b-max".into(),
            fmt_um_mm(self.rot_bounds.b_max),
            "--c-min".into(),
            fmt_um_mm(self.rot_bounds.c_min),
            "--c-max".into(),
            fmt_um_mm(self.rot_bounds.c_max),
            "--max-rotary-step".into(),
            fmt_um_mm(self.max_simul_rotary_step_mdeg),
            "--pole-band".into(),
            fmt_um_mm(self.singularity_pole_band_mdeg),
            "--max-pole-c-step".into(),
            fmt_um_mm(self.max_pole_c_step_mdeg),
        ];
        if !self.allow_a {
            args.push("--forbid-a".into());
        }
        if !self.allow_b {
            args.push("--forbid-b".into());
        }
        if !self.allow_c {
            args.push("--forbid-c".into());
        }
        if self.clearance_sphere_rad_um > 0 {
            args.push("--clearance-sphere".into());
            args.push(fmt_um_mm(self.clearance_sphere_rad_um));
        }
        if self.holder_rad_um > 0 {
            args.push("--holder-dia".into());
            args.push(fmt_um_mm(self.holder_rad_um * 2));
        }
        if self.flute_len_um > 0 {
            args.push("--flute-len".into());
            args.push(fmt_um_mm(self.flute_len_um));
        }
        for ko in &self.keep_outs {
            args.push("--keep-out".into());
            args.push(ko.to_cli_spec());
        }
        args
    }

    fn summary(&self) -> String {
        let sphere_str = if self.clearance_sphere_rad_um > 0 {
            format!(", clearance_sphere={}mm", fmt_um_mm(self.clearance_sphere_rad_um))
        } else {
            String::new()
        };
        format!(
            "dialect={}, retract_z={}mm, clearance_z={}mm, safe_rotary_z={}mm, A=[{}..{}]deg, B=[{}..{}]deg, C=[{}..{}]deg{}",
            self.dialect.cli_str(),
            fmt_um_mm(self.retract_z_um),
            fmt_um_mm(self.clearance_z_um),
            fmt_um_mm(self.safe_rotary_z_um),
            fmt_um_mm(self.rot_bounds.a_min),
            fmt_um_mm(self.rot_bounds.a_max),
            fmt_um_mm(self.rot_bounds.b_min),
            fmt_um_mm(self.rot_bounds.b_max),
            fmt_um_mm(self.rot_bounds.c_min),
            fmt_um_mm(self.rot_bounds.c_max),
            sphere_str,
        )
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum MillTurnDialectKind {
    MazakIntegrex,
    OkumaMultus,
}

impl MillTurnDialectKind {
    fn cli_str(self) -> &'static str {
        match self {
            Self::MazakIntegrex => "mazak",
            Self::OkumaMultus => "okuma",
        }
    }
}

#[derive(Debug, Clone)]
struct MillTurnEnvelope {
    dialect: MillTurnDialectKind,
    bounds: AxisBoundsUm,
    rot_bounds: RotaryBoundsMdeg,
    main_chuck_z_um: i64,
    sub_chuck_z_um: i64,
    stock_od_um: i64,
    stock_front_z_um: i64,
    safe_x_um: i64,
    safe_z_um: i64,
    sub_safe_z_um: i64,
    max_rpm: i64,
    keep_outs: Vec<KeepOutBoxUm>,
}

impl MillTurnEnvelope {
    #[cfg(not(target_arch = "wasm32"))]
    fn to_cli_args(&self) -> Vec<String> {
        let mut args = vec![
            "--dialect".into(),
            self.dialect.cli_str().into(),
            "--stock-dia".into(),
            fmt_um_mm(self.stock_od_um),
            "--chuck-z".into(),
            fmt_um_mm(self.main_chuck_z_um),
            "--sub-chuck-z".into(),
            fmt_um_mm(self.sub_chuck_z_um),
            "--safe-x".into(),
            fmt_um_mm(self.safe_x_um),
            "--safe-z".into(),
            fmt_um_mm(self.safe_z_um),
            "--sub-safe-z".into(),
            fmt_um_mm(self.sub_safe_z_um),
            "--max-rpm".into(),
            self.max_rpm.to_string(),
            "--b-min".into(),
            fmt_um_mm(self.rot_bounds.b_min),
            "--b-max".into(),
            fmt_um_mm(self.rot_bounds.b_max),
            "--c-min".into(),
            fmt_um_mm(self.rot_bounds.c_min),
            "--c-max".into(),
            fmt_um_mm(self.rot_bounds.c_max),
        ];
        for ko in &self.keep_outs {
            args.push("--keep-out".into());
            args.push(ko.to_cli_spec());
        }
        args
    }

    fn summary(&self) -> String {
        format!(
            "dialect={}, main_chuck_z={}mm, sub_chuck_z={}mm, stock_od={}mm, max_rpm={}, B=[{}..{}]deg",
            self.dialect.cli_str(),
            fmt_um_mm(self.main_chuck_z_um),
            fmt_um_mm(self.sub_chuck_z_um),
            fmt_um_mm(self.stock_od_um),
            self.max_rpm,
            fmt_um_mm(self.rot_bounds.b_min),
            fmt_um_mm(self.rot_bounds.b_max),
        )
    }
}

/* ===== HELPER FUNCTIONS FOR ENVELOPE EXTRACTION ===== */

fn mm_to_um(v: f64) -> i64 {
    (v * 1000.0).round() as i64
}

fn fmt_um_mm(um: i64) -> String {
    format!("{:.3}", um as f64 / 1000.0)
}

fn eval_qty_mm(val: Option<&EvalVal>) -> Option<f64> {
    val.and_then(|v| v.as_qty().map(|q| q.value))
}

fn eval_machine_rot_range(exp: &ExpandedProgram, key: &str, default: (f64, f64)) -> (f64, f64) {
    match exp.machine.get(key) {
        Some(EvalVal::Range(lo, hi)) => (
            eval_qty_mm(Some(lo.as_ref())).unwrap_or(default.0),
            eval_qty_mm(Some(hi.as_ref())).unwrap_or(default.1),
        ),
        Some(EvalVal::Tuple(t)) if t.len() >= 2 => (
            eval_qty_mm(t.first()).unwrap_or(default.0),
            eval_qty_mm(t.get(1)).unwrap_or(default.1),
        ),
        _ => default,
    }
}

fn extract_keep_outs(setup: &ExpandedSetup) -> Vec<KeepOutBoxUm> {
    let mut out = Vec::new();
    let Some(EvalVal::List(items)) = setup.workholding.get("keep_out") else {
        return out;
    };
    for (idx, it) in items.iter().enumerate() {
        if let EvalVal::Call { name, kwargs, .. } = it {
            if name != "clamp" && name != "polygon_clamp" {
                continue;
            }
            let cname = kwargs
                .get("name")
                .and_then(EvalVal::as_str)
                .unwrap_or("clamp")
                .to_string();
            let center = match kwargs.get("center") {
                Some(EvalVal::Tuple(t)) if t.len() >= 2 => {
                    match (eval_qty_mm(t.first()), eval_qty_mm(t.get(1))) {
                        (Some(cx), Some(cy)) => Some((cx, cy)),
                        _ => None,
                    }
                }
                _ => None,
            };
            let size = match kwargs.get("size") {
                Some(EvalVal::Tuple(t)) if t.len() >= 2 => {
                    match (eval_qty_mm(t.first()), eval_qty_mm(t.get(1))) {
                        (Some(sx), Some(sy)) => Some((sx, sy)),
                        _ => None,
                    }
                }
                _ => None,
            };
            let z_top = eval_qty_mm(kwargs.get("z_top")).unwrap_or(16.0);
            if let (Some((cx, cy)), Some((sx, sy))) = (center, size) {
                out.push(KeepOutBoxUm {
                    name: cname.clone(),
                    x_min: mm_to_um(cx - sx * 0.5),
                    x_max: mm_to_um(cx + sx * 0.5),
                    y_min: mm_to_um(cy - sy * 0.5),
                    y_max: mm_to_um(cy + sy * 0.5),
                    z_min: 0,
                    z_max: mm_to_um(z_top),
                });
            }
            if let Some(sc) = crate::workholding_stages::parse_clamp_eval(it, idx) {
                if let Some(([sx0, sx1], [sy0, sy1], sz_top)) = sc.stud_keepout_box() {
                    out.push(KeepOutBoxUm {
                        name: format!("{cname}_stud"),
                        x_min: mm_to_um(sx0),
                        x_max: mm_to_um(sx1),
                        y_min: mm_to_um(sy0),
                        y_max: mm_to_um(sy1),
                        z_min: 0,
                        z_max: mm_to_um(sz_top),
                    });
                }
            }
        }
    }
    out
}

fn build_lathe_envelope(exp: &ExpandedProgram, machine: Option<&MachineProfile>) -> LatheEnvelope {
    let stock_dia = crate::turning_geom::resolve_turning_stock(&exp.stock, 45.0).envelope_dia_mm;
    let mut chuck_z = -95.0;
    let mut safe_x = 100.0;
    let mut safe_z = 20.0;
    let mut keep_outs = Vec::new();
    if let Some(setup) = exp.setups.first() {
        if let Some(jfz) = eval_qty_mm(setup.workholding.get("jaw_face_z")) {
            chuck_z = jfz;
        }
        if let Some(EvalVal::Tuple(t)) = setup.safety.get("safe_index") {
            if let Some(sx) = eval_qty_mm(t.first()) {
                safe_x = (stock_dia + 20.0).min(sx);
            }
            if let Some(sz) = eval_qty_mm(t.get(1)) {
                safe_z = sz;
            }
        }
        keep_outs = extract_keep_outs(setup);
    }
    let max_rpm = machine.map(|m| m.kinematics.max_spindle_rpm as i64).unwrap_or(4000);
    LatheEnvelope {
        bounds: AxisBoundsUm {
            x_min: -50_000,
            x_max: 500_000,
            y_min: -100_000,
            y_max: 100_000,
            z_min: -1_000_000,
            z_max: 500_000,
        },
        chuck_jaw_z_um: mm_to_um(chuck_z),
        stock_od_um: mm_to_um(stock_dia),
        stock_front_z_um: 0,
        safe_x_um: mm_to_um(safe_x),
        safe_z_um: mm_to_um(safe_z),
        max_rpm,
        keep_outs,
    }
}

fn build_mill3_envelope(
    exp: &ExpandedProgram,
    setup_opt: Option<&ExpandedSetup>,
    machine: Option<&MachineProfile>,
) -> Mill3Envelope {
    let dialect = match machine.map(|m| m.dialect) {
        Some(ControllerDialect::HaasNgc) => Mill3DialectKind::HaasNgc,
        Some(ControllerDialect::Siemens840d) => Mill3DialectKind::Siemens840d,
        Some(ControllerDialect::OkumaOsp) => Mill3DialectKind::OkumaOsp,
        Some(
            ControllerDialect::FanucIso
            | ControllerDialect::MitsubishiM80
            | ControllerDialect::MazakEia
            | ControllerDialect::BrotherSpeedio
            | ControllerDialect::SyntecMill
            | ControllerDialect::SyntecTurn,
        ) => Mill3DialectKind::FanucIso,
        None => Mill3DialectKind::IsoGeneric,
    };
    let mut retract_z = 35.0;
    let mut clearance_z = 2.0;
    let mut base_clearance_z = 2.0;
    let mut vise_z: f64 = -50.0;
    let mut keep_outs = Vec::new();
    let mut stage_keep_outs = Vec::new();
    let mut stage_surface: Option<CertStageSurface> = None;
    if let Some(setup) = setup_opt {
        if let Some(rz) = eval_qty_mm(setup.safety.get("retract_z")) {
            retract_z = rz;
        }
        if let Some(cz) = eval_qty_mm(setup.safety.get("clearance_z")) {
            clearance_z = cz;
            base_clearance_z = cz;
        }
        let local_stock_z = crate::motion::setup_stock_dims(exp, setup, None).map(|(_, _, lz)| lz);
        let declared_vise_floor = eval_qty_mm(setup.workholding.get("parallels_top_z"))
            .or_else(|| local_stock_z.map(|lz| -lz))
            .or_else(|| eval_qty_mm(setup.workholding.get("jaw_top_z")));
        if let Some(vf) = declared_vise_floor {
            vise_z = vise_z.min(vf);
        }
        let datum_frame = crate::datum_frame::resolve_mill3_xy_datum(exp, setup);
        let shift_x_um = mm_to_um(datum_frame.shift_x);
        let shift_y_um = mm_to_um(datum_frame.shift_y);
        if let Some(cfg) = crate::workholding_stages::extract_stage_config(&setup.workholding) {
            let dsl_only = setup.workholding.get("only_stage").and_then(|v| {
                v.as_str()
                    .map(str::to_string)
                    .or_else(|| v.as_qty().map(|q| format!("{}", q.value.round() as usize)))
            });
            let dsl_resume = setup.workholding.get("resume_from_stage").and_then(|v| {
                v.as_str()
                    .map(str::to_string)
                    .or_else(|| v.as_qty().map(|q| format!("{}", q.value.round() as usize)))
            });
            let emitted_indices: Vec<usize> = match setup.workholding.get("_ms_emitted_stages") {
                Some(EvalVal::List(vs)) if !vs.is_empty() => vs
                    .iter()
                    .filter_map(|v| v.as_qty().map(|q| q.value.round() as usize))
                    .filter(|&i| i < cfg.stages.len())
                    .collect(),
                _ => {
                    let start_idx = setup
                        .workholding
                        .get("_ms_start_stage")
                        .and_then(EvalVal::as_qty)
                        .map(|q| q.value.round() as usize)
                        .or_else(|| {
                            dsl_only
                                .as_deref()
                                .or(dsl_resume.as_deref())
                                .and_then(|sel| crate::workholding_stages::resolve_stage_selector(&cfg, sel))
                        })
                        .unwrap_or(0);
                    (start_idx..cfg.stages.len()).collect()
                }
            };
            for s_idx in emitted_indices {
                let st = &cfg.stages[s_idx];
                let mut boxes: Vec<KeepOutBoxUm> = Vec::with_capacity(st.clamps.len() * 2);
                for c in &st.clamps {
                    boxes.push(KeepOutBoxUm {
                        name: c.name.clone(),
                        x_min: mm_to_um(c.x_min) + shift_x_um,
                        x_max: mm_to_um(c.x_max) + shift_x_um,
                        y_min: mm_to_um(c.y_min) + shift_y_um,
                        y_max: mm_to_um(c.y_max) + shift_y_um,
                        z_min: 0,
                        z_max: mm_to_um(c.z_top),
                    });
                    if let Some(([sx0, sx1], [sy0, sy1], sz_top)) = c.stud_keepout_box() {
                        boxes.push(KeepOutBoxUm {
                            name: format!("{}_stud", c.name),
                            x_min: mm_to_um(sx0) + shift_x_um,
                            x_max: mm_to_um(sx1) + shift_x_um,
                            y_min: mm_to_um(sy0) + shift_y_um,
                            y_max: mm_to_um(sy1) + shift_y_um,
                            z_min: 0,
                            z_max: mm_to_um(sz_top),
                        });
                    }
                }
                for sup in crate::workholding_stages::extract_under_supports_for_stage(
                    exp,
                    setup,
                    Some(&st.name),
                ) {
                    boxes.push(KeepOutBoxUm {
                        name: sup.name,
                        x_min: mm_to_um(sup.x_min) + shift_x_um,
                        x_max: mm_to_um(sup.x_max) + shift_x_um,
                        y_min: mm_to_um(sup.y_min) + shift_y_um,
                        y_max: mm_to_um(sup.y_max) + shift_y_um,
                        z_min: mm_to_um(sup.z_bottom),
                        z_max: mm_to_um(sup.z_top),
                    });
                }
                stage_keep_outs.push(boxes);
            }
            if let Some(first) = stage_keep_outs.first() {
                keep_outs = first.clone();
            }
            if let Some(surf) = crate::workholding_stages::setup_stage_initial_surface(exp, setup) {
                if surf.has_raised_initial_stock() {
                    clearance_z = (surf.max_initial_z.max(0.0) + clearance_z).min(retract_z);
                }
                if surf.has_nonuniform_initial_z() {
                    let stage_initial_z_um = surf
                        .stage_initial_z
                        .iter()
                        .map(|&z| mm_to_um(z))
                        .collect();
                    stage_surface = Some(CertStageSurface {
                        surface: surf,
                        stage_initial_z_um,
                        datum_shift_x_mm: datum_frame.shift_x,
                        datum_shift_y_mm: datum_frame.shift_y,
                    });
                }
            }
        } else {
            keep_outs = extract_keep_outs(setup);
            if shift_x_um != 0 || shift_y_um != 0 {
                for ko in &mut keep_outs {
                    ko.x_min += shift_x_um;
                    ko.x_max += shift_x_um;
                    ko.y_min += shift_y_um;
                    ko.y_max += shift_y_um;
                }
            }
            for sup in crate::workholding_stages::extract_under_supports_for_stage(exp, setup, None) {
                keep_outs.push(KeepOutBoxUm {
                    name: sup.name,
                    x_min: mm_to_um(sup.x_min) + shift_x_um,
                    x_max: mm_to_um(sup.x_max) + shift_x_um,
                    y_min: mm_to_um(sup.y_min) + shift_y_um,
                    y_max: mm_to_um(sup.y_max) + shift_y_um,
                    z_min: mm_to_um(sup.z_bottom),
                    z_max: mm_to_um(sup.z_top),
                });
            }
            // Manual `clamp_swap { release_clamps: [...] }` transitions: construct per-stage
            // keep-out lists so both Lean 4 and WASM Safety Gate drop released clamps after M00.
            let clamp_swaps: Vec<&crate::expander::ExpandedOp> = setup
                .steps
                .iter()
                .flat_map(|st| st.ops.iter())
                .filter(|op| op.kind == "clamp_swap")
                .collect();
            if !clamp_swaps.is_empty() && !keep_outs.is_empty() {
                let mut active = keep_outs.clone();
                stage_keep_outs.push(active.clone());
                for swap_op in clamp_swaps {
                    match swap_op.fields.get("release_clamps") {
                        Some(EvalVal::List(items)) => {
                            let rel: Vec<String> = items
                                .iter()
                                .filter_map(EvalVal::as_str)
                                .map(str::to_string)
                                .collect();
                            active.retain(|b| {
                                !rel.iter().any(|r| {
                                    b.name == *r || b.name == format!("{r}_stud")
                                })
                            });
                        }
                        Some(v) if v.as_str() == Some("all") => {
                            active.clear();
                        }
                        _ => {}
                    }
                    stage_keep_outs.push(active.clone());
                }
            }
        }
    }
    Mill3Envelope {
        dialect,
        bounds: AxisBoundsUm {
            x_min: -2_000_000,
            x_max: 2_000_000,
            y_min: -2_000_000,
            y_max: 2_000_000,
            z_min: -500_000,
            z_max: 500_000,
        },
        retract_z_um: mm_to_um(retract_z),
        clearance_z_um: mm_to_um(clearance_z),
        base_clearance_z_um: mm_to_um(base_clearance_z),
        plunge_margin_z_um: 500,
        vise_z_um: mm_to_um(vise_z),
        keep_outs,
        stage_keep_outs,
        stage_surface,
        holder_rad_um: 0,
        flute_len_um: 0,
    }
}

fn build_mill5_envelope(
    exp: &ExpandedProgram,
    setup_opt: Option<&ExpandedSetup>,
    machine: Option<&MachineProfile>,
) -> Mill5Envelope {
    let dialect = match machine.map(|m| m.dialect) {
        Some(ControllerDialect::HaasNgc) => Mill5DialectKind::HaasNgc,
        Some(ControllerDialect::Siemens840d) => Mill5DialectKind::Siemens840d,
        Some(ControllerDialect::OkumaOsp) => Mill5DialectKind::OkumaOsp,
        _ => Mill5DialectKind::FanucIso,
    };
    let (allow_a, allow_b, allow_c) = if let Some(m) = machine {
        let arch = m.kinematics.archetype.as_str();
        let aa = !((arch == "trunnion_bc" || arch == "head_table_bc")
            && m.kinematics.a_limits_deg.is_none());
        let ab = !(arch == "trunnion_ac" && m.kinematics.b_limits_deg.is_none());
        let ac = !(arch == "trunnion_ab" && m.kinematics.c_limits_deg.is_none());
        (aa, ab, ac)
    } else {
        (true, true, true)
    };
    let is_trunnion_ab = machine.is_some_and(|m| m.kinematics.archetype == "trunnion_ab");
    let use_machine_rot_limits = machine.is_some_and(|m| {
        matches!(m.kinematics.archetype.as_str(), "trunnion_bc" | "trunnion_ab")
            || m.options.remap_rotary_to_limits
    });
    let (a_lim, b_lim, c_lim) = if use_machine_rot_limits {
        let k = &machine.unwrap().kinematics;
        (
            k.a_limits_deg.map(|[lo, hi]| (lo, hi)).unwrap_or((0.0, 0.0)),
            k.b_limits_deg.map(|[lo, hi]| (lo, hi)).unwrap_or((0.0, 0.0)),
            k.c_limits_deg
                .map(|[lo, hi]| (lo, hi))
                .unwrap_or(if is_trunnion_ab { (0.0, 0.0) } else { (-360.0, 360.0) }),
        )
    } else {
        (
            eval_machine_rot_range(exp, "a_limits", (-120.0, 120.0)),
            eval_machine_rot_range(exp, "b_limits", (-120.0, 120.0)),
            eval_machine_rot_range(exp, "c_limits", (-360.0, 360.0)),
        )
    };
    let mut retract_z = 30.0;
    let mut clearance_z = 2.0;
    let mut vise_z = -100.0;
    let mut clearance_sphere_rad = eval_qty_mm(exp.machine.get("clearance_sphere_rad")).unwrap_or(0.0);
    let mut keep_outs = Vec::new();
    if let Some(setup) = setup_opt {
        if let Some(rz) = eval_qty_mm(setup.safety.get("retract_z")) {
            retract_z = rz;
        }
        if let Some(cz) = eval_qty_mm(setup.safety.get("clearance_z")) {
            clearance_z = cz;
        }
        if let Some(cs) = eval_qty_mm(setup.safety.get("clearance_sphere_rad")) {
            clearance_sphere_rad = cs;
        }
        if let Some(vz) = eval_qty_mm(setup.workholding.get("vise_top_z")) {
            vise_z = vz;
        }
        keep_outs = extract_keep_outs(setup);
    }
    Mill5Envelope {
        dialect,
        bounds: AxisBoundsUm {
            x_min: -2_000_000,
            x_max: 2_000_000,
            y_min: -2_000_000,
            y_max: 2_000_000,
            z_min: -1_000_000,
            z_max: 1_000_000,
        },
        rot_bounds: RotaryBoundsMdeg {
            a_min: mm_to_um(a_lim.0),
            a_max: mm_to_um(a_lim.1),
            b_min: mm_to_um(b_lim.0),
            b_max: mm_to_um(b_lim.1),
            c_min: mm_to_um(c_lim.0),
            c_max: mm_to_um(c_lim.1),
        },
        retract_z_um: mm_to_um(retract_z),
        clearance_z_um: mm_to_um(clearance_z),
        safe_rotary_z_um: 15_000,
        plunge_margin_z_um: 500,
        vise_floor_z_um: mm_to_um(vise_z),
        keep_outs,
        max_simul_rotary_step_mdeg: 45_000,
        singularity_pole_band_mdeg: 5_000,
        max_pole_c_step_mdeg: 15_000,
        clearance_sphere_rad_um: mm_to_um(clearance_sphere_rad.max(0.0)),
        holder_rad_um: 0,
        flute_len_um: 0,
        allow_a,
        allow_b,
        allow_c,
    }
}

fn build_millturn_envelope(
    exp: &ExpandedProgram,
    setup_opt: Option<&ExpandedSetup>,
    machine: Option<&MachineProfile>,
) -> MillTurnEnvelope {
    let dialect = match machine.map(|m| m.dialect) {
        Some(ControllerDialect::OkumaOsp) => MillTurnDialectKind::OkumaMultus,
        _ => MillTurnDialectKind::MazakIntegrex,
    };
    let stock_dia = crate::turning_geom::resolve_turning_stock(&exp.stock, 50.0).envelope_dia_mm;
    let b_lim = machine
        .and_then(|m| m.kinematics.b_limits_deg.map(|[lo, hi]| (lo, hi)))
        .unwrap_or_else(|| eval_machine_rot_range(exp, "b_limits", (-30.0, 210.0)));
    let c_lim = machine
        .and_then(|m| m.kinematics.c_limits_deg.map(|[lo, hi]| (lo, hi)))
        .unwrap_or_else(|| eval_machine_rot_range(exp, "c_limits", (-360.0, 360.0)));
    let mut main_chuck_z = -95.0;
    let mut sub_chuck_z = 120.0;
    let mut safe_x = 100.0;
    let mut safe_z = 20.0;
    let mut keep_outs = Vec::new();
    if let Some(setup) = setup_opt {
        if let Some(jfz) = eval_qty_mm(setup.workholding.get("jaw_face_z")) {
            main_chuck_z = jfz;
        }
        if let Some(sjfz) = eval_qty_mm(setup.workholding.get("sub_jaw_face_z")) {
            sub_chuck_z = sjfz;
        }
        if let Some(EvalVal::Tuple(t)) = setup.safety.get("safe_index") {
            if let Some(sx) = eval_qty_mm(t.first()) {
                safe_x = (stock_dia + 20.0).min(sx);
            }
            if let Some(sz) = eval_qty_mm(t.get(1)) {
                safe_z = sz;
            }
        }
        keep_outs = extract_keep_outs(setup);
    }
    let max_rpm = machine.map(|m| m.kinematics.max_spindle_rpm as i64).unwrap_or(4000);
    MillTurnEnvelope {
        dialect,
        bounds: AxisBoundsUm {
            x_min: -1_000_000,
            x_max: 1_000_000,
            y_min: -1_000_000,
            y_max: 1_000_000,
            z_min: -1_500_000,
            z_max: 1_500_000,
        },
        rot_bounds: RotaryBoundsMdeg {
            a_min: -180_000,
            a_max: 180_000,
            b_min: mm_to_um(b_lim.0),
            b_max: mm_to_um(b_lim.1),
            c_min: mm_to_um(c_lim.0),
            c_max: mm_to_um(c_lim.1),
        },
        main_chuck_z_um: mm_to_um(main_chuck_z),
        sub_chuck_z_um: mm_to_um(sub_chuck_z),
        stock_od_um: mm_to_um(stock_dia),
        stock_front_z_um: 0,
        safe_x_um: mm_to_um(safe_x),
        safe_z_um: mm_to_um(safe_z),
        sub_safe_z_um: -100_000,
        max_rpm,
        keep_outs,
    }
}

/* ===== PROVEN INVARIANT CATALOG (MATCHES LEAN 4 THEOREM NAMES 1:1) ===== */

pub fn invariants_for_flavor(flavor: &str) -> Vec<VerifiedInvariant> {
    match flavor {
        "lathe" => vec![
            VerifiedInvariant {
                theorem: "lathe_soundness_rapid_safety".into(),
                module: "ClearNCProofs.SafetyGate".into(),
                summary: "Entire 3D swept G00 rapid path clears chuck/keep-outs mid-flight & never plunges axially into bar stock".into(),
            },
            VerifiedInvariant {
                theorem: "lathe_soundness_css_clamped".into(),
                module: "ClearNCProofs.SafetyGate".into(),
                summary: "G96 CSS never active without valid prior G50 S<max> clamp".into(),
            },
            VerifiedInvariant {
                theorem: "lathe_soundness_safe_turret_index".into(),
                module: "ClearNCProofs.SafetyGate".into(),
                summary: "Turret index T never occurs inside unsafe envelope or under TNRC".into(),
            },
            VerifiedInvariant {
                theorem: "lathe_soundness_travel_bounds".into(),
                module: "ClearNCProofs.SafetyGate".into(),
                summary: "Every commanded move stays within machine axis travel limits".into(),
            },
            VerifiedInvariant {
                theorem: "lathe_soundness_fail_closed".into(),
                module: "ClearNCProofs.SafetyGate".into(),
                summary: "Fail-closed gatekeeper: every G/M/macro command belongs strictly to the verified lathe whitelist".into(),
            },
            VerifiedInvariant {
                theorem: "lathe_soundness_flip_stop_and_tap".into(),
                module: "ClearNCProofs.SafetyGate".into(),
                summary: "Multi-setup work-offset switch requires M00 flip stop; centerline G84 tapping requires prior pilot drill".into(),
            },
            VerifiedInvariant {
                theorem: "lathe_soundness_master".into(),
                module: "ClearNCProofs.SafetyGate".into(),
                summary: "Sync threading avoids G96 CSS; spindle/TNRC/cycles clean at M30".into(),
            },
        ],
        "mill_3axis" => vec![
            VerifiedInvariant {
                theorem: "mill3_soundness_rapid_safety".into(),
                module: "ClearNCProofs.SafetyGate".into(),
                summary: "Entire 3D swept G00 rapid path clears vise & every clamp keep-out mid-flight (for all t in [0,1])".into(),
            },
            VerifiedInvariant {
                theorem: "mill3_soundness_no_g68_leak_tool_change".into(),
                module: "ClearNCProofs.SafetyGate".into(),
                summary: "G68 coordinate rotation never leaked across M06; Z home enforced".into(),
            },
            VerifiedInvariant {
                theorem: "mill3_soundness_no_g68_at_program_end".into(),
                module: "ClearNCProofs.SafetyGate".into(),
                summary: "G68 rotation cancelled before M30; spindle & canned cycles clean".into(),
            },
            VerifiedInvariant {
                theorem: "mill3_soundness_travel_bounds".into(),
                module: "ClearNCProofs.SafetyGate".into(),
                summary: "Every commanded move stays within VMC axis travel limits".into(),
            },
            VerifiedInvariant {
                theorem: "mill3_soundness_cutting_modal_safety".into(),
                module: "ClearNCProofs.SafetyGate".into(),
                summary: "All cuts enforce G90 absolute mode, active G43 TLC, and running spindle".into(),
            },
            VerifiedInvariant {
                theorem: "mill3_soundness_arc_safety".into(),
                module: "ClearNCProofs.SafetyGate".into(),
                summary: "Every G17 I/J circular/helical arc is radially consistent (<=50um) and clears all 3D keep-out boxes".into(),
            },
            VerifiedInvariant {
                theorem: "mill3_soundness_comp_and_tap_safety".into(),
                module: "ClearNCProofs.SafetyGate".into(),
                summary: "G41/G42 cutter comp never changes on arcs or leaks at M06/M30; rigid tapping excludes smoothing & comp".into(),
            },
            VerifiedInvariant {
                theorem: "mill3_soundness_holder_clearance".into(),
                module: "ClearNCProofs.SafetyGate".into(),
                summary: "Stepped tool-holder cylindrical volume clears every configured 3D keep-out box".into(),
            },
            VerifiedInvariant {
                theorem: "mill3_soundness_fail_closed".into(),
                module: "ClearNCProofs.SafetyGate".into(),
                summary: "Fail-closed gatekeeper: every G/M/macro command belongs strictly to the verified 3-axis whitelist".into(),
            },
            VerifiedInvariant {
                theorem: "mill3_soundness_pr26_31_guards".into(),
                module: "ClearNCProofs.SafetyGate".into(),
                summary: "Per-dialect isolation, Siemens TRANS cancel, tap-before-drill prerequisite & degenerate-arc rejection".into(),
            },
            VerifiedInvariant {
                theorem: "mill3_soundness_multistage_keepouts".into(),
                module: "ClearNCProofs.SafetyGate".into(),
                summary: "Stage-aware M00 clamp-swap transitions enforce active stage keep-outs across rapids, arcs & tool holder".into(),
            },
        ],
        "mill_5axis" => vec![
            VerifiedInvariant {
                theorem: "mill5_soundness_rotary_index_safety".into(),
                module: "ClearNCProofs.SafetyGateMill5".into(),
                summary: "Rotary indexing & TWP activation require safe Z retract clearance".into(),
            },
            VerifiedInvariant {
                theorem: "mill5_soundness_clean_tool_change".into(),
                module: "ClearNCProofs.SafetyGateMill5".into(),
                summary: "M06 never executes under active TWP, RTCP, G93, or canned cycles".into(),
            },
            VerifiedInvariant {
                theorem: "mill5_soundness_clean_program_end".into(),
                module: "ClearNCProofs.SafetyGateMill5".into(),
                summary: "M30/M02 cleanly cancels TWP, RTCP, G93, canned cycles & spindle".into(),
            },
            VerifiedInvariant {
                theorem: "mill5_soundness_haas_dwo_safety".into(),
                module: "ClearNCProofs.SafetyGateMill5".into(),
                summary: "Haas G254 DWO strictly forbids G53/G28/G52 & G234 conflicts".into(),
            },
            VerifiedInvariant {
                theorem: "mill5_soundness_travel_bounds".into(),
                module: "ClearNCProofs.SafetyGateMill5".into(),
                summary: "Every linear (X/Y/Z) & rotary (A/B/C) move stays within machine limits".into(),
            },
            VerifiedInvariant {
                theorem: "mill5_soundness_rapid_safety".into(),
                module: "ClearNCProofs.SafetyGateMill5".into(),
                summary: "Entire 3D swept G00 rapid path clears vise & clamp keep-outs mid-flight and obeys lateral clearance".into(),
            },
            VerifiedInvariant {
                theorem: "mill5_soundness_cutting_modal_safety".into(),
                module: "ClearNCProofs.SafetyGateMill5".into(),
                summary: "All cuts enforce G90, active TLC/RTCP, running spindle & G93 F word".into(),
            },
            VerifiedInvariant {
                theorem: "mill5_soundness_singularity_and_clearance_sphere".into(),
                module: "ClearNCProofs.SafetyGateMill5".into(),
                summary: "Simultaneous RTCP rotary steps & gimbal-lock pole whip bounded; re-orientations clear part/fixture sphere".into(),
            },
            VerifiedInvariant {
                theorem: "mill5_soundness_arc_safety".into(),
                module: "ClearNCProofs.SafetyGateMill5".into(),
                summary: "Every G17 I/J circular/helical arc is radially consistent (<=50um) and clears all global 3D keep-out boxes".into(),
            },
            VerifiedInvariant {
                theorem: "mill5_soundness_comp_and_tap_safety".into(),
                module: "ClearNCProofs.SafetyGateMill5".into(),
                summary: "G41/G42 cutter comp never changes on arcs or leaks at M06/M30; rigid tapping excludes smoothing & comp".into(),
            },
            VerifiedInvariant {
                theorem: "mill5_soundness_holder_clearance".into(),
                module: "ClearNCProofs.SafetyGateMill5".into(),
                summary: "Stepped tool-holder cylindrical volume clears every configured 3D keep-out box".into(),
            },
            VerifiedInvariant {
                theorem: "mill5_soundness_fail_closed".into(),
                module: "ClearNCProofs.SafetyGateMill5".into(),
                summary: "Fail-closed gatekeeper: every G/M/macro command belongs strictly to the verified 5-axis whitelist".into(),
            },
            VerifiedInvariant {
                theorem: "mill5_soundness_pr26_31_guards".into(),
                module: "ClearNCProofs.SafetyGateMill5".into(),
                summary: "Per-dialect isolation, active rotary-axis mask, TRANS cancel, plane-keyed tap-before-drill & degenerate-arc safety".into(),
            },
        ],
        "mill_turn" => vec![
            VerifiedInvariant {
                theorem: "millturn_soundness_spindle_caxis_mutex".into(),
                module: "ClearNCProofs.SafetyGateMillTurn".into(),
                summary: "Main/sub turning spindle & C-axis live tool are strictly mutually exclusive".into(),
            },
            VerifiedInvariant {
                theorem: "millturn_soundness_css_clamped_and_exclusive".into(),
                module: "ClearNCProofs.SafetyGateMillTurn".into(),
                summary: "G96 CSS always G50-clamped, forbidden in C-axis mill mode & threading".into(),
            },
            VerifiedInvariant {
                theorem: "millturn_soundness_safe_turret_and_chuck".into(),
                module: "ClearNCProofs.SafetyGateMillTurn".into(),
                summary: "Safe turret index & M06 home; entire swept G00 rapid clears main/sub chuck, keep-outs & bar stock".into(),
            },
            VerifiedInvariant {
                theorem: "millturn_soundness_clean_cancellations".into(),
                module: "ClearNCProofs.SafetyGateMillTurn".into(),
                summary: "G12.1 polar, G68.2 TWP, canned cycles, TNRC & spindles clean at program end".into(),
            },
            VerifiedInvariant {
                theorem: "millturn_soundness_travel_bounds".into(),
                module: "ClearNCProofs.SafetyGateMillTurn".into(),
                summary: "Every linear (X/Y/Z) & rotary (B/C) move stays within machine limits".into(),
            },
            VerifiedInvariant {
                theorem: "millturn_soundness_arc_safety".into(),
                module: "ClearNCProofs.SafetyGateMillTurn".into(),
                summary: "Every C-axis milling G17 I/J arc satisfies exact radial consistency within 50um".into(),
            },
            VerifiedInvariant {
                theorem: "millturn_soundness_fail_closed".into(),
                module: "ClearNCProofs.SafetyGateMillTurn".into(),
                summary: "Fail-closed gatekeeper: every G/M/macro command belongs strictly to the verified mill-turn whitelist".into(),
            },
            VerifiedInvariant {
                theorem: "millturn_soundness_pr26_31_guards".into(),
                module: "ClearNCProofs.SafetyGateMillTurn".into(),
                summary: "Turning & C-axis tap-before-drill prerequisite and non-helical degenerate-arc rejection".into(),
            },
        ],
        _ => Vec::new(),
    }
}

fn build_context(gcode: &str, line_1based: usize) -> (String, Vec<ContextLine>) {
    let lines: Vec<&str> = gcode.lines().collect();
    if lines.is_empty() {
        return (String::new(), Vec::new());
    }
    let idx = line_1based.saturating_sub(1).min(lines.len().saturating_sub(1));
    let start = idx.saturating_sub(3);
    let end = (idx + 3).min(lines.len().saturating_sub(1));
    let mut ctx = Vec::new();
    for (offset, text) in lines[start..=end].iter().enumerate() {
        let ln = start + offset + 1;
        ctx.push(ContextLine {
            line: ln,
            text: (*text).to_string(),
            is_error: ln == line_1based,
        });
    }
    let gcode_line = lines.get(idx).copied().unwrap_or("").to_string();
    (gcode_line, ctx)
}

/* ===== NATIVE LEAN 4 BINARY INVOCATION ===== */

#[cfg(not(target_arch = "wasm32"))]
pub fn resolve_certifier_bin(explicit: Option<&str>) -> Option<PathBuf> {
    if let Some(p) = explicit {
        return Some(PathBuf::from(p));
    }
    if let Ok(env_bin) = std::env::var("CLEARNC_CERTIFY_BIN") {
        let trimmed = env_bin.trim();
        if !trimmed.is_empty() {
            return Some(PathBuf::from(trimmed));
        }
    }
    let exe_name = if cfg!(windows) {
        "clearnc-certify.exe"
    } else {
        "clearnc-certify"
    };
    let rel_candidates = [
        PathBuf::from("proofs")
            .join(".lake")
            .join("build")
            .join("bin")
            .join(exe_name),
        PathBuf::from("..")
            .join("proofs")
            .join(".lake")
            .join("build")
            .join("bin")
            .join(exe_name),
        PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("proofs")
            .join(".lake")
            .join("build")
            .join("bin")
            .join(exe_name),
    ];
    for c in &rel_candidates {
        if c.is_file() {
            return Some(c.clone());
        }
    }
    if let Ok(cur_exe) = std::env::current_exe() {
        for anc in cur_exe.ancestors().skip(1).take(5) {
            let cand = anc
                .join("proofs")
                .join(".lake")
                .join("build")
                .join("bin")
                .join(exe_name);
            if cand.is_file() {
                return Some(cand);
            }
        }
    }
    if Command::new(exe_name)
        .arg("--help")
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .status()
        .is_ok()
    {
        return Some(PathBuf::from(exe_name));
    }
    None
}

#[cfg(not(target_arch = "wasm32"))]
pub fn invoke_lean4_raw(
    certifier: &Path,
    mode: &str,
    extra_args: &[String],
    gcode: &str,
) -> Result<(bool, String, String), String> {
    let mut child = Command::new(certifier)
        .arg("--mode")
        .arg(mode)
        .args(extra_args)
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .map_err(|e| format!("Failed to launch '{}': {e}", certifier.display()))?;
    if let Some(mut stdin) = child.stdin.take() {
        stdin
            .write_all(gcode.as_bytes())
            .map_err(|e| format!("Failed to write G-code to certifier stdin: {e}"))?;
    }
    let output = child
        .wait_with_output()
        .map_err(|e| format!("Failed waiting for certifier: {e}"))?;
    let stdout = String::from_utf8_lossy(&output.stdout).into_owned();
    let stderr = String::from_utf8_lossy(&output.stderr).into_owned();
    Ok((output.status.success(), stdout, stderr))
}

#[cfg(not(target_arch = "wasm32"))]
fn parse_lean4_blocks_checked(stdout: &str, fallback_lines: usize) -> usize {
    for line in stdout.lines() {
        if let Some(rest) = line.strip_prefix("Sections Checked:") {
            if let Some(lp) = rest.find('(') {
                let after = &rest[lp + 1..];
                if let Some(tok) = after.split_whitespace().next() {
                    if let Ok(n) = tok.parse::<usize>() {
                        return n;
                    }
                }
            }
        } else if let Some(rest) = line.strip_prefix("Blocks Verified:") {
            if let Some(tok) = rest.split_whitespace().next() {
                if let Ok(n) = tok.parse::<usize>() {
                    return n;
                }
            }
        }
    }
    fallback_lines
}

#[cfg(not(target_arch = "wasm32"))]
fn parse_lean4_failure(setup: &str, stdout: &str, stderr: &str, gcode: &str) -> CertificationFailure {
    let mut line_no = 1usize;
    let mut code = "CERTIFICATION_FAILED".to_string();
    let mut detail = String::new();
    for raw in stdout.lines() {
        let trim = raw.trim();
        if let Some(v) = trim.strip_prefix("Line:") {
            if let Ok(n) = v.trim().parse::<usize>() {
                line_no = n;
            }
        } else if let Some(v) = trim.strip_prefix("Violation:") {
            code = v.trim().to_string();
        } else if let Some(v) = trim.strip_prefix("Detail:") {
            detail = v.trim().to_string();
        }
    }
    if detail.is_empty() {
        detail = if !stderr.trim().is_empty() {
            stderr.trim().to_string()
        } else {
            "Formal safety gate rejected the G-code program.".to_string()
        };
    }
    let (gcode_line, context) = build_context(gcode, line_no);
    CertificationFailure {
        setup: setup.to_string(),
        line: line_no,
        code,
        message: detail,
        gcode_line,
        context,
    }
}

/* ===== 1:1 EXACT-INTEGER RUST SAFETY GATE (MATCHES LEAN 4 SEMANTICS) ===== */

#[derive(Debug, Clone, Default)]
struct ParsedBlock {
    line_no: usize,
    g_codes: Vec<i64>,
    g_sub_codes: Vec<(i64, i64)>,
    m_codes: Vec<i64>,
    x: Option<i64>,
    y: Option<i64>,
    z: Option<i64>,
    i: Option<i64>,
    j: Option<i64>,
    k: Option<i64>,
    u: Option<i64>,
    w: Option<i64>,
    a: Option<i64>,
    b: Option<i64>,
    c: Option<i64>,
    s: Option<i64>,
    f: Option<i64>,
    t: Option<i64>,
    h: Option<i64>,
    d: Option<i64>,
    r: Option<i64>,
    p: Option<i64>,
    q: Option<i64>,
    e: Option<i64>,
    cycle800_on: bool,
    cycle800_off: bool,
    cycle832_on: bool,
    cycle832_off: bool,
    traori_on: bool,
    trafoof: bool,
    supa: bool,
    oo88_on: bool,
    oo88_off: bool,
    siemens_cycle: bool,
    siemens_drill_cycle: bool,
    siemens_tap_cycle: bool,
    siemens_mcall_drill: bool,
    siemens_mcall_tap: bool,
    siemens_mcall_off: bool,
    siemens_cycle_depth: Option<i64>,
    trans_on: bool,
    trans_off: bool,
    unknown_cmds: Vec<String>,
}

impl ParsedBlock {
    fn has_g(&self, c: i64) -> bool {
        self.g_codes.contains(&c)
    }
    fn has_g_sub(&self, maj: i64, min: i64) -> bool {
        self.g_sub_codes.contains(&(maj, min))
    }
    fn has_m(&self, c: i64) -> bool {
        self.m_codes.contains(&c)
    }
    fn has_xyz(&self) -> bool {
        self.x.is_some() || self.y.is_some() || self.z.is_some()
    }
    fn has_xy(&self) -> bool {
        self.x.is_some() || self.y.is_some()
    }
    fn has_ij(&self) -> bool {
        self.i.is_some() || self.j.is_some()
    }
    fn has_comp_g(&self) -> bool {
        self.has_g(40) || self.has_g(41) || self.has_g(42)
    }
    fn has_motion_g(&self) -> bool {
        self.has_g(0) || self.has_g(1) || self.has_g(2) || self.has_g(3)
    }
    fn has_rot_abc(&self) -> bool {
        self.a.is_some() || self.b.is_some() || self.c.is_some()
    }
    fn has_rot_bc(&self) -> bool {
        self.b.is_some() || self.c.is_some()
    }
    fn is_twp_on_m5(&self) -> bool {
        self.has_g_sub(68, 2) || self.has_g(254) || self.cycle800_on || self.oo88_on
    }
    fn is_twp_off_m5(&self) -> bool {
        self.has_g(69) || self.has_g(255) || self.cycle800_off || self.oo88_off
    }
    fn is_rtcp_on_m5(&self) -> bool {
        self.has_g_sub(43, 4)
            || self.has_g_sub(43, 5)
            || self.has_g(234)
            || self.traori_on
            || self.has_g(169)
    }
    fn is_rtcp_off_m5(&self) -> bool {
        self.has_g(49) || self.trafoof || self.has_g(170)
    }
    fn is_drill_cycle(&self) -> bool {
        self.has_g(81) || self.has_g(82) || self.has_g(83) || self.has_g(73)
    }
    fn is_iso_tap_cycle(&self) -> bool {
        self.has_g(84) || self.has_g(74) || self.has_g(284) || self.has_g(274)
    }
    fn is_canned_cycle_m5(&self) -> bool {
        self.is_drill_cycle() || self.is_iso_tap_cycle()
    }
    fn is_canned_cycle_mt(&self) -> bool {
        self.is_drill_cycle() || self.has_g(84) || self.has_g(284) || self.has_g(274)
    }
    fn is_tap_cycle_m5(&self) -> bool {
        self.is_iso_tap_cycle() || self.siemens_tap_cycle || self.siemens_mcall_tap
    }
}

fn strip_comments(line: &str) -> String {
    let mut out = String::with_capacity(line.len());
    let mut in_paren = false;
    for ch in line.chars() {
        if in_paren {
            if ch == ')' {
                in_paren = false;
                out.push(' ');
            }
        } else if ch == '(' {
            in_paren = true;
        } else if ch == ';' {
            break;
        } else {
            out.push(ch);
        }
    }
    out
}

fn parse_scaled_3(s: &str) -> Option<i64> {
    let s = s.trim();
    let (neg, rest) = if let Some(r) = s.strip_prefix('-') {
        (true, r)
    } else if let Some(r) = s.strip_prefix('+') {
        (false, r)
    } else {
        (false, s)
    };
    let mut parts = rest.splitn(2, '.');
    let int_str = parts.next().unwrap_or("");
    let frac_str = parts.next();
    let int_digits = int_str.chars().take_while(|c| c.is_ascii_digit()).collect::<String>();
    let frac_digits = frac_str
        .map(|f| f.chars().take_while(|c| c.is_ascii_digit()).collect::<String>())
        .unwrap_or_default();
    if int_digits.is_empty() && frac_digits.is_empty() {
        return None;
    }
    let int_part: i64 = if int_digits.is_empty() {
        0
    } else {
        int_digits.parse().ok()?
    };
    let mut frac_um: i64 = 0;
    let fbytes = frac_digits.as_bytes();
    for i in 0..3 {
        let d = fbytes
            .get(i)
            .map(|b| (*b - b'0') as i64)
            .unwrap_or(0);
        frac_um = frac_um * 10 + d;
    }
    let total = int_part * 1000 + frac_um;
    Some(if neg { -total } else { total })
}

fn parse_int_word(s: &str) -> Option<i64> {
    let s = s.trim();
    let (neg, rest) = if let Some(r) = s.strip_prefix('-') {
        (true, r)
    } else if let Some(r) = s.strip_prefix('+') {
        (false, r)
    } else {
        (false, s)
    };
    let digits: String = rest.chars().take_while(|c| c.is_ascii_digit()).collect();
    if digits.is_empty() {
        return None;
    }
    let v: i64 = digits.parse().ok()?;
    Some(if neg { -v } else { v })
}

fn parse_g_code_word(s: &str) -> Option<(i64, Option<i64>)> {
    let mut parts = s.splitn(2, '.');
    let maj_s: String = parts
        .next()
        .unwrap_or("")
        .chars()
        .take_while(|c| c.is_ascii_digit())
        .collect();
    if maj_s.is_empty() {
        return None;
    }
    let maj: i64 = maj_s.parse().ok()?;
    if let Some(frac) = parts.next() {
        let min_s: String = frac.chars().take_while(|c| c.is_ascii_digit()).collect();
        if !min_s.is_empty() {
            let min: i64 = min_s.parse().ok()?;
            return Some((maj, Some(min)));
        }
    }
    Some((maj, None))
}

fn is_iso_program_header(upper: &str) -> bool {
    let mut chars = upper.chars();
    matches!(chars.next(), Some('O'))
        && matches!(chars.next(), Some(d) if d.is_ascii_digit())
        && chars.all(|ch| ch.is_ascii_digit() || ch.is_whitespace())
}

fn is_siemens_named_tool_line(upper: &str) -> bool {
    upper.starts_with("T=\"")
        || upper.starts_with("MSG(")
        || upper.starts_with("LIMS=")
        || upper.starts_with("SETMS")
}

fn extract_paren_inner(s: &str) -> &str {
    s.find('(')
        .and_then(|l| s.rfind(')').filter(|&r| r > l).map(|r| &s[l + 1..r]))
        .unwrap_or("")
}

fn parse_words_into(text: &str, blk: &mut ParsedBlock) {
    let chars: Vec<char> = text.chars().collect();
    let mut i = 0;
    while i < chars.len() {
        let c = chars[i];
        if c.is_whitespace() {
            i += 1;
            continue;
        }
        if c == ',' {
            i += 1;
            if i < chars.len() {
                i += 1;
            }
            while i < chars.len() && (chars[i].is_ascii_digit() || matches!(chars[i], '.' | '-' | '+')) {
                i += 1;
            }
            continue;
        }
        if c.is_ascii_alphabetic() {
            let letter = c.to_ascii_uppercase();
            let id_start = i;
            i += 1;
            if i < chars.len() && chars[i] == '#' {
                i += 1;
                while i < chars.len() && chars[i].is_ascii_digit() {
                    i += 1;
                }
                continue;
            }
            if i < chars.len() && (chars[i].is_ascii_alphabetic() || chars[i] == '_') {
                while i < chars.len() && (chars[i].is_ascii_alphanumeric() || chars[i] == '_') {
                    i += 1;
                }
                let tok: String = chars[id_start..i].iter().collect();
                blk.unknown_cmds.push(tok);
                continue;
            }
            let start = i;
            if i < chars.len() && matches!(chars[i], '-' | '+') {
                i += 1;
            }
            while i < chars.len() && chars[i].is_ascii_digit() {
                i += 1;
            }
            if i < chars.len() && chars[i] == '.' {
                i += 1;
                while i < chars.len() && chars[i].is_ascii_digit() {
                    i += 1;
                }
            }
            if i > start {
                let num_str: String = chars[start..i].iter().collect();
                match letter {
                    'G' => {
                        if let Some((maj, min_opt)) = parse_g_code_word(&num_str) {
                            if let Some(min) = min_opt {
                                blk.g_sub_codes.push((maj, min));
                            } else {
                                blk.g_codes.push(maj);
                            }
                        } else {
                            blk.unknown_cmds.push(format!("G{num_str}"));
                        }
                    }
                    'M' => {
                        if let Some(m) = parse_int_word(&num_str) {
                            blk.m_codes.push(m);
                        } else {
                            blk.unknown_cmds.push(format!("M{num_str}"));
                        }
                    }
                    'X' => blk.x = parse_scaled_3(&num_str),
                    'Y' => blk.y = parse_scaled_3(&num_str),
                    'Z' => blk.z = parse_scaled_3(&num_str),
                    'U' => blk.u = parse_scaled_3(&num_str),
                    'W' => blk.w = parse_scaled_3(&num_str),
                    'A' => blk.a = parse_scaled_3(&num_str),
                    'B' => blk.b = parse_scaled_3(&num_str),
                    'C' => blk.c = parse_scaled_3(&num_str),
                    'S' => blk.s = parse_int_word(&num_str),
                    'F' => blk.f = parse_scaled_3(&num_str),
                    'T' => blk.t = parse_int_word(&num_str),
                    'H' => blk.h = parse_int_word(&num_str),
                    'D' => blk.d = parse_int_word(&num_str),
                    'R' => blk.r = parse_scaled_3(&num_str),
                    'P' => blk.p = parse_int_word(&num_str),
                    'Q' => blk.q = parse_int_word(&num_str),
                    'I' => blk.i = parse_scaled_3(&num_str),
                    'J' => blk.j = parse_scaled_3(&num_str),
                    'K' => blk.k = parse_scaled_3(&num_str),
                    'E' => blk.e = parse_scaled_3(&num_str),
                    'N' | 'L' => {}
                    other => blk.unknown_cmds.push(format!("{other}{num_str}")),
                }
            } else {
                blk.unknown_cmds.push(c.to_string());
            }
        } else {
            i += 1;
        }
    }
}

fn parse_gcode_blocks(gcode: &str) -> Vec<ParsedBlock> {
    let mut blocks = Vec::new();
    for (idx, raw) in gcode.split('\n').enumerate() {
        let line_no = idx + 1;
        let semi_clean = raw.split(';').next().unwrap_or("").trim().to_string();
        let semi_upper = semi_clean.to_ascii_uppercase();
        let mut blk = ParsedBlock {
            line_no,
            ..Default::default()
        };
        if semi_upper.starts_with("MSG(") {
            blocks.push(blk);
            continue;
        }
        if semi_upper == "MCALL" {
            blk.siemens_mcall_off = true;
            blocks.push(blk);
            continue;
        }
        if semi_upper == "TRANS" {
            blk.trans_off = true;
            blocks.push(blk);
            continue;
        }
        if semi_upper.starts_with("TRANS ") {
            let rest = semi_clean[5..].trim();
            if rest.is_empty() {
                blk.trans_off = true;
            } else {
                blk.trans_on = true;
                parse_words_into(rest, &mut blk);
            }
            blocks.push(blk);
            continue;
        }
        if semi_upper.starts_with("TRAFOOF") {
            blk.trafoof = true;
            blocks.push(blk);
            continue;
        }
        if semi_upper.starts_with("TRAORI") {
            blk.traori_on = true;
            blocks.push(blk);
            continue;
        }
        if semi_upper.starts_with("CYCLE800") {
            let inner = extract_paren_inner(&semi_clean).trim();
            if inner.is_empty() {
                blk.cycle800_off = true;
            } else {
                let parts: Vec<&str> = inner.split(',').collect();
                blk.cycle800_on = true;
                blk.c = parts.get(7).and_then(|s| parse_scaled_3(s));
                blk.b = parts.get(8).and_then(|s| parse_scaled_3(s));
                blk.a = parts.get(9).and_then(|s| parse_scaled_3(s));
            }
            blocks.push(blk);
            continue;
        }
        if semi_upper.starts_with("MCALL CYCLE84(") {
            let parts: Vec<&str> = extract_paren_inner(&semi_clean).split(',').collect();
            blk.siemens_cycle = true;
            blk.siemens_tap_cycle = true;
            blk.siemens_mcall_tap = true;
            blk.siemens_cycle_depth = parts.get(3).and_then(|s| parse_scaled_3(s));
            blocks.push(blk);
            continue;
        }
        if semi_upper.starts_with("CYCLE84(") {
            let parts: Vec<&str> = extract_paren_inner(&semi_clean).split(',').collect();
            blk.siemens_cycle = true;
            blk.siemens_tap_cycle = true;
            blk.siemens_cycle_depth = parts.get(3).and_then(|s| parse_scaled_3(s));
            blocks.push(blk);
            continue;
        }
        if semi_upper.starts_with("MCALL CYCLE81(") || semi_upper.starts_with("MCALL CYCLE83(") {
            let parts: Vec<&str> = extract_paren_inner(&semi_clean).split(',').collect();
            blk.siemens_cycle = true;
            blk.siemens_drill_cycle = true;
            blk.siemens_mcall_drill = true;
            blk.siemens_cycle_depth = parts.get(3).and_then(|s| parse_scaled_3(s));
            blocks.push(blk);
            continue;
        }
        if semi_upper.starts_with("CYCLE81(") || semi_upper.starts_with("CYCLE83(") {
            let parts: Vec<&str> = extract_paren_inner(&semi_clean).split(',').collect();
            blk.siemens_cycle = true;
            blk.siemens_drill_cycle = true;
            blk.siemens_cycle_depth = parts.get(3).and_then(|s| parse_scaled_3(s));
            blocks.push(blk);
            continue;
        }
        if semi_upper.starts_with("CYCLE832(") {
            let inner = semi_clean
                .split_once('(')
                .map(|(_, rest)| rest.split(')').next().unwrap_or("").trim())
                .unwrap_or("");
            let is_off = inner.is_empty()
                || inner.to_ascii_uppercase().contains("_OFF")
                || inner
                    .split(',')
                    .next()
                    .and_then(parse_scaled_3)
                    .is_some_and(|v| v <= 0);
            if is_off {
                blk.cycle832_off = true;
            } else {
                blk.cycle832_on = true;
            }
            blocks.push(blk);
            continue;
        }
        if semi_upper.starts_with("CYCLE971(")
            || semi_upper.starts_with("CYCLE977(")
            || semi_upper.starts_with("CYCLE978(")
            || semi_upper.starts_with("CYCLE982(")
            || semi_upper.starts_with("CYCLE998(")
        {
            blocks.push(blk);
            continue;
        }
        if semi_upper.starts_with("CYCLE") {
            let cyc_name = semi_clean.split('(').next().unwrap_or(&semi_clean).trim().to_string();
            blk.unknown_cmds.push(cyc_name);
            blocks.push(blk);
            continue;
        }
        let cleaned = strip_comments(raw).trim().to_string();
        let upper = cleaned.to_ascii_uppercase();
        if cleaned.is_empty()
            || cleaned == "%"
            || upper.starts_with("%_N_")
            || cleaned.starts_with('$')
            || cleaned.starts_with('#')
            || upper.starts_with("IF ")
            || upper.starts_with("IF[")
            || is_iso_program_header(&upper)
            || is_siemens_named_tool_line(&upper)
        {
            blocks.push(blk);
            continue;
        }
        if upper.starts_with("CALL OO88") {
            let rest = cleaned[9..].trim();
            if rest.is_empty() {
                blk.oo88_off = true;
            } else {
                blk.oo88_on = true;
                for tok in rest.split_whitespace() {
                    let tu = tok.to_ascii_uppercase();
                    if let Some(v) = tu.strip_prefix("PA=") {
                        blk.a = parse_scaled_3(v);
                    } else if let Some(v) = tu.strip_prefix("PB=") {
                        blk.b = parse_scaled_3(v);
                    } else if let Some(v) = tu.strip_prefix("PC=") {
                        blk.c = parse_scaled_3(v);
                    }
                }
            }
            blocks.push(blk);
            continue;
        }
        if upper.starts_with("CALL OO10")
            || upper.starts_with("CALL OO18")
            || upper.starts_with("CALL OO30")
        {
            blocks.push(blk);
            continue;
        }
        if upper.starts_with("CALL ") {
            blk.unknown_cmds.push(cleaned);
            blocks.push(blk);
            continue;
        }
        if upper.starts_with("SUPA") {
            blk.supa = true;
            parse_words_into(cleaned[4..].trim(), &mut blk);
            blocks.push(blk);
            continue;
        }
        parse_words_into(&cleaned, &mut blk);
        blocks.push(blk);
    }
    blocks
}

const ALLOWED_PROBE_MACRO_P: &[i64] = &[
    9810, 9811, 9812, 9814, 9815, 9816, 9817, 9818, 9821, 9822, 9823, 9832, 9833, 9843, 9858, 9995,
];

const ALLOWED_LATHE_G: &[i64] = &[
    0, 1, 2, 3, 4, 10, 15, 18, 20, 21, 28, 32, 33, 40, 41, 42, 50, 52, 53, 54, 55, 56, 57, 58, 59,
    65, 70, 71, 74, 76, 80, 84, 90, 91, 92, 96, 97, 98, 99,
];
const ALLOWED_LATHE_G_SUB: &[(i64, i64)] = &[(54, 1)];
const ALLOWED_LATHE_M: &[i64] = &[
    0, 1, 2, 3, 4, 5, 7, 8, 9, 10, 11, 21, 22, 29, 30, 31, 32, 33, 50, 51, 88, 89,
];

const ALLOWED_MILL3_G: &[i64] = &[
    0, 1, 2, 3, 4, 5, 10, 15, 17, 18, 19, 20, 21, 28, 30, 31, 40, 41, 42, 43, 49, 52, 53, 54, 55,
    56, 57, 58, 59, 64, 65, 68, 69, 70, 71, 73, 74, 80, 81, 82, 83, 84, 90, 91, 94, 95, 98, 99,
    130, 131, 187, 274, 284,
];
const ALLOWED_MILL3_G_SUB: &[(i64, i64)] = &[(5, 1), (38, 2), (54, 1)];
const ALLOWED_MILL3_M: &[i64] = &[
    0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 19, 29, 30, 50, 51, 53, 83, 84, 88, 89,
];

const ALLOWED_MILL5_G: &[i64] = &[
    0, 1, 2, 3, 4, 5, 10, 15, 17, 18, 19, 20, 21, 28, 30, 31, 40, 41, 42, 43, 49, 52, 53, 54,
    55, 56, 57, 58, 59, 64, 65, 68, 69, 71, 73, 74, 80, 81, 82, 83, 84, 90, 91, 93, 94, 95, 98,
    99, 130, 131, 169, 170, 187, 234, 254, 255, 274, 284,
];
const ALLOWED_MILL5_G_SUB: &[(i64, i64)] = &[
    (5, 1), (38, 2), (43, 4), (43, 5), (53, 1), (54, 1), (68, 2),
];
const ALLOWED_MILL5_M: &[i64] = &[
    0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 19, 29, 30, 50, 51, 53, 73, 80, 83, 84, 88, 89,
    146, 147, 150, 151, 248, 249, 298, 299,
];

const ALLOWED_MILLTURN_G: &[i64] = &[
    0, 1, 2, 3, 4, 10, 15, 17, 18, 19, 20, 21, 22, 28, 30, 32, 33, 40, 41, 42, 43, 49, 50, 52, 53,
    54, 55, 56, 57, 58, 59, 65, 68, 69, 70, 71, 73, 74, 76, 77, 80, 81, 82, 83, 84, 90, 91, 92, 94,
    95, 96, 97, 98, 99, 100, 112, 113, 130, 131, 140, 141, 274, 284,
];
const ALLOWED_MILLTURN_G_SUB: &[(i64, i64)] = &[
    (12, 1), (13, 1), (53, 1), (54, 1), (68, 2),
];
const ALLOWED_MILLTURN_M: &[i64] = &[
    0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 19, 21, 22, 29, 30, 31, 32, 33, 50, 51, 53,
    73, 84, 88, 89, 91, 109, 110, 146, 147, 150, 151, 189, 200, 202, 203, 204, 205, 207, 210, 212,
    248, 249, 303, 304, 305, 306, 307, 510, 511, 513,
];

fn find_forbidden_dialect_cmd(d: Mill3DialectKind, b: &ParsedBlock) -> Option<String> {
    match d {
        Mill3DialectKind::IsoGeneric => None,
        Mill3DialectKind::Siemens840d => {
            if b.oo88_on || b.oo88_off {
                Some("CALL OO88".into())
            } else if b.has_g_sub(43, 4) {
                Some("G43.4".into())
            } else if b.has_g_sub(43, 5) {
                Some("G43.5".into())
            } else if b.has_g_sub(68, 2) {
                Some("G68.2".into())
            } else {
                const BAD_G: &[i64] =
                    &[65, 43, 49, 69, 52, 28, 187, 234, 254, 255, 169, 170, 130, 131];
                b.g_codes
                    .iter()
                    .find(|g| BAD_G.contains(g))
                    .map(|g| format!("G{g}"))
            }
        }
        Mill3DialectKind::OkumaOsp => {
            if b.cycle800_on || b.cycle800_off {
                Some("CYCLE800".into())
            } else if b.traori_on {
                Some("TRAORI".into())
            } else if b.trafoof {
                Some("TRAFOOF".into())
            } else if b.supa {
                Some("SUPA".into())
            } else if b.has_g_sub(43, 4) {
                Some("G43.4".into())
            } else if b.has_g_sub(43, 5) {
                Some("G43.5".into())
            } else if b.has_g_sub(68, 2) {
                Some("G68.2".into())
            } else if b.has_g_sub(54, 1) {
                Some("G54.1".into())
            } else {
                const BAD_G: &[i64] =
                    &[54, 55, 57, 58, 59, 65, 43, 49, 52, 28, 234, 254, 255, 187];
                b.g_codes
                    .iter()
                    .find(|&&g| BAD_G.contains(&g) || (g == 56 && b.h.is_none()))
                    .map(|g| format!("G{g}"))
            }
        }
        Mill3DialectKind::HaasNgc => {
            if b.cycle800_on || b.cycle800_off {
                Some("CYCLE800".into())
            } else if b.traori_on {
                Some("TRAORI".into())
            } else if b.trafoof {
                Some("TRAFOOF".into())
            } else if b.supa {
                Some("SUPA".into())
            } else if b.oo88_on || b.oo88_off {
                Some("CALL OO88".into())
            } else if b.has_g_sub(68, 2) {
                Some("G68.2".into())
            } else if b.has_g_sub(43, 4) {
                Some("G43.4".into())
            } else if b.has_g_sub(43, 5) {
                Some("G43.5".into())
            } else {
                const BAD_G: &[i64] = &[169, 170, 130, 131];
                b.g_codes
                    .iter()
                    .find(|g| BAD_G.contains(g))
                    .map(|g| format!("G{g}"))
            }
        }
        Mill3DialectKind::FanucIso => {
            if b.cycle800_on || b.cycle800_off {
                Some("CYCLE800".into())
            } else if b.traori_on {
                Some("TRAORI".into())
            } else if b.trafoof {
                Some("TRAFOOF".into())
            } else if b.supa {
                Some("SUPA".into())
            } else if b.oo88_on || b.oo88_off {
                Some("CALL OO88".into())
            } else {
                const BAD_G: &[i64] = &[234, 254, 255, 187, 169, 170, 130, 131];
                b.g_codes
                    .iter()
                    .find(|g| BAD_G.contains(g))
                    .map(|g| format!("G{g}"))
            }
        }
    }
}

fn find_disallowed_command(
    allowed_g: &[i64],
    allowed_g_sub: &[(i64, i64)],
    allowed_m: &[i64],
    b: &ParsedBlock,
) -> Option<String> {
    if let Some(cmd) = b.unknown_cmds.first() {
        return Some(cmd.clone());
    }
    if let Some(&g) = b.g_codes.iter().find(|g| !allowed_g.contains(g)) {
        return Some(format!("G{g}"));
    }
    if let Some(&(maj, mn)) = b.g_sub_codes.iter().find(|gs| !allowed_g_sub.contains(gs)) {
        return Some(format!("G{maj}.{mn}"));
    }
    if let Some(&m) = b.m_codes.iter().find(|m| !allowed_m.contains(m)) {
        return Some(format!("M{m}"));
    }
    if b.has_g(65) {
        match b.p {
            Some(p) if ALLOWED_PROBE_MACRO_P.contains(&p) => {}
            Some(p) => return Some(format!("G65 P{p}")),
            None => return Some("G65 (missing P)".into()),
        }
    }
    None
}

fn find_segment_keep_out_collision<'a>(
    boxes: &'a [KeepOutBoxUm],
    x0: i64,
    y0: i64,
    z0: i64,
    x1: i64,
    y1: i64,
    z1: i64,
) -> Option<&'a str> {
    boxes
        .iter()
        .find(|b| b.segment_intersects(x0, y0, z0, x1, y1, z1))
        .map(|b| b.name.as_str())
}

fn find_arc_keep_out_collision<'a>(
    boxes: &'a [KeepOutBoxUm],
    x0: i64,
    y0: i64,
    z0: i64,
    x1: i64,
    y1: i64,
    z1: i64,
    i_off: i64,
    j_off: i64,
) -> Option<&'a str> {
    boxes
        .iter()
        .find(|b| b.arc_intersects(x0, y0, z0, x1, y1, z1, i_off, j_off))
        .map(|b| b.name.as_str())
}

fn find_holder_keep_out_collision<'a>(
    boxes: &'a [KeepOutBoxUm],
    tx: i64,
    ty: i64,
    tip_z: i64,
    holder_rad: i64,
    flute_len: i64,
) -> Option<&'a str> {
    boxes
        .iter()
        .find(|b| b.holder_intersects(tx, ty, tip_z, holder_rad, flute_len))
        .map(|b| b.name.as_str())
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum PlaneMode {
    G17XY,
    G18XZ,
    G19YZ,
}

fn last_plane_mode(g_codes: &[i64]) -> Option<PlaneMode> {
    for &g in g_codes.iter().rev() {
        match g {
            17 => return Some(PlaneMode::G17XY),
            18 => return Some(PlaneMode::G18XZ),
            19 => return Some(PlaneMode::G19YZ),
            _ => {}
        }
    }
    None
}

fn last_comp_mode(g_codes: &[i64]) -> Option<CompMode> {
    for &g in g_codes.iter().rev() {
        match g {
            40 => return Some(CompMode::OffG40),
            41 => return Some(CompMode::LeftG41),
            42 => return Some(CompMode::RightG42),
            _ => {}
        }
    }
    None
}

fn last_motion_mode(g_codes: &[i64]) -> Option<MotionMode> {
    for &g in g_codes.iter().rev() {
        match g {
            0 => return Some(MotionMode::Rapid),
            1 => return Some(MotionMode::Linear),
            2 => return Some(MotionMode::ArcCw),
            3 => return Some(MotionMode::ArcCcw),
            80 => return Some(MotionMode::CannedOff),
            _ => {}
        }
    }
    None
}

fn update_smoothing(cur: bool, b: &ParsedBlock) -> bool {
    if b.cycle832_off {
        false
    } else if b.cycle832_on {
        true
    } else if b.has_g_sub(5, 1) {
        b.q.unwrap_or(0) > 0
    } else if b.has_g(5) {
        b.p.unwrap_or(0) > 0
    } else if b.has_g(130) {
        false
    } else if b.has_g(131) {
        true
    } else if b.has_g(187) {
        b.p.is_some() || b.e.is_some()
    } else {
        cur
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum MotionMode {
    None,
    Rapid,
    Linear,
    ArcCw,
    ArcCcw,
    CannedOff,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum CompMode {
    OffG40,
    LeftG41,
    RightG42,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum CannedKind {
    None,
    Drill,
    Tap,
}

fn lathe_block_work_offset(b: &ParsedBlock) -> Option<i64> {
    for &g in b.g_codes.iter().rev() {
        if (54..=59).contains(&g) {
            return Some(g);
        }
    }
    if b.has_g(15) {
        b.h.map(|hv| 1000 + hv)
    } else {
        None
    }
}

#[derive(Debug, Clone)]
struct GateReject {
    line: usize,
    code: String,
    message: String,
}

fn in_cleared_bore(bores: &[(i64, i64)], cur_x: i64, next_x: i64, next_z: i64) -> bool {
    bores.iter().any(|&(bore_dia, bore_bot_z)| {
        cur_x < bore_dia && next_x < bore_dia && bore_bot_z <= next_z
    })
}

fn check_lathe_wasm(env: &LatheEnvelope, gcode: &str) -> Result<usize, GateReject> {
    let blocks = parse_gcode_blocks(gcode);
    let mut motion = MotionMode::None;
    let mut css_active = false;
    let mut spindle_running = false;
    let mut g50_clamped = false;
    let mut g50_rpm: i64 = 0;
    let mut tnrc = CompMode::OffG40;
    let mut cur_x: i64 = env.safe_x_um;
    let mut cur_z: i64 = env.safe_z_um;
    let mut at_home = true;
    let mut ended = false;
    let mut has_center_pilot = false;
    let mut pilot_depth_z: i64 = 0;
    let mut pending_id_cut: Option<(i64, i64)> = None;
    let mut cleared_bores: Vec<(i64, i64)> = Vec::new();
    let mut active_work_offset: Option<i64> = None;
    let mut has_cut_in_setup = false;
    let mut saw_m00_since_cut = false;

    for b in &blocks {
        if let Some(bad_cmd) =
            find_disallowed_command(ALLOWED_LATHE_G, ALLOWED_LATHE_G_SUB, ALLOWED_LATHE_M, b)
        {
            return Err(GateReject {
                line: b.line_no,
                code: format!("UNRECOGNIZED_COMMAND({bad_cmd})"),
                message: format!(
                    "Fail-closed gatekeeper rejected unrecognized/unverified lathe command '{bad_cmd}'."
                ),
            });
        }

        let is_end = b.has_m(30) || b.has_m(2);
        let is_home = b.has_g(28) || b.has_g(53) || b.has_g(30);
        let is_non_motion = is_end
            || is_home
            || b.has_g(4)
            || b.has_g(52)
            || b.has_g(65)
            || b.has_g(10)
            || b.has_m(0)
            || b.has_m(1)
            || b.t.is_some()
            || b.trans_on
            || b.trans_off;
        let is_thread_g92 = !is_non_motion && (b.has_g(92) || b.has_g(76));
        let is_peck_g74 = !is_non_motion && b.has_g(74) && b.z.is_some();
        let is_tap_g84 =
            !is_non_motion && (b.has_g(84) || b.siemens_tap_cycle || b.siemens_mcall_tap);
        let motion_mode0 = last_motion_mode(&b.g_codes).unwrap_or(motion);
        let is_std_motion = !is_non_motion
            && !b.has_g(92)
            && !b.has_g(76)
            && !b.has_g(74)
            && !b.has_g(84)
            && b.has_xyz()
            && matches!(
                motion_mode0,
                MotionMode::Rapid | MotionMode::Linear | MotionMode::ArcCw | MotionMode::ArcCcw
            );
        let blk_wo = lathe_block_work_offset(b);
        let wo_switch = match (active_work_offset, blk_wo) {
            (Some(old_w), Some(new_w)) => old_w != new_w,
            _ => false,
        };
        let is_cut_now = (is_std_motion
            && matches!(
                motion_mode0,
                MotionMode::Linear | MotionMode::ArcCw | MotionMode::ArcCcw
            ))
            || is_peck_g74
            || is_tap_g84
            || is_thread_g92;

        // 0b. Multi-setup flip-stop M00 & centerline tap-before-drill prerequisite
        if wo_switch && has_cut_in_setup && !(saw_m00_since_cut || b.has_m(0)) {
            return Err(GateReject {
                line: b.line_no,
                code: "MISSING_SETUP_FLIP_STOP".into(),
                message: "Multi-setup lathe work offset switched after cutting without intervening M00 operator flip/re-chuck stop.".into(),
            });
        }
        if is_tap_g84 && !has_center_pilot {
            return Err(GateReject {
                line: b.line_no,
                code: "TAP_WITHOUT_PRIOR_DRILL".into(),
                message: "Lathe centerline tapping cycle G84 commanded without a prior drilled centerline pilot hole.".into(),
            });
        }

        let next_active_wo = blk_wo.or(active_work_offset);
        let next_has_cut = if wo_switch {
            is_cut_now
        } else {
            has_cut_in_setup || is_cut_now
        };
        let next_saw_m00 = if wo_switch || is_cut_now {
            false
        } else if b.has_m(0) {
            true
        } else {
            saw_m00_since_cut
        };
        let base_has_pilot = if wo_switch { false } else { has_center_pilot };
        let base_pilot_z = if wo_switch { 0 } else { pilot_depth_z };
        let base_bores = if wo_switch {
            Vec::new()
        } else {
            cleared_bores
        };
        cleared_bores = base_bores;
        has_center_pilot = base_has_pilot;
        pilot_depth_z = base_pilot_z;
        if wo_switch {
            pending_id_cut = None;
        }
        active_work_offset = next_active_wo;
        has_cut_in_setup = next_has_cut;
        saw_m00_since_cut = next_saw_m00;

        if b.has_g(50) {
            match b.s {
                Some(rpm) if rpm > 0 && rpm <= env.max_rpm => {
                    g50_clamped = true;
                    g50_rpm = rpm;
                }
                Some(rpm) => {
                    return Err(GateReject {
                        line: b.line_no,
                        code: "INVALID_G50_MAX_RPM".into(),
                        message: format!(
                            "G50 S{rpm} is outside valid machine RPM range (1..{}).",
                            env.max_rpm
                        ),
                    });
                }
                None => {
                    return Err(GateReject {
                        line: b.line_no,
                        code: "INVALID_G50_MAX_RPM".into(),
                        message: "G50 spindle clamp block is missing a positive S<max_rpm> word.".into(),
                    });
                }
            }
        }
        if b.has_g(96) {
            if !g50_clamped || g50_rpm <= 0 || g50_rpm > env.max_rpm {
                return Err(GateReject {
                    line: b.line_no,
                    code: "CSS_G96_WITHOUT_G50_CLAMP".into(),
                    message: "Constant surface speed G96 activated without prior valid G50 S<max_rpm> clamp!".into(),
                });
            }
            css_active = true;
        } else if b.has_g(97) {
            css_active = false;
        }

        if b.has_g(92) || b.has_g(76) || b.has_g(84) {
            if css_active {
                return Err(GateReject {
                    line: b.line_no,
                    code: "SYNC_THREADING_IN_CSS_G96".into(),
                    message: "Synchronized threading/tapping cycle commanded in G96 CSS mode instead of G97 fixed RPM!".into(),
                });
            }
        }

        if b.t.is_some() && !b.has_g(65) {
            let safe_env = at_home || cur_x >= env.safe_x_um || cur_z >= env.safe_z_um;
            if !safe_env {
                return Err(GateReject {
                    line: b.line_no,
                    code: "UNSAFE_TURRET_INDEX_ENVELOPE".into(),
                    message: format!(
                        "Turret tool change T commanded inside unsafe envelope (X={cur_x}um, Z={cur_z}um)."
                    ),
                });
            }
            if tnrc != CompMode::OffG40 {
                return Err(GateReject {
                    line: b.line_no,
                    code: "TNRC_ACTIVE_AT_TOOL_CHANGE_OR_END".into(),
                    message: "Turret tool change T commanded while G41/G42 TNRC is still active (missing G40).".into(),
                });
            }
            pending_id_cut = None;
        }

        if b.has_m(30) || b.has_m(2) {
            if tnrc != CompMode::OffG40 {
                return Err(GateReject {
                    line: b.line_no,
                    code: "TNRC_ACTIVE_AT_TOOL_CHANGE_OR_END".into(),
                    message: "Program ended with G41/G42 TNRC still active (missing G40).".into(),
                });
            }
            if spindle_running {
                return Err(GateReject {
                    line: b.line_no,
                    code: "SPINDLE_RUNNING_AT_PROGRAM_END".into(),
                    message: "Program ended with lathe spindle still running (missing M05).".into(),
                });
            }
            pending_id_cut = None;
            ended = true;
        }

        if b.has_m(5) {
            spindle_running = false;
        } else if b.has_m(3) || b.has_m(4) {
            spindle_running = true;
        }

        if b.has_g(40) {
            tnrc = CompMode::OffG40;
        } else if b.has_g(41) {
            tnrc = CompMode::LeftG41;
        } else if b.has_g(42) {
            tnrc = CompMode::RightG42;
        }

        if is_home {
            at_home = true;
            cur_x = env.safe_x_um;
            cur_z = env.safe_z_um;
            pending_id_cut = None;
            continue;
        }

        let is_cycle = is_peck_g74 || is_tap_g84 || is_thread_g92;
        if b.has_g(0) {
            motion = MotionMode::Rapid;
        } else if b.has_g(1) || is_cycle {
            motion = MotionMode::Linear;
        } else if b.has_g(2) {
            motion = MotionMode::ArcCw;
        } else if b.has_g(3) {
            motion = MotionMode::ArcCcw;
        }

        if !is_non_motion && !b.has_g(50) && (b.x.is_some() || b.z.is_some()) {
            let nx = b.x.unwrap_or(cur_x);
            let nz = b.z.unwrap_or(cur_z);
            if !env.bounds.contains(nx, 0, nz) {
                return Err(GateReject {
                    line: b.line_no,
                    code: "AXIS_TRAVEL_LIMIT_EXCEEDED".into(),
                    message: format!("Lathe target (X={nx}um, Z={nz}um) exceeds machine travel limits."),
                });
            }
            if is_cycle {
                if nz <= env.chuck_jaw_z_um {
                    return Err(GateReject {
                        line: b.line_no,
                        code: "RAPID_INTO_CHUCK_KEEPOUT".into(),
                        message: format!(
                            "Cycle target Z={nz}um enters chuck jaw keep-out zone (Z <= {}um)!",
                            env.chuck_jaw_z_um
                        ),
                    });
                }
                if is_peck_g74 && nx == 0 && nz < env.stock_front_z_um {
                    has_center_pilot = true;
                    pilot_depth_z = pilot_depth_z.min(nz);
                }
                pending_id_cut = None;
            } else {
                if motion == MotionMode::Rapid {
                    if cur_z <= env.chuck_jaw_z_um || nz <= env.chuck_jaw_z_um {
                        return Err(GateReject {
                            line: b.line_no,
                            code: "RAPID_INTO_CHUCK_KEEPOUT".into(),
                            message: format!(
                                "Rapid G00 segment Z={cur_z}->{nz}um enters chuck jaw keep-out zone (Z <= {}um)!",
                                env.chuck_jaw_z_um
                            ),
                        });
                    }
                    if let Some(ko) =
                        find_segment_keep_out_collision(&env.keep_outs, cur_x, 0, cur_z, nx, 0, nz)
                    {
                        return Err(GateReject {
                            line: b.line_no,
                            code: format!("RAPID_INTO_KEEPOUT_BOX({ko})"),
                            message: format!(
                                "Rapid G00 3D segment (X={cur_x}um, Z={cur_z}um) -> (X={nx}um, Z={nz}um) intersects keep-out box '{ko}'."
                            ),
                        });
                    }
                    if nz < cur_z
                        && nz < env.stock_front_z_um
                        && !(cur_x >= env.stock_od_um && nx >= env.stock_od_um)
                        && !in_cleared_bore(&cleared_bores, cur_x, nx, nz)
                    {
                        return Err(GateReject {
                            line: b.line_no,
                            code: "RAPID_PLUNGE_INTO_UNCUT_STOCK".into(),
                            message: format!(
                                "Rapid G00 plunges axially into uncut bar stock (X={cur_x}->{nx}um < OD {}um, Z={cur_z}->{nz}um).",
                                env.stock_od_um
                            ),
                        });
                    }
                }
                let is_pilot_drill =
                    motion == MotionMode::Linear && nx == 0 && nz < env.stock_front_z_um;
                if is_pilot_drill {
                    has_center_pilot = true;
                    pilot_depth_z = pilot_depth_z.min(nz);
                }
                if let Some((cut_dia, cut_z)) = pending_id_cut {
                    if nx < cut_dia && cur_z < env.stock_front_z_um && nz <= cut_z + 1000 {
                        cleared_bores.push((cut_dia, cut_z));
                    }
                }
                let is_candidate_id_bore = has_center_pilot
                    && motion == MotionMode::Linear
                    && nx == cur_x
                    && nx > 0
                    && nx < env.stock_od_um
                    && nz < cur_z
                    && nz < env.stock_front_z_um
                    && nz >= pilot_depth_z
                    && (cur_z >= env.stock_front_z_um || cur_z >= pilot_depth_z);
                pending_id_cut = if is_candidate_id_bore {
                    Some((nx, nz))
                } else {
                    None
                };
                cur_x = nx;
                cur_z = nz;
                at_home = false;
            }
        } else if is_cycle {
            pending_id_cut = None;
        }
    }

    if !ended {
        return Err(GateReject {
            line: blocks.last().map(|b| b.line_no).unwrap_or(1),
            code: "MISSING_M30_PROGRAM_END".into(),
            message: "Lathe program does not contain a terminating M30/M02 block.".into(),
        });
    }
    Ok(blocks.len())
}

fn check_mill3_wasm(env: &Mill3Envelope, gcode: &str) -> Result<usize, GateReject> {
    let blocks = parse_gcode_blocks(gcode);
    let raw_lines: Vec<&str> = gcode.lines().collect();
    let mut motion = MotionMode::None;
    let mut is_abs = true;
    let mut plane_mode = PlaneMode::G17XY;
    let mut comp_mode = CompMode::OffG40;
    let mut smoothing_active = false;
    let mut spindle_on = false;
    let mut tlc_active = false;
    let mut g68_active = false;
    let mut trans_active = false;
    let mut canned_active = false;
    let mut canned_kind = CannedKind::None;
    let mut canned_z: i64 = 0;
    let mut canned_retract_z: i64 = env.retract_z_um;
    let mut siemens_mcall_kind = CannedKind::None;
    let mut siemens_mcall_z: i64 = 0;
    let mut drilled_holes: Vec<(i64, i64, i64)> = Vec::new();
    let mut z_at_home = false;
    let mut cur_x: i64 = 0;
    let mut cur_y: i64 = 0;
    let mut cur_z: i64 = env.retract_z_um;
    let mut deepest_cut_z: i64 = 0;
    let mut stage_deepest_cut_z: Vec<i64> = env
        .stage_surface
        .as_ref()
        .map(|s| s.stage_initial_z_um.clone())
        .unwrap_or_default();
    let mut ended = false;
    let mut stage_idx: usize = 0;

    for b in &blocks {
        // 0a. Per-dialect isolation (before generic fail-closed)
        if let Some(bad_cmd) = find_forbidden_dialect_cmd(env.dialect, b) {
            return Err(GateReject {
                line: b.line_no,
                code: format!("DIALECT_COMMAND_FORBIDDEN({bad_cmd})"),
                message: format!(
                    "Command '{bad_cmd}' is forbidden in the configured Mill3 controller dialect."
                ),
            });
        }
        // 0b. Fail-closed gatekeeper
        if let Some(bad_cmd) =
            find_disallowed_command(ALLOWED_MILL3_G, ALLOWED_MILL3_G_SUB, ALLOWED_MILL3_M, b)
        {
            return Err(GateReject {
                line: b.line_no,
                code: format!("UNRECOGNIZED_COMMAND({bad_cmd})"),
                message: format!(
                    "Fail-closed gatekeeper rejected unrecognized/unverified 3-axis command '{bad_cmd}'."
                ),
            });
        }

        // Compute post-step modal state (exact match to Lean `stepMill3`)
        let next_abs = if b.has_g(91) {
            false
        } else if b.has_g(90) {
            true
        } else {
            is_abs
        };
        let next_plane = last_plane_mode(&b.g_codes).unwrap_or(plane_mode);
        let next_comp = last_comp_mode(&b.g_codes).unwrap_or(comp_mode);
        let next_smoothing = update_smoothing(smoothing_active, b);
        let next_g68 = if b.has_g(69) {
            false
        } else if b.has_g(68) {
            true
        } else {
            g68_active
        };
        let next_trans = if b.trans_off {
            false
        } else if b.trans_on {
            true
        } else {
            trans_active
        };
        let next_spindle = if b.has_m(5) {
            false
        } else if b.has_m(3) || b.has_m(4) || b.has_m(29) {
            true
        } else {
            spindle_on
        };
        let next_tlc_base = if b.has_m(6) || b.has_g(49) || (b.supa && b.d == Some(0)) {
            false
        } else if (b.has_g(43) && b.h.unwrap_or(0) > 0) || b.has_g(56) {
            true
        } else if b.d.is_some()
            && b.g_codes.is_empty()
            && b.m_codes.is_empty()
            && !b.has_xyz()
        {
            b.d != Some(0)
        } else {
            tlc_active
        };

        if b.has_m(0) && !env.stage_keep_outs.is_empty() {
            let line_txt = raw_lines
                .get(b.line_no.saturating_sub(1))
                .copied()
                .unwrap_or("")
                .to_ascii_uppercase();
            if (line_txt.contains("CLAMP") || line_txt.contains("STAGE"))
                && stage_idx + 1 < env.stage_keep_outs.len()
            {
                stage_idx += 1;
            }
        }

        let is_end = b.has_m(30) || b.has_m(2);
        let is_home = b.has_g(28) || b.has_g(53) || b.has_g(30) || b.supa;
        let is_non_motion = is_end
            || is_home
            || b.has_g(4)
            || b.has_g(5)
            || b.has_g(10)
            || (b.has_g(43) && !b.has_xyz())
            || b.has_g(52)
            || b.has_g(65)
            || b.has_g(68)
            || b.has_g(69)
            || b.has_m(0)
            || b.has_m(1)
            || b.has_m(6)
            || b.trans_on
            || b.trans_off
            || b.cycle800_on
            || b.cycle800_off
            || b.traori_on
            || b.trafoof
            || b.oo88_on
            || b.oo88_off
            || b.siemens_mcall_drill
            || b.siemens_mcall_tap
            || b.siemens_mcall_off;

        let is_drill_start =
            !is_non_motion && (b.has_g(81) || b.has_g(82) || b.has_g(83) || b.has_g(73));
        let is_iso_tap_start =
            !is_non_motion && (b.has_g(84) || b.has_g(74) || b.has_g(284) || b.has_g(274));
        let is_canned_start = is_drill_start || is_iso_tap_start;
        let is_canned_cont = !is_non_motion
            && !is_canned_start
            && !b.has_g(80)
            && !b.has_motion_g()
            && canned_active
            && b.has_xyz();
        let next_canned_base = if b.has_g(80) || b.has_m(6) {
            false
        } else if is_canned_start {
            true
        } else {
            canned_active
        };
        let next_canned_kind = if b.has_g(80) || b.has_m(6) {
            CannedKind::None
        } else if is_drill_start {
            CannedKind::Drill
        } else if is_iso_tap_start {
            CannedKind::Tap
        } else {
            canned_kind
        };
        let (next_mcall_kind, next_mcall_z) = if b.siemens_mcall_off || b.has_m(6) || is_end {
            (CannedKind::None, siemens_mcall_z)
        } else if b.siemens_mcall_drill {
            (CannedKind::Drill, b.siemens_cycle_depth.unwrap_or(cur_z))
        } else if b.siemens_mcall_tap {
            (CannedKind::Tap, b.siemens_cycle_depth.unwrap_or(cur_z))
        } else {
            (siemens_mcall_kind, siemens_mcall_z)
        };
        let eff_motion = last_motion_mode(&b.g_codes).unwrap_or(motion);
        let is_std_motion = !is_non_motion
            && !is_canned_start
            && !is_canned_cont
            && b.has_xyz()
            && matches!(
                eff_motion,
                MotionMode::Rapid | MotionMode::Linear | MotionMode::ArcCw | MotionMode::ArcCcw
            );
        let is_rapid = is_std_motion && eff_motion == MotionMode::Rapid;
        let is_cut = is_std_motion
            && matches!(
                eff_motion,
                MotionMode::Linear | MotionMode::ArcCw | MotionMode::ArcCcw
            );
        let is_tap_block = (!is_non_motion
            && (b.has_g(84) || b.has_g(74) || b.has_g(284) || b.has_g(274) || b.siemens_tap_cycle))
            || b.siemens_mcall_tap;
        let is_siemens_mcall_hole = !is_non_motion && !is_canned_start && b.has_xy();
        let is_arc_ij = !is_non_motion
            && !is_canned_start
            && !is_canned_cont
            && matches!(eff_motion, MotionMode::ArcCw | MotionMode::ArcCcw)
            && next_plane == PlaneMode::G17XY
            && b.has_ij();
        let is_arc_for_comp = b.has_g(2)
            || b.has_g(3)
            || (matches!(eff_motion, MotionMode::ArcCw | MotionMode::ArcCcw)
                && (b.has_xyz() || b.has_ij()));

        let (tx, ty, tz) = if next_abs {
            (
                b.x.unwrap_or(cur_x),
                b.y.unwrap_or(cur_y),
                b.z.unwrap_or(cur_z),
            )
        } else {
            (
                cur_x + b.x.unwrap_or(0),
                cur_y + b.y.unwrap_or(0),
                cur_z + b.z.unwrap_or(0),
            )
        };

        // Compute post-step position & flags matching `stepMill3`
        let (post_motion, post_tlc, post_canned, post_canned_z, post_canned_ret_z, post_z_home, post_x, post_y, post_z, post_deepest, post_ended) =
            if is_end {
                (eff_motion, next_tlc_base, next_canned_base, canned_z, canned_retract_z, z_at_home, cur_x, cur_y, cur_z, deepest_cut_z, true)
            } else if is_home {
                let z_home_p = if b.z.is_some() || b.has_g(30) || b.supa {
                    true
                } else {
                    z_at_home
                };
                let cur_z_p = if b.z.is_some() || b.has_g(30) || b.supa {
                    env.retract_z_um
                } else {
                    cur_z
                };
                (eff_motion, next_tlc_base, next_canned_base, canned_z, canned_retract_z, z_home_p, cur_x, cur_y, cur_z_p, deepest_cut_z, ended)
            } else if b.has_m(6) {
                (MotionMode::None, false, next_canned_base, canned_z, canned_retract_z, z_at_home, cur_x, cur_y, cur_z, deepest_cut_z, ended)
            } else if is_canned_start {
                let ret_z = if b.has_g(98) { cur_z } else { b.r.unwrap_or(cur_z) };
                (eff_motion, next_tlc_base, true, tz, ret_z, false, tx, ty, ret_z, deepest_cut_z.min(tz), ended)
            } else if is_canned_cont {
                (eff_motion, next_tlc_base, true, canned_z, canned_retract_z, false, tx, ty, canned_retract_z, deepest_cut_z.min(canned_z), ended)
            } else if is_std_motion {
                let z_home_p = if b.z.is_some() { false } else { z_at_home };
                let deepest_p = if is_cut { deepest_cut_z.min(tz) } else { deepest_cut_z };
                (eff_motion, next_tlc_base, next_canned_base, canned_z, canned_retract_z, z_home_p, tx, ty, tz, deepest_p, ended)
            } else {
                (eff_motion, next_tlc_base, next_canned_base, canned_z, canned_retract_z, z_at_home, cur_x, cur_y, cur_z, deepest_cut_z, ended)
            };

        // 0b. Cutter comp, rigid tapping / smoothing exclusion, arc consistency/keep-out, holder clearance
        if b.has_comp_g() && is_arc_for_comp {
            return Err(GateReject {
                line: b.line_no,
                code: "COMP_ON_ARC_MOVE".into(),
                message: "Cutter compensation G40/G41/G42 cannot be activated or cancelled on a circular arc (G02/G03).".into(),
            });
        }
        if b.has_m(6) && (comp_mode != CompMode::OffG40 || next_comp != CompMode::OffG40) {
            return Err(GateReject {
                line: b.line_no,
                code: "COMP_ACTIVE_AT_TOOL_CHANGE_OR_END".into(),
                message: "Cutter compensation G41/G42 still active at tool change M06 (cancel with G40 first).".into(),
            });
        }
        if is_end && next_comp != CompMode::OffG40 {
            return Err(GateReject {
                line: b.line_no,
                code: "COMP_ACTIVE_AT_TOOL_CHANGE_OR_END".into(),
                message: "Cutter compensation G41/G42 still active at program end (cancel with G40 first).".into(),
            });
        }
        if is_tap_block
            && (smoothing_active
                || next_smoothing
                || comp_mode != CompMode::OffG40
                || next_comp != CompMode::OffG40)
        {
            return Err(GateReject {
                line: b.line_no,
                code: "TAPPING_MODAL_CONFLICT".into(),
                message: "Rigid tapping (G84/G74/G284/G274) commanded while high-speed smoothing or G41/G42 cutter comp is active.".into(),
            });
        }

        // Tap-before-drill prerequisite (Mill3)
        if is_iso_tap_start && !has_prior_drilled_hole(&drilled_holes, tx, ty, tz) {
            return Err(GateReject {
                line: b.line_no,
                code: "TAP_WITHOUT_PRIOR_DRILL".into(),
                message: format!(
                    "Rigid tapping cycle at ({tx}um, {ty}um, Z={tz}um) has no matching prior drilled hole within 0.5mm."
                ),
            });
        }
        if is_canned_cont
            && canned_kind == CannedKind::Tap
            && !has_prior_drilled_hole(&drilled_holes, tx, ty, canned_z)
        {
            return Err(GateReject {
                line: b.line_no,
                code: "TAP_WITHOUT_PRIOR_DRILL".into(),
                message: format!(
                    "Modal tapping hole at ({tx}um, {ty}um, Z={canned_z}um) has no matching prior drilled hole within 0.5mm."
                ),
            });
        }
        if !is_non_motion
            && b.siemens_tap_cycle
            && !b.siemens_mcall_tap
            && !has_prior_drilled_hole(
                &drilled_holes,
                cur_x,
                cur_y,
                b.siemens_cycle_depth.unwrap_or(cur_z),
            )
        {
            return Err(GateReject {
                line: b.line_no,
                code: "TAP_WITHOUT_PRIOR_DRILL".into(),
                message: format!(
                    "Siemens CYCLE84 tapping at ({cur_x}um, {cur_y}um) has no matching prior drilled hole within 0.5mm."
                ),
            });
        }
        if siemens_mcall_kind == CannedKind::Tap
            && is_siemens_mcall_hole
            && !has_prior_drilled_hole(&drilled_holes, tx, ty, siemens_mcall_z)
        {
            return Err(GateReject {
                line: b.line_no,
                code: "TAP_WITHOUT_PRIOR_DRILL".into(),
                message: format!(
                    "Siemens MCALL CYCLE84 tapping hole at ({tx}um, {ty}um, Z={siemens_mcall_z}um) has no matching prior drilled hole within 0.5mm."
                ),
            });
        }

        // Siemens TRANS local datum shift cancellation guard
        if b.has_m(6) && (trans_active || next_trans) {
            return Err(GateReject {
                line: b.line_no,
                code: "TRANS_ACTIVE_AT_TOOL_CHANGE_OR_END".into(),
                message: "Siemens TRANS local datum shift still active at tool change M06 (cancel with bare TRANS first).".into(),
            });
        }
        if is_end && (trans_active || next_trans) {
            return Err(GateReject {
                line: b.line_no,
                code: "TRANS_ACTIVE_AT_TOOL_CHANGE_OR_END".into(),
                message: "Siemens TRANS local datum shift still active at program end M30/M02 (cancel with bare TRANS first).".into(),
            });
        }

        let active_keep_outs = env
            .stage_keep_outs
            .get(stage_idx)
            .map(Vec::as_slice)
            .unwrap_or(&env.keep_outs);

        if is_arc_ij {
            let i_off = b.i.unwrap_or(0);
            let j_off = b.j.unwrap_or(0);
            if !arc_consistent_int(cur_x, cur_y, tx, ty, i_off, j_off, ARC_CONSISTENCY_TOL_UM) {
                return Err(GateReject {
                    line: b.line_no,
                    code: "ARC_GEOMETRY_INCONSISTENT".into(),
                    message: format!(
                        "Arc G02/G03 geometry inconsistent: start ({cur_x},{cur_y}) -> end ({tx},{ty}) with I={i_off}, J={j_off} exceeds {ARC_CONSISTENCY_TOL_UM}um radial tolerance."
                    ),
                });
            }
            if tz == cur_z && degenerate_arc_int(cur_x, cur_y, tx, ty, i_off, j_off) {
                return Err(GateReject {
                    line: b.line_no,
                    code: "DEGENERATE_FULL_CIRCLE_ARC".into(),
                    message: format!(
                        "Degenerate near-zero-chord non-helical G02/G03 arc ({cur_x},{cur_y}) -> ({tx},{ty}) with I={i_off}, J={j_off} risks unintended 360-deg full-circle gouge."
                    ),
                });
            }
            if let Some(ko) = find_arc_keep_out_collision(
                active_keep_outs,
                cur_x,
                cur_y,
                cur_z,
                tx,
                ty,
                tz,
                i_off,
                j_off,
            ) {
                return Err(GateReject {
                    line: b.line_no,
                    code: format!("ARC_INTO_KEEPOUT_BOX({ko})"),
                    message: format!(
                        "Swept arc G02/G03 from ({cur_x}um,{cur_y}um,{cur_z}um) to ({tx}um,{ty}um,{tz}um) intersects keep-out box '{ko}'."
                    ),
                });
            }
        }

        if env.holder_rad_um > 0 && env.flute_len_um > 0 {
            if is_std_motion {
                if let Some(ko) = find_holder_keep_out_collision(
                    active_keep_outs,
                    post_x,
                    post_y,
                    post_z,
                    env.holder_rad_um,
                    env.flute_len_um,
                ) {
                    return Err(GateReject {
                        line: b.line_no,
                        code: format!("HOLDER_INTO_KEEPOUT_BOX({ko})"),
                        message: format!(
                            "Tool holder (R={}um above flute_len={}um) at motion ({post_x}um,{post_y}um,{post_z}um) clips keep-out box '{ko}'.",
                            env.holder_rad_um, env.flute_len_um
                        ),
                    });
                }
            }
            if is_canned_start {
                if let Some(ko) = find_holder_keep_out_collision(
                    active_keep_outs,
                    tx,
                    ty,
                    tz,
                    env.holder_rad_um,
                    env.flute_len_um,
                ) {
                    return Err(GateReject {
                        line: b.line_no,
                        code: format!("HOLDER_INTO_KEEPOUT_BOX({ko})"),
                        message: format!(
                            "Tool holder (R={}um above flute_len={}um) at canned cycle ({tx}um,{ty}um,{tz}um) clips keep-out box '{ko}'.",
                            env.holder_rad_um, env.flute_len_um
                        ),
                    });
                }
            }
            if is_canned_cont {
                if let Some(ko) = find_holder_keep_out_collision(
                    active_keep_outs,
                    post_x,
                    post_y,
                    canned_z,
                    env.holder_rad_um,
                    env.flute_len_um,
                ) {
                    return Err(GateReject {
                        line: b.line_no,
                        code: format!("HOLDER_INTO_KEEPOUT_BOX({ko})"),
                        message: format!(
                            "Tool holder (R={}um above flute_len={}um) at modal hole ({post_x}um,{post_y}um,{canned_z}um) clips keep-out box '{ko}'.",
                            env.holder_rad_um, env.flute_len_um
                        ),
                    });
                }
            }
        }

        // 1. Tool change M06 safety
        if b.has_m(6) {
            if g68_active || next_g68 {
                return Err(GateReject {
                    line: b.line_no,
                    code: "G68_ROTATION_LEAKED_ACROSS_M06".into(),
                    message: "Coordinate rotation G68 active during tool change M06 (cancel with G69 before M06).".into(),
                });
            }
            if !z_at_home {
                return Err(GateReject {
                    line: b.line_no,
                    code: "TOOL_CHANGE_WITHOUT_Z_HOME".into(),
                    message: "Tool change M06 commanded without preceding safe Z home retract (G91 G28 Z0 / G53 Z0).".into(),
                });
            }
        }

        // 2. Program end safety (M30 / M02)
        if is_end {
            if next_g68 {
                return Err(GateReject {
                    line: b.line_no,
                    code: "G68_ROTATION_ACTIVE_AT_M30".into(),
                    message: "Active G68 coordinate rotation was not cancelled with G69 before program end.".into(),
                });
            }
            if next_spindle {
                return Err(GateReject {
                    line: b.line_no,
                    code: "SPINDLE_RUNNING_AT_PROGRAM_END".into(),
                    message: "Spindle was not stopped with M05 before program end.".into(),
                });
            }
            if post_canned {
                return Err(GateReject {
                    line: b.line_no,
                    code: "CANNED_CYCLE_ACTIVE_AT_END".into(),
                    message: "Canned cycle G81/G82/G83/G84 was not cancelled with G80 before program end.".into(),
                });
            }
        }

        // 3. Canned cycle start & modal hole continuation checks
        let is_any_canned = is_canned_start || is_canned_cont;
        if is_any_canned {
            if !next_abs {
                return Err(GateReject {
                    line: b.line_no,
                    code: "MOTION_IN_INCREMENTAL_G91".into(),
                    message: "Canned cycle G81/G82/G83/G84 executed in incremental G91 mode (restore G90).".into(),
                });
            }
            if !post_tlc {
                return Err(GateReject {
                    line: b.line_no,
                    code: "CUTTING_WITHOUT_G43_TLC".into(),
                    message: "Canned cycle G81/G82/G83/G84 executed without active G43 H.. tool length compensation.".into(),
                });
            }
            if !next_spindle {
                return Err(GateReject {
                    line: b.line_no,
                    code: "CUTTING_WITH_SPINDLE_STOPPED".into(),
                    message: "Canned cycle G81/G82/G83/G84 executed while spindle is stopped.".into(),
                });
            }
        }
        if is_canned_start && (!env.bounds.contains(tx, ty, tz) || !env.bounds.contains(post_x, post_y, post_z)) {
            return Err(GateReject {
                line: b.line_no,
                code: "AXIS_TRAVEL_LIMIT_EXCEEDED".into(),
                message: format!("Canned cycle target ({tx}um, {ty}um, {tz}um) exceeds VMC axis travel limits."),
            });
        }
        if is_canned_cont && (!env.bounds.contains(post_x, post_y, canned_z) || !env.bounds.contains(post_x, post_y, post_z)) {
            return Err(GateReject {
                line: b.line_no,
                code: "AXIS_TRAVEL_LIMIT_EXCEEDED".into(),
                message: format!("Modal canned hole target ({post_x}um, {post_y}um, {canned_z}um) exceeds VMC axis travel limits."),
            });
        }

        // 4. Standard motion (G00 / G01 / G02 / G03)
        if is_std_motion {
            if !next_abs {
                return Err(GateReject {
                    line: b.line_no,
                    code: "MOTION_IN_INCREMENTAL_G91".into(),
                    message: "Motion executed in incremental G91 mode (restore G90 after G28).".into(),
                });
            }
            if !env.bounds.contains(post_x, post_y, post_z) {
                return Err(GateReject {
                    line: b.line_no,
                    code: "AXIS_TRAVEL_LIMIT_EXCEEDED".into(),
                    message: format!("Motion target ({post_x}um, {post_y}um, {post_z}um) exceeds VMC axis travel limits."),
                });
            }
            if is_cut {
                if !post_tlc {
                    return Err(GateReject {
                        line: b.line_no,
                        code: "CUTTING_WITHOUT_G43_TLC".into(),
                        message: "Cutting move executed without active G43 H.. tool length compensation.".into(),
                    });
                }
                if !next_spindle {
                    return Err(GateReject {
                        line: b.line_no,
                        code: "CUTTING_WITH_SPINDLE_STOPPED".into(),
                        message: "Cutting move executed while spindle is stopped.".into(),
                    });
                }
            }
        }

        // 5. Swept-path 3D rapid G00 safety
        if is_rapid {
            if cur_z <= env.vise_z_um || post_z <= env.vise_z_um {
                return Err(GateReject {
                    line: b.line_no,
                    code: "RAPID_INTO_VISE_FLOOR".into(),
                    message: format!(
                        "Rapid G00 segment Z={cur_z}->{post_z}um enters vise/table keep-out floor (Z <= {}um).",
                        env.vise_z_um
                    ),
                });
            }
            let active_keep_outs = env
                .stage_keep_outs
                .get(stage_idx)
                .map(Vec::as_slice)
                .unwrap_or(&env.keep_outs);
            if let Some(ko) = find_segment_keep_out_collision(
                active_keep_outs,
                cur_x,
                cur_y,
                cur_z,
                post_x,
                post_y,
                post_z,
            ) {
                return Err(GateReject {
                    line: b.line_no,
                    code: format!("RAPID_INTO_KEEPOUT_BOX({ko})"),
                    message: format!(
                        "Rapid G00 3D segment ({cur_x}um, {cur_y}um, {cur_z}um) -> ({post_x}um, {post_y}um, {post_z}um) intersects keep-out box '{ko}'."
                    ),
                });
            }
            let lateral_move = post_x != cur_x || post_y != cur_y;
            let active_clearance_z_um = if env.stage_surface.is_some() && !stage_deepest_cut_z.is_empty() {
                let max_rem_z = stage_deepest_cut_z.iter().copied().max().unwrap_or(0).max(0);
                (max_rem_z + env.base_clearance_z_um).min(env.retract_z_um)
            } else {
                env.clearance_z_um
            };
            if lateral_move && (cur_z < active_clearance_z_um || post_z < active_clearance_z_um) {
                return Err(GateReject {
                    line: b.line_no,
                    code: "RAPID_LATERAL_BELOW_CLEARANCE".into(),
                    message: format!(
                        "Lateral rapid G00 XY traverse below clearance plane Z={}um (Z={cur_z}->{post_z}um).",
                        active_clearance_z_um
                    ),
                });
            }
            if post_z < cur_z {
                if let Some(ref surf) = env.stage_surface {
                    if !surf.is_open_air(post_x, post_y) {
                        let s_owner = surf.nearest_stage_index(post_x, post_y);
                        let local_cleared_z = stage_deepest_cut_z
                            .get(s_owner)
                            .copied()
                            .unwrap_or(deepest_cut_z);
                        if post_z < local_cleared_z + env.plunge_margin_z_um {
                            return Err(GateReject {
                                line: b.line_no,
                                code: "RAPID_PLUNGE_INTO_UNCUT_STOCK".into(),
                                message: format!(
                                    "Rapid G00 plunges to Z={post_z}um below stage {} cleared surface + margin ({}um).",
                                    s_owner + 1,
                                    local_cleared_z + env.plunge_margin_z_um
                                ),
                            });
                        }
                    }
                } else if post_z < deepest_cut_z + env.plunge_margin_z_um {
                    return Err(GateReject {
                        line: b.line_no,
                        code: "RAPID_PLUNGE_INTO_UNCUT_STOCK".into(),
                        message: format!(
                            "Rapid G00 plunges to Z={post_z}um below cleared depth + margin ({}um).",
                            deepest_cut_z + env.plunge_margin_z_um
                        ),
                    });
                }
            }
        }

        // Track per-stage cleared Z surface across cutting moves when stage_surface is active
        if let Some(ref surf) = env.stage_surface {
            if !is_end && !is_home && !b.has_m(6) {
                let cut_z_opt = if is_canned_start {
                    Some(tz)
                } else if is_canned_cont {
                    Some(canned_z)
                } else if is_cut {
                    Some(tz)
                } else {
                    None
                };
                if let Some(cz) = cut_z_opt {
                    // Sample 5 points along the XY move so full-width passes spanning open air -> stock -> open air
                    // update every stage region they sweep across.
                    for k in 0..=4 {
                        let sx_um = cur_x + ((tx - cur_x) * k) / 4;
                        let sy_um = cur_y + ((ty - cur_y) * k) / 4;
                        if !surf.is_open_air(sx_um, sy_um) {
                            let s_owner = surf.nearest_stage_index(sx_um, sy_um);
                            if let Some(entry) = stage_deepest_cut_z.get_mut(s_owner) {
                                if cz < *entry {
                                    *entry = cz;
                                }
                            }
                        }
                    }
                }
            }
        }

        // Record drilled holes (matching `stepMill3` branches 1:1)
        if !is_end && !is_home && !b.has_m(6) {
            if is_canned_start {
                if is_drill_start {
                    drilled_holes.push((tx, ty, tz));
                }
            } else if is_canned_cont {
                if canned_kind == CannedKind::Drill {
                    drilled_holes.push((tx, ty, canned_z));
                }
            } else if is_std_motion {
                if siemens_mcall_kind == CannedKind::Drill && is_siemens_mcall_hole {
                    drilled_holes.push((tx, ty, siemens_mcall_z));
                }
            } else if !is_non_motion && b.siemens_drill_cycle && !b.siemens_mcall_drill {
                drilled_holes.push((cur_x, cur_y, b.siemens_cycle_depth.unwrap_or(cur_z)));
            } else if siemens_mcall_kind == CannedKind::Drill && is_siemens_mcall_hole {
                drilled_holes.push((tx, ty, siemens_mcall_z));
            }
        }

        // Commit state transition
        motion = post_motion;
        is_abs = next_abs;
        plane_mode = next_plane;
        comp_mode = next_comp;
        smoothing_active = next_smoothing;
        spindle_on = next_spindle;
        tlc_active = post_tlc;
        g68_active = next_g68;
        trans_active = next_trans;
        canned_active = post_canned;
        canned_kind = next_canned_kind;
        canned_z = post_canned_z;
        canned_retract_z = post_canned_ret_z;
        siemens_mcall_kind = next_mcall_kind;
        siemens_mcall_z = next_mcall_z;
        z_at_home = post_z_home;
        cur_x = post_x;
        cur_y = post_y;
        cur_z = post_z;
        deepest_cut_z = post_deepest;
        ended = post_ended;
    }

    if !ended {
        return Err(GateReject {
            line: blocks.last().map(|b| b.line_no).unwrap_or(1),
            code: "MISSING_M30_PROGRAM_END".into(),
            message: "Mill3 program does not contain a terminating M30/M02 block.".into(),
        });
    }
    Ok(blocks.len())
}

fn check_mill5_wasm(env: &Mill5Envelope, gcode: &str) -> Result<usize, GateReject> {
    let blocks = parse_gcode_blocks(gcode);
    let d = env.dialect;
    let mut motion = MotionMode::None;
    let mut is_abs = true;
    let mut plane_mode = PlaneMode::G17XY;
    let mut comp_mode = CompMode::OffG40;
    let mut smoothing_active = false;
    let mut spindle_on = false;
    let mut tlc_active = false;
    let mut twp_active = false;
    let mut trans_active = false;
    let mut rtcp_active = false;
    let mut g93_active = false;
    let mut canned_active = false;
    let mut canned_kind = CannedKind::None;
    let mut canned_z: i64 = 0;
    let mut siemens_mcall_kind = CannedKind::None;
    let mut siemens_mcall_z: i64 = 0;
    let mut z_at_home = false;
    let mut cur_x: i64 = 0;
    let mut cur_y: i64 = 0;
    let mut cur_z: i64 = 0;
    let mut cur_a: i64 = 0;
    let mut cur_b: i64 = 0;
    let mut cur_c: i64 = 0;
    let mut plane_a: i64 = 0;
    let mut plane_b: i64 = 0;
    let mut plane_c: i64 = 0;
    let mut drilled_holes: Vec<(i64, i64, i64, i64, i64, i64)> = Vec::new();
    let mut ended = false;

    for b in &blocks {
        if let Some(bad_cmd) =
            find_disallowed_command(ALLOWED_MILL5_G, ALLOWED_MILL5_G_SUB, ALLOWED_MILL5_M, b)
        {
            return Err(GateReject {
                line: b.line_no,
                code: format!("UNRECOGNIZED_COMMAND({bad_cmd})"),
                message: format!(
                    "Fail-closed gatekeeper rejected unrecognized/unverified 5-axis command '{bad_cmd}'."
                ),
            });
        }
        // Per-dialect isolation
        if let Some(bad_cmd) = find_forbidden_dialect_cmd(d.to_mill3_dialect(), b) {
            return Err(GateReject {
                line: b.line_no,
                code: format!("DIALECT_COMMAND_FORBIDDEN({bad_cmd})"),
                message: format!(
                    "5-axis command '{bad_cmd}' is forbidden in the configured controller dialect."
                ),
            });
        }
        // Active rotary-axis kinematic mask (exempts CYCLE800 / CALL OO88 Euler slots)
        if !b.cycle800_on && !b.oo88_on {
            if !env.allow_a && b.a.is_some() {
                return Err(GateReject {
                    line: b.line_no,
                    code: "FORBIDDEN_ROTARY_AXIS(A)".into(),
                    message: "Rotary axis word 'A' is forbidden by the configured 5-axis machine kinematic mask (--forbid-a).".into(),
                });
            }
            if !env.allow_b && b.b.is_some() {
                return Err(GateReject {
                    line: b.line_no,
                    code: "FORBIDDEN_ROTARY_AXIS(B)".into(),
                    message: "Rotary axis word 'B' is forbidden by the configured 5-axis machine kinematic mask (--forbid-b).".into(),
                });
            }
            if !env.allow_c && b.c.is_some() {
                return Err(GateReject {
                    line: b.line_no,
                    code: "FORBIDDEN_ROTARY_AXIS(C)".into(),
                    message: "Rotary axis word 'C' is forbidden by the configured 5-axis machine kinematic mask (--forbid-c).".into(),
                });
            }
        }
        let is_prog_end = b.has_m(30) || (d == Mill5DialectKind::OkumaOsp && b.has_m(2));
        let is_home = b.has_g(28)
            || (d != Mill5DialectKind::OkumaOsp && b.has_g(53))
            || b.supa
            || (d == Mill5DialectKind::OkumaOsp && b.has_g(30));
        let is_z_home = (b.has_g(28) && b.z.is_some())
            || (d != Mill5DialectKind::OkumaOsp && b.has_g(53) && b.z.is_some())
            || (b.supa && b.z.is_some())
            || (d == Mill5DialectKind::OkumaOsp && b.has_g(30));
        let is_drill_m5 = b.is_drill_cycle();
        let is_iso_tap_m5 = b.is_iso_tap_cycle();
        let is_canned_m5 = b.is_canned_cycle_m5();
        let is_motion = !is_home
            && !b.is_twp_on_m5()
            && !b.is_twp_off_m5()
            && !b.has_m(6)
            && !is_prog_end
            && !b.has_g_sub(53, 1)
            && !b.trans_on
            && !b.trans_off
            && !b.siemens_mcall_drill
            && !b.siemens_mcall_tap
            && !b.siemens_mcall_off
            && (b.has_xyz() || b.has_rot_abc() || is_canned_m5 || b.siemens_cycle);
        let is_siemens_mcall_hole = !is_home
            && !b.is_twp_on_m5()
            && !b.is_twp_off_m5()
            && !b.has_m(6)
            && !is_prog_end
            && !b.has_g_sub(53, 1)
            && !b.trans_on
            && !b.trans_off
            && !b.siemens_mcall_drill
            && !b.siemens_mcall_tap
            && !b.siemens_mcall_off
            && !is_canned_m5
            && b.has_xy();
        let next_trans = if b.trans_off {
            false
        } else if b.trans_on {
            true
        } else {
            trans_active
        };

        let next_motion = if b.has_g(80) {
            MotionMode::CannedOff
        } else if b.has_g(0) {
            MotionMode::Rapid
        } else if b.has_g(1) {
            MotionMode::Linear
        } else if b.has_g(2) {
            MotionMode::ArcCw
        } else if b.has_g(3) {
            MotionMode::ArcCcw
        } else {
            motion
        };
        let next_abs = if b.has_g(90) {
            true
        } else if b.has_g(91) {
            false
        } else {
            is_abs
        };
        let next_plane = last_plane_mode(&b.g_codes).unwrap_or(plane_mode);
        let next_comp = last_comp_mode(&b.g_codes).unwrap_or(comp_mode);
        let next_smoothing = update_smoothing(smoothing_active, b);
        let nx = b.x.unwrap_or(cur_x);
        let ny = b.y.unwrap_or(cur_y);
        let nz = b.z.unwrap_or(cur_z);
        let na = b.a.unwrap_or(cur_a);
        let nb = b.b.unwrap_or(cur_b);
        let nc = b.c.unwrap_or(cur_c);
        let safe_retract = z_at_home || cur_z >= env.safe_rotary_z_um;

        // 1. Haas DWO guard
        if d == Mill5DialectKind::HaasNgc && twp_active {
            if b.has_g(53) || b.has_g(28) || b.has_g(52) {
                return Err(GateReject {
                    line: b.line_no,
                    code: "HAAS_MACHINE_MOVE_DURING_G254_DWO".into(),
                    message: "Haas NGC forbids G53/G28/G52 machine-coordinate moves while G254 DWO is active.".into(),
                });
            }
            if b.is_rtcp_on_m5() {
                return Err(GateReject {
                    line: b.line_no,
                    code: "TWP_RTCP_CONFLICT".into(),
                    message: "Haas G234 TCPC cannot be activated while G254 DWO is still active (emit G255 first).".into(),
                });
            }
        }

        // 2. TWP activation
        if b.is_twp_on_m5() {
            if !safe_retract {
                return Err(GateReject {
                    line: b.line_no,
                    code: "ROTARY_INDEX_WITHOUT_SAFE_RETRACT".into(),
                    message: "Tilted work plane activated without safe Z retract clearance.".into(),
                });
            }
            if rtcp_active {
                return Err(GateReject {
                    line: b.line_no,
                    code: "TWP_RTCP_CONFLICT".into(),
                    message: "Tilted work plane cannot be activated while RTCP/TCPC is still active.".into(),
                });
            }
            if !env.rot_bounds.contains(na, nb, nc) {
                return Err(GateReject {
                    line: b.line_no,
                    code: "ROTARY_AXIS_LIMIT_EXCEEDED".into(),
                    message: format!("Tilted work plane rotary angles (A={na}mdeg, B={nb}mdeg, C={nc}mdeg) exceed machine rotary limits."),
                });
            }
        }

        // 3. RTCP activation
        if b.is_rtcp_on_m5() && twp_active {
            return Err(GateReject {
                line: b.line_no,
                code: "TWP_RTCP_CONFLICT".into(),
                message: "5-axis RTCP/TCPC cannot be activated while a tilted work plane is still active.".into(),
            });
        }

        // 4. M06 tool change cleanliness
        if b.has_m(6) {
            if twp_active {
                return Err(GateReject {
                    line: b.line_no,
                    code: "TWP_ACTIVE_AT_TOOL_CHANGE".into(),
                    message: "Tool change M06 commanded while tilted work plane (G68.2/G254/CYCLE800/OO88) is still active.".into(),
                });
            }
            if rtcp_active {
                return Err(GateReject {
                    line: b.line_no,
                    code: "RTCP_ACTIVE_AT_TOOL_CHANGE".into(),
                    message: "Tool change M06 commanded while 5-axis RTCP/TCPC is still active.".into(),
                });
            }
            if g93_active {
                return Err(GateReject {
                    line: b.line_no,
                    code: "G93_ACTIVE_AT_TOOL_CHANGE".into(),
                    message: "Tool change M06 commanded while G93 inverse-time feed is still active.".into(),
                });
            }
            if canned_active {
                return Err(GateReject {
                    line: b.line_no,
                    code: "CANNED_CYCLE_ACTIVE_AT_M06".into(),
                    message: "Tool change M06 commanded while a canned cycle is still active (missing G80).".into(),
                });
            }
            if !z_at_home {
                return Err(GateReject {
                    line: b.line_no,
                    code: "TOOL_CHANGE_WITHOUT_Z_HOME".into(),
                    message: "Tool change M06 commanded without prior machine Z-home retract.".into(),
                });
            }
        }

        // 5. Program end cleanliness
        if is_prog_end {
            if twp_active {
                return Err(GateReject {
                    line: b.line_no,
                    code: "TWP_ACTIVE_AT_PROGRAM_END".into(),
                    message: "Program ended while tilted work plane is still active.".into(),
                });
            }
            if rtcp_active {
                return Err(GateReject {
                    line: b.line_no,
                    code: "RTCP_ACTIVE_AT_PROGRAM_END".into(),
                    message: "Program ended while 5-axis RTCP/TCPC is still active.".into(),
                });
            }
            if g93_active {
                return Err(GateReject {
                    line: b.line_no,
                    code: "G93_ACTIVE_AT_PROGRAM_END".into(),
                    message: "Program ended while G93 inverse-time feed is still active.".into(),
                });
            }
            if canned_active {
                return Err(GateReject {
                    line: b.line_no,
                    code: "CANNED_CYCLE_ACTIVE_AT_END".into(),
                    message: "Program ended while a canned cycle is still active (missing G80).".into(),
                });
            }
            if spindle_on {
                return Err(GateReject {
                    line: b.line_no,
                    code: "SPINDLE_RUNNING_AT_PROGRAM_END".into(),
                    message: "Program ended with spindle still running (missing M05).".into(),
                });
            }
        }

        // 5b. Siemens TRANS local datum shift cancellation guard
        if b.has_m(6) && (trans_active || next_trans) {
            return Err(GateReject {
                line: b.line_no,
                code: "TRANS_ACTIVE_AT_TOOL_CHANGE_OR_END".into(),
                message: "Siemens TRANS local datum shift still active at 5-axis tool change M06 (cancel with bare TRANS first).".into(),
            });
        }
        if is_prog_end && (trans_active || next_trans) {
            return Err(GateReject {
                line: b.line_no,
                code: "TRANS_ACTIVE_AT_TOOL_CHANGE_OR_END".into(),
                message: "Siemens TRANS local datum shift still active at 5-axis program end M30/M02 (cancel with bare TRANS first).".into(),
            });
        }

        // Compute post-step TLC / spindle for cutting guard
        let haas_tsc_stop = d == Mill5DialectKind::HaasNgc && (b.has_m(88) || b.has_m(89));
        let post_spindle_on = if b.has_m(5) || b.has_m(6) || haas_tsc_stop {
            false
        } else if b.has_m(3) || b.has_m(4) {
            true
        } else {
            spindle_on
        };
        let d_activates_tlc = b.d.is_some_and(|k| k > 0);
        let d_cancels_tlc = b.d == Some(0);
        let okuma_tlc_cancel = d == Mill5DialectKind::OkumaOsp && b.has_g(53);
        let okuma_tlc_on = d == Mill5DialectKind::OkumaOsp && b.has_g(56);
        let iso_g43_on = b.has_g(43) && !b.has_g_sub(43, 4) && !b.has_g_sub(43, 5);
        let post_tlc = if b.has_m(6) || b.has_g(49) || b.has_g(170) || d_cancels_tlc || okuma_tlc_cancel {
            false
        } else if b.is_rtcp_on_m5() || iso_g43_on || d_activates_tlc || okuma_tlc_on {
            true
        } else {
            tlc_active
        };

        // 6. Motion guards
        if is_motion {
            if !env.bounds.contains(nx, ny, nz) {
                return Err(GateReject {
                    line: b.line_no,
                    code: "LINEAR_TRAVEL_LIMIT_EXCEEDED".into(),
                    message: format!("5-axis linear target (X={nx}um, Y={ny}um, Z={nz}um) exceeds machine travel bounds."),
                });
            }
            if !env.rot_bounds.contains(na, nb, nc) {
                return Err(GateReject {
                    line: b.line_no,
                    code: "ROTARY_AXIS_LIMIT_EXCEEDED".into(),
                    message: format!("5-axis rotary target (A={na}mdeg, B={nb}mdeg, C={nc}mdeg) exceeds machine rotary limits."),
                });
            }
            if b.has_rot_abc() {
                if !rtcp_active {
                    if !safe_retract {
                        return Err(GateReject {
                            line: b.line_no,
                            code: "ROTARY_INDEX_WITHOUT_SAFE_RETRACT".into(),
                            message: format!(
                                "Rotary indexing (A={na}mdeg, B={nb}mdeg, C={nc}mdeg) below safe Z retract (curZ={cur_z}um < safeRotaryZ={}um).",
                                env.safe_rotary_z_um
                            ),
                        });
                    }
                    if d == Mill5DialectKind::HaasNgc && twp_active {
                        return Err(GateReject {
                            line: b.line_no,
                            code: "HAAS_ROTARY_MOVE_DURING_G254_DWO".into(),
                            message: "Direct rotary axis command forbidden while Haas G254 DWO is active (emit G255 first).".into(),
                        });
                    }
                } else if next_motion == MotionMode::Rapid {
                    if !safe_retract {
                        return Err(GateReject {
                            line: b.line_no,
                            code: "ROTARY_INDEX_WITHOUT_SAFE_RETRACT".into(),
                            message: "5-axis RTCP rapid rotary re-orientation must start from safe Z retract.".into(),
                        });
                    }
                    if nz < env.clearance_z_um {
                        return Err(GateReject {
                            line: b.line_no,
                            code: "RTCP_RAPID_BELOW_CLEARANCE".into(),
                            message: format!(
                                "5-axis RTCP rapid approach Z={nz}um plunges below clearanceZ={}um.",
                                env.clearance_z_um
                            ),
                        });
                    }
                }
            }

            let is_modal_canned_cont = canned_active && !b.has_g(80) && b.has_xy();
            if b.has_xyz() && !is_canned_m5 && !b.siemens_cycle && !is_modal_canned_cont && next_motion == MotionMode::Rapid {
                if !twp_active {
                    if cur_z <= env.vise_floor_z_um || nz <= env.vise_floor_z_um {
                        return Err(GateReject {
                            line: b.line_no,
                            code: "RAPID_INTO_VISE_FLOOR".into(),
                            message: format!(
                                "Rapid G00 segment Z={cur_z}->{nz}um enters vise/table floor (Z <= {}um).",
                                env.vise_floor_z_um
                            ),
                        });
                    }
                    if let Some(ko) = find_segment_keep_out_collision(
                        &env.keep_outs,
                        cur_x,
                        cur_y,
                        cur_z,
                        nx,
                        ny,
                        nz,
                    ) {
                        return Err(GateReject {
                            line: b.line_no,
                            code: format!("RAPID_INTO_KEEPOUT_BOX({ko})"),
                            message: format!(
                                "Rapid G00 3D segment ({cur_x}um, {cur_y}um, {cur_z}um) -> ({nx}um, {ny}um, {nz}um) intersects keep-out box '{ko}'."
                            ),
                        });
                    }
                }
                if b.has_xy() && !z_at_home && cur_z < env.clearance_z_um - env.plunge_margin_z_um && nz < env.clearance_z_um {
                    return Err(GateReject {
                        line: b.line_no,
                        code: "RAPID_LATERAL_BELOW_CLEARANCE".into(),
                        message: format!(
                            "Lateral rapid G00 at curZ={cur_z}um -> nextZ={nz}um below clearance ({}um).",
                            env.clearance_z_um
                        ),
                    });
                }
            }

            let is_cont_cut = matches!(
                next_motion,
                MotionMode::Linear | MotionMode::ArcCw | MotionMode::ArcCcw
            );
            // 6b. 5-axis simultaneous RTCP singularity & gimbal-lock pole-whip guard
            if rtcp_active && is_cont_cut {
                let da = (na - cur_a).abs();
                let db = (nb - cur_b).abs();
                let dc = (nc - cur_c).abs();
                if da > env.max_simul_rotary_step_mdeg
                    || db > env.max_simul_rotary_step_mdeg
                    || dc > env.max_simul_rotary_step_mdeg
                {
                    return Err(GateReject {
                        line: b.line_no,
                        code: "ROTARY_SINGULARITY_JUMP".into(),
                        message: format!(
                            "Simultaneous 5-axis RTCP rotary step (dA={da}mdeg, dB={db}mdeg, dC={dc}mdeg) exceeds max step limit ({}mdeg).",
                            env.max_simul_rotary_step_mdeg
                        ),
                    });
                }
                let near_pole_1 = cur_a.abs() <= env.singularity_pole_band_mdeg
                    && cur_b.abs() <= env.singularity_pole_band_mdeg;
                let near_pole_2 = na.abs() <= env.singularity_pole_band_mdeg
                    && nb.abs() <= env.singularity_pole_band_mdeg;
                if (near_pole_1 || near_pole_2) && dc > env.max_pole_c_step_mdeg {
                    return Err(GateReject {
                        line: b.line_no,
                        code: "GIMBAL_LOCK_POLE_WHIP".into(),
                        message: format!(
                            "5-axis gimbal-lock pole whip detected near A/B=0 (dC={dc}mdeg > max pole C-step {}mdeg).",
                            env.max_pole_c_step_mdeg
                        ),
                    });
                }
            }
            let is_cut = is_canned_m5
                || b.siemens_cycle
                || is_modal_canned_cont
                || (is_cont_cut && (b.has_xyz() || b.has_rot_abc()));
            if is_cut {
                if !next_abs {
                    return Err(GateReject {
                        line: b.line_no,
                        code: "CUTTING_IN_INCREMENTAL_G91".into(),
                        message: "5-axis cutting move commanded in G91 incremental mode instead of G90 absolute.".into(),
                    });
                }
                if !post_tlc {
                    return Err(GateReject {
                        line: b.line_no,
                        code: "CUTTING_WITHOUT_TLC".into(),
                        message: "5-axis cutting move commanded without active tool-length compensation.".into(),
                    });
                }
                if !post_spindle_on {
                    return Err(GateReject {
                        line: b.line_no,
                        code: "CUTTING_WITH_SPINDLE_STOPPED".into(),
                        message: "5-axis cutting move commanded while spindle is stopped.".into(),
                    });
                }
                if g93_active && is_cont_cut && b.f.is_none() {
                    return Err(GateReject {
                        line: b.line_no,
                        code: "G93_MISSING_NONMODAL_FEED".into(),
                        message: "G93 inverse-time feed cutting move is missing a required non-modal F word.".into(),
                    });
                }
            }
        }

        // 6c. 5-axis part/fixture clearance-sphere guard on rotary re-orientations
        let is_reorient = b.is_twp_on_m5()
            || (is_motion && b.has_rot_abc() && (!rtcp_active || next_motion == MotionMode::Rapid));
        if is_reorient && env.clearance_sphere_rad_um > 0 {
            let r = env.clearance_sphere_rad_um as i128;
            let dist_sq = (cur_x as i128) * (cur_x as i128)
                + (cur_y as i128) * (cur_y as i128)
                + (cur_z as i128) * (cur_z as i128);
            if !z_at_home && dist_sq < r * r {
                return Err(GateReject {
                    line: b.line_no,
                    code: "ROTARY_INSIDE_CLEARANCE_SPHERE".into(),
                    message: format!(
                        "5-axis rotary re-orientation at ({cur_x}um, {cur_y}um, {cur_z}um) violates part/fixture clearance sphere (R={}um).",
                        env.clearance_sphere_rad_um
                    ),
                });
            }
        }

        // 6d. 5-axis G17 I/J arc consistency, degenerate-chord & swept-arc keep-out guard
        let is_arc_ij = !is_home
            && !b.is_twp_on_m5()
            && !b.is_twp_off_m5()
            && !b.has_m(6)
            && !is_prog_end
            && !b.has_g_sub(53, 1)
            && !is_canned_m5
            && !b.siemens_cycle
            && matches!(next_motion, MotionMode::ArcCw | MotionMode::ArcCcw)
            && next_plane == PlaneMode::G17XY
            && b.has_ij();
        if is_arc_ij {
            let i_off = b.i.unwrap_or(0);
            let j_off = b.j.unwrap_or(0);
            if !arc_consistent_int(cur_x, cur_y, nx, ny, i_off, j_off, ARC_CONSISTENCY_TOL_UM) {
                return Err(GateReject {
                    line: b.line_no,
                    code: "ARC_GEOMETRY_INCONSISTENT".into(),
                    message: format!(
                        "5-axis G02/G03 arc geometry inconsistent: ({cur_x},{cur_y}) -> ({nx},{ny}) with I={i_off}, J={j_off} exceeds {ARC_CONSISTENCY_TOL_UM}um radial tolerance."
                    ),
                });
            }
            if nz == cur_z && degenerate_arc_int(cur_x, cur_y, nx, ny, i_off, j_off) {
                return Err(GateReject {
                    line: b.line_no,
                    code: "DEGENERATE_FULL_CIRCLE_ARC".into(),
                    message: format!(
                        "5-axis degenerate near-zero-chord non-helical G02/G03 arc ({cur_x},{cur_y}) -> ({nx},{ny}) with I={i_off}, J={j_off} risks unintended 360-deg sweep."
                    ),
                });
            }
            if !twp_active {
                if let Some(ko) = find_arc_keep_out_collision(
                    &env.keep_outs,
                    cur_x,
                    cur_y,
                    cur_z,
                    nx,
                    ny,
                    nz,
                    i_off,
                    j_off,
                ) {
                    return Err(GateReject {
                        line: b.line_no,
                        code: format!("ARC_INTO_KEEPOUT_BOX({ko})"),
                        message: format!(
                            "5-axis swept arc G02/G03 ({cur_x}um,{cur_y}um,{cur_z}um) -> ({nx}um,{ny}um,{nz}um) intersects keep-out box '{ko}'."
                        ),
                    });
                }
            }
        }

        // 6e. 5-axis cutter comp & rigid tapping / smoothing exclusion guard
        let is_arc_for_comp = b.has_g(2)
            || b.has_g(3)
            || (matches!(next_motion, MotionMode::ArcCw | MotionMode::ArcCcw)
                && (b.has_xyz() || b.has_ij()));
        if b.has_comp_g() && is_arc_for_comp {
            return Err(GateReject {
                line: b.line_no,
                code: "COMP_ON_ARC_MOVE".into(),
                message: "Cutter compensation G40/G41/G42 cannot be activated or cancelled on a circular arc (G02/G03).".into(),
            });
        }
        if b.has_m(6) && (comp_mode != CompMode::OffG40 || next_comp != CompMode::OffG40) {
            return Err(GateReject {
                line: b.line_no,
                code: "COMP_ACTIVE_AT_TOOL_CHANGE_OR_END".into(),
                message: "Cutter compensation G41/G42 still active at 5-axis tool change M06 (cancel with G40 first).".into(),
            });
        }
        if is_prog_end && (comp_mode != CompMode::OffG40 || next_comp != CompMode::OffG40) {
            return Err(GateReject {
                line: b.line_no,
                code: "COMP_ACTIVE_AT_TOOL_CHANGE_OR_END".into(),
                message: "Cutter compensation G41/G42 still active at 5-axis program end (cancel with G40 first).".into(),
            });
        }
        if b.is_tap_cycle_m5()
            && (smoothing_active
                || next_smoothing
                || comp_mode != CompMode::OffG40
                || next_comp != CompMode::OffG40)
        {
            return Err(GateReject {
                line: b.line_no,
                code: "TAPPING_MODAL_CONFLICT".into(),
                message: "5-axis rigid tapping (G84/G74/G284/G274/CYCLE84) commanded while high-speed smoothing or G41/G42 cutter comp is active.".into(),
            });
        }

        // 6e2. 5-axis work-plane-keyed tap-before-drill prerequisite
        if is_motion
            && is_iso_tap_m5
            && !has_prior_mill5_hole(&drilled_holes, nx, ny, nz, plane_a, plane_b, plane_c)
        {
            return Err(GateReject {
                line: b.line_no,
                code: "TAP_WITHOUT_PRIOR_DRILL".into(),
                message: format!(
                    "5-axis rigid tapping cycle at ({nx}um,{ny}um,Z={nz}um) on plane ({plane_a},{plane_b},{plane_c}) has no matching prior drilled hole on the same work plane."
                ),
            });
        }
        if is_motion
            && !is_canned_m5
            && canned_active
            && !b.has_g(80)
            && b.has_xy()
            && canned_kind == CannedKind::Tap
            && !has_prior_mill5_hole(&drilled_holes, nx, ny, canned_z, plane_a, plane_b, plane_c)
        {
            return Err(GateReject {
                line: b.line_no,
                code: "TAP_WITHOUT_PRIOR_DRILL".into(),
                message: format!(
                    "5-axis modal tapping hole at ({nx}um,{ny}um,Z={canned_z}um) on plane ({plane_a},{plane_b},{plane_c}) has no matching prior drilled hole on the same work plane."
                ),
            });
        }
        if is_motion
            && b.siemens_tap_cycle
            && !b.siemens_mcall_tap
            && !has_prior_mill5_hole(
                &drilled_holes,
                cur_x,
                cur_y,
                b.siemens_cycle_depth.unwrap_or(cur_z),
                plane_a,
                plane_b,
                plane_c,
            )
        {
            return Err(GateReject {
                line: b.line_no,
                code: "TAP_WITHOUT_PRIOR_DRILL".into(),
                message: format!(
                    "5-axis Siemens CYCLE84 tapping at ({cur_x}um,{cur_y}um) on plane ({plane_a},{plane_b},{plane_c}) has no matching prior drilled hole on the same work plane."
                ),
            });
        }
        if siemens_mcall_kind == CannedKind::Tap
            && is_siemens_mcall_hole
            && !has_prior_mill5_hole(
                &drilled_holes,
                nx,
                ny,
                siemens_mcall_z,
                plane_a,
                plane_b,
                plane_c,
            )
        {
            return Err(GateReject {
                line: b.line_no,
                code: "TAP_WITHOUT_PRIOR_DRILL".into(),
                message: format!(
                    "5-axis Siemens MCALL CYCLE84 tapping at ({nx}um,{ny}um) on plane ({plane_a},{plane_b},{plane_c}) has no matching prior drilled hole on the same work plane."
                ),
            });
        }

        // 6f. 5-axis stepped tool-assembly holder keep-out guard
        if env.holder_rad_um > 0
            && env.flute_len_um > 0
            && !twp_active
            && is_motion
            && (b.has_xyz() || is_canned_m5)
        {
            if let Some(ko) = find_holder_keep_out_collision(
                &env.keep_outs,
                nx,
                ny,
                nz,
                env.holder_rad_um,
                env.flute_len_um,
            ) {
                return Err(GateReject {
                    line: b.line_no,
                    code: format!("HOLDER_INTO_KEEPOUT_BOX({ko})"),
                    message: format!(
                        "5-axis tool holder (R={}um above flute_len={}um) at ({nx}um,{ny}um,{nz}um) clips keep-out box '{ko}'.",
                        env.holder_rad_um, env.flute_len_um
                    ),
                });
            }
        }

        // Record drilled holes using PRE-step state & active work plane (exact match to Lean `stepMill5`)
        if !is_home && !b.is_twp_on_m5() && !b.is_twp_off_m5() && !b.has_m(6) && !is_prog_end && is_drill_m5 {
            drilled_holes.push((nx, ny, nz, plane_a, plane_b, plane_c));
        } else if !is_home
            && !b.is_twp_on_m5()
            && !b.is_twp_off_m5()
            && !b.has_m(6)
            && !is_prog_end
            && !is_canned_m5
            && canned_active
            && !b.has_g(80)
            && b.has_xy()
            && canned_kind == CannedKind::Drill
        {
            drilled_holes.push((nx, ny, canned_z, plane_a, plane_b, plane_c));
        } else if !is_home
            && !b.is_twp_on_m5()
            && !b.is_twp_off_m5()
            && !b.has_m(6)
            && !is_prog_end
            && b.siemens_drill_cycle
            && !b.siemens_mcall_drill
        {
            drilled_holes.push((
                cur_x,
                cur_y,
                b.siemens_cycle_depth.unwrap_or(cur_z),
                plane_a,
                plane_b,
                plane_c,
            ));
        } else if siemens_mcall_kind == CannedKind::Drill && is_siemens_mcall_hole {
            drilled_holes.push((nx, ny, siemens_mcall_z, plane_a, plane_b, plane_c));
        }

        // Update active work plane orientation key using PRE-step cur_a/b/c
        if b.is_twp_off_m5() {
            plane_a = 0;
            plane_b = 0;
            plane_c = 0;
        } else if b.has_g_sub(68, 2) {
            plane_a = b.i.unwrap_or(0);
            plane_b = b.j.unwrap_or(0);
            plane_c = b.k.unwrap_or(0);
        } else if b.cycle800_on || b.oo88_on {
            plane_a = na;
            plane_b = nb;
            plane_c = nc;
        } else if b.has_g(254) {
            plane_a = cur_a;
            plane_b = cur_b;
            plane_c = cur_c;
        } else if !is_home && !b.has_m(6) && !is_prog_end && b.has_rot_abc() {
            plane_a = na;
            plane_b = nb;
            plane_c = nc;
        }

        // State transitions (exact match to Lean `stepMill5`)
        is_abs = next_abs;
        plane_mode = next_plane;
        comp_mode = next_comp;
        smoothing_active = next_smoothing;
        trans_active = next_trans;
        if b.has_g(93) {
            g93_active = true;
        } else if b.has_g(94) {
            g93_active = false;
        }
        ended |= is_prog_end;
        spindle_on = post_spindle_on;
        tlc_active = post_tlc;
        if b.is_twp_off_m5() {
            twp_active = false;
        } else if b.is_twp_on_m5() {
            twp_active = true;
        }
        if b.is_rtcp_off_m5() {
            rtcp_active = false;
        } else if b.is_rtcp_on_m5() {
            rtcp_active = true;
        }
        let was_canned = canned_active;
        if b.has_g(80) || b.has_m(6) {
            canned_active = false;
            canned_kind = CannedKind::None;
        } else if is_canned_m5 {
            canned_active = true;
            if is_drill_m5 {
                canned_kind = CannedKind::Drill;
            } else if is_iso_tap_m5 {
                canned_kind = CannedKind::Tap;
            }
            canned_z = nz;
        }
        if b.siemens_mcall_off || b.has_m(6) || is_prog_end {
            siemens_mcall_kind = CannedKind::None;
        } else if b.siemens_mcall_drill {
            siemens_mcall_kind = CannedKind::Drill;
            siemens_mcall_z = b.siemens_cycle_depth.unwrap_or(cur_z);
        } else if b.siemens_mcall_tap {
            siemens_mcall_kind = CannedKind::Tap;
            siemens_mcall_z = b.siemens_cycle_depth.unwrap_or(cur_z);
        }
        if b.has_m(6) {
            motion = MotionMode::None;
        } else if !is_home {
            motion = next_motion;
        }
        if is_home {
            if is_z_home {
                cur_z = env.retract_z_um;
                z_at_home = true;
            }
        } else if b.has_m(6)
            || is_prog_end
            || b.is_twp_off_m5()
            || b.trans_on
            || b.trans_off
            || b.siemens_mcall_drill
            || b.siemens_mcall_tap
            || b.siemens_mcall_off
        {
            // keep position
        } else if b.is_twp_on_m5() {
            cur_z = env.retract_z_um;
            cur_a = na;
            cur_b = nb;
            cur_c = nc;
        } else if is_canned_m5 || (was_canned && !b.has_g(80) && b.has_xy()) {
            cur_x = nx;
            cur_y = ny;
            cur_z = b.r.unwrap_or(cur_z);
            z_at_home = false;
        } else if b.siemens_cycle {
            z_at_home = false;
        } else if b.has_xyz() || b.has_rot_abc() {
            cur_x = nx;
            cur_y = ny;
            cur_z = nz;
            cur_a = na;
            cur_b = nb;
            cur_c = nc;
            if b.z.is_some() {
                z_at_home = false;
            }
        }
    }

    if !ended {
        return Err(GateReject {
            line: blocks.last().map(|b| b.line_no).unwrap_or(1),
            code: "MISSING_PROGRAM_END".into(),
            message: "5-axis program does not contain a terminating M30 (or Okuma M02) block.".into(),
        });
    }
    Ok(blocks.len())
}

fn check_millturn_wasm(env: &MillTurnEnvelope, gcode: &str) -> Result<usize, GateReject> {
    #[derive(Clone, Copy, PartialEq, Eq)]
    enum MtMode {
        Turning,
        CAxisMill,
    }
    #[derive(Clone, Copy, PartialEq, Eq)]
    enum SpindleSide {
        Main,
        Sub,
    }
    let blocks = parse_gcode_blocks(gcode);
    let d = env.dialect;
    let mut mode = MtMode::Turning;
    let mut work_spindle = SpindleSide::Main;
    let mut motion = MotionMode::None;
    let mut plane_mode = PlaneMode::G18XZ;
    let mut turn_spindle_on = false;
    let mut live_spindle_on = false;
    let mut css_active = false;
    let mut g50_clamped = false;
    let mut g50_rpm: i64 = 0;
    let mut twp_active = false;
    let mut polar_active = false;
    let mut canned_active = false;
    let mut canned_kind = CannedKind::None;
    let mut canned_z: i64 = 0;
    let mut tnrc = CompMode::OffG40;
    let mut at_safe_home = true;
    let mut cur_x: i64 = 150_000;
    let mut cur_y: i64 = 0;
    let mut cur_z: i64 = 50_000;
    let mut cur_b: i64 = 0;
    let mut cur_c: i64 = 0;
    let mut plane_a: i64 = 0;
    let mut plane_b: i64 = 0;
    let mut plane_c: i64 = 0;
    let mut has_center_pilot = false;
    let mut drilled_holes: Vec<(i64, i64, i64, i64, i64, i64)> = Vec::new();
    let mut ended = false;

    for b in &blocks {
        if let Some(bad_cmd) = find_disallowed_command(
            ALLOWED_MILLTURN_G,
            ALLOWED_MILLTURN_G_SUB,
            ALLOWED_MILLTURN_M,
            b,
        ) {
            return Err(GateReject {
                line: b.line_no,
                code: format!("UNRECOGNIZED_COMMAND({bad_cmd})"),
                message: format!(
                    "Fail-closed gatekeeper rejected unrecognized/unverified mill-turn command '{bad_cmd}'."
                ),
            });
        }
        let enter_mill = match d {
            MillTurnDialectKind::MazakIntegrex => b.has_m(200),
            MillTurnDialectKind::OkumaMultus => b.has_m(110),
        };
        let enter_turn = match d {
            MillTurnDialectKind::MazakIntegrex => b.has_m(202),
            MillTurnDialectKind::OkumaMultus => b.has_m(109),
        };
        let turn_start = b.has_m(3) || b.has_m(4) || b.has_m(303) || b.has_m(304);
        let turn_stop = b.has_m(5) || b.has_m(305);
        let live_start = match d {
            MillTurnDialectKind::MazakIntegrex => b.has_m(203) || b.has_m(204),
            MillTurnDialectKind::OkumaMultus => b.has_m(13) || b.has_m(14),
        };
        let live_stop = match d {
            MillTurnDialectKind::MazakIntegrex => b.has_m(205),
            MillTurnDialectKind::OkumaMultus => b.has_m(12),
        };
        let twp_on = b.has_g_sub(68, 2) || b.oo88_on;
        let twp_off = b.has_g(69) || b.oo88_off;
        let polar_on = b.has_g_sub(12, 1);
        let polar_off = b.has_g_sub(13, 1);
        let is_home = b.has_g(28)
            || (d != MillTurnDialectKind::OkumaMultus && b.has_g(53))
            || (d == MillTurnDialectKind::OkumaMultus && b.has_g(30));
        let is_prog_end = b.has_m(30) || (d == MillTurnDialectKind::OkumaMultus && b.has_m(2));
        let is_turret_call = b.t.is_some() && !b.has_m(6) && !b.has_g(65);
        let is_thread = b.has_g(92)
            || b.has_g(76)
            || (d == MillTurnDialectKind::OkumaMultus && b.has_g(71) && b.h.is_some());
        let is_sub_w_only = b.w.is_some() && !b.has_xyz();
        let is_motion = !is_home
            && !twp_on
            && !twp_off
            && !b.has_m(6)
            && !is_prog_end
            && !b.has_g_sub(53, 1)
            && !b.has_g(65)
            && !is_sub_w_only
            && !b.has_g(50)
            && (b.has_xyz() || b.has_rot_bc());

        let next_mode = if enter_mill {
            MtMode::CAxisMill
        } else if enter_turn {
            MtMode::Turning
        } else {
            mode
        };

        let is_drill_mt = b.is_drill_cycle();
        let is_caxis_tap_mt = b.is_iso_tap_cycle();
        let is_turn_tap_mt = b.has_g(84) || b.has_g(284) || b.has_g(274);
        let is_canned_mt = b.is_canned_cycle_mt();
        let next_motion = if b.has_g(80) {
            MotionMode::CannedOff
        } else if b.has_g(0) {
            MotionMode::Rapid
        } else if b.has_g(1) || is_thread || is_canned_mt || b.has_g(74) {
            MotionMode::Linear
        } else if b.has_g(2) {
            MotionMode::ArcCw
        } else if b.has_g(3) {
            MotionMode::ArcCcw
        } else {
            motion
        };

        // 1. Mode & spindle mutex guards
        if enter_mill && turn_spindle_on {
            return Err(GateReject {
                line: b.line_no,
                code: "ENTER_CAXIS_WITH_TURN_SPINDLE_RUNNING".into(),
                message: "Cannot engage C-axis / milling mode (M200/M110) while turning spindle is still running.".into(),
            });
        }
        if enter_turn {
            if live_spindle_on {
                return Err(GateReject {
                    line: b.line_no,
                    code: "ENTER_TURN_WITH_LIVE_SPINDLE_RUNNING".into(),
                    message: "Cannot switch to turning mode (M202/M109) while live milling spindle is running.".into(),
                });
            }
            if twp_active || polar_active {
                return Err(GateReject {
                    line: b.line_no,
                    code: "ENTER_TURN_WITH_TWP_OR_POLAR_ACTIVE".into(),
                    message: "Cannot switch to turning mode (M202/M109) while tilted work plane (G68.2) or polar mode (G12.1) is active.".into(),
                });
            }
        }
        if turn_start && (next_mode != MtMode::Turning || live_spindle_on) {
            return Err(GateReject {
                line: b.line_no,
                code: "TURN_SPINDLE_IN_CAXIS_MILL_MODE".into(),
                message: "Main/sub turning spindle (M03/M04/M303/M304) commanded while in C-axis milling mode or while live spindle is running!".into(),
            });
        }
        if live_start && (next_mode != MtMode::CAxisMill || turn_spindle_on) {
            return Err(GateReject {
                line: b.line_no,
                code: "LIVE_SPINDLE_IN_TURNING_MODE".into(),
                message: "Live milling spindle (M203/M13/M14) commanded while in turning mode or while turning spindle is running!".into(),
            });
        }
        if (twp_on || polar_on) && next_mode != MtMode::CAxisMill {
            return Err(GateReject {
                line: b.line_no,
                code: "TWP_OR_POLAR_IN_TURNING_MODE".into(),
                message: "Tilted work plane (G68.2/OO88) or polar interpolation (G12.1) commanded while in turning mode.".into(),
            });
        }

        // 2. G50 & G96 CSS & threading
        let (post_g50_clamped, post_g50_rpm) = if b.has_g(50) {
            match b.s {
                Some(rpm) if rpm > 0 && rpm <= env.max_rpm => (true, rpm),
                Some(rpm) => {
                    return Err(GateReject {
                        line: b.line_no,
                        code: "INVALID_G50_MAX_RPM".into(),
                        message: format!("G50 S{rpm} is out of valid machine RPM range (1..{}).", env.max_rpm),
                    });
                }
                None => {
                    return Err(GateReject {
                        line: b.line_no,
                        code: "INVALID_G50_MAX_RPM".into(),
                        message: "G50 spindle clamp block is missing a positive S<max_rpm> word.".into(),
                    });
                }
            }
        } else {
            (g50_clamped, g50_rpm)
        };

        if b.has_g(96) {
            if next_mode != MtMode::Turning {
                return Err(GateReject {
                    line: b.line_no,
                    code: "CSS_G96_IN_CAXIS_MILL_MODE".into(),
                    message: "Constant surface speed G96 is FORBIDDEN in C-axis / live-tool milling mode!".into(),
                });
            }
            if !post_g50_clamped || post_g50_rpm <= 0 || post_g50_rpm > env.max_rpm {
                return Err(GateReject {
                    line: b.line_no,
                    code: "CSS_G96_WITHOUT_G50_CLAMP".into(),
                    message: "Constant surface speed G96 activated without a valid prior G50 S<max_rpm> clamp!".into(),
                });
            }
        }

        if is_thread && css_active {
            return Err(GateReject {
                line: b.line_no,
                code: "SYNC_THREADING_IN_CSS_G96".into(),
                message: "Synchronized threading cycle (G92/G76/G71) commanded in G96 CSS mode instead of G97 constant RPM!".into(),
            });
        }

        // 3. Tool changes
        if is_turret_call {
            let safe_env = at_safe_home
                || cur_x >= env.safe_x_um
                || (work_spindle == SpindleSide::Main && cur_z >= env.safe_z_um)
                || (work_spindle == SpindleSide::Sub && cur_z <= env.sub_safe_z_um);
            if !safe_env {
                return Err(GateReject {
                    line: b.line_no,
                    code: "UNSAFE_TURRET_INDEX_ENVELOPE".into(),
                    message: format!("Turning turret index T commanded inside unsafe envelope (X={cur_x}um, Z={cur_z}um)."),
                });
            }
            if tnrc != CompMode::OffG40 {
                return Err(GateReject {
                    line: b.line_no,
                    code: "TNRC_ACTIVE_AT_TOOL_CHANGE".into(),
                    message: "Turning turret index T commanded while G41/G42 TNRC is active.".into(),
                });
            }
            if twp_active {
                return Err(GateReject {
                    line: b.line_no,
                    code: "TWP_ACTIVE_AT_TOOL_CHANGE".into(),
                    message: "Turret index T commanded while tilted work plane is active.".into(),
                });
            }
            if polar_active {
                return Err(GateReject {
                    line: b.line_no,
                    code: "POLAR_G12_1_ACTIVE_AT_TOOL_CHANGE".into(),
                    message: "Turret index T commanded while G12.1 polar interpolation is active.".into(),
                });
            }
        }

        if b.has_m(6) {
            if !at_safe_home {
                return Err(GateReject {
                    line: b.line_no,
                    code: "TOOL_CHANGE_WITHOUT_SAFE_HOME".into(),
                    message: "Milling tool change M06 commanded without prior safe machine-home retract (G28/G30).".into(),
                });
            }
            if twp_active {
                return Err(GateReject {
                    line: b.line_no,
                    code: "TWP_ACTIVE_AT_TOOL_CHANGE".into(),
                    message: "Milling tool change M06 commanded while tilted work plane (G68.2/OO88) is active.".into(),
                });
            }
            if polar_active {
                return Err(GateReject {
                    line: b.line_no,
                    code: "POLAR_G12_1_ACTIVE_AT_TOOL_CHANGE".into(),
                    message: "Milling tool change M06 commanded while G12.1 polar interpolation is active.".into(),
                });
            }
            if canned_active {
                return Err(GateReject {
                    line: b.line_no,
                    code: "CANNED_CYCLE_ACTIVE_AT_TOOL_CHANGE".into(),
                    message: "Milling tool change M06 commanded while a canned cycle is active.".into(),
                });
            }
            if tnrc != CompMode::OffG40 {
                return Err(GateReject {
                    line: b.line_no,
                    code: "TNRC_ACTIVE_AT_TOOL_CHANGE".into(),
                    message: "Milling tool change M06 commanded while G41/G42 cutter comp is active.".into(),
                });
            }
        }

        // 4. Turning rapids & travel bounds
        if is_motion {
            let nx = b.x.unwrap_or(cur_x);
            let ny = b.y.unwrap_or(cur_y);
            let nz = b.z.unwrap_or(cur_z);
            let nb = b.b.unwrap_or(cur_b);
            let nc = b.c.unwrap_or(cur_c);
            if mode == MtMode::Turning && b.has_xyz() && next_motion == MotionMode::Rapid {
                if work_spindle == SpindleSide::Main
                    && (cur_z <= env.main_chuck_z_um || nz <= env.main_chuck_z_um)
                {
                    return Err(GateReject {
                        line: b.line_no,
                        code: "RAPID_INTO_MAIN_CHUCK_KEEPOUT".into(),
                        message: format!(
                            "Turning rapid G00 segment Z={cur_z}->{nz}um enters main chuck keep-out zone (Z <= jaw face {}um)!",
                            env.main_chuck_z_um
                        ),
                    });
                }
                if work_spindle == SpindleSide::Sub
                    && (cur_z >= env.sub_chuck_z_um || nz >= env.sub_chuck_z_um)
                {
                    return Err(GateReject {
                        line: b.line_no,
                        code: "RAPID_INTO_SUB_CHUCK_KEEPOUT".into(),
                        message: format!(
                            "Sub-spindle turning rapid G00 segment Z={cur_z}->{nz}um enters sub-chuck keep-out zone (Z >= jaw face {}um)!",
                            env.sub_chuck_z_um
                        ),
                    });
                }
                if let Some(ko) =
                    find_segment_keep_out_collision(&env.keep_outs, cur_x, 0, cur_z, nx, 0, nz)
                {
                    return Err(GateReject {
                        line: b.line_no,
                        code: format!("RAPID_INTO_KEEPOUT_BOX({ko})"),
                        message: format!(
                            "Turning rapid G00 3D segment (X={cur_x}um, Z={cur_z}um) -> (X={nx}um, Z={nz}um) intersects keep-out box '{ko}'."
                        ),
                    });
                }
                if work_spindle == SpindleSide::Main
                    && nz != cur_z
                    && cur_z >= env.stock_front_z_um
                    && nz < env.stock_front_z_um
                    && nx <= env.stock_od_um
                    && cur_x <= env.stock_od_um
                {
                    return Err(GateReject {
                        line: b.line_no,
                        code: "RAPID_PLUNGE_INTO_UNCUT_STOCK".into(),
                        message: format!(
                            "Turning rapid G00 plunges axially into uncut bar stock (X={nx}um <= OD {}um, Z={nz}um).",
                            env.stock_od_um
                        ),
                    });
                }
            }
            if !env.bounds.contains(nx, ny, nz) {
                return Err(GateReject {
                    line: b.line_no,
                    code: "LINEAR_TRAVEL_LIMIT_EXCEEDED".into(),
                    message: format!("Mill-turn linear target (X={nx}um, Y={ny}um, Z={nz}um) exceeds machine travel limits."),
                });
            }
            if !env.rot_bounds.contains(0, nb, nc) {
                return Err(GateReject {
                    line: b.line_no,
                    code: "ROTARY_AXIS_LIMIT_EXCEEDED".into(),
                    message: format!("Mill-turn rotary target (B={nb}mdeg, C={nc}mdeg) exceeds machine B/C limits."),
                });
            }
        }

        // 5. Program end
        if is_prog_end {
            if twp_active {
                return Err(GateReject {
                    line: b.line_no,
                    code: "TWP_ACTIVE_AT_PROGRAM_END".into(),
                    message: "Mill-turn program ended with tilted work plane (G68.2/OO88) still active!".into(),
                });
            }
            if polar_active {
                return Err(GateReject {
                    line: b.line_no,
                    code: "POLAR_G12_1_ACTIVE_AT_PROGRAM_END".into(),
                    message: "Mill-turn program ended with polar interpolation (G12.1) still active!".into(),
                });
            }
            if canned_active {
                return Err(GateReject {
                    line: b.line_no,
                    code: "CANNED_CYCLE_ACTIVE_AT_END".into(),
                    message: "Mill-turn program ended with canned cycle still active (missing G80)!".into(),
                });
            }
            if tnrc != CompMode::OffG40 {
                return Err(GateReject {
                    line: b.line_no,
                    code: "TNRC_ACTIVE_AT_PROGRAM_END".into(),
                    message: "Mill-turn program ended with G41/G42 comp still active (missing G40)!".into(),
                });
            }
            if turn_spindle_on || live_spindle_on {
                return Err(GateReject {
                    line: b.line_no,
                    code: "SPINDLE_RUNNING_AT_PROGRAM_END".into(),
                    message: "Mill-turn program ended with turning or live milling spindle still running!".into(),
                });
            }
        }

        let next_plane = last_plane_mode(&b.g_codes).unwrap_or(plane_mode);

        // 6. Mill-turn C-axis milling G17 I/J arc consistency & degenerate-chord guard
        let is_caxis_arc_ij = !is_home
            && !twp_on
            && !twp_off
            && !b.has_m(6)
            && !is_prog_end
            && !b.has_g_sub(53, 1)
            && !b.has_g(65)
            && !is_sub_w_only
            && !b.has_g(50)
            && mode == MtMode::CAxisMill
            && !polar_active
            && matches!(next_motion, MotionMode::ArcCw | MotionMode::ArcCcw)
            && next_plane == PlaneMode::G17XY
            && b.has_ij();
        if is_caxis_arc_ij {
            let nx = b.x.unwrap_or(cur_x);
            let ny = b.y.unwrap_or(cur_y);
            let nz = b.z.unwrap_or(cur_z);
            let i_off = b.i.unwrap_or(0);
            let j_off = b.j.unwrap_or(0);
            if !arc_consistent_int(cur_x, cur_y, nx, ny, i_off, j_off, ARC_CONSISTENCY_TOL_UM) {
                return Err(GateReject {
                    line: b.line_no,
                    code: "ARC_GEOMETRY_INCONSISTENT".into(),
                    message: format!(
                        "Mill-turn C-axis G17 arc geometry inconsistent: ({cur_x},{cur_y}) -> ({nx},{ny}) with I={i_off}, J={j_off} exceeds {ARC_CONSISTENCY_TOL_UM}um radial tolerance."
                    ),
                });
            }
            if nz == cur_z && degenerate_arc_int(cur_x, cur_y, nx, ny, i_off, j_off) {
                return Err(GateReject {
                    line: b.line_no,
                    code: "DEGENERATE_FULL_CIRCLE_ARC".into(),
                    message: format!(
                        "Mill-turn C-axis degenerate near-zero-chord non-helical G02/G03 arc ({cur_x},{cur_y}) -> ({nx},{ny}) with I={i_off}, J={j_off} risks unintended 360-deg sweep."
                    ),
                });
            }
        }

        // 7. Mill-turn tap-before-drill prerequisite (turning centerline + C-axis live-tool plane-keyed)
        let tx = b.x.unwrap_or(cur_x);
        let ty = b.y.unwrap_or(cur_y);
        let tz = b.z.unwrap_or(cur_z);
        if mode == MtMode::Turning && is_motion && is_turn_tap_mt && !has_center_pilot {
            return Err(GateReject {
                line: b.line_no,
                code: "TAP_WITHOUT_PRIOR_DRILL".into(),
                message: "Mill-turn centerline tapping cycle (G84/G284/G274) commanded in turning mode without a prior drilled center pilot hole.".into(),
            });
        }
        if mode == MtMode::CAxisMill
            && !is_home
            && !twp_on
            && !twp_off
            && !b.has_m(6)
            && !is_prog_end
            && is_caxis_tap_mt
            && !has_prior_mill5_hole(&drilled_holes, tx, ty, tz, plane_a, plane_b, plane_c)
        {
            return Err(GateReject {
                line: b.line_no,
                code: "TAP_WITHOUT_PRIOR_DRILL".into(),
                message: format!(
                    "Mill-turn C-axis tapping cycle at ({tx}um,{ty}um,Z={tz}um) on plane ({plane_a},{plane_b},{plane_c}) has no matching prior drilled hole."
                ),
            });
        }
        if mode == MtMode::CAxisMill
            && !is_home
            && !twp_on
            && !twp_off
            && !b.has_m(6)
            && !is_prog_end
            && !is_canned_mt
            && !b.has_g(74)
            && canned_active
            && !b.has_g(80)
            && b.has_xy()
            && canned_kind == CannedKind::Tap
            && !has_prior_mill5_hole(&drilled_holes, tx, ty, canned_z, plane_a, plane_b, plane_c)
        {
            return Err(GateReject {
                line: b.line_no,
                code: "TAP_WITHOUT_PRIOR_DRILL".into(),
                message: format!(
                    "Mill-turn C-axis modal tapping hole at ({tx}um,{ty}um,Z={canned_z}um) has no matching prior drilled hole."
                ),
            });
        }

        // Record turning pilot drill & C-axis drilled holes using PRE-step state (exact match to Lean `stepMillTurn`)
        let is_turn_pilot_drill = mode == MtMode::Turning
            && is_motion
            && ((b.has_g(74) && b.z.is_some())
                || (next_motion == MotionMode::Linear && !is_turn_tap_mt && !is_thread))
            && tx == 0
            && tz < env.stock_front_z_um;
        has_center_pilot |= is_turn_pilot_drill;
        if mode == MtMode::CAxisMill
            && !is_home
            && !twp_on
            && !twp_off
            && !b.has_m(6)
            && !is_prog_end
            && is_drill_mt
        {
            drilled_holes.push((tx, ty, tz, plane_a, plane_b, plane_c));
        } else if mode == MtMode::CAxisMill
            && !is_home
            && !twp_on
            && !twp_off
            && !b.has_m(6)
            && !is_prog_end
            && !is_canned_mt
            && !b.has_g(74)
            && canned_active
            && !b.has_g(80)
            && b.has_xy()
            && canned_kind == CannedKind::Drill
        {
            drilled_holes.push((tx, ty, canned_z, plane_a, plane_b, plane_c));
        }

        // Update active work plane orientation key using PRE-step cur_b/c
        if twp_off || enter_turn {
            plane_a = 0;
            plane_b = 0;
            plane_c = 0;
        } else if b.has_g_sub(68, 2) {
            plane_a = b.i.unwrap_or(0);
            plane_b = b.j.unwrap_or(0);
            plane_c = b.k.unwrap_or(0);
        } else if b.oo88_on {
            plane_a = 0;
            plane_b = b.b.unwrap_or(cur_b);
            plane_c = b.c.unwrap_or(cur_c);
        } else if is_motion && b.has_rot_bc() {
            plane_a = 0;
            plane_b = b.b.unwrap_or(cur_b);
            plane_c = b.c.unwrap_or(cur_c);
        }

        // State updates (exact match to Lean `stepMillTurn`)
        mode = next_mode;
        plane_mode = next_plane;
        work_spindle = match d {
            MillTurnDialectKind::OkumaMultus => {
                if b.has_g(141) {
                    SpindleSide::Sub
                } else if b.has_g(140) {
                    SpindleSide::Main
                } else {
                    work_spindle
                }
            }
            MillTurnDialectKind::MazakIntegrex => {
                if b.has_g(55) || b.has_m(303) || b.has_m(304) {
                    SpindleSide::Sub
                } else if b.has_g(54) {
                    SpindleSide::Main
                } else {
                    work_spindle
                }
            }
        };
        if turn_stop {
            turn_spindle_on = false;
        } else if turn_start {
            turn_spindle_on = true;
        }
        if live_stop || b.has_m(6) {
            live_spindle_on = false;
        } else if live_start {
            live_spindle_on = true;
        }
        g50_clamped = post_g50_clamped;
        g50_rpm = post_g50_rpm;
        if enter_mill || b.has_g(97) {
            css_active = false;
        } else if b.has_g(96) {
            css_active = true;
        }
        if twp_off {
            twp_active = false;
        } else if twp_on {
            twp_active = true;
        }
        if polar_off {
            polar_active = false;
        } else if polar_on {
            polar_active = true;
        }
        if b.has_g(80) || b.has_m(6) {
            canned_active = false;
        } else if is_canned_mt || (next_mode == MtMode::CAxisMill && b.has_g(74)) {
            canned_active = true;
        }
        if b.has_g(80) || b.has_m(6) || enter_mill || enter_turn {
            canned_kind = CannedKind::None;
        } else if is_drill_mt {
            canned_kind = CannedKind::Drill;
        } else if (next_mode == MtMode::CAxisMill && is_caxis_tap_mt)
            || (next_mode == MtMode::Turning && is_turn_tap_mt)
        {
            canned_kind = CannedKind::Tap;
        }
        if is_canned_mt || (next_mode == MtMode::CAxisMill && b.has_g(74)) {
            canned_z = tz;
        }
        if b.has_g(40) {
            tnrc = CompMode::OffG40;
        } else if b.has_g(41) {
            tnrc = CompMode::LeftG41;
        } else if b.has_g(42) {
            tnrc = CompMode::RightG42;
        }
        ended |= is_prog_end;
        if b.has_m(6) || enter_mill || enter_turn {
            motion = MotionMode::None;
        } else if !is_home {
            motion = next_motion;
        }
        if is_home {
            if !is_sub_w_only {
                at_safe_home = true;
            }
        } else if is_motion {
            cur_x = b.x.unwrap_or(cur_x);
            cur_y = b.y.unwrap_or(cur_y);
            cur_z = b.z.unwrap_or(cur_z);
            cur_b = b.b.unwrap_or(cur_b);
            cur_c = b.c.unwrap_or(cur_c);
            if b.has_xyz() {
                at_safe_home = false;
            }
        }
    }

    if !ended {
        return Err(GateReject {
            line: blocks.last().map(|b| b.line_no).unwrap_or(1),
            code: "MISSING_PROGRAM_END".into(),
            message: "Mill-turn program does not contain a terminating M30 (or Okuma M02) block.".into(),
        });
    }
    Ok(blocks.len())
}

/* ===== PUBLIC UNIFIED CERTIFICATION DISPATCHER ===== */

/* ===== COMPANION TOOL SETUP CERTIFICATION (LEAN 4 + 1:1 WASM PARITY) ===== */

pub const TOOL_SETUP_MAX_RPM: i64 = 1200;

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ToolSetupSlotSpec {
    pub tool_number: usize,
    pub h_offset: usize,
    pub d_offset: usize,
}

#[derive(Debug, Clone)]
pub struct ToolSetupCertConfig {
    /// Dialect slug matching `clearnc-certify --dialect`:
    /// `"iso" | "fanuc" | "haas" | "siemens" | "okuma" | "mazak"`.
    pub dialect: String,
    /// `true` for `lathe` and `mill_turn`.
    pub is_lathe_like: bool,
    /// `true` only for `mill_turn`.
    pub is_mill_turn: bool,
    /// Machine maximum spindle RPM (0 falls back to `TOOL_SETUP_MAX_RPM`).
    pub machine_max_rpm: i64,
    /// Turning bar stock OD diameter in microns (used for Okuma safe-home checks).
    pub stock_dia_um: i64,
    /// Machine X travel in microns (used for Okuma safe-home checks; 0 = default).
    pub x_travel_um: i64,
    /// When non-empty, enforces Invariant 9 (`ToolSlot` parity).
    pub allowed_slots: Vec<ToolSetupSlotSpec>,
}

impl ToolSetupCertConfig {
    pub fn effective_max_rpm(&self) -> i64 {
        let mr = if self.machine_max_rpm > 0 {
            self.machine_max_rpm
        } else {
            TOOL_SETUP_MAX_RPM
        };
        TOOL_SETUP_MAX_RPM.min(mr)
    }

    pub fn is_siemens(&self) -> bool {
        matches!(
            self.dialect.to_ascii_lowercase().as_str(),
            "siemens" | "siemens_840d" | "siemens_828d"
        )
    }

    pub fn is_okuma(&self) -> bool {
        matches!(
            self.dialect.to_ascii_lowercase().as_str(),
            "okuma" | "okuma_osp"
        )
    }

    pub fn is_mazak_mill_turn(&self) -> bool {
        matches!(
            self.dialect.to_ascii_lowercase().as_str(),
            "mazak" | "mazak_eia" | "integrex"
        ) && self.is_mill_turn
    }

    fn okuma_min_safe_x_um(&self) -> i64 {
        let base = (self.stock_dia_um + 30_000).max(150_000);
        if self.x_travel_um > 0 {
            base.min((self.x_travel_um - 10_000).max(self.stock_dia_um + 10_000))
        } else {
            base
        }
    }

    #[cfg(not(target_arch = "wasm32"))]
    fn mode_cli_str(&self) -> &'static str {
        if self.is_mill_turn {
            "millturn"
        } else if self.is_lathe_like {
            "lathe"
        } else {
            "mill3"
        }
    }

    #[cfg(not(target_arch = "wasm32"))]
    fn to_cli_args(&self) -> Vec<String> {
        let mut args = vec![
            "--verify-tool-setup".into(),
            "--mode".into(),
            self.mode_cli_str().into(),
            "--dialect".into(),
            self.dialect.clone(),
            "--max-rpm".into(),
            self.machine_max_rpm.to_string(),
        ];
        if self.stock_dia_um > 0 {
            args.push("--stock-dia".into());
            args.push(fmt_um_mm(self.stock_dia_um));
        }
        for sl in &self.allowed_slots {
            if sl.h_offset == sl.d_offset {
                if sl.h_offset == sl.tool_number {
                    args.push("--tool-slot".into());
                    args.push(sl.tool_number.to_string());
                } else {
                    args.push("--tool-slot".into());
                    args.push(format!("{}:{}", sl.tool_number, sl.h_offset));
                }
            } else {
                args.push("--tool-slot".into());
                args.push(format!("{}:{}", sl.tool_number, sl.h_offset));
                args.push("--tool-slot".into());
                args.push(format!("{}:{}", sl.tool_number, sl.d_offset));
            }
        }
        args
    }
}

pub fn tool_setup_dialect_cli(dialect: ControllerDialect) -> &'static str {
    match dialect {
        ControllerDialect::Siemens840d => "siemens",
        ControllerDialect::HaasNgc => "haas",
        ControllerDialect::OkumaOsp => "okuma",
        ControllerDialect::MazakEia => "mazak",
        ControllerDialect::FanucIso
        | ControllerDialect::MitsubishiM80
        | ControllerDialect::BrotherSpeedio
        | ControllerDialect::SyntecMill
        | ControllerDialect::SyntecTurn => "fanuc",
    }
}

pub fn tool_setup_invariant() -> VerifiedInvariant {
    VerifiedInvariant {
        theorem: "checkToolSetup_sound".into(),
        module: "ClearNCProofs.ToolSetupSafety".into(),
        summary: "Companion Tool Setup NC satisfies all 10 hard safety invariants: no G96/G961, no workpiece G00, incremental-only G01, M05 before M00/tool-change/M30, feed-mode interlock, RPM <= min(1200, max_rpm), balanced G91, clean dialect syntax, ToolSlot parity, and no Mazak G28 W0.".into(),
    }
}

fn ts_skip_spaces(s: &str) -> &str {
    s.trim_start_matches(|c: char| c.is_ascii_whitespace())
}

fn ts_scan_siemens_ic_ac(input: &str) -> (String, bool, bool, bool) {
    let mut out = String::with_capacity(input.len());
    let mut has_ic = false;
    let mut has_ac = false;
    let mut err = false;
    let bytes = input.as_bytes();
    let mut i = 0usize;
    let mut prev_ident = false;

    while i < bytes.len() {
        let ch = bytes[i] as char;
        let cu = ch.to_ascii_uppercase();
        let is_axis = matches!(cu, 'X' | 'Y' | 'Z');
        let cur_ident = ch.is_ascii_alphanumeric() || ch == '_';
        if is_axis && !prev_ident {
            let rest1 = ts_skip_spaces(&input[i + 1..]);
            if let Some(after_eq) = rest1.strip_prefix('=') {
                let rest2 = ts_skip_spaces(after_eq);
                if rest2.len() >= 2 {
                    let kw = &rest2[..2];
                    let is_ic = kw.eq_ignore_ascii_case("IC");
                    let is_ac = kw.eq_ignore_ascii_case("AC");
                    if is_ic || is_ac {
                        let rest3 = ts_skip_spaces(&rest2[2..]);
                        if let Some(after_lp) = rest3.strip_prefix('(') {
                            if let Some(close_idx) = after_lp.find(')') {
                                let inner = after_lp[..close_idx].trim();
                                if parse_scaled_3(inner).is_none() {
                                    err = true;
                                }
                                has_ic |= is_ic;
                                has_ac |= is_ac;
                                out.push(' ');
                                let consumed_from_i =
                                    input.len() - i - (after_lp.len() - close_idx - 1);
                                i += consumed_from_i;
                                prev_ident = false;
                                continue;
                            } else {
                                return (out, has_ic, has_ac, true);
                            }
                        }
                    }
                }
            }
        }
        out.push(ch);
        prev_ident = cur_ident;
        i += 1;
    }
    (out, has_ic, has_ac, err)
}

fn ts_extract_lims(s: &str) -> (Option<i64>, String) {
    let mut lims = None;
    let mut kept = Vec::new();
    for tok in s.split(' ') {
        let trim = tok.trim();
        let tu = trim.to_ascii_uppercase();
        if tu.starts_with("LIMS=") {
            lims = parse_int_word(&trim[5..]);
        } else {
            kept.push(tok);
        }
    }
    (lims, kept.join(" "))
}

fn ts_decode_lathe_tool_word(t_raw: i64) -> (usize, usize) {
    if t_raw <= 0 {
        (0, 0)
    } else {
        let t = t_raw as usize;
        if t >= 10_000 {
            ((t / 100) % 100, t % 100)
        } else if t >= 100 {
            (t / 100, t % 100)
        } else {
            (t, t)
        }
    }
}

fn ts_slot_matches(
    slots: &[ToolSetupSlotSpec],
    is_lathe_like: bool,
    is_siemens: bool,
    blk: &ParsedBlock,
    t_raw: i64,
) -> bool {
    let is_macro = blk.has_g(65);
    let direct_station = !is_lathe_like || is_siemens || blk.has_m(6) || blk.has_g(100) || is_macro;
    let (station, offset_opt): (usize, Option<usize>) = if direct_station {
        let st = if t_raw >= 0 { t_raw as usize } else { 0 };
        let off = if is_macro {
            blk.h.map(|hv| if hv >= 0 { hv as usize } else { 0 })
        } else {
            None
        };
        (st, off)
    } else {
        let (st, off) = ts_decode_lathe_tool_word(t_raw);
        (st, if off == 0 { None } else { Some(off) })
    };
    if t_raw <= 0 || station == 0 {
        return false;
    }
    match offset_opt {
        Some(off) => slots
            .iter()
            .any(|sl| sl.tool_number == station && (sl.h_offset == off || sl.d_offset == off)),
        None => slots.iter().any(|sl| sl.tool_number == station),
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum TsFeedMode {
    PerMin,
    PerRev,
}

/// 1:1 Rust/WASM implementation of `ClearNCProofs.ToolSetupSafety.checkToolSetup` (all 10 invariants).
pub fn check_tool_setup_wasm(
    cfg: &ToolSetupCertConfig,
    gcode: &str,
) -> Result<usize, Vec<CertificationFailure>> {
    let is_siemens = cfg.is_siemens();
    let is_okuma = cfg.is_okuma();
    let is_lathe_like = cfg.is_lathe_like;
    let is_mazak_mt = cfg.is_mazak_mill_turn();
    let max_rpm = cfg.effective_max_rpm();
    let enforce_slot_parity = !cfg.allowed_slots.is_empty();

    let mut spindle_on = false;
    let mut feed_mode: Option<TsFeedMode> = None;
    let mut in_g91 = false;
    let mut motion_mode: Option<i64> = None;
    let mut saw_m30 = false;
    let mut saw_m02 = false;
    let mut blocks_checked = 0usize;
    let mut last_line_no = 1usize;
    let mut failures: Vec<CertificationFailure> = Vec::new();

    let mut push_fail = |line_no: usize, code: &str, message: String| {
        let (gcode_line, context) = build_context(gcode, line_no);
        failures.push(CertificationFailure {
            setup: "tool_setup".into(),
            line: line_no,
            code: code.into(),
            message,
            gcode_line,
            context,
        });
    };

    for (idx0, raw) in gcode.lines().enumerate() {
        let line_no = idx0 + 1;
        let trimmed = raw.trim();
        if trimmed.starts_with("===") && trimmed.ends_with("===") && trimmed.len() > 6 {
            continue;
        }
        last_line_no = line_no;
        blocks_checked += 1;

        let semi_clean = raw.split(';').next().unwrap_or("").trim();
        let (lims_opt, no_lims) = ts_extract_lims(semi_clean);
        let (sanitized, has_ic, has_ac, paren_err) = if is_siemens {
            ts_scan_siemens_ic_ac(&no_lims)
        } else {
            (no_lims, false, false, false)
        };
        let semi_upper = sanitized.trim().to_ascii_uppercase();
        let allowed_siemens_paren = semi_upper.starts_with("MSG(")
            || semi_upper.starts_with("TRAORI(")
            || semi_upper.starts_with("CYCLE")
            || semi_upper.starts_with("MCALL CYCLE");
        let has_paren_comment = is_siemens
            && !allowed_siemens_paren
            && sanitized.chars().any(|c| c == '(' || c == ')');

        let mut blk_vec = parse_gcode_blocks(&sanitized);
        let blk = blk_vec.pop().unwrap_or_default();

        // Invariant 8a: unknown commands & Siemens parentheses
        if let Some(bad) = blk.unknown_cmds.first() {
            push_fail(
                line_no,
                &format!("TOOL_SETUP_UNRECOGNIZED_COMMAND({bad})"),
                format!("Unrecognized or invalid NC token '{bad}' in Tool Setup block."),
            );
        }
        if is_siemens && (has_paren_comment || paren_err) {
            push_fail(
                line_no,
                "TOOL_SETUP_SIEMENS_PARENTHESES",
                "Parentheses '(' / ')' are forbidden in Siemens SINUMERIK Tool Setup programs; use ';' comments only.".into(),
            );
        }

        // Invariant 1: Zero G96 / G961 CSS
        if blk.has_g(96) || blk.has_g(961) {
            push_fail(
                line_no,
                "TOOL_SETUP_FORBIDDEN_G96_CSS",
                "Constant surface speed (G96/G961) is forbidden in a Tool Setup program; use fixed RPM (G97) only.".into(),
            );
        }

        // Invariant 10: No G28 W0. on Mazak Integrex Mill-Turn
        if is_mazak_mt && blk.has_g(28) && blk.w.is_some() {
            push_fail(
                line_no,
                "TOOL_SETUP_MAZAK_G28_W0",
                "G28 W0. is forbidden on Mazak Integrex Mill-Turn (W is the sub-spindle axis, not incremental Z).".into(),
            );
        }

        // Invariant 6: RPM ceiling on S and LIMS=
        if let Some(sv) = blk.s {
            if sv > max_rpm {
                push_fail(
                    line_no,
                    "TOOL_SETUP_RPM_EXCEEDS_CEILING",
                    format!("Programmed spindle speed S{sv} exceeds Tool Setup safety ceiling ({max_rpm} RPM)."),
                );
            }
        }
        if let Some(lv) = lims_opt {
            if lv > max_rpm {
                push_fail(
                    line_no,
                    "TOOL_SETUP_RPM_EXCEEDS_CEILING",
                    format!("Programmed Siemens LIMS={lv} exceeds Tool Setup safety ceiling ({max_rpm} RPM)."),
                );
            }
        }

        // Modal G-code updates for this block
        let mut line_explicit_motion: Option<i64> = None;
        let mut line_has_g91 = false;
        for &g in &blk.g_codes {
            match g {
                0 | 1 | 2 | 3 => {
                    motion_mode = Some(g);
                    line_explicit_motion = Some(g);
                }
                90 => in_g91 = false,
                91 => {
                    in_g91 = true;
                    line_has_g91 = true;
                }
                94 => feed_mode = Some(TsFeedMode::PerMin),
                95 => feed_mode = Some(TsFeedMode::PerRev),
                98 if !is_siemens && !is_okuma && is_lathe_like => {
                    feed_mode = Some(TsFeedMode::PerMin);
                }
                99 if !is_siemens && !is_okuma && is_lathe_like => {
                    feed_mode = Some(TsFeedMode::PerRev);
                }
                _ => {}
            }
        }

        let starts_spindle = blk.has_m(3) || blk.has_m(4);
        let stops_spindle = blk.has_m(5);
        let sp_after_stop = if stops_spindle && !starts_spindle {
            false
        } else {
            spindle_on
        };
        let eff_spindle = sp_after_stop || starts_spindle;

        let has_axis_word = blk.x.is_some()
            || blk.y.is_some()
            || blk.z.is_some()
            || blk.u.is_some()
            || blk.w.is_some();
        let has_any_axis = has_axis_word || has_ic || has_ac;

        let okuma_home = if is_okuma
            && is_lathe_like
            && !in_g91
            && !sp_after_stop
            && blk.u.is_none()
            && blk.w.is_none()
        {
            match (blk.x, blk.z) {
                (Some(xv), Some(zv)) => xv >= cfg.okuma_min_safe_x_um() && zv >= 100_000,
                _ => false,
            }
        } else {
            false
        };

        let safe_home = (is_siemens && blk.supa)
            || (blk.has_g(53) && (blk.has_g(0) || has_axis_word))
            || blk.has_g(28)
            || blk.has_g(30)
            || (motion_mode == Some(0) && okuma_home);

        let is_g00 = !safe_home
            && (line_explicit_motion == Some(0) || (motion_mode == Some(0) && has_any_axis));
        let is_g01 = !safe_home
            && (line_explicit_motion == Some(1) || (motion_mode == Some(1) && has_any_axis));

        // Invariant 7a: Balanced G91 at safe-home retract
        if safe_home && in_g91 && !(blk.has_g(28) && line_has_g91) {
            push_fail(
                line_no,
                "TOOL_SETUP_UNBALANCED_G91",
                "Modal G91 is still active at safe-home retract; restore G90 before retracting to machine home.".into(),
            );
        }

        // Invariant 2: Zero workpiece G00 rapids
        if is_g00 {
            push_fail(
                line_no,
                "TOOL_SETUP_FORBIDDEN_G00_RAPID",
                "Workpiece rapid move (G00) is forbidden in a Tool Setup program; only machine-home retracts are permitted.".into(),
            );
        }

        // Invariant 3: Incremental-only G01
        if is_g01
            && has_any_axis
            && (has_ac || (!in_g91 && (blk.x.is_some() || blk.y.is_some() || blk.z.is_some())))
        {
            push_fail(
                line_no,
                "TOOL_SETUP_ABSOLUTE_G01_MOVE",
                "Absolute X/Y/Z G01 move is forbidden in a Tool Setup program; use U/W, Siemens IC(..), or G91..G90.".into(),
            );
        }

        // Invariant 5: Feed mode interlock
        if is_g01 && has_any_axis && eff_spindle && feed_mode != Some(TsFeedMode::PerRev) {
            push_fail(
                line_no,
                "TOOL_SETUP_FEED_MODE_SPINDLE_ON",
                "Spindle-on G01 move requires feed-per-revolution mode (G99/G95) to be active.".into(),
            );
        }
        if is_g01 && has_any_axis && !eff_spindle && feed_mode != Some(TsFeedMode::PerMin) {
            push_fail(
                line_no,
                "TOOL_SETUP_FEED_MODE_SPINDLE_OFF",
                "Spindle-off G01 move requires feed-per-minute mode (G98/G94) to be active.".into(),
            );
        }

        // Invariant 4a & 7b: M00 operator pause
        if blk.has_m(0) {
            if eff_spindle {
                push_fail(
                    line_no,
                    "TOOL_SETUP_SPINDLE_ON_AT_M00",
                    "Spindle is still running at M00 operator pause; emit M05 before every M00.".into(),
                );
            }
            if in_g91 {
                push_fail(
                    line_no,
                    "TOOL_SETUP_UNBALANCED_G91",
                    "Modal G91 is still active at M00 pause; restore G90 before M00.".into(),
                );
            }
        }

        // Invariant 4b, 7c, and 9: Tool change / turret index
        let is_tool_change = (!blk.has_g(65) && blk.t.is_some()) || blk.has_m(6) || blk.has_g(100);
        if is_tool_change {
            if eff_spindle {
                push_fail(
                    line_no,
                    "TOOL_SETUP_SPINDLE_ON_AT_TOOL_CHANGE",
                    "Spindle is still running at tool change/index; emit M05 before indexing or changing tools.".into(),
                );
            }
            if in_g91 {
                push_fail(
                    line_no,
                    "TOOL_SETUP_UNBALANCED_G91",
                    "Modal G91 is still active at tool change; restore G90 before selecting the tool.".into(),
                );
            }
        }
        if enforce_slot_parity {
            if let Some(t_raw) = blk.t {
                if !ts_slot_matches(&cfg.allowed_slots, is_lathe_like, is_siemens, &blk, t_raw) {
                    push_fail(
                        line_no,
                        "TOOL_SETUP_TOOL_SLOT_MISMATCH",
                        format!(
                            "Tool call T{t_raw} does not match any resolved ToolSlot in the production program."
                        ),
                    );
                }
            }
        }

        spindle_on = if starts_spindle { true } else { sp_after_stop };
        saw_m30 |= blk.has_m(30);
        saw_m02 |= blk.has_m(2);

        // Invariant 4c & 7d: Program end
        if blk.has_m(30) || blk.has_m(2) {
            if spindle_on {
                push_fail(
                    line_no,
                    "TOOL_SETUP_SPINDLE_ON_AT_PROGRAM_END",
                    "Spindle is still running at program end (M30/M02); emit M05 before ending.".into(),
                );
            }
            if in_g91 {
                push_fail(
                    line_no,
                    "TOOL_SETUP_UNBALANCED_G91",
                    "Modal G91 is still active at program end (M30/M02); restore G90 before ending.".into(),
                );
            }
        }
    }

    if in_g91 {
        push_fail(
            last_line_no,
            "TOOL_SETUP_UNBALANCED_G91",
            "Modal G91 was never cancelled with G90 before end of Tool Setup program.".into(),
        );
    }
    if !saw_m30 && !saw_m02 {
        push_fail(
            last_line_no,
            "TOOL_SETUP_MISSING_PROGRAM_END",
            "Tool Setup program is missing a valid program end (M30 or M02).".into(),
        );
    }

    if failures.is_empty() {
        Ok(blocks_checked)
    } else {
        Err(failures)
    }
}

#[cfg(not(target_arch = "wasm32"))]
fn invoke_lean4_tool_setup_raw(
    certifier: &Path,
    extra_args: &[String],
    gcode: &str,
) -> Result<(bool, String, String), String> {
    let mut child = Command::new(certifier)
        .args(extra_args)
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .map_err(|e| format!("Failed to launch '{}': {e}", certifier.display()))?;
    if let Some(mut stdin) = child.stdin.take() {
        stdin
            .write_all(gcode.as_bytes())
            .map_err(|e| format!("Failed to write tool setup G-code to certifier stdin: {e}"))?;
    }
    let output = child
        .wait_with_output()
        .map_err(|e| format!("Failed waiting for certifier: {e}"))?;
    let stdout = String::from_utf8_lossy(&output.stdout).into_owned();
    let stderr = String::from_utf8_lossy(&output.stderr).into_owned();
    Ok((output.status.success(), stdout, stderr))
}

#[cfg(not(target_arch = "wasm32"))]
fn parse_lean4_tool_setup_failures(
    stdout: &str,
    stderr: &str,
    gcode: &str,
) -> Vec<CertificationFailure> {
    let mut failures = Vec::new();
    let mut line_no = 1usize;
    let mut code: Option<String> = None;
    let mut detail = String::new();

    let flush = |failures: &mut Vec<CertificationFailure>,
                 line_no: &mut usize,
                 code: &mut Option<String>,
                 detail: &mut String| {
        if let Some(c) = code.take() {
            let msg = if detail.is_empty() {
                "Formal Tool Setup safety gate rejected the G-code program.".to_string()
            } else {
                std::mem::take(detail)
            };
            let (gcode_line, context) = build_context(gcode, *line_no);
            failures.push(CertificationFailure {
                setup: "tool_setup".into(),
                line: *line_no,
                code: c,
                message: msg,
                gcode_line,
                context,
            });
            *line_no = 1;
        }
    };

    for raw in stdout.lines() {
        let trim = raw.trim();
        if let Some(v) = trim.strip_prefix("Line:") {
            if code.is_some() {
                flush(&mut failures, &mut line_no, &mut code, &mut detail);
            }
            if let Ok(n) = v.trim().parse::<usize>() {
                line_no = n;
            }
        } else if let Some(v) = trim.strip_prefix("Violation:") {
            code = Some(v.trim().to_string());
        } else if let Some(v) = trim.strip_prefix("Detail:") {
            detail = v.trim().to_string();
        }
    }
    flush(&mut failures, &mut line_no, &mut code, &mut detail);

    if failures.is_empty() {
        failures.push(parse_lean4_failure("tool_setup", stdout, stderr, gcode));
    }
    failures
}

/// Certify a Companion Tool Setup NC program using native Lean 4 `clearnc-certify --verify-tool-setup`
/// when available, falling back to `check_tool_setup_wasm` (1:1 Lean 4 semantics).
pub fn certify_tool_setup_nc(
    gcode: &str,
    cfg: &ToolSetupCertConfig,
    exec_opts: &CertifyExecOptions,
) -> Result<usize, Vec<CertificationFailure>> {
    #[cfg(not(target_arch = "wasm32"))]
    {
        let lean_bin = if exec_opts.force_wasm_engine {
            None
        } else {
            resolve_certifier_bin(exec_opts.explicit_certifier_bin.as_deref())
        };
        if let Some(ref bin_path) = lean_bin {
            let args = cfg.to_cli_args();
            return match invoke_lean4_tool_setup_raw(bin_path, &args, gcode) {
                Ok((true, stdout, _)) => {
                    Ok(parse_lean4_blocks_checked(&stdout, gcode.lines().count()))
                }
                Ok((false, stdout, stderr)) => {
                    Err(parse_lean4_tool_setup_failures(&stdout, &stderr, gcode))
                }
                Err(e) => Err(vec![CertificationFailure {
                    setup: "tool_setup".into(),
                    line: 1,
                    code: "CERTIFIER_EXEC_ERROR".into(),
                    message: e,
                    gcode_line: String::new(),
                    context: Vec::new(),
                }]),
            };
        }
        if exec_opts.require_lean4_binary {
            return Err(vec![CertificationFailure {
                setup: "tool_setup".into(),
                line: 1,
                code: "CERTIFIER_BINARY_MISSING".into(),
                message: "Could not locate the Lean 4 `clearnc-certify` binary.".into(),
                gcode_line: String::new(),
                context: Vec::new(),
            }]);
        }
    }
    #[cfg(target_arch = "wasm32")]
    let _ = exec_opts;

    check_tool_setup_wasm(cfg, gcode)
}

fn format_cli_repro(controller: &str) -> String {
    if controller.is_empty() {
        "clearnc certify <program.cnc>".to_string()
    } else {
        format!("clearnc certify <program.cnc> --controller {controller}")
    }
}

/// Certify a ClearNC program (or overridden G-code) and return a structured `CertificationReport`.
pub fn certify_program(req: &CertifyRequest, exec_opts: &CertifyExecOptions) -> CertificationReport {
    let version = env!("CARGO_PKG_VERSION").to_string();
    let tmap = req
        .tool_offsets
        .clone()
        .or_else(|| req.tooling_map.as_ref().map(tooling_map_from_pockets));
    let ctrl_trimmed = req
        .controller
        .as_deref()
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .map(str::to_string);
    let opts = CompileOptions {
        controller: ctrl_trimmed.clone(),
        tooling_map: tmap,
        program_number: req.program_number,
        optimize_tool_changes: req.optimize_tool_changes,
        resolution: req.resolution.clone(),
        mill3_post: req.mill3_post.clone().unwrap_or_default(),
        lathe_post: req.lathe_post.clone().unwrap_or_default(),
        mill5_post: Default::default(),
        millturn_post: Default::default(),
        tool_setup: Default::default(),
    };

    #[cfg(not(target_arch = "wasm32"))]
    let lean_bin = if exec_opts.force_wasm_engine {
        None
    } else {
        resolve_certifier_bin(exec_opts.explicit_certifier_bin.as_deref())
    };
    #[cfg(target_arch = "wasm32")]
    let _lean_bin: Option<()> = None;

    let (engine, engine_label, fallback_note) = {
        #[cfg(not(target_arch = "wasm32"))]
        {
            if lean_bin.is_some() {
                (ENGINE_LEAN4.to_string(), ENGINE_LABEL_LEAN4.to_string(), None)
            } else if exec_opts.require_lean4_binary {
                (
                    ENGINE_LEAN4.to_string(),
                    ENGINE_LABEL_LEAN4.to_string(),
                    Some(
                        "Could not locate the Lean 4 `clearnc-certify` binary. Build it with `cd proofs && lake build clearnc-certify`, or pass `--certifier <path>` / set `CLEARNC_CERTIFY_BIN`."
                            .to_string(),
                    ),
                )
            } else {
                (
                    ENGINE_WASM.to_string(),
                    ENGINE_LABEL_WASM.to_string(),
                    Some(
                        "Native Lean 4 `clearnc-certify` binary not found on this host; verified with ClearNC Safety Gate (1:1 Lean 4 semantics)."
                            .to_string(),
                    ),
                )
            }
        }
        #[cfg(target_arch = "wasm32")]
        {
            let _ = exec_opts;
            (ENGINE_WASM.to_string(), ENGINE_LABEL_WASM.to_string(), None)
        }
    };

    #[cfg(not(target_arch = "wasm32"))]
    if exec_opts.require_lean4_binary && lean_bin.is_none() {
        return CertificationReport {
            ok: false,
            status: "failed".into(),
            engine,
            engine_label,
            clearnc_version: version,
            program_name: None,
            flavor: String::new(),
            controller: ctrl_trimmed.clone().unwrap_or_default(),
            sections_checked: 0,
            blocks_checked: 0,
            envelope_summary: String::new(),
            invariants_verified: Vec::new(),
            failures: vec![CertificationFailure {
                setup: "certifier".into(),
                line: 1,
                code: "CERTIFIER_BINARY_MISSING".into(),
                message: fallback_note.clone().unwrap_or_default(),
                gcode_line: String::new(),
                context: Vec::new(),
            }],
            cli_repro_cmd: format_cli_repro(ctrl_trimmed.as_deref().unwrap_or("")),
            tool_setup_certified: None,
            note: fallback_note,
        };
    }

    let res = compile_program_with_config_and_pickup(
        &req.source,
        &opts,
        req.has_probe,
        req.pickup_mode.as_deref(),
    );
    let ctrl_name = res
        .controller
        .clone()
        .or_else(|| ctrl_trimmed.clone())
        .unwrap_or_default();
    let flavor = res.flavor.clone().unwrap_or_default();
    let cli_repro_cmd = format_cli_repro(&ctrl_name);

    if !res.ok && req.gcode_override.is_none() {
        let first_err = res
            .validation
            .diagnostics
            .iter()
            .find(|d| d.severity == crate::diagnostics::Severity::Error);
        let (err_line, err_msg) = match first_err {
            Some(d) => (
                d.span.as_ref().map(|s| s.line).unwrap_or(1),
                format!("[{}] {}", d.code, d.message),
            ),
            None => (1, "Program failed to compile; no G-code generated.".to_string()),
        };
        let (src_line, src_ctx) = build_context(&req.source, err_line);
        return CertificationReport {
            ok: false,
            status: "failed".into(),
            engine,
            engine_label,
            clearnc_version: version,
            program_name: res.program_name,
            flavor,
            controller: ctrl_name,
            sections_checked: 0,
            blocks_checked: 0,
            envelope_summary: String::new(),
            invariants_verified: Vec::new(),
            failures: vec![CertificationFailure {
                setup: "compile".into(),
                line: err_line,
                code: "COMPILE_FAILED".into(),
                message: err_msg,
                gcode_line: src_line,
                context: src_ctx,
            }],
            cli_repro_cmd,
            tool_setup_certified: None,
            note: fallback_note,
        };
    }

    if !matches!(flavor.as_str(), "lathe" | "mill_3axis" | "mill_5axis" | "mill_turn") {
        return CertificationReport {
            ok: false,
            status: "unsupported".into(),
            engine,
            engine_label,
            clearnc_version: version,
            program_name: res.program_name,
            flavor: flavor.clone(),
            controller: ctrl_name,
            sections_checked: 0,
            blocks_checked: 0,
            envelope_summary: String::new(),
            invariants_verified: Vec::new(),
            failures: Vec::new(),
            cli_repro_cmd,
            tool_setup_certified: None,
            note: Some(format!(
                "Formal certification supports 'lathe', 'mill_3axis', 'mill_5axis', and 'mill_turn' programs (got '{flavor}')."
            )),
        };
    }

    let (_, exp_opt) = validate_source_for_controller(&req.source, req.controller.as_deref());
    let Some(exp) = exp_opt else {
        return CertificationReport {
            ok: false,
            status: "failed".into(),
            engine,
            engine_label,
            clearnc_version: version,
            program_name: res.program_name,
            flavor,
            controller: ctrl_name,
            sections_checked: 0,
            blocks_checked: 0,
            envelope_summary: String::new(),
            invariants_verified: Vec::new(),
            failures: vec![CertificationFailure {
                setup: "compile".into(),
                line: 1,
                code: "COMPILE_FAILED".into(),
                message: "Failed to expand ClearNC program for safety envelope extraction.".into(),
                gcode_line: String::new(),
                context: Vec::new(),
            }],
            cli_repro_cmd,
            tool_setup_certified: None,
            note: fallback_note,
        };
    };
    let exp = if exp.flavor == "mill_3axis" {
        crate::workholding_stages::distribute_multistage_program_with_options(
            &exp,
            &opts.mill3_post,
        )
    } else {
        exp
    };

    let machine_opt = resolve_machine_with_custom(&ctrl_name);
    let setups: Vec<(String, String)> = match &req.gcode_override {
        Some(GcodeOverride::Single(nc)) => vec![("setup_1".into(), nc.clone())],
        Some(GcodeOverride::Setups(map)) => map.iter().map(|(k, v)| (k.clone(), v.clone())).collect(),
        None => match res.gcode {
            Some(CompiledGcode::Single(nc)) => vec![("setup_1".into(), nc)],
            Some(CompiledGcode::Setups(map)) => map.into_iter().collect(),
            None => Vec::new(),
        },
    };

    if setups.is_empty() {
        return CertificationReport {
            ok: false,
            status: "failed".into(),
            engine,
            engine_label,
            clearnc_version: version,
            program_name: res.program_name,
            flavor,
            controller: ctrl_name,
            sections_checked: 0,
            blocks_checked: 0,
            envelope_summary: String::new(),
            invariants_verified: Vec::new(),
            failures: vec![CertificationFailure {
                setup: "compile".into(),
                line: 1,
                code: "NO_GCODE_GENERATED".into(),
                message: "Compiler produced no G-code to certify.".into(),
                gcode_line: String::new(),
                context: Vec::new(),
            }],
            cli_repro_cmd,
            tool_setup_certified: None,
            note: fallback_note,
        };
    }

    let mut total_blocks = 0usize;
    let mut failures: Vec<CertificationFailure> = Vec::new();
    let mut envelope_summary = String::new();

    let compliance_dialect = machine_opt
        .as_ref()
        .map(|m| m.dialect)
        .unwrap_or(match flavor.as_str() {
            "lathe" => ControllerDialect::SyntecTurn,
            "mill_turn" => ControllerDialect::MazakEia,
            _ => ControllerDialect::MitsubishiM80,
        });

    for (key, nc) in &setups {
        let compliance_issues =
            crate::gcode_sanitize::audit_gcode_controller_compliance(nc, compliance_dialect);
        for ci in compliance_issues {
            let (gcode_line, context) = build_context(nc, ci.line);
            failures.push(CertificationFailure {
                setup: key.clone(),
                line: ci.line,
                code: "CNC-GC12".into(),
                message: ci.message,
                gcode_line,
                context,
            });
        }

        let setup_idx: Option<usize> = key
            .strip_prefix("setup_")
            .and_then(|s| s.split('_').next())
            .and_then(|n| n.parse::<usize>().ok());
        let exp_setup = setup_idx
            .and_then(|idx| exp.setups.get(idx.saturating_sub(1)))
            .or_else(|| exp.setups.first());

        #[cfg(not(target_arch = "wasm32"))]
        let (mode_str, cli_args, env_sum, wasm_res) = match flavor.as_str() {
            "lathe" => {
                let env = build_lathe_envelope(&exp, machine_opt.as_ref());
                let args = env.to_cli_args();
                let sum = env.summary();
                let wr = if lean_bin.is_none() {
                    Some(check_lathe_wasm(&env, nc))
                } else {
                    None
                };
                ("lathe", args, sum, wr)
            }
            "mill_3axis" => {
                let env = build_mill3_envelope(&exp, exp_setup, machine_opt.as_ref());
                let args = env.to_cli_args();
                let sum = env.summary();
                let wr = if lean_bin.is_none() {
                    Some(check_mill3_wasm(&env, nc))
                } else {
                    None
                };
                ("mill3", args, sum, wr)
            }
            "mill_5axis" => {
                let env = build_mill5_envelope(&exp, exp_setup, machine_opt.as_ref());
                let args = env.to_cli_args();
                let sum = env.summary();
                let wr = if lean_bin.is_none() {
                    Some(check_mill5_wasm(&env, nc))
                } else {
                    None
                };
                ("mill5", args, sum, wr)
            }
            "mill_turn" => {
                let env = build_millturn_envelope(&exp, exp_setup, machine_opt.as_ref());
                let args = env.to_cli_args();
                let sum = env.summary();
                let wr = if lean_bin.is_none() {
                    Some(check_millturn_wasm(&env, nc))
                } else {
                    None
                };
                ("millturn", args, sum, wr)
            }
            _ => continue,
        };
        #[cfg(target_arch = "wasm32")]
        let (env_sum, wasm_res) = match flavor.as_str() {
            "lathe" => {
                let env = build_lathe_envelope(&exp, machine_opt.as_ref());
                (env.summary(), Some(check_lathe_wasm(&env, nc)))
            }
            "mill_3axis" => {
                let env = build_mill3_envelope(&exp, exp_setup, machine_opt.as_ref());
                (env.summary(), Some(check_mill3_wasm(&env, nc)))
            }
            "mill_5axis" => {
                let env = build_mill5_envelope(&exp, exp_setup, machine_opt.as_ref());
                (env.summary(), Some(check_mill5_wasm(&env, nc)))
            }
            "mill_turn" => {
                let env = build_millturn_envelope(&exp, exp_setup, machine_opt.as_ref());
                (env.summary(), Some(check_millturn_wasm(&env, nc)))
            }
            _ => continue,
        };

        if envelope_summary.is_empty() {
            envelope_summary = env_sum;
        }

        #[cfg(not(target_arch = "wasm32"))]
        if let Some(ref bin_path) = lean_bin {
            match invoke_lean4_raw(bin_path, mode_str, &cli_args, nc) {
                Ok((true, stdout, _)) => {
                    total_blocks += parse_lean4_blocks_checked(&stdout, nc.lines().count());
                }
                Ok((false, stdout, stderr)) => {
                    failures.push(parse_lean4_failure(key, &stdout, &stderr, nc));
                }
                Err(e) => {
                    failures.push(CertificationFailure {
                        setup: key.clone(),
                        line: 1,
                        code: "CERTIFIER_EXEC_ERROR".into(),
                        message: e,
                        gcode_line: String::new(),
                        context: Vec::new(),
                    });
                }
            }
            continue;
        }

        #[cfg(not(target_arch = "wasm32"))]
        let _ = (mode_str, cli_args);
        if let Some(wr) = wasm_res {
            match wr {
                Ok(n) => total_blocks += n,
                Err(rej) => {
                    let (gcode_line, context) = build_context(nc, rej.line);
                    failures.push(CertificationFailure {
                        setup: key.clone(),
                        line: rej.line,
                        code: rej.code,
                        message: rej.message,
                        gcode_line,
                        context,
                    });
                }
            }
        }
    }

    // Certify Companion Tool Setup NC (`res.tool_setup_gcode`) when generated by the compiler.
    let mut tool_setup_certified: Option<bool> = None;
    if req.gcode_override.is_none() {
        if let Some(ref ts_nc) = res.tool_setup_gcode {
            let is_lathe_like = matches!(flavor.as_str(), "lathe" | "mill_turn");
            let is_mill_turn = flavor == "mill_turn";
            let machine_max_rpm = machine_opt
                .as_ref()
                .map(|m| m.kinematics.max_spindle_rpm as i64)
                .unwrap_or(4000);
            let stock_dia_um = if is_lathe_like {
                mm_to_um(crate::turning_geom::resolve_turning_stock(&exp.stock, 50.0).envelope_dia_mm)
            } else {
                0
            };
            let x_travel_um = machine_opt
                .as_ref()
                .map(|m| mm_to_um(m.kinematics.x_travel_mm))
                .unwrap_or(0);
            let allowed_slots = res
                .motion_plan
                .as_ref()
                .map(|plan| {
                    let slot_map = plan.resolve_tool_slot_map(opts.tooling_map.as_ref());
                    let iter_slots: Vec<_> = if !plan.tools_used.is_empty() {
                        plan.tools_used
                            .iter()
                            .filter_map(|t| slot_map.get(t).copied())
                            .collect()
                    } else {
                        slot_map.values().copied().collect()
                    };
                    iter_slots
                        .into_iter()
                        .map(|sl| ToolSetupSlotSpec {
                            tool_number: sl.tool_number,
                            h_offset: sl.h_offset(),
                            d_offset: sl.d_offset(),
                        })
                        .collect()
                })
                .unwrap_or_default();
            let ts_cfg = ToolSetupCertConfig {
                dialect: tool_setup_dialect_cli(compliance_dialect).into(),
                is_lathe_like,
                is_mill_turn,
                machine_max_rpm,
                stock_dia_um,
                x_travel_um,
                allowed_slots,
            };
            match certify_tool_setup_nc(ts_nc, &ts_cfg, exec_opts) {
                Ok(ts_blocks) => {
                    tool_setup_certified = Some(true);
                    total_blocks += ts_blocks;
                }
                Err(ts_failures) => {
                    tool_setup_certified = Some(false);
                    failures.extend(ts_failures);
                }
            }
        }
    }

    let ok = failures.is_empty();
    let mut invariants_verified = if ok {
        invariants_for_flavor(&flavor)
    } else {
        Vec::new()
    };
    if ok && tool_setup_certified == Some(true) {
        let ts_inv = tool_setup_invariant();
        if !invariants_verified.iter().any(|inv| inv.theorem == ts_inv.theorem) {
            invariants_verified.push(ts_inv);
        }
    }

    CertificationReport {
        ok,
        status: if ok { "certified".into() } else { "failed".into() },
        engine,
        engine_label,
        clearnc_version: version,
        program_name: res.program_name,
        flavor,
        controller: ctrl_name,
        sections_checked: setups.len(),
        blocks_checked: total_blocks,
        envelope_summary,
        invariants_verified,
        failures,
        cli_repro_cmd,
        tool_setup_certified,
        note: fallback_note,
    }
}

/// Format a human-readable CLI certificate / rejection banner from a `CertificationReport`.
pub fn format_human_certificate(report: &CertificationReport) -> String {
    let mut out = String::new();
    if report.ok {
        out.push_str("======================================================================\n");
        out.push_str(&format!(
            "CERTIFIED SAFE — PROOF-CARRYING G-CODE CERTIFICATE ({})\n",
            if report.engine == ENGINE_LEAN4 {
                "LEAN 4"
            } else {
                "SAFETY GATE"
            }
        ));
        out.push_str("======================================================================\n");
        out.push_str(&format!("Engine:           {}\n", report.engine_label));
        out.push_str(&format!(
            "Program:          {} ({} / {})\n",
            report.program_name.as_deref().unwrap_or("program"),
            report.flavor,
            report.controller
        ));
        out.push_str(&format!(
            "Sections Checked: {} ({} NC blocks verified)\n",
            report.sections_checked, report.blocks_checked
        ));
        out.push_str(&format!("Safety Envelope:  {}\n", report.envelope_summary));
        out.push_str("Proven Theorems (zero sorry, standard Lean 4 axioms):\n");
        for inv in &report.invariants_verified {
            out.push_str(&format!(
                "  [PROVED] {:<44} : {}\n",
                inv.theorem, inv.summary
            ));
        }
        out.push_str("======================================================================\n");
    } else {
        for f in &report.failures {
            out.push_str("======================================================================\n");
            out.push_str("SAFETY VIOLATION DETECTED — PROGRAM REJECTED\n");
            out.push_str("======================================================================\n");
            out.push_str(&format!("Engine:    {}\n", report.engine_label));
            out.push_str(&format!("Section:   {}\n", f.setup));
            out.push_str(&format!("Line:      {}\n", f.line));
            out.push_str(&format!("Violation: {}\n", f.code));
            out.push_str(&format!("Detail:    {}\n", f.message));
            if !f.gcode_line.is_empty() {
                out.push_str(&format!("G-Code:    {}\n", f.gcode_line));
            }
            out.push_str("======================================================================\n");
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    fn load_example(rel: &str) -> String {
        std::fs::read_to_string(PathBuf::from(env!("CARGO_MANIFEST_DIR")).join(rel)).unwrap()
    }

    #[test]
    fn wasm_safety_gate_certifies_all_four_flavors() {
        let cases = [
            ("examples/drive_shaft_lathe.cnc", None),
            ("examples/hb401_threaded_body_id_lathe.cnc", None),
            ("examples/large_plate_strap_g68_mill3.cnc", None),
            ("examples/manifold_5sided_mill5.cnc", Some("fanuc_5axis")),
            ("examples/manifold_5sided_mill5.cnc", Some("haas_umc750")),
            ("examples/manifold_5sided_mill5.cnc", Some("siemens_840d")),
            ("examples/impeller_hub_tube_mill5.cnc", Some("fanuc_5axis")),
            ("examples/impeller_hub_tube_mill5.cnc", Some("haas_umc750")),
            ("examples/impeller_hub_tube_mill5.cnc", Some("siemens_840d")),
            ("examples/drive_hub_integrex_i200st.cnc", None),
            ("examples/drive_hub_integrex_i200st.cnc", Some("okuma_multus_u3000")),
        ];
        for (path, ctrl) in cases {
            let req = CertifyRequest {
                source: load_example(path),
                controller: ctrl.map(str::to_string),
                tooling_map: None,
                tool_offsets: None,
                program_number: None,
                optimize_tool_changes: None,
                resolution: None,
                mill3_post: None,
                lathe_post: None,
                has_probe: None,
                pickup_mode: None,
                gcode_override: None,
            };
            let report = certify_program(
                &req,
                &CertifyExecOptions {
                    force_wasm_engine: true,
                    ..Default::default()
                },
            );
            assert!(
                report.ok && report.status == "certified",
                "Expected wasm_safety_gate certified for {path} ({ctrl:?}), got: {:?}",
                report.failures
            );
            assert_eq!(report.engine, ENGINE_WASM);
            assert!(!report.invariants_verified.is_empty());
        }
    }

    #[test]
    fn wasm_safety_gate_rejects_crash_mutations_with_context() {
        let src = load_example("examples/drive_hub_integrex_i200st.cnc");
        let bad_gcode = "%\nO6001\nM200\nM03 S1000\nM30\n%\n".to_string();
        let req = CertifyRequest {
            source: src,
            controller: None,
            tooling_map: None,
            tool_offsets: None,
            program_number: None,
            optimize_tool_changes: None,
            resolution: None,
            mill3_post: None,
            lathe_post: None,
            has_probe: None,
            pickup_mode: None,
            gcode_override: Some(GcodeOverride::Single(bad_gcode)),
        };
        let report = certify_program(
            &req,
            &CertifyExecOptions {
                force_wasm_engine: true,
                ..Default::default()
            },
        );
        assert!(!report.ok);
        assert_eq!(report.status, "failed");
        assert_eq!(report.failures.len(), 1);
        assert_eq!(report.failures[0].code, "TURN_SPINDLE_IN_CAXIS_MILL_MODE");
        assert_eq!(report.failures[0].line, 4);
        assert_eq!(report.failures[0].gcode_line, "M03 S1000");
        assert!(report.failures[0].context.iter().any(|c| c.is_error && c.line == 4));
    }

    #[test]
    fn compile_failure_returns_structured_failed_report() {
        let req = CertifyRequest {
            source: "this is not valid clearnc syntax".into(),
            controller: None,
            tooling_map: None,
            tool_offsets: None,
            program_number: None,
            optimize_tool_changes: None,
            resolution: None,
            mill3_post: None,
            lathe_post: None,
            has_probe: None,
            pickup_mode: None,
            gcode_override: None,
        };
        let report = certify_program(
            &req,
            &CertifyExecOptions {
                force_wasm_engine: true,
                ..Default::default()
            },
        );
        assert!(!report.ok);
        assert_eq!(report.status, "failed");
        assert_eq!(report.failures[0].code, "COMPILE_FAILED");
        assert_eq!(report.failures[0].setup, "compile");
    }

    #[test]
    fn swept_path_rejects_midflight_clamp_slice_with_endpoints_outside() {
        let src = load_example("examples/large_plate_strap_g68_mill3.cnc");
        // Clamp `left_strap` is X=[-132,-104], Y=[-22,22], Z=[0,16].
        // Start at (-150, 0, 10) [outside], rapid to (-80, 0, 10) [outside] -> slices straight through clamp mid-flight!
        let bad_gcode = concat!(
            "%\nO3001\n",
            "G90 G17 G21 G40 G49 G80\n",
            "G91 G28 Z0.\n",
            "G90\n",
            "T1 M06\n",
            "G54\n",
            "S6000 M03\n",
            "G00 X-150. Y0.\n",
            "G43 H1 Z10.\n",
            "G00 X-80. Y0. Z10.\n",
            "M05\n",
            "G91 G28 Z0.\n",
            "G90\n",
            "M30\n%\n"
        )
        .to_string();
        let req = CertifyRequest {
            source: src,
            controller: None,
            tooling_map: None,
            tool_offsets: None,
            program_number: None,
            optimize_tool_changes: None,
            resolution: None,
            mill3_post: None,
            lathe_post: None,
            has_probe: None,
            pickup_mode: None,
            gcode_override: Some(GcodeOverride::Single(bad_gcode)),
        };
        let wasm_report = certify_program(
            &req,
            &CertifyExecOptions {
                force_wasm_engine: true,
                ..Default::default()
            },
        );
        assert!(!wasm_report.ok);
        assert_eq!(wasm_report.failures[0].code, "RAPID_INTO_KEEPOUT_BOX(left_strap)");
        assert_eq!(wasm_report.failures[0].line, 11);

        if resolve_certifier_bin(None).is_some() {
            let lean_report = certify_program(&req, &CertifyExecOptions::default());
            assert_eq!(lean_report.engine, ENGINE_LEAN4);
            assert!(!lean_report.ok);
            assert_eq!(lean_report.failures[0].code, "RAPID_INTO_KEEPOUT_BOX(left_strap)");
            assert_eq!(lean_report.failures[0].line, 11);
        }
    }

    #[test]
    fn fail_closed_rejects_unrecognized_gcode_and_unverified_macros() {
        let src = load_example("examples/large_plate_strap_g68_mill3.cnc");
        for (bad_line, expected_code) in [
            ("G12 I10. F500.", "UNRECOGNIZED_COMMAND(G12)"),
            ("G65 P9999 X0. Y0.", "UNRECOGNIZED_COMMAND(G65 P9999)"),
            ("M98 P1234", "UNRECOGNIZED_COMMAND(M98)"),
            ("CYCLE999(1,2,3)", "UNRECOGNIZED_COMMAND(CYCLE999)"),
        ] {
            let bad_gcode = format!("%\nO3002\nG90 G21\n{bad_line}\nM30\n%\n");
            let req = CertifyRequest {
                source: src.clone(),
                controller: None,
                tooling_map: None,
                tool_offsets: None,
                program_number: None,
                optimize_tool_changes: None,
                resolution: None,
                mill3_post: None,
                lathe_post: None,
                has_probe: None,
                pickup_mode: None,
                gcode_override: Some(GcodeOverride::Single(bad_gcode)),
            };
            let wasm_report = certify_program(
                &req,
                &CertifyExecOptions {
                    force_wasm_engine: true,
                    ..Default::default()
                },
            );
            assert!(!wasm_report.ok, "WASM gate should reject {bad_line}");
            assert_eq!(wasm_report.failures[0].code, expected_code);

            if resolve_certifier_bin(None).is_some() {
                let lean_report = certify_program(&req, &CertifyExecOptions::default());
                assert!(!lean_report.ok, "Lean kernel should reject {bad_line}");
                assert_eq!(lean_report.failures[0].code, expected_code);
            }
        }
    }

    #[test]
    fn five_axis_rejects_singularity_whip_and_clearance_sphere_violation() {
        let src = load_example("examples/impeller_hub_tube_mill5.cnc");

        // Case 1: 180-degree simultaneous RTCP table whip
        let whip_gcode = concat!(
            "%\nO5001\n",
            "G90 G17 G21 G40 G49 G80\n",
            "G91 G28 Z0.\n",
            "G90\n",
            "T1 M06\n",
            "G54\n",
            "S8000 M03\n",
            "G43.4 H1\n",
            "G00 X0. Y0. Z140. A30. C0.\n",
            "G01 X10. Y0. Z10. A30. C180. F500.\n",
            "G49\n",
            "M05\n",
            "G91 G28 Z0.\n",
            "G90\n",
            "M30\n%\n"
        )
        .to_string();

        // Case 2: Gimbal-lock pole whip (|A| <= 5 deg, ΔC = 30 deg > 15 deg max pole C-step)
        let pole_gcode = concat!(
            "%\nO5002\n",
            "G90 G17 G21 G40 G49 G80\n",
            "G91 G28 Z0.\n",
            "G90\n",
            "T1 M06\n",
            "G54\n",
            "S8000 M03\n",
            "G43.4 H1\n",
            "G00 X0. Y0. Z140. A2. C0.\n",
            "G01 X10. Y0. Z10. A2. C30. F500.\n",
            "G49\n",
            "M05\n",
            "G91 G28 Z0.\n",
            "G90\n",
            "M30\n%\n"
        )
        .to_string();

        // Case 3: Rotary re-orientation inside 135mm clearance sphere (at Z=30mm, not Z-home)
        let sphere_gcode = concat!(
            "%\nO5003\n",
            "G90 G17 G21 G40 G49 G80\n",
            "G91 G28 Z0.\n",
            "G90\n",
            "T1 M06\n",
            "G54\n",
            "S8000 M03\n",
            "G00 X0. Y0. Z30.\n",
            "G00 A45. C90.\n",
            "M05\n",
            "G91 G28 Z0.\n",
            "G90\n",
            "M30\n%\n"
        )
        .to_string();

        for (gcode, expected_code) in [
            (whip_gcode, "ROTARY_SINGULARITY_JUMP"),
            (pole_gcode, "GIMBAL_LOCK_POLE_WHIP"),
            (sphere_gcode, "ROTARY_INSIDE_CLEARANCE_SPHERE"),
        ] {
            let req = CertifyRequest {
                source: src.clone(),
                controller: Some("fanuc_5axis".into()),
                tooling_map: None,
                tool_offsets: None,
                program_number: None,
                optimize_tool_changes: None,
                resolution: None,
                mill3_post: None,
                lathe_post: None,
                has_probe: None,
                pickup_mode: None,
                gcode_override: Some(GcodeOverride::Single(gcode)),
            };
            let wasm_report = certify_program(
                &req,
                &CertifyExecOptions {
                    force_wasm_engine: true,
                    ..Default::default()
                },
            );
            assert!(!wasm_report.ok, "WASM gate should reject {expected_code}");
            assert_eq!(wasm_report.failures[0].code, expected_code);

            if resolve_certifier_bin(None).is_some() {
                let lean_report = certify_program(&req, &CertifyExecOptions::default());
                assert!(!lean_report.ok, "Lean kernel should reject {expected_code}");
                assert_eq!(lean_report.failures[0].code, expected_code);
            }
        }
    }

    #[test]
    fn new_six_safety_gates_parity_between_wasm_and_lean4() {
        let mill3_src = load_example("examples/large_plate_strap_g68_mill3.cnc");
        let mill5_src = load_example("examples/impeller_hub_tube_mill5.cnc");
        let millturn_src = load_example("examples/drive_hub_integrex_i200st.cnc");

        // 1. ARC_GEOMETRY_INCONSISTENT (Mill3: rStart=10mm, rEnd=15mm)
        let mill3_bad_arc = concat!(
            "%\nO4001\n",
            "G90 G17 G21 G40 G49 G80\n",
            "G91 G28 Z0.\nG90\n",
            "T1 M06\nG54\nS6000 M03\n",
            "G00 X10. Y0.\nG43 H1 Z5.\n",
            "G01 Z-2. F200.\n",
            "G02 X0. Y15. I-10. J0. F400.\n",
            "G00 Z35.\nM05\nG91 G28 Z0.\nG90\nM30\n%\n"
        )
        .to_string();

        // 2. ARC_INTO_KEEPOUT_BOX(left_strap) (Mill3: left_strap is X=[-132,-104], Y=[-22,22], Z=[0,16])
        // Arc centered at (-118, 0) with R=20mm at Z=10mm sweeps right through left_strap!
        let mill3_arc_clamp = concat!(
            "%\nO4002\n",
            "G90 G17 G21 G40 G49 G80\n",
            "G91 G28 Z0.\nG90\n",
            "T1 M06\nG54\nS6000 M03\n",
            "G00 X-138. Y0.\nG43 H1 Z10.\n",
            "G02 X-98. Y0. I20. J0. F400.\n",
            "G00 Z35.\nM05\nG91 G28 Z0.\nG90\nM30\n%\n"
        )
        .to_string();

        // 3. COMP_ON_ARC_MOVE (Mill3: activating G41 directly on G02 arc)
        let mill3_comp_on_arc = concat!(
            "%\nO4003\n",
            "G90 G17 G21 G40 G49 G80\n",
            "G91 G28 Z0.\nG90\n",
            "T1 M06\nG54\nS6000 M03\n",
            "G00 X10. Y0.\nG43 H1 Z5.\n",
            "G01 Z-2. F200.\n",
            "G41 D1 G02 X0. Y10. I-10. J0. F400.\n",
            "G40\nG00 Z35.\nM05\nG91 G28 Z0.\nG90\nM30\n%\n"
        )
        .to_string();

        // 4. COMP_ACTIVE_AT_TOOL_CHANGE_OR_END (Mill3: G41 active at M30 without G40)
        let mill3_comp_leak_end = concat!(
            "%\nO4004\n",
            "G90 G17 G21 G40 G49 G80\n",
            "G91 G28 Z0.\nG90\n",
            "T1 M06\nG54\nS6000 M03\n",
            "G00 X10. Y0.\nG43 H1 Z5.\n",
            "G41 D1 G01 X20. Y0. F400.\n",
            "G00 Z35.\nM05\nG91 G28 Z0.\nG90\nM30\n%\n"
        )
        .to_string();

        // 5. TAPPING_MODAL_CONFLICT (Mill3: G84 rigid tap while G05.1 Q1 smoothing is active)
        let mill3_tap_smooth = concat!(
            "%\nO4005\n",
            "G90 G17 G21 G40 G49 G80\n",
            "G91 G28 Z0.\nG90\n",
            "T1 M06\nG54\nS600 M03\n",
            "G05.1 Q1\n",
            "G00 X10. Y10.\nG43 H1 Z10.\n",
            "M29 S600\n",
            "G84 X10. Y10. Z-15. R3. F600.\n",
            "G80\nG05.1 Q0\nG00 Z35.\nM05\nG91 G28 Z0.\nG90\nM30\n%\n"
        )
        .to_string();

        // 5b. TAPPING_MODAL_CONFLICT (Mill5 Siemens 840D: CYCLE84 under CYCLE832)
        let mill5_siemens_tap = concat!(
            "%_N_TEST_MPF\n",
            "G90 G17 G71 G40 G80\n",
            "SUPA G00 Z0.\n",
            "T=\"TAP_M6\"\nM06\nD1\nG54\nS600 M03\n",
            "CYCLE832(0.01,11211)\n",
            "G00 X10. Y10. Z10.\n",
            "CYCLE84(10.,0.,2.,-15.,0.,0.,3,,1.,0.,600.,600.)\n",
            "CYCLE832()\n",
            "M05\nSUPA G00 Z0.\nM30\n"
        )
        .to_string();

        // 1b. ARC_GEOMETRY_INCONSISTENT (MillTurn C-axis G17 I/J arc)
        let millturn_bad_arc = concat!(
            "%\nO6009\n",
            "M200\n",
            "G17 G90\n",
            "M203 S4000\n",
            "G00 X10. Y0. Z10.\n",
            "G02 X0. Y15. I-10. J0. F300.\n",
            "M205\n",
            "M202\n",
            "M30\n%\n"
        )
        .to_string();

        let cases = [
            (&mill3_src, None, mill3_bad_arc, "ARC_GEOMETRY_INCONSISTENT"),
            (&mill3_src, None, mill3_arc_clamp, "ARC_INTO_KEEPOUT_BOX(left_strap)"),
            (&mill3_src, None, mill3_comp_on_arc, "COMP_ON_ARC_MOVE"),
            (&mill3_src, None, mill3_comp_leak_end, "COMP_ACTIVE_AT_TOOL_CHANGE_OR_END"),
            (&mill3_src, None, mill3_tap_smooth, "TAPPING_MODAL_CONFLICT"),
            (&mill5_src, Some("siemens_840d"), mill5_siemens_tap, "TAPPING_MODAL_CONFLICT"),
            (&millturn_src, None, millturn_bad_arc, "ARC_GEOMETRY_INCONSISTENT"),
        ];

        for (src, ctrl, gcode, expected_code) in cases {
            let req = CertifyRequest {
                source: src.clone(),
                controller: ctrl.map(str::to_string),
                tooling_map: None,
                tool_offsets: None,
                program_number: None,
                optimize_tool_changes: None,
                resolution: None,
                mill3_post: None,
                lathe_post: None,
                has_probe: None,
                pickup_mode: None,
                gcode_override: Some(GcodeOverride::Single(gcode)),
            };
            let wasm_report = certify_program(
                &req,
                &CertifyExecOptions {
                    force_wasm_engine: true,
                    ..Default::default()
                },
            );
            assert!(
                !wasm_report.ok,
                "WASM gate should reject {expected_code}, got certified"
            );
            assert_eq!(
                wasm_report.failures[0].code, expected_code,
                "WASM mismatch for {expected_code}"
            );

            if resolve_certifier_bin(None).is_some() {
                let lean_report = certify_program(&req, &CertifyExecOptions::default());
                assert_eq!(lean_report.engine, ENGINE_LEAN4);
                assert!(
                    !lean_report.ok,
                    "Lean kernel should reject {expected_code}, got certified"
                );
                assert_eq!(
                    lean_report.failures[0].code, expected_code,
                    "Lean mismatch for {expected_code}"
                );
                assert_eq!(
                    wasm_report.failures[0].line, lean_report.failures[0].line,
                    "Line number parity mismatch for {expected_code}"
                );
            }
        }

        // 6. HOLDER_INTO_KEEPOUT_BOX(clamp) — direct Mill3 & Mill5 parity test with holder_dia=40mm, flute_len=20mm
        // Clamp box: X=[20,40], Y=[-10,10], Z=[0,25].
        // Tool tip at (8, 0, -5): flute clears clamp laterally (8 < 20),
        // but holder bottom = -5 + 20 = 15 <= 25 AND closest XY distance = 12mm <= holderRad 20mm -> CLIPS!
        let holder_crash_mill3 = concat!(
            "%\nO4006\n",
            "G90 G17 G21 G40 G49 G80\n",
            "G91 G28 Z0.\nG90\n",
            "T1 M06\nG54\nS6000 M03\n",
            "G00 X8. Y0.\nG43 H1 Z10.\n",
            "G01 Z-5. F200.\n",
            "G00 Z35.\nM05\nG91 G28 Z0.\nG90\nM30\n%\n"
        );
        let mill3_env = Mill3Envelope {
            dialect: Mill3DialectKind::IsoGeneric,
            bounds: AxisBoundsUm {
                x_min: -400_000,
                x_max: 400_000,
                y_min: -250_000,
                y_max: 250_000,
                z_min: -300_000,
                z_max: 300_000,
            },
            retract_z_um: 35_000,
            clearance_z_um: 2_000,
            base_clearance_z_um: 2_000,
            plunge_margin_z_um: 500,
            vise_z_um: -50_000,
            keep_outs: vec![KeepOutBoxUm {
                name: "clamp".into(),
                x_min: 20_000,
                x_max: 40_000,
                y_min: -10_000,
                y_max: 10_000,
                z_min: 0,
                z_max: 25_000,
            }],
            stage_keep_outs: Vec::new(),
            stage_surface: None,
            holder_rad_um: 20_000,
            flute_len_um: 20_000,
        };
        let wasm_holder_err = check_mill3_wasm(&mill3_env, holder_crash_mill3).unwrap_err();
        assert_eq!(wasm_holder_err.code, "HOLDER_INTO_KEEPOUT_BOX(clamp)");

        #[cfg(not(target_arch = "wasm32"))]
        if let Some(bin) = resolve_certifier_bin(None) {
            let (ok, stdout, stderr) =
                invoke_lean4_raw(&bin, "mill3", &mill3_env.to_cli_args(), holder_crash_mill3)
                    .unwrap();
            assert!(!ok, "Lean kernel should reject holder collision");
            let lean_fail = parse_lean4_failure("setup_1", &stdout, &stderr, holder_crash_mill3);
            assert_eq!(lean_fail.code, "HOLDER_INTO_KEEPOUT_BOX(clamp)");
            assert_eq!(lean_fail.line, wasm_holder_err.line);
        }

        // Mill5 holder collision parity test
        let mill5_env = Mill5Envelope {
            dialect: Mill5DialectKind::FanucIso,
            bounds: AxisBoundsUm {
                x_min: -2_000_000,
                x_max: 2_000_000,
                y_min: -2_000_000,
                y_max: 2_000_000,
                z_min: -1_000_000,
                z_max: 1_000_000,
            },
            rot_bounds: RotaryBoundsMdeg {
                a_min: -120_000,
                a_max: 120_000,
                b_min: -120_000,
                b_max: 120_000,
                c_min: -360_000,
                c_max: 360_000,
            },
            retract_z_um: 35_000,
            clearance_z_um: 2_000,
            safe_rotary_z_um: 15_000,
            plunge_margin_z_um: 500,
            vise_floor_z_um: -100_000,
            keep_outs: mill3_env.keep_outs.clone(),
            max_simul_rotary_step_mdeg: 45_000,
            singularity_pole_band_mdeg: 5_000,
            max_pole_c_step_mdeg: 15_000,
            clearance_sphere_rad_um: 0,
            holder_rad_um: 20_000,
            flute_len_um: 20_000,
            allow_a: true,
            allow_b: true,
            allow_c: true,
        };
        let wasm_m5_holder_err = check_mill5_wasm(&mill5_env, holder_crash_mill3).unwrap_err();
        assert_eq!(wasm_m5_holder_err.code, "HOLDER_INTO_KEEPOUT_BOX(clamp)");

        #[cfg(not(target_arch = "wasm32"))]
        if let Some(bin) = resolve_certifier_bin(None) {
            let (ok, stdout, stderr) =
                invoke_lean4_raw(&bin, "mill5", &mill5_env.to_cli_args(), holder_crash_mill3)
                    .unwrap();
            assert!(!ok, "Lean kernel should reject mill5 holder collision");
            let lean_fail = parse_lean4_failure("setup_1", &stdout, &stderr, holder_crash_mill3);
            assert_eq!(lean_fail.code, "HOLDER_INTO_KEEPOUT_BOX(clamp)");
            assert_eq!(lean_fail.line, wasm_m5_holder_err.line);
        }
    }

    #[test]
    fn hb401_cleared_id_bore_certifies_and_rejects_crash_mutations() {
        let src = load_example("examples/hb401_threaded_body_id_lathe.cnc");
        let base_req = CertifyRequest {
            source: src.clone(),
            controller: None,
            tooling_map: None,
            tool_offsets: None,
            program_number: None,
            optimize_tool_changes: None,
            resolution: None,
            mill3_post: None,
            lathe_post: None,
            has_probe: None,
            pickup_mode: None,
            gcode_override: None,
        };

        // 1. Clean HB401 ID-grooving inside drilled & bored Ø21.95mm x Z-48mm cavity certifies on BOTH engines!
        let wasm_ok = certify_program(
            &base_req,
            &CertifyExecOptions {
                force_wasm_engine: true,
                ..Default::default()
            },
        );
        assert!(
            wasm_ok.ok && wasm_ok.status == "certified",
            "Expected wasm_safety_gate to certify HB401 ID lathe program, got: {:?}",
            wasm_ok.failures
        );
        assert_eq!(wasm_ok.engine, ENGINE_WASM);

        #[cfg(not(target_arch = "wasm32"))]
        if resolve_certifier_bin(None).is_some() {
            let lean_ok = certify_program(&base_req, &CertifyExecOptions::default());
            assert_eq!(lean_ok.engine, ENGINE_LEAN4);
            assert!(
                lean_ok.ok && lean_ok.status == "certified",
                "Expected lean4_kernel to certify HB401 ID lathe program, got: {:?}",
                lean_ok.failures
            );
        }

        // Compile HB401 once to inject targeted crash mutations into the real emitted G-code.
        let compiled = compile_program_with_config_and_pickup(
            &src,
            &CompileOptions::default(),
            None,
            None,
        );
        assert!(compiled.ok, "HB401 should compile cleanly");
        let base_gcode = match compiled.gcode.expect("HB401 should produce G-code") {
            CompiledGcode::Single(g) => g,
            CompiledGcode::Setups(ms) => ms.into_iter().next().unwrap().1,
        };

        // 2. Crash mutation A: rapid plunge WIDER than Ø21.95mm cleared bore (X22.0 > 21.95)
        assert!(base_gcode.contains("G00 X17.95 Z2."));
        let wider_crash = base_gcode.replacen("G00 X17.95 Z2.", "G00 X22.0 Z2.", 1);

        // 3. Crash mutation B: rapid plunge DEEPER than Z-48.0mm cleared bore (Z-50. < -48.)
        assert!(base_gcode.contains("\nZ-40.\n"));
        let deeper_crash = base_gcode.replacen("\nZ-40.\n", "\nZ-50.\n", 1);

        for (label, mutated) in [("wider_than_bore", wider_crash), ("deeper_than_bore", deeper_crash)] {
            let mut_req = CertifyRequest {
                gcode_override: Some(GcodeOverride::Single(mutated)),
                ..base_req.clone()
            };
            let wasm_res = certify_program(
                &mut_req,
                &CertifyExecOptions {
                    force_wasm_engine: true,
                    ..Default::default()
                },
            );
            assert!(
                !wasm_res.ok,
                "WASM safety gate must reject {label} mutation!"
            );
            assert_eq!(
                wasm_res.failures[0].code, "RAPID_PLUNGE_INTO_UNCUT_STOCK",
                "WASM violation code mismatch for {label}"
            );

            #[cfg(not(target_arch = "wasm32"))]
            if resolve_certifier_bin(None).is_some() {
                let lean_res = certify_program(&mut_req, &CertifyExecOptions::default());
                assert_eq!(lean_res.engine, ENGINE_LEAN4);
                assert!(
                    !lean_res.ok,
                    "Lean 4 kernel must reject {label} mutation!"
                );
                assert_eq!(
                    lean_res.failures[0].code, "RAPID_PLUNGE_INTO_UNCUT_STOCK",
                    "Lean violation code mismatch for {label}"
                );
                assert_eq!(
                    wasm_res.failures[0].line, lean_res.failures[0].line,
                    "Line parity mismatch between WASM and Lean for {label}"
                );
            }
        }
    }

    #[test]
    fn pr26_31_six_new_safety_gates_parity_between_wasm_and_lean4() {
        let lathe_src = load_example("examples/drive_shaft_lathe.cnc");
        let mill3_src = load_example("examples/large_plate_strap_g68_mill3.cnc");
        let mill5_src = load_example("examples/manifold_5sided_mill5.cnc");
        let millturn_src = load_example("examples/drive_hub_integrex_i200st.cnc");

        // 1a. TAP_WITHOUT_PRIOR_DRILL (Mill3 Fanuc/ISO)
        let mill3_tap_no_drill = concat!(
            "%\nO4101\n",
            "G90 G17 G21 G40 G49 G80\n",
            "G91 G28 Z0.\nG90\n",
            "T2 M06\nG54\nS600 M03\n",
            "G00 X20. Y10.\nG43 H2 Z10.\n",
            "M29 S600\n",
            "G99 G84 X20. Y10. Z-12. R3. F600.\n",
            "G80\nG00 Z35.\nM05\nG91 G28 Z0.\nG90\nM30\n%\n"
        )
        .to_string();

        // 1b. TAP_WITHOUT_PRIOR_DRILL (Mill3 Siemens MCALL CYCLE84 without prior drill)
        let mill3_siemens_mcall_tap_no_drill = concat!(
            "%_N_TAP_TEST_MPF\n",
            "G17 G40 G90 G71 G94\n",
            "SUPA G00 Z0. D0\n",
            "T=\"TAP_M6\"\nM06\nD1\nG54\nS600 M03\n",
            "MCALL CYCLE84(10.,0.,2.,-12.,0.,0.,3,,1.,0.,600.,600.)\n",
            "X20. Y10.\n",
            "MCALL\n",
            "M05\nSUPA G00 Z0. D0\nM30\n"
        )
        .to_string();

        // 1c. TAP_WITHOUT_PRIOR_DRILL (Mill5 wrong work plane: drilled top face, tapped tilted face)
        let mill5_tap_wrong_plane = concat!(
            "%\nO5101\n",
            "G90 G17 G21 G40 G49 G80\n",
            "G91 G28 Z0.\nG90\n",
            "T1 M06\nG54\nS3000 M03\n",
            "G00 G43 H1 Z30.\n",
            "G99 G83 X0. Y0. Z-16. R2. Q4. F400.\n",
            "G80\n",
            "G91 G28 Z0.\nG90\n",
            "G68.2 X45. Y0. Z-24. I90. J90. K0.\n",
            "G53.1\n",
            "G99 G84 X0. Y0. Z-11. R2. F750.\n",
            "G80\nG69\nM05\nG91 G28 Z0.\nG90\nM30\n%\n"
        )
        .to_string();

        // 1d. TAP_WITHOUT_PRIOR_DRILL (Lathe centerline G84 without pilot)
        let lathe_tap_no_pilot = concat!(
            "%\nO1101\n",
            "G21 G40 G99 G18\n",
            "G54\n",
            "G00 X160. Z50.\n",
            "T0404\n",
            "G97 S500 M03\n",
            "G00 X0. Z2.\n",
            "G84 Z-15. F1.25\n",
            "G80\n",
            "G00 X160. Z50.\n",
            "M05\nM30\n%\n"
        )
        .to_string();

        // 1e. TAP_WITHOUT_PRIOR_DRILL (MillTurn C-axis G84 without prior drill)
        let millturn_caxis_tap_no_drill = concat!(
            "%\nO6101\n",
            "M200\nG17 G90\n",
            "M203 S600\n",
            "G99 G84 X8. Y0. Z-10. R2. F750.\n",
            "G80\nM205\nM202\nM30\n%\n"
        )
        .to_string();

        // 2a. DIALECT_COMMAND_FORBIDDEN(G52) (Mill3 Siemens)
        let mill3_siemens_g52 = concat!(
            "%_N_DIALECT_MPF\n",
            "G17 G40 G90 G71 G94\n",
            "G52 X10. Y5. Z0.\n",
            "M30\n"
        )
        .to_string();

        // 2b. DIALECT_COMMAND_FORBIDDEN(G56) (Mill3 Okuma bare G56 without H)
        let mill3_okuma_bare_g56 = concat!(
            "O4102\n",
            "G90 G17 G21 G40 G80\n",
            "G56\n",
            "M02\n"
        )
        .to_string();

        // 2c. DIALECT_COMMAND_FORBIDDEN(G254) (Mill5 Fanuc with Haas DWO)
        let mill5_fanuc_g254 = concat!(
            "%\nO5102\n",
            "G90 G17 G21 G40 G49 G80\n",
            "G254\n",
            "M30\n%\n"
        )
        .to_string();

        // 3a. FORBIDDEN_ROTARY_AXIS(B) (Mill5 A/C trunnion fanuc_5axis receives raw B0.)
        let mill5_ac_forbidden_b = concat!(
            "%\nO5103\n",
            "G90 G17 G21 G40 G49 G80\n",
            "G91 G28 Z0.\nG90\n",
            "G00 A0. B0. C0.\n",
            "M30\n%\n"
        )
        .to_string();

        // 3b. FORBIDDEN_ROTARY_AXIS(A) (Mill5 B/C trunnion haas_umc750 receives raw A0.)
        let mill5_bc_forbidden_a = concat!(
            "%\nO5104\n",
            "G90 G17 G21 G40 G49 G80\n",
            "G53 G00 Z0.\n",
            "G00 A0. B0. C0.\n",
            "M30\n%\n"
        )
        .to_string();

        // 4a. TRANS_ACTIVE_AT_TOOL_CHANGE_OR_END (Mill3 Siemens at M30)
        let mill3_trans_leak_end = concat!(
            "%_N_TRANS_MPF\n",
            "G17 G40 G90 G71 G94\n",
            "TRANS X10. Y5. Z0.\n",
            "M30\n"
        )
        .to_string();

        // 4b. TRANS_ACTIVE_AT_TOOL_CHANGE_OR_END (Mill5 Siemens at M06)
        let mill5_trans_leak_m06 = concat!(
            "%_N_TRANS5_MPF\n",
            "G17 G40 G90 G71 G94 G54\n",
            "SUPA G00 Z0. D0\n",
            "TRANS X10. Y5. Z0.\n",
            "T=\"EM10\"\nM06\n",
            "M30\n"
        )
        .to_string();

        // 5a. DEGENERATE_FULL_CIRCLE_ARC (Mill3 non-helical 5um chord gap, R=10mm)
        let mill3_degen_arc = concat!(
            "%\nO4105\n",
            "G90 G17 G21 G40 G49 G80\n",
            "G91 G28 Z0.\nG90\n",
            "T1 M06\nG54\nS6000 M03\n",
            "G00 X10. Y0.\nG43 H1 Z5.\n",
            "G01 Z-2. F200.\n",
            "G02 X10.005 Y0. I-10. J0. F400.\n",
            "G00 Z35.\nM05\nG91 G28 Z0.\nG90\nM30\n%\n"
        )
        .to_string();

        // 5b. DEGENERATE_FULL_CIRCLE_ARC (Mill5 non-helical 5um chord gap, R=10mm)
        let mill5_degen_arc = concat!(
            "%\nO5105\n",
            "G90 G17 G21 G40 G49 G80\n",
            "G91 G28 Z0.\nG90\n",
            "T1 M06\nG54\nS8000 M03\n",
            "G00 G43 H1 X10. Y0. Z30.\n",
            "G01 Z-2. F400.\n",
            "G02 X10.005 Y0. I-10. J0. F400.\n",
            "G00 Z30.\nM05\nG91 G28 Z0.\nG90\nM30\n%\n"
        )
        .to_string();

        // 5c. DEGENERATE_FULL_CIRCLE_ARC (MillTurn C-axis non-helical 5um chord gap, R=10mm)
        let millturn_degen_arc = concat!(
            "%\nO6105\n",
            "M200\nG17 G90\n",
            "M203 S4000\n",
            "G00 X10. Y0. Z10.\n",
            "G02 X10.005 Y0. I-10. J0. F300.\n",
            "M205\nM202\nM30\n%\n"
        )
        .to_string();

        // 6a. MISSING_SETUP_FLIP_STOP (Lathe G54 cut -> G55 without M00)
        let lathe_missing_flip = concat!(
            "%\nO1106\n",
            "G21 G40 G99 G18\n",
            "G54\n",
            "G00 X160. Z50.\n",
            "T0101\n",
            "G50 S2500\n",
            "G96 S180 M03\n",
            "G00 X49. Z2.\n",
            "G01 X-1. F0.22\n",
            "G00 X160. Z50.\n",
            "M05\n",
            "G55\n",
            "M30\n%\n"
        )
        .to_string();

        // 6b. MISSING_SETUP_FLIP_STOP (Lathe stale pre-cut M00 does NOT satisfy post-cut flip stop!)
        let lathe_stale_m00_flip = concat!(
            "%\nO1107\n",
            "G21 G40 G99 G18\n",
            "G54\n",
            "M00\n",
            "G00 X160. Z50.\n",
            "T0101\n",
            "G50 S2500\n",
            "G96 S180 M03\n",
            "G00 X49. Z2.\n",
            "G01 X-1. F0.22\n",
            "G00 X160. Z50.\n",
            "M05\n",
            "G55\n",
            "M30\n%\n"
        )
        .to_string();

        let cases: Vec<(&String, Option<&str>, String, &str)> = vec![
            (&mill3_src, Some("fanuc_mill"), mill3_tap_no_drill, "TAP_WITHOUT_PRIOR_DRILL"),
            (&mill3_src, Some("siemens_828d_mill"), mill3_siemens_mcall_tap_no_drill, "TAP_WITHOUT_PRIOR_DRILL"),
            (&mill5_src, Some("fanuc_5axis"), mill5_tap_wrong_plane, "TAP_WITHOUT_PRIOR_DRILL"),
            (&lathe_src, None, lathe_tap_no_pilot, "TAP_WITHOUT_PRIOR_DRILL"),
            (&millturn_src, None, millturn_caxis_tap_no_drill, "TAP_WITHOUT_PRIOR_DRILL"),
            (&mill3_src, Some("siemens_828d_mill"), mill3_siemens_g52, "DIALECT_COMMAND_FORBIDDEN(G52)"),
            (&mill3_src, Some("okuma_genos_m560v"), mill3_okuma_bare_g56, "DIALECT_COMMAND_FORBIDDEN(G56)"),
            (&mill5_src, Some("fanuc_5axis"), mill5_fanuc_g254, "DIALECT_COMMAND_FORBIDDEN(G254)"),
            (&mill5_src, Some("fanuc_5axis"), mill5_ac_forbidden_b, "FORBIDDEN_ROTARY_AXIS(B)"),
            (&mill5_src, Some("haas_umc750"), mill5_bc_forbidden_a, "FORBIDDEN_ROTARY_AXIS(A)"),
            (&mill3_src, Some("siemens_828d_mill"), mill3_trans_leak_end, "TRANS_ACTIVE_AT_TOOL_CHANGE_OR_END"),
            (&mill5_src, Some("siemens_840d"), mill5_trans_leak_m06, "TRANS_ACTIVE_AT_TOOL_CHANGE_OR_END"),
            (&mill3_src, Some("fanuc_mill"), mill3_degen_arc, "DEGENERATE_FULL_CIRCLE_ARC"),
            (&mill5_src, Some("fanuc_5axis"), mill5_degen_arc, "DEGENERATE_FULL_CIRCLE_ARC"),
            (&millturn_src, None, millturn_degen_arc, "DEGENERATE_FULL_CIRCLE_ARC"),
            (&lathe_src, None, lathe_missing_flip, "MISSING_SETUP_FLIP_STOP"),
            (&lathe_src, None, lathe_stale_m00_flip, "MISSING_SETUP_FLIP_STOP"),
        ];

        for (idx, (src, ctrl, gcode, expected_code)) in cases.into_iter().enumerate() {
            let req = CertifyRequest {
                source: src.clone(),
                controller: ctrl.map(str::to_string),
                tooling_map: None,
                tool_offsets: None,
                program_number: None,
                optimize_tool_changes: None,
                resolution: None,
                mill3_post: None,
                lathe_post: None,
                has_probe: None,
                pickup_mode: None,
                gcode_override: Some(GcodeOverride::Single(gcode)),
            };
            let wasm_report = certify_program(
                &req,
                &CertifyExecOptions {
                    force_wasm_engine: true,
                    ..Default::default()
                },
            );
            assert!(
                !wasm_report.ok,
                "Case #{idx}: WASM gate should reject {expected_code}, got certified"
            );
            assert_eq!(
                wasm_report.failures[0].code, expected_code,
                "Case #{idx}: WASM violation code mismatch"
            );

            #[cfg(not(target_arch = "wasm32"))]
            if resolve_certifier_bin(None).is_some() {
                let lean_report = certify_program(&req, &CertifyExecOptions::default());
                assert_eq!(lean_report.engine, ENGINE_LEAN4);
                assert!(
                    !lean_report.ok,
                    "Case #{idx}: Lean kernel should reject {expected_code}, got certified"
                );
                assert_eq!(
                    lean_report.failures[0].code, expected_code,
                    "Case #{idx}: Lean violation code mismatch"
                );
                assert_eq!(
                    wasm_report.failures[0].line, lean_report.failures[0].line,
                    "Case #{idx}: Line parity mismatch between WASM ({}) and Lean ({}) for {expected_code}",
                    wasm_report.failures[0].line, lean_report.failures[0].line
                );
            }
        }

        // Positive parity checks: Okuma G56 H1 allowed, Lathe 2-setup with M00 allowed, Siemens CYCLE800 Euler B-slot exempt
        let okuma_g56_h1_ok = concat!(
            "O4199\n",
            "G90 G17 G21 G40 G80\n",
            "G30 P1\n",
            "T1 M06\n",
            "G15 H1\n",
            "S6000 M03\n",
            "G00 X0. Y0.\n",
            "G56 H1 Z10.\n",
            "G01 Z-2. F400.\n",
            "G00 Z35.\n",
            "M05\nG30 P1\nM02\n"
        )
        .to_string();
        let lathe_flip_ok = concat!(
            "%\nO1199\n",
            "G21 G40 G99 G18\n",
            "G54\n",
            "G00 X160. Z50.\n",
            "T0101\n",
            "G50 S2500\n",
            "G96 S180 M03\n",
            "G00 X49. Z2.\n",
            "G01 X-1. F0.22\n",
            "G00 X160. Z50.\n",
            "M05\n",
            "M00\n",
            "G55\n",
            "G96 S180 M03\n",
            "G00 X49. Z2.\n",
            "G01 X-1. F0.22\n",
            "G00 X160. Z50.\n",
            "M05\nM30\n%\n"
        )
        .to_string();
        for (label, src, ctrl, gcode) in [
            ("okuma_g56_h1", &mill3_src, Some("okuma_genos_m560v"), okuma_g56_h1_ok),
            ("lathe_flip_with_m00", &lathe_src, None, lathe_flip_ok),
        ] {
            let req = CertifyRequest {
                source: src.clone(),
                controller: ctrl.map(str::to_string),
                tooling_map: None,
                tool_offsets: None,
                program_number: None,
                optimize_tool_changes: None,
                resolution: None,
                mill3_post: None,
                lathe_post: None,
                has_probe: None,
                pickup_mode: None,
                gcode_override: Some(GcodeOverride::Single(gcode)),
            };
            let wasm_ok = certify_program(
                &req,
                &CertifyExecOptions {
                    force_wasm_engine: true,
                    ..Default::default()
                },
            );
            assert!(
                wasm_ok.ok,
                "Positive case {label} failed on WASM: {:?}",
                wasm_ok.failures
            );
            #[cfg(not(target_arch = "wasm32"))]
            if resolve_certifier_bin(None).is_some() {
                let lean_ok = certify_program(&req, &CertifyExecOptions::default());
                assert!(
                    lean_ok.ok,
                    "Positive case {label} failed on Lean: {:?}",
                    lean_ok.failures
                );
            }
        }
    }
}
