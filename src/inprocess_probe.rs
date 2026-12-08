//! Closed-Loop In-Process Probing & Adaptive Tool-Wear Compensation for ClearNC 3-axis milling.
//!
//! Supports two zero-breakage invocation forms:
//! 1. Inline on finish operations (`profile_inside`, `profile_outside`, `pocket`):
//!    `verify_size: { tol: 0.015mm, max_adjust: 0.05mm, recut: true }`
//!    or `in_process_probe: true` / `in_process_probe: { ... }`
//! 2. Explicit declarative `probe_adjust` operation:
//!    `probe_adjust { contour: left_slot, tool: em_6, z_depth: -4mm, tol: 0.015mm, max_adjust: 0.05mm, recut: true }`
//!
//! Emits dual-mode shop-floor G-code matching ClearNC's `PickupMode`:
//! - **Probe mode** (Renishaw Inspection Plus on Fanuc / Mitsubishi M80 / Haas / Mazak / Syntec /
//!   Brother, `CYCLE977` + `_OVR` + `$TC_DP12` on Siemens 828D/840D, `CALL OO10` + `VTOFD` on
//!   Okuma OSP-M) with strict `max_adjust` safety alarm clamping and optional conditional spring recut.
//! - **Manual / Guided mode** (non-probed machines): structured `M00` operator gauge-check stop
//!   with exact nominal target, tolerance band, `D`-offset register, sign guidance, and optional
//!   post-adjustment spring pass — zero broken macro calls.

use std::collections::HashMap;

use serde::{Deserialize, Serialize};
use serde_json::json;

use crate::diagnostics::{SourceSpan, ValidationReport};
use crate::expander::{EvalVal, EvaluatedContour, ExpandedOp, ExpandedProgram, ExpandedSetup, Transform2D};
use crate::machines::{ControllerDialect, SafeHomeStyle};
use crate::motion::{Move, ToolSlot};
use crate::units::Dimension;
use crate::validator::{resolve_mill_comp_mode, MillCompMode};

pub const DEFAULT_TOL_MM: f64 = 0.015;
pub const DEFAULT_MIN_MAX_ADJUST_MM: f64 = 0.05;

/// Classification of the probed feature geometry.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ProbeFeatureKind {
    Bore,
    Boss,
    Pocket,
    Slot,
    Web,
}

impl ProbeFeatureKind {
    pub fn parse(s: &str) -> Option<Self> {
        match s.to_ascii_lowercase().as_str() {
            "bore" | "hole" => Some(Self::Bore),
            "boss" | "spigot" | "cylinder" => Some(Self::Boss),
            "pocket" => Some(Self::Pocket),
            "slot" | "groove" => Some(Self::Slot),
            "web" | "island" | "rib" => Some(Self::Web),
            _ => None,
        }
    }

    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Bore => "bore",
            Self::Boss => "boss",
            Self::Pocket => "pocket",
            Self::Slot => "slot",
            Self::Web => "web",
        }
    }

    /// True when cutting inside a cavity (undersize -> decrease D radius wear to cut larger).
    pub const fn is_internal(self) -> bool {
        matches!(self, Self::Bore | Self::Pocket | Self::Slot)
    }

    /// Renishaw Inspection Plus macro P-number (`P9814` Bore/Boss, `P9812` Pocket/Web).
    pub const fn renishaw_p_code(self) -> i32 {
        match self {
            Self::Bore | Self::Boss => 9814,
            Self::Pocket | Self::Slot | Self::Web => 9812,
        }
    }

    /// Siemens SINUMERIK `CYCLE977` `_MVAR` variant code.
    pub const fn siemens_mvar(self) -> i32 {
        match self {
            Self::Bore => 101,
            Self::Boss => 102,
            Self::Pocket | Self::Slot => 103,
            Self::Web => 104,
        }
    }

    /// Okuma OSP-M `CALL OO10` `PMOD` code.
    pub const fn okuma_pmod(self, axis: ProbeAxis) -> i32 {
        match self {
            Self::Bore => 1,
            Self::Boss => 2,
            Self::Pocket | Self::Slot => match axis {
                ProbeAxis::Y => 4,
                _ => 3,
            },
            Self::Web => match axis {
                ProbeAxis::Y => 6,
                _ => 5,
            },
        }
    }
}

/// Measured dimension axis for Renishaw / Siemens / Okuma cycles.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ProbeAxis {
    Diameter,
    X,
    Y,
}

impl ProbeAxis {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Diameter => "d",
            Self::X => "x",
            Self::Y => "y",
        }
    }

    pub fn parse_str(s: &str) -> Self {
        match s.to_ascii_lowercase().as_str() {
            "x" => Self::X,
            "y" => Self::Y,
            _ => Self::Diameter,
        }
    }
}

/// Parsed inline `verify_size` / `in_process_probe` configuration attached to a milling op.
#[derive(Debug, Clone)]
pub struct InlineProbeConfig {
    pub tol_mm: f64,
    pub max_adjust_mm: f64,
    pub recut: bool,
    pub z_depth_mm: Option<f64>,
    pub probe_tool: Option<String>,
    pub axis: Option<String>,
    pub feature: Option<String>,
    pub nominal_mm: Option<f64>,
    pub manual_note: Option<String>,
}

impl Default for InlineProbeConfig {
    fn default() -> Self {
        Self {
            tol_mm: DEFAULT_TOL_MM,
            max_adjust_mm: DEFAULT_MIN_MAX_ADJUST_MM,
            recut: true,
            z_depth_mm: None,
            probe_tool: None,
            axis: None,
            feature: None,
            nominal_mm: None,
            manual_note: None,
        }
    }
}

/// Geometric measurement target derived from a ClearNC contour.
#[derive(Debug, Clone)]
pub struct MeasuredFeature {
    pub contour_name: String,
    pub feature: ProbeFeatureKind,
    pub axis: ProbeAxis,
    pub center_xy: (f64, f64),
    pub nominal_mm: f64,
    pub width_x_mm: f64,
    pub width_y_mm: f64,
}

/// Snapshot of the last finish cut performed on a named contour in the current setup,
/// enabling explicit `probe_adjust { contour: ..., recut: true }` to replay the exact
/// verified finish spring pass with `G41`/`G42` wear compensation.
#[derive(Debug, Clone)]
pub struct ContourCutSnapshot {
    pub contour_name: String,
    pub tool_name: String,
    pub is_internal: bool,
    pub z_top_mm: f64,
    pub z_bottom_mm: f64,
    pub rpm: Option<f64>,
    pub coolant: Option<String>,
    pub spring_pass_moves: Vec<Move>,
}

/// Mutable compiler context passed from `compile_mill3_with_pickup_mode` into this module.
pub struct ProbeCompileCtx<'a> {
    pub prog: &'a ExpandedProgram,
    pub setup: &'a ExpandedSetup,
    pub moves: &'a mut Vec<Move>,
    pub tools_used: &'a mut Vec<String>,
    pub active_tool: &'a mut Option<String>,
    pub last_spindle_rpm: &'a mut Option<f64>,
    pub last_coolant: &'a mut Option<String>,
    pub at_z_home: &'a mut bool,
    pub retract_z: f64,
    pub clearance_z: f64,
    pub has_probe: bool,
    pub setup_uses_g68: bool,
    pub loop_counter: &'a mut usize,
    pub snapshots: &'a HashMap<String, ContourCutSnapshot>,
}

/// Allowed subkeys inside inline `verify_size: { ... }` or `in_process_probe: { ... }`.
pub const INLINE_PROBE_KEYS: &[&str] = &[
    "tol",
    "max_adjust",
    "recut",
    "z_depth",
    "probe_tool",
    "axis",
    "feature",
    "nominal",
    "manual_note",
];

/// Allowed fields on the explicit `probe_adjust` operation.
pub const PROBE_ADJUST_KEYS: &[&str] = &[
    "contour",
    "boundary",
    "tool",
    "probe_tool",
    "feature",
    "axis",
    "z_depth",
    "tol",
    "max_adjust",
    "recut",
    "nominal",
    "manual_note",
];

fn eval_len_opt(v: Option<&EvalVal>) -> Option<f64> {
    v.and_then(EvalVal::as_qty)
        .filter(|q| matches!(q.dimension, Dimension::Length | Dimension::Diameter | Dimension::Radius))
        .map(|q| q.value)
}

fn tuple_xy(v: Option<&EvalVal>) -> Option<(f64, f64)> {
    let EvalVal::Tuple(items) = v? else {
        return None;
    };
    if items.len() < 2 {
        return None;
    }
    Some((items[0].as_qty()?.value, items[1].as_qty()?.value))
}

fn extract_poly_xy(v: Option<&EvalVal>) -> Vec<(f64, f64)> {
    let Some(EvalVal::List(items)) = v else {
        return Vec::new();
    };
    let mut pts = Vec::new();
    for it in items {
        if let EvalVal::Tuple(t) = it {
            if t.len() >= 2 {
                if let (Some(x), Some(y)) = (t[0].as_qty(), t[1].as_qty()) {
                    pts.push((x.value, y.value));
                }
            }
        } else if let EvalVal::Call { name, args, kwargs } = it {
            if name == "vertex" || name == "pt" {
                if let Some((x, y)) = tuple_xy(args.first()).or_else(|| {
                    Some((
                        kwargs.get("x").and_then(EvalVal::as_qty)?.value,
                        kwargs.get("y").and_then(EvalVal::as_qty)?.value,
                    ))
                }) {
                    pts.push((x, y));
                }
            }
        }
    }
    pts
}

/// Returns `true` when an op specifies a truthy `verify_size` or `in_process_probe` field.
pub fn has_inline_probe(op: &ExpandedOp) -> bool {
    let raw = op
        .fields
        .get("verify_size")
        .or_else(|| op.fields.get("in_process_probe"));
    match raw {
        Some(EvalVal::Bool(b)) => *b,
        Some(EvalVal::Qty(q)) if q.dimension == Dimension::Length => true,
        Some(EvalVal::Call { .. }) => true,
        _ => false,
    }
}

/// Parse inline `verify_size` / `in_process_probe` field from an op.
/// Returns `None` when omitted or explicitly `false`.
pub fn extract_inline_probe_config(op: &ExpandedOp) -> Option<Result<InlineProbeConfig, String>> {
    let (field_name, raw) = if let Some(v) = op.fields.get("verify_size") {
        ("verify_size", v)
    } else if let Some(v) = op.fields.get("in_process_probe") {
        ("in_process_probe", v)
    } else {
        return None;
    };

    match raw {
        EvalVal::Bool(false) => None,
        EvalVal::Bool(true) => Some(Ok(InlineProbeConfig::default())),
        EvalVal::Qty(q) if q.dimension == Dimension::Length => {
            let tol_mm = q.value;
            let max_adjust_mm = (tol_mm * 3.0).max(DEFAULT_MIN_MAX_ADJUST_MM);
            Some(Ok(InlineProbeConfig {
                tol_mm,
                max_adjust_mm,
                ..InlineProbeConfig::default()
            }))
        }
        EvalVal::Call { kwargs, args, .. } => {
            if !args.is_empty() {
                return Some(Err(format!(
                    "'{field_name}' does not accept positional arguments; use named keys such as '{{ tol: 0.015mm, max_adjust: 0.05mm, recut: true }}'."
                )));
            }
            for k in kwargs.keys() {
                if !INLINE_PROBE_KEYS.contains(&k.as_str()) {
                    return Some(Err(format!(
                        "Unknown key '{k}' in '{field_name}'. Allowed keys: {}.",
                        INLINE_PROBE_KEYS.join(", ")
                    )));
                }
            }
            let tol_mm = match kwargs.get("tol") {
                Some(v) => match eval_len_opt(Some(v)) {
                    Some(x) => x,
                    None => {
                        return Some(Err(format!(
                            "'{field_name}.tol' must be a length quantity (e.g. 0.015mm)."
                        )))
                    }
                },
                None => DEFAULT_TOL_MM,
            };
            let max_adjust_mm = match kwargs.get("max_adjust") {
                Some(v) => match eval_len_opt(Some(v)) {
                    Some(x) => x,
                    None => {
                        return Some(Err(format!(
                            "'{field_name}.max_adjust' must be a length quantity (e.g. 0.05mm)."
                        )))
                    }
                },
                None => (tol_mm * 3.0).max(DEFAULT_MIN_MAX_ADJUST_MM),
            };
            let recut = match kwargs.get("recut") {
                Some(v) => match v.as_bool() {
                    Some(b) => b,
                    None => {
                        return Some(Err(format!(
                            "'{field_name}.recut' must be a boolean (true or false)."
                        )))
                    }
                },
                None => true,
            };
            let z_depth_mm = match kwargs.get("z_depth") {
                Some(v) => match eval_len_opt(Some(v)) {
                    Some(x) => Some(x),
                    None => {
                        return Some(Err(format!(
                            "'{field_name}.z_depth' must be a length quantity (e.g. -4mm)."
                        )))
                    }
                },
                None => None,
            };
            let nominal_mm = match kwargs.get("nominal") {
                Some(v) => match eval_len_opt(Some(v)) {
                    Some(x) => Some(x),
                    None => {
                        return Some(Err(format!(
                            "'{field_name}.nominal' must be a length or diameter quantity."
                        )))
                    }
                },
                None => None,
            };
            let probe_tool = kwargs
                .get("probe_tool")
                .and_then(EvalVal::as_str)
                .map(str::to_string);
            let axis = kwargs.get("axis").and_then(EvalVal::as_str).map(str::to_string);
            let feature = kwargs
                .get("feature")
                .and_then(EvalVal::as_str)
                .map(str::to_string);
            let manual_note = kwargs
                .get("manual_note")
                .and_then(EvalVal::as_str)
                .map(str::to_string);
            Some(Ok(InlineProbeConfig {
                tol_mm,
                max_adjust_mm,
                recut,
                z_depth_mm,
                probe_tool,
                axis,
                feature,
                nominal_mm,
                manual_note,
            }))
        }
        _ => Some(Err(format!(
            "'{field_name}' must be a boolean (`true`/`false`), a length tolerance (`0.015mm`), or a record (`{{ tol: 0.015mm, max_adjust: 0.05mm, recut: true }}`)."
        ))),
    }
}

/// Find the first declared spindle touch probe in `tools { ... }`, honoring declaration order.
pub fn find_default_probe_tool(prog: &ExpandedProgram) -> Option<String> {
    for name in &prog.tools_declared {
        if let Some(tf) = prog.tools.get(name) {
            if let Some(tt) = tf.get("type").and_then(EvalVal::as_str) {
                if matches!(tt, "touch_probe" | "probe") {
                    return Some(name.clone());
                }
            }
        }
    }
    for (name, tf) in &prog.tools {
        if let Some(tt) = tf.get("type").and_then(EvalVal::as_str) {
            if matches!(tt, "touch_probe" | "probe") {
                return Some(name.clone());
            }
        }
    }
    None
}

/// Infer measurable feature type, axis, center, and nominal dimension from a ClearNC contour.
pub fn infer_feature_from_contour(
    contour: &EvaluatedContour,
    transform: &Transform2D,
    default_internal: bool,
    feature_override: Option<&str>,
    axis_override: Option<&str>,
    nominal_override: Option<f64>,
) -> Option<MeasuredFeature> {
    let explicit_feature = feature_override
        .filter(|s| !s.eq_ignore_ascii_case("auto"))
        .and_then(ProbeFeatureKind::parse);

    for it in &contour.items {
        if it.kind == "circle" {
            let (cx, cy) = tuple_xy(it.fields.get("center")).unwrap_or((0.0, 0.0));
            let center_xy = transform.apply_xy(cx, cy);
            let dia = eval_len_opt(it.fields.get("dia"))
                .or_else(|| eval_len_opt(it.fields.get("rad")).map(|r| r * 2.0))?
                .abs();
            let feature = explicit_feature.unwrap_or(if default_internal {
                ProbeFeatureKind::Bore
            } else {
                ProbeFeatureKind::Boss
            });
            let nominal_mm = nominal_override.unwrap_or(dia).abs();
            return Some(MeasuredFeature {
                contour_name: contour.name.clone(),
                feature,
                axis: ProbeAxis::Diameter,
                center_xy,
                nominal_mm,
                width_x_mm: dia,
                width_y_mm: dia,
            });
        }
        if it.kind == "rect" {
            let (cx, cy) = tuple_xy(it.fields.get("center")).unwrap_or((0.0, 0.0));
            let (w_raw, h_raw) = tuple_xy(it.fields.get("size"))?;
            let hw = w_raw.abs() * 0.5;
            let hh = h_raw.abs() * 0.5;
            let corners = [
                transform.apply_xy(cx - hw, cy - hh),
                transform.apply_xy(cx + hw, cy - hh),
                transform.apply_xy(cx + hw, cy + hh),
                transform.apply_xy(cx - hw, cy + hh),
            ];
            let min_x = corners.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
            let max_x = corners.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
            let min_y = corners.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
            let max_y = corners.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max);
            let wx = (max_x - min_x).abs();
            let wy = (max_y - min_y).abs();
            let center_xy = ((min_x + max_x) * 0.5, (min_y + max_y) * 0.5);

            let aspect = wx.max(wy) / wx.min(wy).max(1e-6);
            let feature = explicit_feature.unwrap_or(if default_internal {
                if aspect >= 1.5 {
                    ProbeFeatureKind::Slot
                } else {
                    ProbeFeatureKind::Pocket
                }
            } else {
                ProbeFeatureKind::Web
            });

            let axis = match axis_override.map(|s| s.to_ascii_lowercase()).as_deref() {
                Some("x") => ProbeAxis::X,
                Some("y") => ProbeAxis::Y,
                _ => {
                    // For a narrow slot/web, probe across the critical narrower width by default.
                    if wy < wx {
                        ProbeAxis::Y
                    } else {
                        ProbeAxis::X
                    }
                }
            };
            let nom_auto = match axis {
                ProbeAxis::Y => wy,
                _ => wx,
            };
            return Some(MeasuredFeature {
                contour_name: contour.name.clone(),
                feature,
                axis,
                center_xy,
                nominal_mm: nominal_override.unwrap_or(nom_auto).abs(),
                width_x_mm: wx,
                width_y_mm: wy,
            });
        }
        if it.kind == "polygon" {
            let pts: Vec<(f64, f64)> = extract_poly_xy(it.fields.get("points"))
                .into_iter()
                .map(|(x, y)| transform.apply_xy(x, y))
                .collect();
            if pts.len() >= 3 {
                let min_x = pts.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
                let max_x = pts.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
                let min_y = pts.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
                let max_y = pts.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max);
                let wx = (max_x - min_x).abs();
                let wy = (max_y - min_y).abs();
                let center_xy = ((min_x + max_x) * 0.5, (min_y + max_y) * 0.5);
                let aspect = wx.max(wy) / wx.min(wy).max(1e-6);
                let feature = explicit_feature.unwrap_or(if default_internal {
                    if aspect >= 1.5 {
                        ProbeFeatureKind::Slot
                    } else {
                        ProbeFeatureKind::Pocket
                    }
                } else {
                    ProbeFeatureKind::Web
                });
                let axis = match axis_override.map(|s| s.to_ascii_lowercase()).as_deref() {
                    Some("x") => ProbeAxis::X,
                    Some("y") => ProbeAxis::Y,
                    _ => {
                        if wy < wx {
                            ProbeAxis::Y
                        } else {
                            ProbeAxis::X
                        }
                    }
                };
                let nom_auto = match axis {
                    ProbeAxis::Y => wy,
                    _ => wx,
                };
                return Some(MeasuredFeature {
                    contour_name: contour.name.clone(),
                    feature,
                    axis,
                    center_xy,
                    nominal_mm: nominal_override.unwrap_or(nom_auto).abs(),
                    width_x_mm: wx,
                    width_y_mm: wy,
                });
            }
        }
    }
    None
}

/// Pick a safe automatic probe Z depth between `z_top` and `z_bottom` (strictly above floor & vise).
pub fn auto_probe_z_depth(z_top: f64, z_bottom: f64, jaw_top_z: Option<f64>) -> f64 {
    let depth = (z_top - z_bottom).max(0.5);
    let mid = z_top - depth * 0.5;
    let mut z = mid.min(z_top - 0.5).max(z_bottom + 0.5);
    if z > z_top - 0.25 {
        z = (z_top + z_bottom) * 0.5;
    }
    if let Some(jtz) = jaw_top_z {
        if z <= jtz + 0.5 && z_top > jtz + 1.0 {
            z = (jtz + 1.0).min(z_top - 0.5);
        }
    }
    (z * 1000.0).round() / 1000.0
}

// ---------------------------------------------------------------------------
// Static Validation (`CNC-M17`)
// ---------------------------------------------------------------------------

/// Validate inline `verify_size` / `in_process_probe` on `profile_inside`, `profile_outside`, or `pocket`.
#[allow(clippy::too_many_arguments)]
pub fn validate_inline_probe_on_op(
    op: &ExpandedOp,
    prog: &ExpandedProgram,
    tool_name: &str,
    tool: &HashMap<String, EvalVal>,
    z_top: f64,
    z_bottom: f64,
    jaw_top_z: Option<f64>,
    parallels_top_z: Option<f64>,
    s_title: &str,
    st_title: &str,
    report: &mut ValidationReport,
) {
    let Some(parsed) = extract_inline_probe_config(op) else {
        return;
    };
    let cfg = match parsed {
        Ok(c) => c,
        Err(msg) => {
            report.add_error(
                "CNC-M17",
                "invalid_inprocess_probe_config",
                msg,
                Some(op.span),
                Some(s_title),
                Some(st_title),
                Some("Use `verify_size: { tol: 0.015mm, max_adjust: 0.05mm, recut: true }` or `in_process_probe: true`."),
            );
            return;
        }
    };

    let comp_mode = resolve_mill_comp_mode(op, tool);
    if comp_mode == MillCompMode::Cam {
        report.add_error(
            "CNC-M17",
            "probe_adjust_requires_crc_comp_mode",
            format!(
                "Operation '{}' enables in-process probing/wear adjustment for tool '{}', but effective comp_mode is 'cam' (no G41/G42 D-offset active).",
                op.kind, tool_name
            ),
            Some(op.span),
            Some(s_title),
            Some(st_title),
            Some("Set `comp_mode: wear` (or `comp_mode: controller`) on this operation or tool so the controller D-register can compensate size error."),
        );
    }

    let cname = op
        .fields
        .get("contour")
        .or_else(|| op.fields.get("boundary"))
        .and_then(EvalVal::as_str);
    let Some(cname) = cname else {
        report.add_error(
            "CNC-M17",
            "probe_adjust_missing_contour",
            format!(
                "Operation '{}' enables in-process probing, which requires a named 'contour' or 'boundary' to derive nominal feature size.",
                op.kind
            ),
            Some(op.span),
            Some(s_title),
            Some(st_title),
            None,
        );
        return;
    };

    let z_depth = cfg
        .z_depth_mm
        .unwrap_or_else(|| auto_probe_z_depth(z_top, z_bottom, jaw_top_z));

    validate_common_probe_params(
        op.span,
        prog,
        cname,
        cfg.tol_mm,
        cfg.max_adjust_mm,
        z_depth,
        cfg.probe_tool.as_deref(),
        cfg.feature.as_deref(),
        cfg.axis.as_deref(),
        cfg.nominal_mm,
        jaw_top_z,
        parallels_top_z,
        s_title,
        st_title,
        report,
    );
}

/// Validate explicit `probe_adjust { contour: ..., tool: ..., z_depth: ..., tol: ..., max_adjust: ..., recut: ... }`.
#[allow(clippy::too_many_arguments)]
pub fn validate_probe_adjust_op(
    op: &ExpandedOp,
    prog: &ExpandedProgram,
    setup: &ExpandedSetup,
    jaw_top_z: Option<f64>,
    parallels_top_z: Option<f64>,
    s_title: &str,
    st_title: &str,
    report: &mut ValidationReport,
) {
    // 1. Validate tool exists
    let tool_name = op.fields.get("tool").and_then(EvalVal::as_str).unwrap_or("");
    let Some(tool) = prog.tools.get(tool_name) else {
        report.add_error(
            "CNC-U10",
            "unknown_tool",
            format!("Tool '{tool_name}' referenced by 'probe_adjust' is not declared in 'tools'."),
            Some(op.span),
            Some(s_title),
            Some(st_title),
            None,
        );
        return;
    };

    // 2. Validate contour/boundary exists
    let cname = op
        .fields
        .get("contour")
        .or_else(|| op.fields.get("boundary"))
        .and_then(EvalVal::as_str)
        .unwrap_or("");
    if cname.is_empty() || !prog.contours.contains_key(cname) {
        report.add_error(
            "CNC-M17",
            "probe_adjust_missing_contour",
            format!(
                "probe_adjust references unknown contour '{cname}'. Declare it under top-level `contour {cname} {{ ... }}`."
            ),
            Some(op.span),
            Some(s_title),
            Some(st_title),
            None,
        );
        return;
    }

    // 3. Validate cutting tool uses comp_mode: wear or controller (either on tool or on prior cut of this contour)
    let tool_comp = crate::validator::parse_mill_comp_mode(tool.get("comp_mode"))
        .ok()
        .flatten()
        .unwrap_or(MillCompMode::Cam);
    let prior_cut_uses_crc = find_prior_cut_comp_mode(setup, op, cname, tool_name, tool)
        .is_some_and(|cm| cm != MillCompMode::Cam);
    if tool_comp == MillCompMode::Cam && !prior_cut_uses_crc {
        report.add_error(
            "CNC-M17",
            "probe_adjust_requires_crc_comp_mode",
            format!(
                "probe_adjust targets tool '{tool_name}' on contour '{cname}', but neither the tool nor the prior finish pass enables cutter radius compensation (comp_mode is 'cam', so no G41/G42 D-offset is active)."
            ),
            Some(op.span),
            Some(s_title),
            Some(st_title),
            Some("Set `comp_mode: wear` (or `comp_mode: controller`) on the tool or finish operation before running `probe_adjust`."),
        );
    }

    // 4. Parse tol, max_adjust, z_depth, recut, probe_tool, feature, axis, nominal
    let tol_mm = match op.fields.get("tol") {
        Some(v) => match eval_len_opt(Some(v)) {
            Some(x) => x,
            None => {
                report.add_error(
                    "CNC-M17",
                    "probe_adjust_invalid_tol",
                    "probe_adjust.tol must be a positive length quantity (e.g. 0.015mm).",
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    None,
                );
                DEFAULT_TOL_MM
            }
        },
        None => DEFAULT_TOL_MM,
    };
    let max_adjust_mm = match op.fields.get("max_adjust") {
        Some(v) => match eval_len_opt(Some(v)) {
            Some(x) => x,
            None => {
                report.add_error(
                    "CNC-M17",
                    "probe_adjust_invalid_max_adjust",
                    "probe_adjust.max_adjust must be a positive length quantity >= tol (e.g. 0.05mm).",
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    None,
                );
                (tol_mm * 3.0).max(DEFAULT_MIN_MAX_ADJUST_MM)
            }
        },
        None => (tol_mm * 3.0).max(DEFAULT_MIN_MAX_ADJUST_MM),
    };
    let z_depth_mm = match op.fields.get("z_depth") {
        Some(v) => match eval_len_opt(Some(v)) {
            Some(x) => x,
            None => {
                report.add_error(
                    "CNC-M17",
                    "probe_adjust_invalid_z_depth",
                    "probe_adjust.z_depth must be a length quantity (e.g. -4mm).",
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    None,
                );
                -3.0
            }
        },
        None => find_prior_cut_z_bounds(setup, op, cname)
            .map(|(zt, zb)| auto_probe_z_depth(zt, zb, jaw_top_z))
            .unwrap_or(-3.0),
    };
    if let Some(rv) = op.fields.get("recut") {
        if rv.as_bool().is_none() {
            report.add_error(
                "CNC-M17",
                "invalid_inprocess_probe_config",
                "probe_adjust.recut must be a boolean (true or false).",
                Some(op.span),
                Some(s_title),
                Some(st_title),
                None,
            );
        }
    }
    let nominal_mm = match op.fields.get("nominal") {
        Some(v) => match eval_len_opt(Some(v)) {
            Some(x) => Some(x),
            None => {
                report.add_error(
                    "CNC-M17",
                    "invalid_inprocess_probe_config",
                    "probe_adjust.nominal must be a positive length or diameter quantity.",
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    None,
                );
                None
            }
        },
        None => None,
    };

    validate_common_probe_params(
        op.span,
        prog,
        cname,
        tol_mm,
        max_adjust_mm,
        z_depth_mm,
        op.fields.get("probe_tool").and_then(EvalVal::as_str),
        op.fields.get("feature").and_then(EvalVal::as_str),
        op.fields.get("axis").and_then(EvalVal::as_str),
        nominal_mm,
        jaw_top_z,
        parallels_top_z,
        s_title,
        st_title,
        report,
    );
}

#[allow(clippy::too_many_arguments)]
fn validate_common_probe_params(
    span: SourceSpan,
    prog: &ExpandedProgram,
    contour_name: &str,
    tol_mm: f64,
    max_adjust_mm: f64,
    z_depth_mm: f64,
    probe_tool: Option<&str>,
    feature: Option<&str>,
    axis: Option<&str>,
    nominal_mm: Option<f64>,
    jaw_top_z: Option<f64>,
    parallels_top_z: Option<f64>,
    s_title: &str,
    st_title: &str,
    report: &mut ValidationReport,
) {
    if tol_mm <= 0.0 {
        report.add_error(
            "CNC-M17",
            "probe_adjust_invalid_tol",
            format!("In-process probe tolerance must be strictly positive (got {tol_mm:.4}mm)."),
            Some(span),
            Some(s_title),
            Some(st_title),
            Some("Set `tol` to a positive value such as `0.015mm`."),
        );
    }
    if max_adjust_mm <= 0.0 || max_adjust_mm + 1e-9 < tol_mm {
        report.add_error(
            "CNC-M17",
            "probe_adjust_max_adjust_lt_tol",
            format!(
                "In-process probe max_adjust ({max_adjust_mm:.4}mm) must be positive and >= tol ({tol_mm:.4}mm)."
            ),
            Some(span),
            Some(s_title),
            Some(st_title),
            Some("Set `max_adjust` >= `tol` (typically 3x-5x tol, e.g. `max_adjust: 0.05mm`)."),
        );
    }
    if let Some(nom) = nominal_mm {
        if nom <= 0.0 {
            report.add_error(
                "CNC-M17",
                "invalid_inprocess_probe_config",
                format!("In-process probe nominal dimension must be strictly positive (got {nom:.3}mm)."),
                Some(span),
                Some(s_title),
                Some(st_title),
                None,
            );
        }
    }
    if let Some(fstr) = feature {
        if !fstr.eq_ignore_ascii_case("auto") && ProbeFeatureKind::parse(fstr).is_none() {
            report.add_error(
                "CNC-M17",
                "invalid_inprocess_probe_config",
                format!("Unknown probe feature '{fstr}'. Expected 'auto', 'bore', 'boss', 'pocket', 'slot', or 'web'."),
                Some(span),
                Some(s_title),
                Some(st_title),
                None,
            );
        }
    }
    if let Some(astr) = axis {
        if !matches!(astr.to_ascii_lowercase().as_str(), "auto" | "x" | "y") {
            report.add_error(
                "CNC-M17",
                "invalid_inprocess_probe_config",
                format!("Unknown probe axis '{astr}'. Expected 'auto', 'x', or 'y'."),
                Some(span),
                Some(s_title),
                Some(st_title),
                None,
            );
        }
    }
    if let Some(pt) = probe_tool {
        match prog.tools.get(pt) {
            None => {
                report.add_error(
                    "CNC-U10",
                    "unknown_tool",
                    format!("Touch probe tool '{pt}' referenced by in-process probe is not declared in 'tools'."),
                    Some(span),
                    Some(s_title),
                    Some(st_title),
                    None,
                );
            }
            Some(tf) => {
                let tt = tf.get("type").and_then(EvalVal::as_str).unwrap_or("");
                if !matches!(tt, "touch_probe" | "probe") {
                    report.add_error(
                        "CNC-M17",
                        "probe_adjust_invalid_probe_tool",
                        format!("probe_tool '{pt}' has type '{tt}', expected 'touch_probe'."),
                        Some(span),
                        Some(s_title),
                        Some(st_title),
                        Some("Declare a `type: touch_probe` tool in `tools { ... }`."),
                    );
                }
            }
        }
    }

    // Validate contour geometry is measurable
    if let Some(cont) = prog.contours.get(contour_name) {
        if infer_feature_from_contour(cont, &Transform2D::default(), true, feature, axis, nominal_mm)
            .is_none()
        {
            report.add_error(
                "CNC-M17",
                "probe_adjust_unmeasurable_contour",
                format!(
                    "Contour '{contour_name}' does not contain a measurable circle, rect, or polygon for in-process probing."
                ),
                Some(span),
                Some(s_title),
                Some(st_title),
                None,
            );
        }
    }

    // Validate probe z_depth stays safely above vise jaws & parallels
    if let Some(jtz) = jaw_top_z {
        if z_depth_mm <= jtz + 0.5 {
            report.add_error(
                "CNC-M17",
                "probe_adjust_below_vise_jaw",
                format!(
                    "In-process probe z_depth ({z_depth_mm:.2}mm) violates vise jaw clearance (jaw_top_z={jtz:.2}mm; requires > {:.2}mm).",
                    jtz + 0.5
                ),
                Some(span),
                Some(s_title),
                Some(st_title),
                Some("Raise `z_depth` above `jaw_top_z + 0.5mm` so the probe stylus clears the vise jaws."),
            );
        }
    }
    if let Some(ptz) = parallels_top_z {
        if z_depth_mm <= ptz + 0.5 {
            report.add_error(
                "CNC-M17",
                "probe_adjust_below_parallels",
                format!(
                    "In-process probe z_depth ({z_depth_mm:.2}mm) violates vise parallels clearance (parallels_top_z={ptz:.2}mm; requires > {:.2}mm).",
                    ptz + 0.5
                ),
                Some(span),
                Some(s_title),
                Some(st_title),
                Some("Raise `z_depth` above `parallels_top_z + 0.5mm` so the probe stylus clears the parallels."),
            );
        }
    }
}

fn find_prior_cut_comp_mode(
    setup: &ExpandedSetup,
    probe_op: &ExpandedOp,
    contour_name: &str,
    tool_name: &str,
    tool: &HashMap<String, EvalVal>,
) -> Option<MillCompMode> {
    let mut found: Option<MillCompMode> = None;
    for st in &setup.steps {
        for op in &st.ops {
            if op.op_index >= probe_op.op_index {
                return found;
            }
            if !matches!(op.kind.as_str(), "profile_inside" | "profile_outside" | "pocket") {
                continue;
            }
            let c = op
                .fields
                .get("contour")
                .or_else(|| op.fields.get("boundary"))
                .and_then(EvalVal::as_str);
            let t = op.fields.get("tool").and_then(EvalVal::as_str);
            if c == Some(contour_name) && t == Some(tool_name) {
                found = Some(resolve_mill_comp_mode(op, tool));
            }
        }
    }
    found
}

fn find_prior_cut_z_bounds(
    setup: &ExpandedSetup,
    probe_op: &ExpandedOp,
    contour_name: &str,
) -> Option<(f64, f64)> {
    let mut found = None;
    for st in &setup.steps {
        for op in &st.ops {
            if op.op_index >= probe_op.op_index {
                return found;
            }
            let c = op
                .fields
                .get("contour")
                .or_else(|| op.fields.get("boundary"))
                .and_then(EvalVal::as_str);
            if c == Some(contour_name) {
                let zt = eval_len_opt(op.fields.get("z_top")).unwrap_or(0.0);
                let zb = eval_len_opt(op.fields.get("z_bottom"))
                    .or_else(|| eval_len_opt(op.fields.get("depth")).map(|d| zt - d.abs()))
                    .unwrap_or(-5.0);
                found = Some((zt, zb));
            }
        }
    }
    found
}

// ---------------------------------------------------------------------------
// Compiler Integration (Spring-Pass Capture & Closed-Loop Move Lowering)
// ---------------------------------------------------------------------------

/// Extract the final CRC (`G41`/`G42` .. `G40`) finish wall pass from an operation's emitted moves
/// and wrap it with clean retract -> rapid XY -> clearance Z -> plunge Z -> finish -> retract moves
/// so it can be replayed safely as a conditional spring pass after tool change / wear adjustment.
pub fn extract_final_finish_spring_pass(
    op_moves: &[Move],
    base: &Move,
    z_top: f64,
    retract_z: f64,
    clearance_z: f64,
    plunge_feed: f64,
) -> Vec<Move> {
    // Find the last G41/G42 activation and its matching G40 cancellation.
    let mut crc_on_idx: Option<usize> = None;
    for (i, mv) in op_moves.iter().enumerate() {
        if matches!(mv.meta["crc"].as_str(), Some("G41") | Some("G42")) {
            crc_on_idx = Some(i);
        }
    }
    let Some(on_i) = crc_on_idx else {
        return Vec::new();
    };
    let mut crc_off_idx: Option<usize> = None;
    for (i, mv) in op_moves.iter().enumerate().skip(on_i + 1) {
        if mv.meta["crc"].as_str() == Some("G40") {
            crc_off_idx = Some(i);
            break;
        }
    }
    let Some(off_i) = crc_off_idx else {
        return Vec::new();
    };

    // Track XY/Z position right before `on_i` so we approach the exact lead-in start point.
    let mut sx = 0.0f64;
    let mut sy = 0.0f64;
    let mut sz = z_top;
    for mv in &op_moves[..on_i] {
        if let Some(x) = mv.x {
            sx = x;
        }
        if let Some(y) = mv.y {
            sy = y;
        }
        if let Some(z) = mv.z {
            sz = z;
        }
    }
    let cut_z = op_moves[on_i].z.unwrap_or(sz);
    let safe_clr_z = (z_top + clearance_z).max(cut_z + clearance_z);

    let mut out = Vec::with_capacity((off_i - on_i) + 6);
    out.push(Move {
        kind: "rapid".into(),
        x: Some(sx),
        y: Some(sy),
        op_kind: "probe_adjust_recut".into(),
        ..base.clone()
    });
    out.push(Move {
        kind: "rapid".into(),
        z: Some(safe_clr_z),
        op_kind: "probe_adjust_recut".into(),
        ..base.clone()
    });
    out.push(Move {
        kind: "linear".into(),
        z: Some(cut_z),
        feed: Some(plunge_feed.max(50.0)),
        feed_mode: Some("mm_min".into()),
        op_kind: "probe_adjust_recut".into(),
        ..base.clone()
    });

    for mv in &op_moves[on_i..=off_i] {
        let mut cloned = mv.clone();
        cloned.op_kind = "probe_adjust_recut".into();
        // Strip CAD metadata so 3D solid CSG / gouge verification doesn't double-apply the cut.
        if let Some(obj) = cloned.meta.as_object_mut() {
            obj.remove("cad");
            obj.insert("spring_recut".into(), json!(true));
        }
        out.push(cloned);
    }

    out.push(Move {
        kind: "rapid".into(),
        z: Some(retract_z),
        op_kind: "probe_adjust_recut".into(),
        ..base.clone()
    });
    out
}

/// Capture a `ContourCutSnapshot` after compiling a `profile_inside`, `profile_outside`, or `pocket`.
#[allow(clippy::too_many_arguments)]
pub fn capture_contour_cut_snapshot(
    op: &ExpandedOp,
    op_moves: &[Move],
    base: &Move,
    tool_name: &str,
    rpm: Option<f64>,
    coolant: Option<&str>,
    retract_z: f64,
    clearance_z: f64,
    plunge_feed: f64,
) -> Option<ContourCutSnapshot> {
    if !matches!(op.kind.as_str(), "profile_inside" | "profile_outside" | "pocket") {
        return None;
    }
    let cname = op
        .fields
        .get("contour")
        .or_else(|| op.fields.get("boundary"))
        .and_then(EvalVal::as_str)?;
    let z_top = eval_len_opt(op.fields.get("z_top")).unwrap_or(0.0);
    let z_bottom = eval_len_opt(op.fields.get("z_bottom"))
        .or_else(|| eval_len_opt(op.fields.get("depth")).map(|d| z_top - d.abs()))
        .unwrap_or(-5.0);
    let is_internal = op.kind != "profile_outside";
    let spring_pass_moves =
        extract_final_finish_spring_pass(op_moves, base, z_top, retract_z, clearance_z, plunge_feed);
    Some(ContourCutSnapshot {
        contour_name: cname.to_string(),
        tool_name: tool_name.to_string(),
        is_internal,
        z_top_mm: z_top,
        z_bottom_mm: z_bottom,
        rpm,
        coolant: coolant.map(str::to_string),
        spring_pass_moves,
    })
}

/// Compile inline `verify_size` / `in_process_probe` immediately after a finish op completes.
pub fn maybe_compile_inline_probe(
    op: &ExpandedOp,
    snapshot: Option<&ContourCutSnapshot>,
    base: &Move,
    ctx: &mut ProbeCompileCtx<'_>,
) {
    let Some(Ok(cfg)) = extract_inline_probe_config(op) else {
        return;
    };
    let Some(snap) = snapshot else {
        return;
    };
    let Some(contour) = ctx.prog.contours.get(&snap.contour_name) else {
        return;
    };
    let Some(feat) = infer_feature_from_contour(
        contour,
        &op.transform,
        snap.is_internal,
        cfg.feature.as_deref(),
        cfg.axis.as_deref(),
        cfg.nominal_mm,
    ) else {
        return;
    };

    let jaw_top_z = eval_len_opt(ctx.setup.workholding.get("jaw_top_z"));
    let z_depth = cfg
        .z_depth_mm
        .unwrap_or_else(|| auto_probe_z_depth(snap.z_top_mm, snap.z_bottom_mm, jaw_top_z));
    let probe_tool = cfg
        .probe_tool
        .clone()
        .or_else(|| find_default_probe_tool(ctx.prog));

    let mut probe_base = base.clone();
    probe_base.op_kind = "probe_adjust".into();

    emit_closed_loop_moves(
        &feat,
        &snap.tool_name,
        probe_tool.as_deref(),
        snap.z_top_mm,
        z_depth,
        cfg.tol_mm,
        cfg.max_adjust_mm,
        cfg.recut,
        cfg.manual_note.as_deref(),
        snap.rpm,
        snap.coolant.as_deref(),
        &snap.spring_pass_moves,
        &probe_base,
        ctx,
    );
}

/// Compile an explicit declarative `probe_adjust { ... }` operation.
pub fn compile_probe_adjust_op(
    op: &ExpandedOp,
    base: &Move,
    ctx: &mut ProbeCompileCtx<'_>,
) {
    let cname = op
        .fields
        .get("contour")
        .or_else(|| op.fields.get("boundary"))
        .and_then(EvalVal::as_str)
        .unwrap_or("");
    let cut_tool = op
        .fields
        .get("tool")
        .and_then(EvalVal::as_str)
        .unwrap_or("")
        .to_string();
    let Some(contour) = ctx.prog.contours.get(cname) else {
        return;
    };
    let snap = ctx.snapshots.get(cname);
    let default_internal = snap.map(|s| s.is_internal).unwrap_or(true);
    let feature_ov = op.fields.get("feature").and_then(EvalVal::as_str);
    let axis_ov = op.fields.get("axis").and_then(EvalVal::as_str);
    let nominal_ov = eval_len_opt(op.fields.get("nominal"));
    let Some(feat) =
        infer_feature_from_contour(contour, &op.transform, default_internal, feature_ov, axis_ov, nominal_ov)
    else {
        return;
    };

    let tol_mm = eval_len_opt(op.fields.get("tol")).unwrap_or(DEFAULT_TOL_MM);
    let max_adjust_mm = eval_len_opt(op.fields.get("max_adjust"))
        .unwrap_or_else(|| (tol_mm * 3.0).max(DEFAULT_MIN_MAX_ADJUST_MM));
    let recut = op
        .fields
        .get("recut")
        .and_then(EvalVal::as_bool)
        .unwrap_or(true);
    let jaw_top_z = eval_len_opt(ctx.setup.workholding.get("jaw_top_z"));
    let z_top = snap.map(|s| s.z_top_mm).unwrap_or(0.0);
    let z_bot = snap.map(|s| s.z_bottom_mm).unwrap_or(-6.0);
    let z_depth = eval_len_opt(op.fields.get("z_depth"))
        .unwrap_or_else(|| auto_probe_z_depth(z_top, z_bot, jaw_top_z));
    let probe_tool = op
        .fields
        .get("probe_tool")
        .and_then(EvalVal::as_str)
        .map(str::to_string)
        .or_else(|| find_default_probe_tool(ctx.prog));
    let manual_note = op.fields.get("manual_note").and_then(EvalVal::as_str);

    if !cut_tool.is_empty() && !ctx.tools_used.contains(&cut_tool) {
        ctx.tools_used.push(cut_tool.clone());
    }

    let spring_moves: Vec<Move> = snap
        .map(|s| {
            s.spring_pass_moves
                .iter()
                .map(|m| {
                    let mut m2 = m.clone();
                    if !cut_tool.is_empty() {
                        m2.tool_name = Some(cut_tool.clone());
                    }
                    m2.source_line = base.source_line;
                    m2
                })
                .collect()
        })
        .unwrap_or_default();

    let rpm = snap.and_then(|s| s.rpm).or_else(|| {
        ctx.prog
            .tools
            .get(&cut_tool)
            .and_then(|t| t.get("speed"))
            .and_then(EvalVal::as_qty)
            .map(|q| q.value)
    });
    let coolant = snap.and_then(|s| s.coolant.as_deref());

    emit_closed_loop_moves(
        &feat,
        &cut_tool,
        probe_tool.as_deref(),
        z_top,
        z_depth,
        tol_mm,
        max_adjust_mm,
        recut,
        manual_note,
        rpm,
        coolant,
        &spring_moves,
        base,
        ctx,
    );
}

#[allow(clippy::too_many_arguments)]
fn emit_closed_loop_moves(
    feat: &MeasuredFeature,
    cut_tool: &str,
    probe_tool: Option<&str>,
    z_top: f64,
    z_depth: f64,
    tol_mm: f64,
    max_adjust_mm: f64,
    recut: bool,
    manual_note: Option<&str>,
    rpm: Option<f64>,
    coolant: Option<&str>,
    spring_pass_moves: &[Move],
    base: &Move,
    ctx: &mut ProbeCompileCtx<'_>,
) {
    let use_probe = ctx.has_probe && probe_tool.is_some();
    let do_recut = recut && !spring_pass_moves.is_empty();
    let z_safe = z_top + ctx.clearance_z;

    *ctx.loop_counter += 1;
    let end_label = 9000 + (*ctx.loop_counter) * 10;

    // 1. Safely retract, stop coolant & spindle before probing or manual gauging
    if !*ctx.at_z_home {
        if ctx.last_coolant.is_some() {
            ctx.moves.push(Move {
                kind: "coolant".into(),
                coolant: Some("off".into()),
                ..base.clone()
            });
        }
        ctx.moves.push(Move {
            kind: "rapid".into(),
            z: Some(ctx.retract_z),
            ..base.clone()
        });
        if ctx.last_spindle_rpm.is_some() {
            ctx.moves.push(Move {
                kind: "spindle".into(),
                spindle_dir: Some("stop".into()),
                ..base.clone()
            });
        }
    } else if ctx.last_spindle_rpm.is_some() {
        ctx.moves.push(Move {
            kind: "spindle".into(),
            spindle_dir: Some("stop".into()),
            ..base.clone()
        });
    }
    *ctx.last_spindle_rpm = None;
    *ctx.last_coolant = None;

    if use_probe {
        let ptool = probe_tool.unwrap().to_string();
        if !ctx.tools_used.contains(&ptool) {
            ctx.tools_used.push(ptool.clone());
        }
        if ctx.active_tool.as_deref() != Some(ptool.as_str()) {
            if ctx.setup_uses_g68 {
                ctx.moves.push(Move {
                    kind: "g69_cancel".into(),
                    ..base.clone()
                });
            }
            ctx.moves.push(Move {
                kind: "tool_change".into(),
                tool_name: Some(ptool.clone()),
                meta: json!({
                    "probe_tool": true,
                    "inprocess_probe": true,
                }),
                ..base.clone()
            });
            if ctx.setup_uses_g68 {
                ctx.moves.push(Move {
                    kind: "g68_restore".into(),
                    ..base.clone()
                });
            }
            *ctx.active_tool = Some(ptool.clone());
        }

        // Probe measurement + macro error calc + max_adjust alarm + wear offset update + skip branch
        ctx.moves.push(Move {
            kind: "inprocess_probe".into(),
            tool_name: Some(ptool),
            x: Some(feat.center_xy.0),
            y: Some(feat.center_xy.1),
            z: Some(z_depth),
            meta: json!({
                "mode": "probe",
                "feature": feat.feature.as_str(),
                "internal": feat.feature.is_internal(),
                "axis": feat.axis.as_str(),
                "contour": feat.contour_name,
                "cut_tool": cut_tool,
                "nominal_mm": feat.nominal_mm,
                "tol_mm": tol_mm,
                "max_adjust_mm": max_adjust_mm,
                "z_top_mm": z_top,
                "z_depth_mm": z_depth,
                "z_safe_mm": z_safe,
                "retract_z_mm": ctx.retract_z,
                "recut": do_recut,
                "end_label": end_label,
            }),
            ..base.clone()
        });
        *ctx.at_z_home = true;

        // Conditional spring re-cut inside the branch before N{end_label}
        if do_recut && !cut_tool.is_empty() {
            if ctx.setup_uses_g68 {
                ctx.moves.push(Move {
                    kind: "g69_cancel".into(),
                    ..base.clone()
                });
            }
            ctx.moves.push(Move {
                kind: "tool_change".into(),
                tool_name: Some(cut_tool.to_string()),
                meta: json!({ "inprocess_recut": true }),
                ..base.clone()
            });
            if ctx.setup_uses_g68 {
                ctx.moves.push(Move {
                    kind: "g68_restore".into(),
                    ..base.clone()
                });
            }
            let use_rpm = rpm.unwrap_or(6000.0);
            ctx.moves.push(Move {
                kind: "spindle".into(),
                tool_name: Some(cut_tool.to_string()),
                spindle_rpm: Some(use_rpm),
                spindle_dir: Some("cw".into()),
                ..base.clone()
            });
            if let Some(c) = coolant {
                ctx.moves.push(Move {
                    kind: "coolant".into(),
                    tool_name: Some(cut_tool.to_string()),
                    coolant: Some(c.to_string()),
                    ..base.clone()
                });
            }
            for sm in spring_pass_moves {
                ctx.moves.push(sm.clone());
            }
            if coolant.is_some() {
                ctx.moves.push(Move {
                    kind: "coolant".into(),
                    tool_name: Some(cut_tool.to_string()),
                    coolant: Some("off".into()),
                    ..base.clone()
                });
            }
            ctx.moves.push(Move {
                kind: "rapid".into(),
                tool_name: Some(cut_tool.to_string()),
                z: Some(ctx.retract_z),
                ..base.clone()
            });
            ctx.moves.push(Move {
                kind: "spindle".into(),
                tool_name: Some(cut_tool.to_string()),
                spindle_dir: Some("stop".into()),
                ..base.clone()
            });
        }

        ctx.moves.push(Move {
            kind: "inprocess_probe_end".into(),
            meta: json!({
                "mode": "probe",
                "end_label": end_label,
                "recut": do_recut,
                "contour": feat.contour_name,
            }),
            ..base.clone()
        });

        // Both branches converge at N{end_label} with spindle OFF, coolant OFF, Z at safe home,
        // but potentially different active tools (probe vs cutter). Reset `active_tool = None`
        // so any subsequent operation always issues an explicit safe tool change!
        *ctx.active_tool = None;
        *ctx.last_spindle_rpm = None;
        *ctx.last_coolant = None;
        *ctx.at_z_home = true;
    } else {
        // Manual / Guided shop mode: structured M00 gauge-check stop + optional post-adjust spring pass
        ctx.moves.push(Move {
            kind: "inprocess_probe".into(),
            tool_name: Some(cut_tool.to_string()),
            x: Some(feat.center_xy.0),
            y: Some(feat.center_xy.1),
            z: Some(z_depth),
            meta: json!({
                "mode": "manual",
                "feature": feat.feature.as_str(),
                "internal": feat.feature.is_internal(),
                "axis": feat.axis.as_str(),
                "contour": feat.contour_name,
                "cut_tool": cut_tool,
                "nominal_mm": feat.nominal_mm,
                "tol_mm": tol_mm,
                "max_adjust_mm": max_adjust_mm,
                "z_top_mm": z_top,
                "z_depth_mm": z_depth,
                "z_safe_mm": z_safe,
                "retract_z_mm": ctx.retract_z,
                "recut": do_recut,
                "manual_note": manual_note.unwrap_or(""),
            }),
            ..base.clone()
        });
        *ctx.at_z_home = false;

        if do_recut && !cut_tool.is_empty() {
            if ctx.active_tool.as_deref() != Some(cut_tool) {
                if ctx.setup_uses_g68 {
                    ctx.moves.push(Move {
                        kind: "g69_cancel".into(),
                        ..base.clone()
                    });
                }
                ctx.moves.push(Move {
                    kind: "tool_change".into(),
                    tool_name: Some(cut_tool.to_string()),
                    meta: json!({ "inprocess_recut": true }),
                    ..base.clone()
                });
                if ctx.setup_uses_g68 {
                    ctx.moves.push(Move {
                        kind: "g68_restore".into(),
                        ..base.clone()
                    });
                }
                *ctx.active_tool = Some(cut_tool.to_string());
            }
            let use_rpm = rpm.unwrap_or(6000.0);
            ctx.moves.push(Move {
                kind: "spindle".into(),
                tool_name: Some(cut_tool.to_string()),
                spindle_rpm: Some(use_rpm),
                spindle_dir: Some("cw".into()),
                ..base.clone()
            });
            *ctx.last_spindle_rpm = Some(use_rpm);
            if let Some(c) = coolant {
                ctx.moves.push(Move {
                    kind: "coolant".into(),
                    tool_name: Some(cut_tool.to_string()),
                    coolant: Some(c.to_string()),
                    ..base.clone()
                });
                *ctx.last_coolant = Some(c.to_string());
            }
            for sm in spring_pass_moves {
                ctx.moves.push(sm.clone());
            }
            *ctx.at_z_home = false;
        }
    }
}

// ---------------------------------------------------------------------------
// Multi-Dialect Post-Processor Emitters
// ---------------------------------------------------------------------------

fn fmt_num(v: f64) -> String {
    let v = if v.abs() < 1e-9 { 0.0 } else { v };
    let s = format!("{v:.3}");
    let trimmed = s.trim_end_matches('0');
    if trimmed.ends_with('.') {
        trimmed.to_string()
    } else {
        trimmed.to_string()
    }
}

fn fmt_comment(is_siemens: bool, text: &str) -> String {
    if is_siemens {
        format!("; {text}")
    } else {
        let safe = text.replace('(', "[").replace(')', "]");
        format!("({safe})")
    }
}

fn fmt_inline(is_siemens: bool, code: &str, comment: &str) -> String {
    if comment.is_empty() {
        code.to_string()
    } else if is_siemens {
        format!("{code} ; {comment}")
    } else {
        let safe = comment.replace('(', "[").replace(')', "]");
        format!("{code} ({safe})")
    }
}

fn emit_safe_home_lines(lines: &mut Vec<String>, style: SafeHomeStyle, is_siemens: bool) {
    if is_siemens {
        lines.push("SUPA G00 Z0. D0".into());
    } else {
        match style {
            SafeHomeStyle::G91G28Z0 => {
                lines.push("G91 G28 Z0.".into());
                lines.push("G90".into());
            }
            SafeHomeStyle::HaasG53Z0 => {
                lines.push("G53 G00 Z0.".into());
            }
            SafeHomeStyle::OkumaG30P1 => {
                lines.push("G30 P1".into());
            }
            SafeHomeStyle::SiemensSupaZ0 => {
                lines.push("SUPA G00 Z0. D0".into());
            }
            SafeHomeStyle::HeidenhainM91 => {
                lines.push("L Z+0 R0 FMAX M91".into());
            }
        }
    }
}

/// Emit dialect-native G-code for an `"inprocess_probe"` move (both Probe and Manual modes).
/// Updates `pending_g43_h` and `z_at_home` to maintain exact modal state in `post_mill3.rs`.
#[allow(clippy::too_many_arguments)]
pub fn emit_inprocess_probe_gcode(
    mv: &Move,
    dialect: ControllerDialect,
    safe_home_style: SafeHomeStyle,
    slot_map: &HashMap<String, ToolSlot>,
    active_slot: ToolSlot,
    has_active_tool: bool,
    pending_g43_h: &mut Option<usize>,
    z_at_home: &mut bool,
    lines: &mut Vec<String>,
) {
    let is_siemens = dialect == ControllerDialect::Siemens840d;
    let is_okuma = dialect == ControllerDialect::OkumaOsp;

    let mode = mv.meta["mode"].as_str().unwrap_or("manual");
    let feat_str = mv.meta["feature"].as_str().unwrap_or("bore");
    let feat = ProbeFeatureKind::parse(feat_str).unwrap_or(ProbeFeatureKind::Bore);
    let is_internal = mv.meta["internal"].as_bool().unwrap_or_else(|| feat.is_internal());
    let axis = ProbeAxis::parse_str(mv.meta["axis"].as_str().unwrap_or("d"));
    let contour = mv.meta["contour"].as_str().unwrap_or("FEATURE");
    let cut_tool = mv.meta["cut_tool"].as_str().unwrap_or("TOOL");
    let nom = mv.meta["nominal_mm"].as_f64().unwrap_or(20.0);
    let tol = mv.meta["tol_mm"].as_f64().unwrap_or(DEFAULT_TOL_MM);
    let max_adj = mv.meta["max_adjust_mm"].as_f64().unwrap_or(DEFAULT_MIN_MAX_ADJUST_MM);
    let z_depth = mv.meta["z_depth_mm"].as_f64().or(mv.z).unwrap_or(-4.0);
    let z_safe = mv.meta["z_safe_mm"].as_f64().unwrap_or(2.0);
    let retract_z = mv.meta["retract_z_mm"].as_f64().unwrap_or(25.0);
    let recut = mv.meta["recut"].as_bool().unwrap_or(false);
    let end_label = mv.meta["end_label"].as_u64().unwrap_or(9010);
    let cx = mv.x.unwrap_or(0.0);
    let cy = mv.y.unwrap_or(0.0);

    let cut_slot = slot_map.get(cut_tool).copied().unwrap_or(active_slot);
    let cut_t = cut_slot.tool_number;
    let cut_d = cut_slot.d_offset();

    if mode != "probe" {
        // ---- MANUAL / GUIDED SHOP MODE (no spindle probe) ----
        let lo = nom - tol;
        let hi = nom + tol;
        let reg_lbl = if is_siemens {
            format!("T{cut_t} D1")
        } else {
            format!("D{cut_d:02}")
        };
        let feat_upper = feat.as_str().to_ascii_uppercase();
        let cont_upper = contour.to_ascii_uppercase();
        let tool_upper = cut_tool.to_ascii_uppercase();

        lines.push(fmt_comment(
            is_siemens,
            &format!(
                "=== IN-PROCESS GAUGE CHECK: {feat_upper} '{cont_upper}' AT Z={}MM ===",
                fmt_num(z_depth)
            ),
        ));
        lines.push(fmt_comment(
            is_siemens,
            &format!(
                "NOMINAL: {nom:.3}MM | TOL: +/-{tol:.3}MM [{lo:.3}MM..{hi:.3}MM] | MAX ADJUST: +/-{max_adj:.3}MM"
            ),
        ));
        lines.push(fmt_comment(
            is_siemens,
            &format!("ADJUST TOOL '{tool_upper}' WEAR OFFSET REGISTER: {reg_lbl}"),
        ));
        if is_internal {
            lines.push(fmt_comment(
                is_siemens,
                &format!(
                    "SIGN GUIDE INTERNAL: +0.020MM UNDERSIZE -> ADJUST {reg_lbl} BY -0.010MM"
                ),
            ));
            lines.push(fmt_comment(
                is_siemens,
                &format!(
                    "SIGN GUIDE INTERNAL: +0.020MM OVERSIZE -> ADJUST {reg_lbl} BY +0.010MM NEXT PART"
                ),
            ));
        } else {
            lines.push(fmt_comment(
                is_siemens,
                &format!(
                    "SIGN GUIDE EXTERNAL: +0.020MM OVERSIZE -> ADJUST {reg_lbl} BY -0.010MM"
                ),
            ));
            lines.push(fmt_comment(
                is_siemens,
                &format!(
                    "SIGN GUIDE EXTERNAL: +0.020MM UNDERSIZE -> ADJUST {reg_lbl} BY +0.010MM NEXT PART"
                ),
            ));
        }
        lines.push(fmt_comment(
            is_siemens,
            &format!(
                "SAFETY CLAMP: IF ERROR > +/-{max_adj:.3}MM DO NOT ADJUST - STOP & INSPECT '{tool_upper}'"
            ),
        ));
        if recut {
            lines.push(fmt_comment(
                is_siemens,
                &format!("PRESS CYCLE START TO RUN FINISH SPRING PASS WITH UPDATED {reg_lbl}"),
            ));
        }
        if let Some(note) = mv.meta["manual_note"].as_str().filter(|s| !s.trim().is_empty()) {
            lines.push(fmt_comment(is_siemens, note.trim()));
        }

        if !*z_at_home || (is_siemens && has_active_tool) {
            emit_safe_home_lines(lines, safe_home_style, is_siemens);
        }
        lines.push(fmt_inline(
            is_siemens,
            "M00",
            &format!(
                "GAUGE CHECK {feat_upper} {cont_upper}: NOM {nom:.3}MM +/-{tol:.3}MM -> {reg_lbl}"
            ),
        ));
        if is_siemens && has_active_tool {
            lines.push("D1".into());
        }
        *z_at_home = false;
        return;
    }

    // ---- AUTOMATED SPINDLE PROBE MODE ----
    let feat_upper = feat.as_str().to_ascii_uppercase();
    let cont_upper = contour.to_ascii_uppercase();
    lines.push(fmt_comment(
        is_siemens,
        &format!(
            "IN-PROCESS PROBE: {feat_upper} '{cont_upper}' NOM={nom:.3}MM TOL=+/-{tol:.3}MM MAX_ADJUST={max_adj:.3}MM"
        ),
    ));

    if is_siemens {
        // Siemens SINUMERIK 828D / 840D: CYCLE977 + _OVR[16] + SETAL + $TC_DP12
        let mvar = feat.siemens_mvar();
        let sta1 = if axis == ProbeAxis::Y { 90 } else { 0 };
        let sign_op = if is_internal { "+" } else { "-" };
        lines.push(format!("G00 X{} Y{}", fmt_num(cx), fmt_num(cy)));
        if is_internal {
            // Internal bore/pocket/slot: position at z_depth inside the cleared cavity before CYCLE977
            lines.push(fmt_inline(
                true,
                &format!("G00 Z{}", fmt_num(z_depth)),
                "POSITION AT INTERNAL PROBE DEPTH",
            ));
            lines.push(fmt_inline(
                true,
                &format!(
                    "CYCLE977({mvar},0,1,{},10.,{},{sta1},0,0,0,0,1)",
                    fmt_num(nom),
                    fmt_num(max_adj)
                ),
                &format!("MEASURE {feat_upper} NOM={nom:.3}MM AT Z={}MM", fmt_num(z_depth)),
            ));
        } else {
            // External boss/web: stay safely above feature at z_safe and pass infeed depth _ID = z_depth - z_safe
            let infeed_id = z_depth - z_safe;
            lines.push(fmt_inline(
                true,
                &format!("G00 Z{}", fmt_num(z_safe)),
                "POSITION ABOVE EXTERNAL FEATURE",
            ));
            lines.push(fmt_inline(
                true,
                &format!(
                    "CYCLE977({mvar},0,1,{},10.,{},{sta1},{},0,0,0,1)",
                    fmt_num(nom),
                    fmt_num(max_adj),
                    fmt_num(infeed_id)
                ),
                &format!(
                    "MEASURE {feat_upper} NOM={nom:.3}MM Z={}MM INFEED={}",
                    fmt_num(z_depth),
                    fmt_num(infeed_id)
                ),
            ));
        }
        lines.push(format!("G00 Z{}", fmt_num(retract_z)));
        emit_safe_home_lines(lines, safe_home_style, true);
        *z_at_home = true;
        lines.push(fmt_inline(
            true,
            &format!("IF ABS(_OVR[16])>{} SETAL(65001)", fmt_num(max_adj)),
            &format!("ALARM: SIZE ERROR EXCEEDS MAX_ADJUST {max_adj:.3}MM"),
        ));
        lines.push(fmt_inline(
            true,
            &format!("IF ABS(_OVR[16])<={} GOTOF N{end_label}", fmt_num(tol)),
            &format!("IN TOLERANCE +/-{tol:.3}MM - SKIP WEAR ADJUST"),
        ));
        lines.push(fmt_inline(
            true,
            &format!("$TC_DP12[{cut_t},1]=$TC_DP12[{cut_t},1]{sign_op}(_OVR[16]/2.)"),
            &format!("UPDATE T{cut_t} D1 RADIUS WEAR OFFSET"),
        ));
        if recut {
            if is_internal {
                lines.push(fmt_inline(
                    true,
                    &format!("IF _OVR[16]>{} GOTOF N{end_label}", fmt_num(tol)),
                    "OVERSIZE INTERNAL - SKIP SPRING RECUT",
                ));
            } else {
                lines.push(fmt_inline(
                    true,
                    &format!("IF _OVR[16]<-{} GOTOF N{end_label}", fmt_num(tol)),
                    "UNDERSIZE EXTERNAL - SKIP SPRING RECUT",
                ));
            }
        }
    } else if is_okuma {
        // Okuma OSP-M: G56 H.. + CALL OO10 + VTOFD[d] + VUACM/VDOUT alarm halt
        if let Some(h) = pending_g43_h.take() {
            lines.push(format!("G00 G56 H{h:02} Z{}", fmt_num(retract_z)));
        }
        let pmod = feat.okuma_pmod(axis);
        let sign_op = if is_internal { "+" } else { "-" };
        let ok_label = end_label + 1;
        lines.push(format!("G00 X{} Y{}", fmt_num(cx), fmt_num(cy)));
        lines.push(format!("G00 Z{}", fmt_num(z_safe)));
        lines.push(fmt_inline(
            false,
            &format!(
                "CALL OO10 PMOD={pmod} PDI={} PZ={}",
                fmt_num(nom),
                fmt_num(z_depth)
            ),
            &format!("IN-PROCESS {feat_upper} PROBE"),
        ));
        lines.push(format!("G00 Z{}", fmt_num(retract_z)));
        emit_safe_home_lines(lines, safe_home_style, false);
        *z_at_home = true;
        lines.push(fmt_inline(
            false,
            &format!(
                "IF [ABS[VSZOD-{}] LE {}] N{ok_label}",
                fmt_num(nom),
                fmt_num(max_adj)
            ),
            &format!("WITHIN MAX_ADJUST +/-{max_adj:.3}MM"),
        ));
        lines.push(fmt_inline(
            false,
            &format!(
                "IF [ABS[VSZOD-{}] GT {}] VUACM[1]='SIZE ERR EXCEEDS MAX_ADJUST'",
                fmt_num(nom),
                fmt_num(max_adj)
            ),
            &format!("LOAD ALARM MSG +/-{max_adj:.3}MM"),
        ));
        lines.push(fmt_inline(
            false,
            &format!(
                "IF [ABS[VSZOD-{}] GT {}] VDOUT[992]=1",
                fmt_num(nom),
                fmt_num(max_adj)
            ),
            "RAISE USER ALARM B - HALT MACHINE",
        ));
        lines.push(format!("N{ok_label}"));
        lines.push(fmt_inline(
            false,
            &format!(
                "IF [ABS[VSZOD-{}] LE {}] N{end_label}",
                fmt_num(nom),
                fmt_num(tol)
            ),
            &format!("IN TOLERANCE +/-{tol:.3}MM - SKIP WEAR ADJUST"),
        ));
        lines.push(fmt_inline(
            false,
            &format!(
                "IF [ABS[VSZOD-{}] GT {}] VTOFD[{cut_d}]=VTOFD[{cut_d}]{sign_op}[[VSZOD-{}]/2.]",
                fmt_num(nom),
                fmt_num(tol),
                fmt_num(nom)
            ),
            &format!("UPDATE D{cut_d:02} RADIUS WEAR OFFSET"),
        ));
        if recut {
            if is_internal {
                lines.push(fmt_inline(
                    false,
                    &format!("IF [[VSZOD-{}] GT {}] N{end_label}", fmt_num(nom), fmt_num(tol)),
                    "OVERSIZE INTERNAL - SKIP SPRING RECUT",
                ));
            } else {
                lines.push(fmt_inline(
                    false,
                    &format!("IF [[VSZOD-{}] LT -{}] N{end_label}", fmt_num(nom), fmt_num(tol)),
                    "UNDERSIZE EXTERNAL - SKIP SPRING RECUT",
                ));
            }
        }
    } else {
        // Fanuc / Mitsubishi M80 / Haas / Mazak / Syntec / Brother (Renishaw Inspection Plus)
        if let Some(h) = pending_g43_h.take() {
            lines.push(format!("G00 G43 H{h:02} Z{}", fmt_num(retract_z)));
        }
        lines.push(fmt_inline(false, "G65 P9832", "RENISHAW PROBE ON"));
        lines.push(fmt_inline(
            false,
            &format!("G65 P9810 X{} Y{} F3000.", fmt_num(cx), fmt_num(cy)),
            "PROTECTED POSITION TO FEATURE CENTER",
        ));

        if is_internal {
            // Internal bore/pocket/slot: descend inside cavity to z_depth via G65 P9810, then probe without Z arg
            lines.push(fmt_inline(
                false,
                &format!("G65 P9810 Z{} F1500.", fmt_num(z_depth)),
                "PROTECTED DESCENT TO PROBE DEPTH",
            ));
            match feat {
                ProbeFeatureKind::Bore => {
                    lines.push(fmt_inline(
                        false,
                        &format!("G65 P9814 D{}", fmt_num(nom)),
                        &format!("IN-PROCESS BORE PROBE D={nom:.3}MM"),
                    ));
                }
                ProbeFeatureKind::Pocket | ProbeFeatureKind::Slot => {
                    let word = if axis == ProbeAxis::Y { "Y" } else { "X" };
                    lines.push(fmt_inline(
                        false,
                        &format!("G65 P9812 {word}{}", fmt_num(nom)),
                        &format!("IN-PROCESS {feat_upper} PROBE {word}={nom:.3}MM"),
                    ));
                }
                _ => {}
            }
        } else {
            // External boss/web: stay safely ABOVE feature at z_safe and pass Z{z_depth} to P9814/P9812
            lines.push(fmt_inline(
                false,
                &format!("G65 P9810 Z{} F1500.", fmt_num(z_safe)),
                "PROTECTED POSITION ABOVE EXTERNAL FEATURE",
            ));
            match feat {
                ProbeFeatureKind::Boss => {
                    lines.push(fmt_inline(
                        false,
                        &format!("G65 P9814 D{} Z{}", fmt_num(nom), fmt_num(z_depth)),
                        &format!("IN-PROCESS BOSS PROBE D={nom:.3}MM Z={}MM", fmt_num(z_depth)),
                    ));
                }
                ProbeFeatureKind::Web => {
                    let word = if axis == ProbeAxis::Y { "Y" } else { "X" };
                    lines.push(fmt_inline(
                        false,
                        &format!("G65 P9812 {word}{} Z{}", fmt_num(nom), fmt_num(z_depth)),
                        &format!("IN-PROCESS WEB PROBE {word}={nom:.3}MM Z={}MM", fmt_num(z_depth)),
                    ));
                }
                _ => {}
            }
        }

        lines.push(fmt_inline(
            false,
            &format!("G65 P9810 Z{} F3000.", fmt_num(retract_z)),
            "PROTECTED RETRACT",
        ));
        lines.push(fmt_inline(false, "G65 P9833", "RENISHAW PROBE OFF"));
        lines.push(format!("G00 Z{}", fmt_num(retract_z)));
        emit_safe_home_lines(lines, safe_home_style, false);
        *z_at_home = true;

        // Closed-loop Macro B size error calculation, strict max_adjust safety clamp, wear D update,
        // and conditional skip jump to N{end_label}.
        lines.push(fmt_inline(
            false,
            &format!("#188=[#138-{}]", fmt_num(nom)),
            &format!("SIZE ERROR = MEASURED #138 - NOMINAL {nom:.3}MM"),
        ));
        lines.push(fmt_inline(
            false,
            &format!("IF [ABS[#188] GT {}] THEN #3000=101", fmt_num(max_adj)),
            &format!("ALARM: SIZE ERROR EXCEEDS MAX_ADJUST {max_adj:.3}MM"),
        ));
        lines.push(fmt_inline(
            false,
            &format!("IF [ABS[#188] LE {}] GOTO {end_label}", fmt_num(tol)),
            &format!("IN TOLERANCE +/-{tol:.3}MM - SKIP WEAR ADJUST"),
        ));
        let delta_expr = if is_internal {
            "#102=[#188/2.]"
        } else {
            "#102=[-#188/2.]"
        };
        lines.push(fmt_inline(
            false,
            delta_expr,
            &format!("RADIUS WEAR DELTA FOR {feat_upper} -> D{cut_d:02}"),
        ));
        lines.push(fmt_inline(
            false,
            &format!("G91 G10 L13 P{cut_d} R#102"),
            &format!("UPDATE D{cut_d:02} RADIUS WEAR OFFSET"),
        ));
        lines.push("G90".into());

        if recut {
            if is_internal {
                lines.push(fmt_inline(
                    false,
                    &format!("IF [#188 GT {}] GOTO {end_label}", fmt_num(tol)),
                    "OVERSIZE INTERNAL - SKIP SPRING RECUT",
                ));
            } else {
                lines.push(fmt_inline(
                    false,
                    &format!("IF [#188 LT -{}] GOTO {end_label}", fmt_num(tol)),
                    "UNDERSIZE EXTERNAL - SKIP SPRING RECUT",
                ));
            }
        }
    }
}

/// Emit closing target label `N{end_label}` (with safe Z home if the spring pass ran).
pub fn emit_inprocess_probe_end_gcode(
    mv: &Move,
    dialect: ControllerDialect,
    safe_home_style: SafeHomeStyle,
    has_active_tool: bool,
    z_at_home: &mut bool,
    lines: &mut Vec<String>,
) {
    let is_siemens = dialect == ControllerDialect::Siemens840d;
    let end_label = mv.meta["end_label"].as_u64().unwrap_or(9010);
    let recut = mv.meta["recut"].as_bool().unwrap_or(false);
    let contour = mv.meta["contour"].as_str().unwrap_or("FEATURE");

    if recut && !*z_at_home {
        emit_safe_home_lines(lines, safe_home_style, is_siemens);
        *z_at_home = true;
    }
    lines.push(fmt_inline(
        is_siemens,
        &format!("N{end_label}"),
        &format!("END IN-PROCESS PROBE LOOP '{}'", contour.to_ascii_uppercase()),
    ));
    if is_siemens && has_active_tool {
        lines.push("D1".into());
    }
}
