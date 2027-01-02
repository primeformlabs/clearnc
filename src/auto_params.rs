//! Intent-Only Auto-Parameters & Smart Physics Defaults for Milling, Turning, and Mill-Turn in ClearNC.
//!
//! Allows users to write ultra-clean, intent-only operations (omitting cutting speed, CSS RPM clamp,
//! feed rate, depth of cut / axial stepdown, radial stepover, stock allowances, live top Z, peck
//! depth, threading pass schedule, coolant, helical entry, and tangent lead-in) while deriving
//! physically sound, material- and tool-coupled parameters directly from `process_health` &
//! `turning_geom` operating windows.
//!
//! Design invariants:
//! 1. **Never override** any explicitly specified user parameter.
//! 2. **Zero drift on explicit programs**: existing ClearNC programs that specify explicit
//!    cutting parameters (`speed`, `feed`, `doc`/`step_down`, etc.) are completely untouched so
//!    `golden_controller_regression` produces byte-for-byte identical G-code.
//! 3. **Never a black box**: every auto-derived field is recorded in [`AutoDerivedOp`] with
//!    its exact chosen value and physics rationale, surfaced in `CompileResult::auto_derived_ops`,
//!    `ProcessHealthOp::auto_derived`, and `(AUTO: ...)` G-code operator comments.
//! 4. **Extensible by op kind**: supports milling (`face_mill`, `pocket`, `rest_pocket`,
//!    `profile_inside`, `profile_outside`, `slot`/`keyway`, `drill`/`spot_drill`/`countersink`/
//!    `ream`/`bore`/`tap`, `chamfer`/`edge_break`, `level_rough`/`surface_finish`, `thread_mill`)
//!    and lathe / mill-turn turning (`face`, `back_face`, `turn_rough`, `turn_finish`, `bore_rough`,
//!    `bore_finish`, `groove`, `thread`, `corner_break`, `part_off`, `part_transfer`, centerline
//!    `center_drill`/`drill`/`ream`/`tap`).

use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};
use std::f64::consts::PI;

use serde::{Deserialize, Serialize};

use crate::ast::{Expr, MacroDecl, ProgramAst, Stmt};
use crate::expander::{EvalVal, EvaluatedContour, EvaluatedProfile, ExpandedOp, ExpandedProgram};
use crate::machines::MachineProfile;
use crate::motion::MotionPlan;
use crate::process_health::{self, ProcessHealthReport};
use crate::turning_geom;
use crate::units::{Dimension, Quantity};
use crate::validator::{self, MillCompMode};

/// Single auto-derived field recorded for operator & Studio transparency.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct AutoDerivedField {
    pub field: String,
    pub value: String,
    pub reason: String,
}

/// All parameters auto-derived for a single milling or turning operation.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct AutoDerivedOp {
    pub setup_index: usize,
    pub setup_title: String,
    pub step_index: usize,
    pub step_title: String,
    pub op_index: usize,
    pub op_kind: String,
    pub tool_name: String,
    pub source_line: usize,
    /// Compact ISO-safe comment string (no parentheses), e.g. `"AUTO: S3300 F450 AP6.25 AE10%"`.
    pub summary: String,
    pub fields: Vec<AutoDerivedField>,
    /// Optional per-op CSS spindle RPM cap (e.g. conservative lower clamp for `part_off`) applied
    /// directly onto the op's `spindle` / `part_transfer` motion-plan move.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_rpm_cap: Option<f64>,
}

/// Single omitted parameter that ClearNC computed automatically for an operation.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct AutoAppliedParam {
    pub key: String,
    pub value: String,
    pub reason: String,
}

/// Comparison of a single explicit user parameter against ClearNC's physics/standard default.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ExplicitParamDiff {
    pub key: String,
    pub user_value: String,
    pub auto_value: String,
    pub delta_pct: Option<f64>,
    /// `"same"` | `"conservative"` | `"aggressive"` | `"custom"`
    pub verdict: String,
    /// `"op"` | `"step_default"` | `"setup_default"` | `"auto"`
    pub source_origin: String,
    pub reason: String,
    /// `true` ONLY when removing this inline op key is verified (closed-loop post-strip)
    /// to preserve exact op fields, Z-levels, engagement regime, and cutting values (`<= 0.5%` drift).
    #[serde(default)]
    pub cleanable: bool,
}

/// Single resolved cutting parameter in an operation's effective recipe.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ResolvedRecipeParam {
    pub key: String,
    pub label: String,
    pub value: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub effective_value: Option<String>,
    /// `"auto"` | `"manual"` | `"step_default"` | `"program_default"`
    pub origin: String,
    /// `true` when written inline on the operation line (safe to strip without touching `defaults { ... }`).
    pub inline_removable: bool,
}

/// Complete resolved cutting recipe for an audited operation (strategy, RCT, Z-levels, effective params).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ResolvedOpRecipe {
    pub strategy: String,
    pub rct_active: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rct_factor: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub z_levels: Option<u32>,
    pub params: Vec<ResolvedRecipeParam>,
}

/// Per-operation audit of auto-applied parameters and explicit overrides vs. ClearNC physics defaults.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct OpDefaultsAudit {
    pub setup_index: usize,
    pub setup_title: String,
    pub step_index: usize,
    pub step_title: String,
    pub op_index: usize,
    pub op_kind: String,
    pub source_line: usize,
    pub tool_name: String,
    pub auto_applied: Vec<AutoAppliedParam>,
    pub explicit_diffs: Vec<ExplicitParamDiff>,
    #[serde(default)]
    pub is_finishing: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub resolved_recipe: Option<ResolvedOpRecipe>,
}

/// Step-level boilerplate suggestion when >= 3 distinct ops in the same step repeat identical
/// explicit cutting/strategy `key: value` pairs.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct StepDefaultsSuggestion {
    pub setup_title: String,
    pub step_title: String,
    pub op_kind: String,
    pub repeat_count: usize,
    pub keys: Vec<String>,
    pub source_lines: Vec<usize>,
    pub message: String,
}

/// Program-wide Auto-Defaults transparency & diff audit returned in `CompileResult::auto_defaults_audit`.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Default)]
pub struct AutoDefaultsAudit {
    pub total_ops: usize,
    pub redundant_count: usize,
    pub conservative_count: usize,
    pub aggressive_count: usize,
    pub custom_count: usize,
    pub auto_applied_count: usize,
    pub ops: Vec<OpDefaultsAudit>,
    pub step_suggestions: Vec<StepDefaultsSuggestion>,
}

/// Apply all applicable auto-defaults (turning + milling) for `prog`'s flavor in natural
/// operation order. Never overrides explicit user parameters.
pub fn apply_auto_params(
    prog: &mut ExpandedProgram,
    machine: Option<&MachineProfile>,
) -> Vec<AutoDerivedOp> {
    match prog.flavor.as_str() {
        "lathe" => apply_turning_auto_params(prog, machine),
        "mill_3axis" | "mill_5axis" => apply_milling_auto_params(prog, machine),
        "mill_turn" => {
            let mut ops = apply_turning_auto_params(prog, machine);
            ops.extend(apply_milling_auto_params(prog, machine));
            ops.sort_by_key(|o| (o.setup_index, o.step_index, o.op_index));
            ops
        }
        _ => Vec::new(),
    }
}

#[derive(Debug, Clone)]
struct PriorPocketState {
    tool_name: String,
    z_top: f64,
    z_bottom: f64,
    leave_wall: Option<f64>,
    leave_floor: Option<f64>,
    islands: Option<EvalVal>,
}

/// Resolve omitted milling parameters in-place across `prog` using physics-coupled operating
/// windows, live machined top Z tracking, and prior-contour roughing inheritance.
///
/// Explicitly specified fields are **never** overwritten. Returns structured transparency records
/// for every operation that had at least one parameter auto-derived.
pub fn apply_milling_auto_params(
    prog: &mut ExpandedProgram,
    machine: Option<&MachineProfile>,
) -> Vec<AutoDerivedOp> {
    if !matches!(prog.flavor.as_str(), "mill_3axis" | "mill_5axis" | "mill_turn") {
        return Vec::new();
    }

    let mech = turning_geom::material_mechanics(&prog.material);
    let env = turning_geom::material_cutting_envelope(&prog.material);
    let fallback_machine = if machine.is_none() {
        crate::machines::resolve_machine(crate::machines::default_machine_id(&prog.flavor))
    } else {
        None
    };
    let eff_machine = machine.or(fallback_machine.as_ref());
    let has_dsl_power_override = prog.machine.contains_key("spindle_power_kw");
    let machine_power_kw = q_val(prog.machine.get("spindle_power_kw"), &[Dimension::Count])
        .unwrap_or_else(|| eff_machine.map(|m| m.rated_spindle_power_kw()).unwrap_or(15.0));
    let avail_spindle_at_rpm = |rpm: f64| -> (f64, f64) {
        if !has_dsl_power_override {
            if let Some(m) = eff_machine {
                return m.available_spindle_envelope(rpm);
            }
        }
        let base_rpm = eff_machine.map_or(1800.0, |m| m.spindle_base_rpm()).max(100.0);
        let max_tq = 9549.3 * machine_power_kw / base_rpm;
        let r = rpm.max(1.0);
        if r <= base_rpm {
            ((max_tq * r / 9549.3).min(machine_power_kw), max_tq)
        } else {
            (machine_power_kw, 9549.3 * machine_power_kw / r)
        }
    };
    let machine_max_rpm = machine
        .map(|m| m.kinematics.max_spindle_rpm as f64)
        .filter(|&r| r > 100.0)
        .unwrap_or_else(|| if prog.flavor == "mill_turn" { 6000.0 } else { 12000.0 });

    // Immutable snapshots needed for geometric queries while mutating `prog.setups`.
    let prog_snapshot = prog.clone();
    let flavor = prog.flavor.clone();
    let material = prog.material.clone();
    let tools = prog.tools.clone();
    let contours = prog.contours.clone();
    let stock = prog.stock.clone();
    let params = prog.params.clone();

    let mut derived_ops: Vec<AutoDerivedOp> = Vec::new();

    for (setup_idx, setup) in prog.setups.iter_mut().enumerate() {
        let setup_snapshot = prog_snapshot.setups.get(setup_idx);
        let setup_max_rpm = q_val(setup.safety.get("max_spindle"), &[Dimension::SpindleSpeed])
            .unwrap_or(machine_max_rpm)
            .min(machine_max_rpm);

        // Live machined top Z per work plane (`None` = setup main +Z/+axis plane).
        let mut live_top_z: HashMap<Option<String>, f64> = HashMap::new();
        // Prior roughing pocket state per `(work_plane, contour_name)`.
        let mut prior_pockets: HashMap<(Option<String>, String), PriorPocketState> = HashMap::new();
        // Prior drilled/spotted hole coordinates per `(work_plane, x_100, y_100)`.
        let mut prior_drills: HashMap<(Option<String>, i64, i64), f64> = HashMap::new();
        let mut prior_spots: std::collections::HashSet<(Option<String>, i64, i64)> =
            std::collections::HashSet::new();

        for (step_idx, step) in setup.steps.iter_mut().enumerate() {
            for (op_idx, op) in step.ops.iter_mut().enumerate() {
                let tool_name = op
                    .fields
                    .get("tool")
                    .and_then(EvalVal::as_str)
                    .unwrap_or("")
                    .to_string();
                let tool = tools.get(&tool_name);

                if !is_auto_milling_op(&flavor, op, tool) {
                    continue;
                }

                let wp_key = op.work_plane.as_ref().map(|w| w.name.clone());
                let cur_top_z = *live_top_z.get(&wp_key).unwrap_or(&0.0);
                let kind = op.kind.clone();

                // Detect whether the op is intent-only (omits a core cutting parameter) vs
                // a fully explicit legacy op. Explicit legacy ops keep legacy compiler fallbacks
                // for secondary optional fields (`step_over`, `entry`, `lead_in`, `peck`, `coolant`)
                // so golden controller regressions have 0 byte drift and legacy validation tests
                // (e.g. non-center-cutting plunge rejection) remain 100% intact.
                if kind == "spot_drill"
                    && op
                        .fields
                        .get("depth")
                        .and_then(EvalVal::as_str)
                        .is_some_and(|s| s.eq_ignore_ascii_case("auto"))
                {
                    op.fields.remove("depth");
                }

                let has_speed = op.fields.contains_key("speed");
                let has_feed = op.fields.contains_key("feed");
                let has_step_down = op.fields.contains_key("step_down");
                let has_z_bottom =
                    op.fields.contains_key("z_bottom") || op.fields.contains_key("depth");
                let has_from_z = op.fields.contains_key("from_z");

                let is_orbital_csk = kind == "countersink"
                    && tool.is_some_and(|t| crate::validator::is_orbital_countersink_op(op, t));
                let is_helical_bore =
                    tool.is_some_and(|t| crate::validator::is_helical_bore_op(op, t));
                let is_hole_op = !is_orbital_csk
                    && !is_helical_bore
                    && matches!(
                        kind.as_str(),
                        "drill" | "spot_drill" | "countersink" | "ream" | "bore" | "cross_drill" | "axial_drill"
                    );
                let is_pitch_locked = kind == "tap";
                let uses_step_down = is_helical_bore
                    || matches!(
                        kind.as_str(),
                        "face_mill"
                            | "pocket"
                            | "rest_pocket"
                            | "profile_inside"
                            | "profile_outside"
                            | "slot"
                            | "keyway"
                            | "level_rough"
                            | "mill_flat"
                            | "polygon"
                    );

                let wants_auto_secondary = if is_pitch_locked {
                    !has_speed
                } else if kind == "spot_drill" {
                    !has_speed || !has_feed || !has_z_bottom
                } else if is_hole_op || kind == "thread_mill" || matches!(kind.as_str(), "chamfer" | "edge_break") {
                    !has_speed || !has_feed
                } else if kind == "face_mill" {
                    !has_speed || !has_feed || !has_step_down || !has_from_z
                } else if matches!(kind.as_str(), "rest_pocket" | "profile_inside") {
                    !has_speed || !has_feed || !has_step_down || !has_z_bottom
                } else if uses_step_down {
                    !has_speed || !has_feed || !has_step_down
                } else {
                    !has_speed || !has_feed
                };

                let mut fields_log: Vec<AutoDerivedField> = Vec::new();
                let mut tokens: Vec<String> = Vec::new();

                // -----------------------------------------------------------------
                // 1. Live Z tracking & prior-pocket contour inheritance
                // -----------------------------------------------------------------
                let contour_name = op
                    .fields
                    .get("boundary")
                    .or_else(|| op.fields.get("contour"))
                    .and_then(EvalVal::as_str)
                    .map(str::to_string);

                let prior_for_contour = contour_name
                    .as_ref()
                    .and_then(|cn| prior_pockets.get(&(wp_key.clone(), cn.clone())))
                    .cloned();

                if kind == "face_mill" {
                    if !op.fields.contains_key("from_z") {
                        if let Some(to_z) = q_val(op.fields.get("to_z"), &[Dimension::Length]) {
                            let from_z = if cur_top_z > to_z + 1e-6 {
                                cur_top_z
                            } else if let Some(alw) =
                                q_val(params.get("stock_top_alw"), &[Dimension::Length])
                                    .filter(|&a| a > 0.05)
                            {
                                to_z + alw
                            } else {
                                to_z + 1.0
                            };
                            op.fields
                                .insert("from_z".into(), EvalVal::Qty(Quantity::mm(round3(from_z))));
                            fields_log.push(AutoDerivedField {
                                field: "from_z".into(),
                                value: format!("{}mm", fmt_trim(from_z)),
                                reason: "tracked live stock top Z".into(),
                            });
                            tokens.push(format!("FZ{}", fmt_trim(from_z)));
                        }
                    }
                } else if matches!(kind.as_str(), "rest_pocket" | "profile_inside") {
                    if let Some(ref prior) = prior_for_contour {
                        if !op.fields.contains_key("z_top") {
                            op.fields.insert(
                                "z_top".into(),
                                EvalVal::Qty(Quantity::mm(round3(prior.z_top))),
                            );
                            fields_log.push(AutoDerivedField {
                                field: "z_top".into(),
                                value: format!("{}mm", fmt_trim(prior.z_top)),
                                reason: format!(
                                    "inherited from prior pocket on '{}'",
                                    contour_name.as_deref().unwrap_or("")
                                ),
                            });
                            tokens.push(format!("ZT{}", fmt_trim(prior.z_top)));
                        }
                        if !op.fields.contains_key("z_bottom") && !op.fields.contains_key("depth") {
                            op.fields.insert(
                                "z_bottom".into(),
                                EvalVal::Qty(Quantity::mm(round3(prior.z_bottom))),
                            );
                            fields_log.push(AutoDerivedField {
                                field: "z_bottom".into(),
                                value: format!("{}mm", fmt_trim(prior.z_bottom)),
                                reason: format!(
                                    "inherited from prior pocket on '{}'",
                                    contour_name.as_deref().unwrap_or("")
                                ),
                            });
                            tokens.push(format!("ZB{}", fmt_trim(prior.z_bottom)));
                        }
                        if kind == "rest_pocket" && wants_auto_secondary {
                            if !op.fields.contains_key("from_tool")
                                && !op.fields.contains_key("prev_tool")
                                && !op.fields.contains_key("prev_tool_dia")
                                && !prior.tool_name.is_empty()
                            {
                                op.fields.insert(
                                    "from_tool".into(),
                                    EvalVal::Ident(prior.tool_name.clone()),
                                );
                                fields_log.push(AutoDerivedField {
                                    field: "from_tool".into(),
                                    value: prior.tool_name.clone(),
                                    reason: format!(
                                        "inherited roughing tool from prior pocket on '{}'",
                                        contour_name.as_deref().unwrap_or("")
                                    ),
                                });
                            }
                            if !op.fields.contains_key("leave_wall") {
                                if let Some(lw) = prior.leave_wall {
                                    op.fields.insert(
                                        "leave_wall".into(),
                                        EvalVal::Qty(Quantity::mm(round3(lw))),
                                    );
                                    fields_log.push(AutoDerivedField {
                                        field: "leave_wall".into(),
                                        value: format!("{}mm", fmt_trim(lw)),
                                        reason: format!(
                                            "inherited from prior pocket on '{}'",
                                            contour_name.as_deref().unwrap_or("")
                                        ),
                                    });
                                }
                            }
                            if !op.fields.contains_key("leave_floor") {
                                if let Some(lf) = prior.leave_floor {
                                    op.fields.insert(
                                        "leave_floor".into(),
                                        EvalVal::Qty(Quantity::mm(round3(lf))),
                                    );
                                    fields_log.push(AutoDerivedField {
                                        field: "leave_floor".into(),
                                        value: format!("{}mm", fmt_trim(lf)),
                                        reason: format!(
                                            "inherited from prior pocket on '{}'",
                                            contour_name.as_deref().unwrap_or("")
                                        ),
                                    });
                                }
                            }
                            if !op.fields.contains_key("islands") {
                                if let Some(ref isl) = prior.islands {
                                    op.fields.insert("islands".into(), isl.clone());
                                    fields_log.push(AutoDerivedField {
                                        field: "islands".into(),
                                        value: "inherited".into(),
                                        reason: format!(
                                            "inherited islands from prior pocket on '{}'",
                                            contour_name.as_deref().unwrap_or("")
                                        ),
                                    });
                                }
                            }
                        }
                    }
                }

                // General `z_top` (or `z_face` for edge_break/chamfer) from live top Z
                if matches!(kind.as_str(), "edge_break" | "chamfer") {
                    if !op.fields.contains_key("z_face")
                        && !op.fields.contains_key("z_top")
                        && (cur_top_z.abs() > 1e-6 || wants_auto_secondary)
                    {
                        op.fields.insert(
                            "z_face".into(),
                            EvalVal::Qty(Quantity::mm(round3(cur_top_z))),
                        );
                        op.fields.insert("_auto_z_top".into(), EvalVal::Bool(true));
                        fields_log.push(AutoDerivedField {
                            field: "z_face".into(),
                            value: format!("{}mm", fmt_trim(cur_top_z)),
                            reason: "tracked live machined top Z".into(),
                        });
                        tokens.push(format!("ZF{}", fmt_trim(cur_top_z)));
                    }
                } else if kind != "face_mill"
                    && !op.fields.contains_key("z_top")
                    && (cur_top_z.abs() > 1e-6 || wants_auto_secondary)
                {
                    op.fields.insert(
                        "z_top".into(),
                        EvalVal::Qty(Quantity::mm(round3(cur_top_z))),
                    );
                    op.fields.insert("_auto_z_top".into(), EvalVal::Bool(true));
                    fields_log.push(AutoDerivedField {
                        field: "z_top".into(),
                        value: format!("{}mm", fmt_trim(cur_top_z)),
                        reason: "tracked live machined top Z".into(),
                    });
                    tokens.push(format!("ZT{}", fmt_trim(cur_top_z)));
                }

                // If tool doesn't exist in declaration table, skip cutting physics (validator will flag unknown tool).
                let Some(tool_map) = tool else {
                    if kind == "face_mill" {
                        if let Some(tz) = q_val(op.fields.get("to_z"), &[Dimension::Length]) {
                            live_top_z.insert(wp_key, tz);
                        }
                    }
                    continue;
                };

                let machine_supports_tsc =
                    eff_machine.is_some_and(|m| m.options.tsc_on_mcode.is_some());
                let is_udrill = process_health::tool_is_udrill(tool_map);

                // -----------------------------------------------------------------
                // 2. Coolant default (before speed/peck so TSC vs flood is known)
                // -----------------------------------------------------------------
                if !op.fields.contains_key("coolant") && wants_auto_secondary {
                    let tool_cool = tool_map
                        .get("coolant_type")
                        .and_then(EvalVal::as_str)
                        .unwrap_or("");
                    let chosen_coolant = if matches!(tool_cool, "tsc" | "through_spindle")
                        && machine_supports_tsc
                    {
                        "through_spindle"
                    } else if is_udrill
                        && machine_supports_tsc
                        && !matches!(tool_cool, "external" | "flood" | "mql" | "mist" | "air" | "dry")
                    {
                        "through_spindle"
                    } else if mech.name.contains("Polymer") {
                        "mist"
                    } else {
                        "flood"
                    };
                    op.fields
                        .insert("coolant".into(), EvalVal::Ident(chosen_coolant.into()));
                    fields_log.push(AutoDerivedField {
                        field: "coolant".into(),
                        value: chosen_coolant.into(),
                        reason: if is_udrill && chosen_coolant == "through_spindle" {
                            "through-spindle coolant preferred for indexable U-drill chip evacuation".into()
                        } else {
                            format!("default coolant for {}", mech.name)
                        },
                    });
                }

                let is_tsc =
                    machine_supports_tsc && process_health::is_tsc_coolant(op, Some(tool_map));
                let substrate = process_health::tool_substrate_class(tool_map);
                let is_hss = matches!(substrate, "hss" | "hss_oxide" | "hss_co");
                let tool_type = tool_map
                    .get("type")
                    .and_then(EvalVal::as_str)
                    .unwrap_or("");
                let tdia = resolve_tool_dia(tool_map, op);
                let flutes = tool_map
                    .get("flutes")
                    .and_then(EvalVal::as_qty)
                    .map(|q| q.value)
                    .unwrap_or_else(|| turning_geom::default_milling_flutes(&kind))
                    .max(1.0);
                let eff_dia = if matches!(kind.as_str(), "chamfer" | "edge_break") {
                    (tdia * 0.75).max(1.5)
                } else {
                    tdia
                };

                // Auto-derive safe `spot_drill` depth within physical cutting cone (`<= 0.88 * h_cone`)
                // and sized to relieve the chisel web of any following twist drill!
                if kind == "spot_drill"
                    && !op.fields.contains_key("depth")
                    && !op.fields.contains_key("z_bottom")
                {
                    let mat_phys = crate::cutting_physics::MaterialPhysics::lookup(
                        &material,
                        prog_snapshot.hardness_hb,
                    );
                    let spot_sub = resolve_physics_tool_substrate(tool_map);
                    let spot_ang = q_val(tool_map.get("angle"), &[Dimension::Angle])
                        .unwrap_or(if tool_type == "center_drill" { 60.0 } else { 90.0 });
                    let spot_tip = q_val(
                        tool_map.get("tip_dia"),
                        &[Dimension::Length, Dimension::Diameter],
                    )
                    .or_else(|| {
                        q_val(
                            tool_map.get("tip_rad"),
                            &[Dimension::Length, Dimension::Radius],
                        )
                        .map(|r| 2.0 * r)
                    })
                    .unwrap_or(0.0);
                    let spot_spec = crate::cutting_physics::AxialDrillSpec::spot_drill(
                        tdia, spot_ang, spot_sub,
                    )
                    .with_tip_flat_dia(spot_tip);
                    let next_drill_dia = find_following_drill_dia_mm(
                        &prog_snapshot,
                        setup_snapshot,
                        step_idx,
                        op_idx,
                        op,
                    );
                    let spot_rep = crate::cutting_physics::evaluate_spot_and_drill_mechanics(
                        &mat_phys,
                        &spot_spec,
                        0.5,
                        1500.0,
                        0.04,
                        next_drill_dia,
                    );
                    let safe_ceil = spot_rep.safe_cone_depth_ceiling_mm.max(0.20);
                    let raw_dep = spot_rep
                        .optimal_spot_depth_mm
                        .unwrap_or_else(|| (0.60 * spot_rep.h_cone_mm).max(0.25));
                    let auto_dep = round2(raw_dep.clamp(0.20_f64.min(safe_ceil), safe_ceil));
                    op.fields
                        .insert("depth".into(), EvalVal::Qty(Quantity::mm(auto_dep)));
                    let reason = if let (Some(dd), Some(mouth)) =
                        (next_drill_dia, spot_rep.optimal_spot_mouth_dia_mm)
                    {
                        format!(
                            "Ø{mouth:.2}mm web-relief dimple for Ø{dd:.1}mm drill (<= {:.2}mm cone ceiling of Ø{tdia:.1}×{spot_ang:.0}°)",
                            spot_rep.safe_cone_depth_ceiling_mm
                        )
                    } else {
                        format!(
                            "safe spot cone plunge (<= {:.2}mm ceiling of h_cone={:.2}mm)",
                            spot_rep.safe_cone_depth_ceiling_mm, spot_rep.h_cone_mm
                        )
                    };
                    fields_log.push(AutoDerivedField {
                        field: "depth".into(),
                        value: format!("{}mm", fmt_trim(auto_dep)),
                        reason,
                    });
                    tokens.push(format!("D{}", fmt_trim(auto_dep)));
                }

                // Pre-compute axial cut span and tool L/D stickout so radial step_over can
                // auto-select HEM low-ae on deep / long-reach / open work-hardening pockets.
                let cut_span_z = if kind == "face_mill" {
                    match (
                        q_val(op.fields.get("from_z"), &[Dimension::Length]),
                        q_val(op.fields.get("to_z"), &[Dimension::Length]),
                    ) {
                        (Some(fz), Some(tz)) => Some((fz - tz).abs()).filter(|&d| d > 1e-4),
                        _ => None,
                    }
                } else {
                    match (
                        q_val(op.fields.get("z_top"), &[Dimension::Length]),
                        q_val(op.fields.get("z_bottom"), &[Dimension::Length]),
                    ) {
                        (Some(zt), Some(zb)) => Some((zt - zb).abs()).filter(|&d| d > 1e-4),
                        _ => q_val(op.fields.get("depth"), &[Dimension::Length])
                            .map(f64::abs)
                            .filter(|&d| d > 1e-4),
                    }
                };

                let is_solid_em = crate::adaptive_mill::tool_is_solid_endmill(tool_map);
                let is_indexable_fm = crate::adaptive_mill::tool_is_indexable_face_mill(tool_map);
                let stickout_ld = if ((kind == "face_mill" || kind == "pocket") && !is_solid_em)
                    || is_hole_op
                    || is_pitch_locked
                {
                    1.0
                } else {
                        let reach_mm = q_val(tool_map.get("reach"), &[Dimension::Length])
                            .or_else(|| {
                                q_val(tool_map.get("flute_len"), &[Dimension::Length])
                                    .map(|fl| fl * 1.15)
                            })
                            .unwrap_or(tdia * 2.5);
                        (reach_mm / tdia.max(0.5)).max(1.0)
                    };

                let is_open_pocket = kind == "pocket"
                    && setup_snapshot.is_some_and(|st| {
                        crate::adaptive_mill::is_geom_open_pocket(&prog_snapshot, st, op, tdia)
                    });

                // -----------------------------------------------------------------
                // 3. Radial step_over (computed before step_down for HEM coupling)
                // -----------------------------------------------------------------
                let pocket_strategy = if kind == "pocket" {
                    crate::adaptive_mill::parse_pocket_strategy(op.fields.get("strategy"))
                        .unwrap_or(crate::adaptive_mill::PocketStrategy::Auto)
                } else {
                    crate::adaptive_mill::PocketStrategy::Auto
                };
                let explicit_adaptive = pocket_strategy.is_explicit_low_ae();
                let pocket_full_slot_apex = kind == "pocket"
                    && crate::adaptive_mill::pocket_incurs_full_slot_apex(
                        &prog_snapshot,
                        setup_snapshot,
                        op,
                        tdia,
                    );
                let is_narrow_wh_troch_slot = kind == "pocket"
                    && env.work_hardening
                    && !pocket_full_slot_apex
                    && is_narrow_trochoidal_slot_eligible(op, &contours, tdia);
                let is_wh_hem_pocket = kind == "pocket"
                    && is_solid_em
                    && env.work_hardening
                    && !pocket_full_slot_apex
                    && pocket_strategy == crate::adaptive_mill::PocketStrategy::Auto
                    && (is_open_pocket
                        || cut_span_z.is_some_and(|z| z >= tdia * 1.5 - 1e-6)
                        || stickout_ld >= 3.5 - 1e-6);

                let fm_strategy = if kind == "face_mill" {
                    crate::adaptive_mill::parse_face_mill_strategy(op.fields.get("strategy"))
                        .unwrap_or(crate::adaptive_mill::FaceMillStrategy::Auto)
                } else {
                    crate::adaptive_mill::FaceMillStrategy::Auto
                };
                let is_hem_face_mill = kind == "face_mill"
                    && crate::adaptive_mill::should_auto_hem_face_mill(
                        op, tool_map, tdia, cut_span_z,
                    );

                let prof_strategy = if kind == "profile_outside" {
                    crate::adaptive_mill::parse_profile_strategy(op.fields.get("strategy"))
                        .unwrap_or(crate::adaptive_mill::ProfileStrategy::Auto)
                } else {
                    crate::adaptive_mill::ProfileStrategy::Auto
                };
                let prior_outside_lw = if kind == "profile_outside" {
                    setup_snapshot.and_then(|st| {
                        crate::adaptive_mill::prior_profile_outside_cleared_lw(
                            st,
                            op,
                            Some((step_idx, op_idx)),
                        )
                    })
                } else {
                    None
                };
                let profile_outside_overhang = if kind == "profile_outside" {
                    crate::adaptive_mill::profile_outside_overhang_mm(
                        &prog_snapshot,
                        setup_snapshot,
                        op,
                        prior_outside_lw,
                    )
                } else {
                    0.0
                };
                let is_hem_profile_outside = kind == "profile_outside"
                    && crate::adaptive_mill::should_auto_hem_profile_outside(
                        op,
                        tool_map,
                        tdia,
                        cut_span_z,
                        profile_outside_overhang,
                    );

                if (wants_auto_secondary
                    || (kind == "face_mill"
                        && fm_strategy == crate::adaptive_mill::FaceMillStrategy::Hem
                        && is_hem_face_mill)
                    || (kind == "profile_outside"
                        && prof_strategy == crate::adaptive_mill::ProfileStrategy::Hem
                        && is_hem_profile_outside))
                    && !op.fields.contains_key("step_over")
                    && !(kind == "surface_finish" && op.fields.contains_key("scallop"))
                    && (matches!(
                        kind.as_str(),
                        "face_mill" | "pocket" | "rest_pocket" | "level_rough" | "surface_finish"
                    ) || (kind == "profile_outside" && is_hem_profile_outside))
                {
                    let mut pct = match kind.as_str() {
                        "face_mill" if is_hem_face_mill => {
                            if env.work_hardening {
                                14.0
                            } else if mech.name.contains("Steel") || mech.name.contains("Iron") {
                                15.0
                            } else {
                                18.0
                            }
                        }
                        "face_mill" => 75.0,
                        "profile_outside" if is_hem_profile_outside => {
                            crate::adaptive_mill::profile_outside_hem_default_ae_pct(&material)
                        }
                        "pocket" if explicit_adaptive => {
                            if let Some(cap_mm) = crate::adaptive_mill::max_engagement_to_ae_mm(
                                op.fields.get("max_engagement"),
                                tdia,
                            ) {
                                ((cap_mm / tdia) * 100.0).clamp(5.0, 35.0)
                            } else if matches!(
                                pocket_strategy,
                                crate::adaptive_mill::PocketStrategy::Hem
                                    | crate::adaptive_mill::PocketStrategy::Trochoidal
                            ) {
                                if env.work_hardening {
                                    10.0
                                } else if mech.name.contains("Steel") || mech.name.contains("Iron")
                                {
                                    15.0
                                } else {
                                    18.0
                                }
                            } else if env.work_hardening {
                                12.0
                            } else if mech.name.contains("Steel") || mech.name.contains("Iron") {
                                15.0
                            } else {
                                20.0
                            }
                        }
                        "pocket" if is_narrow_wh_troch_slot => 10.0,
                        "pocket" if is_wh_hem_pocket => {
                            if let Some(cap_mm) = crate::adaptive_mill::max_engagement_to_ae_mm(
                                op.fields.get("max_engagement"),
                                tdia,
                            ) {
                                ((cap_mm / tdia) * 100.0).clamp(5.0, 15.0)
                            } else {
                                15.0
                            }
                        }
                        "pocket" if is_indexable_fm => 65.0,
                        "pocket" => {
                            if env.work_hardening
                                || mech.name.contains("Steel")
                                || mech.name.contains("Iron")
                            {
                                35.0
                            } else {
                                45.0
                            }
                        }
                        "rest_pocket" => {
                            if env.work_hardening {
                                25.0
                            } else if mech.name.contains("Steel") || mech.name.contains("Iron") {
                                35.0
                            } else {
                                45.0
                            }
                        }
                        "surface_finish" => 15.0,
                        _ => {
                            if env.work_hardening || mech.name.contains("Steel") {
                                35.0
                            } else {
                                45.0
                            }
                        }
                    };
                    if let Some(max_so) = tool_map.get("max_step_over").and_then(EvalVal::as_qty) {
                        let max_pct = if max_so.dimension == Dimension::Percent {
                            max_so.value
                        } else if max_so.dimension == Dimension::Length && tdia > 0.5 {
                            (max_so.value / tdia) * 100.0
                        } else {
                            pct
                        };
                        pct = pct.min(max_pct.clamp(10.0, 90.0));
                    }
                    let is_gentle_face_skim_so = kind == "face_mill"
                        && (op.fields.get("gentle_skim").and_then(EvalVal::as_bool) == Some(true)
                            || op.fields.get("worn_insert").and_then(EvalVal::as_bool) == Some(true)
                            || tool_map.get("worn_insert").and_then(EvalVal::as_bool) == Some(true));
                    if is_gentle_face_skim_so && !is_hem_face_mill {
                        pct = pct.min(55.0);
                    }
                    let pct_r = pct.round();
                    op.fields.insert(
                        "step_over".into(),
                        EvalVal::Qty(Quantity::new(pct_r, Dimension::Percent)),
                    );
                    let reason = if is_hem_face_mill {
                        format!(
                            "{pct_r:.0}% D deep-flute HEM side-facing radial stepover in {}",
                            mech.name
                        )
                    } else if is_hem_profile_outside {
                        format!(
                            "{pct_r:.0}% D deep-flute HEM outside-in radial peel in {}",
                            mech.name
                        )
                    } else if explicit_adaptive {
                        format!(
                            "{pct_r:.0}% D low-engagement adaptive/HEM radial stepover in {}",
                            mech.name
                        )
                    } else if is_narrow_wh_troch_slot {
                        format!(
                            "10% D HEM trochoidal peel for narrow work-hardening {} slot",
                            mech.name
                        )
                    } else if is_wh_hem_pocket {
                        format!(
                            "{pct_r:.0}% D auto-HEM radial engagement for deep/open work-hardening {} pocket",
                            mech.name
                        )
                    } else {
                        format!("material-aware {} radial engagement", mech.name)
                    };
                    fields_log.push(AutoDerivedField {
                        field: "step_over".into(),
                        value: format!("{pct_r:.0}%"),
                        reason,
                    });
                    tokens.push(format!("AE{pct_r:.0}%"));
                }

                // -----------------------------------------------------------------
                // 4. Spindle Speed (`speed` in rpm)
                // -----------------------------------------------------------------
                let is_gummy_mild = crate::turning_geom::is_low_carbon_gummy_steel(&material);
                let is_twist_drill_op = matches!(kind.as_str(), "drill" | "cross_drill" | "axial_drill")
                    && !is_udrill
                    && matches!(tool_type, "twist_drill" | "");
                let hole_pts_for_op: Vec<(f64, f64)> = if matches!(
                    kind.as_str(),
                    "drill" | "cross_drill" | "axial_drill" | "spot_drill" | "center_drill"
                ) {
                    crate::validator::resolve_op_points(op, &prog_snapshot)
                } else {
                    Vec::new()
                };
                let oversized_pilot_dia: Option<f64> = if is_twist_drill_op {
                    hole_pts_for_op
                        .iter()
                        .filter_map(|&(px, py)| {
                            let key = (
                                wp_key.clone(),
                                (px * 100.0).round() as i64,
                                (py * 100.0).round() as i64,
                            );
                            prior_drills.get(&key).copied()
                        })
                        .filter(|&pd| pd < tdia - 0.05 && pd > 0.35 * tdia)
                        .fold(None, |acc, pd| Some(acc.map_or(pd, |a: f64| a.max(pd))))
                } else {
                    None
                };
                let is_unspotted_mill_scale_hss = is_twist_drill_op
                    && is_hss
                    && is_gummy_mild
                    && oversized_pilot_dia.is_none()
                    && cur_top_z >= -0.05
                    && q_val(op.fields.get("z_top"), &[Dimension::Length]).unwrap_or(cur_top_z) >= -0.05
                    && q_val(tool_map.get("angle"), &[Dimension::Angle]).unwrap_or(118.0) <= 125.0
                    && !hole_pts_for_op.is_empty()
                    && hole_pts_for_op.iter().all(|&(px, py)| {
                        let key = (
                            wp_key.clone(),
                            (px * 100.0).round() as i64,
                            (py * 100.0).round() as i64,
                        );
                        !prior_spots.contains(&key) && !prior_drills.contains_key(&key)
                    });

                let mut actual_rpm: f64 = if let Some(sp) = op.fields.get("speed").and_then(EvalVal::as_qty)
                {
                    match sp.dimension {
                        Dimension::SpindleSpeed => sp.value.max(1.0),
                        Dimension::SurfaceSpeed => {
                            ((1000.0 * sp.value.max(0.1)) / (PI * eff_dia)).min(setup_max_rpm)
                        }
                        _ => 1000.0,
                    }
                } else {
                    let udrill_ld = cut_span_z.unwrap_or(tdia * 2.0) / tdia.max(1.0);
                    let (mut vc_min, mut vc_max) = if is_udrill
                        && matches!(kind.as_str(), "drill" | "cross_drill" | "axial_drill")
                    {
                        process_health::udrill_vc_window_for(&material, udrill_ld)
                    } else {
                        let vc_kind = if kind == "pocket" && is_indexable_fm {
                            "face_mill"
                        } else if is_helical_bore {
                            "profile_inside"
                        } else {
                            kind.as_str()
                        };
                        process_health::mill_vc_window_for(&material, vc_kind, Some(tool_map), is_tsc)
                    };
                    if let Some(vc_cap) =
                        q_val(tool_map.get("vc_max"), &[Dimension::SurfaceSpeed])
                    {
                        vc_max = vc_max.min(vc_cap);
                        vc_min = vc_min.min(vc_max * 0.85);
                    }
                    let mut rmin = (1000.0 * vc_min) / (PI * eff_dia);
                    let mut rmax = (1000.0 * vc_max) / (PI * eff_dia);
                    rmax = rmax.min(setup_max_rpm);
                    if rmin > rmax * 0.80 {
                        rmin = (rmax * 0.55).max(300.0);
                    }
                    let opt_min = round_rpm(rmin);
                    let opt_max = round_rpm(rmax).max(opt_min);
                    let frac = if kind == "thread_mill" { 0.40 } else { 0.50 };
                    let mut chosen_rpm = round_rpm(lerp(opt_min, opt_max, frac))
                        .clamp(opt_min, opt_max)
                        .min(setup_max_rpm);
                    let tool_reach_ld = if is_solid_em {
                        let fl_est = q_val(tool_map.get("flute_len"), &[Dimension::Length])
                            .unwrap_or(tdia * 2.0);
                        let r_est = q_val(tool_map.get("reach"), &[Dimension::Length])
                            .unwrap_or(fl_est * 1.2);
                        r_est / tdia.max(0.5)
                    } else {
                        0.0
                    };
                    let mut rpm_note = String::new();
                    if let Some(pd) = oversized_pilot_dia {
                        chosen_rpm = round_rpm(chosen_rpm * 0.75).max(150.0);
                        rpm_note = format!(" (-25% derate for counter-drilling Ø{pd:.1}mm pilot)");
                    } else if is_unspotted_mill_scale_hss {
                        chosen_rpm = round_rpm(chosen_rpm * 0.85).max(150.0);
                        rpm_note = " (-15% derate for unspotted hot-rolled mill-scale entry)".to_string();
                    } else if is_solid_em && tool_reach_ld > 5.0 {
                        let ld_vc_scale = (1.0 - 0.06 * (tool_reach_ld - 5.0).clamp(0.0, 5.0)).clamp(0.70, 1.0);
                        chosen_rpm = round_rpm(chosen_rpm * ld_vc_scale).max(150.0);
                        rpm_note = format!(" (L/D={tool_reach_ld:.1} high-reach chatter derate)");
                    }
                    let chosen_vc = (PI * eff_dia * chosen_rpm) / 1000.0;
                    op.fields.insert(
                        "speed".into(),
                        EvalVal::Qty(Quantity::new(chosen_rpm, Dimension::SpindleSpeed)),
                    );
                    op.fields.insert("_auto_speed".into(), EvalVal::Bool(true));
                    fields_log.push(AutoDerivedField {
                        field: "speed".into(),
                        value: format!("{chosen_rpm:.0} rpm"),
                        reason: format!(
                            "balanced Vc={chosen_vc:.0} m/min (window {vc_min:.0}-{vc_max:.0} m/min) for {substrate} in {}{rpm_note}",
                            mech.name
                        ),
                    });
                    tokens.push(format!("S{chosen_rpm:.0}"));
                    chosen_rpm
                };

                let actual_vc = (PI * eff_dia * actual_rpm) / 1000.0;

                // -----------------------------------------------------------------
                // 5. Effective radial engagement `ae_mm` (exact parity with process_health)
                // -----------------------------------------------------------------
                let troch_peel_ae = if kind == "pocket" {
                    crate::adaptive_mill::effective_pocket_ae_mm(
                        &prog_snapshot,
                        setup_snapshot,
                        op,
                        tdia,
                    )
                } else {
                    None
                };

                let prior_inside_ae = if kind == "profile_inside" {
                    prior_for_contour.as_ref().and_then(|prior| {
                        let op_zb = q_val(op.fields.get("z_bottom"), &[Dimension::Length]);
                        let z_ok = op_zb.is_none_or(|ob| prior.z_bottom <= ob + 0.5);
                        if z_ok {
                            let pw = prior.leave_wall.unwrap_or(0.0);
                            let cw = q_val(op.fields.get("leave_wall"), &[Dimension::Length])
                                .unwrap_or(0.0);
                            Some((pw - cw).max(0.05))
                        } else {
                            None
                        }
                    })
                } else {
                    None
                };

                let nominal_ae_mm = match op.fields.get("step_over").and_then(EvalVal::as_qty) {
                    Some(q) if q.dimension == Dimension::Percent => tdia * (q.value / 100.0),
                    Some(q) if q.dimension == Dimension::Length => q.value,
                    _ => match kind.as_str() {
                        "slot" | "keyway" => tdia,
                        "pocket" => troch_peel_ae.unwrap_or(tdia * 0.50),
                        "face_mill" => {
                            if is_hem_face_mill {
                                tdia * 0.15
                            } else {
                                tdia * 0.75
                            }
                        }
                        "profile_outside" => {
                            if profile_outside_overhang > 1e-4
                                && profile_outside_overhang <= tdia * 0.15 + 1e-6
                            {
                                profile_outside_overhang.max(0.05)
                            } else {
                                estimate_profile_outside_ae(op, &contours, &stock, tdia, Some(tool_map), mech.name)
                            }
                        }
                        "profile_inside" | "surface_finish" => prior_inside_ae.unwrap_or_else(|| {
                            q_val(op.fields.get("leave_wall"), &[Dimension::Length])
                                .filter(|&w| w > 0.05)
                                .unwrap_or((tdia * 0.08).clamp(0.25, 1.0))
                        }),
                        "chamfer" | "edge_break" => {
                            q_val(op.fields.get("size"), &[Dimension::Length]).unwrap_or(0.6)
                        }
                        _ => tdia * 0.45,
                    },
                };

                let ae_mm = if kind == "pocket" {
                    troch_peel_ae.unwrap_or_else(|| tdia.max(nominal_ae_mm))
                } else {
                    nominal_ae_mm
                };

                // -----------------------------------------------------------------
                // 6. Coupled Feed Rate (`feed` in mm/min) & Axial Stepdown (`step_down` / `peck`)
                // -----------------------------------------------------------------
                // Pre-compute target feed (mm/min) & chip load (fz) so we can couple power/deflection
                let feed_auto = !is_pitch_locked && !op.fields.contains_key("feed");
                let mut fz_min = 0.0;
                let mut fz_max = 0.0;
                let mut chosen_fz = 0.0;
                let mut chosen_vf_mm_min: f64;

                if is_pitch_locked {
                    chosen_vf_mm_min = 0.0;
                } else if is_hole_op {
                    if let Some(fq) = op.fields.get("feed").and_then(EvalVal::as_qty) {
                        chosen_vf_mm_min = match fq.dimension {
                            Dimension::FeedPerRev => fq.value * actual_rpm,
                            _ => fq.value,
                        };
                    } else {
                        let udrill_ld = cut_span_z.unwrap_or(tdia * 2.0) / tdia.max(1.0);
                        let (fpr_min, fpr_max) = if is_udrill
                            && matches!(kind.as_str(), "drill" | "cross_drill" | "axial_drill")
                        {
                            process_health::udrill_fpr_window_for(&material, tdia, udrill_ld)
                        } else {
                            process_health::mill_hole_fpr_window_for(&material, &kind, tdia, Some(tool_map))
                        };
                        let mut fpr = lerp(fpr_min, fpr_max, 0.50);
                        if env.work_hardening {
                            let rub_floor = if is_udrill {
                                0.045
                            } else if kind == "spot_drill" && !is_hss {
                                // Broad-web carbide spot drills derate to ~0.55x twist-drill fpr to limit chisel thrust
                                (0.0033 * tdia).max(0.015) * 1.15
                            } else {
                                (0.006 * tdia).max(0.02) * 1.20
                            };
                            fpr = fpr.max(rub_floor).min(fpr_max);
                        }
                        if kind == "spot_drill" && !is_hss && env.work_hardening {
                            let mat_phys = crate::cutting_physics::MaterialPhysics::lookup(
                                &material,
                                prog_snapshot.hardness_hb,
                            );
                            let spot_sub = resolve_physics_tool_substrate(tool_map);
                            let spot_ang = q_val(tool_map.get("angle"), &[Dimension::Angle])
                                .unwrap_or(if tool_type == "center_drill" { 60.0 } else { 90.0 });
                            let spot_spec = crate::cutting_physics::AxialDrillSpec::spot_drill(
                                tdia, spot_ang, spot_sub,
                            );
                            let spot_dep = cut_span_z.unwrap_or(tdia * 0.20).max(0.2);
                            let max_chisel_thrust_n = (110.0 * tdia).max(450.0);
                            let rep = crate::cutting_physics::evaluate_spot_and_drill_mechanics(
                                &mat_phys,
                                &spot_spec,
                                spot_dep,
                                actual_rpm,
                                fpr,
                                None,
                            );
                            if rep.axial_thrust_fz_n > max_chisel_thrust_n {
                                let scale = (max_chisel_thrust_n / rep.axial_thrust_fz_n).clamp(0.45, 1.0);
                                fpr = (fpr * scale).clamp(fpr_min, fpr_max);
                            }
                        }
                        let phys_cap = (0.06 * tdia).max(0.15) * 0.80;
                        fpr = fpr.min(phys_cap);
                        let round_hole_f = |v: f64| -> f64 {
                            if v < 60.0 {
                                v.round().max(5.0)
                            } else {
                                round_feed_min(v)
                            }
                        };
                        let vf_lo = round_hole_f(fpr_min * actual_rpm);
                        let vf_hi = round_hole_f(fpr_max * actual_rpm).max(vf_lo);
                        chosen_vf_mm_min = round_hole_f(fpr * actual_rpm).clamp(vf_lo, vf_hi);
                        op.fields.insert(
                            "feed".into(),
                            EvalVal::Qty(Quantity::new(chosen_vf_mm_min, Dimension::FeedPerMin)),
                        );
                        let actual_fpr = chosen_vf_mm_min / actual_rpm.max(1.0);
                        fields_log.push(AutoDerivedField {
                            field: "feed".into(),
                            value: format!("{chosen_vf_mm_min:.0} mm/min"),
                            reason: format!(
                                "balanced {actual_fpr:.3} mm/rev (opt {fpr_min:.3}-{fpr_max:.3}) at {actual_rpm:.0} rpm"
                            ),
                        });
                        tokens.push(format!("F{chosen_vf_mm_min:.0}"));
                    }
                } else {
                    let fz_kind = if is_helical_bore {
                        "profile_inside"
                    } else {
                        kind.as_str()
                    };
                    let bounds = turning_geom::milling_chip_load_bounds(
                        &material, fz_kind, tool_type, tdia,
                    );
                    fz_min = bounds.opt_min;
                    fz_max = bounds.opt_max;
                    if let Some(max_fz_cap) =
                        q_val(tool_map.get("max_fz"), &[Dimension::FeedPerTooth])
                    {
                        fz_max = fz_max.min(max_fz_cap);
                        fz_min = fz_min.min(fz_max * 0.85);
                    }
                    if let Some(fq) = op.fields.get("feed").and_then(EvalVal::as_qty) {
                        chosen_vf_mm_min = match fq.dimension {
                            Dimension::FeedPerTooth => fq.value * actual_rpm * flutes,
                            Dimension::FeedPerRev => fq.value * actual_rpm,
                            _ => fq.value,
                        };
                        chosen_fz = chosen_vf_mm_min / (actual_rpm * flutes).max(1.0);
                    } else {
                        let is_gentle_face_skim = kind == "face_mill"
                            && (op.fields.get("gentle_skim").and_then(EvalVal::as_bool) == Some(true)
                                || op.fields.get("worn_insert").and_then(EvalVal::as_bool) == Some(true)
                                || tool_map.get("worn_insert").and_then(EvalVal::as_bool) == Some(true));
                        let frac = if kind == "thread_mill" {
                            0.35
                        } else if is_gentle_face_skim {
                            0.15
                        } else {
                            0.50
                        };
                        chosen_fz = lerp(fz_min, fz_max, frac);
                        if env.work_hardening {
                            let rub_mult = if is_gentle_face_skim { 1.06 } else { 1.18 };
                            chosen_fz = chosen_fz
                                .max(bounds.diag_rubbing_min * rub_mult)
                                .clamp(fz_min, fz_max);
                        }
                        chosen_vf_mm_min =
                            round_feed_min(chosen_fz * actual_rpm * flutes);
                    }
                }

                // Stepdown (`step_down`) or Peck (`peck`)
                // NEVER auto-inject `peck` on indexable U-drills (`u_drill` / `indexable_drill`): pecking chips/breaks inserts!
                if matches!(kind.as_str(), "drill" | "cross_drill" | "axial_drill") {
                    if !is_udrill && wants_auto_secondary && !op.fields.contains_key("peck") {
                        let hole_depth = cut_span_z.unwrap_or(0.0);
                        if env.work_hardening || hole_depth > tdia * 1.5 {
                            let (peck_min, peck_max) = process_health::mill_peck_window_for(
                                &material,
                                tdia,
                                Some(tool_map),
                                is_tsc,
                            );
                            let target_peck = if env.work_hardening && matches!(substrate, "hss" | "hss_oxide") && !is_tsc {
                                (tdia * 0.20).clamp(peck_min, peck_max)
                            } else if env.work_hardening && is_hss && !is_tsc && hole_depth >= tdia * 2.5 - 1e-6 {
                                (tdia * 0.24).clamp(peck_min, peck_max.min((tdia * 0.28).max(peck_min)))
                            } else if env.work_hardening && is_hss {
                                (tdia * 0.38).clamp(peck_min, peck_max)
                            } else if is_gummy_mild && is_hss && !is_tsc {
                                (tdia * 0.30).clamp(peck_min, peck_max)
                            } else {
                                lerp(peck_min, peck_max, 0.45)
                            };
                            let mut peck_mm = round_doc(target_peck).clamp(peck_min, peck_max);
                            if hole_depth > 0.5 && peck_mm > hole_depth {
                                peck_mm = round_doc(hole_depth.max(peck_min).min(peck_max));
                            }
                            op.fields
                                .insert("peck".into(), EvalVal::Qty(Quantity::mm(peck_mm)));
                            let peck_mode = crate::cycle_opt::resolve_peck_mode(
                                crate::cycle_opt::parse_peck_mode_val(op.fields.get("peck_mode"))
                                    .ok()
                                    .flatten(),
                                &material,
                                hole_depth,
                                tdia,
                            );
                            fields_log.push(AutoDerivedField {
                                field: "peck".into(),
                                value: format!("{}mm", fmt_trim(peck_mm)),
                                reason: format!(
                                    "{:.2}xD safe {} ({}) peck for {substrate} in {}",
                                    peck_mm / tdia,
                                    peck_mode.as_str(),
                                    peck_mode.iso_gcode(),
                                    mech.name
                                ),
                            });
                            tokens.push(format!("Q{}", fmt_trim(peck_mm)));
                        }
                    }
                } else if uses_step_down && !op.fields.contains_key("step_down") {
                    let ap_kind = if kind == "pocket" && is_indexable_fm {
                        "face_mill"
                    } else if is_helical_bore {
                        "profile_inside"
                    } else {
                        kind.as_str()
                    };
                    let (mut ap_min, mut ap_max) =
                        process_health::mill_ap_window_for(&material, ap_kind, tdia);

                    let flute_len = q_val(tool_map.get("flute_len"), &[Dimension::Length])
                        .unwrap_or(tdia * 2.0);

                    let hem_ae_thresh =
                        tdia * if explicit_adaptive { 0.25 } else { 0.20 } + 1e-6;
                    let is_pocket_low_ae_hem =
                        troch_peel_ae.is_some_and(|ae| ae <= hem_ae_thresh);
                    let is_hem_face_mill_ap = is_hem_face_mill && ae_mm <= tdia * 0.25 + 1e-6;
                    let is_hem_profile_outside_ap =
                        is_hem_profile_outside && ae_mm <= tdia * 0.25 + 1e-6;
                    let is_light_outside_finish_skim = kind == "profile_outside"
                        && !is_hem_profile_outside_ap
                        && is_solid_em
                        && prof_strategy != crate::adaptive_mill::ProfileStrategy::Conventional
                        && profile_outside_overhang > 1e-4
                        && profile_outside_overhang <= tdia * 0.15 + 1e-6
                        && ae_mm <= tdia * 0.15 + 1e-6;
                    let is_low_ae_hem = is_pocket_low_ae_hem
                        || is_hem_face_mill_ap
                        || is_hem_profile_outside_ap
                        || is_light_outside_finish_skim
                        || prior_inside_ae.is_some_and(|ae| ae <= tdia * 0.15);

                    if is_hem_face_mill_ap {
                        let hem_cap = (flute_len * 0.85).min(tdia * 2.0);
                        ap_max = ap_max.max(hem_cap);
                    } else if (is_pocket_low_ae_hem && is_open_pocket)
                        || is_hem_profile_outside_ap
                        || is_light_outside_finish_skim
                    {
                        let hem_cap = (flute_len * 0.85).min(tdia * 2.5);
                        ap_max = ap_max.max(hem_cap);
                    } else if is_low_ae_hem {
                        let hem_cap = (flute_len * 0.92).min(tdia * 2.2);
                        ap_max = ap_max.max(hem_cap);
                    } else if matches!(kind.as_str(), "profile_outside" | "profile_inside" | "pocket" | "slot" | "keyway")
                        && ae_mm > tdia * 0.18
                    {
                        let is_full_slot = ae_mm >= tdia * 0.85;
                        let rough_cap = if is_full_slot {
                            if env.work_hardening {
                                (tdia * 0.30).max(0.8)
                            } else if mech.name.contains("Steel") || mech.name.contains("Iron") {
                                (tdia * 0.55).max(1.5)
                            } else {
                                (tdia * 0.90).max(2.0)
                            }
                        } else if env.work_hardening {
                            (tdia * 0.45).max(1.5)
                        } else if mech.name.contains("Steel") || mech.name.contains("Iron") {
                            (tdia * 0.75).max(2.0)
                        } else {
                            (tdia * 1.10).max(2.5)
                        };
                        ap_max = ap_max.min(rough_cap);
                    }

                    if stickout_ld > 3.0 {
                        let derate = (3.0 / stickout_ld).clamp(0.45, 1.0);
                        if kind == "face_mill" && is_solid_em {
                            ap_min = (ap_min * derate).min(ap_min).max(0.10);
                        } else {
                            ap_min = (ap_min * derate).max((tdia * 0.08).max(0.25));
                        }
                        ap_max = (ap_max * derate).max(ap_min + 0.15);
                    }

                    // Respect physical tool limits (`flute_len`, `max_doc`) and validator guards
                    if is_hem_face_mill_ap
                        || (is_pocket_low_ae_hem && is_open_pocket)
                        || is_hem_profile_outside_ap
                        || is_light_outside_finish_skim
                    {
                        ap_max = ap_max.min((flute_len * 0.85).max(ap_min));
                    } else if kind != "face_mill" {
                        ap_max = ap_max.min((flute_len * 0.92).max(ap_min));
                    }
                    if let Some(max_doc) = q_val(tool_map.get("max_doc"), &[Dimension::Length]) {
                        ap_max = ap_max.min(max_doc);
                        ap_min = ap_min.min(ap_max);
                    }
                    if env.work_hardening && ae_mm > tdia * 0.22 {
                        ap_max = ap_max.min((tdia * 0.45).max(ap_min));
                    }
                    if env.work_hardening
                        && is_solid_em
                        && tdia <= 8.0 + 1e-6
                        && kind == "profile_inside"
                        && prior_inside_ae.is_none_or(|ae| ae > tdia * 0.15)
                    {
                        let small_em_cap = (tdia * 0.65).max(ap_min);
                        ap_max = ap_max.min(small_em_cap);
                        ap_min = ap_min.min(ap_max);
                    }
                    if env.work_hardening
                        && matches!(kind.as_str(), "pocket" | "slot")
                        && ae_mm >= tdia * 0.85
                        && stickout_ld >= 3.5
                    {
                        ap_max = ap_max.min(tdia * 0.14);
                        ap_min = ap_min.min(ap_max);
                    }

                    // Choose physics-appropriate target stepdown
                    let mut ap = if is_hem_face_mill_ap {
                        if let Some(span) = cut_span_z {
                            if span <= ap_max {
                                span
                            } else {
                                let n = (span / ap_max).ceil().max(1.0);
                                (span / n).clamp(ap_min, ap_max)
                            }
                        } else {
                            ap_max.min(tdia * 1.5)
                        }
                    } else if kind == "face_mill" || (kind == "pocket" && is_indexable_fm) {
                        if let Some(span) = cut_span_z {
                            if span <= ap_max {
                                span
                            } else {
                                let n = (span / lerp(ap_min, ap_max, 0.55)).ceil().max(1.0);
                                (span / n).clamp(ap_min, ap_max)
                            }
                        } else {
                            lerp(ap_min, ap_max, 0.50)
                        }
                    } else if prior_inside_ae.is_some_and(|ae| ae <= tdia * 0.15)
                        || is_light_outside_finish_skim
                    {
                        // Post-pocket / light wall finish skim: full-flute pass up to ap_max!
                        if let Some(span) = cut_span_z {
                            if span <= ap_max {
                                span
                            } else {
                                let n = (span / ap_max).ceil().max(1.0);
                                (span / n).clamp(ap_min, ap_max)
                            }
                        } else {
                            ap_max
                        }
                    } else if is_hem_profile_outside_ap {
                        // Deep-flute HEM outside-in peeling evacuates chips directly into open air,
                        // supporting full-flute deep passes (1.8xD flood, 2.0xD TSC) coupled to
                        // <= 22 um distributed-flute deflection.
                        let hem_target = if is_tsc { tdia * 2.0 } else { tdia * 1.8 };
                        let base = hem_target.clamp(ap_min, ap_max);
                        if let Some(span) = cut_span_z {
                            if span <= ap_max && span <= base * 1.25 {
                                span
                            } else {
                                let n = (span / (base * 1.10)).ceil().max(1.0);
                                let eq = span / n;
                                if eq >= ap_min && eq <= ap_max {
                                    eq
                                } else {
                                    base
                                }
                            }
                        } else {
                            base
                        }
                    } else if is_pocket_low_ae_hem {
                        // Open/exposed HEM pockets evacuate chips straight off the open edge,
                        // supporting deep-flute passes (1.8xD flood, 2.0xD TSC); closed/blind
                        // pockets stay conservative (1.0xD flood, 1.5xD TSC) for chip flushing.
                        let hem_target = if is_open_pocket {
                            if is_tsc { tdia * 2.0 } else { tdia * 1.8 }
                        } else if is_tsc {
                            tdia * 1.5
                        } else {
                            tdia * 1.0
                        };
                        let base = hem_target.clamp(ap_min, ap_max);
                        if let Some(span) = cut_span_z {
                            if span <= ap_max && span <= base * 1.25 {
                                span
                            } else {
                                let n = (span / (base * 1.10)).ceil().max(1.0);
                                let eq = span / n;
                                if eq >= ap_min && eq <= ap_max {
                                    eq
                                } else {
                                    base
                                }
                            }
                        } else {
                            base
                        }
                    } else if is_helical_bore {
                        // Helical bore axial pitch per 360-deg turn: keep ramp angle safe while staying in window.
                        let bore_d = q_val(
                            op.fields.get("dia"),
                            &[Dimension::Length, Dimension::Diameter],
                        )
                        .unwrap_or(tdia * 1.5);
                        let orbit_r = ((bore_d - tdia) * 0.5).max(0.25);
                        let has_pilot = q_val(
                            op.fields.get("pilot_dia"),
                            &[Dimension::Length, Dimension::Diameter],
                        )
                        .is_some_and(|pd| pd >= bore_d * 0.40);
                        let max_ramp_deg = if has_pilot { 5.0_f64 } else { 3.0_f64 };
                        let ramp_pitch_cap =
                            (2.0 * PI * orbit_r * max_ramp_deg.to_radians().tan()).max(ap_min);
                        let cap = ap_max.min(ramp_pitch_cap).min((tdia * 0.35).max(ap_min));
                        lerp(ap_min.min(cap), cap, 0.65)
                    } else {
                        // General pocket / profile / slot
                        let mut base = lerp(ap_min, ap_max, 0.50);
                        // For `profile_outside` without `leave_wall`, still keep stepdown gentle
                        // when raw stock overhang is significant.
                        if kind == "profile_outside" && env.work_hardening {
                            base = base.min((tdia * 0.42).max(ap_min));
                        }
                        if let Some(span) = cut_span_z {
                            if span <= ap_max && span <= base * 1.15 {
                                span
                            } else {
                                let n = (span / base).ceil().max(1.0);
                                let eq = span / n;
                                if eq >= ap_min && eq <= ap_max {
                                    eq
                                } else {
                                    base
                                }
                            }
                        } else {
                            base
                        }
                    };

                    // Couple `ap` (and auto `feed` if needed) against spindle power <= 65%
                    // and Euler-Bernoulli endmill deflection <= 22 um (strictly green <= 25 um).
                    let pocket_rct_active = is_pocket_low_ae_hem
                        && op
                            .fields
                            .get("chip_thinning")
                            .and_then(EvalVal::as_bool)
                            .unwrap_or(
                                pocket_strategy.is_explicit_adaptive()
                                    || (pocket_strategy
                                        == crate::adaptive_mill::PocketStrategy::Auto
                                        && env.work_hardening
                                        && ae_mm <= tdia * 0.20 + 1e-6),
                            );
                    let profile_outside_rct_active = is_hem_profile_outside_ap
                        && op
                            .fields
                            .get("chip_thinning")
                            .and_then(EvalVal::as_bool)
                            .unwrap_or(true);
                    let phys_rct =
                        if is_hem_face_mill_ap || pocket_rct_active || profile_outside_rct_active {
                            crate::adaptive_mill::compute_rct_factor(ae_mm, tdia)
                        } else {
                            1.0
                        };
                    let eff_vf_for_phys = chosen_vf_mm_min * phys_rct;
                    let (avail_kw_at_rpm, avail_tq_at_rpm) = avail_spindle_at_rpm(actual_rpm);
                    let power_limit_kw = avail_kw_at_rpm * 0.65;
                    let req_kw = turning_geom::estimate_milling_power_kw(
                        mech.specific_cutting_force_n_mm2,
                        ap,
                        ae_mm,
                        eff_vf_for_phys,
                        0.80,
                    );
                    if req_kw > power_limit_kw && req_kw > 0.01 {
                        ap = (ap * (power_limit_kw / req_kw)).clamp(ap_min, ap_max);
                    }

                    let tool_reach_ld_ap = if is_solid_em {
                        let fl_est = q_val(tool_map.get("flute_len"), &[Dimension::Length])
                            .unwrap_or(tdia * 2.0);
                        let r_est = q_val(tool_map.get("reach"), &[Dimension::Length])
                            .unwrap_or(fl_est * 1.2);
                        r_est / tdia.max(0.5)
                    } else {
                        0.0
                    };
                    if is_solid_em && tool_reach_ld_ap > 5.0 {
                        let ld_ap_scale = (5.0 / tool_reach_ld_ap).powf(1.5).clamp(0.20, 1.0);
                        ap = (ap * ld_ap_scale).max(0.15);
                    }
                    let ap_defl_floor = if is_solid_em && tool_reach_ld_ap > 5.0 {
                        0.15
                    } else {
                        ap_min
                    };
                    let mut defl_um = estimate_endmill_deflection_um(
                        &kind,
                        is_hem_face_mill_ap,
                        tool_map,
                        tdia,
                        is_hss,
                        mech.specific_cutting_force_n_mm2,
                        ap,
                        ae_mm,
                        eff_vf_for_phys,
                        actual_vc,
                    );
                    if defl_um > 22.0 {
                        // Refine `ap` iteratively because distributed-flute `L_eff = stickout - 0.5*ap`
                        // increases slightly as `ap` shrinks.
                        for _ in 0..4 {
                            if defl_um <= 22.0 || ap <= ap_defl_floor + 1e-6 {
                                break;
                            }
                            let scale = (20.0 / defl_um).min(0.92);
                            ap = (ap * scale).clamp(ap_defl_floor, ap_max);
                            defl_um = estimate_endmill_deflection_um(
                                &kind,
                                is_hem_face_mill_ap,
                                tool_map,
                                tdia,
                                is_hss,
                                mech.specific_cutting_force_n_mm2,
                                ap,
                                ae_mm,
                                eff_vf_for_phys,
                                actual_vc,
                            );
                        }
                        if feed_auto && defl_um > 22.0 {
                            let fscale = 20.0 / defl_um;
                            chosen_fz = (chosen_fz * fscale).clamp(fz_min, fz_max);
                            chosen_vf_mm_min =
                                round_feed_min(chosen_fz * actual_rpm * flutes);
                        }
                    }

                    // Snap to clean equal Z passes if possible without violating caps.
                    // Round UP to 0.01mm so `n * ap_out >= span` and the Z-level loop
                    // never spawns a phantom 10-80um final floor-sliver pass.
                    let mut ap_out = round2(ap.max(0.1));
                    if let Some(span) = cut_span_z {
                        if span > ap + 1e-4 {
                            let mut n = ((span / ap) - 1e-9).ceil().max(1.0);
                            let mut eq_up = ceil2(span / n);
                            if eq_up > ap_max + 1e-9 {
                                n += 1.0;
                                eq_up = ceil2(span / n);
                            }
                            if eq_up >= ap_min && eq_up <= ap_max + 1e-9 {
                                let eq_defl = estimate_endmill_deflection_um(
                                    &kind,
                                    is_hem_face_mill_ap,
                                    tool_map,
                                    tdia,
                                    is_hss,
                                    mech.specific_cutting_force_n_mm2,
                                    eq_up,
                                    ae_mm,
                                    chosen_vf_mm_min * phys_rct,
                                    actual_vc,
                                );
                                if eq_defl > 22.5 {
                                    let next_eq = ceil2(span / (n + 1.0));
                                    if next_eq >= ap_min && next_eq <= ap_max + 1e-9 {
                                        eq_up = next_eq;
                                    }
                                }
                                ap_out = eq_up.max(0.1);
                            }
                        } else if span <= ap_max + 1e-9 && span >= ap_min * 0.97 {
                            let span_up = ceil2(span);
                            ap_out = if span_up <= ap_max + 1e-9 {
                                span_up.max(0.1)
                            } else {
                                round2(span.max(0.1))
                            };
                        }
                    }

                    // First-principles closed-loop mechanics check & solver (`crate::cutting_physics`):
                    // - Direct solver for full-slot / narrow-pocket / slotting cuts (`ae_mm >= 0.85 * tdia`)
                    // - Hard ceiling guard on solid-endmill `step_down` & `feed` (including work-hardening
                    //   low-ae HEM so stainless tools never sit at 95–100% of allowable flute-root stress).
                    let mut physics_feed_ceiling: Option<(f64, f64)> = None;
                    if is_solid_em
                        && (!is_low_ae_hem || (env.work_hardening && kind == "pocket" && !is_open_pocket))
                        && !matches!(kind.as_str(), "chamfer" | "edge_break" | "engrave" | "thread_mill")
                    {
                        const ER_COLLET_TIR_MM: f64 = 0.012;
                        const MAX_STEPPED_DEFL_UM: f64 = 60.0;
                        let mat_phys = crate::cutting_physics::MaterialPhysics::lookup(
                            &material,
                            prog_snapshot.hardness_hb,
                        );
                        let eff_flute_len = if is_low_ae_hem && ae_mm <= tdia * 0.25 + 1e-6 {
                            flute_len.min(ap_out.max(tdia * 1.6))
                        } else {
                            flute_len
                        };
                        let tool_spec = build_tool_mechanics_spec(tool_map, tdia, flutes, eff_flute_len);
                        let cut_dir = setup_snapshot
                            .and_then(|s| s.safety.get("cut_direction"))
                            .and_then(EvalVal::as_str)
                            .unwrap_or("climb");
                        let total_z = cut_span_z.unwrap_or(ap_out).max(0.1);
                        let is_slotting_cut = ae_mm >= tdia * 0.85 - 1e-6;
                        let worst_eng = if is_slotting_cut {
                            crate::cutting_physics::EngagementState::full_slot(tdia, total_z)
                        } else if cut_dir == "conventional" {
                            crate::cutting_physics::EngagementState::from_ae_conv(tdia, ae_mm, total_z)
                        } else {
                            crate::cutting_physics::EngagementState::from_ae_climb(tdia, ae_mm, total_z)
                        };

                        let cand_eng = worst_eng.with_ap(ap_out);
                        let cand_rep = crate::cutting_physics::evaluate_milling_mechanics_at_feed(
                            &mat_phys,
                            &tool_spec,
                            &cand_eng,
                            actual_rpm,
                            chosen_vf_mm_min * phys_rct,
                            is_tsc,
                        );
                        let eff_defl_cap_um = if is_slotting_cut {
                            MAX_STEPPED_DEFL_UM
                        } else {
                            120.0 // tool cantilever bending is already bounded to <= 22 um above; 120 um includes BT40 holder+spindle compliance
                        };
                        let stress_cap_mpa = if env.work_hardening {
                            if ap_out > tdia * 0.75 {
                                0.85 * cand_rep.allowable_stress_mpa
                            } else {
                                0.90 * cand_rep.allowable_stress_mpa
                            }
                        } else {
                            cand_rep.allowable_stress_mpa
                        };
                        let cand_exceeds_ceilings = cand_rep.von_mises_stress_mpa > stress_cap_mpa
                            || cand_rep.deflection_um > eff_defl_cap_um
                            || cand_rep.gullet_packing_ratio > 0.35
                            || cand_rep.peak_torque_nm > 0.65 * avail_tq_at_rpm
                            || cand_rep.cutting_power_kw > 0.65 * avail_kw_at_rpm
                            || (env.work_hardening && cand_rep.in_bue_zone);

                        if (is_slotting_cut && env.work_hardening) || cand_exceeds_ceilings {
                            let (_, mut vc_win_max) = process_health::mill_vc_window_for(
                                &material,
                                kind.as_str(),
                                Some(tool_map),
                                is_tsc,
                            );
                            if let Some(vc_cap) =
                                q_val(tool_map.get("vc_max"), &[Dimension::SurfaceSpeed])
                            {
                                vc_win_max = vc_win_max.min(vc_cap);
                            }
                            let solver_max_rpm = ((1000.0 * vc_win_max) / (PI * eff_dia))
                                .min(setup_max_rpm)
                                .max(300.0);
                            let solved = if !has_speed && env.work_hardening && (is_slotting_cut || cand_rep.in_bue_zone) {
                                crate::cutting_physics::solve_safe_milling_window_with_runout(
                                    &mat_phys,
                                    &tool_spec,
                                    &worst_eng,
                                    solver_max_rpm,
                                    avail_spindle_at_rpm,
                                    eff_defl_cap_um,
                                    ER_COLLET_TIR_MM,
                                    is_tsc,
                                )
                            } else {
                                crate::cutting_physics::solve_safe_milling_window_at_fixed_rpm(
                                    &mat_phys,
                                    &tool_spec,
                                    &worst_eng,
                                    actual_rpm,
                                    avail_kw_at_rpm,
                                    avail_tq_at_rpm,
                                    eff_defl_cap_um,
                                    ER_COLLET_TIR_MM,
                                    is_tsc,
                                )
                            };

                            if let Ok(win) = solved {
                                if !has_speed && (win.rpm - actual_rpm).abs() >= 5.0 {
                                    actual_rpm = win.rpm;
                                    op.fields.insert(
                                        "speed".into(),
                                        EvalVal::Qty(Quantity::new(actual_rpm, Dimension::SpindleSpeed)),
                                    );
                                    if let Some(sf) = fields_log.iter_mut().find(|f| f.field == "speed") {
                                        sf.value = format!("{actual_rpm:.0} rpm");
                                        sf.reason = format!(
                                            "closed-loop Vc={:.0} m/min above BUE floor for {substrate} in {}",
                                            win.vc_m_min, mech.name
                                        );
                                    }
                                    for tok in &mut tokens {
                                        if tok.starts_with('S') {
                                            *tok = format!("S{actual_rpm:.0}");
                                        }
                                    }
                                }

                                let mut solved_ap = if let Some(span) = cut_span_z {
                                    ceil2(span / (win.axial_passes as f64)).max(0.1)
                                } else {
                                    round2(win.safe_ap_mm.max(0.1))
                                };
                                if let Some(max_doc) = q_val(tool_map.get("max_doc"), &[Dimension::Length]) {
                                    if solved_ap > max_doc + 1e-6 {
                                        if let Some(span) = cut_span_z {
                                            let n_doc = (span / max_doc).ceil().max(1.0);
                                            solved_ap = ceil2(span / n_doc).min(max_doc).max(0.1);
                                        } else {
                                            solved_ap = round2(max_doc.max(0.1));
                                        }
                                    }
                                }

                                if !feed_auto {
                                    // User fixed `feed`: subdivide axial passes further if user feed still overloads `solved_ap`
                                    let mut n_pass = win.axial_passes.max(1);
                                    while n_pass < 200 {
                                        let test_ap = cut_span_z
                                            .map(|s| ceil2(s / (n_pass as f64)))
                                            .unwrap_or(solved_ap);
                                        let rep_u = crate::cutting_physics::evaluate_milling_mechanics_at_feed(
                                            &mat_phys,
                                            &tool_spec,
                                            &worst_eng.with_ap(test_ap),
                                            actual_rpm,
                                            chosen_vf_mm_min * phys_rct,
                                            is_tsc,
                                        );
                                        let (akw, atq) = avail_spindle_at_rpm(actual_rpm);
                                        if rep_u.von_mises_stress_mpa <= stress_cap_mpa
                                            && rep_u.deflection_um <= eff_defl_cap_um
                                            && rep_u.gullet_packing_ratio <= 0.35
                                            && rep_u.peak_torque_nm <= 0.65 * atq
                                            && rep_u.cutting_power_kw <= 0.65 * akw
                                        {
                                            solved_ap = test_ap.max(0.1);
                                            break;
                                        }
                                        n_pass += 1;
                                        if cut_span_z.is_none() {
                                            solved_ap = round2((solved_ap * 0.85).max(0.1));
                                        }
                                    }
                                } else {
                                    let rct_div = phys_rct.max(1.0);
                                    let vf_min_phys = (win.fz_min_mm * actual_rpm * flutes) / rct_div;
                                    let vf_max_phys = (win.fz_max_mm * actual_rpm * flutes) / rct_div;
                                    let vf_safe_nom = win.safe_feed_mm_min / rct_div;
                                    let vf_cap_5 = ((vf_max_phys / 5.0).floor() * 5.0).max(vf_min_phys.ceil());
                                    chosen_vf_mm_min = round_feed_min(vf_safe_nom).min(vf_cap_5).max(vf_min_phys.ceil());
                                    physics_feed_ceiling = Some((vf_min_phys.ceil(), vf_cap_5));
                                    if env.work_hardening {
                                        let mut n_pass = cut_span_z
                                            .map(|s| (s / solved_ap.max(0.1)).ceil().max(1.0) as u32)
                                            .unwrap_or(win.axial_passes.max(1));
                                        while n_pass < 200 {
                                            let test_ap = cut_span_z
                                                .map(|s| ceil2(s / (n_pass as f64)))
                                                .unwrap_or(solved_ap);
                                            let rep_a = crate::cutting_physics::evaluate_milling_mechanics_at_feed(
                                                &mat_phys,
                                                &tool_spec,
                                                &worst_eng.with_ap(test_ap),
                                                actual_rpm,
                                                chosen_vf_mm_min * phys_rct,
                                                is_tsc,
                                            );
                                            if rep_a.von_mises_stress_mpa <= stress_cap_mpa {
                                                solved_ap = test_ap.max(0.1);
                                                break;
                                            }
                                            n_pass += 1;
                                            if cut_span_z.is_none() {
                                                solved_ap = round2((solved_ap * 0.85).max(0.1));
                                            }
                                        }
                                    }
                                }

                                // Never raise `ap_out` above `ap_max` (which would violate process_health's
                                // L/D-derated optimal DOC window); only subdivide downward when physics demands it.
                                if solved_ap < ap_out - 1e-6 || (is_slotting_cut && env.work_hardening && solved_ap <= ap_max + 1e-6) {
                                    ap_out = solved_ap.min(ap_max.max(0.1));
                                }
                            }
                        }
                    }

                    op.fields
                        .insert("step_down".into(), EvalVal::Qty(Quantity::mm(ap_out)));
                    let ap_reason = if prior_inside_ae.is_some_and(|ae| ae <= tdia * 0.15)
                        || is_light_outside_finish_skim
                    {
                        format!(
                            "full-flute finish skim ({:.0}%D) on light wall stock",
                            (ap_out / tdia) * 100.0
                        )
                    } else if is_hem_face_mill_ap {
                        format!(
                            "deep-flute HEM side-facing ap ({:.2}xD, {:.0}% of {}mm flute) in {}",
                            ap_out / tdia,
                            (ap_out / flute_len.max(1.0)) * 100.0,
                            fmt_trim(flute_len),
                            mech.name
                        )
                    } else if is_hem_profile_outside_ap {
                        format!(
                            "deep-flute HEM outside-peel ap ({:.2}xD, {:.0}% of {}mm flute) in {}",
                            ap_out / tdia,
                            (ap_out / flute_len.max(1.0)) * 100.0,
                            fmt_trim(flute_len),
                            mech.name
                        )
                    } else if is_pocket_low_ae_hem && is_open_pocket {
                        format!(
                            "open-pocket deep-flute HEM ap ({:.2}xD, {:.0}% of {}mm flute) in {}",
                            ap_out / tdia,
                            (ap_out / flute_len.max(1.0)) * 100.0,
                            fmt_trim(flute_len),
                            mech.name
                        )
                    } else if is_pocket_low_ae_hem {
                        format!(
                            "HEM coupled ap ({:.2}xD) at low radial engagement in {}",
                            ap_out / tdia,
                            mech.name
                        )
                    } else {
                        format!(
                            "physics-coupled ap ({:.2}xD, L/D={stickout_ld:.1}) in {}",
                            ap_out / tdia,
                            mech.name
                        )
                    };
                    fields_log.push(AutoDerivedField {
                        field: "step_down".into(),
                        value: format!("{}mm", fmt_trim(ap_out)),
                        reason: ap_reason,
                    });
                    tokens.push(format!("AP{}", fmt_trim(ap_out)));

                    // Finalize auto-derived milling feed (respecting closed-loop cutting_physics ceilings)
                    if feed_auto && !is_hole_op && !is_pitch_locked {
                        let mut vf_lo = round_feed_min(fz_min * actual_rpm * flutes);
                        let mut vf_hi = round_feed_min(fz_max * actual_rpm * flutes).max(vf_lo);
                        if let Some((p_lo, p_hi)) = physics_feed_ceiling {
                            vf_lo = vf_lo.max(p_lo);
                            vf_hi = vf_hi.min(p_hi).max(vf_lo);
                        }
                        chosen_vf_mm_min = chosen_vf_mm_min.clamp(vf_lo, vf_hi);
                        if env.work_hardening {
                            let bounds = turning_geom::milling_chip_load_bounds(
                                &material, &kind, tool_type, tdia,
                            );
                            let min_vf_rub =
                                (bounds.diag_rubbing_min * 1.05) * actual_rpm * flutes;
                            if chosen_vf_mm_min < min_vf_rub {
                                chosen_vf_mm_min = ((min_vf_rub / 5.0).ceil() * 5.0).min(vf_hi);
                            }
                        }
                        op.fields.insert(
                            "feed".into(),
                            EvalVal::Qty(Quantity::new(chosen_vf_mm_min, Dimension::FeedPerMin)),
                        );
                        let eff_fz = chosen_vf_mm_min / (actual_rpm * flutes).max(1.0);
                        fields_log.push(AutoDerivedField {
                            field: "feed".into(),
                            value: format!("{chosen_vf_mm_min:.0} mm/min"),
                            reason: format!(
                                "balanced fz={eff_fz:.3} mm/tooth (opt {fz_min:.3}-{fz_max:.3}) x {flutes:.0}FL @ {actual_rpm:.0} rpm"
                            ),
                        });
                        tokens.push(format!("F{chosen_vf_mm_min:.0}"));
                    }
                } else if feed_auto && !is_hole_op && !is_pitch_locked {
                    let mut vf_lo = round_feed_min(fz_min * actual_rpm * flutes);
                    let mut vf_hi = round_feed_min(fz_max * actual_rpm * flutes).max(vf_lo);
                    let hem_ae_thresh_else =
                        tdia * if explicit_adaptive { 0.25 } else { 0.20 } + 1e-6;
                    let is_low_ae_hem_else =
                        troch_peel_ae.is_some_and(|ae| ae <= hem_ae_thresh_else)
                            || (is_hem_face_mill && ae_mm <= tdia * 0.25 + 1e-6)
                            || (is_hem_profile_outside && ae_mm <= tdia * 0.25 + 1e-6)
                            || (kind == "profile_outside"
                                && is_solid_em
                                && prof_strategy
                                    != crate::adaptive_mill::ProfileStrategy::Conventional
                                && profile_outside_overhang > 1e-4
                                && profile_outside_overhang <= tdia * 0.15 + 1e-6
                                && ae_mm <= tdia * 0.15 + 1e-6)
                            || prior_inside_ae.is_some_and(|ae| ae <= tdia * 0.15);
                    if is_solid_em
                        && !is_low_ae_hem_else
                        && !matches!(kind.as_str(), "chamfer" | "edge_break" | "engrave" | "thread_mill")
                    {
                        if let Some(exp_ap) = q_val(op.fields.get("step_down"), &[Dimension::Length])
                            .or(cut_span_z)
                            .filter(|&a| a > 0.05)
                        {
                            let mat_phys = crate::cutting_physics::MaterialPhysics::lookup(
                                &material,
                                prog_snapshot.hardness_hb,
                            );
                            let flute_len = q_val(tool_map.get("flute_len"), &[Dimension::Length])
                                .unwrap_or(tdia * 2.0);
                            let tool_spec = build_tool_mechanics_spec(tool_map, tdia, flutes, flute_len);
                            let cut_dir = setup_snapshot
                                .and_then(|s| s.safety.get("cut_direction"))
                                .and_then(EvalVal::as_str)
                                .unwrap_or("climb");
                            let eng = if ae_mm >= tdia * 0.85 - 1e-6 {
                                crate::cutting_physics::EngagementState::full_slot(tdia, exp_ap)
                            } else if cut_dir == "conventional" {
                                crate::cutting_physics::EngagementState::from_ae_conv(tdia, ae_mm, exp_ap)
                            } else {
                                crate::cutting_physics::EngagementState::from_ae_climb(tdia, ae_mm, exp_ap)
                            };
                            let (akw, atq) = avail_spindle_at_rpm(actual_rpm);
                            let rep = crate::cutting_physics::evaluate_milling_mechanics_at_feed(
                                &mat_phys,
                                &tool_spec,
                                &eng,
                                actual_rpm,
                                chosen_vf_mm_min,
                                is_tsc,
                            );
                            if rep.von_mises_stress_mpa > rep.allowable_stress_mpa
                                || rep.deflection_um > 60.0
                                || rep.gullet_packing_ratio > 0.35
                                || rep.peak_torque_nm > 0.65 * atq
                                || rep.cutting_power_kw > 0.65 * akw
                            {
                                let h_min = mat_phys.min_chip_thickness_mm(tool_spec.edge_hone_mm);
                                let fz_wh_min = h_min / eng.kappa_h_mean.max(0.05);
                                let lo_vf = (fz_wh_min * actual_rpm * flutes).ceil();
                                let mut lo = lo_vf;
                                let mut hi = chosen_vf_mm_min.max(lo);
                                for _ in 0..20 {
                                    let mid = 0.5 * (lo + hi);
                                    let rm = crate::cutting_physics::evaluate_milling_mechanics_at_feed(
                                        &mat_phys, &tool_spec, &eng, actual_rpm, mid, is_tsc,
                                    );
                                    if rm.von_mises_stress_mpa <= rm.allowable_stress_mpa
                                        && rm.deflection_um <= 60.0
                                        && rm.gullet_packing_ratio <= 0.35
                                        && rm.peak_torque_nm <= 0.65 * atq
                                        && rm.cutting_power_kw <= 0.65 * akw
                                    {
                                        lo = mid;
                                    } else {
                                        hi = mid;
                                    }
                                }
                                let cap_5 = ((lo / 5.0).floor() * 5.0).max(lo_vf);
                                vf_lo = vf_lo.max(lo_vf);
                                vf_hi = vf_hi.min(cap_5).max(vf_lo);
                            }
                        }
                    }
                    chosen_vf_mm_min = chosen_vf_mm_min.clamp(vf_lo, vf_hi);
                    if env.work_hardening {
                        let bounds = turning_geom::milling_chip_load_bounds(
                            &material, &kind, tool_type, tdia,
                        );
                        let min_vf_rub =
                            (bounds.diag_rubbing_min * 1.05) * actual_rpm * flutes;
                        if chosen_vf_mm_min < min_vf_rub {
                            chosen_vf_mm_min = ((min_vf_rub / 5.0).ceil() * 5.0).min(vf_hi);
                        }
                    }
                    op.fields.insert(
                        "feed".into(),
                        EvalVal::Qty(Quantity::new(chosen_vf_mm_min, Dimension::FeedPerMin)),
                    );
                    let eff_fz = chosen_vf_mm_min / (actual_rpm * flutes).max(1.0);
                    fields_log.push(AutoDerivedField {
                        field: "feed".into(),
                        value: format!("{chosen_vf_mm_min:.0} mm/min"),
                        reason: format!(
                            "balanced fz={eff_fz:.3} mm/tooth (opt {fz_min:.3}-{fz_max:.3}) x {flutes:.0}FL @ {actual_rpm:.0} rpm"
                        ),
                    });
                    tokens.push(format!("F{chosen_vf_mm_min:.0}"));
                }

                // -----------------------------------------------------------------
                // 7. Entry strategy on closed `pocket` / `rest_pocket`
                //    (open pockets enter horizontally from open air outside stock!)
                // -----------------------------------------------------------------
                if wants_auto_secondary
                    && !op.fields.contains_key("entry")
                    && matches!(kind.as_str(), "pocket" | "rest_pocket")
                    && !is_open_pocket
                {
                    let leave_w =
                        q_val(op.fields.get("leave_wall"), &[Dimension::Length]).unwrap_or(0.0);
                    let min_span = contour_name
                        .as_deref()
                        .and_then(|cn| contours.get(cn))
                        .and_then(contour_min_span_mm)
                        .unwrap_or(tdia * 2.5);
                    let radial_room = (min_span * 0.5) - (tdia * 0.5 + leave_w);
                    let ramp_deg = if env.work_hardening
                        || mech.name.contains("Steel")
                        || mech.name.contains("Iron")
                    {
                        2.0
                    } else {
                        3.0
                    };
                    let max_safe_helix_dia = (radial_room * 2.0 * 0.72).max(0.0);
                    let helix_dia = round2((tdia * 0.65).min(max_safe_helix_dia));
                    if helix_dia >= 0.4 {
                        let mut kwargs = HashMap::new();
                        kwargs.insert("dia".into(), EvalVal::Qty(Quantity::mm(helix_dia)));
                        kwargs.insert("ramp".into(), EvalVal::Qty(Quantity::deg(ramp_deg)));
                        op.fields.insert(
                            "entry".into(),
                            EvalVal::Call {
                                name: "helix".into(),
                                args: Vec::new(),
                                kwargs,
                            },
                        );
                        fields_log.push(AutoDerivedField {
                            field: "entry".into(),
                            value: format!("helix(dia: {}mm, ramp: {ramp_deg:.0}deg)", fmt_trim(helix_dia)),
                            reason: "safe helical ramp sized to pocket clearance".into(),
                        });
                        tokens.push(format!("HELIX{}", fmt_trim(helix_dia)));
                    } else {
                        let mut kwargs = HashMap::new();
                        kwargs.insert("angle".into(), EvalVal::Qty(Quantity::deg(ramp_deg)));
                        op.fields.insert(
                            "entry".into(),
                            EvalVal::Call {
                                name: "ramp".into(),
                                args: Vec::new(),
                                kwargs,
                            },
                        );
                        fields_log.push(AutoDerivedField {
                            field: "entry".into(),
                            value: format!("ramp(angle: {ramp_deg:.0}deg)"),
                            reason: "safe linear ramp for narrow pocket clearance".into(),
                        });
                        tokens.push(format!("RAMP{ramp_deg:.0}D"));
                    }
                }

                // Record auto-injected open-air entry pilot drill on narrow closed `slot` (#84)
                if kind == "slot" {
                    if let Some(ptool) = op.fields.get("_entry_pilot_tool").and_then(EvalVal::as_str) {
                        let pdia = q_val(
                            op.fields.get("_entry_pilot_dia"),
                            &[Dimension::Length, Dimension::Diameter],
                        )
                        .unwrap_or(0.0);
                        let pguard = op
                            .fields
                            .get("_entry_pilot_guard")
                            .and_then(EvalVal::as_str)
                            .unwrap_or("wall-cleared open-air entry pilot");
                        let xy_str = match op.fields.get("_entry_pilot_xy") {
                            Some(EvalVal::Tuple(v)) if v.len() >= 2 => {
                                let x = v[0].as_qty().map(|q| q.value).unwrap_or(0.0);
                                let y = v[1].as_qty().map(|q| q.value).unwrap_or(0.0);
                                format!("({x:.1}mm, {y:.1}mm)")
                            }
                            _ => "slot entry".into(),
                        };
                        fields_log.push(AutoDerivedField {
                            field: "entry".into(),
                            value: format!("pilot_drill({ptool} Ø{pdia:.1}mm at {xy_str})"),
                            reason: format!(
                                "auto open-air entry pilot for narrow closed slot ({pguard})"
                            ),
                        });
                        tokens.push(format!("PILOT_D{}", fmt_trim(pdia)));
                    }
                }

                // -----------------------------------------------------------------
                // 8. Tangent arc `lead_in` on `profile_inside` / `profile_outside`
                // -----------------------------------------------------------------
                if wants_auto_secondary
                    && !op.fields.contains_key("lead_in")
                    && matches!(kind.as_str(), "profile_inside" | "profile_outside")
                {
                    let comp_mode = validator::resolve_mill_comp_mode(op, tool_map);
                    if matches!(comp_mode, MillCompMode::Wear | MillCompMode::Cam) {
                        let arc_rad_opt = if kind == "profile_outside" {
                            Some(round2((tdia * 0.25).clamp(1.0, 6.0)))
                        } else {
                            let leave_w =
                                q_val(op.fields.get("leave_wall"), &[Dimension::Length])
                                    .unwrap_or(0.0);
                            let min_span = contour_name
                                .as_deref()
                                .and_then(|cn| contours.get(cn))
                                .and_then(contour_min_span_mm);
                            min_span.and_then(|span| {
                                let radial_room = (span * 0.5) - (tdia * 0.5 + leave_w);
                                let safe_r =
                                    round2((radial_room * 0.50).min(tdia * 0.25));
                                if safe_r >= 0.20 {
                                    Some(safe_r)
                                } else {
                                    None
                                }
                            })
                        };
                        if let Some(rad) = arc_rad_opt {
                            let mut kwargs = HashMap::new();
                            kwargs.insert("rad".into(), EvalVal::Qty(Quantity::mm(rad)));
                            op.fields.insert(
                                "lead_in".into(),
                                EvalVal::Call {
                                    name: "arc".into(),
                                    args: Vec::new(),
                                    kwargs,
                                },
                            );
                            fields_log.push(AutoDerivedField {
                                field: "lead_in".into(),
                                value: format!("arc(rad: {}mm)", fmt_trim(rad)),
                                reason: "safe tangent arc lead-in sized to contour clearance"
                                    .into(),
                            });
                            tokens.push(format!("LEAD_R{}", fmt_trim(rad)));
                        }
                    }
                }

                // -----------------------------------------------------------------
                // 9. Extensible `thread_mill` defaults (`passes`, `spring_pass`)
                // -----------------------------------------------------------------
                if kind == "thread_mill" && wants_auto_secondary {
                    let pitch = op
                        .fields
                        .get("spec")
                        .or_else(|| tool_map.get("spec"))
                        .and_then(EvalVal::as_str)
                        .and_then(|s| {
                            crate::thread_mill::parse_thread_mill_spec(s)
                                .map(|sp| sp.pitch_mm)
                                .or_else(|| parse_iso_metric_pitch(s))
                        })
                        .unwrap_or(1.25);
                    if !op.fields.contains_key("passes") {
                        let base_passes: f64 = if env.work_hardening || mech.name.contains("Alloy") {
                            3.0
                        } else if mech.name.contains("Steel") || mech.name.contains("Iron") {
                            2.0
                        } else {
                            1.0
                        };
                        let passes = if pitch >= 1.75 {
                            base_passes + 1.0
                        } else {
                            base_passes
                        };
                        op.fields
                            .insert("passes".into(), EvalVal::Qty(Quantity::count(passes)));
                        fields_log.push(AutoDerivedField {
                            field: "passes".into(),
                            value: format!("{passes:.0}"),
                            reason: format!(
                                "radial thread-mill passes for {} (pitch {pitch:.2}mm)",
                                mech.name
                            ),
                        });
                        tokens.push(format!("P{passes:.0}"));
                    }
                    if !op.fields.contains_key("spring_pass") {
                        let spring = env.work_hardening || mech.name.contains("Steel");
                        op.fields.insert("spring_pass".into(), EvalVal::Bool(spring));
                        fields_log.push(AutoDerivedField {
                            field: "spring_pass".into(),
                            value: spring.to_string(),
                            reason: format!("deflection relief spring pass for {}", mech.name),
                        });
                        if spring {
                            tokens.push("SPRING".into());
                        }
                    }
                }

                // -----------------------------------------------------------------
                // 10. Update setup tracking state (live top Z + prior roughing pockets)
                // -----------------------------------------------------------------
                if kind == "face_mill" {
                    if let Some(tz) = q_val(op.fields.get("to_z"), &[Dimension::Length]) {
                        live_top_z.insert(wp_key.clone(), tz);
                    }
                } else if matches!(kind.as_str(), "pocket" | "rest_pocket") {
                    if let Some(cn) = contour_name {
                        let zt = q_val(op.fields.get("z_top"), &[Dimension::Length])
                            .unwrap_or(cur_top_z);
                        let zb_opt = q_val(op.fields.get("z_bottom"), &[Dimension::Length])
                            .or_else(|| {
                                q_val(op.fields.get("depth"), &[Dimension::Length])
                                    .map(|d| zt - d.abs())
                            });
                        if let Some(zb) = zb_opt {
                            prior_pockets.insert(
                                (wp_key.clone(), cn),
                                PriorPocketState {
                                    tool_name: tool_name.clone(),
                                    z_top: zt,
                                    z_bottom: zb,
                                    leave_wall: q_val(
                                        op.fields.get("leave_wall"),
                                        &[Dimension::Length],
                                    ),
                                    leave_floor: q_val(
                                        op.fields.get("leave_floor"),
                                        &[Dimension::Length],
                                    ),
                                    islands: op.fields.get("islands").cloned(),
                                },
                            );
                        }
                    }
                } else if matches!(kind.as_str(), "spot_drill" | "center_drill") {
                    for &(px, py) in &hole_pts_for_op {
                        prior_spots.insert((
                            wp_key.clone(),
                            (px * 100.0).round() as i64,
                            (py * 100.0).round() as i64,
                        ));
                    }
                } else if matches!(kind.as_str(), "drill" | "cross_drill" | "axial_drill") {
                    for &(px, py) in &hole_pts_for_op {
                        let key = (
                            wp_key.clone(),
                            (px * 100.0).round() as i64,
                            (py * 100.0).round() as i64,
                        );
                        prior_drills
                            .entry(key)
                            .and_modify(|prev| {
                                if tdia > *prev {
                                    *prev = tdia;
                                }
                            })
                            .or_insert(tdia);
                    }
                }

                // -----------------------------------------------------------------
                // 11. Record transparency metadata if any parameter was auto-derived
                // -----------------------------------------------------------------
                if !fields_log.is_empty() {
                    let summary = if tokens.is_empty() {
                        format!(
                            "AUTO: {}",
                            fields_log
                                .iter()
                                .map(|f| format!("{}={}", f.field.to_uppercase(), f.value))
                                .collect::<Vec<_>>()
                                .join(" ")
                        )
                    } else {
                        format!("AUTO: {}", tokens.join(" "))
                    };
                    derived_ops.push(AutoDerivedOp {
                        setup_index: setup.index,
                        setup_title: setup.title.clone(),
                        step_index: step.index,
                        step_title: step.title.clone(),
                        op_index: op.op_index,
                        op_kind: kind,
                        tool_name,
                        source_line: op.span.line,
                        summary,
                        fields: fields_log,
                        max_rpm_cap: None,
                    });
                }
            }
        }
    }

    derived_ops
}

/// Resolve omitted turning & centerline holemaking parameters in-place across `prog` for
/// `lathe` and `mill_turn` flavors using physics-coupled operating windows, boring-bar L/D reach
/// derating, spindle power / cantilever beam deflection limits, and safe CSS `max_spindle` clamps.
///
/// Explicitly specified fields are **never** overwritten. Returns structured transparency records
/// for every operation that had at least one parameter auto-derived.
pub fn apply_turning_auto_params(
    prog: &mut ExpandedProgram,
    machine: Option<&MachineProfile>,
) -> Vec<AutoDerivedOp> {
    if !matches!(prog.flavor.as_str(), "lathe" | "mill_turn") {
        return Vec::new();
    }

    let mech = turning_geom::material_mechanics(&prog.material);
    let env = turning_geom::material_cutting_envelope(&prog.material);
    let machine_power_kw = q_val(prog.machine.get("spindle_power_kw"), &[Dimension::Count])
        .unwrap_or_else(|| {
            machine
                .map(|m| m.rated_spindle_power_kw())
                .unwrap_or(if prog.flavor == "mill_turn" { 15.0 } else { 11.0 })
        });
    let machine_max_rpm = machine
        .map(|m| m.kinematics.max_spindle_rpm as f64)
        .filter(|&r| r > 100.0)
        .unwrap_or_else(|| if prog.flavor == "mill_turn" { 4000.0 } else { 3500.0 });

    let stock_spec = turning_geom::resolve_turning_stock(&prog.stock, 40.0);
    let stock_dia = stock_spec.envelope_dia_mm.max(5.0);
    let stock_stiffness_dia = stock_spec.stiffness_eq_dia_mm.max(5.0);
    let is_hex_bar = stock_spec.is_hex_bar;

    let flavor = prog.flavor.clone();
    let material = prog.material.clone();
    let tools = prog.tools.clone();
    let profiles = prog.profiles.clone();
    let params = prog.params.clone();
    let stock = prog.stock.clone();

    let mut derived_ops: Vec<AutoDerivedOp> = Vec::new();

    for setup in &mut prog.setups {
        let jaw_face_z = q_val(setup.workholding.get("jaw_face_z"), &[Dimension::Length])
            .unwrap_or_else(|| {
                -q_val(stock.get("stick_out"), &[Dimension::Length])
                    .or_else(|| q_val(stock.get("length"), &[Dimension::Length]))
                    .unwrap_or(80.0)
            });
        let stick_out = q_val(stock.get("stick_out"), &[Dimension::Length])
            .or_else(|| q_val(stock.get("length"), &[Dimension::Length]))
            .unwrap_or_else(|| jaw_face_z.abs().max(40.0));
        let steady_rest = setup
            .workholding
            .get("steady_rest")
            .and_then(EvalVal::as_bool)
            .unwrap_or(false);
        let setup_uses_tailstock = steady_rest
            || setup
                .workholding
                .get("tailstock_active")
                .and_then(EvalVal::as_bool)
                .unwrap_or(false)
            || setup.steps.iter().any(|st| {
                st.ops.iter().any(|op| {
                    op.kind == "tailstock"
                        && matches!(
                            op.fields.get("action").and_then(EvalVal::as_str),
                            Some("engage" | "advance" | "in")
                        )
                })
            });

        let bore_finish_profiles: std::collections::HashSet<String> = setup
            .steps
            .iter()
            .flat_map(|st| st.ops.iter())
            .filter(|op| op.kind == "bore_finish")
            .filter_map(|op| op.fields.get("profile").and_then(EvalVal::as_str))
            .map(str::to_string)
            .collect();

        let has_explicit_max_spindle = setup.safety.contains_key("max_spindle");
        let auto_setup_max_rpm = safe_css_max_rpm(
            stock_dia,
            stick_out,
            is_hex_bar,
            setup_uses_tailstock,
            machine_max_rpm,
            false,
        );
        let effective_setup_max_rpm =
            q_val(setup.safety.get("max_spindle"), &[Dimension::SpindleSpeed])
                .unwrap_or(auto_setup_max_rpm)
                .min(machine_max_rpm);

        let mut tailstock_active = setup
            .workholding
            .get("tailstock_active")
            .and_then(EvalVal::as_bool)
            .unwrap_or(false);
        let mut tailstock_z =
            q_val(setup.workholding.get("tailstock_center_z"), &[Dimension::Length]);
        let mut live_front_z = q_val(params.get("face_allow"), &[Dimension::Length])
            .or_else(|| q_val(params.get("stock_face_alw"), &[Dimension::Length]))
            .filter(|&a| a > 0.05)
            .unwrap_or(0.0);
        let mut rear_face_z: Option<f64> = None;
        let mut turned_od_profiles: Vec<String> = Vec::new();
        let mut drilled_bore_dia: f64 = 0.0;
        let mut any_auto_css = false;
        let mut first_auto_css_derived_idx: Option<usize> = None;

        for step in &mut setup.steps {
            for op in &mut step.ops {
                if op.kind == "tailstock" {
                    let act = op
                        .fields
                        .get("action")
                        .and_then(EvalVal::as_str)
                        .unwrap_or("retract");
                    if matches!(act, "engage" | "advance" | "in") {
                        tailstock_active = true;
                        if let Some(cz) = q_val(op.fields.get("center_z"), &[Dimension::Length]) {
                            tailstock_z = Some(cz);
                        }
                    } else if matches!(act, "retract" | "out") {
                        tailstock_active = false;
                    }
                    continue;
                }

                let tool_key = if op.kind == "part_transfer" {
                    "part_off_tool"
                } else {
                    "tool"
                };
                let tool_name = op
                    .fields
                    .get(tool_key)
                    .and_then(EvalVal::as_str)
                    .unwrap_or("")
                    .to_string();
                let tool = tools.get(&tool_name);

                if !is_auto_turning_op(&flavor, op, tool) {
                    continue;
                }

                let kind = op.kind.clone();
                let has_speed = op.fields.contains_key("speed");
                let has_feed = op.fields.contains_key("feed");
                let has_doc =
                    op.fields.contains_key("doc") || op.fields.contains_key("depth_of_cut");
                let has_from_z = op.fields.contains_key("from_z");

                let is_fixed_rpm_op = matches!(
                    kind.as_str(),
                    "thread" | "center_drill" | "drill" | "ream" | "tap"
                );
                let uses_doc = matches!(
                    kind.as_str(),
                    "face" | "back_face" | "turn_rough" | "bore_rough"
                );

                // Detect intent-only vs explicit legacy ops so existing explicit programs stay
                // 100% byte-identical (zero golden drift).
                let wants_auto_secondary = match kind.as_str() {
                    "face" | "back_face" => !has_speed || !has_feed || !has_doc || !has_from_z,
                    "turn_rough" | "bore_rough" => !has_speed || !has_feed || !has_doc,
                    "thread" => !has_speed,
                    "tap" => !has_speed || !has_feed,
                    "part_transfer" => {
                        !has_speed || !has_feed || !op.fields.contains_key("sync_rpm")
                    }
                    _ => !has_speed || !has_feed,
                };

                let mut fields_log: Vec<AutoDerivedField> = Vec::new();
                let mut tokens: Vec<String> = Vec::new();
                let mut op_max_rpm_cap: Option<f64> = None;

                // -----------------------------------------------------------------
                // 1. Live Z tracking (`from_z` for `face` / `back_face`)
                // -----------------------------------------------------------------
                if kind == "face" && !has_from_z {
                    if let Some(to_z) = q_val(op.fields.get("to_z"), &[Dimension::Length]) {
                        let from_z = if live_front_z > to_z + 1e-6 {
                            live_front_z
                        } else {
                            to_z + 1.0
                        };
                        op.fields.insert(
                            "from_z".into(),
                            EvalVal::Qty(Quantity::mm(round3(from_z))),
                        );
                        fields_log.push(AutoDerivedField {
                            field: "from_z".into(),
                            value: format!("{}mm", fmt_trim(from_z)),
                            reason: "tracked raw bar front face allowance".into(),
                        });
                        tokens.push(format!("FZ{}", fmt_trim(from_z)));
                    }
                } else if kind == "back_face" && !has_from_z {
                    if let Some(to_z) = q_val(op.fields.get("to_z"), &[Dimension::Length]) {
                        let from_z = match rear_face_z {
                            Some(rz) if rz < to_z - 1e-6 => rz,
                            _ => to_z - 1.0,
                        };
                        op.fields.insert(
                            "from_z".into(),
                            EvalVal::Qty(Quantity::mm(round3(from_z))),
                        );
                        fields_log.push(AutoDerivedField {
                            field: "from_z".into(),
                            value: format!("{}mm", fmt_trim(from_z)),
                            reason: "tracked parted-off rear face Z".into(),
                        });
                        tokens.push(format!("FZ{}", fmt_trim(from_z)));
                    }
                }

                // If tool isn't declared in tools table, skip cutting physics (validator flags CNC-U10).
                let Some(tool_map) = tool else {
                    update_turning_state_after_op(
                        &kind,
                        op,
                        None,
                        &mut live_front_z,
                        &mut rear_face_z,
                        &mut turned_od_profiles,
                        &mut drilled_bore_dia,
                    );
                    continue;
                };

                let tool_type = tool_map
                    .get("type")
                    .and_then(EvalVal::as_str)
                    .unwrap_or("");
                let substrate = process_health::tool_substrate_class(tool_map);
                let nose_rad = resolve_turning_nose_rad(tool_map, &kind);
                let tool_dia = resolve_tool_dia(tool_map, op);
                let blade_width =
                    q_val(tool_map.get("width"), &[Dimension::Length]).unwrap_or(3.0);

                // Groove / thread side
                let op_side = op
                    .fields
                    .get("side")
                    .and_then(EvalVal::as_str)
                    .unwrap_or_else(|| match tool_type {
                        "id_groove" | "id_thread" | "id_bore" => "id",
                        "face_groove" => "face",
                        _ => "od",
                    })
                    .to_string();
                let is_id_op = matches!(kind.as_str(), "bore_rough" | "bore_finish")
                    || (matches!(kind.as_str(), "groove" | "thread" | "corner_break")
                        && op_side == "id");
                let is_face_groove = kind == "groove" && op_side == "face";

                let machine_supports_tsc = machine
                    .map(|m| m.options.tsc_on_mcode.is_some())
                    .unwrap_or_else(|| {
                        crate::machines::resolve_machine(crate::machines::default_machine_id(
                            &flavor,
                        ))
                        .is_some_and(|m| m.options.tsc_on_mcode.is_some())
                    });
                let is_udrill = process_health::tool_is_udrill(tool_map);
                let udrill_turn_ld = if is_udrill {
                    let dep = if kind == "drill" {
                        q_val(op.fields.get("depth"), &[Dimension::Length])
                            .or_else(|| {
                                q_val(op.fields.get("z_bottom"), &[Dimension::Length]).map(f64::abs)
                            })
                            .unwrap_or(tool_dia * 2.0)
                    } else {
                        op.fields
                            .get("profile")
                            .and_then(EvalVal::as_str)
                            .and_then(|pn| profiles.get(pn))
                            .and_then(|p| p.segments.iter().map(|s| s.z_mm.abs()).reduce(f64::max))
                            .unwrap_or(tool_dia * 2.0)
                    };
                    dep / tool_dia.max(1.0)
                } else {
                    2.0
                };

                // -----------------------------------------------------------------
                // 2. Coolant default (material- & tool-aware)
                // -----------------------------------------------------------------
                if !op.fields.contains_key("coolant") && wants_auto_secondary {
                    let tool_cool = tool_map
                        .get("coolant_type")
                        .and_then(EvalVal::as_str)
                        .unwrap_or("");
                    let chosen_coolant = if matches!(tool_cool, "tsc" | "through_spindle")
                        && machine_supports_tsc
                    {
                        "through_spindle"
                    } else if is_udrill
                        && machine_supports_tsc
                        && !matches!(tool_cool, "external" | "flood" | "mql" | "mist" | "air" | "dry")
                    {
                        "through_spindle"
                    } else if mech.name.contains("Polymer") {
                        "mist"
                    } else {
                        "flood"
                    };
                    op.fields
                        .insert("coolant".into(), EvalVal::Ident(chosen_coolant.into()));
                    fields_log.push(AutoDerivedField {
                        field: "coolant".into(),
                        value: chosen_coolant.into(),
                        reason: if is_udrill && chosen_coolant == "through_spindle" {
                            "through-spindle coolant preferred for indexable U-drill chip evacuation".into()
                        } else {
                            format!("default turning coolant for {}", mech.name)
                        },
                    });
                }
                let is_tsc =
                    machine_supports_tsc && process_health::is_tsc_coolant(op, Some(tool_map));

                // -----------------------------------------------------------------
                // 3. Boring-bar L/D reach derating (ID bore / ID groove / ID thread)
                // -----------------------------------------------------------------
                let (bar_ld, vc_ld_scale, doc_ld_scale, feed_ld_scale) = if is_id_op {
                    compute_boring_bar_derating(&kind, op, tool_map, &profiles, live_front_z)
                } else {
                    (1.0, 1.0, 1.0, 1.0)
                };

                // -----------------------------------------------------------------
                // 4. Cutting Speed (`speed` in m/min CSS or fixed rpm) & max_rpm clamp
                // -----------------------------------------------------------------
                let window_op_kind = match kind.as_str() {
                    "part_transfer" => "part_off",
                    "corner_break" => {
                        if op_side == "id" {
                            "bore_finish"
                        } else {
                            "turn_finish"
                        }
                    }
                    other => other,
                };

                let ref_dia = turning_ref_dia(
                    &kind,
                    op,
                    tool_map,
                    &profiles,
                    &turned_od_profiles,
                    stock_dia,
                    tool_dia,
                );

                let (actual_vc, actual_rpm) = if let Some(sp) =
                    op.fields.get("speed").and_then(EvalVal::as_qty)
                {
                    match sp.dimension {
                        Dimension::SurfaceSpeed => {
                            let vc = sp.value.max(0.1);
                            let rpm = ((1000.0 * vc) / (PI * ref_dia.max(1.0)))
                                .min(effective_setup_max_rpm);
                            (vc, rpm)
                        }
                        Dimension::SpindleSpeed => {
                            let rpm = sp.value.max(1.0);
                            let vc = (PI * ref_dia.max(1.0) * rpm) / 1000.0;
                            (vc, rpm)
                        }
                        _ => (120.0, 1000.0),
                    }
                } else if is_fixed_rpm_op {
                    let (mut vc_min, mut vc_max) = if is_udrill && kind == "drill" {
                        process_health::udrill_vc_window_for(&material, udrill_turn_ld)
                    } else {
                        process_health::lathe_vc_window_for(&material, window_op_kind, Some(tool_map))
                    };
                    if let Some(vmin) = q_val(tool_map.get("vc_min"), &[Dimension::SurfaceSpeed]) {
                        vc_min = vc_min.max(vmin);
                    }
                    if let Some(vmax) = q_val(tool_map.get("vc_max"), &[Dimension::SurfaceSpeed]) {
                        vc_max = vc_max.min(vmax);
                        vc_min = vc_min.min(vc_max);
                    }

                    let mut rpm_cap = effective_setup_max_rpm.min(machine_max_rpm);
                    if kind == "thread" {
                        let pitch = op
                            .fields
                            .get("spec")
                            .and_then(EvalVal::as_str)
                            .and_then(parse_iso_metric_pitch)
                            .unwrap_or(1.5)
                            .max(0.4);
                        let max_thread_feed = if flavor == "mill_turn" { 3000.0 } else { 2500.0 };
                        let pitch_rpm_cap = if pitch >= 2.5 {
                            1200.0
                        } else if pitch >= 1.75 {
                            1500.0
                        } else {
                            2000.0
                        };
                        rpm_cap = rpm_cap
                            .min(max_thread_feed / pitch)
                            .min(pitch_rpm_cap);
                    }

                    let mut rmin = (1000.0 * vc_min) / (PI * ref_dia.max(1.0));
                    let rmax = ((1000.0 * vc_max) / (PI * ref_dia.max(1.0))).min(rpm_cap);
                    if rmin > rmax * 0.85 {
                        rmin = (rmax * 0.55).max(80.0);
                    }
                    let opt_min = round_rpm(rmin);
                    let opt_max = round_rpm(rmax).max(opt_min);
                    let raw_rpm = lerp(opt_min, opt_max, 0.45) * vc_ld_scale;
                    let chosen_rpm = round_rpm(raw_rpm).clamp(opt_min, opt_max).min(rpm_cap);
                    let chosen_vc = (PI * ref_dia.max(1.0) * chosen_rpm) / 1000.0;

                    op.fields.insert(
                        "speed".into(),
                        EvalVal::Qty(Quantity::new(chosen_rpm, Dimension::SpindleSpeed)),
                    );
                    op.fields.insert("_auto_speed".into(), EvalVal::Bool(true));
                    let reason = if kind == "thread" {
                        let pitch = op
                            .fields
                            .get("spec")
                            .and_then(EvalVal::as_str)
                            .and_then(parse_iso_metric_pitch)
                            .unwrap_or(1.5);
                        format!(
                            "fixed G97 threading RPM (Vc={chosen_vc:.0} m/min, P={pitch:.2}mm servo sync) in {}",
                            mech.name
                        )
                    } else {
                        format!(
                            "fixed G97 centerline RPM (Vc={chosen_vc:.0} m/min, opt {vc_min:.0}-{vc_max:.0}) for {substrate} in {}",
                            mech.name
                        )
                    };
                    fields_log.push(AutoDerivedField {
                        field: "speed".into(),
                        value: format!("{chosen_rpm:.0} rpm"),
                        reason,
                    });
                    tokens.push(format!("S{chosen_rpm:.0}"));
                    (chosen_vc, chosen_rpm)
                } else {
                    // Constant Surface Speed (G96, m/min)
                    let (mut vc_min, mut vc_max) = if is_udrill
                        && matches!(kind.as_str(), "bore_rough" | "bore_finish")
                    {
                        process_health::udrill_vc_window_for(&material, udrill_turn_ld)
                    } else {
                        process_health::lathe_vc_window_for(&material, window_op_kind, Some(tool_map))
                    };
                    if let Some(vmin) = q_val(tool_map.get("vc_min"), &[Dimension::SurfaceSpeed]) {
                        vc_min = vc_min.max(vmin);
                    }
                    if let Some(vmax) = q_val(tool_map.get("vc_max"), &[Dimension::SurfaceSpeed]) {
                        vc_max = vc_max.min(vmax);
                        vc_min = vc_min.min(vc_max);
                    }

                    let base_frac = match kind.as_str() {
                        "turn_finish" | "bore_finish" => 0.52,
                        "groove" | "part_off" | "part_transfer" => 0.45,
                        _ => 0.48,
                    };
                    let mut target_vc = lerp(vc_min, vc_max, base_frac);
                    if is_hex_bar && matches!(kind.as_str(), "face" | "turn_rough") {
                        target_vc *= 0.85;
                    }
                    if is_face_groove {
                        target_vc *= 0.90;
                    }
                    if vc_ld_scale < 0.999 {
                        target_vc *= vc_ld_scale;
                    }
                    let floor_vc = if vc_ld_scale < 0.999 {
                        (vc_min * 0.72).max(20.0)
                    } else if matches!(kind.as_str(), "part_off" | "part_transfer")
                        && env.work_hardening
                        && !matches!(substrate, "hss" | "hss_oxide" | "hss_co")
                    {
                        vc_min.max(50.0)
                    } else {
                        vc_min
                    };
                    let chosen_vc = round_vc(target_vc).clamp(floor_vc, vc_max);

                    op.fields.insert(
                        "speed".into(),
                        EvalVal::Qty(Quantity::new(chosen_vc, Dimension::SurfaceSpeed)),
                    );
                    any_auto_css = true;

                    let vc_reason = if vc_ld_scale < 0.999 {
                        format!(
                            "CSS Vc={chosen_vc:.0} m/min with boring-bar L/D={bar_ld:.1} reach derating ({:.0}%) in {}",
                            vc_ld_scale * 100.0,
                            mech.name
                        )
                    } else {
                        format!(
                            "balanced CSS (window {vc_min:.0}-{vc_max:.0} m/min) for {substrate} in {}",
                            mech.name
                        )
                    };
                    fields_log.push(AutoDerivedField {
                        field: "speed".into(),
                        value: format!("{chosen_vc:.0} m/min"),
                        reason: vc_reason,
                    });
                    tokens.push(format!("VC{chosen_vc:.0}"));

                    // Parting-off / part-transfer always gets a conservative lower RPM clamp!
                    let op_cap = if matches!(kind.as_str(), "part_off" | "part_transfer") {
                        let p_cap = safe_css_max_rpm(
                            stock_dia,
                            stick_out,
                            is_hex_bar,
                            tailstock_active || steady_rest,
                            machine_max_rpm,
                            true,
                        )
                        .min(effective_setup_max_rpm);
                        op_max_rpm_cap = Some(p_cap);
                        fields_log.push(AutoDerivedField {
                            field: "max_rpm".into(),
                            value: format!("{p_cap:.0} rpm"),
                            reason: format!(
                                "conservative parting-off RPM clamp for Ø{stock_dia:.0}mm bar"
                            ),
                        });
                        tokens.push(format!("G50S{p_cap:.0}"));
                        p_cap
                    } else {
                        effective_setup_max_rpm
                    };

                    let rpm = ((1000.0 * chosen_vc) / (PI * ref_dia.max(1.0))).min(op_cap);
                    (chosen_vc, rpm)
                };

                // -----------------------------------------------------------------
                // 5. Feed per revolution (`feed` in mm/rev) coupled to nose_r / op
                // -----------------------------------------------------------------
                let actual_fpr: f64 = if kind == "thread" {
                    op.fields
                        .get("spec")
                        .and_then(EvalVal::as_str)
                        .and_then(parse_iso_metric_pitch)
                        .unwrap_or(1.5)
                } else if let Some(fq) = op.fields.get("feed").and_then(EvalVal::as_qty) {
                    match fq.dimension {
                        Dimension::FeedPerRev => fq.value,
                        Dimension::FeedPerMin => fq.value / actual_rpm.max(1.0),
                        _ => 0.15,
                    }
                } else if kind == "tap" {
                    let pitch = op
                        .fields
                        .get("spec")
                        .or_else(|| tool_map.get("spec"))
                        .and_then(EvalVal::as_str)
                        .and_then(parse_iso_metric_pitch)
                        .unwrap_or(1.5);
                    if wants_auto_secondary {
                        op.fields.insert(
                            "feed".into(),
                            EvalVal::Qty(Quantity::new(pitch, Dimension::FeedPerRev)),
                        );
                        fields_log.push(AutoDerivedField {
                            field: "feed".into(),
                            value: format!("{} mm/rev", fmt_trim(pitch)),
                            reason: "pitch-locked rigid tap feed from ISO thread spec".into(),
                        });
                        tokens.push(format!("F{}", fmt_trim(pitch)));
                    }
                    pitch
                } else {
                    let (fmin, fmax) = if is_udrill
                        && matches!(kind.as_str(), "drill" | "bore_rough" | "bore_finish")
                    {
                        process_health::udrill_fpr_window_for(&material, tool_dia, udrill_turn_ld)
                    } else {
                        process_health::lathe_feed_window_for(&material, window_op_kind, tool_dia)
                    };
                    let mut chosen_fpr = if is_udrill
                        && matches!(kind.as_str(), "drill" | "bore_rough" | "bore_finish")
                    {
                        lerp(fmin, fmax, 0.50).clamp(fmin, fmax)
                    } else {
                    match kind.as_str() {
                        "turn_finish" | "bore_finish" => {
                            // Couple finish feed to insert nose radius for Ra <= 2.2 um
                            let target_ra_um = if kind == "bore_finish" { 1.8 } else { 2.2 };
                            let f_ra = (32.0 * nose_rad.max(0.15) * target_ra_um / 1000.0).sqrt();
                            let base = lerp(fmin, fmax, 0.45).min(f_ra) * feed_ld_scale;
                            let lo = if feed_ld_scale < 0.999 {
                                (fmin * 0.80).max(0.04)
                            } else {
                                fmin
                            };
                            base.clamp(lo, fmax.min(env.turn_feed_finish_max))
                        }
                        "turn_rough" | "face" | "back_face" | "bore_rough" => {
                            let frac = if nose_rad >= 0.8 {
                                0.52
                            } else if nose_rad >= 0.4 {
                                0.42
                            } else {
                                0.30
                            };
                            let nose_cap = (nose_rad * 0.55).max(0.12);
                            let mut base = lerp(fmin, fmax, frac).min(nose_cap) * feed_ld_scale;
                            if env.work_hardening {
                                base = base.max(fmin * 1.05);
                            }
                            let lo = if feed_ld_scale < 0.999 {
                                (fmin * 0.80).max(0.06)
                            } else {
                                fmin
                            };
                            base.clamp(lo, fmax.min(env.turn_feed_rough_max))
                        }
                        "groove" | "part_off" | "part_transfer" => {
                            let width_scale = if blade_width < 2.2 {
                                0.85
                            } else if blade_width >= 4.0 {
                                1.05
                            } else {
                                1.0
                            };
                            let base =
                                lerp(fmin, fmax, 0.38) * width_scale * feed_ld_scale;
                            base.clamp(fmin, fmax)
                        }
                        "corner_break" => lerp(fmin, fmax, 0.38).clamp(fmin, fmax),
                        _ => {
                            // center_drill, drill, ream
                            let mut base = lerp(fmin, fmax, 0.48);
                            if env.work_hardening {
                                base = base.max(fmin * 1.05);
                            }
                            base.clamp(fmin, fmax)
                        }
                    }
                    };

                    // Respect tool max_feed & geometric nose ceiling (< 2 * nose_rad)
                    if let Some(mf) = tool_map.get("max_feed").and_then(EvalVal::as_qty) {
                        if mf.dimension == Dimension::FeedPerRev {
                            chosen_fpr = chosen_fpr.min(mf.value);
                        }
                    }
                    if matches!(
                        kind.as_str(),
                        "face" | "back_face" | "turn_rough" | "turn_finish" | "bore_rough" | "bore_finish"
                    ) && nose_rad > 0.05
                    {
                        chosen_fpr = chosen_fpr.min(nose_rad * 1.5);
                    }
                    chosen_fpr = round_fpr(chosen_fpr);
                    op.fields.insert(
                        "feed".into(),
                        EvalVal::Qty(Quantity::new(chosen_fpr, Dimension::FeedPerRev)),
                    );
                    let f_reason = match kind.as_str() {
                        "turn_finish" | "bore_finish" => {
                            let ra =
                                turning_geom::theoretical_turning_ra_um(chosen_fpr, nose_rad);
                            format!(
                                "nose-coupled finish feed (R{nose_rad:.1}mm, est Ra={ra:.2} um) in {}",
                                mech.name
                            )
                        }
                        "groove" | "part_off" | "part_transfer" => {
                            format!(
                                "conservative low plunge feed ({blade_width:.1}mm blade) in {}",
                                mech.name
                            )
                        }
                        _ if matches!(
                            kind.as_str(),
                            "face" | "back_face" | "turn_rough" | "bore_rough"
                        ) =>
                        {
                            format!(
                                "balanced roughing feed (R{nose_rad:.1}mm nose, opt {fmin:.2}-{fmax:.2}) in {}",
                                mech.name
                            )
                        }
                        _ => format!(
                            "balanced centerline feed (opt {fmin:.3}-{fmax:.3} mm/rev) in {}",
                            mech.name
                        ),
                    };
                    fields_log.push(AutoDerivedField {
                        field: "feed".into(),
                        value: format!("{chosen_fpr:.3} mm/rev"),
                        reason: f_reason,
                    });
                    tokens.push(format!("F{}", fmt_trim3(chosen_fpr)));
                    chosen_fpr
                };

                // -----------------------------------------------------------------
                // 6. Depth of Cut (`doc`), Stock Allowances (`leave_dia`/`leave_z`),
                //    Peck (`peck`), Threading Schedule, and Part-Off / Transfer
                // -----------------------------------------------------------------
                if uses_doc && !has_doc {
                    let (mut doc_min, mut doc_max) =
                        process_health::lathe_doc_window_for(&material, &kind, nose_rad);

                    // Respect ISO insert cutting-edge length (stay safely below 85% CNC-L16 cap)
                    if matches!(tool_type, "od_turn" | "id_bore") {
                        let insert_spec = tool_map
                            .get("insert")
                            .and_then(EvalVal::as_str)
                            .and_then(|s| turning_geom::IsoInsertSpec::parse(s).ok())
                            .unwrap_or_else(|| {
                                if tool_type == "id_bore" {
                                    turning_geom::IsoInsertSpec::default_id_bore()
                                } else {
                                    turning_geom::IsoInsertSpec::default_od_turn()
                                }
                            });
                        doc_max = doc_max.min(0.75 * insert_spec.edge_len_mm);
                    }
                    if let Some(md) = q_val(tool_map.get("max_doc"), &[Dimension::Length]) {
                        doc_max = doc_max.min(md);
                    }
                    doc_min = doc_min.min(doc_max);

                    let mut target_doc = if matches!(kind.as_str(), "face" | "back_face") {
                        let span = match (
                            q_val(op.fields.get("from_z"), &[Dimension::Length]),
                            q_val(op.fields.get("to_z"), &[Dimension::Length]),
                        ) {
                            (Some(fz), Some(tz)) => (fz - tz).abs(),
                            _ => 1.0,
                        };
                        if span > 0.1 && span <= doc_max && span >= doc_min * 0.85 {
                            span
                        } else if span > doc_max {
                            let n = (span / lerp(doc_min, doc_max, 0.55)).ceil().max(1.0);
                            (span / n).clamp(doc_min, doc_max)
                        } else {
                            lerp(doc_min, doc_max, 0.45)
                        }
                    } else if kind == "bore_rough" {
                        // Boring-bar L/D reach derating directly scales radial DOC to prevent chatter!
                        let base = lerp(doc_min, doc_max, 0.55) * doc_ld_scale;
                        let floor_doc = if doc_ld_scale < 0.999 {
                            (nose_rad * 0.5).max(0.25)
                        } else {
                            doc_min
                        };
                        base.clamp(floor_doc, doc_max)
                    } else {
                        // turn_rough
                        let mut base = lerp(doc_min, doc_max, 0.50);
                        if is_hex_bar {
                            base *= 0.80;
                        }
                        base.clamp(doc_min, doc_max)
                    };

                    // Couple DOC against machine spindle power (<= 65% load)
                    let power_limit_kw = machine_power_kw * 0.65;
                    let req_kw = turning_geom::estimate_turning_power_kw(
                        mech.specific_cutting_force_n_mm2,
                        target_doc,
                        actual_fpr,
                        actual_vc,
                        0.80,
                    );
                    if req_kw > power_limit_kw && req_kw > 0.01 {
                        let floor_doc = if doc_ld_scale < 0.999 { 0.25 } else { doc_min };
                        target_doc = (target_doc * (power_limit_kw / req_kw)).clamp(floor_doc, doc_max);
                    }

                    // Couple DOC against cantilever / tailstock beam deflection (<= 22 um)
                    if matches!(kind.as_str(), "face" | "back_face" | "turn_rough") {
                        let defl_um = estimate_turning_deflection_um(
                            &kind,
                            op,
                            &profiles,
                            stock_stiffness_dia,
                            is_hex_bar,
                            jaw_face_z,
                            tailstock_active || steady_rest,
                            target_doc,
                            actual_fpr,
                            &mech,
                        );
                        if defl_um > 22.0 {
                            let scale = 20.0 / defl_um;
                            let floor_doc = (nose_rad * 0.85).max(0.40).min(doc_min);
                            target_doc = (target_doc * scale).clamp(floor_doc, doc_max);
                        }
                    }

                    let doc_out = round_doc(target_doc);
                    op.fields
                        .insert("doc".into(), EvalVal::Qty(Quantity::mm(doc_out)));
                    let doc_reason = if kind == "bore_rough" && doc_ld_scale < 0.999 {
                        format!(
                            "boring-bar L/D={bar_ld:.1} reach-derated DOC ({:.0}% scale, R{nose_rad:.1}mm) in {}",
                            doc_ld_scale * 100.0,
                            mech.name
                        )
                    } else {
                        format!(
                            "physics-coupled DOC (R{nose_rad:.1}mm nose, power/deflection checked) in {}",
                            mech.name
                        )
                    };
                    fields_log.push(AutoDerivedField {
                        field: "doc".into(),
                        value: format!("{}mm", fmt_trim(doc_out)),
                        reason: doc_reason,
                    });
                    tokens.push(format!("AP{}", fmt_trim(doc_out)));
                }

                // Sensible roughing stock allowances (`leave_dia`, `leave_z`) if omitted on intent-only roughing
                // (Skip auto finish allowance on eccentric U-drill `bore_rough` when no `bore_finish` follows on that profile.)
                let skip_udrill_finish_alw = is_udrill
                    && kind == "bore_rough"
                    && op
                        .fields
                        .get("profile")
                        .and_then(EvalVal::as_str)
                        .is_none_or(|pn| !bore_finish_profiles.contains(pn));
                if matches!(kind.as_str(), "turn_rough" | "bore_rough")
                    && wants_auto_secondary
                    && !skip_udrill_finish_alw
                {
                    if !op.fields.contains_key("leave_dia") && !op.fields.contains_key("leave_x") {
                        let mut ld: f64 = if kind == "bore_rough" {
                            if env.work_hardening { 0.4 } else { 0.3 }
                        } else if env.work_hardening {
                            0.6
                        } else {
                            0.5
                        };
                        if let Some(prof) = op
                            .fields
                            .get("profile")
                            .and_then(EvalVal::as_str)
                            .and_then(|n| profiles.get(n))
                        {
                            if kind == "turn_rough" {
                                let max_prof_d = prof
                                    .segments
                                    .iter()
                                    .map(|s| s.dia_mm)
                                    .fold(0.0_f64, f64::max);
                                if max_prof_d > 1.0 && stock_dia > max_prof_d + 0.1 {
                                    let avail = (stock_dia - max_prof_d) * 0.5;
                                    ld = ld.min(avail.max(0.2));
                                }
                            } else if drilled_bore_dia > 1.0 {
                                let max_id = prof
                                    .segments
                                    .iter()
                                    .map(|s| s.dia_mm)
                                    .fold(0.0_f64, f64::max);
                                if max_id > drilled_bore_dia + 0.2 {
                                    ld = ld.min(((max_id - drilled_bore_dia) * 0.35).max(0.2));
                                }
                            }
                        }
                        ld = round2(ld);
                        op.fields
                            .insert("leave_dia".into(), EvalVal::Qty(Quantity::mm(ld)));
                        fields_log.push(AutoDerivedField {
                            field: "leave_dia".into(),
                            value: format!("{}mm", fmt_trim(ld)),
                            reason: format!(
                                "finish diameter allowance ({:.2}mm radial) for {}",
                                ld * 0.5,
                                mech.name
                            ),
                        });
                    }
                    if !op.fields.contains_key("leave_z") {
                        let lz = if kind == "bore_rough" || stock_dia <= 25.0 {
                            0.10
                        } else {
                            0.15
                        };
                        op.fields
                            .insert("leave_z".into(), EvalVal::Qty(Quantity::mm(lz)));
                        fields_log.push(AutoDerivedField {
                            field: "leave_z".into(),
                            value: format!("{}mm", fmt_trim(lz)),
                            reason: "axial shoulder finish allowance".into(),
                        });
                    }
                }

                // Groove chip-breaking `peck`
                if kind == "groove" && wants_auto_secondary && !op.fields.contains_key("peck") {
                    let mut peck = if env.work_hardening {
                        (blade_width * 0.45).clamp(0.8, 1.5)
                    } else if mech.name.contains("Steel") || mech.name.contains("Iron") {
                        (blade_width * 0.60).clamp(1.0, 2.0)
                    } else {
                        (blade_width * 0.80).clamp(1.2, 2.6)
                    };
                    if is_id_op {
                        peck = (peck * 0.80).max(0.8);
                    }
                    peck = round_doc(peck).clamp(0.8, 2.8);
                    op.fields
                        .insert("peck".into(), EvalVal::Qty(Quantity::mm(peck)));
                    fields_log.push(AutoDerivedField {
                        field: "peck".into(),
                        value: format!("{}mm", fmt_trim(peck)),
                        reason: format!("chip-breaking groove peck for {}", mech.name),
                    });
                    tokens.push(format!("Q{}", fmt_trim(peck)));
                }

                // Centerline `drill` chip-breaking `peck`
                // NEVER auto-inject `peck` on indexable U-drills (`u_drill` / `indexable_drill`): pecking chips/breaks inserts!
                if kind == "drill" && !is_udrill && wants_auto_secondary && !op.fields.contains_key("peck") {
                    let hole_depth = q_val(op.fields.get("depth"), &[Dimension::Length])
                        .or_else(|| {
                            q_val(op.fields.get("z_bottom"), &[Dimension::Length]).map(f64::abs)
                        })
                        .unwrap_or(0.0);
                    if env.work_hardening || hole_depth > tool_dia * 1.0 {
                        let mut peck = if env.work_hardening {
                            let f = if is_tsc { 0.75 } else { 0.45 };
                            (tool_dia * f).clamp(2.0, if is_tsc { 9.0 } else { 6.0 })
                        } else if mech.name.contains("Steel") || mech.name.contains("Iron") {
                            let f = if is_tsc { 0.95 } else { 0.65 };
                            (tool_dia * f).clamp(2.5, if is_tsc { 11.0 } else { 8.0 })
                        } else {
                            (tool_dia * 0.90).clamp(3.0, 10.0)
                        };
                        if hole_depth > 1.0 && peck > hole_depth {
                            peck = hole_depth.max(2.0);
                        }
                        peck = round_doc(peck).clamp(2.0, 12.0);
                        op.fields
                            .insert("peck".into(), EvalVal::Qty(Quantity::mm(peck)));
                        fields_log.push(AutoDerivedField {
                            field: "peck".into(),
                            value: format!("{}mm", fmt_trim(peck)),
                            reason: format!(
                                "{:.2}xD chip-evacuation peck for centerline drilling in {}",
                                peck / tool_dia.max(1.0),
                                mech.name
                            ),
                        });
                        tokens.push(format!("Q{}", fmt_trim(peck)));
                    }
                }

                // Single-point `thread` pass schedule (`infeed`, `first_pass`, `min_pass`, `finish_allowance`, `spring_passes`, `run_in`)
                if kind == "thread" && wants_auto_secondary {
                    let resolved_th = crate::turning_geom::resolve_lathe_thread_spec(&op.fields);
                    let pitch = resolved_th
                        .as_ref()
                        .map(|t| t.pitch_mm)
                        .or_else(|| {
                            op.fields
                                .get("spec")
                                .and_then(EvalVal::as_str)
                                .and_then(parse_iso_metric_pitch)
                        })
                        .unwrap_or(1.5)
                        .max(0.4);
                    let tdepth = resolved_th
                        .as_ref()
                        .map(|t| t.thread_depth_mm(is_id_op))
                        .unwrap_or_else(|| if is_id_op { 0.5413 * pitch } else { 0.6134 * pitch });

                    if !op.fields.contains_key("infeed") {
                        op.fields
                            .insert("infeed".into(), EvalVal::Ident("flank_29deg".into()));
                        fields_log.push(AutoDerivedField {
                            field: "infeed".into(),
                            value: "flank_29deg".into(),
                            reason: "modified flank infeed reduces radial tool pressure & chatter"
                                .into(),
                        });
                    }

                    let first_pass = if let Some(fp) =
                        q_val(op.fields.get("first_pass"), &[Dimension::Length])
                    {
                        fp
                    } else {
                        let base_passes: f64 = if env.work_hardening {
                            6.0 + pitch * 3.0
                        } else if mech.name.contains("Alloy") {
                            5.0 + pitch * 2.5
                        } else if mech.name.contains("Steel") || mech.name.contains("Iron") {
                            4.0 + pitch * 2.5
                        } else {
                            3.0 + pitch * 2.0
                        };
                        let eff_passes = if is_id_op && doc_ld_scale < 0.999 {
                            (base_passes / doc_ld_scale).ceil()
                        } else {
                            base_passes.round()
                        }
                        .clamp(4.0, 20.0);
                        let fp = round2(
                            (tdepth / eff_passes.sqrt())
                                .clamp(0.12, (tdepth * 0.42).min(0.40)),
                        );
                        op.fields
                            .insert("first_pass".into(), EvalVal::Qty(Quantity::mm(fp)));
                        fields_log.push(AutoDerivedField {
                            field: "first_pass".into(),
                            value: format!("{}mm", fmt_trim(fp)),
                            reason: format!(
                                "constant-chip-area schedule (~{eff_passes:.0} passes, P={pitch:.2}mm) in {}",
                                mech.name
                            ),
                        });
                        tokens.push(format!("FP{}", fmt_trim(fp)));
                        fp
                    };

                    if !op.fields.contains_key("min_pass") {
                        let mp = round2((first_pass * 0.22).clamp(0.04, 0.08));
                        op.fields
                            .insert("min_pass".into(), EvalVal::Qty(Quantity::mm(mp)));
                        fields_log.push(AutoDerivedField {
                            field: "min_pass".into(),
                            value: format!("{}mm", fmt_trim(mp)),
                            reason: "minimum radial infeed clamp to avoid rubbing".into(),
                        });
                    }
                    if !op.fields.contains_key("finish_allowance") {
                        let fa = if env.work_hardening || mech.name.contains("Steel") {
                            0.04
                        } else {
                            0.05
                        };
                        op.fields
                            .insert("finish_allowance".into(), EvalVal::Qty(Quantity::mm(fa)));
                        fields_log.push(AutoDerivedField {
                            field: "finish_allowance".into(),
                            value: format!("{}mm", fmt_trim(fa)),
                            reason: "final radial thread flank cleanup allowance".into(),
                        });
                    }
                    if !op.fields.contains_key("spring_passes") {
                        let sp: f64 = if env.work_hardening || (is_id_op && bar_ld > 3.5) {
                            3.0
                        } else if mech.name.contains("Steel") || mech.name.contains("Iron") {
                            2.0
                        } else {
                            1.0
                        };
                        op.fields
                            .insert("spring_passes".into(), EvalVal::Qty(Quantity::count(sp)));
                        fields_log.push(AutoDerivedField {
                            field: "spring_passes".into(),
                            value: format!("{sp:.0}"),
                            reason: format!("zero-infeed deflection cleanup passes for {}", mech.name),
                        });
                        tokens.push(format!("SP{sp:.0}"));
                    }
                    if !op.fields.contains_key("run_in") {
                        let mut ri = ((2.5 * pitch) * 2.0).round() / 2.0;
                        ri = ri.clamp(3.0, 8.0);
                        if tailstock_active && !is_id_op {
                            if let (Some(tz), Some(zs)) = (
                                tailstock_z,
                                q_val(op.fields.get("z_start"), &[Dimension::Length]),
                            ) {
                                let max_ri = (tz - zs - 1.0).max(pitch);
                                ri = ri.min(max_ri);
                            }
                        }
                        ri = round2(ri.max(pitch));
                        op.fields
                            .insert("run_in".into(), EvalVal::Qty(Quantity::mm(ri)));
                        fields_log.push(AutoDerivedField {
                            field: "run_in".into(),
                            value: format!("{}mm", fmt_trim(ri)),
                            reason: format!("servo lead-in distance (~2.5x P={pitch:.2}mm)"),
                        });
                    }
                }

                // `part_off` slow-feed diameter transition
                if kind == "part_off"
                    && wants_auto_secondary
                    && !op.fields.contains_key("slow_feed_below")
                {
                    let to_dia =
                        q_val(op.fields.get("to_dia"), &[Dimension::Length, Dimension::Diameter])
                            .unwrap_or(0.0);
                    let at_z = q_val(op.fields.get("at_z"), &[Dimension::Length]).unwrap_or(-30.0);
                    let local_od =
                        infer_live_od_at_z_simple(&profiles, &turned_od_profiles, stock_dia, at_z);
                    if local_od > to_dia + 8.0 {
                        let raw = (to_dia + ((local_od - to_dia) * 0.35).clamp(6.0, 16.0))
                            .min(local_od - 2.0);
                        let slow_d = (raw * 2.0).round() / 2.0;
                        op.fields.insert(
                            "slow_feed_below".into(),
                            EvalVal::Qty(Quantity::new(slow_d, Dimension::Diameter)),
                        );
                        fields_log.push(AutoDerivedField {
                            field: "slow_feed_below".into(),
                            value: format!("dia {}mm", fmt_trim(slow_d)),
                            reason: "halve parting feed near center/breakthrough to prevent pip & blade snap"
                                .into(),
                        });
                    }
                }

                // `part_transfer` synchronized spindle RPM
                if kind == "part_transfer" && !op.fields.contains_key("sync_rpm") {
                    let sync_rpm: f64 = if stock_dia <= 40.0 {
                        800.0
                    } else if stock_dia <= 80.0 {
                        600.0
                    } else {
                        400.0
                    };
                    let sync_rpm = sync_rpm.min(op_max_rpm_cap.unwrap_or(effective_setup_max_rpm));
                    op.fields.insert(
                        "sync_rpm".into(),
                        EvalVal::Qty(Quantity::new(sync_rpm, Dimension::SpindleSpeed)),
                    );
                    fields_log.push(AutoDerivedField {
                        field: "sync_rpm".into(),
                        value: format!("{sync_rpm:.0} rpm"),
                        reason: format!(
                            "safe main/sub spindle handoff sync speed for Ø{stock_dia:.0}mm bar"
                        ),
                    });
                    tokens.push(format!("SYNC{sync_rpm:.0}"));
                }

                // -----------------------------------------------------------------
                // 7. Update tracked setup turning state
                // -----------------------------------------------------------------
                update_turning_state_after_op(
                    &kind,
                    op,
                    Some(tool_map),
                    &mut live_front_z,
                    &mut rear_face_z,
                    &mut turned_od_profiles,
                    &mut drilled_bore_dia,
                );

                // -----------------------------------------------------------------
                // 8. Record transparency metadata
                // -----------------------------------------------------------------
                if !fields_log.is_empty() {
                    let summary = if tokens.is_empty() {
                        format!(
                            "AUTO: {}",
                            fields_log
                                .iter()
                                .map(|f| format!("{}={}", f.field.to_uppercase(), f.value))
                                .collect::<Vec<_>>()
                                .join(" ")
                        )
                    } else {
                        format!("AUTO: {}", tokens.join(" "))
                    };
                    let idx = derived_ops.len();
                    if any_auto_css && first_auto_css_derived_idx.is_none() && !is_fixed_rpm_op {
                        first_auto_css_derived_idx = Some(idx);
                    }
                    derived_ops.push(AutoDerivedOp {
                        setup_index: setup.index,
                        setup_title: setup.title.clone(),
                        step_index: step.index,
                        step_title: step.title.clone(),
                        op_index: op.op_index,
                        op_kind: kind,
                        tool_name,
                        source_line: op.span.line,
                        summary,
                        fields: fields_log,
                        max_rpm_cap: op_max_rpm_cap,
                    });
                }
            }
        }

        // Inject safe setup-level `safety.max_spindle` ONLY when at least one turning op in this
        // setup auto-derived CSS AND the user did not already specify `max_spindle`.
        // Explicit CSS ops without `max_spindle` still fail CNC-L01 / CNC-MT02 as expected!
        if any_auto_css && !has_explicit_max_spindle {
            setup.safety.insert(
                "max_spindle".into(),
                EvalVal::Qty(Quantity::new(auto_setup_max_rpm, Dimension::SpindleSpeed)),
            );
            if let Some(idx) = first_auto_css_derived_idx {
                if let Some(first_op) = derived_ops.get_mut(idx) {
                    first_op.fields.push(AutoDerivedField {
                        field: "max_spindle".into(),
                        value: format!("{auto_setup_max_rpm:.0} rpm"),
                        reason: format!(
                            "safe CSS RPM clamp for Ø{stock_dia:.0}mm bar (machine max {machine_max_rpm:.0} rpm)"
                        ),
                    });
                    if !first_op.summary.contains("G50S") {
                        first_op.summary = format!("{} G50S{auto_setup_max_rpm:.0}", first_op.summary);
                    }
                }
            }
        }
    }

    derived_ops
}

/// Attach auto-derived field metadata onto matching `ProcessHealthOp` entries so ClearNC Studio
/// and the operator can inspect every auto-chosen number right inside the Load & Health panel.
pub fn attach_to_process_health(auto_ops: &[AutoDerivedOp], health: &mut ProcessHealthReport) {
    if auto_ops.is_empty() {
        return;
    }
    for hop in &mut health.ops {
        if let Some(found) = auto_ops.iter().find(|a| {
            a.setup_index == hop.setup_index
                && ((a.step_index == hop.step_index && a.op_index == hop.op_index)
                    || (a.source_line == hop.source_line
                        && a.op_kind == hop.op_kind
                        && a.tool_name == hop.tool_name))
        }) {
            hop.auto_derived = found.fields.clone();
            if hop.summary_note == "All parameters inside optimal window" {
                hop.summary_note = format!("{} ({})", hop.summary_note, found.summary);
            }
        }
    }
}

/// Attach compact ISO-safe `auto_params_summary` comments onto each auto-derived operation in
/// `plan`, and apply any per-op conservative CSS `max_rpm_cap` (e.g. for `part_off`).
/// Explicit operations receive zero metadata and emit zero extra G-code bytes.
pub fn annotate_motion_plan(auto_ops: &[AutoDerivedOp], plan: &mut MotionPlan) {
    if auto_ops.is_empty() {
        return;
    }
    for setup in &mut plan.setups {
        for aop in auto_ops.iter().filter(|a| a.setup_index == setup.index) {
            let matches_op = |m: &crate::motion::Move| -> bool {
                m.op_kind == aop.op_kind
                    && m.source_line == aop.source_line
                    && (m.tool_name.is_none()
                        || m.tool_name.as_deref() == Some(aop.tool_name.as_str()))
            };

            if let Some(cap) = aop.max_rpm_cap {
                for mv in setup.moves.iter_mut() {
                    if matches_op(mv)
                        && matches!(mv.kind.as_str(), "spindle" | "part_transfer")
                        && mv.surface_speed_m_min.is_some()
                    {
                        mv.max_rpm = Some(mv.max_rpm.map_or(cap, |cur| cur.min(cap)));
                    }
                }
            }

            // Prefer attaching `(AUTO: ...)` to the op's spindle start / part_transfer move so it
            // appears right above cutting setup rather than above a prior tool's M09/retract.
            let target_idx = setup
                .moves
                .iter()
                .position(|m| matches_op(m) && matches!(m.kind.as_str(), "spindle" | "part_transfer"))
                .or_else(|| setup.moves.iter().position(matches_op));

            if let Some(idx) = target_idx {
                let mv = &mut setup.moves[idx];
                if let Some(obj) = mv.meta.as_object_mut() {
                    obj.insert(
                        "auto_params_summary".into(),
                        serde_json::Value::String(aop.summary.clone()),
                    );
                } else {
                    mv.meta = serde_json::json!({
                        "auto_params_summary": aop.summary
                    });
                }
            }
        }
    }
}

// ============================================================================
// Internal Helpers
// ============================================================================

fn is_auto_milling_op(
    flavor: &str,
    op: &ExpandedOp,
    tool: Option<&HashMap<String, EvalVal>>,
) -> bool {
    let kind = op.kind.as_str();
    let known_mill_op = matches!(
        kind,
        "face_mill"
            | "pocket"
            | "rest_pocket"
            | "profile_inside"
            | "profile_outside"
            | "slot"
            | "keyway"
            | "drill"
            | "spot_drill"
            | "countersink"
            | "ream"
            | "bore"
            | "circle_mill"
            | "tap"
            | "cross_drill"
            | "axial_drill"
            | "thread_mill"
            | "chamfer"
            | "edge_break"
            | "level_rough"
            | "surface_finish"
            | "mill_flat"
            | "polygon"
    );
    if !known_mill_op {
        return false;
    }
    if flavor == "mill_turn" && matches!(kind, "drill" | "ream" | "tap") {
        let is_live = tool
            .and_then(|t| t.get("live_tool"))
            .and_then(EvalVal::as_bool)
            .unwrap_or(false);
        return is_live || op.work_plane.is_some() || op.fields.contains_key("at");
    }
    true
}

fn resolve_tool_dia(tool: &HashMap<String, EvalVal>, op: &ExpandedOp) -> f64 {
    q_val(tool.get("dia"), &[Dimension::Diameter, Dimension::Length])
        .or_else(|| {
            tool.get("spec")
                .or_else(|| op.fields.get("spec"))
                .and_then(EvalVal::as_str)
                .and_then(parse_iso_metric_dia)
        })
        .unwrap_or(10.0)
        .max(0.5)
}

fn parse_iso_metric_dia(spec: &str) -> Option<f64> {
    if let Some(t) = crate::turning_geom::parse_thread_spec(spec) {
        return Some(t.major_dia_mm);
    }
    let up = spec.trim().to_ascii_uppercase();
    let rest = up.strip_prefix('M')?;
    rest.split(['X', '*']).next()?.trim().parse::<f64>().ok()
}

fn parse_iso_metric_pitch(spec: &str) -> Option<f64> {
    if let Some(t) = crate::turning_geom::parse_thread_spec(spec) {
        return Some(t.pitch_mm);
    }
    let up = spec.trim().to_ascii_uppercase();
    let rest = up.strip_prefix('M')?;
    let mut parts = rest.split(['X', '*']);
    let dia = parts.next()?.trim().parse::<f64>().ok()?;
    let pitch = parts
        .next()
        .and_then(|p| p.trim().parse::<f64>().ok())
        .unwrap_or_else(|| {
            if dia <= 6.0 {
                1.0
            } else if dia <= 12.0 {
                1.5
            } else {
                2.0
            }
        });
    Some(pitch)
}

pub(crate) fn resolve_physics_tool_substrate(
    tool_map: &HashMap<String, EvalVal>,
) -> crate::cutting_physics::ToolSubstrate {
    if let Some(raw) = tool_map.get("material").and_then(EvalVal::as_str) {
        if !raw.trim().is_empty() {
            return crate::cutting_physics::ToolSubstrate::parse(raw);
        }
    }
    let cls = process_health::tool_substrate_class(tool_map);
    if cls == "carbide" && crate::adaptive_mill::tool_is_solid_endmill(tool_map) {
        crate::cutting_physics::ToolSubstrate::CoatedCarbide
    } else {
        crate::cutting_physics::ToolSubstrate::parse(cls)
    }
}

pub(crate) fn build_tool_mechanics_spec(
    tool_map: &HashMap<String, EvalVal>,
    tdia: f64,
    flutes: f64,
    flute_len: f64,
) -> crate::cutting_physics::ToolMechanicsSpec {
    let sub = resolve_physics_tool_substrate(tool_map);
    let stickout = q_val(tool_map.get("reach"), &[Dimension::Length])
        .unwrap_or(flute_len * 1.20)
        .max(flute_len);
    let shank_dia =
        q_val(tool_map.get("shank_dia"), &[Dimension::Length, Dimension::Diameter]).unwrap_or(tdia);
    let mut spec = crate::cutting_physics::ToolMechanicsSpec::new_endmill(
        tdia,
        (flutes.round() as u8).max(1),
        flute_len,
        stickout,
        sub,
    )
    .with_shank_dia(shank_dia);
    if let Some(hx) = q_val(tool_map.get("helix"), &[Dimension::Angle]) {
        spec = spec.with_helix_deg(hx);
    }
    if let Some(cd) = q_val(tool_map.get("core_dia"), &[Dimension::Length, Dimension::Diameter]) {
        spec = spec.with_core_dia(cd);
    }
    spec
}

fn extract_op_xy_pts(prog: &ExpandedProgram, op: &ExpandedOp) -> Vec<(f64, f64)> {
    let mut pts = Vec::new();
    if let Some(at) = op.fields.get("at") {
        match at {
            EvalVal::Tuple(t) if t.len() >= 2 => {
                if let (Some(qx), Some(qy)) = (t[0].as_qty(), t[1].as_qty()) {
                    pts.push(op.transform.apply_xy(qx.value, qy.value));
                }
            }
            EvalVal::List(items) => {
                for it in items {
                    if let EvalVal::Tuple(t) = it {
                        if t.len() >= 2 {
                            if let (Some(qx), Some(qy)) = (t[0].as_qty(), t[1].as_qty()) {
                                pts.push(op.transform.apply_xy(qx.value, qy.value));
                            }
                        }
                    }
                }
            }
            EvalVal::Ident(name) | EvalVal::Str(name) => {
                if let Some(named) = prog.points.get(name.as_str()) {
                    for &(x, y) in named {
                        pts.push(op.transform.apply_xy(x, y));
                    }
                }
            }
            _ => {}
        }
    }
    pts
}

fn find_following_drill_dia_mm(
    prog: &ExpandedProgram,
    setup: Option<&crate::expander::ExpandedSetup>,
    cur_step_idx: usize,
    cur_op_idx: usize,
    spot_op: &ExpandedOp,
) -> Option<f64> {
    let st = setup?;
    let spot_pts = extract_op_xy_pts(prog, spot_op);
    let spot_at_ident = spot_op.fields.get("at").and_then(EvalVal::as_str);
    let wp_key = spot_op.work_plane.as_ref().map(|w| w.name.as_str());

    for (s_idx, step) in st.steps.iter().enumerate().skip(cur_step_idx) {
        let start_o = if s_idx == cur_step_idx { cur_op_idx + 1 } else { 0 };
        for cand in step.ops.iter().skip(start_o) {
            if cand.kind != "drill" {
                continue;
            }
            if cand.work_plane.as_ref().map(|w| w.name.as_str()) != wp_key {
                continue;
            }
            let same_ident = match (spot_at_ident, cand.fields.get("at").and_then(EvalVal::as_str)) {
                (Some(a), Some(b)) => a == b,
                _ => false,
            };
            let shares_coord = if same_ident {
                true
            } else if !spot_pts.is_empty() {
                let cpts = extract_op_xy_pts(prog, cand);
                spot_pts.iter().any(|&(sx, sy)| {
                    cpts.iter()
                        .any(|&(cx, cy)| (sx - cx).hypot(sy - cy) <= 0.05)
                })
            } else {
                false
            };
            if shares_coord {
                let d_tool = cand
                    .fields
                    .get("tool")
                    .and_then(EvalVal::as_str)
                    .and_then(|tn| prog.tools.get(tn));
                if let Some(tm) = d_tool {
                    if !process_health::tool_is_udrill(tm) {
                        if let Some(d) =
                            q_val(tm.get("dia"), &[Dimension::Length, Dimension::Diameter])
                        {
                            if d > 0.2 {
                                return Some(d);
                            }
                        }
                    }
                }
            }
        }
    }
    None
}

fn is_narrow_trochoidal_slot_eligible(
    op: &ExpandedOp,
    contours: &HashMap<String, EvaluatedContour>,
    tdia: f64,
) -> bool {
    if op.kind != "pocket" || tdia <= 0.5 {
        return false;
    }
    let has_islands = match op.fields.get("islands") {
        Some(EvalVal::List(l)) => !l.is_empty(),
        Some(_) => true,
        None => false,
    };
    if has_islands {
        return false;
    }
    let det = op.transform.a * op.transform.d - op.transform.b * op.transform.c;
    if (det.abs() - 1.0).abs() >= 0.02 {
        return false;
    }
    let Some(bname) = op.fields.get("boundary").and_then(EvalVal::as_str) else {
        return false;
    };
    let Some(cont) = contours.get(bname) else {
        return false;
    };
    let leave_w = q_val(op.fields.get("leave_wall"), &[Dimension::Length]).unwrap_or(0.0);
    let eff_inset = tdia * 0.5 + leave_w;
    let min_peel_r = (0.35 * tdia * 0.5).max(0.4);

    cont.items.iter().rev().any(|it| match it.kind.as_str() {
        "rect" => {
            let Some(EvalVal::Tuple(sz)) = it.fields.get("size") else {
                return false;
            };
            if sz.len() < 2 {
                return false;
            }
            let w = sz[0].as_qty().map(|q| q.value).unwrap_or(0.0);
            let h = sz[1].as_qty().map(|q| q.value).unwrap_or(0.0);
            let (hx, hy) = (w * 0.5, h * 0.5);
            let short_h = hx.min(hy);
            let long_h = hx.max(hy);
            let cr = q_val(it.fields.get("corner_rad"), &[Dimension::Length])
                .unwrap_or(0.0)
                .clamp(0.0, short_h);
            let r_peel = short_h - eff_inset;
            let half_c = (long_h - short_h).max(0.0);
            cr >= short_h * 0.85
                && short_h * 2.0 <= tdia * 3.0
                && long_h >= short_h * 2.0
                && r_peel >= min_peel_r
                && half_c > 0.5
        }
        "polygon" => {
            let p1 = match it.fields.get("from") {
                Some(EvalVal::Tuple(t)) if t.len() >= 2 => (
                    t[0].as_qty().map(|q| q.value).unwrap_or(0.0),
                    t[1].as_qty().map(|q| q.value).unwrap_or(0.0),
                ),
                _ => return false,
            };
            let p2 = match it.fields.get("to") {
                Some(EvalVal::Tuple(t)) if t.len() >= 2 => (
                    t[0].as_qty().map(|q| q.value).unwrap_or(0.0),
                    t[1].as_qty().map(|q| q.value).unwrap_or(0.0),
                ),
                _ => return false,
            };
            let Some(width) = q_val(it.fields.get("width"), &[Dimension::Length]) else {
                return false;
            };
            let rad = width * 0.5;
            let len = (p2.0 - p1.0).hypot(p2.1 - p1.1);
            let r_peel = rad - eff_inset;
            width <= tdia * 3.0 && len >= width && r_peel >= min_peel_r && len > 1.0
        }
        _ => false,
    })
}

fn contour_min_span_mm(cont: &EvaluatedContour) -> Option<f64> {
    cont.items.iter().rev().find_map(|it| match it.kind.as_str() {
        "rect" => {
            let EvalVal::Tuple(sz) = it.fields.get("size")? else {
                return None;
            };
            if sz.len() < 2 {
                return None;
            }
            let w = sz[0].as_qty()?.value.abs();
            let h = sz[1].as_qty()?.value.abs();
            Some(w.min(h)).filter(|&v| v > 0.1)
        }
        "circle" => q_val(it.fields.get("dia"), &[Dimension::Length, Dimension::Diameter])
            .or_else(|| q_val(it.fields.get("rad"), &[Dimension::Length]).map(|r| r * 2.0))
            .filter(|&v| v > 0.1),
        "slot" => q_val(it.fields.get("width"), &[Dimension::Length]).filter(|&v| v > 0.1),
        "polygon" => {
            if let Some(w) = q_val(it.fields.get("width"), &[Dimension::Length]) {
                return Some(w).filter(|&v| v > 0.1);
            }
            if let Some(af) = q_val(it.fields.get("across_flats"), &[Dimension::Length]) {
                return Some(af).filter(|&v| v > 0.1);
            }
            if let Some(EvalVal::List(pts)) = it.fields.get("points") {
                let mut xmin = f64::INFINITY;
                let mut xmax = f64::NEG_INFINITY;
                let mut ymin = f64::INFINITY;
                let mut ymax = f64::NEG_INFINITY;
                for p in pts {
                    if let EvalVal::Tuple(t) = p {
                        if t.len() >= 2 {
                            if let (Some(qx), Some(qy)) = (t[0].as_qty(), t[1].as_qty()) {
                                xmin = xmin.min(qx.value);
                                xmax = xmax.max(qx.value);
                                ymin = ymin.min(qy.value);
                                ymax = ymax.max(qy.value);
                            }
                        }
                    }
                }
                if xmin.is_finite() && ymin.is_finite() {
                    let span = (xmax - xmin).min(ymax - ymin);
                    if span > 0.1 {
                        return Some(span);
                    }
                }
            }
            None
        }
        _ => None,
    })
}

fn estimate_profile_outside_ae(
    op: &ExpandedOp,
    contours: &HashMap<String, EvaluatedContour>,
    stock: &HashMap<String, EvalVal>,
    tdia: f64,
    tool: Option<&HashMap<String, EvalVal>>,
    mech_name: &str,
) -> f64 {
    let leave_w = q_val(op.fields.get("leave_wall"), &[Dimension::Length]).unwrap_or(0.0);
    let stock_xy = match stock.get("size") {
        Some(EvalVal::Tuple(t)) if t.len() >= 2 => {
            let sx = t[0].as_qty().map(|q| q.value).unwrap_or(0.0);
            let sy = t[1].as_qty().map(|q| q.value).unwrap_or(0.0);
            if sx > 0.1 && sy > 0.1 {
                Some((sx, sy))
            } else {
                None
            }
        }
        _ => None,
    };
    let cont = op
        .fields
        .get("contour")
        .and_then(EvalVal::as_str)
        .and_then(|n| contours.get(n));
    let mut raw_max_over = 0.0f64;
    if let (Some((sx, sy)), Some(c)) = (stock_xy, cont) {
        for it in &c.items {
            if it.kind == "rect" {
                if let Some(EvalVal::Tuple(sz)) = it.fields.get("size") {
                    if sz.len() >= 2 {
                        let w = sz[0].as_qty().map(|q| q.value).unwrap_or(0.0);
                        let h = sz[1].as_qty().map(|q| q.value).unwrap_or(0.0);
                        if w >= sx * 0.5 || h >= sy * 0.5 {
                            let cr = q_val(it.fields.get("corner_rad"), &[Dimension::Length])
                                .unwrap_or(0.0)
                                .max(0.0);
                            let over_x = (sx * 0.5 - (w * 0.5 + leave_w)).max(0.0);
                            let over_y = (sy * 0.5 - (h * 0.5 + leave_w)).max(0.0);
                            let corner_over = if cr > 0.0 {
                                let dx_c = (sx * 0.5 - (w * 0.5 - cr)).max(0.0);
                                let dy_c = (sy * 0.5 - (h * 0.5 - cr)).max(0.0);
                                (dx_c.hypot(dy_c) - (cr + leave_w)).max(0.0)
                            } else {
                                0.0
                            };
                            raw_max_over = over_x.max(over_y).max(corner_over);
                        }
                    }
                }
            }
        }
    }
    if leave_w > 0.05 && raw_max_over > 0.25 {
        let ml = mech_name.to_ascii_lowercase();
        let default_frac = if ml.contains("stainless") || ml.contains("titanium") {
            0.25
        } else if ml.contains("steel") || ml.contains("iron") {
            0.35
        } else {
            0.45
        };
        let tool_frac = tool
            .and_then(|t| t.get("max_step_over"))
            .and_then(EvalVal::as_qty)
            .map(|q| {
                if q.dimension == Dimension::Percent {
                    (q.value / 100.0).clamp(0.10, 0.80)
                } else {
                    (q.value / tdia.max(0.5)).clamp(0.10, 0.80)
                }
            });
        let step_cap = (tdia * tool_frac.map_or(default_frac, |tf| tf.min(default_frac))).max(0.5);
        raw_max_over.min(step_cap)
    } else if leave_w > 0.05 {
        leave_w
    } else {
        (tdia * 0.08).clamp(0.25, 1.0)
    }
}

#[allow(clippy::too_many_arguments)]
fn estimate_endmill_deflection_um(
    kind: &str,
    is_hem_face_mill: bool,
    tool: &HashMap<String, EvalVal>,
    tdia: f64,
    is_hss: bool,
    kc: f64,
    ap_mm: f64,
    ae_mm: f64,
    vf_mm_min: f64,
    actual_vc: f64,
) -> f64 {
    if actual_vc <= 0.5 || ap_mm <= 0.0 || ae_mm <= 0.0 || vf_mm_min <= 0.0 {
        return 0.0;
    }
    let power_kw = turning_geom::estimate_milling_power_kw(kc, ap_mm, ae_mm, vf_mm_min, 0.80);
    let cutting_force_n = (power_kw * 0.80 * 60_000.0) / actual_vc;
    let e_mpa = if is_hss { 210_000.0 } else { 580_000.0 };
    let stickout_mm = q_val(tool.get("reach"), &[Dimension::Length])
        .or_else(|| {
            q_val(tool.get("flute_len"), &[Dimension::Length]).map(|fl| fl * 1.35)
        })
        .unwrap_or_else(|| (tdia * 3.0).clamp(18.0, 55.0));
    let is_solid_em = crate::adaptive_mill::tool_is_solid_endmill(tool);
    let is_hem_distributed = process_health::is_solid_endmill_hem_distributed_load(
        kind,
        is_solid_em,
        is_hem_face_mill,
        tdia,
        ae_mm,
        ap_mm,
    );
    let (d_eff, l_eff) = if kind == "face_mill" && !is_solid_em {
        ((tdia * 0.55).max(22.0), (stickout_mm * 0.65).min(35.0))
    } else if is_hem_distributed {
        // Distributed deep-flute HEM side-peel load centroid sits ap/2 up from the tip.
        (tdia * 0.80, (stickout_mm - 0.5 * ap_mm).max(stickout_mm * 0.60))
    } else {
        (tdia * 0.80, stickout_mm)
    };
    let inertia_mm4 = (PI * d_eff.powi(4) / 64.0).max(1e-6);
    // Low-immersion climb HEM side-peeling exerts a lower radial/tangential force ratio (~0.45)
    // than wide-immersion conventional facing or full-width slotting (~0.65).
    let radial_force_n = (if is_hem_distributed { 0.45 } else { 0.65 }) * cutting_force_n;
    ((radial_force_n * l_eff.powi(3)) / (3.0 * e_mpa * inertia_mm4)) * 1000.0
}

fn q_val(v: Option<&EvalVal>, dims: &[Dimension]) -> Option<f64> {
    let q = v?.as_qty()?;
    if dims.contains(&q.dimension) {
        Some(q.value)
    } else {
        None
    }
}

fn lerp(a: f64, b: f64, t: f64) -> f64 {
    a + (b - a) * t
}

fn round_rpm(v: f64) -> f64 {
    if v >= 2000.0 {
        (v / 50.0).round() * 50.0
    } else if v >= 300.0 {
        (v / 10.0).round() * 10.0
    } else {
        (v / 5.0).round() * 5.0
    }
    .max(50.0)
}

fn round_feed_min(v: f64) -> f64 {
    if v >= 250.0 {
        (v / 10.0).round() * 10.0
    } else {
        (v / 5.0).round() * 5.0
    }
    .max(5.0)
}

fn round_doc(v: f64) -> f64 {
    if v >= 1.5 {
        (v * 10.0).round() / 10.0
    } else {
        (v * 20.0).round() / 20.0
    }
    .max(0.1)
}

fn round2(v: f64) -> f64 {
    (v * 100.0).round() / 100.0
}

fn round3(v: f64) -> f64 {
    (v * 1000.0).round() / 1000.0
}

fn is_auto_turning_op(
    flavor: &str,
    op: &ExpandedOp,
    tool: Option<&HashMap<String, EvalVal>>,
) -> bool {
    if !matches!(flavor, "lathe" | "mill_turn") {
        return false;
    }
    let kind = op.kind.as_str();
    match kind {
        "face" | "back_face" | "turn_rough" | "turn_finish" | "bore_rough" | "bore_finish"
        | "groove" | "thread" | "corner_break" | "part_off" | "part_transfer" => true,
        "center_drill" => true,
        "drill" | "ream" | "tap" => {
            if flavor == "lathe" {
                true
            } else {
                let is_live = tool
                    .and_then(|t| t.get("live_tool"))
                    .and_then(EvalVal::as_bool)
                    .unwrap_or(false);
                !is_live && op.work_plane.is_none() && !op.fields.contains_key("at")
            }
        }
        _ => false,
    }
}

/// Safe CSS maximum spindle speed clamp (`G50 S..` / `LIMS=..`) respecting machine spindle max,
/// workpiece/chuck centrifugal diameter safety, hex-bar imbalance, slender stick-out whipping,
/// and conservative parting-off limits.
fn safe_css_max_rpm(
    stock_dia: f64,
    stick_out: f64,
    is_hex_bar: bool,
    has_tailstock: bool,
    machine_max_rpm: f64,
    is_parting: bool,
) -> f64 {
    let mut cap: f64 = if stock_dia <= 32.0 {
        3200.0
    } else if stock_dia <= 55.0 {
        2600.0
    } else if stock_dia <= 85.0 {
        2000.0
    } else if stock_dia <= 125.0 {
        1500.0
    } else if stock_dia <= 180.0 {
        1100.0
    } else {
        800.0
    };
    if is_hex_bar {
        cap *= 0.80;
    }
    if !has_tailstock && stick_out > stock_dia * 3.5 && stick_out > 80.0 {
        cap = cap.min(1800.0);
    }
    if is_parting {
        let part_cap = if stock_dia <= 35.0 {
            1800.0
        } else if stock_dia <= 65.0 {
            1500.0
        } else if stock_dia <= 100.0 {
            1200.0
        } else {
            900.0
        };
        cap = cap.min(part_cap);
    }
    round_rpm(cap.min(machine_max_rpm).max(300.0))
}

fn resolve_turning_nose_rad(tool: &HashMap<String, EvalVal>, op_kind: &str) -> f64 {
    if let Some(nr) = q_val(tool.get("nose_rad"), &[Dimension::Length]) {
        if nr > 0.01 {
            return nr;
        }
    }
    if let Some(ins) = tool.get("insert").and_then(EvalVal::as_str) {
        let core = ins
            .trim()
            .to_ascii_uppercase()
            .split(['-', '/'])
            .next()
            .unwrap_or("")
            .replace(' ', "");
        if core.len() >= 10 {
            if let Ok(code) = core[core.len() - 2..].parse::<u32>() {
                let parsed = match code {
                    1 => Some(0.1),
                    2 => Some(0.2),
                    4 => Some(0.4),
                    8 => Some(0.8),
                    12 => Some(1.2),
                    16 => Some(1.6),
                    24 => Some(2.4),
                    _ => None,
                };
                if let Some(nr) = parsed {
                    return nr;
                }
            }
        }
    }
    match op_kind {
        "turn_finish" | "bore_finish" | "bore_rough" | "corner_break" => 0.4,
        _ => 0.8,
    }
}

/// Compute boring-bar slenderness L/D and chatter-prevention derating `(ld, vc_scale, doc_scale, feed_scale)`.
fn compute_boring_bar_derating(
    kind: &str,
    op: &ExpandedOp,
    tool: &HashMap<String, EvalVal>,
    profiles: &HashMap<String, EvaluatedProfile>,
    live_front_z: f64,
) -> (f64, f64, f64, f64) {
    let bar_dia = q_val(tool.get("dia"), &[Dimension::Diameter, Dimension::Length])
        .or_else(|| {
            q_val(tool.get("min_bore"), &[Dimension::Diameter, Dimension::Length])
                .map(|mb| (mb * 0.78).max(4.0))
        })
        .unwrap_or(12.0)
        .max(3.0);

    let feat_depth = match kind {
        "bore_rough" | "bore_finish" => op
            .fields
            .get("profile")
            .and_then(EvalVal::as_str)
            .and_then(|n| profiles.get(n))
            .and_then(|p| p.segments.iter().map(|s| s.z_mm).reduce(f64::min))
            .map(|zmin| (live_front_z - zmin).abs())
            .unwrap_or(0.0),
        "groove" => {
            let zs = q_val(op.fields.get("z_start"), &[Dimension::Length]).unwrap_or(-20.0);
            let w = q_val(op.fields.get("width"), &[Dimension::Length])
                .or_else(|| q_val(tool.get("width"), &[Dimension::Length]))
                .unwrap_or(3.0);
            (live_front_z - (zs - w)).abs()
        }
        "thread" => {
            let ze = q_val(op.fields.get("z_end"), &[Dimension::Length]).unwrap_or(-20.0);
            (live_front_z - ze).abs()
        }
        _ => 0.0,
    };

    let eff_reach = if let Some(r) = q_val(tool.get("reach"), &[Dimension::Length]) {
        r.max(feat_depth + 4.0)
    } else if let Some(mr) = q_val(tool.get("max_reach"), &[Dimension::Length]) {
        (feat_depth + 4.0).max(mr * 0.80)
    } else {
        (feat_depth + 6.0).max(bar_dia * 2.5)
    };

    let ld = (eff_reach / bar_dia).max(1.0);
    let mat_str = tool
        .get("material")
        .and_then(EvalVal::as_str)
        .unwrap_or("")
        .to_ascii_lowercase();
    let ld_thresh = if mat_str.contains("carbide") || mat_str.contains("tungsten") {
        4.5
    } else {
        3.0
    };

    if ld <= ld_thresh {
        (ld, 1.0, 1.0, 1.0)
    } else {
        let ratio = ld_thresh / ld;
        let vc_scale = ratio.powf(0.45).clamp(0.58, 1.0);
        let doc_scale = ratio.powf(1.15).clamp(0.32, 1.0);
        let feed_scale = ratio.powf(0.35).clamp(0.68, 1.0);
        (ld, vc_scale, doc_scale, feed_scale)
    }
}

fn turning_ref_dia(
    kind: &str,
    op: &ExpandedOp,
    tool: &HashMap<String, EvalVal>,
    profiles: &HashMap<String, EvaluatedProfile>,
    turned_od_profiles: &[String],
    stock_dia: f64,
    tool_dia: f64,
) -> f64 {
    match kind {
        "center_drill" => (tool_dia * 1.9).max(2.0),
        "drill" | "ream" => tool_dia.max(1.0),
        "tap" => op
            .fields
            .get("spec")
            .or_else(|| tool.get("spec"))
            .and_then(EvalVal::as_str)
            .and_then(parse_iso_metric_dia)
            .unwrap_or(tool_dia.max(6.0)),
        "thread" => op
            .fields
            .get("spec")
            .and_then(EvalVal::as_str)
            .and_then(parse_iso_metric_dia)
            .unwrap_or(stock_dia),
        "part_off" | "part_transfer" => {
            let at_z = q_val(op.fields.get("at_z"), &[Dimension::Length]).unwrap_or(-40.0);
            infer_live_od_at_z_simple(profiles, turned_od_profiles, stock_dia, at_z)
        }
        "groove" => {
            let zs = q_val(op.fields.get("z_start"), &[Dimension::Length]).unwrap_or(-20.0);
            infer_live_od_at_z_simple(profiles, turned_od_profiles, stock_dia, zs)
        }
        "face" | "back_face" => {
            infer_live_od_at_z_simple(profiles, turned_od_profiles, stock_dia, 0.0)
        }
        "bore_rough" | "bore_finish" => profile_avg_dia(profiles, op)
            .unwrap_or_else(|| (stock_dia * 0.5).max(12.0)),
        "corner_break" => q_val(
            op.fields.get("at_dia").or_else(|| op.fields.get("dia")),
            &[Dimension::Diameter, Dimension::Length],
        )
        .unwrap_or(stock_dia),
        _ => profile_avg_dia(profiles, op).unwrap_or(stock_dia),
    }
}

fn profile_avg_dia(
    profiles: &HashMap<String, EvaluatedProfile>,
    op: &ExpandedOp,
) -> Option<f64> {
    let pname = op.fields.get("profile").and_then(EvalVal::as_str)?;
    let prof = profiles.get(pname)?;
    let dias: Vec<f64> = prof
        .segments
        .iter()
        .map(|s| s.dia_mm)
        .filter(|&d| d > 1.0)
        .collect();
    if dias.is_empty() {
        None
    } else {
        Some(dias.iter().sum::<f64>() / dias.len() as f64)
    }
}

fn infer_live_od_at_z_simple(
    profiles: &HashMap<String, EvaluatedProfile>,
    turned_od_profiles: &[String],
    raw_stock_dia: f64,
    z_mm: f64,
) -> f64 {
    if turned_od_profiles.is_empty() {
        return raw_stock_dia;
    }
    let mut exact_min: Option<f64> = None;
    let mut nearest: Option<(f64, f64)> = None;
    for pname in turned_od_profiles {
        let Some(prof) = profiles.get(pname) else {
            continue;
        };
        if prof.side != "od" {
            continue;
        }
        for w in prof.segments.windows(2) {
            let (z0, z1) = (w[0].z_mm, w[1].z_mm);
            let (lo, hi) = (z0.min(z1), z0.max(z1));
            let d = w[0].dia_mm.max(w[1].dia_mm);
            if d <= 1.0 {
                continue;
            }
            if z_mm >= lo - 0.5 && z_mm <= hi + 0.5 {
                let clamped = d.min(raw_stock_dia);
                exact_min = Some(exact_min.map_or(clamped, |cur| cur.min(clamped)));
            } else {
                let dist = if z_mm < lo { lo - z_mm } else { z_mm - hi };
                if dist <= 5.0 && nearest.is_none_or(|(bd, _)| dist < bd) {
                    nearest = Some((dist, d.min(raw_stock_dia)));
                }
            }
        }
    }
    exact_min
        .or_else(|| nearest.map(|(_, d)| d))
        .unwrap_or(raw_stock_dia)
}

#[allow(clippy::too_many_arguments)]
fn estimate_turning_deflection_um(
    kind: &str,
    op: &ExpandedOp,
    profiles: &HashMap<String, EvaluatedProfile>,
    stock_stiffness_dia: f64,
    is_hex_bar: bool,
    jaw_face_z: f64,
    tailstock_supported: bool,
    doc_mm: f64,
    feed_mm_rev: f64,
    mech: &turning_geom::MaterialMechanics,
) -> f64 {
    let mut candidates: Vec<(f64, f64)> = Vec::new();
    if let Some(pname) = op.fields.get("profile").and_then(EvalVal::as_str) {
        if let Some(prof) = profiles.get(pname) {
            for seg in &prof.segments {
                if seg.dia_mm < 1.0 {
                    continue;
                }
                let od = if is_hex_bar {
                    seg.dia_mm.min(stock_stiffness_dia).max(4.0)
                } else {
                    seg.dia_mm.max(4.0)
                };
                candidates.push((seg.z_mm, od));
            }
        }
    }
    if candidates.is_empty() {
        candidates.push((0.0, stock_stiffness_dia.max(4.0)));
    }

    let total_span = candidates
        .iter()
        .map(|&(z, _)| (z - jaw_face_z).max(0.0))
        .fold(0.0_f64, f64::max)
        .max((0.0 - jaw_face_z).max(0.0));
    let lateral_scale = if matches!(kind, "face" | "back_face") {
        0.55
    } else {
        1.0
    };

    let mut worst_mm = 0.0_f64;
    for &(z_mm, live_od) in &candidates {
        let overhang = (z_mm - jaw_face_z).max(0.0);
        if overhang <= 1e-3 || live_od < 1.0 {
            continue;
        }
        let defl_mm = if tailstock_supported && total_span > 1e-3 {
            let u = (overhang / total_span).clamp(0.0, 1.0);
            let s_u = (u.powi(3) * (1.0 - u).powi(2) * (3.0 + u)) / 4.0;
            let pos_scale = (s_u / 0.0493).clamp(0.0, 1.0);
            turning_geom::evaluate_lathe_beam_deflection(
                total_span,
                live_od,
                0.0,
                doc_mm,
                feed_mm_rev,
                mech,
                true,
            )
            .deflection_mm
                * pos_scale
        } else {
            turning_geom::evaluate_lathe_beam_deflection(
                overhang,
                live_od,
                0.0,
                doc_mm,
                feed_mm_rev,
                mech,
                false,
            )
            .deflection_mm
        };
        worst_mm = worst_mm.max(defl_mm * lateral_scale);
    }
    worst_mm * 1000.0
}

fn update_turning_state_after_op(
    kind: &str,
    op: &ExpandedOp,
    tool: Option<&HashMap<String, EvalVal>>,
    live_front_z: &mut f64,
    rear_face_z: &mut Option<f64>,
    turned_od_profiles: &mut Vec<String>,
    drilled_bore_dia: &mut f64,
) {
    match kind {
        "face" => {
            if let Some(tz) = q_val(op.fields.get("to_z"), &[Dimension::Length]) {
                *live_front_z = tz;
            }
        }
        "back_face" => {
            if let Some(tz) = q_val(op.fields.get("to_z"), &[Dimension::Length]) {
                *rear_face_z = Some(tz);
            }
        }
        "part_transfer" => {
            if let Some(az) = q_val(op.fields.get("at_z"), &[Dimension::Length]) {
                *rear_face_z = Some(az);
            }
            *drilled_bore_dia = 0.0;
        }
        "turn_rough" | "turn_finish" => {
            if let Some(pname) = op.fields.get("profile").and_then(EvalVal::as_str) {
                if !turned_od_profiles.iter().any(|p| p == pname) {
                    turned_od_profiles.push(pname.to_string());
                }
            }
        }
        "drill" | "ream" => {
            if let Some(td) = tool.and_then(|t| {
                q_val(t.get("dia"), &[Dimension::Diameter, Dimension::Length])
            }) {
                *drilled_bore_dia = drilled_bore_dia.max(td);
            }
        }
        _ => {}
    }
}

fn round_vc(v: f64) -> f64 {
    if v >= 40.0 {
        (v / 5.0).round() * 5.0
    } else {
        v.round()
    }
    .max(5.0)
}

fn round_fpr(v: f64) -> f64 {
    if v >= 0.15 {
        (v * 100.0).round() / 100.0
    } else {
        (v * 200.0).round() / 200.0
    }
    .max(0.01)
}

fn fmt_trim3(v: f64) -> String {
    let s = format!("{:.3}", round3(v));
    s.trim_end_matches('0').trim_end_matches('.').to_string()
}

fn fmt_trim(v: f64) -> String {
    let s = format!("{:.2}", round2(v));
    s.trim_end_matches('0').trim_end_matches('.').to_string()
}

fn round1(v: f64) -> f64 {
    let r = (v * 10.0).round() / 10.0;
    if r == 0.0 { 0.0 } else { r }
}

/// Round UP to the nearest 0.01mm (with tiny epsilon guard against IEEE-754 noise on exact 0.01 multiples).
fn ceil2(v: f64) -> f64 {
    let r = ((v * 100.0) - 1e-9).ceil() / 100.0;
    if r == 0.0 { 0.0 } else { r }
}

// ============================================================================
// Auto-Defaults Transparency & Diff Audit
// ============================================================================

/// Cutting/strategy keys stripped from milling ops when computing the pure-Auto physics baseline.
const MILLING_STRIP_KEYS: &[&str] = &[
    "speed",
    "feed",
    "step_down",
    "step_over",
    "strategy",
    "peck",
    "entry",
    "lead_in",
    "coolant",
    "passes",
    "spring_pass",
];

/// Canonical deterministic order for audited milling explicit parameters.
const MILLING_AUDIT_KEYS: &[&str] = &[
    "speed",
    "feed",
    "step_down",
    "step_over",
    "strategy",
    "peck",
    "entry",
    "lead_in",
    "leave_wall",
    "leave_floor",
    "comp_mode",
    "cut_direction",
    "coolant",
    "passes",
    "spring_pass",
];

/// Cutting/strategy keys stripped from turning ops when computing the pure-Auto physics baseline.
const TURNING_STRIP_KEYS: &[&str] = &[
    "speed",
    "feed",
    "doc",
    "depth_of_cut",
    "leave_dia",
    "leave_x",
    "leave_z",
    "peck",
    "infeed",
    "first_pass",
    "min_pass",
    "finish_allowance",
    "spring_passes",
    "run_in",
    "slow_feed_below",
    "sync_rpm",
    "coolant",
];

/// Canonical deterministic order for audited turning explicit parameters.
const TURNING_AUDIT_KEYS: &[&str] = &[
    "speed",
    "feed",
    "doc",
    "depth_of_cut",
    "leave_dia",
    "leave_x",
    "leave_z",
    "peck",
    "infeed",
    "first_pass",
    "min_pass",
    "finish_allowance",
    "spring_passes",
    "run_in",
    "slow_feed_below",
    "sync_rpm",
    "coolant",
];

/// Audit every milling/drilling/turning operation in a pre-auto `ExpandedProgram`, comparing
/// explicit cutting/strategy parameters against ClearNC's exact physics & standard defaults and
/// reporting omitted parameters that ClearNC computed automatically.
pub fn audit_program_defaults(prog: &ExpandedProgram) -> AutoDefaultsAudit {
    audit_program_defaults_with_context(prog, None, None, None)
}

/// Full-context Auto-Defaults audit called during compilation.
///
/// - `prog_before_auto`: expanded program snapshot taken immediately BEFORE `apply_auto_params`.
/// - `ast`: optional parsed `ProgramAst` used to attribute each explicit key to `"op"`,
///   `"step_default"`, or `"setup_default"`.
/// - `machine`: optional resolved `MachineProfile` matching the one passed to `apply_auto_params`.
/// - `auto_derived_ops`: optional slice returned by `apply_auto_params` on the real program
///   (if `None`, computed on an internal clone).
pub fn audit_program_defaults_with_context(
    prog_before_auto: &ExpandedProgram,
    ast: Option<&ProgramAst>,
    machine: Option<&MachineProfile>,
    auto_derived_ops: Option<&[AutoDerivedOp]>,
) -> AutoDefaultsAudit {
    let mut audit = AutoDefaultsAudit::default();
    if !matches!(
        prog_before_auto.flavor.as_str(),
        "mill_3axis" | "mill_5axis" | "lathe" | "mill_turn"
    ) {
        return audit;
    }

    // 1. Obtain resolved program (post-auto) and actual auto-derived ops for `auto_applied`
    //    and `resolved_recipe` (exact values emitted by ClearNC).
    let mut resolved_prog = prog_before_auto.clone();
    let owned_actual_auto = apply_auto_params(&mut resolved_prog, machine);
    let actual_auto_slice: &[AutoDerivedOp] = match auto_derived_ops {
        Some(slice) => slice,
        None => &owned_actual_auto,
    };
    let mut actual_auto_by_key: HashMap<(usize, usize, usize), &AutoDerivedOp> = HashMap::new();
    for aop in actual_auto_slice {
        actual_auto_by_key.insert((aop.setup_index, aop.step_index, aop.op_index), aop);
    }

    // 2. Build a shadow baseline clone with cutting/strategy keys stripped and run the EXACT
    //    same `apply_auto_params` physics engine so `auto_value` is 100% consistent with what
    //    ClearNC emits when parameters are omitted.
    let mut baseline_prog = prog_before_auto.clone();
    strip_baseline_cutting_params(&mut baseline_prog);
    let baseline_auto_ops = apply_auto_params(&mut baseline_prog, machine);
    let mut baseline_auto_by_key: HashMap<(usize, usize, usize), &AutoDerivedOp> = HashMap::new();
    for bop in &baseline_auto_ops {
        baseline_auto_by_key.insert((bop.setup_index, bop.step_index, bop.op_index), bop);
    }

    // 2b. Build a context-coupled single-key omission baseline for milling `step_down`:
    //     strip ONLY `step_down` while preserving each op's explicit `step_over`, `strategy`,
    //     `max_engagement`, `speed`, `feed`, and `coolant`. That way deleting `step_down`
    //     from an operation ALWAYS yields the exact value previewed by the Auto-Defaults UI
    //     (e.g. HEM deep `ap` when `step_over: 15%` is explicit).
    let has_explicit_milling_sd = prog_before_auto.setups.iter().any(|s| {
        s.steps.iter().any(|st| {
            st.ops.iter().any(|op| {
                op.fields.contains_key("step_down") && {
                    let tname = op
                        .fields
                        .get("tool")
                        .and_then(EvalVal::as_str)
                        .unwrap_or("");
                    is_auto_milling_op(
                        &prog_before_auto.flavor,
                        op,
                        prog_before_auto.tools.get(tname),
                    )
                }
            })
        })
    });
    let sd_coupled_result: Option<(ExpandedProgram, Vec<AutoDerivedOp>)> =
        if has_explicit_milling_sd {
            let mut p = prog_before_auto.clone();
            strip_milling_step_down_only(&mut p);
            let ops = apply_milling_auto_params(&mut p, machine);
            Some((p, ops))
        } else {
            None
        };
    let mut sd_coupled_auto_by_key: HashMap<(usize, usize, usize), &AutoDerivedOp> = HashMap::new();
    if let Some((_, ref ops)) = sd_coupled_result {
        for sop in ops {
            sd_coupled_auto_by_key.insert((sop.setup_index, sop.step_index, sop.op_index), sop);
        }
    }

    // 3. Collect AST parameter origins (`"op"` | `"step_default"` | `"setup_default"`).
    let ast_origins = ast.map(collect_ast_param_origins).unwrap_or_default();

    let mech = turning_geom::material_mechanics(&prog_before_auto.material);
    let env = turning_geom::material_cutting_envelope(&prog_before_auto.material);
    let mat_label = format_material_label(prog_before_auto, mech.name);
    let machine_max_rpm = machine
        .map(|m| m.kinematics.max_spindle_rpm as f64)
        .filter(|&r| r > 100.0)
        .unwrap_or_else(|| match prog_before_auto.flavor.as_str() {
            "lathe" => 3500.0,
            "mill_turn" => 6000.0,
            _ => 12000.0,
        });

    let mut op_audits: Vec<OpDefaultsAudit> = Vec::new();
    // Parallel positional metadata for closed-loop post-strip shadow verification.
    let mut op_audit_locs: Vec<AuditOpLocation> = Vec::new();
    // Track per-(setup_index, step_index, op_kind) op-level explicit keys for boilerplate detection.
    struct StepGroupEntry {
        setup_title: String,
        step_title: String,
        op_kind: String,
        // key -> list of (source_line, canonical_user_value, verdict)
        key_occurrences: BTreeMap<String, Vec<(usize, String, String)>>,
    }
    let mut step_groups: BTreeMap<(usize, usize, String), StepGroupEntry> = BTreeMap::new();

    for (s_idx, setup) in prog_before_auto.setups.iter().enumerate() {
        let baseline_setup = baseline_prog.setups.get(s_idx);
        let resolved_setup = resolved_prog.setups.get(s_idx);
        let setup_max_rpm = q_val(setup.safety.get("max_spindle"), &[Dimension::SpindleSpeed])
            .unwrap_or(machine_max_rpm)
            .min(machine_max_rpm);
        let setup_cut_dir = setup
            .safety
            .get("cut_direction")
            .and_then(EvalVal::as_str)
            .map(str::to_string);

        // Track prior pockets in this setup so `rest_pocket` knows inherited leave_wall/leave_floor.
        let mut prior_pocket_leaves: HashMap<(Option<String>, String), (Option<f64>, Option<f64>)> =
            HashMap::new();
        let mut turned_od_profiles: Vec<String> = Vec::new();
        let stock_spec = turning_geom::resolve_turning_stock(&prog_before_auto.stock, 40.0);
        let stock_dia = stock_spec.envelope_dia_mm.max(5.0);

        for (st_idx, step) in setup.steps.iter().enumerate() {
            let baseline_step = baseline_setup.and_then(|bs| bs.steps.get(st_idx));
            for (op_pos, op) in step.ops.iter().enumerate() {
                let tool_key = if op.kind == "part_transfer" {
                    "part_off_tool"
                } else {
                    "tool"
                };
                let tool_name = op
                    .fields
                    .get(tool_key)
                    .and_then(EvalVal::as_str)
                    .unwrap_or("")
                    .to_string();
                let tool = prog_before_auto.tools.get(&tool_name);

                let is_mill = is_auto_milling_op(&prog_before_auto.flavor, op, tool);
                let is_turn = !is_mill && is_auto_turning_op(&prog_before_auto.flavor, op, tool);
                if !is_mill && !is_turn {
                    continue;
                }

                let baseline_op = baseline_step.and_then(|bst| bst.ops.get(op_pos));
                let resolved_op = resolved_setup
                    .and_then(|rs| rs.steps.get(st_idx))
                    .and_then(|rst| rst.ops.get(op_pos))
                    .unwrap_or(op);
                let sd_coupled_op = sd_coupled_result
                    .as_ref()
                    .and_then(|(p, _)| p.setups.get(s_idx))
                    .and_then(|s| s.steps.get(st_idx))
                    .and_then(|st| st.ops.get(op_pos));
                let actual_aop = actual_auto_by_key
                    .get(&(setup.index, step.index, op.op_index))
                    .copied();
                let baseline_bop = baseline_auto_by_key
                    .get(&(setup.index, step.index, op.op_index))
                    .copied();
                let sd_coupled_bop = sd_coupled_auto_by_key
                    .get(&(setup.index, step.index, op.op_index))
                    .copied();

                let ast_meta = ast_origins.get(&(
                    setup.index,
                    step.index,
                    op.span.line,
                    op.kind.clone(),
                ));
                let resolve_origin = |key: &str| -> String {
                    ast_meta
                        .and_then(|m| m.origins.get(key))
                        .copied()
                        .unwrap_or("op")
                        .to_string()
                };
                let key_ast_cleanable_ok = |key: &str, origin: &str| -> bool {
                    if origin != "op" {
                        return false;
                    }
                    if let Some(meta) = ast_meta {
                        if meta.in_macro
                            || meta.shadowed_defaults.contains(key)
                            || meta.symbolic_keys.contains(key)
                        {
                            return false;
                        }
                    }
                    true
                };

                // 3a. Omitted params auto-applied by ClearNC on the real program.
                let auto_applied: Vec<AutoAppliedParam> = actual_aop
                    .map(|aop| {
                        aop.fields
                            .iter()
                            .map(|f| AutoAppliedParam {
                                key: f.field.clone(),
                                value: f.value.clone(),
                                reason: f.reason.clone(),
                            })
                            .collect()
                    })
                    .unwrap_or_default();

                // 3b. Explicit cutting/strategy parameter diffs vs. physics/standard defaults.
                let mut explicit_diffs: Vec<ExplicitParamDiff> = Vec::new();
                let wp_key = op.work_plane.as_ref().map(|w| w.name.clone());
                let contour_name = op
                    .fields
                    .get("boundary")
                    .or_else(|| op.fields.get("contour"))
                    .and_then(EvalVal::as_str)
                    .map(str::to_string);

                if is_mill {
                    if let Some(tool_map) = tool {
                        let tdia = resolve_tool_dia(tool_map, op);
                        let eff_dia = if matches!(op.kind.as_str(), "chamfer" | "edge_break") {
                            (tdia * 0.75).max(1.5)
                        } else {
                            tdia
                        };
                        let flutes = tool_map
                            .get("flutes")
                            .and_then(EvalVal::as_qty)
                            .map(|q| q.value)
                            .unwrap_or_else(|| turning_geom::default_milling_flutes(&op.kind))
                            .max(1.0);
                        let tool_tag = format_milling_tool_tag(tool_map, tdia, flutes, &op.kind);

                        // Effective step_over% for concise step_down reason context
                        // (prefer the context-coupled op so explicit step_over/HEM is accurately reflected)
                        let baseline_ae_tag = sd_coupled_op
                            .and_then(|o| o.fields.get("step_over"))
                            .or_else(|| baseline_op.and_then(|b| b.fields.get("step_over")))
                            .and_then(EvalVal::as_qty)
                            .map(|q| {
                                if q.dimension == Dimension::Percent {
                                    format!(" · {:.0}% ae", q.value)
                                } else {
                                    format!(" · {}mm ae", fmt_trim(q.value))
                                }
                            })
                            .unwrap_or_default();

                        // Effective RPM on user op for feed unit conversions (mm/rev or mm/tooth -> mm/min)
                        let user_or_base_rpm = op
                            .fields
                            .get("speed")
                            .or_else(|| baseline_op.and_then(|b| b.fields.get("speed")))
                            .and_then(EvalVal::as_qty)
                            .map(|q| match q.dimension {
                                Dimension::SpindleSpeed => q.value.max(1.0),
                                Dimension::SurfaceSpeed => {
                                    ((1000.0 * q.value.max(0.1)) / (PI * eff_dia)).min(setup_max_rpm)
                                }
                                _ => 1000.0,
                            })
                            .unwrap_or(1000.0);

                        let prior_leaves = contour_name
                            .as_ref()
                            .and_then(|cn| prior_pocket_leaves.get(&(wp_key.clone(), cn.clone())))
                            .copied();

                        for &key in MILLING_AUDIT_KEYS {
                            let Some(user_val) = op.fields.get(key) else {
                                continue;
                            };
                            let source_origin = resolve_origin(key);
                            let ast_cleanable_ok = key_ast_cleanable_ok(key, &source_origin);
                            let base_val = baseline_op.and_then(|b| b.fields.get(key));
                            let base_field = baseline_bop
                                .and_then(|b| b.fields.iter().find(|f| f.field == key));

                            let diff_opt = match key {
                                "speed" => base_val.and_then(|bv| {
                                    let bq = bv.as_qty()?;
                                    let uq = user_val.as_qty()?;
                                    let auto_rpm = bq.value;
                                    let user_rpm = match uq.dimension {
                                        Dimension::SpindleSpeed => uq.value,
                                        Dimension::SurfaceSpeed => {
                                            ((1000.0 * uq.value) / (PI * eff_dia)).min(setup_max_rpm)
                                        }
                                        _ => return None,
                                    };
                                    let auto_vc = (PI * eff_dia * auto_rpm) / 1000.0;
                                    let (delta_pct, verdict) =
                                        numeric_diff_verdict(user_rpm, auto_rpm, false);
                                    let cleanable = ast_cleanable_ok
                                        && verdict == "same"
                                        && uq.dimension == bq.dimension
                                        && strict_numeric_equiv(user_rpm, auto_rpm);
                                    Some(ExplicitParamDiff {
                                        key: key.into(),
                                        user_value: format_eval_val(user_val),
                                        auto_value: base_field
                                            .map(|f| f.value.clone())
                                            .unwrap_or_else(|| format_eval_val(bv)),
                                        delta_pct,
                                        verdict,
                                        source_origin,
                                        reason: format!(
                                            "{mat_label} · {tool_tag} · balanced Vc={auto_vc:.0} m/min"
                                        ),
                                        cleanable,
                                    })
                                }),
                                "feed" => base_val.and_then(|bv| {
                                    let bq = bv.as_qty()?;
                                    let uq = user_val.as_qty()?;
                                    let auto_vf = bq.value;
                                    let user_vf = match uq.dimension {
                                        Dimension::FeedPerMin => uq.value,
                                        Dimension::FeedPerRev => uq.value * user_or_base_rpm,
                                        Dimension::FeedPerTooth => {
                                            uq.value * user_or_base_rpm * flutes
                                        }
                                        _ => return None,
                                    };
                                    let (delta_pct, verdict) =
                                        numeric_diff_verdict(user_vf, auto_vf, false);
                                    let base_rpm = baseline_op
                                        .and_then(|b| b.fields.get("speed"))
                                        .and_then(EvalVal::as_qty)
                                        .map(|q| q.value)
                                        .unwrap_or(user_or_base_rpm)
                                        .max(1.0);
                                    let is_hole = matches!(
                                        op.kind.as_str(),
                                        "drill" | "spot_drill" | "countersink" | "ream" | "bore" | "cross_drill" | "axial_drill"
                                    );
                                    let chip_note = if is_hole {
                                        format!("{:.3} mm/rev", auto_vf / base_rpm)
                                    } else {
                                        format!("fz={:.3} mm/tooth", auto_vf / (base_rpm * flutes))
                                    };
                                    let cleanable = ast_cleanable_ok
                                        && verdict == "same"
                                        && uq.dimension == bq.dimension
                                        && strict_numeric_equiv(user_vf, auto_vf);
                                    Some(ExplicitParamDiff {
                                        key: key.into(),
                                        user_value: format_eval_val(user_val),
                                        auto_value: base_field
                                            .map(|f| f.value.clone())
                                            .unwrap_or_else(|| format_eval_val(bv)),
                                        delta_pct,
                                        verdict,
                                        source_origin,
                                        reason: format!("{mat_label} · {tool_tag} · {chip_note}"),
                                        cleanable,
                                    })
                                }),
                                "step_down" => {
                                    let coupled_val = sd_coupled_op
                                        .and_then(|o| o.fields.get("step_down"))
                                        .or(base_val);
                                    let coupled_field = sd_coupled_bop
                                        .and_then(|b| b.fields.iter().find(|f| f.field == "step_down"))
                                        .or(base_field);
                                    coupled_val.and_then(|bv| {
                                        let bq = bv.as_qty()?;
                                        let uq = user_val.as_qty()?;
                                        let auto_ap = bq.value;
                                        let user_ap = uq.value;
                                        let (delta_pct, verdict) =
                                            numeric_diff_verdict(user_ap, auto_ap, false);
                                        let z_levels_match =
                                            compute_milling_z_levels(resolved_op, user_ap)
                                                == compute_milling_z_levels(resolved_op, auto_ap);
                                        let cleanable = ast_cleanable_ok
                                            && verdict == "same"
                                            && uq.dimension == bq.dimension
                                            && strict_numeric_equiv(user_ap, auto_ap)
                                            && z_levels_match;
                                        Some(ExplicitParamDiff {
                                            key: key.into(),
                                            user_value: format_eval_val(user_val),
                                            auto_value: coupled_field
                                                .map(|f| f.value.clone())
                                                .unwrap_or_else(|| format_eval_val(bv)),
                                            delta_pct,
                                            verdict,
                                            source_origin,
                                            reason: format!(
                                                "{mat_label} · {tool_tag}{baseline_ae_tag} · {:.2}xD",
                                                auto_ap / tdia.max(0.5)
                                            ),
                                            cleanable,
                                        })
                                    })
                                }
                                "step_over" => base_val.and_then(|bv| {
                                    let bq = bv.as_qty()?;
                                    let uq = user_val.as_qty()?;
                                    let auto_pct = match bq.dimension {
                                        Dimension::Percent => bq.value,
                                        Dimension::Length => (bq.value / tdia.max(0.5)) * 100.0,
                                        _ => return None,
                                    };
                                    let user_pct = match uq.dimension {
                                        Dimension::Percent => uq.value,
                                        Dimension::Length => (uq.value / tdia.max(0.5)) * 100.0,
                                        _ => return None,
                                    };
                                    let (delta_pct, verdict) =
                                        numeric_diff_verdict(user_pct, auto_pct, false);
                                    let cleanable = ast_cleanable_ok
                                        && verdict == "same"
                                        && uq.dimension == bq.dimension
                                        && strict_numeric_equiv(user_pct, auto_pct);
                                    Some(ExplicitParamDiff {
                                        key: key.into(),
                                        user_value: format_eval_val(user_val),
                                        auto_value: base_field
                                            .map(|f| f.value.clone())
                                            .unwrap_or_else(|| format_eval_val(bv)),
                                        delta_pct,
                                        verdict,
                                        source_origin,
                                        reason: format!(
                                            "{mat_label} · {tool_tag} · {auto_pct:.0}% D radial engagement"
                                        ),
                                        cleanable,
                                    })
                                }),
                                "strategy" => {
                                    let user_raw = user_val
                                        .as_str()
                                        .map(str::to_string)
                                        .unwrap_or_else(|| format_eval_val(user_val));
                                    let user_norm = user_raw.trim().to_ascii_lowercase();
                                    let user_canon = match user_norm.as_str() {
                                        "conventional" => "concentric",
                                        other => other,
                                    };
                                    if op.kind == "pocket" {
                                        let (base_cfg, is_open_base, is_narrow_base) = baseline_op
                                            .map(|bop| {
                                                resolve_pocket_adaptive_cfg(
                                                    &baseline_prog,
                                                    baseline_setup,
                                                    bop,
                                                    tool_map,
                                                    env.work_hardening,
                                                    setup_max_rpm,
                                                )
                                            })
                                            .unwrap_or((None, false, false));
                                        let auto_strategy = if let Some(ref cfg) = base_cfg {
                                            if is_narrow_base && !is_open_base {
                                                "trochoidal"
                                            } else if cfg.effective_ae_mm <= tdia * 0.20 + 1e-6 {
                                                "hem"
                                            } else {
                                                "adaptive"
                                            }
                                        } else {
                                            "concentric"
                                        };
                                        let is_same =
                                            user_canon == "auto" || user_canon == auto_strategy;
                                        let auto_value = if user_canon == "auto" {
                                            "auto".to_string()
                                        } else {
                                            auto_strategy.to_string()
                                        };
                                        let reason = match auto_strategy {
                                            "hem" => format!(
                                                "{mat_label} · {tool_tag} · Auto HEM low-engagement clearing"
                                            ),
                                            "trochoidal" => format!(
                                                "{mat_label} · {tool_tag} · Auto narrow-slot trochoidal peeling"
                                            ),
                                            "adaptive" => format!(
                                                "{mat_label} · {tool_tag} · Auto open-pocket adaptive clearing"
                                            ),
                                            _ => format!(
                                                "{mat_label} · {tool_tag} · Auto concentric pocket clearing"
                                            ),
                                        };
                                        let cleanable = ast_cleanable_ok && is_same;
                                        Some(ExplicitParamDiff {
                                            key: key.into(),
                                            user_value: user_raw,
                                            auto_value,
                                            delta_pct: None,
                                            verdict: if is_same { "same" } else { "custom" }.into(),
                                            source_origin,
                                            reason,
                                            cleanable,
                                        })
                                    } else if op.kind == "face_mill" {
                                        let base_hem = baseline_op.and_then(|bop| {
                                            resolve_face_mill_hem_cfg(
                                                &baseline_prog,
                                                bop,
                                                tool_map,
                                                setup_max_rpm,
                                            )
                                        });
                                        let auto_strategy = if base_hem.is_some() {
                                            "hem"
                                        } else {
                                            "conventional"
                                        };
                                        let fm_user_canon = user_norm.as_str();
                                        let is_same = fm_user_canon == "auto"
                                            || fm_user_canon == auto_strategy;
                                        let auto_value = if fm_user_canon == "auto" {
                                            "auto".to_string()
                                        } else {
                                            auto_strategy.to_string()
                                        };
                                        let reason = if auto_strategy == "hem" {
                                            format!(
                                                "{mat_label} · {tool_tag} · Auto deep-flute HEM side-facing"
                                            )
                                        } else {
                                            format!(
                                                "{mat_label} · {tool_tag} · Auto conventional face milling"
                                            )
                                        };
                                        let cleanable = ast_cleanable_ok && is_same;
                                        Some(ExplicitParamDiff {
                                            key: key.into(),
                                            user_value: user_raw,
                                            auto_value,
                                            delta_pct: None,
                                            verdict: if is_same { "same" } else { "custom" }.into(),
                                            source_origin,
                                            reason,
                                            cleanable,
                                        })
                                    } else if op.kind == "profile_outside" {
                                        let base_hem = baseline_op.and_then(|bop| {
                                            resolve_profile_outside_hem_cfg(
                                                &baseline_prog,
                                                baseline_setup,
                                                bop,
                                                tool_map,
                                                setup_max_rpm,
                                            )
                                        });
                                        let auto_strategy = if base_hem.is_some() {
                                            "hem"
                                        } else {
                                            "conventional"
                                        };
                                        let prof_user_canon = user_norm.as_str();
                                        let is_same = prof_user_canon == "auto"
                                            || prof_user_canon == auto_strategy;
                                        let auto_value = if prof_user_canon == "auto" {
                                            "auto".to_string()
                                        } else {
                                            auto_strategy.to_string()
                                        };
                                        let reason = if auto_strategy == "hem" {
                                            format!(
                                                "{mat_label} · {tool_tag} · Auto deep-flute HEM outside-in peeling"
                                            )
                                        } else {
                                            format!(
                                                "{mat_label} · {tool_tag} · Auto conventional outside profiling"
                                            )
                                        };
                                        let cleanable = ast_cleanable_ok && is_same;
                                        Some(ExplicitParamDiff {
                                            key: key.into(),
                                            user_value: user_raw,
                                            auto_value,
                                            delta_pct: None,
                                            verdict: if is_same { "same" } else { "custom" }.into(),
                                            source_origin,
                                            reason,
                                            cleanable,
                                        })
                                    } else {
                                        let is_same = user_canon == "auto";
                                        Some(ExplicitParamDiff {
                                            key: key.into(),
                                            user_value: user_raw,
                                            auto_value: "auto".into(),
                                            delta_pct: None,
                                            verdict: if is_same { "same" } else { "custom" }.into(),
                                            source_origin,
                                            reason: "ClearNC default operation strategy (auto)".into(),
                                            cleanable: ast_cleanable_ok && is_same,
                                        })
                                    }
                                }
                                "peck" => {
                                    if let Some(bv) = base_val {
                                        let bq = bv.as_qty();
                                        let uq = user_val.as_qty();
                                        match (uq, bq) {
                                            (Some(uq), Some(bq)) => {
                                                let (u, a) = (uq.value, bq.value);
                                                let (delta_pct, verdict) =
                                                    numeric_diff_verdict(u, a, false);
                                                let cleanable = ast_cleanable_ok
                                                    && verdict == "same"
                                                    && uq.dimension == bq.dimension
                                                    && strict_numeric_equiv(u, a);
                                                Some(ExplicitParamDiff {
                                                    key: key.into(),
                                                    user_value: format_eval_val(user_val),
                                                    auto_value: base_field
                                                        .map(|f| f.value.clone())
                                                        .unwrap_or_else(|| format_eval_val(bv)),
                                                    delta_pct,
                                                    verdict,
                                                    source_origin,
                                                    reason: format!(
                                                        "{mat_label} · {tool_tag} · {:.2}xD chip-break peck",
                                                        a / tdia.max(0.5)
                                                    ),
                                                    cleanable,
                                                })
                                            }
                                            _ => None,
                                        }
                                    } else if matches!(
                                        op.kind.as_str(),
                                        "drill" | "cross_drill" | "axial_drill"
                                    ) {
                                        Some(ExplicitParamDiff {
                                            key: key.into(),
                                            user_value: format_eval_val(user_val),
                                            auto_value: "none".into(),
                                            delta_pct: None,
                                            verdict: "conservative".into(),
                                            source_origin,
                                            reason: format!(
                                                "{mat_label} · {tool_tag} · shallow hole (<= 1.5xD, single-pass default)"
                                            ),
                                            cleanable: false,
                                        })
                                    } else {
                                        None
                                    }
                                }
                                "entry" => {
                                    if let Some(bv) = base_val {
                                        let is_same = compare_strategy_call(user_val, bv);
                                        let is_strict_same =
                                            is_same && compare_strategy_call_strict(user_val, bv);
                                        Some(ExplicitParamDiff {
                                            key: key.into(),
                                            user_value: format_eval_val(user_val),
                                            auto_value: base_field
                                                .map(|f| f.value.clone())
                                                .unwrap_or_else(|| format_eval_val(bv)),
                                            delta_pct: None,
                                            verdict: if is_same { "same" } else { "custom" }.into(),
                                            source_origin,
                                            reason: format!(
                                                "{mat_label} · {tool_tag} · clearance-sized entry ramp"
                                            ),
                                            cleanable: ast_cleanable_ok && is_strict_same,
                                        })
                                    } else if op.kind == "pocket"
                                        && baseline_op.is_some_and(|bop| {
                                            baseline_setup.is_some_and(|st| {
                                                crate::adaptive_mill::is_geom_open_pocket(
                                                    &baseline_prog,
                                                    st,
                                                    bop,
                                                    tdia,
                                                )
                                            })
                                        })
                                    {
                                        Some(ExplicitParamDiff {
                                            key: key.into(),
                                            user_value: format_eval_val(user_val),
                                            auto_value: "open-air".into(),
                                            delta_pct: None,
                                            verdict: "custom".into(),
                                            source_origin,
                                            reason: format!(
                                                "{mat_label} · {tool_tag} · open pocket enters from open air (no helical ramp needed)"
                                            ),
                                            cleanable: false,
                                        })
                                    } else {
                                        None
                                    }
                                }
                                "lead_in" => base_val.map(|bv| {
                                    let is_same = compare_strategy_call(user_val, bv);
                                    let is_strict_same =
                                        is_same && compare_strategy_call_strict(user_val, bv);
                                    ExplicitParamDiff {
                                        key: key.into(),
                                        user_value: format_eval_val(user_val),
                                        auto_value: base_field
                                            .map(|f| f.value.clone())
                                            .unwrap_or_else(|| format_eval_val(bv)),
                                        delta_pct: None,
                                        verdict: if is_same { "same" } else { "custom" }.into(),
                                        source_origin,
                                        reason: format!(
                                            "{tool_tag} · tangent arc lead-in sized to contour clearance"
                                        ),
                                        cleanable: ast_cleanable_ok && is_strict_same,
                                    }
                                }),
                                "leave_wall" | "leave_floor" => {
                                    let user_mm = user_val.as_qty().map(|q| q.value);
                                    let inherited = if op.kind == "rest_pocket" {
                                        prior_leaves.and_then(|(lw, lf)| {
                                            if key == "leave_wall" { lw } else { lf }
                                        })
                                    } else {
                                        None
                                    };
                                    let auto_mm = inherited.unwrap_or(0.0);
                                    let has_leave_stock = op.fields.contains_key("leave_stock");
                                    user_mm.and_then(|u| {
                                        // Intentional non-zero wall/floor allowance (when not
                                        // inheriting a prior pocket allowance on `rest_pocket`) is
                                        // process intent (stock left for a finishing pass), NOT an
                                        // override against Auto's 0mm default. Never emit an
                                        // ExplicitParamDiff suggesting Auto wants 0mm.
                                        if inherited.is_none()
                                            && auto_mm.abs() < 1e-9
                                            && u.abs() >= 1e-9
                                        {
                                            return None;
                                        }
                                        let (delta_pct, verdict) = if auto_mm.abs() < 1e-9 {
                                            if u.abs() < 1e-9 {
                                                (Some(0.0), "same".to_string())
                                            } else {
                                                (None, "custom".to_string())
                                            }
                                        } else {
                                            // Larger leave stock = more conservative
                                            numeric_diff_verdict(u, auto_mm, true)
                                        };
                                        let reason = if inherited.is_some() {
                                            format!(
                                                "inherited {}mm from prior pocket on '{}'",
                                                fmt_trim(auto_mm),
                                                contour_name.as_deref().unwrap_or("")
                                            )
                                        } else {
                                            "ClearNC default stock allowance (0mm)".into()
                                        };
                                        let cleanable = ast_cleanable_ok
                                            && verdict == "same"
                                            && !has_leave_stock
                                            && strict_numeric_equiv(u, auto_mm)
                                            && (op.kind != "rest_pocket" || inherited.is_some());
                                        Some(ExplicitParamDiff {
                                            key: key.into(),
                                            user_value: format_eval_val(user_val),
                                            auto_value: format!("{}mm", fmt_trim(auto_mm)),
                                            delta_pct,
                                            verdict,
                                            source_origin,
                                            reason,
                                            cleanable,
                                        })
                                    })
                                }
                                "comp_mode" => {
                                    let tool_cm = tool_map
                                        .get("comp_mode")
                                        .and_then(EvalVal::as_str)
                                        .map(normalize_comp_mode);
                                    let auto_cm = tool_cm.unwrap_or("cam");
                                    let user_raw = user_val
                                        .as_str()
                                        .map(str::to_string)
                                        .unwrap_or_else(|| format_eval_val(user_val));
                                    let user_norm = normalize_comp_mode(&user_raw);
                                    let is_same = user_norm == auto_cm;
                                    let reason = if tool_cm.is_some() {
                                        format!("tool '{tool_name}' default comp_mode ({auto_cm})")
                                    } else {
                                        "ClearNC default cutter comp (cam)".into()
                                    };
                                    Some(ExplicitParamDiff {
                                        key: key.into(),
                                        user_value: user_raw,
                                        auto_value: auto_cm.into(),
                                        delta_pct: None,
                                        verdict: if is_same { "same" } else { "custom" }.into(),
                                        source_origin,
                                        reason,
                                        // Shop-floor G41/G42 cutter compensation is NEVER auto-stripped!
                                        cleanable: false,
                                    })
                                }
                                "cut_direction" => {
                                    let auto_cd = setup_cut_dir
                                        .as_deref()
                                        .unwrap_or("climb")
                                        .to_ascii_lowercase();
                                    let user_raw = user_val
                                        .as_str()
                                        .map(str::to_string)
                                        .unwrap_or_else(|| format_eval_val(user_val));
                                    let is_same = user_raw.eq_ignore_ascii_case(&auto_cd);
                                    let reason = if setup_cut_dir.is_some() {
                                        format!("setup safety default ({auto_cd})")
                                    } else {
                                        "ClearNC default milling direction (climb)".into()
                                    };
                                    Some(ExplicitParamDiff {
                                        key: key.into(),
                                        user_value: user_raw,
                                        auto_value: auto_cd,
                                        delta_pct: None,
                                        verdict: if is_same { "same" } else { "custom" }.into(),
                                        source_origin,
                                        reason,
                                        cleanable: ast_cleanable_ok && is_same,
                                    })
                                }
                                "coolant" => base_val.map(|bv| {
                                    let auto_c = bv
                                        .as_str()
                                        .map(normalize_coolant)
                                        .unwrap_or("flood");
                                    let user_raw = user_val
                                        .as_str()
                                        .map(str::to_string)
                                        .unwrap_or_else(|| format_eval_val(user_val));
                                    let is_same = normalize_coolant(&user_raw) == auto_c;
                                    ExplicitParamDiff {
                                        key: key.into(),
                                        user_value: user_raw,
                                        auto_value: auto_c.into(),
                                        delta_pct: None,
                                        verdict: if is_same { "same" } else { "custom" }.into(),
                                        source_origin,
                                        reason: format!("default coolant for {mat_label}"),
                                        cleanable: ast_cleanable_ok && is_same,
                                    }
                                }),
                                "passes" => base_val.and_then(|bv| {
                                    let auto_n = bv.as_qty()?.value;
                                    let user_n = user_val.as_qty()?.value;
                                    // More thread-mill passes = lighter per pass = conservative
                                    let (delta_pct, verdict) =
                                        numeric_diff_verdict(user_n, auto_n, true);
                                    let exact_int = (user_n - auto_n).abs() <= 1e-9
                                        && user_n.round() == auto_n.round();
                                    Some(ExplicitParamDiff {
                                        key: key.into(),
                                        user_value: format_eval_val(user_val),
                                        auto_value: base_field
                                            .map(|f| f.value.clone())
                                            .unwrap_or_else(|| format_eval_val(bv)),
                                        delta_pct,
                                        verdict,
                                        source_origin,
                                        reason: format!(
                                            "{mat_label} · {tool_tag} · radial thread-mill pass count"
                                        ),
                                        cleanable: ast_cleanable_ok && exact_int,
                                    })
                                }),
                                "spring_pass" => base_val.and_then(|bv| {
                                    let auto_b = bv.as_bool()?;
                                    let user_b = user_val.as_bool()?;
                                    let is_same = user_b == auto_b;
                                    Some(ExplicitParamDiff {
                                        key: key.into(),
                                        user_value: user_b.to_string(),
                                        auto_value: auto_b.to_string(),
                                        delta_pct: None,
                                        verdict: if is_same { "same" } else { "custom" }.into(),
                                        source_origin,
                                        reason: format!(
                                            "{mat_label} · deflection relief spring pass"
                                        ),
                                        cleanable: ast_cleanable_ok && is_same,
                                    })
                                }),
                                _ => None,
                            };

                            if let Some(diff) = diff_opt {
                                explicit_diffs.push(diff);
                            }
                        }
                    }

                    // Update prior pocket leave tracking for subsequent `rest_pocket` ops.
                    if matches!(op.kind.as_str(), "pocket" | "rest_pocket") {
                        if let Some(cn) = contour_name {
                            prior_pocket_leaves.insert(
                                (wp_key, cn),
                                (
                                    q_val(op.fields.get("leave_wall"), &[Dimension::Length]),
                                    q_val(op.fields.get("leave_floor"), &[Dimension::Length]),
                                ),
                            );
                        }
                    }
                } else if is_turn {
                    if let Some(tool_map) = tool {
                        let nose_rad = resolve_turning_nose_rad(tool_map, &op.kind);
                        let tdia = resolve_tool_dia(tool_map, op);
                        let ref_dia = turning_ref_dia(
                            &op.kind,
                            op,
                            tool_map,
                            &prog_before_auto.profiles,
                            &turned_od_profiles,
                            stock_dia,
                            tdia,
                        );
                        let tool_tag = format_turning_tool_tag(tool_map, &op.kind, nose_rad, tdia);
                        let user_or_base_rpm = op
                            .fields
                            .get("speed")
                            .or_else(|| baseline_op.and_then(|b| b.fields.get("speed")))
                            .and_then(EvalVal::as_qty)
                            .map(|q| match q.dimension {
                                Dimension::SpindleSpeed => q.value.max(1.0),
                                Dimension::SurfaceSpeed => {
                                    ((1000.0 * q.value.max(0.1)) / (PI * ref_dia.max(1.0)))
                                        .min(setup_max_rpm)
                                }
                                _ => 1000.0,
                            })
                            .unwrap_or(1000.0);

                        for &key in TURNING_AUDIT_KEYS {
                            let Some(user_val) = op.fields.get(key) else {
                                continue;
                            };
                            let source_origin = resolve_origin(key);
                            let ast_cleanable_ok = key_ast_cleanable_ok(key, &source_origin);
                            let base_lookup_key = match key {
                                "depth_of_cut" => "doc",
                                "leave_x" => "leave_dia",
                                other => other,
                            };
                            let base_val =
                                baseline_op.and_then(|b| b.fields.get(base_lookup_key));
                            let base_field = baseline_bop.and_then(|b| {
                                b.fields.iter().find(|f| f.field == base_lookup_key)
                            });

                            let diff_opt = match key {
                                "speed" => base_val.and_then(|bv| {
                                    let bq = bv.as_qty()?;
                                    let uq = user_val.as_qty()?;
                                    let (u_num, a_num) = match (uq.dimension, bq.dimension) {
                                        (a, b) if a == b => (uq.value, bq.value),
                                        (Dimension::SpindleSpeed, Dimension::SurfaceSpeed) => (
                                            (PI * ref_dia.max(1.0) * uq.value) / 1000.0,
                                            bq.value,
                                        ),
                                        (Dimension::SurfaceSpeed, Dimension::SpindleSpeed) => (
                                            ((1000.0 * uq.value) / (PI * ref_dia.max(1.0)))
                                                .min(setup_max_rpm),
                                            bq.value,
                                        ),
                                        _ => return None,
                                    };
                                    let (delta_pct, verdict) =
                                        numeric_diff_verdict(u_num, a_num, false);
                                    let base_reason = base_field
                                        .map(|f| f.reason.as_str())
                                        .unwrap_or("balanced cutting speed");
                                    let cleanable = ast_cleanable_ok
                                        && verdict == "same"
                                        && uq.dimension == bq.dimension
                                        && strict_numeric_equiv(u_num, a_num);
                                    Some(ExplicitParamDiff {
                                        key: key.into(),
                                        user_value: format_eval_val(user_val),
                                        auto_value: base_field
                                            .map(|f| f.value.clone())
                                            .unwrap_or_else(|| format_eval_val(bv)),
                                        delta_pct,
                                        verdict,
                                        source_origin,
                                        reason: format!("{mat_label} · {tool_tag} · {base_reason}"),
                                        cleanable,
                                    })
                                }),
                                "feed" => base_val.and_then(|bv| {
                                    let bq = bv.as_qty()?;
                                    let uq = user_val.as_qty()?;
                                    let (u_num, a_num) = match (uq.dimension, bq.dimension) {
                                        (a, b) if a == b => (uq.value, bq.value),
                                        (Dimension::FeedPerMin, Dimension::FeedPerRev) => {
                                            (uq.value / user_or_base_rpm.max(1.0), bq.value)
                                        }
                                        (Dimension::FeedPerRev, Dimension::FeedPerMin) => {
                                            (uq.value * user_or_base_rpm.max(1.0), bq.value)
                                        }
                                        _ => return None,
                                    };
                                    let (delta_pct, verdict) =
                                        numeric_diff_verdict(u_num, a_num, false);
                                    let base_reason = base_field
                                        .map(|f| f.reason.as_str())
                                        .unwrap_or("balanced turning feed");
                                    let cleanable = ast_cleanable_ok
                                        && verdict == "same"
                                        && uq.dimension == bq.dimension
                                        && strict_numeric_equiv(u_num, a_num);
                                    Some(ExplicitParamDiff {
                                        key: key.into(),
                                        user_value: format_eval_val(user_val),
                                        auto_value: base_field
                                            .map(|f| f.value.clone())
                                            .unwrap_or_else(|| format_eval_val(bv)),
                                        delta_pct,
                                        verdict,
                                        source_origin,
                                        reason: format!("{mat_label} · {tool_tag} · {base_reason}"),
                                        cleanable,
                                    })
                                }),
                                "doc" | "depth_of_cut" | "peck" | "first_pass" | "min_pass"
                                | "sync_rpm" => base_val.and_then(|bv| {
                                    let bq = bv.as_qty()?;
                                    let uq = user_val.as_qty()?;
                                    let auto_v = bq.value;
                                    let user_v = uq.value;
                                    let (delta_pct, verdict) =
                                        numeric_diff_verdict(user_v, auto_v, false);
                                    let base_reason = base_field
                                        .map(|f| f.reason.as_str())
                                        .unwrap_or("physics-coupled turning parameter");
                                    let face_passes_ok = if matches!(key, "doc" | "depth_of_cut") {
                                        compute_turning_face_passes(resolved_op, user_v)
                                            == compute_turning_face_passes(resolved_op, auto_v)
                                    } else {
                                        true
                                    };
                                    let cleanable = ast_cleanable_ok
                                        && verdict == "same"
                                        && uq.dimension == bq.dimension
                                        && strict_numeric_equiv(user_v, auto_v)
                                        && face_passes_ok;
                                    Some(ExplicitParamDiff {
                                        key: key.into(),
                                        user_value: format_eval_val(user_val),
                                        auto_value: base_field
                                            .map(|f| f.value.clone())
                                            .unwrap_or_else(|| format_eval_val(bv)),
                                        delta_pct,
                                        verdict,
                                        source_origin,
                                        reason: format!("{mat_label} · {tool_tag} · {base_reason}"),
                                        cleanable,
                                    })
                                }),
                                "leave_dia" | "leave_x" | "leave_z" | "finish_allowance"
                                | "spring_passes" | "run_in" | "slow_feed_below" => {
                                    base_val.and_then(|bv| {
                                        let bq = bv.as_qty()?;
                                        let uq = user_val.as_qty()?;
                                        let auto_v = bq.value;
                                        let user_v = uq.value;
                                        // Higher stock allowance / spring passes / run_in / slow_feed_below = conservative
                                        let (delta_pct, verdict) =
                                            numeric_diff_verdict(user_v, auto_v, true);
                                        let base_reason = base_field
                                            .map(|f| f.reason.as_str())
                                            .unwrap_or("standard turning allowance/safety schedule");
                                        let value_ok = if key == "spring_passes" {
                                            (user_v - auto_v).abs() <= 1e-9
                                                && user_v.round() == auto_v.round()
                                        } else {
                                            strict_numeric_equiv(user_v, auto_v)
                                        };
                                        let cleanable = ast_cleanable_ok
                                            && verdict == "same"
                                            && uq.dimension == bq.dimension
                                            && value_ok;
                                        Some(ExplicitParamDiff {
                                            key: key.into(),
                                            user_value: format_eval_val(user_val),
                                            auto_value: base_field
                                                .map(|f| f.value.clone())
                                                .unwrap_or_else(|| format_eval_val(bv)),
                                            delta_pct,
                                            verdict,
                                            source_origin,
                                            reason: format!(
                                                "{mat_label} · {tool_tag} · {base_reason}"
                                            ),
                                            cleanable,
                                        })
                                    })
                                }
                                "infeed" => base_val.map(|bv| {
                                    let auto_s = bv.as_str().unwrap_or("flank_29deg");
                                    let user_s = user_val
                                        .as_str()
                                        .map(str::to_string)
                                        .unwrap_or_else(|| format_eval_val(user_val));
                                    let is_same = user_s.eq_ignore_ascii_case(auto_s);
                                    ExplicitParamDiff {
                                        key: key.into(),
                                        user_value: user_s,
                                        auto_value: auto_s.into(),
                                        delta_pct: None,
                                        verdict: if is_same { "same" } else { "custom" }.into(),
                                        source_origin,
                                        reason: "modified flank infeed reduces radial tool pressure"
                                            .into(),
                                        cleanable: ast_cleanable_ok && is_same,
                                    }
                                }),
                                "coolant" => base_val.map(|bv| {
                                    let auto_c = bv
                                        .as_str()
                                        .map(normalize_coolant)
                                        .unwrap_or("flood");
                                    let user_raw = user_val
                                        .as_str()
                                        .map(str::to_string)
                                        .unwrap_or_else(|| format_eval_val(user_val));
                                    let is_same = normalize_coolant(&user_raw) == auto_c;
                                    ExplicitParamDiff {
                                        key: key.into(),
                                        user_value: user_raw,
                                        auto_value: auto_c.into(),
                                        delta_pct: None,
                                        verdict: if is_same { "same" } else { "custom" }.into(),
                                        source_origin,
                                        reason: format!("default turning coolant for {mat_label}"),
                                        cleanable: ast_cleanable_ok && is_same,
                                    }
                                }),
                                _ => None,
                            };

                            if let Some(diff) = diff_opt {
                                explicit_diffs.push(diff);
                            }
                        }
                    }

                    if matches!(op.kind.as_str(), "turn_rough" | "turn_finish") {
                        if let Some(pname) = op.fields.get("profile").and_then(EvalVal::as_str) {
                            if !turned_od_profiles.iter().any(|p| p == pname) {
                                turned_od_profiles.push(pname.to_string());
                            }
                        }
                    }
                }

                // 3c. Tally summary counters (`redundant_count` is tallied after closed-loop lockdown)
                audit.total_ops += 1;
                audit.auto_applied_count += auto_applied.len();
                for d in &explicit_diffs {
                    match d.verdict.as_str() {
                        "conservative" => audit.conservative_count += 1,
                        "aggressive" => audit.aggressive_count += 1,
                        "custom" => audit.custom_count += 1,
                        _ => {}
                    }
                }

                // 3d. Record op-level explicit cutting/strategy params for step-level boilerplate hints
                let group = step_groups
                    .entry((setup.index, step.index, op.kind.clone()))
                    .or_insert_with(|| StepGroupEntry {
                        setup_title: setup.title.clone(),
                        step_title: step.title.clone(),
                        op_kind: op.kind.clone(),
                        key_occurrences: BTreeMap::new(),
                    });
                for d in &explicit_diffs {
                    if d.source_origin == "op" {
                        group
                            .key_occurrences
                            .entry(d.key.clone())
                            .or_default()
                            .push((op.span.line, d.user_value.clone(), d.verdict.clone()));
                    }
                }

                let is_finishing = classify_is_finishing(&op.kind, resolved_op, is_mill);
                let resolved_recipe = Some(build_resolved_op_recipe(
                    &resolved_prog,
                    resolved_setup,
                    op,
                    resolved_op,
                    tool,
                    is_mill,
                    is_finishing,
                    env.work_hardening,
                    setup_max_rpm,
                    &resolve_origin,
                ));

                op_audit_locs.push(AuditOpLocation {
                    s_idx,
                    st_idx,
                    op_pos,
                    is_mill,
                    setup_max_rpm,
                    setup_cut_dir: setup_cut_dir.clone(),
                });
                op_audits.push(OpDefaultsAudit {
                    setup_index: setup.index,
                    setup_title: setup.title.clone(),
                    step_index: step.index,
                    step_title: step.title.clone(),
                    op_index: op.op_index,
                    op_kind: op.kind.clone(),
                    source_line: op.span.line,
                    tool_name,
                    auto_applied,
                    explicit_diffs,
                    is_finishing,
                    resolved_recipe,
                });
            }
        }
    }

    // 3e. Closed-loop zero-drift shadow verification & shared `source_line` intersection.
    // Guarantees that stripping all `cleanable == true` keys and re-running `apply_auto_params`
    // yields identical resolved fields, Z-levels, engagement/RCT regimes, and `<= 0.5%` drift.
    verify_and_lockdown_cleanable(
        prog_before_auto,
        &resolved_prog,
        machine,
        env.work_hardening,
        &op_audit_locs,
        &mut op_audits,
    );

    audit.redundant_count = op_audits
        .iter()
        .flat_map(|o| o.explicit_diffs.iter())
        .filter(|d| d.cleanable)
        .count();

    // 4. Synthesize step-level boilerplate suggestions (>= 3 distinct source lines repeating identical key: value)
    let mut step_suggestions: Vec<StepDefaultsSuggestion> = Vec::new();
    for group in step_groups.into_values() {
        let mut repeated_keys: Vec<String> = Vec::new();
        let mut all_lines: BTreeSet<usize> = BTreeSet::new();
        let mut max_repeat: usize = 0;
        let mut any_same = false;
        let mut all_same = true;

        // Preserve canonical key ordering across milling + turning keys
        let ordered_keys: Vec<String> = MILLING_AUDIT_KEYS
            .iter()
            .chain(TURNING_AUDIT_KEYS.iter())
            .copied()
            .fold(Vec::new(), |mut acc, k| {
                if !acc.iter().any(|x| x == k) && group.key_occurrences.contains_key(k) {
                    acc.push(k.to_string());
                }
                acc
            });

        for key in ordered_keys {
            let Some(entries) = group.key_occurrences.get(&key) else {
                continue;
            };
            // Count distinct source lines per identical value so loops / multi-contour lists don't false-trigger.
            let mut val_lines: BTreeMap<&str, (BTreeSet<usize>, bool)> = BTreeMap::new();
            for (line, val, verdict) in entries {
                let rec = val_lines
                    .entry(val.as_str())
                    .or_insert_with(|| (BTreeSet::new(), true));
                rec.0.insert(*line);
                if verdict != "same" {
                    rec.1 = false;
                }
            }
            if let Some((_, (lines, is_all_same_val))) = val_lines
                .into_iter()
                .filter(|(_, (ls, _))| ls.len() >= 3)
                .max_by_key(|(_, (ls, _))| ls.len())
            {
                max_repeat = max_repeat.max(lines.len());
                all_lines.extend(lines);
                if is_all_same_val {
                    any_same = true;
                } else {
                    all_same = false;
                }
                repeated_keys.push(key);
            }
        }

        if !repeated_keys.is_empty() && max_repeat >= 3 {
            let keys_csv = repeated_keys.join(", ");
            let tail = if all_same && any_same {
                "all match ClearNC Auto defaults and can be omitted"
            } else if any_same {
                "can move to step defaults or omit matching Auto defaults"
            } else {
                "can move to a step defaults { ... } block"
            };
            let message = format!(
                "{max_repeat} {} ops repeat {keys_csv} — {tail}",
                group.op_kind
            );
            step_suggestions.push(StepDefaultsSuggestion {
                setup_title: group.setup_title,
                step_title: group.step_title,
                op_kind: group.op_kind,
                repeat_count: max_repeat,
                keys: repeated_keys,
                source_lines: all_lines.into_iter().collect(),
                message,
            });
        }
    }

    audit.ops = op_audits;
    audit.step_suggestions = step_suggestions;
    audit
}

fn classify_is_finishing(op_kind: &str, resolved_op: &ExpandedOp, is_mill: bool) -> bool {
    let leave_wall =
        q_val(resolved_op.fields.get("leave_wall"), &[Dimension::Length]).unwrap_or(0.0);
    let leave_floor =
        q_val(resolved_op.fields.get("leave_floor"), &[Dimension::Length]).unwrap_or(0.0);
    let leave_dia = q_val(resolved_op.fields.get("leave_dia"), &[Dimension::Length])
        .or_else(|| q_val(resolved_op.fields.get("leave_x"), &[Dimension::Length]))
        .unwrap_or(0.0);
    let leave_z = q_val(resolved_op.fields.get("leave_z"), &[Dimension::Length]).unwrap_or(0.0);

    if is_mill {
        match op_kind {
            "profile_outside" | "profile_inside" | "contour" | "profile" => {
                leave_wall <= 1e-3 && leave_floor <= 1e-3
            }
            "surface_finish" | "chamfer" | "edge_break" | "engrave" | "ream" | "tap"
            | "thread_mill" => true,
            "bore" => leave_wall <= 1e-3,
            "face_mill" => {
                let span = match (
                    q_val(resolved_op.fields.get("from_z"), &[Dimension::Length]),
                    q_val(resolved_op.fields.get("to_z"), &[Dimension::Length]),
                ) {
                    (Some(fz), Some(tz)) => Some((fz - tz).abs()),
                    _ => None,
                };
                leave_floor <= 1e-3 && span.is_some_and(|s| s > 1e-4 && s <= 0.501)
            }
            _ => false,
        }
    } else {
        match op_kind {
            "turn_finish" | "bore_finish" | "thread" | "corner_break" | "ream" | "tap" => true,
            "face" | "back_face" => {
                let span = match (
                    q_val(resolved_op.fields.get("from_z"), &[Dimension::Length]),
                    q_val(resolved_op.fields.get("to_z"), &[Dimension::Length]),
                ) {
                    (Some(fz), Some(tz)) => Some((fz - tz).abs()),
                    _ => None,
                };
                leave_z <= 1e-3
                    && leave_dia <= 1e-3
                    && span.is_some_and(|s| s > 1e-4 && s <= 0.501)
            }
            _ => false,
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn build_resolved_op_recipe(
    resolved_prog: &ExpandedProgram,
    resolved_setup: Option<&crate::expander::ExpandedSetup>,
    user_op: &ExpandedOp,
    resolved_op: &ExpandedOp,
    tool: Option<&HashMap<String, EvalVal>>,
    is_mill: bool,
    is_finishing: bool,
    work_hardening: bool,
    setup_max_rpm: f64,
    resolve_origin: &dyn Fn(&str) -> String,
) -> ResolvedOpRecipe {
    let origin_for = |key: &str| -> (String, bool) {
        if !user_op.fields.contains_key(key) {
            return ("auto".to_string(), false);
        }
        match resolve_origin(key).as_str() {
            "step_default" => ("step_default".to_string(), false),
            "setup_default" => ("program_default".to_string(), false),
            _ => ("manual".to_string(), true),
        }
    };

    let mut params: Vec<ResolvedRecipeParam> = Vec::new();
    let mut rct_active = false;
    let mut rct_factor: Option<f64> = None;
    let mut z_levels: Option<u32> = None;

    if is_mill {
        let kind = resolved_op.kind.as_str();
        let tdia = tool.map(|t| resolve_tool_dia(t, resolved_op)).unwrap_or(10.0);

        let (adaptive_cfg, is_open_pocket_recipe) = if kind == "pocket" {
            tool.map(|tool_map| {
                let (cfg, is_open, _) = resolve_pocket_adaptive_cfg(
                    resolved_prog,
                    resolved_setup,
                    resolved_op,
                    tool_map,
                    work_hardening,
                    setup_max_rpm,
                );
                (cfg, is_open)
            })
            .unwrap_or((None, false))
        } else {
            (None, false)
        };

        let hem_fm_cfg = if kind == "face_mill" {
            tool.and_then(|tool_map| {
                resolve_face_mill_hem_cfg(resolved_prog, resolved_op, tool_map, setup_max_rpm)
            })
        } else {
            None
        };

        let hem_prof_cfg = if kind == "profile_outside" {
            tool.and_then(|tool_map| {
                resolve_profile_outside_hem_cfg(
                    resolved_prog,
                    resolved_setup,
                    resolved_op,
                    tool_map,
                    setup_max_rpm,
                )
            })
        } else {
            None
        };

        if let Some(ref cfg) = adaptive_cfg {
            if cfg.chip_thinning && cfg.rct_factor > 1.01 {
                rct_active = true;
                rct_factor = Some(round2(cfg.rct_factor));
            }
        } else if let Some(ref cfg) = hem_fm_cfg {
            if cfg.rct_factor > 1.01 {
                rct_active = true;
                rct_factor = Some(round2(cfg.rct_factor));
            }
        } else if let Some(ref cfg) = hem_prof_cfg {
            if cfg.chip_thinning && cfg.rct_factor > 1.01 {
                rct_active = true;
                rct_factor = Some(round2(cfg.rct_factor));
            }
        }

        let strategy = match kind {
            "pocket" => {
                if let Some(ref cfg) = adaptive_cfg {
                    let is_hem = matches!(
                        cfg.strategy,
                        crate::adaptive_mill::PocketStrategy::Hem
                            | crate::adaptive_mill::PocketStrategy::Trochoidal
                    ) || cfg.effective_ae_mm <= tdia * 0.20 + 1e-6;
                    if is_hem && rct_active {
                        "HEM Adaptive + RCT".to_string()
                    } else if is_hem {
                        "HEM Adaptive".to_string()
                    } else if rct_active {
                        "Adaptive Pocket + RCT".to_string()
                    } else {
                        "Adaptive Pocket".to_string()
                    }
                } else {
                    "Conventional Pocket".to_string()
                }
            }
            "rest_pocket" => "Rest Pocket".to_string(),
            "face_mill" => {
                if hem_fm_cfg.is_some() {
                    if rct_active {
                        "HEM Side-Facing + RCT".to_string()
                    } else {
                        "HEM Side-Facing".to_string()
                    }
                } else if is_finishing {
                    "Face Finish".to_string()
                } else {
                    "Face Mill".to_string()
                }
            }
            "profile_outside" => {
                if hem_prof_cfg.is_some() {
                    if rct_active {
                        "HEM Outside Peel + RCT".to_string()
                    } else {
                        "HEM Outside Peel".to_string()
                    }
                } else if is_finishing {
                    "Profile Finish".to_string()
                } else {
                    "Profile Rough".to_string()
                }
            }
            "profile_inside" | "contour" | "profile" => {
                if is_finishing {
                    "Profile Finish".to_string()
                } else {
                    "Profile Rough".to_string()
                }
            }
            "surface_finish" => "Surface Finish".to_string(),
            "level_rough" => "3D Level Rough".to_string(),
            "slot" | "keyway" => "Slot Mill".to_string(),
            "drill" | "cross_drill" | "axial_drill" => {
                if resolved_op.fields.contains_key("peck") {
                    "Peck Drill".to_string()
                } else {
                    "Drill".to_string()
                }
            }
            "spot_drill" | "center_drill" => "Spot Drill".to_string(),
            "countersink" => "Countersink".to_string(),
            "ream" => "Ream".to_string(),
            "bore" => "Bore".to_string(),
            "tap" => "Tap".to_string(),
            "thread_mill" => "Thread Mill".to_string(),
            "chamfer" | "edge_break" => "Chamfer".to_string(),
            "engrave" => "Engrave".to_string(),
            other => other.replace('_', " "),
        };

        // Compute effective Z-level count when step_down applies
        if let Some(sd) = q_val(resolved_op.fields.get("step_down"), &[Dimension::Length])
            .filter(|&v| v > 1e-4)
        {
            z_levels = compute_milling_z_levels(resolved_op, sd);
        }

        // Ordered effective cutting parameters
        if let Some(v) = resolved_op.fields.get("speed") {
            let (origin, inline_removable) = origin_for("speed");
            params.push(ResolvedRecipeParam {
                key: "speed".into(),
                label: "Speed".into(),
                value: format_eval_val(v),
                effective_value: None,
                origin,
                inline_removable,
            });
        }
        if let Some(v) = resolved_op.fields.get("feed") {
            let (origin, inline_removable) = origin_for("feed");
            let effective_value = adaptive_cfg
                .as_ref()
                .filter(|c| c.chip_thinning && c.rct_factor > 1.01)
                .map(|c| format!("{:.0} mm/min", c.linear_cut_feed))
                .or_else(|| {
                    hem_fm_cfg
                        .as_ref()
                        .filter(|c| c.rct_factor > 1.01)
                        .map(|c| format!("{:.0} mm/min", c.linear_cut_feed))
                })
                .or_else(|| {
                    hem_prof_cfg
                        .as_ref()
                        .filter(|c| c.chip_thinning && c.rct_factor > 1.01)
                        .map(|c| format!("{:.0} mm/min", c.linear_cut_feed))
                });
            params.push(ResolvedRecipeParam {
                key: "feed".into(),
                label: "Feed".into(),
                value: format_eval_val(v),
                effective_value,
                origin,
                inline_removable,
            });
        }
        if let Some(v) = resolved_op.fields.get("step_over") {
            let (origin, inline_removable) = origin_for("step_over");
            let formatted = match v.as_qty() {
                Some(q) if q.dimension == Dimension::Percent => {
                    let ae_mm = tdia * (q.value / 100.0);
                    format!("{:.0}% ({} mm)", q.value, fmt_trim(ae_mm))
                }
                Some(q) if q.dimension == Dimension::Length => {
                    let pct = (q.value / tdia.max(0.5)) * 100.0;
                    format!("{:.0}% ({} mm)", pct, fmt_trim(q.value))
                }
                _ => format_eval_val(v),
            };
            params.push(ResolvedRecipeParam {
                key: "step_over".into(),
                label: "Step-over".into(),
                value: formatted,
                effective_value: None,
                origin,
                inline_removable,
            });
        } else if kind == "pocket" {
            let ae_mm = adaptive_cfg
                .as_ref()
                .map(|c| c.effective_ae_mm)
                .unwrap_or(tdia * 0.50);
            let pct = (ae_mm / tdia.max(0.5)) * 100.0;
            params.push(ResolvedRecipeParam {
                key: "step_over".into(),
                label: "Step-over".into(),
                value: format!("{:.0}% ({} mm)", pct.round(), fmt_trim(ae_mm)),
                effective_value: None,
                origin: "auto".into(),
                inline_removable: false,
            });
        }
        if let Some(v) = resolved_op.fields.get("step_down") {
            let (origin, inline_removable) = origin_for("step_down");
            let formatted = v
                .as_qty()
                .map(|q| format!("{:.2} mm", q.value))
                .unwrap_or_else(|| format_eval_val(v));
            params.push(ResolvedRecipeParam {
                key: "step_down".into(),
                label: "Step-down".into(),
                value: formatted,
                effective_value: None,
                origin,
                inline_removable,
            });
        }
        if let Some(v) = resolved_op.fields.get("peck") {
            let (origin, inline_removable) = origin_for("peck");
            let formatted = v
                .as_qty()
                .map(|q| format!("{:.2} mm", q.value))
                .unwrap_or_else(|| format_eval_val(v));
            params.push(ResolvedRecipeParam {
                key: "peck".into(),
                label: "Peck".into(),
                value: formatted,
                effective_value: None,
                origin,
                inline_removable,
            });
        }
        if let Some(v) = resolved_op.fields.get("entry") {
            let (origin, inline_removable) = origin_for("entry");
            params.push(ResolvedRecipeParam {
                key: "entry".into(),
                label: "Entry".into(),
                value: format_eval_val(v),
                effective_value: None,
                origin,
                inline_removable,
            });
        } else if kind == "pocket" && is_open_pocket_recipe {
            params.push(ResolvedRecipeParam {
                key: "entry".into(),
                label: "Entry".into(),
                value: "open-air".into(),
                effective_value: None,
                origin: "auto".into(),
                inline_removable: false,
            });
        }
        if let Some(v) = user_op.fields.get("strategy") {
            let (origin, inline_removable) = origin_for("strategy");
            params.push(ResolvedRecipeParam {
                key: "strategy".into(),
                label: "Strategy".into(),
                value: format_eval_val(v),
                effective_value: None,
                origin,
                inline_removable,
            });
        }

        ResolvedOpRecipe {
            strategy,
            rct_active,
            rct_factor,
            z_levels,
            params,
        }
    } else {
        let strategy = match resolved_op.kind.as_str() {
            "face" | "back_face" => {
                if is_finishing {
                    "Face Finish".to_string()
                } else {
                    "Face Rough".to_string()
                }
            }
            "turn_rough" => "Turn Rough".to_string(),
            "turn_finish" => "Turn Finish".to_string(),
            "bore_rough" => "ID Rough".to_string(),
            "bore_finish" => "ID Finish".to_string(),
            "groove" => "Groove".to_string(),
            "thread" => "Thread".to_string(),
            "part_off" | "part_transfer" => "Part Off".to_string(),
            "corner_break" => "Corner Break".to_string(),
            "center_drill" => "Spot Drill".to_string(),
            "drill" => {
                if resolved_op.fields.contains_key("peck") {
                    "Peck Drill".to_string()
                } else {
                    "Drill".to_string()
                }
            }
            "ream" => "Ream".to_string(),
            "tap" => "Tap".to_string(),
            other => other.replace('_', " "),
        };

        if let Some(v) = resolved_op.fields.get("speed") {
            let (origin, inline_removable) = origin_for("speed");
            params.push(ResolvedRecipeParam {
                key: "speed".into(),
                label: "Speed".into(),
                value: format_eval_val(v),
                effective_value: None,
                origin,
                inline_removable,
            });
        }
        if let Some(v) = resolved_op.fields.get("feed") {
            let (origin, inline_removable) = origin_for("feed");
            params.push(ResolvedRecipeParam {
                key: "feed".into(),
                label: "Feed".into(),
                value: format_eval_val(v),
                effective_value: None,
                origin,
                inline_removable,
            });
        }
        let doc_key = if user_op.fields.contains_key("depth_of_cut") {
            Some("depth_of_cut")
        } else if resolved_op.fields.contains_key("doc") {
            Some("doc")
        } else if resolved_op.fields.contains_key("depth_of_cut") {
            Some("depth_of_cut")
        } else {
            None
        };
        if let Some(dk) = doc_key {
            if let Some(v) = resolved_op.fields.get(dk) {
                let (origin, inline_removable) = origin_for(dk);
                let formatted = v
                    .as_qty()
                    .map(|q| format!("{:.2} mm", q.value))
                    .unwrap_or_else(|| format_eval_val(v));
                params.push(ResolvedRecipeParam {
                    key: dk.into(),
                    label: "Depth of cut".into(),
                    value: formatted,
                    effective_value: None,
                    origin,
                    inline_removable,
                });
            }
        }
        if let Some(v) = resolved_op.fields.get("peck") {
            let (origin, inline_removable) = origin_for("peck");
            let formatted = v
                .as_qty()
                .map(|q| format!("{:.2} mm", q.value))
                .unwrap_or_else(|| format_eval_val(v));
            params.push(ResolvedRecipeParam {
                key: "peck".into(),
                label: "Peck".into(),
                value: formatted,
                effective_value: None,
                origin,
                inline_removable,
            });
        }

        ResolvedOpRecipe {
            strategy,
            rct_active: false,
            rct_factor: None,
            z_levels: None,
            params,
        }
    }
}

fn strip_milling_step_down_only(prog: &mut ExpandedProgram) {
    let flavor = prog.flavor.clone();
    let tools = prog.tools.clone();
    for setup in &mut prog.setups {
        for step in &mut setup.steps {
            for op in &mut step.ops {
                let tool = op
                    .fields
                    .get("tool")
                    .and_then(EvalVal::as_str)
                    .and_then(|n| tools.get(n));
                if is_auto_milling_op(&flavor, op, tool) {
                    op.fields.remove("step_down");
                }
            }
        }
    }
}

fn strip_baseline_cutting_params(prog: &mut ExpandedProgram) {
    let flavor = prog.flavor.clone();
    let tools = prog.tools.clone();
    for setup in &mut prog.setups {
        let mut prior_contours: HashMap<(Option<String>, String), bool> = HashMap::new();
        for step in &mut setup.steps {
            for op in &mut step.ops {
                let tool_key = if op.kind == "part_transfer" {
                    "part_off_tool"
                } else {
                    "tool"
                };
                let tool = op
                    .fields
                    .get(tool_key)
                    .and_then(EvalVal::as_str)
                    .and_then(|n| tools.get(n));
                if is_auto_milling_op(&flavor, op, tool) {
                    let wp_key = op.work_plane.as_ref().map(|w| w.name.clone());
                    let cname = op
                        .fields
                        .get("boundary")
                        .or_else(|| op.fields.get("contour"))
                        .and_then(EvalVal::as_str)
                        .map(str::to_string);
                    for &k in MILLING_STRIP_KEYS {
                        op.fields.remove(k);
                    }
                    if op.kind == "rest_pocket" {
                        if cname
                            .as_ref()
                            .is_some_and(|cn| prior_contours.contains_key(&(wp_key.clone(), cn.clone())))
                        {
                            op.fields.remove("leave_wall");
                            op.fields.remove("leave_floor");
                        }
                    }
                    if matches!(op.kind.as_str(), "pocket" | "rest_pocket") {
                        if let Some(cn) = cname {
                            prior_contours.insert((wp_key, cn), true);
                        }
                    }
                } else if is_auto_turning_op(&flavor, op, tool) {
                    for &k in TURNING_STRIP_KEYS {
                        op.fields.remove(k);
                    }
                }
            }
        }
    }
}

#[derive(Debug, Clone)]
struct AuditOpLocation {
    s_idx: usize,
    st_idx: usize,
    op_pos: usize,
    is_mill: bool,
    setup_max_rpm: f64,
    setup_cut_dir: Option<String>,
}

#[derive(Debug, Default)]
struct OpVerifyFailure {
    /// Keys newly injected into `verify_op` that were NOT in `resolved_op`
    /// (typically a `wants_auto_secondary` `false -> true` flip).
    extra_keys: Vec<String>,
    /// Keys missing in `verify_op`, or whose value/dimension/Z-levels drifted > 0.5%.
    mismatched_keys: Vec<String>,
    /// Pocket adaptive/HEM/RCT regime or effective radial engagement drifted.
    regime_drift: bool,
}

impl OpVerifyFailure {
    fn is_empty(&self) -> bool {
        self.extra_keys.is_empty() && self.mismatched_keys.is_empty() && !self.regime_drift
    }
}

/// Strict relative tolerance (`<= 0.5%`) for zero-drift `cleanable` eligibility and shadow verification.
fn strict_numeric_equiv(a: f64, b: f64) -> bool {
    if b.abs() < 1e-9 {
        return a.abs() < 1e-9;
    }
    ((a - b).abs() / b.abs()) <= 0.005 + 1e-12
}

/// Compute exact discrete Z-level count `ceil(span / step_down)` for a milling operation.
fn compute_milling_z_levels(op: &ExpandedOp, step_down_mm: f64) -> Option<u32> {
    if step_down_mm <= 1e-4 {
        return None;
    }
    let span = if op.kind == "face_mill" {
        match (
            q_val(op.fields.get("from_z"), &[Dimension::Length]),
            q_val(op.fields.get("to_z"), &[Dimension::Length]),
        ) {
            (Some(fz), Some(tz)) => Some((fz - tz).abs()),
            _ => None,
        }
    } else {
        let lf = q_val(op.fields.get("leave_floor"), &[Dimension::Length]).unwrap_or(0.0);
        let zt = q_val(op.fields.get("z_top"), &[Dimension::Length]).unwrap_or(0.0);
        if let Some(zb) = q_val(op.fields.get("z_bottom"), &[Dimension::Length]) {
            Some((zt - (zb + lf)).abs())
        } else {
            q_val(op.fields.get("depth"), &[Dimension::Length]).map(|d| (d.abs() - lf).max(0.0))
        }
    };
    span.filter(|&v| v > 1e-4)
        .map(|s| ((s / step_down_mm) - 1e-6).ceil().max(1.0) as u32)
}

/// Compute exact discrete facing pass count `ceil(|from_z - to_z| / doc)` for turning face ops.
fn compute_turning_face_passes(op: &ExpandedOp, doc_mm: f64) -> Option<u32> {
    if doc_mm <= 1e-4 || !matches!(op.kind.as_str(), "face" | "back_face") {
        return None;
    }
    let fz = q_val(op.fields.get("from_z"), &[Dimension::Length])?;
    let tz = q_val(op.fields.get("to_z"), &[Dimension::Length])?;
    let span = (fz - tz).abs();
    if span > 1e-4 {
        Some(((span / doc_mm) - 1e-6).ceil().max(1.0) as u32)
    } else {
        None
    }
}

/// Resolve HEM Side-Facing configuration for a `face_mill` operation using the exact same
/// inputs as `compiler_mill3.rs` and `build_resolved_op_recipe`.
fn resolve_face_mill_hem_cfg(
    prog: &ExpandedProgram,
    op: &ExpandedOp,
    tool_map: &HashMap<String, EvalVal>,
    setup_max_rpm: f64,
) -> Option<crate::adaptive_mill::HemFaceMillConfig> {
    if op.kind != "face_mill" {
        return None;
    }
    let tdia = resolve_tool_dia(tool_map, op);
    let flutes = tool_map
        .get("flutes")
        .and_then(EvalVal::as_qty)
        .map(|q| q.value)
        .unwrap_or_else(|| turning_geom::default_milling_flutes(&op.kind))
        .max(1.0);
    let actual_rpm = op
        .fields
        .get("speed")
        .and_then(EvalVal::as_qty)
        .map(|q| match q.dimension {
            Dimension::SpindleSpeed => q.value.max(1.0),
            Dimension::SurfaceSpeed => {
                ((1000.0 * q.value.max(0.1)) / (PI * tdia.max(0.5))).min(setup_max_rpm)
            }
            _ => 1000.0,
        })
        .unwrap_or(1000.0);
    let nominal_feed = op
        .fields
        .get("feed")
        .and_then(EvalVal::as_qty)
        .map(|q| match q.dimension {
            Dimension::FeedPerMin => q.value,
            Dimension::FeedPerTooth => q.value * actual_rpm * flutes,
            Dimension::FeedPerRev => q.value * actual_rpm,
            _ => q.value,
        })
        .unwrap_or(400.0)
        .max(1.0);
    crate::adaptive_mill::resolve_hem_face_mill_config(
        prog,
        op,
        tool_map,
        nominal_feed,
        Some(actual_rpm),
    )
}

/// Resolve HEM Outside-In Peel configuration for a `profile_outside` operation using the exact
/// same inputs as `compiler_mill3.rs` and `build_resolved_op_recipe`.
fn resolve_profile_outside_hem_cfg(
    prog: &ExpandedProgram,
    setup: Option<&crate::expander::ExpandedSetup>,
    op: &ExpandedOp,
    tool_map: &HashMap<String, EvalVal>,
    setup_max_rpm: f64,
) -> Option<crate::adaptive_mill::HemProfileOutsideConfig> {
    if op.kind != "profile_outside" {
        return None;
    }
    let tdia = resolve_tool_dia(tool_map, op);
    let flutes = tool_map
        .get("flutes")
        .and_then(EvalVal::as_qty)
        .map(|q| q.value)
        .unwrap_or_else(|| turning_geom::default_milling_flutes(&op.kind))
        .max(1.0);
    let actual_rpm = op
        .fields
        .get("speed")
        .and_then(EvalVal::as_qty)
        .map(|q| match q.dimension {
            Dimension::SpindleSpeed => q.value.max(1.0),
            Dimension::SurfaceSpeed => {
                ((1000.0 * q.value.max(0.1)) / (PI * tdia.max(0.5))).min(setup_max_rpm)
            }
            _ => 1000.0,
        })
        .unwrap_or(1000.0);
    let nominal_feed = op
        .fields
        .get("feed")
        .and_then(EvalVal::as_qty)
        .map(|q| match q.dimension {
            Dimension::FeedPerMin => q.value,
            Dimension::FeedPerTooth => q.value * actual_rpm * flutes,
            Dimension::FeedPerRev => q.value * actual_rpm,
            _ => q.value,
        })
        .unwrap_or(400.0)
        .max(1.0);
    let prev_lw = setup.and_then(|st| {
        crate::adaptive_mill::prior_profile_outside_cleared_lw(st, op, None)
    });
    crate::adaptive_mill::resolve_hem_profile_outside_config(
        prog,
        setup,
        op,
        tool_map,
        nominal_feed,
        Some(actual_rpm),
        prev_lw,
    )
}

/// Resolve pocket `AdaptivePocketConfig` plus `(is_open, is_narrow_slot)` flags using the exact
/// same geometry & physics inputs as `adaptive_mill` and `build_resolved_op_recipe`.
fn resolve_pocket_adaptive_cfg(
    prog: &ExpandedProgram,
    setup: Option<&crate::expander::ExpandedSetup>,
    op: &ExpandedOp,
    tool_map: &HashMap<String, EvalVal>,
    work_hardening: bool,
    setup_max_rpm: f64,
) -> (Option<crate::adaptive_mill::AdaptivePocketConfig>, bool, bool) {
    if op.kind != "pocket" {
        return (None, false, false);
    }
    let tdia = resolve_tool_dia(tool_map, op);
    let flutes = tool_map
        .get("flutes")
        .and_then(EvalVal::as_qty)
        .map(|q| q.value)
        .unwrap_or_else(|| turning_geom::default_milling_flutes(&op.kind))
        .max(1.0);
    let actual_rpm = op
        .fields
        .get("speed")
        .and_then(EvalVal::as_qty)
        .map(|q| match q.dimension {
            Dimension::SpindleSpeed => q.value.max(1.0),
            Dimension::SurfaceSpeed => {
                ((1000.0 * q.value.max(0.1)) / (PI * tdia.max(0.5))).min(setup_max_rpm)
            }
            _ => 1000.0,
        })
        .unwrap_or(1000.0);
    let nominal_feed = op
        .fields
        .get("feed")
        .and_then(EvalVal::as_qty)
        .map(|q| match q.dimension {
            Dimension::FeedPerMin => q.value,
            Dimension::FeedPerRev => q.value * actual_rpm,
            Dimension::FeedPerTooth => q.value * actual_rpm * flutes,
            _ => q.value,
        })
        .unwrap_or(0.0);
    let is_open = setup.is_some_and(|st| {
        crate::adaptive_mill::is_geom_open_pocket(prog, st, op, tdia)
    });
    let full_slot_apex =
        !is_open && crate::adaptive_mill::pocket_incurs_full_slot_apex(prog, setup, op, tdia);
    let is_narrow_slot = work_hardening
        && !full_slot_apex
        && is_narrow_trochoidal_slot_eligible(op, &prog.contours, tdia);
    let plunge_feed = (nominal_feed * 3.5).round() / 10.0;
    let cfg = crate::adaptive_mill::resolve_adaptive_config(
        prog,
        op,
        tool_map,
        tdia,
        nominal_feed.max(1.0),
        plunge_feed.max(1.0),
        Some(actual_rpm),
        work_hardening,
        is_open,
        is_narrow_slot,
    );
    (cfg, is_open, is_narrow_slot)
}

/// Shared `source_line` INTERSECTION: when multiple expanded ops share `(source_line, op_kind)`
/// (loops, `contours: [...]`, `boundary: [...]`, macros), a key is `cleanable = true` ONLY IF
/// EVERY op sharing that `(source_line, op_kind)` has a diff for that key with `cleanable == true`.
fn intersect_shared_source_line_cleanable(op_audits: &mut [OpDefaultsAudit]) {
    let mut line_groups: HashMap<(usize, String), Vec<usize>> = HashMap::new();
    for (idx, op) in op_audits.iter().enumerate() {
        if op.source_line > 0 {
            line_groups
                .entry((op.source_line, op.op_kind.clone()))
                .or_default()
                .push(idx);
        }
    }
    for indices in line_groups.into_values() {
        if indices.len() <= 1 {
            continue;
        }
        let mut all_candidate_keys: HashSet<String> = HashSet::new();
        for &idx in &indices {
            for d in &op_audits[idx].explicit_diffs {
                if d.cleanable {
                    all_candidate_keys.insert(d.key.clone());
                }
            }
        }
        for key in all_candidate_keys {
            let cleanable_in_every_op = indices.iter().all(|&idx| {
                op_audits[idx]
                    .explicit_diffs
                    .iter()
                    .any(|d| d.key == key && d.cleanable)
            });
            if !cleanable_in_every_op {
                for &idx in &indices {
                    for d in &mut op_audits[idx].explicit_diffs {
                        if d.key == key {
                            d.cleanable = false;
                        }
                    }
                }
            }
        }
    }
}

fn canonical_field_key(key: &str, is_mill: bool) -> &str {
    if !is_mill {
        match key {
            "depth_of_cut" => "doc",
            "leave_x" => "leave_dia",
            other => other,
        }
    } else {
        key
    }
}

fn eval_vals_strictly_equiv(key: &str, v_val: &EvalVal, r_val: &EvalVal) -> bool {
    match (v_val, r_val) {
        (EvalVal::Qty(vq), EvalVal::Qty(rq)) => {
            if vq.dimension != rq.dimension {
                return false;
            }
            if matches!(key, "passes" | "spring_passes") {
                (vq.value - rq.value).abs() <= 1e-9 && vq.value.round() == rq.value.round()
            } else {
                strict_numeric_equiv(vq.value, rq.value)
            }
        }
        (EvalVal::Call { .. }, EvalVal::Call { .. }) => {
            compare_strategy_call_strict(v_val, r_val)
        }
        (EvalVal::Ident(vs) | EvalVal::Str(vs), EvalVal::Ident(rs) | EvalVal::Str(rs)) => {
            if key == "coolant" {
                normalize_coolant(vs) == normalize_coolant(rs)
            } else if key == "comp_mode" {
                normalize_comp_mode(vs) == normalize_comp_mode(rs)
            } else {
                vs.eq_ignore_ascii_case(rs)
            }
        }
        (EvalVal::Bool(vb), EvalVal::Bool(rb)) => vb == rb,
        _ => format_eval_val(v_val) == format_eval_val(r_val),
    }
}

#[allow(clippy::too_many_arguments)]
fn check_op_equivalence(
    verify_prog: &ExpandedProgram,
    resolved_prog: &ExpandedProgram,
    loc: &AuditOpLocation,
    work_hardening: bool,
) -> OpVerifyFailure {
    let mut fail = OpVerifyFailure::default();
    let Some(v_setup) = verify_prog.setups.get(loc.s_idx) else {
        fail.regime_drift = true;
        return fail;
    };
    let Some(r_setup) = resolved_prog.setups.get(loc.s_idx) else {
        fail.regime_drift = true;
        return fail;
    };
    let Some(v_op) = v_setup
        .steps
        .get(loc.st_idx)
        .and_then(|st| st.ops.get(loc.op_pos))
    else {
        fail.regime_drift = true;
        return fail;
    };
    let Some(r_op) = r_setup
        .steps
        .get(loc.st_idx)
        .and_then(|st| st.ops.get(loc.op_pos))
    else {
        fail.regime_drift = true;
        return fail;
    };

    // Build canonicalized field views (mapping turning aliases depth_of_cut -> doc, leave_x -> leave_dia,
    // and ignoring internal `_`-prefixed metadata flags like `_auto_z_top`).
    let mut v_canon: HashMap<&str, &EvalVal> = HashMap::with_capacity(v_op.fields.len());
    for (k, v) in &v_op.fields {
        if !k.starts_with('_') {
            v_canon.insert(canonical_field_key(k, loc.is_mill), v);
        }
    }
    let mut r_canon: HashMap<&str, &EvalVal> = HashMap::with_capacity(r_op.fields.len());
    for (k, v) in &r_op.fields {
        if !k.starts_with('_') {
            r_canon.insert(canonical_field_key(k, loc.is_mill), v);
        }
    }

    // 1. Check for newly injected keys in `verify_op` not present in `resolved_op`
    //    (catches `wants_auto_secondary` false -> true cliff flips!).
    //    Allow benign zero-valued `z_top: 0mm` / `z_face: 0mm` injected by live-Z tracking
    //    when `cur_top_z == 0.0`, which equals the compiler's exact default 0mm.
    for (&k, &v_val) in &v_canon {
        if !r_canon.contains_key(k) {
            let benign_zero_z = loc.is_mill
                && matches!(k, "z_top" | "z_face")
                && q_val(Some(v_val), &[Dimension::Length]).is_some_and(|v| v.abs() < 1e-9);
            if !benign_zero_z {
                fail.extra_keys.push(k.to_string());
            }
        }
    }

    // 2. Check every key present in `resolved_op` is either preserved in `verify_op` with matching
    //    value/dimension, OR is an explicitly allowed compiler-default omission.
    let has_leave_stock =
        v_op.fields.contains_key("leave_stock") || r_op.fields.contains_key("leave_stock");
    for (&k, &r_val) in &r_canon {
        match v_canon.get(k) {
            Some(&v_val) => {
                if !eval_vals_strictly_equiv(k, v_val, r_val) {
                    fail.mismatched_keys.push(k.to_string());
                }
            }
            None => {
                // Only compiler-defaulted non-auto-injected keys may legally disappear when stripped:
                let allowed_omission = if loc.is_mill {
                    match k {
                        "leave_wall" | "leave_floor" => {
                            !has_leave_stock
                                && r_op.kind != "rest_pocket"
                                && q_val(Some(r_val), &[Dimension::Length])
                                    .is_some_and(|v| v.abs() < 1e-9)
                        }
                        "cut_direction" => {
                            let def_cd = loc.setup_cut_dir.as_deref().unwrap_or("climb");
                            r_val
                                .as_str()
                                .is_some_and(|s| s.eq_ignore_ascii_case(def_cd))
                        }
                        "strategy" => {
                            // Allowed only if pocket/face_mill/profile_outside HEM/RCT regime check below passes.
                            matches!(r_op.kind.as_str(), "pocket" | "face_mill" | "profile_outside")
                        }
                        _ => false,
                    }
                } else {
                    false
                };
                if !allowed_omission {
                    fail.mismatched_keys.push(k.to_string());
                }
            }
        }
    }

    // 3. Discrete Z-level / facing pass-count parity
    if loc.is_mill {
        if let (Some(v_sd), Some(r_sd)) = (
            q_val(v_op.fields.get("step_down"), &[Dimension::Length]),
            q_val(r_op.fields.get("step_down"), &[Dimension::Length]),
        ) {
            if compute_milling_z_levels(v_op, v_sd) != compute_milling_z_levels(r_op, r_sd) {
                if !fail.mismatched_keys.iter().any(|x| x == "step_down") {
                    fail.mismatched_keys.push("step_down".to_string());
                }
            }
        }
    } else if matches!(r_op.kind.as_str(), "face" | "back_face") {
        if let (Some(v_doc), Some(r_doc)) = (
            q_val(v_canon.get("doc").copied(), &[Dimension::Length]),
            q_val(r_canon.get("doc").copied(), &[Dimension::Length]),
        ) {
            if compute_turning_face_passes(v_op, v_doc) != compute_turning_face_passes(r_op, r_doc)
            {
                if !fail.mismatched_keys.iter().any(|x| x == "doc") {
                    fail.mismatched_keys.push("doc".to_string());
                }
            }
        }
    }

    // 4. Pocket HEM / Adaptive / RCT engagement regime parity
    if loc.is_mill && r_op.kind == "pocket" {
        let tool_name = r_op
            .fields
            .get("tool")
            .and_then(EvalVal::as_str)
            .unwrap_or("");
        if let Some(tool_map) = resolved_prog.tools.get(tool_name) {
            let tdia = resolve_tool_dia(tool_map, r_op);
            let v_eff_ae = crate::adaptive_mill::effective_pocket_ae_mm(
                verify_prog,
                Some(v_setup),
                v_op,
                tdia,
            );
            let r_eff_ae = crate::adaptive_mill::effective_pocket_ae_mm(
                resolved_prog,
                Some(r_setup),
                r_op,
                tdia,
            );
            let eff_ae_match = match (v_eff_ae, r_eff_ae) {
                (None, None) => true,
                (Some(va), Some(ra)) => {
                    let hem_thresh = tdia * 0.20 + 1e-6;
                    (va <= hem_thresh) == (ra <= hem_thresh) && strict_numeric_equiv(va, ra)
                }
                _ => false,
            };
            let (v_cfg, _, _) = resolve_pocket_adaptive_cfg(
                verify_prog,
                Some(v_setup),
                v_op,
                tool_map,
                work_hardening,
                loc.setup_max_rpm,
            );
            let (r_cfg, _, _) = resolve_pocket_adaptive_cfg(
                resolved_prog,
                Some(r_setup),
                r_op,
                tool_map,
                work_hardening,
                loc.setup_max_rpm,
            );
            let cfg_match = match (v_cfg, r_cfg) {
                (None, None) => true,
                (Some(vc), Some(rc)) => {
                    let hem_thresh = tdia * 0.20 + 1e-6;
                    (vc.effective_ae_mm <= hem_thresh) == (rc.effective_ae_mm <= hem_thresh)
                        && strict_numeric_equiv(vc.effective_ae_mm, rc.effective_ae_mm)
                        && vc.chip_thinning == rc.chip_thinning
                        && strict_numeric_equiv(vc.rct_factor, rc.rct_factor)
                        && strict_numeric_equiv(vc.linear_cut_feed, rc.linear_cut_feed)
                        && (vc.strategy.is_explicit_low_ae() || work_hardening)
                            == (rc.strategy.is_explicit_low_ae() || work_hardening)
                }
                _ => false,
            };
            if !eff_ae_match || !cfg_match {
                fail.regime_drift = true;
            }
        }
    } else if loc.is_mill && r_op.kind == "face_mill" {
        let tool_name = r_op
            .fields
            .get("tool")
            .and_then(EvalVal::as_str)
            .unwrap_or("");
        if let Some(tool_map) = resolved_prog.tools.get(tool_name) {
            let v_cfg = resolve_face_mill_hem_cfg(verify_prog, v_op, tool_map, loc.setup_max_rpm);
            let r_cfg = resolve_face_mill_hem_cfg(resolved_prog, r_op, tool_map, loc.setup_max_rpm);
            let cfg_match = match (v_cfg, r_cfg) {
                (None, None) => true,
                (Some(vc), Some(rc)) => {
                    strict_numeric_equiv(vc.effective_ae_mm, rc.effective_ae_mm)
                        && strict_numeric_equiv(vc.rct_factor, rc.rct_factor)
                        && strict_numeric_equiv(vc.linear_cut_feed, rc.linear_cut_feed)
                }
                _ => false,
            };
            if !cfg_match {
                fail.regime_drift = true;
            }
        }
    } else if loc.is_mill && r_op.kind == "profile_outside" {
        let tool_name = r_op
            .fields
            .get("tool")
            .and_then(EvalVal::as_str)
            .unwrap_or("");
        if let Some(tool_map) = resolved_prog.tools.get(tool_name) {
            let v_cfg = resolve_profile_outside_hem_cfg(
                verify_prog,
                Some(v_setup),
                v_op,
                tool_map,
                loc.setup_max_rpm,
            );
            let r_cfg = resolve_profile_outside_hem_cfg(
                resolved_prog,
                Some(r_setup),
                r_op,
                tool_map,
                loc.setup_max_rpm,
            );
            let cfg_match = match (v_cfg, r_cfg) {
                (None, None) => true,
                (Some(vc), Some(rc)) => {
                    strict_numeric_equiv(vc.effective_ae_mm, rc.effective_ae_mm)
                        && vc.chip_thinning == rc.chip_thinning
                        && strict_numeric_equiv(vc.rct_factor, rc.rct_factor)
                        && strict_numeric_equiv(vc.linear_cut_feed, rc.linear_cut_feed)
                }
                _ => false,
            };
            if !cfg_match {
                fail.regime_drift = true;
            }
        }
    }

    fail
}

fn drop_cleanable_key(op_audit: &mut OpDefaultsAudit, canonical_or_raw_key: &str) -> bool {
    let mut dropped = false;
    for d in &mut op_audit.explicit_diffs {
        let matches_key = d.key == canonical_or_raw_key
            || (canonical_or_raw_key == "doc" && d.key == "depth_of_cut")
            || (canonical_or_raw_key == "depth_of_cut" && d.key == "doc")
            || (canonical_or_raw_key == "leave_dia" && d.key == "leave_x")
            || (canonical_or_raw_key == "leave_x" && d.key == "leave_dia");
        if matches_key && d.cleanable {
            d.cleanable = false;
            dropped = true;
        }
    }
    dropped
}

/// Closed-loop post-strip shadow verification & shared `source_line` intersection.
///
/// Strips ONLY candidate `cleanable` keys from a clone of `prog_before_auto`, re-runs
/// `apply_auto_params`, and verifies EVERY op + setup `safety.max_spindle` against
/// `resolved_prog`. Drops offending keys and re-verifies up to a provably zero-drift fixed point.
fn verify_and_lockdown_cleanable(
    prog_before_auto: &ExpandedProgram,
    resolved_prog: &ExpandedProgram,
    machine: Option<&MachineProfile>,
    work_hardening: bool,
    op_audit_locs: &[AuditOpLocation],
    op_audits: &mut [OpDefaultsAudit],
) {
    // Initial shared `source_line` intersection before first shadow run so multi-op lines
    // accurately reflect real source edits.
    intersect_shared_source_line_cleanable(op_audits);

    const CORE_KEYS: &[&str] = &["speed", "feed", "step_down", "doc", "depth_of_cut", "sync_rpm"];
    const MAX_PASSES: usize = 4;

    for pass in 0..MAX_PASSES {
        let any_cleanable = op_audits
            .iter()
            .any(|o| o.explicit_diffs.iter().any(|d| d.cleanable));
        if !any_cleanable {
            break;
        }

        let mut verify_prog = prog_before_auto.clone();
        for (idx, op_audit) in op_audits.iter().enumerate() {
            let loc = &op_audit_locs[idx];
            if let Some(v_op) = verify_prog
                .setups
                .get_mut(loc.s_idx)
                .and_then(|s| s.steps.get_mut(loc.st_idx))
                .and_then(|st| st.ops.get_mut(loc.op_pos))
            {
                for d in &op_audit.explicit_diffs {
                    if d.cleanable {
                        v_op.fields.remove(&d.key);
                    }
                }
            }
        }
        apply_auto_params(&mut verify_prog, machine);

        let mut any_failure = false;
        let mut any_dropped = false;

        // Check setup-level `safety.max_spindle` invariance (e.g. turning CSS injection)
        let mut bad_max_spindle_setups: HashSet<usize> = HashSet::new();
        for (s_idx, r_setup) in resolved_prog.setups.iter().enumerate() {
            let r_ms = r_setup.safety.get("max_spindle");
            let v_ms = verify_prog
                .setups
                .get(s_idx)
                .and_then(|s| s.safety.get("max_spindle"));
            let ms_ok = match (v_ms, r_ms) {
                (None, None) => true,
                (Some(vv), Some(rv)) => eval_vals_strictly_equiv("max_spindle", vv, rv),
                _ => false,
            };
            if !ms_ok {
                bad_max_spindle_setups.insert(s_idx);
            }
        }
        if !bad_max_spindle_setups.is_empty() {
            any_failure = true;
            for &s_idx in &bad_max_spindle_setups {
                let mut dropped_speed = false;
                for (idx, loc) in op_audit_locs.iter().enumerate() {
                    if loc.s_idx == s_idx && !loc.is_mill {
                        if drop_cleanable_key(&mut op_audits[idx], "speed") {
                            dropped_speed = true;
                            any_dropped = true;
                        }
                    }
                }
                if !dropped_speed {
                    for (idx, loc) in op_audit_locs.iter().enumerate() {
                        if loc.s_idx == s_idx {
                            for d in &mut op_audits[idx].explicit_diffs {
                                if d.cleanable {
                                    d.cleanable = false;
                                    any_dropped = true;
                                }
                            }
                        }
                    }
                }
            }
        }

        // Verify EVERY audited op against `resolved_prog`
        let mut failed_setups_without_own_cleanable: HashSet<(usize, usize)> = HashSet::new();
        for (idx, loc) in op_audit_locs.iter().enumerate() {
            let failure = check_op_equivalence(&verify_prog, resolved_prog, loc, work_hardening);
            if failure.is_empty() {
                continue;
            }
            any_failure = true;

            let op_had_cleanable = op_audits[idx].explicit_diffs.iter().any(|d| d.cleanable);
            if !op_had_cleanable {
                // Downstream op drifted due to an earlier op in this setup!
                failed_setups_without_own_cleanable.insert((loc.s_idx, idx));
                continue;
            }

            let mut dropped_here = false;
            if !failure.extra_keys.is_empty() {
                // `wants_auto_secondary` flipped `false -> true`: keep core keys intact first.
                for &ck in CORE_KEYS {
                    if drop_cleanable_key(&mut op_audits[idx], ck) {
                        dropped_here = true;
                    }
                }
            }
            for mk in &failure.mismatched_keys {
                if drop_cleanable_key(&mut op_audits[idx], mk) {
                    dropped_here = true;
                }
            }
            if failure.regime_drift {
                for rk in ["strategy", "step_over", "step_down", "feed", "speed"] {
                    if drop_cleanable_key(&mut op_audits[idx], rk) {
                        dropped_here = true;
                    }
                }
            }
            if !dropped_here {
                // Indirect coupling on this op (e.g. stripping `coolant` or `strategy` shifted
                // another field): drop all remaining cleanable keys on this op.
                for d in &mut op_audits[idx].explicit_diffs {
                    if d.cleanable {
                        d.cleanable = false;
                        dropped_here = true;
                    }
                }
            }
            if dropped_here {
                any_dropped = true;
            }
        }

        for (s_idx, failed_idx) in failed_setups_without_own_cleanable {
            for idx in 0..failed_idx {
                if op_audit_locs[idx].s_idx == s_idx {
                    for d in &mut op_audits[idx].explicit_diffs {
                        if d.cleanable {
                            d.cleanable = false;
                            any_dropped = true;
                        }
                    }
                }
            }
        }

        if !any_failure {
            // 100% verified zero-drift fixed point!
            break;
        }

        // Re-apply shared `source_line` intersection after dropping failing keys
        intersect_shared_source_line_cleanable(op_audits);

        // Ultimate safety guard on final pass: never leave any unverified `cleanable` flag
        if pass + 1 == MAX_PASSES || !any_dropped {
            for op in op_audits.iter_mut() {
                for d in &mut op.explicit_diffs {
                    d.cleanable = false;
                }
            }
            break;
        }
    }
}

#[derive(Debug, Clone, Default)]
struct AstOpMeta {
    /// key -> `"op"` | `"step_default"` | `"setup_default"`
    origins: HashMap<String, &'static str>,
    /// Keys already present in enclosing `defaults {}` (global/setup/step) before `Stmt::Op` overrides them.
    shadowed_defaults: HashSet<String>,
    /// Keys whose explicit RHS in `Stmt::Op` references a named variable or computed symbolic expression.
    symbolic_keys: HashSet<String>,
    /// True if this op lives inside a `macro` body.
    in_macro: bool,
}

type AstOriginKey = (usize, usize, usize, String);
type AstOriginMap = HashMap<AstOriginKey, AstOpMeta>;

/// Determine whether an AST expression for op field `key` references a named variable (`params`,
/// loop variable, macro parameter) or computed symbolic expression rather than a plain numeric,
/// unit, string, bool, enum keyword, or strategy-call-of-literals.
fn expr_is_symbolic(expr: &Expr, key: &str, bound_vars: &HashSet<String>) -> bool {
    match expr {
        Expr::Quantity(_, _) | Expr::Str(_, _) | Expr::Bool(_, _) => false,
        Expr::Unary { op, operand, .. } => {
            if matches!(op, '-' | '+') && matches!(operand.as_ref(), Expr::Quantity(_, _)) {
                false
            } else {
                true
            }
        }
        Expr::Binary { .. } | Expr::Range { .. } | Expr::LinePath { .. } => true,
        Expr::Ident(name, _) => {
            if bound_vars.contains(name) {
                return true;
            }
            // Only known enum/keyword fields may legally take a bare identifier as a literal enum.
            // Any bare identifier on a numeric/boolean key is a variable reference!
            let is_enum_field = matches!(
                key,
                "coolant"
                    | "cut_direction"
                    | "comp_mode"
                    | "strategy"
                    | "infeed"
                    | "entry"
                    | "lead_in"
            );
            !is_enum_field
        }
        Expr::Call { args, kwargs, .. } => {
            // Only strategy calls (`entry: helix(...)`, `lead_in: arc(...)`) of plain literals
            // are non-symbolic; math/helper calls or calls with symbolic arguments are symbolic.
            if !matches!(key, "entry" | "lead_in") {
                return true;
            }
            args.iter().any(|a| expr_is_symbolic(a, "", bound_vars))
                || kwargs
                    .iter()
                    .any(|(k, v)| expr_is_symbolic(v, k, bound_vars))
        }
        Expr::List(items, _) | Expr::Tuple(items, _) => {
            items.iter().any(|e| expr_is_symbolic(e, "", bound_vars))
        }
    }
}

fn collect_ast_param_origins(ast: &ProgramAst) -> AstOriginMap {
    let mut out: AstOriginMap = HashMap::new();
    let mut macros: HashMap<&str, &MacroDecl> = HashMap::new();
    for m in &ast.macros {
        macros.insert(m.name.as_str(), m);
    }

    let mut base_vars: HashSet<String> = HashSet::new();
    for (k, _) in &ast.params {
        base_vars.insert(k.clone());
    }

    let mut global_origins: HashMap<String, &'static str> = HashMap::new();
    for (k, _) in &ast.defaults {
        global_origins.insert(k.clone(), "setup_default");
    }

    for (s_idx, sdecl) in ast.setups.iter().enumerate() {
        let setup_index = s_idx + 1;
        let mut setup_origins = global_origins.clone();
        for (k, _) in &sdecl.defaults {
            setup_origins.insert(k.clone(), "setup_default");
        }
        for (st_idx, st) in sdecl.steps.iter().enumerate() {
            let step_index = st_idx + 1;
            collect_stmt_origins(
                &st.body,
                &setup_origins,
                &base_vars,
                &macros,
                setup_index,
                step_index,
                0,
                &mut out,
            );
        }
    }
    out
}

#[allow(clippy::too_many_arguments)]
fn collect_stmt_origins(
    stmts: &[Stmt],
    inherited: &HashMap<String, &'static str>,
    bound_vars: &HashSet<String>,
    macros: &HashMap<&str, &MacroDecl>,
    setup_index: usize,
    step_index: usize,
    macro_depth: usize,
    out: &mut AstOriginMap,
) {
    let mut current = inherited.clone();
    for stmt in stmts {
        match stmt {
            Stmt::Defaults { fields, .. } => {
                for (k, _) in fields {
                    current.insert(k.clone(), "step_default");
                }
            }
            Stmt::Op { kind, fields, span } => {
                let mut op_map = current.clone();
                let mut shadowed = HashSet::new();
                let mut symbolic = HashSet::new();
                for (k, expr) in fields {
                    if current.contains_key(k) {
                        shadowed.insert(k.clone());
                    }
                    if expr_is_symbolic(expr, k, bound_vars) {
                        symbolic.insert(k.clone());
                    }
                    op_map.insert(k.clone(), "op");
                }
                let entry = out
                    .entry((setup_index, step_index, span.line, kind.clone()))
                    .or_default();
                entry.origins.extend(op_map);
                entry.shadowed_defaults.extend(shadowed);
                entry.symbolic_keys.extend(symbolic);
                if macro_depth > 0 {
                    entry.in_macro = true;
                }
            }
            Stmt::Repeat {
                var_name, body, ..
            } => {
                let mut next_vars = bound_vars.clone();
                if let Some(v) = var_name {
                    next_vars.insert(v.clone());
                }
                collect_stmt_origins(
                    body,
                    &current,
                    &next_vars,
                    macros,
                    setup_index,
                    step_index,
                    macro_depth,
                    out,
                );
            }
            Stmt::For { var_name, body, .. } | Stmt::ForIn { var_name, body, .. } => {
                let mut next_vars = bound_vars.clone();
                next_vars.insert(var_name.clone());
                collect_stmt_origins(
                    body,
                    &current,
                    &next_vars,
                    macros,
                    setup_index,
                    step_index,
                    macro_depth,
                    out,
                );
            }
            Stmt::Apply { body, .. } | Stmt::WorkPlane { body, .. } => {
                collect_stmt_origins(
                    body,
                    &current,
                    bound_vars,
                    macros,
                    setup_index,
                    step_index,
                    macro_depth,
                    out,
                );
            }
            Stmt::MacroCall { name, .. } if macro_depth < 16 => {
                if let Some(mdecl) = macros.get(name.as_str()) {
                    let mut next_vars = bound_vars.clone();
                    for p in &mdecl.params {
                        next_vars.insert(p.clone());
                    }
                    collect_stmt_origins(
                        &mdecl.body,
                        &current,
                        &next_vars,
                        macros,
                        setup_index,
                        step_index,
                        macro_depth + 1,
                        out,
                    );
                }
            }
            Stmt::Assert(_) | Stmt::MacroCall { .. } => {}
        }
    }
}

/// Strict strategy call equality (`<= 0.01mm`, `<= 0.05deg`, exact kwarg set) for zero-drift `cleanable`.
fn compare_strategy_call_strict(user_val: &EvalVal, auto_val: &EvalVal) -> bool {
    match (user_val, auto_val) {
        (
            EvalVal::Call {
                name: un,
                args: ua,
                kwargs: uk,
            },
            EvalVal::Call {
                name: an,
                args: aa,
                kwargs: ak,
            },
        ) => {
            if !un.eq_ignore_ascii_case(an) || ua.len() != aa.len() || uk.len() != ak.len() {
                return false;
            }
            if !ua.is_empty() {
                return format_eval_val(user_val) == format_eval_val(auto_val);
            }
            if un.eq_ignore_ascii_case("helix") {
                let allowed = |k: &str| matches!(k, "dia" | "ramp" | "angle");
                if !uk.keys().all(|k| allowed(k)) || !ak.keys().all(|k| allowed(k)) {
                    return format_eval_val(user_val) == format_eval_val(auto_val);
                }
                let u_dia = q_val(uk.get("dia"), &[Dimension::Length, Dimension::Diameter]);
                let a_dia = q_val(ak.get("dia"), &[Dimension::Length, Dimension::Diameter]);
                let u_ramp = q_val(
                    uk.get("ramp").or_else(|| uk.get("angle")),
                    &[Dimension::Angle],
                );
                let a_ramp = q_val(
                    ak.get("ramp").or_else(|| ak.get("angle")),
                    &[Dimension::Angle],
                );
                let dia_ok = match (u_dia, a_dia) {
                    (Some(u), Some(a)) => (u - a).abs() <= 0.01 + 1e-9,
                    (None, None) => true,
                    _ => false,
                };
                let ramp_ok = match (u_ramp, a_ramp) {
                    (Some(u), Some(a)) => (u - a).abs() <= 0.05 + 1e-9,
                    (None, None) => true,
                    _ => false,
                };
                dia_ok && ramp_ok
            } else if un.eq_ignore_ascii_case("ramp") {
                let allowed = |k: &str| matches!(k, "angle" | "ramp");
                if !uk.keys().all(|k| allowed(k)) || !ak.keys().all(|k| allowed(k)) {
                    return format_eval_val(user_val) == format_eval_val(auto_val);
                }
                let u_ang = q_val(
                    uk.get("angle").or_else(|| uk.get("ramp")),
                    &[Dimension::Angle],
                );
                let a_ang = q_val(
                    ak.get("angle").or_else(|| ak.get("ramp")),
                    &[Dimension::Angle],
                );
                match (u_ang, a_ang) {
                    (Some(u), Some(a)) => (u - a).abs() <= 0.05 + 1e-9,
                    (None, None) => true,
                    _ => false,
                }
            } else if un.eq_ignore_ascii_case("arc") {
                let allowed = |k: &str| matches!(k, "rad" | "radius");
                if !uk.keys().all(|k| allowed(k)) || !ak.keys().all(|k| allowed(k)) {
                    return format_eval_val(user_val) == format_eval_val(auto_val);
                }
                let u_rad = q_val(
                    uk.get("rad").or_else(|| uk.get("radius")),
                    &[Dimension::Length, Dimension::Radius],
                );
                let a_rad = q_val(
                    ak.get("rad").or_else(|| ak.get("radius")),
                    &[Dimension::Length, Dimension::Radius],
                );
                match (u_rad, a_rad) {
                    (Some(u), Some(a)) => (u - a).abs() <= 0.01 + 1e-9,
                    (None, None) => true,
                    _ => false,
                }
            } else {
                format_eval_val(user_val) == format_eval_val(auto_val)
            }
        }
        (EvalVal::Ident(u) | EvalVal::Str(u), EvalVal::Ident(a) | EvalVal::Str(a)) => {
            u.eq_ignore_ascii_case(a)
        }
        _ => false,
    }
}

/// Compare numeric `user` vs `auto` value.
/// When `higher_is_conservative == false` (speed, feed, step_down, step_over, doc, peck):
///   - `|delta| <= 5.0%` -> `"same"`
///   - `user < auto` -> `"conservative"`
///   - `user > auto` -> `"aggressive"`
/// When `higher_is_conservative == true` (passes, spring_passes, run_in, leave_dia/z, slow_feed_below):
///   - `|delta| <= 5.0%` -> `"same"`
///   - `user > auto` -> `"conservative"`
///   - `user < auto` -> `"aggressive"`
fn numeric_diff_verdict(
    user_val: f64,
    auto_val: f64,
    higher_is_conservative: bool,
) -> (Option<f64>, String) {
    if auto_val.abs() < 1e-9 {
        if user_val.abs() < 1e-9 {
            return (Some(0.0), "same".into());
        }
        return (None, "custom".into());
    }
    let raw_pct = ((user_val - auto_val) / auto_val) * 100.0;
    let delta_pct = round1(raw_pct);
    let verdict = if raw_pct.abs() <= 5.0 + 1e-9 {
        "same"
    } else if higher_is_conservative {
        if user_val > auto_val {
            "conservative"
        } else {
            "aggressive"
        }
    } else if user_val < auto_val {
        "conservative"
    } else {
        "aggressive"
    };
    (Some(delta_pct), verdict.into())
}

fn compare_strategy_call(user_val: &EvalVal, auto_val: &EvalVal) -> bool {
    match (user_val, auto_val) {
        (
            EvalVal::Call {
                name: un,
                kwargs: uk,
                ..
            },
            EvalVal::Call {
                name: an,
                kwargs: ak,
                ..
            },
        ) => {
            if !un.eq_ignore_ascii_case(an) {
                return false;
            }
            if un.eq_ignore_ascii_case("helix") {
                let u_dia = q_val(uk.get("dia"), &[Dimension::Length, Dimension::Diameter]);
                let a_dia = q_val(ak.get("dia"), &[Dimension::Length, Dimension::Diameter]);
                let u_ramp = q_val(
                    uk.get("ramp").or_else(|| uk.get("angle")),
                    &[Dimension::Angle],
                );
                let a_ramp = q_val(
                    ak.get("ramp").or_else(|| ak.get("angle")),
                    &[Dimension::Angle],
                );
                let dia_ok = match (u_dia, a_dia) {
                    (Some(u), Some(a)) if a > 1e-6 => {
                        ((u - a).abs() / a) <= 0.05 + 1e-9 || (u - a).abs() <= 0.05
                    }
                    (None, None) => true,
                    _ => false,
                };
                let ramp_ok = match (u_ramp, a_ramp) {
                    (Some(u), Some(a)) if a > 1e-6 => {
                        ((u - a).abs() / a) <= 0.05 + 1e-9 || (u - a).abs() <= 0.1
                    }
                    (None, None) => true,
                    _ => false,
                };
                dia_ok && ramp_ok
            } else if un.eq_ignore_ascii_case("ramp") {
                let u_ang = q_val(
                    uk.get("angle").or_else(|| uk.get("ramp")),
                    &[Dimension::Angle],
                );
                let a_ang = q_val(
                    ak.get("angle").or_else(|| ak.get("ramp")),
                    &[Dimension::Angle],
                );
                match (u_ang, a_ang) {
                    (Some(u), Some(a)) if a > 1e-6 => {
                        ((u - a).abs() / a) <= 0.05 + 1e-9 || (u - a).abs() <= 0.1
                    }
                    (None, None) => true,
                    _ => false,
                }
            } else if un.eq_ignore_ascii_case("arc") {
                let u_rad = q_val(
                    uk.get("rad").or_else(|| uk.get("radius")),
                    &[Dimension::Length, Dimension::Radius],
                );
                let a_rad = q_val(
                    ak.get("rad").or_else(|| ak.get("radius")),
                    &[Dimension::Length, Dimension::Radius],
                );
                match (u_rad, a_rad) {
                    (Some(u), Some(a)) if a > 1e-6 => {
                        ((u - a).abs() / a) <= 0.05 + 1e-9 || (u - a).abs() <= 0.02
                    }
                    (None, None) => true,
                    _ => false,
                }
            } else {
                format_eval_val(user_val) == format_eval_val(auto_val)
            }
        }
        (EvalVal::Ident(u) | EvalVal::Str(u), EvalVal::Ident(a) | EvalVal::Str(a)) => {
            u.eq_ignore_ascii_case(a)
        }
        _ => false,
    }
}

fn normalize_comp_mode(raw: &str) -> &'static str {
    match raw.trim().to_ascii_lowercase().as_str() {
        "wear" => "wear",
        "controller" | "control" | "crc" => "controller",
        _ => "cam",
    }
}

fn normalize_coolant(raw: &str) -> &'static str {
    match raw.trim().to_ascii_lowercase().as_str() {
        "tsc" | "through_spindle" | "thru_spindle" => "through_spindle",
        "mist" => "mist",
        "air" => "air",
        "off" | "none" => "off",
        _ => "flood",
    }
}

fn format_material_label(prog: &ExpandedProgram, mech_name: &str) -> String {
    let mat = prog.material.trim();
    let base = if mat.is_empty() { mech_name } else { mat };
    match prog.hardness_hb {
        Some(hb) if hb > 1.0 => format!("{base} {hb:.0} HB"),
        _ => base.to_string(),
    }
}

fn short_substrate_label(tool: &HashMap<String, EvalVal>) -> &'static str {
    match process_health::tool_substrate_class(tool) {
        "hss" | "hss_oxide" => "HSS",
        "hss_co" => "HSS-Co",
        "ceramic" => "ceramic",
        "cbn" => "CBN",
        "pcd" => "PCD",
        _ => "carbide",
    }
}

fn format_milling_tool_tag(
    tool: &HashMap<String, EvalVal>,
    tdia: f64,
    flutes: f64,
    kind: &str,
) -> String {
    let sub = short_substrate_label(tool);
    let is_hole = matches!(
        kind,
        "drill" | "spot_drill" | "countersink" | "ream" | "bore" | "tap" | "cross_drill" | "axial_drill"
    );
    if is_hole {
        format!("Ø{} {sub}", fmt_trim(tdia))
    } else {
        format!("Ø{} {:.0}F {sub}", fmt_trim(tdia), flutes)
    }
}

fn format_turning_tool_tag(
    tool: &HashMap<String, EvalVal>,
    kind: &str,
    nose_rad: f64,
    tdia: f64,
) -> String {
    let sub = short_substrate_label(tool);
    if matches!(kind, "center_drill" | "drill" | "ream" | "tap") {
        format!("Ø{} {sub}", fmt_trim(tdia))
    } else {
        format!("R{} {sub}", fmt_trim(nose_rad))
    }
}

fn format_eval_val(v: &EvalVal) -> String {
    match v {
        EvalVal::Qty(q) => match q.dimension {
            Dimension::Length => format!("{}mm", fmt_trim(q.value)),
            Dimension::Diameter => format!("dia {}mm", fmt_trim(q.value)),
            Dimension::Radius => format!("rad {}mm", fmt_trim(q.value)),
            Dimension::Angle => format!("{}deg", fmt_trim(q.value)),
            Dimension::Percent => format!("{}%", fmt_trim(q.value)),
            Dimension::SpindleSpeed => format!("{:.0} rpm", q.value),
            Dimension::SurfaceSpeed => format!("{} m/min", fmt_trim(q.value)),
            Dimension::FeedPerMin => format!("{} mm/min", fmt_trim(q.value)),
            Dimension::FeedPerRev => format!("{} mm/rev", fmt_trim3(q.value)),
            Dimension::FeedPerTooth => format!("{} mm/tooth", fmt_trim3(q.value)),
            Dimension::Count => fmt_trim(q.value),
        },
        EvalVal::Str(s) | EvalVal::Ident(s) => s.clone(),
        EvalVal::Bool(b) => b.to_string(),
        EvalVal::Call { name, args, kwargs } => {
            let mut parts: Vec<String> = args.iter().map(format_eval_val).collect();
            let mut kv: Vec<(&String, &EvalVal)> = kwargs.iter().collect();
            // Deterministic kwarg order matching AutoDerivedField (`dia` before `ramp` for helix)
            kv.sort_by(|a, b| {
                let rank = |k: &str| match k {
                    "dia" => 0,
                    "rad" | "radius" => 1,
                    "ramp" => 2,
                    "angle" => 3,
                    _ => 4,
                };
                rank(a.0.as_str())
                    .cmp(&rank(b.0.as_str()))
                    .then_with(|| a.0.cmp(b.0))
            });
            for (k, val) in kv {
                parts.push(format!("{k}: {}", format_eval_val(val)));
            }
            format!("{name}({})", parts.join(", "))
        }
        EvalVal::List(items) => {
            let inner: Vec<String> = items.iter().map(format_eval_val).collect();
            format!("[{}]", inner.join(", "))
        }
        EvalVal::Tuple(items) => {
            let inner: Vec<String> = items.iter().map(format_eval_val).collect();
            format!("({})", inner.join(", "))
        }
        EvalVal::Range(a, b) => format!("{}..{}", format_eval_val(a), format_eval_val(b)),
        EvalVal::LinePath { start, end } => format!(
            "({},{})..({},{})",
            fmt_trim(start.0),
            fmt_trim(start.1),
            fmt_trim(end.0),
            fmt_trim(end.1)
        ),
    }
}
