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

use std::collections::HashMap;
use std::f64::consts::PI;

use serde::{Deserialize, Serialize};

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
    let machine_power_kw = q_val(prog.machine.get("spindle_power_kw"), &[Dimension::Count])
        .unwrap_or_else(|| machine.map(|m| m.rated_spindle_power_kw()).unwrap_or(15.0));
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

        for step in &mut setup.steps {
            for op in &mut step.ops {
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

                // -----------------------------------------------------------------
                // 2. Coolant default (before speed/peck so TSC vs flood is known)
                // -----------------------------------------------------------------
                if !op.fields.contains_key("coolant") && wants_auto_secondary {
                    let tool_cool = tool_map
                        .get("coolant_type")
                        .and_then(EvalVal::as_str)
                        .unwrap_or("");
                    let chosen_coolant = if matches!(tool_cool, "tsc" | "through_spindle") {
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
                        reason: format!("default coolant for {}", mech.name),
                    });
                }

                let is_tsc = process_health::is_tsc_coolant(op, Some(tool_map));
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
                let is_narrow_wh_troch_slot = kind == "pocket"
                    && env.work_hardening
                    && is_narrow_trochoidal_slot_eligible(op, &contours, tdia);

                if wants_auto_secondary
                    && !op.fields.contains_key("step_over")
                    && matches!(
                        kind.as_str(),
                        "face_mill" | "pocket" | "rest_pocket" | "level_rough" | "surface_finish"
                    )
                {
                    let mut pct = match kind.as_str() {
                        "face_mill" => 75.0,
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
                    let pct_r = pct.round();
                    op.fields.insert(
                        "step_over".into(),
                        EvalVal::Qty(Quantity::new(pct_r, Dimension::Percent)),
                    );
                    let reason = if explicit_adaptive {
                        format!(
                            "{pct_r:.0}% D low-engagement adaptive/HEM radial stepover in {}",
                            mech.name
                        )
                    } else if is_narrow_wh_troch_slot {
                        format!(
                            "10% D HEM trochoidal peel for narrow work-hardening {} slot",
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
                let actual_rpm: f64 = if let Some(sp) = op.fields.get("speed").and_then(EvalVal::as_qty)
                {
                    match sp.dimension {
                        Dimension::SpindleSpeed => sp.value.max(1.0),
                        Dimension::SurfaceSpeed => {
                            ((1000.0 * sp.value.max(0.1)) / (PI * eff_dia)).min(setup_max_rpm)
                        }
                        _ => 1000.0,
                    }
                } else {
                    let (mut vc_min, mut vc_max) =
                        process_health::mill_vc_window_for(&material, &kind, Some(tool_map), is_tsc);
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
                    let chosen_rpm = round_rpm(lerp(opt_min, opt_max, frac))
                        .clamp(opt_min, opt_max)
                        .min(setup_max_rpm);
                    let chosen_vc = (PI * eff_dia * chosen_rpm) / 1000.0;
                    op.fields.insert(
                        "speed".into(),
                        EvalVal::Qty(Quantity::new(chosen_rpm, Dimension::SpindleSpeed)),
                    );
                    fields_log.push(AutoDerivedField {
                        field: "speed".into(),
                        value: format!("{chosen_rpm:.0} rpm"),
                        reason: format!(
                            "balanced Vc={chosen_vc:.0} m/min (window {vc_min:.0}-{vc_max:.0} m/min) for {substrate} in {}",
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
                        "face_mill" => tdia * 0.75,
                        "profile_outside" => {
                            estimate_profile_outside_ae(op, &contours, &stock, tdia, Some(tool_map), mech.name)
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

                let stickout_ld = if kind == "face_mill" || is_hole_op || is_pitch_locked {
                    1.0
                } else {
                    let reach_mm = q_val(tool_map.get("reach"), &[Dimension::Length])
                        .unwrap_or(tdia * 2.5);
                    (reach_mm / tdia.max(0.5)).max(1.0)
                };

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
                        let (fpr_min, fpr_max) =
                            process_health::mill_hole_fpr_window_for(&material, &kind, tdia, Some(tool_map));
                        let mut fpr = lerp(fpr_min, fpr_max, 0.50);
                        if env.work_hardening {
                            let rub_floor = (0.006 * tdia).max(0.02) * 1.20;
                            fpr = fpr.max(rub_floor).min(fpr_max);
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
                    let bounds = turning_geom::milling_chip_load_bounds(
                        &material, &kind, tool_type, tdia,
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
                        let frac = if kind == "thread_mill" { 0.35 } else { 0.50 };
                        chosen_fz = lerp(fz_min, fz_max, frac);
                        if env.work_hardening {
                            chosen_fz = chosen_fz
                                .max(bounds.diag_rubbing_min * 1.18)
                                .clamp(fz_min, fz_max);
                        }
                        chosen_vf_mm_min =
                            round_feed_min(chosen_fz * actual_rpm * flutes);
                    }
                }

                // Stepdown (`step_down`) or Peck (`peck`)
                if matches!(kind.as_str(), "drill" | "cross_drill" | "axial_drill") {
                    if wants_auto_secondary && !op.fields.contains_key("peck") {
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
                    let (mut ap_min, mut ap_max) =
                        process_health::mill_ap_window_for(&material, &kind, tdia);

                    let flute_len = q_val(tool_map.get("flute_len"), &[Dimension::Length])
                        .unwrap_or(tdia * 2.0);

                    let hem_ae_thresh =
                        tdia * if explicit_adaptive { 0.25 } else { 0.20 } + 1e-6;
                    let is_pocket_low_ae_hem =
                        troch_peel_ae.is_some_and(|ae| ae <= hem_ae_thresh);
                    let is_low_ae_hem = is_pocket_low_ae_hem
                        || prior_inside_ae.is_some_and(|ae| ae <= tdia * 0.15);

                    if is_low_ae_hem {
                        let hem_cap = (flute_len * 0.92).min(tdia * 2.2);
                        ap_max = ap_max.max(hem_cap);
                    } else if matches!(kind.as_str(), "profile_outside" | "pocket" | "slot" | "keyway")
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
                        ap_min = (ap_min * derate).max((tdia * 0.08).max(0.25));
                        ap_max = (ap_max * derate).max(ap_min + 0.15);
                    }

                    // Respect physical tool limits (`flute_len`, `max_doc`) and validator guards
                    if kind != "face_mill" {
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
                        && matches!(kind.as_str(), "pocket" | "slot")
                        && ae_mm > tdia * 0.22
                        && stickout_ld >= 3.5
                    {
                        ap_max = ap_max.min(tdia * 0.14);
                        ap_min = ap_min.min(ap_max);
                    }

                    // Choose physics-appropriate target stepdown
                    let mut ap = if kind == "face_mill" {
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
                    } else if prior_inside_ae.is_some_and(|ae| ae <= tdia * 0.15) {
                        // Post-pocket finish skim: full-flute pass up to ap_max!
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
                    } else if is_pocket_low_ae_hem {
                        // Low-ae adaptive / HEM pocket: ~1.0xD for external flood, up to 1.5xD for TSC
                        let hem_target = if is_tsc { tdia * 1.5 } else { tdia * 1.0 };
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
                    let power_limit_kw = machine_power_kw * 0.65;
                    let req_kw = turning_geom::estimate_milling_power_kw(
                        mech.specific_cutting_force_n_mm2,
                        ap,
                        ae_mm,
                        chosen_vf_mm_min,
                        0.80,
                    );
                    if req_kw > power_limit_kw && req_kw > 0.01 {
                        ap = (ap * (power_limit_kw / req_kw)).clamp(ap_min, ap_max);
                    }

                    let defl_um = estimate_endmill_deflection_um(
                        &kind,
                        tool_map,
                        tdia,
                        is_hss,
                        mech.specific_cutting_force_n_mm2,
                        ap,
                        ae_mm,
                        chosen_vf_mm_min,
                        actual_vc,
                    );
                    if defl_um > 22.0 {
                        let scale = 20.0 / defl_um;
                        ap = (ap * scale).clamp(ap_min, ap_max);
                        if feed_auto {
                            let defl_after = estimate_endmill_deflection_um(
                                &kind,
                                tool_map,
                                tdia,
                                is_hss,
                                mech.specific_cutting_force_n_mm2,
                                ap,
                                ae_mm,
                                chosen_vf_mm_min,
                                actual_vc,
                            );
                            if defl_after > 22.0 {
                                let fscale = 20.0 / defl_after;
                                chosen_fz = (chosen_fz * fscale).clamp(fz_min, fz_max);
                                chosen_vf_mm_min =
                                    round_feed_min(chosen_fz * actual_rpm * flutes);
                            }
                        }
                    }

                    // Snap to clean equal Z passes if possible without violating caps
                    if let Some(span) = cut_span_z {
                        if span > ap + 1e-4 {
                            let n = (span / ap).ceil().max(1.0);
                            let eq = span / n;
                            if eq >= ap_min && eq <= ap_max {
                                ap = eq;
                            }
                        } else if span <= ap_max && span >= ap_min * 0.97 {
                            ap = span;
                        }
                    }

                    let ap_out = round2(ap.max(0.1));
                    op.fields
                        .insert("step_down".into(), EvalVal::Qty(Quantity::mm(ap_out)));
                    let ap_reason = if prior_inside_ae.is_some_and(|ae| ae <= tdia * 0.15) {
                        format!(
                            "full-flute finish skim ({:.0}%D) on post-pocket wall stock",
                            (ap_out / tdia) * 100.0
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
                }

                // Finalize auto-derived milling feed (after any deflection coupling above)
                if feed_auto && !is_hole_op && !is_pitch_locked {
                    let vf_lo = round_feed_min(fz_min * actual_rpm * flutes);
                    let vf_hi = round_feed_min(fz_max * actual_rpm * flutes).max(vf_lo);
                    chosen_vf_mm_min = chosen_vf_mm_min.clamp(vf_lo, vf_hi);
                    // Ensure strictly above rubbing floor for work-hardening alloys even after rounding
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
                // 7. Entry strategy on `pocket` / `rest_pocket`
                // -----------------------------------------------------------------
                if wants_auto_secondary
                    && !op.fields.contains_key("entry")
                    && matches!(kind.as_str(), "pocket" | "rest_pocket")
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
                    "thread" | "tap" => !has_speed,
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

                // -----------------------------------------------------------------
                // 2. Coolant default (material- & tool-aware)
                // -----------------------------------------------------------------
                if !op.fields.contains_key("coolant") && wants_auto_secondary {
                    let tool_cool = tool_map
                        .get("coolant_type")
                        .and_then(EvalVal::as_str)
                        .unwrap_or("");
                    let chosen_coolant = if matches!(tool_cool, "tsc" | "through_spindle") {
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
                        reason: format!("default turning coolant for {}", mech.name),
                    });
                }
                let is_tsc = process_health::is_tsc_coolant(op, Some(tool_map));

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
                    let (mut vc_min, mut vc_max) =
                        process_health::lathe_vc_window_for(&material, window_op_kind, Some(tool_map));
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
                    let (mut vc_min, mut vc_max) =
                        process_health::lathe_vc_window_for(&material, window_op_kind, Some(tool_map));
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
                    let (fmin, fmax) =
                        process_health::lathe_feed_window_for(&material, window_op_kind, tool_dia);
                    let mut chosen_fpr = match kind.as_str() {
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
                if matches!(kind.as_str(), "turn_rough" | "bore_rough") && wants_auto_secondary {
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
                if kind == "drill" && wants_auto_secondary && !op.fields.contains_key("peck") {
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
                    let pitch = op
                        .fields
                        .get("spec")
                        .and_then(EvalVal::as_str)
                        .and_then(parse_iso_metric_pitch)
                        .unwrap_or(1.5)
                        .max(0.4);
                    let tdepth = if is_id_op {
                        0.5413 * pitch
                    } else {
                        0.6134 * pitch
                    };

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
                && (a.op_index == hop.op_index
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
    let up = spec.trim().to_ascii_uppercase();
    let rest = up.strip_prefix('M')?;
    rest.split(['X', '*']).next()?.trim().parse::<f64>().ok()
}

fn parse_iso_metric_pitch(spec: &str) -> Option<f64> {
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
                && r_peel >= 0.4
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
            width <= tdia * 3.0 && len >= width && r_peel >= 0.4 && len > 1.0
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
    let (d_eff, l_eff) = if kind == "face_mill" {
        ((tdia * 0.55).max(22.0), (stickout_mm * 0.65).min(35.0))
    } else {
        (tdia * 0.80, stickout_mm)
    };
    let inertia_mm4 = (PI * d_eff.powi(4) / 64.0).max(1e-6);
    let radial_force_n = 0.65 * cutting_force_n;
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
