//! Intent-Only Auto-Parameters & Smart Physics Defaults for Milling in ClearNC.
//!
//! Allows milling users to write ultra-clean, intent-only operations (omitting cutting speed,
//! feed rate, axial stepdown, radial stepover, live top Z, peck depth, coolant, helical entry,
//! and tangent lead-in) while deriving physically sound, material- and tool-coupled parameters
//! directly from `process_health` & `turning_geom` operating windows.
//!
//! Design invariants:
//! 1. **Never override** any explicitly specified user parameter.
//! 2. **Zero drift on explicit programs**: existing ClearNC programs that specify explicit
//!    cutting parameters (`speed`, `feed`, `step_down`, etc.) are completely untouched so
//!    `golden_controller_regression` produces byte-for-byte identical G-code.
//! 3. **Never a black box**: every auto-derived field is recorded in [`AutoDerivedOp`] with
//!    its exact chosen value and physics rationale, surfaced in `CompileResult::auto_derived_ops`,
//!    `ProcessHealthOp::auto_derived`, and `(AUTO: ...)` G-code operator comments.
//! 4. **Extensible by op kind**: supports `face_mill`, `pocket`, `rest_pocket`, `profile_inside`,
//!    `profile_outside`, `slot`/`keyway`, `drill`/`spot_drill`/`countersink`/`ream`/`bore`/`tap`,
//!    `chamfer`/`edge_break`, `level_rough`/`surface_finish`, and `thread_mill`.

use std::collections::HashMap;
use std::f64::consts::PI;

use serde::{Deserialize, Serialize};

use crate::expander::{EvalVal, EvaluatedContour, ExpandedOp, ExpandedProgram};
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

/// All parameters auto-derived for a single milling operation.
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

                let is_hole_op = matches!(
                    kind.as_str(),
                    "drill" | "spot_drill" | "countersink" | "ream" | "bore" | "cross_drill" | "axial_drill"
                );
                let is_pitch_locked = kind == "tap";
                let uses_step_down = matches!(
                    kind.as_str(),
                    "face_mill"
                        | "pocket"
                        | "rest_pocket"
                        | "profile_inside"
                        | "profile_outside"
                        | "slot"
                        | "keyway"
                        | "level_rough"
                        | "surface_finish"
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
                            if !op.fields.contains_key("from_tool") && !prior.tool_name.is_empty() {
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
                let is_hss = matches!(substrate, "hss" | "hss_co");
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
                        "face_mill" => 60.0,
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
                        "face_mill" => tdia * 0.60,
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
                            process_health::mill_hole_fpr_window_for(&material, &kind, tdia);
                        let mut fpr = lerp(fpr_min, fpr_max, 0.50);
                        if env.work_hardening {
                            let rub_floor = (0.006 * tdia).max(0.02) * 1.20;
                            fpr = fpr.max(rub_floor).min(fpr_max);
                        }
                        let phys_cap = (0.06 * tdia).max(0.15) * 0.80;
                        fpr = fpr.min(phys_cap);
                        let vf_lo = round_feed_min(fpr_min * actual_rpm);
                        let vf_hi = round_feed_min(fpr_max * actual_rpm).max(vf_lo);
                        chosen_vf_mm_min = round_feed_min(fpr * actual_rpm).clamp(vf_lo, vf_hi);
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
                            let target_peck = if env.work_hardening && is_hss {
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
                            fields_log.push(AutoDerivedField {
                                field: "peck".into(),
                                value: format!("{}mm", fmt_trim(peck_mm)),
                                reason: format!(
                                    "{:.2}xD safe chip-breaking peck for {substrate} in {}",
                                    peck_mm / tdia,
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
                    });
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

/// Attach compact ISO-safe `auto_params_summary` comments onto the first move of each
/// auto-derived operation in `plan`. Explicit operations receive zero metadata and emit
/// zero extra G-code bytes.
pub fn annotate_motion_plan(auto_ops: &[AutoDerivedOp], plan: &mut MotionPlan) {
    if auto_ops.is_empty() {
        return;
    }
    for setup in &mut plan.setups {
        for aop in auto_ops.iter().filter(|a| a.setup_index == setup.index) {
            if let Some(mv) = setup.moves.iter_mut().find(|m| {
                m.op_kind == aop.op_kind
                    && m.source_line == aop.source_line
                    && (m.tool_name.is_none() || m.tool_name.as_deref() == Some(aop.tool_name.as_str()))
            }) {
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

fn fmt_trim(v: f64) -> String {
    let s = format!("{:.2}", round2(v));
    s.trim_end_matches('0').trim_end_matches('.').to_string()
}
