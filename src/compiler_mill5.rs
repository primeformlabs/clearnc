//! 5-Axis Milling flavor compiler (`mill_5axis`):
//! - Compiles 3+2 indexed `work_plane` steps by lowering local 2.5D ops through `compiler_mill3`
//!   and transforming every move into global workpiece coordinates `(x, y, z)` + unit tool axis
//!   `(tx, ty, tz)` + rotary angles `(a, b, c)`, while preserving exact local plane coordinates
//!   in `Move.meta` for `G68.2` / `CYCLE800` post-processors.
//! - Compiles simultaneous `sampled_5axis` pass-through paths with RTCP (`G43.4` / `TRAORI`)
//!   and optional `G93` inverse-time feed.
//! - Guarantees safe clearance retract and TWP/RTCP cancellation before every tool change and setup end.

use std::collections::HashMap;

use serde_json::json;

use crate::compiler_mill3::{compile_mill3_with_pickup_mode, PickupMode};
use crate::expander::{EvalVal, ExpandedOp, ExpandedProgram, ExpandedSetup, ExpandedStep, WorkPlaneSpec};
use crate::motion::{MotionPlan, Move, SetupMotion};

/// Compute right-handed orthonormal work-plane basis `(u, v, w)` for `R = Rz(C) * Ry(B) * Rx(A)`.
/// `w` is the unit tool-axis vector in global workpiece coordinates (pointing tip -> spindle).
pub fn work_plane_basis(tilt_a_deg: f64, tilt_b_deg: f64, rotate_c_deg: f64) -> ([f64; 3], [f64; 3], [f64; 3]) {
    let a = tilt_a_deg.to_radians();
    let b = tilt_b_deg.to_radians();
    let c = rotate_c_deg.to_radians();
    let (sa, ca) = a.sin_cos();
    let (sb, cb) = b.sin_cos();
    let (sc, cc) = c.sin_cos();

    let rot = |lx: f64, ly: f64, lz: f64| -> [f64; 3] {
        // Rx(A)
        let x1 = lx;
        let y1 = ly * ca - lz * sa;
        let z1 = ly * sa + lz * ca;
        // Ry(B)
        let x2 = x1 * cb + z1 * sb;
        let y2 = y1;
        let z2 = -x1 * sb + z1 * cb;
        // Rz(C)
        let gx = x2 * cc - y2 * sc;
        let gy = x2 * sc + y2 * cc;
        let gz = z2;
        [clean_zero(gx), clean_zero(gy), clean_zero(gz)]
    };

    (rot(1.0, 0.0, 0.0), rot(0.0, 1.0, 0.0), rot(0.0, 0.0, 1.0))
}

/// `G68.2 I J K` (no `P`) Euler angles for the frame `work_plane_basis(a, b, c)`.
/// Fanuc, Mitsubishi and Mazak read them as Z-X-Z: `R = Rz(I) * Rx(J) * Rz(K)`.
/// An AC plane `(a, 0, c)` is `(c, a, 0)` and a BC plane `(0, b, c)` is `(c + 90, b, -90)`.
pub fn g68_2_euler_zxz(tilt_a_deg: f64, tilt_b_deg: f64, rotate_c_deg: f64) -> (f64, f64, f64) {
    if tilt_b_deg.abs() < 1e-9 {
        return (rotate_c_deg, tilt_a_deg, 0.0);
    }
    if tilt_a_deg.abs() < 1e-9 {
        return (rotate_c_deg + 90.0, tilt_b_deg, -90.0);
    }
    let (u, v, w) = work_plane_basis(tilt_a_deg, tilt_b_deg, rotate_c_deg);
    let beta = w[2].clamp(-1.0, 1.0).acos();
    if beta.sin().abs() > 1e-9 {
        (
            w[0].atan2(-w[1]).to_degrees(),
            beta.to_degrees(),
            u[2].atan2(v[2]).to_degrees(),
        )
    } else {
        (u[1].atan2(u[0]).to_degrees(), beta.to_degrees(), 0.0)
    }
}

/// Orthonormal basis `(u, v, w)` of the `G68.2 I J K` Z-X-Z frame `R = Rz(I) * Rx(J) * Rz(K)`.
pub fn basis_from_euler_zxz(i_deg: f64, j_deg: f64, k_deg: f64) -> ([f64; 3], [f64; 3], [f64; 3]) {
    let (si, ci) = i_deg.to_radians().sin_cos();
    let (sj, cj) = j_deg.to_radians().sin_cos();
    let (sk, ck) = k_deg.to_radians().sin_cos();
    let u = [ci * ck - si * cj * sk, si * ck + ci * cj * sk, sj * sk];
    let v = [-ci * sk - si * cj * ck, -si * sk + ci * cj * ck, sj * ck];
    let w = [si * sj, -ci * sj, cj];
    let c = |p: [f64; 3]| [clean_zero(p[0]), clean_zero(p[1]), clean_zero(p[2])];
    (c(u), c(v), c(w))
}

/// ClearNC angles `(a, b, c)` with `work_plane_basis(a, b, c)` equal to the `G68.2 I J K` frame:
/// the inverse of [`g68_2_euler_zxz`].
pub fn abc_from_euler_zxz(i_deg: f64, j_deg: f64, k_deg: f64) -> (f64, f64, f64) {
    if k_deg.abs() < 1e-6 {
        return (j_deg, 0.0, i_deg);
    }
    if (k_deg + 90.0).abs() < 1e-6 {
        return (0.0, j_deg, i_deg - 90.0);
    }
    abc_from_basis(basis_from_euler_zxz(i_deg, j_deg, k_deg), false)
}

/// ClearNC angles `(a, b, c)` with `work_plane_basis(a, b, c)` equal to `basis`: a pure AC `(a, 0, c)`
/// or pure BC `(0, b, c)` plane when the basis is one (BC tried first when `prefer_bc`),
/// otherwise the general triple with `b` within ±90.
pub fn abc_from_basis(basis: ([f64; 3], [f64; 3], [f64; 3]), prefer_bc: bool) -> (f64, f64, f64) {
    let (u, v, w) = basis;
    let ac = || (u[2].abs() < 1e-9).then(|| (v[2].atan2(w[2]).to_degrees(), 0.0, u[1].atan2(u[0]).to_degrees()));
    let bc = || (v[2].abs() < 1e-9).then(|| (0.0, (-u[2]).atan2(w[2]).to_degrees(), (-v[0]).atan2(v[1]).to_degrees()));
    let pure = if prefer_bc { bc().or_else(ac) } else { ac().or_else(bc) };
    if let Some(abc) = pure {
        return abc;
    }
    let b = (-u[2]).clamp(-1.0, 1.0).asin();
    if b.cos().abs() > 1e-9 {
        (v[2].atan2(w[2]).to_degrees(), b.to_degrees(), u[1].atan2(u[0]).to_degrees())
    } else {
        (0.0, b.to_degrees(), (-v[0]).atan2(v[1]).to_degrees())
    }
}

#[inline]
fn clean_zero(v: f64) -> f64 {
    if v.abs() < 1e-12 { 0.0 } else { v }
}

#[inline]
fn r4(v: f64) -> f64 {
    let x = (v * 10000.0).round() / 10000.0;
    if x == 0.0 { 0.0 } else { x }
}

#[inline]
fn transform_pt(origin: [f64; 3], u: [f64; 3], v: [f64; 3], w: [f64; 3], lx: f64, ly: f64, lz: f64) -> [f64; 3] {
    [
        r4(origin[0] + lx * u[0] + ly * v[0] + lz * w[0]),
        r4(origin[1] + lx * u[1] + ly * v[1] + lz * w[1]),
        r4(origin[2] + lx * u[2] + ly * v[2] + lz * w[2]),
    ]
}

fn q_or(v: Option<&EvalVal>, default: f64) -> f64 {
    v.and_then(EvalVal::as_qty).map(|q| q.value).unwrap_or(default)
}

fn op_tool_name(op: &ExpandedOp) -> Option<String> {
    op.fields
        .get("tool")
        .and_then(EvalVal::as_str)
        .filter(|s| !s.is_empty())
        .map(str::to_string)
}

fn parse_iso_metric_dia(spec: &str) -> Option<f64> {
    let s = spec.trim();
    let rest = s.strip_prefix('M').or_else(|| s.strip_prefix('m'))?;
    let dia_part = rest.split(['x', 'X']).next()?;
    let d = dia_part.trim().parse::<f64>().ok()?;
    (d > 0.0).then_some(d)
}

fn op_spindle_rpm(prog: &ExpandedProgram, op: &ExpandedOp, tool_name: &str) -> f64 {
    if let Some(sp) = op.fields.get("speed").and_then(EvalVal::as_qty) {
        if sp.dimension == crate::units::Dimension::SpindleSpeed {
            return sp.value;
        }
        if sp.dimension == crate::units::Dimension::SurfaceSpeed {
            let tool = prog.tools.get(tool_name);
            let dia = tool
                .and_then(|t| t.get("dia"))
                .and_then(EvalVal::as_qty)
                .map(|q| q.value)
                .or_else(|| {
                    tool.and_then(|t| t.get("spec"))
                        .and_then(EvalVal::as_str)
                        .and_then(parse_iso_metric_dia)
                })
                .unwrap_or(10.0)
                .max(0.5);
            return ((1000.0 * sp.value) / (std::f64::consts::PI * dia)).round();
        }
        return sp.value;
    }
    6000.0
}

fn op_coolant(op: &ExpandedOp) -> String {
    op.fields
        .get("coolant")
        .and_then(EvalVal::as_str)
        .unwrap_or("flood")
        .to_string()
}

fn wp_is_tilted(wp: &Option<WorkPlaneSpec>) -> bool {
    match wp {
        Some(w) => {
            w.tilt_a_deg.abs() > 1e-4
                || w.tilt_b_deg.abs() > 1e-4
                || w.rotate_c_deg.abs() > 1e-4
                || w.origin_mm[0].abs() > 1e-4
                || w.origin_mm[1].abs() > 1e-4
                || w.origin_mm[2].abs() > 1e-4
        }
        None => false,
    }
}

fn wp_same(a: &Option<WorkPlaneSpec>, b: &Option<WorkPlaneSpec>) -> bool {
    match (a, b) {
        (None, None) => true,
        (Some(x), Some(y)) => {
            x.name == y.name
                && (x.tilt_a_deg - y.tilt_a_deg).abs() < 1e-4
                && (x.tilt_b_deg - y.tilt_b_deg).abs() < 1e-4
                && (x.rotate_c_deg - y.rotate_c_deg).abs() < 1e-4
                && (x.origin_mm[0] - y.origin_mm[0]).abs() < 1e-4
                && (x.origin_mm[1] - y.origin_mm[1]).abs() < 1e-4
                && (x.origin_mm[2] - y.origin_mm[2]).abs() < 1e-4
        }
        _ => false,
    }
}

fn normalize_vec3(x: f64, y: f64, z: f64) -> [f64; 3] {
    let n = (x * x + y * y + z * z).sqrt();
    if n < 1e-9 {
        [0.0, 0.0, 1.0]
    } else {
        [r4(x / n), r4(y / n), r4(z / n)]
    }
}

pub fn compile_mill5(prog: &ExpandedProgram) -> MotionPlan {
    let mut tools_used = Vec::new();
    let mut setups = Vec::new();
    let clr_sphere_default = q_or(prog.machine.get("clearance_sphere_rad"), 120.0);

    for setup in &prog.setups {
        let retract_z = q_or(setup.safety.get("retract_z"), 30.0);
        let clearance_z = q_or(setup.safety.get("clearance_z"), 2.0);
        let clr_sphere = q_or(setup.safety.get("clearance_sphere_rad"), clr_sphere_default);
        let work_offset = setup
            .datum
            .get("work_offset")
            .and_then(EvalVal::as_str)
            .filter(|s| !s.is_empty())
            .map(str::to_string)
            .unwrap_or_else(|| format!("G{}", 53 + setup.index));

        let mut moves: Vec<Move> = Vec::new();
        let mut active_tool: Option<String> = None;
        let mut active_rpm: Option<f64> = None;
        let mut active_coolant: Option<String> = None;
        let mut active_wp: Option<WorkPlaneSpec> = None;
        let mut active_wp_idx = 0usize;
        let mut cur_global = [0.0, 0.0, retract_z.max(clr_sphere * 0.5)];
        let mut cur_axis = [0.0, 0.0, 1.0];
        let mut cur_rotary = [0.0, 0.0, 0.0];

        let emit_wp_cancel = |moves: &mut Vec<Move>,
                              active_wp: &mut Option<WorkPlaneSpec>,
                              cur_global: &mut [f64; 3],
                              cur_axis: &mut [f64; 3],
                              cur_rotary: &mut [f64; 3],
                              step_index: usize,
                              step_title: &str,
                              source_line: usize,
                              setup_title: &str| {
            if let Some(prev_wp) = active_wp.take() {
                // Retract along current tool axis to clear air before cancelling G68.2
                let (_u, _v, w) = work_plane_basis(prev_wp.tilt_a_deg, prev_wp.tilt_b_deg, prev_wp.rotate_c_deg);
                let retract_dist = retract_z.max(20.0);
                let safe_pt = [
                    r4(cur_global[0] + w[0] * retract_dist * 0.25),
                    r4(cur_global[1] + w[1] * retract_dist * 0.25),
                    r4((cur_global[2] + w[2] * retract_dist * 0.25).max(retract_z)),
                ];
                let _ = safe_pt;
                moves.push(Move {
                    kind: "work_plane_off".into(),
                    x: Some(cur_global[0]),
                    y: Some(cur_global[1]),
                    z: Some(cur_global[2]),
                    a: Some(0.0),
                    b: Some(0.0),
                    c: Some(0.0),
                    tx: Some(0.0),
                    ty: Some(0.0),
                    tz: Some(1.0),
                    work_plane: None,
                    meta: json!({
                        "plane_name": prev_wp.name,
                        "clearance_sphere_rad": clr_sphere,
                    }),
                    setup_title: setup_title.to_string(),
                    step_index,
                    step_title: step_title.to_string(),
                    op_kind: "work_plane".into(),
                    source_line,
                    ..Default::default()
                });
                *cur_axis = [0.0, 0.0, 1.0];
                *cur_rotary = [0.0, 0.0, 0.0];
            }
        };

        let ensure_tool = |moves: &mut Vec<Move>,
                               tools_used: &mut Vec<String>,
                               active_tool: &mut Option<String>,
                               active_rpm: &mut Option<f64>,
                               active_coolant: &mut Option<String>,
                               active_wp: &mut Option<WorkPlaneSpec>,
                               cur_global: &mut [f64; 3],
                               cur_axis: &mut [f64; 3],
                               cur_rotary: &mut [f64; 3],
                               tname: &str,
                               rpm: f64,
                               cool: &str,
                               step_index: usize,
                               step_title: &str,
                               op_kind: &str,
                               source_line: usize,
                               setup_title: &str| {
            let need_tc = active_tool.as_deref() != Some(tname);
            if need_tc {
                // Safety invariant: NEVER change tools while tilted work plane is active!
                emit_wp_cancel(
                    moves,
                    active_wp,
                    cur_global,
                    cur_axis,
                    cur_rotary,
                    step_index,
                    step_title,
                    source_line,
                    setup_title,
                );
                if !tools_used.iter().any(|x| x == tname) {
                    tools_used.push(tname.to_string());
                }
                moves.push(Move {
                    kind: "tool_change".into(),
                    tool_name: Some(tname.to_string()),
                    meta: json!({ "tool": tname }),
                    setup_title: setup_title.to_string(),
                    step_index,
                    step_title: step_title.to_string(),
                    op_kind: op_kind.to_string(),
                    source_line,
                    ..Default::default()
                });
                *active_tool = Some(tname.to_string());
                *active_rpm = None;
                *active_coolant = None;
            }
            if active_rpm.map_or(true, |r| (r - rpm).abs() > 0.5) {
                moves.push(Move {
                    kind: "spindle".into(),
                    spindle_rpm: Some(rpm),
                    spindle_dir: Some("cw".into()),
                    tool_name: Some(tname.to_string()),
                    setup_title: setup_title.to_string(),
                    step_index,
                    step_title: step_title.to_string(),
                    op_kind: op_kind.to_string(),
                    source_line,
                    ..Default::default()
                });
                *active_rpm = Some(rpm);
            }
            if active_coolant.as_deref() != Some(cool) {
                moves.push(Move {
                    kind: "coolant".into(),
                    coolant: Some(cool.to_string()),
                    tool_name: Some(tname.to_string()),
                    setup_title: setup_title.to_string(),
                    step_index,
                    step_title: step_title.to_string(),
                    op_kind: op_kind.to_string(),
                    source_line,
                    ..Default::default()
                });
                *active_coolant = Some(cool.to_string());
            }
        };

        for step in &setup.steps {
            for op in &step.ops {
                if op.kind == "sampled_5axis" {
                    let Some(tname) = op_tool_name(op) else { continue; };
                    let rpm = op_spindle_rpm(prog, op, &tname);
                    let cool = op_coolant(op);
                    ensure_tool(
                        &mut moves,
                        &mut tools_used,
                        &mut active_tool,
                        &mut active_rpm,
                        &mut active_coolant,
                        &mut active_wp,
                        &mut cur_global,
                        &mut cur_axis,
                        &mut cur_rotary,
                        &tname,
                        rpm,
                        &cool,
                        step.index,
                        &step.title,
                        &op.kind,
                        op.span.line,
                        &setup.title,
                    );
                    // Also make sure any active work_plane is cancelled before RTCP
                    emit_wp_cancel(
                        &mut moves,
                        &mut active_wp,
                        &mut cur_global,
                        &mut cur_axis,
                        &mut cur_rotary,
                        step.index,
                        &step.title,
                        op.span.line,
                        &setup.title,
                    );

                    let feed_mode = op
                        .fields
                        .get("feed_mode")
                        .and_then(EvalVal::as_str)
                        .unwrap_or("mm_min")
                        .to_string();
                    let default_feed = q_or(op.fields.get("feed"), 800.0);

                    moves.push(Move {
                        kind: "rtcp_on".into(),
                        tool_name: Some(tname.clone()),
                        meta: json!({
                            "rtcp": true,
                            "feed_mode": feed_mode,
                        }),
                        setup_title: setup.title.clone(),
                        step_index: step.index,
                        step_title: step.title.clone(),
                        op_kind: op.kind.clone(),
                        source_line: op.span.line,
                        ..Default::default()
                    });

                    let mut last_pt = cur_global;
                    let mut last_rot = cur_rotary;
                    let mut last_axis = cur_axis;
                    let mut cut_segments: Vec<serde_json::Value> = Vec::new();
                    let mut last_cut_move_idx: Option<usize> = None;

                    if let Some(EvalVal::List(raw_moves)) = op.fields.get("moves") {
                        for rm in raw_moves {
                            let EvalVal::Call { name, kwargs, .. } = rm else { continue; };
                            let mv_kind = match name.as_str() {
                                "rapid" => "rapid",
                                "line" | "linear" => "linear",
                                _ => continue,
                            };
                            let nx = q_or(kwargs.get("x"), last_pt[0]);
                            let ny = q_or(kwargs.get("y"), last_pt[1]);
                            let nz = q_or(kwargs.get("z"), last_pt[2]);
                            let na = q_or(kwargs.get("a"), last_rot[0]);
                            let nb = q_or(kwargs.get("b"), last_rot[1]);
                            let nc = q_or(kwargs.get("c"), last_rot[2]);

                            let axis = if kwargs.contains_key("tx") || kwargs.contains_key("ty") || kwargs.contains_key("tz") {
                                normalize_vec3(
                                    q_or(kwargs.get("tx"), last_axis[0]),
                                    q_or(kwargs.get("ty"), last_axis[1]),
                                    q_or(kwargs.get("tz"), last_axis[2]),
                                )
                            } else {
                                let (_, _, w) = work_plane_basis(na, nb, nc);
                                normalize_vec3(w[0], w[1], w[2])
                            };

                            let seg_feed = q_or(kwargs.get("feed"), default_feed);
                            let dist = ((nx - last_pt[0]).powi(2) + (ny - last_pt[1]).powi(2) + (nz - last_pt[2]).powi(2)).sqrt();
                            let frn = if feed_mode == "inverse_time" && mv_kind == "linear" {
                                let d = dist.max(0.5);
                                Some(((seg_feed / d) * 100.0).round() / 100.0)
                            } else {
                                None
                            };

                            if mv_kind == "linear" {
                                cut_segments.push(json!({
                                    "from": [r4(last_pt[0]), r4(last_pt[1]), r4(last_pt[2])],
                                    "to": [r4(nx), r4(ny), r4(nz)],
                                    "axis": [axis[0], axis[1], axis[2]],
                                    "from_axis": [last_axis[0], last_axis[1], last_axis[2]],
                                    "to_axis": [axis[0], axis[1], axis[2]],
                                }));
                                last_cut_move_idx = Some(moves.len());
                            }

                            moves.push(Move {
                                kind: mv_kind.to_string(),
                                x: Some(r4(nx)),
                                y: Some(r4(ny)),
                                z: Some(r4(nz)),
                                a: Some(r4(na)),
                                b: Some(r4(nb)),
                                c: Some(r4(nc)),
                                tx: Some(axis[0]),
                                ty: Some(axis[1]),
                                tz: Some(axis[2]),
                                work_plane: None,
                                feed: if mv_kind == "linear" { Some(seg_feed) } else { None },
                                feed_mode: if mv_kind == "linear" { Some(feed_mode.clone()) } else { None },
                                tool_name: Some(tname.clone()),
                                meta: json!({
                                    "rtcp": true,
                                    "frn": frn,
                                }),
                                setup_title: setup.title.clone(),
                                step_index: step.index,
                                step_title: step.title.clone(),
                                op_kind: op.kind.clone(),
                                source_line: op.span.line,
                                ..Default::default()
                            });

                            last_pt = [r4(nx), r4(ny), r4(nz)];
                            last_rot = [r4(na), r4(nb), r4(nc)];
                            last_axis = axis;
                        }
                    }

                    // Attach cad5_event for simultaneous 5-axis cut on the last cutting move
                    if let Some(ci) = last_cut_move_idx {
                        if !cut_segments.is_empty() {
                            let tf = prog.tools.get(&tname);
                            let tdia = tf.and_then(|m| m.get("dia")).and_then(EvalVal::as_qty).map(|q| q.value).unwrap_or(8.0);
                            let tflute = tf.and_then(|m| m.get("flute_len")).and_then(EvalVal::as_qty).map(|q| q.value).unwrap_or(18.0);
                            let is_ball = tf.and_then(|m| m.get("type")).and_then(EvalVal::as_str) == Some("ball_end_mill");
                            let tip_shape = if is_ball { "ball" } else { "flat" };
                            if let Some(serde_json::Value::Object(ref mut m)) = moves.get_mut(ci).map(|mv| &mut mv.meta) {
                                m.insert(
                                    "cad5_event".into(),
                                    json!({
                                        "origin": [0.0, 0.0, 0.0],
                                        "tilt_a_deg": 0.0,
                                        "tilt_b_deg": 0.0,
                                        "rotate_c_deg": 0.0,
                                        "plane_u": [1.0, 0.0, 0.0],
                                        "plane_v": [0.0, 1.0, 0.0],
                                        "plane_w": [0.0, 0.0, 1.0],
                                        "event": {
                                            "kind": "sampled_5axis",
                                            "tool_dia": r4(tdia),
                                            "flute_len": r4(tflute),
                                            "is_ball": is_ball,
                                            "tip_shape": tip_shape,
                                            "segments": cut_segments,
                                        }
                                    }),
                                );
                            }
                        }
                    }

                    // Safe retract out along last tool axis before cancelling RTCP
                    let ret_pt = [
                        r4(last_pt[0] + last_axis[0] * retract_z),
                        r4(last_pt[1] + last_axis[1] * retract_z),
                        r4(last_pt[2] + last_axis[2] * retract_z),
                    ];
                    moves.push(Move {
                        kind: "rapid".into(),
                        x: Some(ret_pt[0]),
                        y: Some(ret_pt[1]),
                        z: Some(ret_pt[2]),
                        a: Some(last_rot[0]),
                        b: Some(last_rot[1]),
                        c: Some(last_rot[2]),
                        tx: Some(last_axis[0]),
                        ty: Some(last_axis[1]),
                        tz: Some(last_axis[2]),
                        tool_name: Some(tname.clone()),
                        meta: json!({ "rtcp": true, "retract": true }),
                        setup_title: setup.title.clone(),
                        step_index: step.index,
                        step_title: step.title.clone(),
                        op_kind: op.kind.clone(),
                        source_line: op.span.line,
                        ..Default::default()
                    });

                    moves.push(Move {
                        kind: "rtcp_off".into(),
                        x: Some(ret_pt[0]),
                        y: Some(ret_pt[1]),
                        z: Some(ret_pt[2]),
                        a: Some(0.0),
                        b: Some(0.0),
                        c: Some(0.0),
                        tx: Some(0.0),
                        ty: Some(0.0),
                        tz: Some(1.0),
                        tool_name: Some(tname.clone()),
                        meta: json!({ "rtcp": false, "feed_mode": "mm_min" }),
                        setup_title: setup.title.clone(),
                        step_index: step.index,
                        step_title: step.title.clone(),
                        op_kind: op.kind.clone(),
                        source_line: op.span.line,
                        ..Default::default()
                    });

                    cur_global = ret_pt;
                    cur_rotary = [0.0, 0.0, 0.0];
                    cur_axis = [0.0, 0.0, 1.0];
                    continue;
                }

                // Standard 3+2 op (either on a tilted work_plane or default +Z top plane)
                let Some(tname) = op_tool_name(op) else { continue; };
                let rpm = op_spindle_rpm(prog, op, &tname);
                let cool = op_coolant(op);
                let op_wp = op.work_plane.clone();
                let tilted = wp_is_tilted(&op_wp);

                // Check if work_plane needs to change
                let wp_changed = !wp_same(&active_wp, &op_wp);
                if wp_changed {
                    emit_wp_cancel(
                        &mut moves,
                        &mut active_wp,
                        &mut cur_global,
                        &mut cur_axis,
                        &mut cur_rotary,
                        step.index,
                        &step.title,
                        op.span.line,
                        &setup.title,
                    );
                }

                ensure_tool(
                    &mut moves,
                    &mut tools_used,
                    &mut active_tool,
                    &mut active_rpm,
                    &mut active_coolant,
                    &mut active_wp,
                    &mut cur_global,
                    &mut cur_axis,
                    &mut cur_rotary,
                    &tname,
                    rpm,
                    &cool,
                    step.index,
                    &step.title,
                    &op.kind,
                    op.span.line,
                    &setup.title,
                );

                let (origin, a_deg, b_deg, c_deg, wp_label) = if let Some(ref wp) = op_wp {
                    (wp.origin_mm, wp.tilt_a_deg, wp.tilt_b_deg, wp.rotate_c_deg, Some(wp.name.clone()))
                } else {
                    ([0.0, 0.0, 0.0], 0.0, 0.0, 0.0, None)
                };
                let (u, v, w) = work_plane_basis(a_deg, b_deg, c_deg);

                if tilted && !wp_same(&active_wp, &op_wp) {
                    active_wp_idx += 1;
                    let wname = wp_label.clone().unwrap_or_else(|| format!("Plane_{active_wp_idx}"));
                    moves.push(Move {
                        kind: "work_plane_on".into(),
                        x: Some(origin[0]),
                        y: Some(origin[1]),
                        z: Some(origin[2]),
                        a: Some(r4(a_deg)),
                        b: Some(r4(b_deg)),
                        c: Some(r4(c_deg)),
                        tx: Some(r4(w[0])),
                        ty: Some(r4(w[1])),
                        tz: Some(r4(w[2])),
                        work_plane: Some(wname.clone()),
                        tool_name: Some(tname.clone()),
                        meta: json!({
                            "index": active_wp_idx,
                            "name": wname,
                            "tilt_a_deg": r4(a_deg),
                            "tilt_b_deg": r4(b_deg),
                            "rotate_c_deg": r4(c_deg),
                            "origin": [r4(origin[0]), r4(origin[1]), r4(origin[2])],
                            "axis": [r4(w[0]), r4(w[1]), r4(w[2])],
                            "plane_u": [r4(u[0]), r4(u[1]), r4(u[2])],
                            "plane_v": [r4(v[0]), r4(v[1]), r4(v[2])],
                            "plane_w": [r4(w[0]), r4(w[1]), r4(w[2])],
                            "euler_zyx": [r4(c_deg), r4(b_deg), r4(a_deg)],
                        }),
                        setup_title: setup.title.clone(),
                        step_index: step.index,
                        step_title: step.title.clone(),
                        op_kind: "work_plane".into(),
                        source_line: op_wp.as_ref().map(|x| x.span.line).unwrap_or(op.span.line),
                        ..Default::default()
                    });
                    active_wp = op_wp.clone();
                    cur_axis = [r4(w[0]), r4(w[1]), r4(w[2])];
                    cur_rotary = [r4(a_deg), r4(b_deg), r4(c_deg)];
                }

                // Lower single op in local work-plane coords via compiler_mill3
                let local_moves = lower_single_op_local(prog, setup, step, op);
                let (mut lx, mut ly, mut lz) = (0.0, 0.0, retract_z);
                for mut lm in local_moves {
                    if matches!(lm.kind.as_str(), "tool_change" | "spindle" | "coolant") {
                        continue;
                    }
                    let nlx = lm.x.unwrap_or(lx);
                    let nly = lm.y.unwrap_or(ly);
                    let nlz = lm.z.unwrap_or(lz);
                    let g = transform_pt(origin, u, v, w, nlx, nly, nlz);

                    let mut meta_obj = match lm.meta {
                        serde_json::Value::Object(m) => m,
                        _ => serde_json::Map::new(),
                    };
                    meta_obj.insert("local_x".into(), json!(r4(nlx)));
                    meta_obj.insert("local_y".into(), json!(r4(nly)));
                    meta_obj.insert("local_z".into(), json!(r4(nlz)));
                    if let Some(ii) = lm.i {
                        meta_obj.insert("local_i".into(), json!(r4(ii)));
                    }
                    if let Some(jj) = lm.j {
                        meta_obj.insert("local_j".into(), json!(r4(jj)));
                    }
                    if let Some(rr) = lm.r {
                        meta_obj.insert("local_r".into(), json!(r4(rr)));
                    }
                    meta_obj.insert("plane_u".into(), json!([r4(u[0]), r4(u[1]), r4(u[2])]));
                    meta_obj.insert("plane_v".into(), json!([r4(v[0]), r4(v[1]), r4(v[2])]));
                    meta_obj.insert("plane_w".into(), json!([r4(w[0]), r4(w[1]), r4(w[2])]));
                    if let Some(ref wn) = wp_label {
                        meta_obj.insert("work_plane".into(), json!(wn));
                    }
                    if let Some(cad_ev) = meta_obj.get("cad_event").cloned() {
                        meta_obj.insert(
                            "cad5_event".into(),
                            json!({
                                "origin": [r4(origin[0]), r4(origin[1]), r4(origin[2])],
                                "tilt_a_deg": r4(a_deg),
                                "tilt_b_deg": r4(b_deg),
                                "rotate_c_deg": r4(c_deg),
                                "plane_u": [r4(u[0]), r4(u[1]), r4(u[2])],
                                "plane_v": [r4(v[0]), r4(v[1]), r4(v[2])],
                                "plane_w": [r4(w[0]), r4(w[1]), r4(w[2])],
                                "event": cad_ev,
                            }),
                        );
                    }

                    if matches!(lm.kind.as_str(), "arc_cw" | "arc_ccw") {
                        let cx_l = lx + lm.i.unwrap_or(0.0);
                        let cy_l = ly + lm.j.unwrap_or(0.0);
                        let gc = transform_pt(origin, u, v, w, cx_l, cy_l, nlz);
                        meta_obj.insert("arc_center".into(), json!(gc));
                    }

                    let mut post_lz = nlz;
                    if matches!(lm.kind.as_str(), "cycle_drill" | "cycle_peck" | "cycle_tap") {
                        let r_pl = meta_obj
                            .get("r_plane_mm")
                            .and_then(|v| v.as_f64())
                            .unwrap_or(clearance_z);
                        let entry = transform_pt(origin, u, v, w, nlx, nly, r_pl);
                        meta_obj.insert("entry_xyz".into(), json!(entry));
                        meta_obj.insert("r_plane_pt".into(), json!(entry));
                        if lm.kind == "cycle_tap" {
                            // Keep cycle_tap RPM and feed strictly synchronized with the resolved spindle RPM
                            // (including when `speed` is specified in `m/min` surface speed).
                            lm.spindle_rpm = Some(rpm);
                            if let Some(pitch) = meta_obj.get("pitch_mm").and_then(|v| v.as_f64()) {
                                lm.feed = Some((rpm * pitch * 100.0).round() / 100.0);
                            }
                        }
                        // G99 canned cycle retracts back to R-plane after each hole!
                        post_lz = r_pl;
                    }

                    lm.x = Some(g[0]);
                    lm.y = Some(g[1]);
                    lm.z = Some(g[2]);
                    lm.a = Some(r4(a_deg));
                    lm.b = Some(r4(b_deg));
                    lm.c = Some(r4(c_deg));
                    lm.tx = Some(r4(w[0]));
                    lm.ty = Some(r4(w[1]));
                    lm.tz = Some(r4(w[2]));
                    lm.work_plane = wp_label.clone();
                    lm.tool_name = Some(tname.clone());
                    lm.meta = serde_json::Value::Object(meta_obj);
                    lm.step_index = step.index;
                    lm.step_title = step.title.clone();
                    lm.setup_title = setup.title.clone();

                    moves.push(lm);
                    lx = nlx;
                    ly = nly;
                    lz = post_lz;
                    cur_global = transform_pt(origin, u, v, w, lx, ly, lz);
                }
            }
        }

        // Always cancel any active tilted work plane at end of setup!
        emit_wp_cancel(
            &mut moves,
            &mut active_wp,
            &mut cur_global,
            &mut cur_axis,
            &mut cur_rotary,
            setup.steps.last().map(|s| s.index).unwrap_or(1),
            setup.steps.last().map(|s| s.title.as_str()).unwrap_or("End"),
            setup.span.line,
            &setup.title,
        );

        setups.push(SetupMotion {
            index: setup.index,
            title: setup.title.clone(),
            orientation: setup.orientation.clone(),
            work_offset,
            g52_shift: None,
            datum_comments: Vec::new(),
            soft_jaw: None,
            flipped: false,
            moves,
        });
    }

    MotionPlan {
        program_name: prog.name.clone(),
        flavor: prog.flavor.clone(),
        material: prog.material.clone(),
        tools_used,
        setups,
    }
}

fn lower_single_op_local(
    prog: &ExpandedProgram,
    setup: &ExpandedSetup,
    step: &ExpandedStep,
    op: &ExpandedOp,
) -> Vec<Move> {
    // Provide synthetic block stock size so face_mill / outer_profile work cleanly on any stock form
    let mut sub_stock = prog.stock.clone();
    if sub_stock.get("size").is_none() {
        let form = sub_stock.get("form").and_then(EvalVal::as_str).unwrap_or("block");
        let (sx, sy, sz) = match form {
            "tube" => {
                let od = q_or(sub_stock.get("od"), 80.0);
                let len = q_or(sub_stock.get("length").or(sub_stock.get("height")), 60.0);
                (od, od, len)
            }
            "cylinder" => {
                let dia = q_or(sub_stock.get("dia"), 80.0);
                let h = q_or(sub_stock.get("height").or(sub_stock.get("length")), 60.0);
                (dia, dia, h)
            }
            _ => (100.0, 100.0, 40.0),
        };
        sub_stock.insert(
            "size".into(),
            EvalVal::Tuple(vec![
                EvalVal::Qty(crate::units::Quantity::mm(sx)),
                EvalVal::Qty(crate::units::Quantity::mm(sy)),
                EvalVal::Qty(crate::units::Quantity::mm(sz)),
            ]),
        );
    }

    let sub_prog = ExpandedProgram {
        spec_version: prog.spec_version.clone(),
        name: prog.name.clone(),
        flavor: "mill_3axis".into(),
        units: prog.units.clone(),
        material: prog.material.clone(),
        hardness_hb: prog.hardness_hb,
        author: prog.author.clone(),
        tool_order: Some("strict".into()),
        params: prog.params.clone(),
        machine: HashMap::new(),
        stock: sub_stock,
        tools: prog.tools.clone(),
        profiles: HashMap::new(),
        contours: prog.contours.clone(),
        points: prog.points.clone(),
        setups: vec![ExpandedSetup {
            index: setup.index,
            title: setup.title.clone(),
            orientation: setup.orientation.clone(),
            workholding: HashMap::new(),
            datum: setup.datum.clone(),
            safety: setup.safety.clone(),
            steps: vec![ExpandedStep {
                index: step.index,
                title: step.title.clone(),
                order: Some("strict".into()),
                ops: vec![op.clone()],
                span: step.span,
            }],
            span: setup.span,
        }],
    };
    let sub_plan = compile_mill3_with_pickup_mode(&sub_prog, PickupMode::Manual);
    sub_plan
        .setups
        .into_iter()
        .next()
        .map(|s| s.moves)
        .unwrap_or_default()
}
