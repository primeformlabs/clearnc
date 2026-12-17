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

use crate::compiler_mill3::{
    build_mill_tool_ref_meta, compile_mill3_with_initial_cut_z, resolve_op_datum_pickup,
    resolve_setup_has_probe, PickupMode, TouchProbeSpec,
};
use crate::expander::{EvalVal, ExpandedOp, ExpandedProgram, ExpandedSetup, ExpandedStep, WorkPlaneSpec};
use crate::motion::{MotionPlan, Move, SetupMotion};
use crate::validator::{
    program_uses_mill_referencing, resolve_datum_anchor, resolve_length_ref, MillLengthRef,
};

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

/// Compute a pure `+w` tool-axis retract target `(safe_global, local_x, local_y, target_local_z, delta)`
/// for cancelling a tilted work plane from `cur_global` to at least `retract_z` along the plane's unit
/// tool axis `w`. Returns `None` when the tool is already at or above `retract_z`.
pub fn compute_wp_cancel_retract(
    origin: [f64; 3],
    tilt_a_deg: f64,
    tilt_b_deg: f64,
    rotate_c_deg: f64,
    cur_global: [f64; 3],
    retract_z: f64,
) -> Option<([f64; 3], f64, f64, f64, f64)> {
    let (u, v, w) = work_plane_basis(tilt_a_deg, tilt_b_deg, rotate_c_deg);
    let rel = [
        cur_global[0] - origin[0],
        cur_global[1] - origin[1],
        cur_global[2] - origin[2],
    ];
    let cur_lx = rel[0] * u[0] + rel[1] * u[1] + rel[2] * u[2];
    let cur_ly = rel[0] * v[0] + rel[1] * v[1] + rel[2] * v[2];
    let cur_lz = rel[0] * w[0] + rel[1] * w[1] + rel[2] * w[2];
    let delta = retract_z - cur_lz;
    if delta <= 1e-4 {
        return None;
    }
    let safe_pt = [
        r4(cur_global[0] + w[0] * delta),
        r4(cur_global[1] + w[1] * delta),
        r4(cur_global[2] + w[2] * delta),
    ];
    Some((safe_pt, r4(cur_lx), r4(cur_ly), r4(retract_z), delta))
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

pub(crate) fn op_spindle_rpm(prog: &ExpandedProgram, op: &ExpandedOp, tool_name: &str) -> f64 {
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
                    op.fields
                        .get("spec")
                        .or_else(|| tool.and_then(|t| t.get("spec")))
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
    crate::surf3d_opt::work_planes_geometrically_same(a.as_ref(), b.as_ref())
}

fn op_z_top(op: &ExpandedOp) -> f64 {
    q_or(
        op.fields
            .get("z_top")
            .or_else(|| op.fields.get("z_face"))
            .or_else(|| op.fields.get("from_z")),
        0.0,
    )
}

fn is_standard_3plus2_op(op: &ExpandedOp) -> bool {
    !matches!(
        op.kind.as_str(),
        "check_tool"
            | "locate_datum"
            | "sampled_5axis"
            | "clamp_swap"
            | "reclamp"
            | "datum_pickup"
            | "dwell"
    ) && op_tool_name(op).is_some()
}

fn extract_stock_aabb_3d(prog: &ExpandedProgram) -> Option<crate::surf3d_opt::Aabb3D> {
    let form = prog
        .stock
        .get("form")
        .and_then(EvalVal::as_str)
        .unwrap_or("block");
    match form {
        "tube" => {
            let r = q_or(prog.stock.get("od"), 80.0) * 0.5;
            let h = q_or(prog.stock.get("length").or(prog.stock.get("height")), 60.0);
            Some(crate::surf3d_opt::Aabb3D {
                min: [-r, -r, -h],
                max: [r, r, 0.0],
            })
        }
        "cylinder" => {
            let r = q_or(prog.stock.get("dia"), 80.0) * 0.5;
            let h = q_or(prog.stock.get("height").or(prog.stock.get("length")), 60.0);
            Some(crate::surf3d_opt::Aabb3D {
                min: [-r, -r, -h],
                max: [r, r, 0.0],
            })
        }
        _ => {
            if let Some(EvalVal::Tuple(items)) = prog.stock.get("size") {
                if items.len() == 3 {
                    let sx = items[0].as_qty().map(|q| q.value)?;
                    let sy = items[1].as_qty().map(|q| q.value)?;
                    let sz = items[2].as_qty().map(|q| q.value)?;
                    return Some(crate::surf3d_opt::Aabb3D {
                        min: [-sx * 0.5, -sy * 0.5, -sz],
                        max: [sx * 0.5, sy * 0.5, 0.0],
                    });
                }
            }
            None
        }
    }
}

fn extract_setup_keepouts_3d(setup: &ExpandedSetup) -> Vec<crate::surf3d_opt::Aabb3D> {
    let mut out = Vec::new();
    let Some(EvalVal::List(items)) = setup.workholding.get("keep_out") else {
        return out;
    };
    let as_xyz = |v: Option<&EvalVal>| -> Option<[f64; 3]> {
        let EvalVal::Tuple(t) = v? else { return None; };
        if t.len() != 3 {
            return None;
        }
        Some([
            t[0].as_qty()?.value,
            t[1].as_qty()?.value,
            t[2].as_qty()?.value,
        ])
    };
    let as_xy = |v: Option<&EvalVal>| -> Option<(f64, f64)> {
        let EvalVal::Tuple(t) = v? else { return None; };
        if t.len() < 2 {
            return None;
        }
        Some((t[0].as_qty()?.value, t[1].as_qty()?.value))
    };
    for it in items {
        let EvalVal::Call { kwargs, .. } = it else { continue; };
        let z_min = q_or(
            kwargs.get("z_min").or_else(|| kwargs.get("z_bottom")),
            0.0,
        );
        let z_max = q_or(kwargs.get("z_top"), 16.0);
        let (zlo, zhi) = (z_min.min(z_max), z_min.max(z_max));

        if let Some(poly_val) = kwargs
            .get("polygon")
            .or_else(|| kwargs.get("points"))
            .or_else(|| kwargs.get("vertices"))
        {
            let verts = crate::geom2d::parse_eval_vertices(Some(poly_val), kwargs.get("bulges"));
            let pts = crate::geom2d::tessellate_loop(&verts, crate::geom2d::DEFAULT_ARC_SEGS);
            if let Some((x0, x1, y0, y1)) = crate::geom2d::polygon_bounds(&pts) {
                out.push(crate::surf3d_opt::Aabb3D {
                    min: [x0, y0, zlo],
                    max: [x1, y1, zhi],
                });
                continue;
            }
        }
        if let (Some(a), Some(b)) = (as_xyz(kwargs.get("from")), as_xyz(kwargs.get("to"))) {
            out.push(crate::surf3d_opt::Aabb3D {
                min: [a[0].min(b[0]), a[1].min(b[1]), a[2].min(b[2])],
                max: [a[0].max(b[0]), a[1].max(b[1]), a[2].max(b[2])],
            });
        } else if let (Some(c), Some(s)) = (as_xyz(kwargs.get("center")), as_xyz(kwargs.get("size"))) {
            let hx = s[0].abs() * 0.5;
            let hy = s[1].abs() * 0.5;
            let hz = s[2].abs() * 0.5;
            out.push(crate::surf3d_opt::Aabb3D {
                min: [c[0] - hx, c[1] - hy, c[2] - hz],
                max: [c[0] + hx, c[1] + hy, c[2] + hz],
            });
        } else if let (Some(a), Some(b)) = (as_xy(kwargs.get("from")), as_xy(kwargs.get("to"))) {
            out.push(crate::surf3d_opt::Aabb3D {
                min: [a.0.min(b.0), a.1.min(b.1), zlo],
                max: [a.0.max(b.0), a.1.max(b.1), zhi],
            });
        } else if let (Some((cx, cy)), Some((sx, sy))) =
            (as_xy(kwargs.get("center")), as_xy(kwargs.get("size")))
        {
            let hx = sx.abs() * 0.5;
            let hy = sy.abs() * 0.5;
            out.push(crate::surf3d_opt::Aabb3D {
                min: [cx - hx, cy - hy, zlo],
                max: [cx + hx, cy + hy, zhi],
            });
        }
    }
    out
}

fn extract_prog_c_limits(prog: &ExpandedProgram) -> Option<[f64; 2]> {
    match prog.machine.get("c_limits") {
        Some(EvalVal::Range(lo, hi)) => {
            let a = lo.as_qty()?.value;
            let b = hi.as_qty()?.value;
            Some([a.min(b), a.max(b)])
        }
        _ => None,
    }
}

fn op_local_start_xy(local_moves: &[Move]) -> Option<(f64, f64)> {
    for m in local_moves {
        if matches!(m.kind.as_str(), "tool_change" | "spindle" | "coolant") {
            continue;
        }
        if m.x.is_some() || m.y.is_some() {
            return Some((m.x.unwrap_or(0.0), m.y.unwrap_or(0.0)));
        }
    }
    None
}

fn op_local_end_xy(local_moves: &[Move]) -> (f64, f64) {
    let mut lx = 0.0;
    let mut ly = 0.0;
    for m in local_moves {
        if matches!(m.kind.as_str(), "tool_change" | "spindle" | "coolant") {
            continue;
        }
        if let Some(x) = m.x {
            lx = x;
        }
        if let Some(y) = m.y {
            ly = y;
        }
    }
    (lx, ly)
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
    compile_mill5_with_pickup_mode(prog, PickupMode::Manual)
}

pub fn compile_mill5_with_pickup_mode(
    prog: &ExpandedProgram,
    pickup_mode: PickupMode,
) -> MotionPlan {
    let uses_phase3_ref = program_uses_mill_referencing(prog);
    let mut tools_used = Vec::new();
    let mut setups = Vec::new();
    let clr_sphere_default = q_or(prog.machine.get("clearance_sphere_rad"), 120.0);
    let stock_aabb = extract_stock_aabb_3d(prog);
    let prog_c_limits = extract_prog_c_limits(prog);

    for setup in &prog.setups {
        let retract_z = q_or(setup.safety.get("retract_z"), 30.0);
        let clearance_z = q_or(setup.safety.get("clearance_z"), 2.0);
        let clr_sphere = q_or(setup.safety.get("clearance_sphere_rad"), clr_sphere_default);
        let setup_keepouts = extract_setup_keepouts_3d(setup);
        let cut_dir = setup
            .safety
            .get("cut_direction")
            .and_then(EvalVal::as_str)
            .unwrap_or("climb");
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
        let mut wp_deepest_cut_z: HashMap<String, f64> = HashMap::new();
        let mut cur_global = [0.0, 0.0, retract_z.max(clr_sphere * 0.5)];
        let mut cur_axis = [0.0, 0.0, 1.0];
        let mut cur_rotary = [0.0, 0.0, 0.0];

        let emit_wp_cancel = |moves: &mut Vec<Move>,
                              active_wp: &mut Option<WorkPlaneSpec>,
                              active_tool_name: Option<&str>,
                              cur_global: &mut [f64; 3],
                              cur_axis: &mut [f64; 3],
                              cur_rotary: &mut [f64; 3],
                              step_index: usize,
                              step_title: &str,
                              source_line: usize,
                              setup_title: &str| {
            if let Some(prev_wp) = active_wp.take() {
                // Retract strictly along the current tool axis (+w) to `retract_z` whenever
                // the tool is still below `retract_z` before cancelling G68.2 / CYCLE800 / G254
                // (zero lateral drift in local u/v; avoids redundant motion when already retracted).
                let (u, v, w) = work_plane_basis(prev_wp.tilt_a_deg, prev_wp.tilt_b_deg, prev_wp.rotate_c_deg);
                if active_tool_name.is_some() {
                    if let Some((safe_pt, cur_lx, cur_ly, target_lz, _delta)) =
                        compute_wp_cancel_retract(
                            prev_wp.origin_mm,
                            prev_wp.tilt_a_deg,
                            prev_wp.tilt_b_deg,
                            prev_wp.rotate_c_deg,
                            *cur_global,
                            retract_z,
                        )
                    {
                        moves.push(Move {
                            kind: "rapid".into(),
                            x: Some(safe_pt[0]),
                            y: Some(safe_pt[1]),
                            z: Some(safe_pt[2]),
                            a: Some(r4(prev_wp.tilt_a_deg)),
                            b: Some(r4(prev_wp.tilt_b_deg)),
                            c: Some(r4(prev_wp.rotate_c_deg)),
                            tx: Some(r4(w[0])),
                            ty: Some(r4(w[1])),
                            tz: Some(r4(w[2])),
                            work_plane: Some(prev_wp.name.clone()),
                            tool_name: active_tool_name.map(str::to_string),
                            meta: json!({
                                "retract": true,
                                "wp_cancel_retract": true,
                                "local_x": cur_lx,
                                "local_y": cur_ly,
                                "local_z": target_lz,
                                "plane_u": [r4(u[0]), r4(u[1]), r4(u[2])],
                                "plane_v": [r4(v[0]), r4(v[1]), r4(v[2])],
                                "plane_w": [r4(w[0]), r4(w[1]), r4(w[2])],
                                "work_plane": prev_wp.name,
                            }),
                            setup_title: setup_title.to_string(),
                            step_index,
                            step_title: step_title.to_string(),
                            op_kind: "work_plane".into(),
                            source_line,
                            ..Default::default()
                        });
                        *cur_global = safe_pt;
                    }
                }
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
                        "retract_z": r4(retract_z),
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
                    active_tool.as_deref(),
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
                let tc_meta = if uses_phase3_ref {
                    let empty_tool = HashMap::new();
                    let tf = prog.tools.get(tname).unwrap_or(&empty_tool);
                    build_mill_tool_ref_meta(setup, tname, tf, cut_dir)
                } else {
                    json!({ "tool": tname })
                };
                moves.push(Move {
                    kind: "tool_change".into(),
                    tool_name: Some(tname.to_string()),
                    meta: tc_meta,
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

        let flat_ops: Vec<(&ExpandedStep, &ExpandedOp)> = setup
            .steps
            .iter()
            .flat_map(|st| st.ops.iter().map(move |op| (st, op)))
            .collect();
        let mut prev_short_link: Option<(f64, f64, f64)> = None;
        let mut cached_next_local: Option<(usize, Vec<Move>)> = None;

        for (flat_idx, &(step, op)) in flat_ops.iter().enumerate() {
                if op.kind == "check_tool" {
                    prev_short_link = None;
                    let chk_tool = op.fields.get("tool").and_then(EvalVal::as_str).unwrap_or("").to_string();
                    let mode = op.fields.get("mode").and_then(EvalVal::as_str).unwrap_or("breakage");
                    let tol = q_or(op.fields.get("tol"), 0.1);
                    let manual_note = op.fields.get("manual_note").and_then(EvalVal::as_str).unwrap_or("");
                    if !chk_tool.is_empty() && !tools_used.contains(&chk_tool) {
                        tools_used.push(chk_tool.clone());
                    }
                    emit_wp_cancel(
                        &mut moves,
                        &mut active_wp,
                        active_tool.as_deref(),
                        &mut cur_global,
                        &mut cur_axis,
                        &mut cur_rotary,
                        step.index,
                        &step.title,
                        op.span.line,
                        &setup.title,
                    );
                    moves.push(Move {
                        kind: "coolant".into(),
                        coolant: Some("off".into()),
                        setup_title: setup.title.clone(),
                        step_index: step.index,
                        step_title: step.title.clone(),
                        op_kind: op.kind.clone(),
                        source_line: op.span.line,
                        ..Default::default()
                    });
                    moves.push(Move {
                        kind: "spindle".into(),
                        spindle_dir: Some("stop".into()),
                        setup_title: setup.title.clone(),
                        step_index: step.index,
                        step_title: step.title.clone(),
                        op_kind: op.kind.clone(),
                        source_line: op.span.line,
                        ..Default::default()
                    });
                    active_rpm = None;
                    active_coolant = None;
                    if resolve_setup_has_probe(prog, setup, pickup_mode) {
                        if !chk_tool.is_empty() && active_tool.as_deref() != Some(chk_tool.as_str()) {
                            let empty_tool = HashMap::new();
                            let tf = prog.tools.get(&chk_tool).unwrap_or(&empty_tool);
                            let tc_meta = if uses_phase3_ref {
                                build_mill_tool_ref_meta(setup, &chk_tool, tf, cut_dir)
                            } else {
                                json!({ "tool": chk_tool })
                            };
                            moves.push(Move {
                                kind: "tool_change".into(),
                                tool_name: Some(chk_tool.clone()),
                                meta: tc_meta,
                                setup_title: setup.title.clone(),
                                step_index: step.index,
                                step_title: step.title.clone(),
                                op_kind: op.kind.clone(),
                                source_line: op.span.line,
                                ..Default::default()
                            });
                            active_tool = Some(chk_tool.clone());
                        }
                        moves.push(Move {
                            kind: "check_tool".into(),
                            tool_name: Some(chk_tool.clone()),
                            meta: json!({
                                "tool_name": chk_tool,
                                "mode": mode,
                                "tol_mm": tol,
                                "probe": true,
                            }),
                            setup_title: setup.title.clone(),
                            step_index: step.index,
                            step_title: step.title.clone(),
                            op_kind: op.kind.clone(),
                            source_line: op.span.line,
                            ..Default::default()
                        });
                    } else {
                        let reason = if !manual_note.trim().is_empty() {
                            manual_note.trim().to_string()
                        } else {
                            format!(
                                "OPERATOR CHECK: INSPECT TOOL '{}' FOR {} (TOL {:.3}MM)",
                                chk_tool.to_ascii_uppercase(),
                                mode.to_ascii_uppercase(),
                                tol
                            )
                        };
                        moves.push(Move {
                            kind: "optional_stop".into(),
                            tool_name: Some(chk_tool.clone()),
                            meta: json!({
                                "tool_name": chk_tool,
                                "mode": mode,
                                "tol_mm": tol,
                                "probe": false,
                                "reason": reason,
                            }),
                            setup_title: setup.title.clone(),
                            step_index: step.index,
                            step_title: step.title.clone(),
                            op_kind: op.kind.clone(),
                            source_line: op.span.line,
                            ..Default::default()
                        });
                    }
                    continue;
                }

                if op.kind == "locate_datum" {
                    prev_short_link = None;
                    let op_wp = op.work_plane.clone();
                    let tilted = wp_is_tilted(&op_wp);
                    let wo = op
                        .fields
                        .get("work_offset")
                        .and_then(EvalVal::as_str)
                        .filter(|s| !s.is_empty())
                        .unwrap_or(&work_offset)
                        .to_string();
                    let wo_num: u64 = wo
                        .trim()
                        .trim_start_matches('G')
                        .trim_start_matches('g')
                        .parse()
                        .unwrap_or(53 + setup.index as u64);
                    let (resolved_pickup, probe_tool) =
                        resolve_op_datum_pickup(prog, setup, op, pickup_mode);
                    let manual_method = op
                        .fields
                        .get("manual_method")
                        .and_then(EvalVal::as_str)
                        .unwrap_or("edge_finder")
                        .to_string();
                    let manual_note = op
                        .fields
                        .get("manual_note")
                        .and_then(EvalVal::as_str)
                        .unwrap_or("")
                        .to_string();
                    let tol = q_or(op.fields.get("tol"), 0.1);
                    let use_probe = resolved_pickup == PickupMode::Probe && !probe_tool.is_empty();

                    // Switch work_plane only if needed; preserve active tilted plane across ops!
                    if !wp_same(&active_wp, &op_wp) {
                        emit_wp_cancel(
                            &mut moves,
                            &mut active_wp,
                            active_tool.as_deref(),
                            &mut cur_global,
                            &mut cur_axis,
                            &mut cur_rotary,
                            step.index,
                            &step.title,
                            op.span.line,
                            &setup.title,
                        );
                    }

                    if use_probe {
                        if !tools_used.contains(&probe_tool) {
                            tools_used.push(probe_tool.clone());
                        }
                        if active_tool.as_deref() != Some(probe_tool.as_str()) {
                            // Never change tools while TWP is active
                            emit_wp_cancel(
                                &mut moves,
                                &mut active_wp,
                                active_tool.as_deref(),
                                &mut cur_global,
                                &mut cur_axis,
                                &mut cur_rotary,
                                step.index,
                                &step.title,
                                op.span.line,
                                &setup.title,
                            );
                            let empty_tool = HashMap::new();
                            let tf = prog.tools.get(&probe_tool).unwrap_or(&empty_tool);
                            let tc_meta = if uses_phase3_ref {
                                build_mill_tool_ref_meta(setup, &probe_tool, tf, cut_dir)
                            } else {
                                json!({ "tool": probe_tool })
                            };
                            moves.push(Move {
                                kind: "tool_change".into(),
                                tool_name: Some(probe_tool.clone()),
                                meta: tc_meta,
                                setup_title: setup.title.clone(),
                                step_index: step.index,
                                step_title: step.title.clone(),
                                op_kind: op.kind.clone(),
                                source_line: op.span.line,
                                ..Default::default()
                            });
                            active_tool = Some(probe_tool.clone());
                        }
                        moves.push(Move {
                            kind: "coolant".into(),
                            coolant: Some("off".into()),
                            tool_name: Some(probe_tool.clone()),
                            setup_title: setup.title.clone(),
                            step_index: step.index,
                            step_title: step.title.clone(),
                            op_kind: op.kind.clone(),
                            source_line: op.span.line,
                            ..Default::default()
                        });
                        moves.push(Move {
                            kind: "spindle".into(),
                            spindle_dir: Some("stop".into()),
                            tool_name: Some(probe_tool.clone()),
                            setup_title: setup.title.clone(),
                            step_index: step.index,
                            step_title: step.title.clone(),
                            op_kind: op.kind.clone(),
                            source_line: op.span.line,
                            ..Default::default()
                        });
                        active_rpm = None;
                        active_coolant = None;
                    }

                    let (origin, a_deg, b_deg, c_deg, wp_label) = if let Some(ref wp) = op_wp {
                        (wp.origin_mm, wp.tilt_a_deg, wp.tilt_b_deg, wp.rotate_c_deg, Some(wp.name.clone()))
                    } else {
                        ([0.0, 0.0, 0.0], 0.0, 0.0, 0.0, None)
                    };
                    let (u, v, w) = work_plane_basis(a_deg, b_deg, c_deg);

                    if tilted && !wp_same(&active_wp, &op_wp) {
                        active_wp_idx += 1;
                        let wname = wp_label.clone().unwrap_or_else(|| format!("Plane_{active_wp_idx}"));
                        let mut wp_meta = json!({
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
                        });
                        if let Some(cl) = prog_c_limits {
                            wp_meta["c_limits_deg"] = json!([r4(cl[0]), r4(cl[1])]);
                        }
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
                            tool_name: active_tool.clone(),
                            meta: wp_meta,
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

                    if use_probe {
                        let probe_spec = TouchProbeSpec::from_program(prog, &probe_tool);
                        let probe_start_idx = moves.len();
                        let safe_g = transform_pt(origin, u, v, w, 0.0, 0.0, retract_z);
                        let p_clr = transform_pt(origin, u, v, w, 0.0, 0.0, clearance_z.max(5.0));
                        let probe_base = Move {
                            kind: "probe".into(),
                            a: Some(r4(a_deg)),
                            b: Some(r4(b_deg)),
                            c: Some(r4(c_deg)),
                            tx: Some(r4(w[0])),
                            ty: Some(r4(w[1])),
                            tz: Some(r4(w[2])),
                            work_plane: wp_label.clone(),
                            tool_name: Some(probe_tool.clone()),
                            setup_title: setup.title.clone(),
                            step_index: step.index,
                            step_title: step.title.clone(),
                            op_kind: op.kind.clone(),
                            source_line: op.span.line,
                            ..Default::default()
                        };
                        moves.push(Move {
                            x: Some(safe_g[0]),
                            y: Some(safe_g[1]),
                            z: Some(safe_g[2]),
                            meta: json!({
                                "probe_cycle": "on",
                                "work_offset": wo,
                                "work_offset_num": wo_num,
                                "tilted": tilted,
                                "local_x": 0.0,
                                "local_y": 0.0,
                                "local_z": retract_z,
                            }),
                            ..probe_base.clone()
                        });
                        moves.push(Move {
                            x: Some(p_clr[0]),
                            y: Some(p_clr[1]),
                            z: Some(p_clr[2]),
                            feed: Some(probe_spec.approach_feed_mm_min),
                            meta: json!({
                                "probe_cycle": "protected",
                                "work_offset": wo,
                                "work_offset_num": wo_num,
                                "tilted": tilted,
                                "local_x": 0.0,
                                "local_y": 0.0,
                                "local_z": clearance_z.max(5.0),
                            }),
                            ..probe_base.clone()
                        });
                        if let Some(EvalVal::Call { name, kwargs, .. }) = op.fields.get("xy") {
                            let dia = q_or(kwargs.get("dia").or_else(|| kwargs.get("nominal_dia")), 20.0);
                            let cyc = match name.as_str() {
                                "boss" => "boss",
                                "rect_web" => "rect_web",
                                "rect_pocket" => "rect_pocket",
                                _ => "bore",
                            };
                            moves.push(Move {
                                x: Some(p_clr[0]),
                                y: Some(p_clr[1]),
                                z: Some(p_clr[2]),
                                meta: json!({
                                    "probe_cycle": cyc,
                                    "dia_mm": dia,
                                    "tol_mm": tol,
                                    "work_offset": wo,
                                    "work_offset_num": wo_num,
                                    "tilted": tilted,
                                    "local_x": 0.0,
                                    "local_y": 0.0,
                                    "local_z": clearance_z.max(5.0),
                                }),
                                ..probe_base.clone()
                            });
                        }
                        if op.fields.contains_key("z") || !op.fields.contains_key("xy") {
                            let z_surf = match op.fields.get("z") {
                                Some(EvalVal::Call { kwargs, .. }) => {
                                    q_or(kwargs.get("z").or_else(|| kwargs.get("expected_z")), 0.0)
                                }
                                _ => 0.0,
                            };
                            moves.push(Move {
                                x: Some(p_clr[0]),
                                y: Some(p_clr[1]),
                                z: Some(p_clr[2]),
                                meta: json!({
                                    "probe_cycle": "surface_z",
                                    "z_surface_mm": z_surf,
                                    "tol_mm": tol,
                                    "work_offset": wo,
                                    "work_offset_num": wo_num,
                                    "tilted": tilted,
                                    "local_x": 0.0,
                                    "local_y": 0.0,
                                    "local_z": clearance_z.max(5.0),
                                }),
                                ..probe_base.clone()
                            });
                        }
                        moves.push(Move {
                            x: Some(safe_g[0]),
                            y: Some(safe_g[1]),
                            z: Some(safe_g[2]),
                            meta: json!({
                                "probe_cycle": "off",
                                "work_offset": wo,
                                "work_offset_num": wo_num,
                                "tilted": tilted,
                                "local_x": 0.0,
                                "local_y": 0.0,
                                "local_z": retract_z,
                            }),
                            ..probe_base
                        });
                        for pmv in &mut moves[probe_start_idx..] {
                            if pmv.kind == "probe" {
                                probe_spec.inject_meta(&mut pmv.meta);
                                if !matches!(
                                    pmv.meta["probe_cycle"].as_str(),
                                    Some("on" | "protected" | "off")
                                ) {
                                    if let Some(mf) = probe_spec.measure_feed_mm_min {
                                        pmv.feed = Some(mf);
                                    }
                                }
                            }
                        }
                        cur_global = safe_g;
                    } else {
                        moves.push(Move {
                            kind: "coolant".into(),
                            coolant: Some("off".into()),
                            setup_title: setup.title.clone(),
                            step_index: step.index,
                            step_title: step.title.clone(),
                            op_kind: op.kind.clone(),
                            source_line: op.span.line,
                            ..Default::default()
                        });
                        moves.push(Move {
                            kind: "spindle".into(),
                            spindle_dir: Some("stop".into()),
                            setup_title: setup.title.clone(),
                            step_index: step.index,
                            step_title: step.title.clone(),
                            op_kind: op.kind.clone(),
                            source_line: op.span.line,
                            ..Default::default()
                        });
                        active_rpm = None;
                        active_coolant = None;
                        let plane_tag = wp_label.as_deref().unwrap_or("TOP");
                        let reason = if !manual_note.trim().is_empty() {
                            manual_note.trim().to_string()
                        } else if tilted {
                            format!(
                                "VERIFY TILTED PLANE '{}' DATUM {} ({})",
                                plane_tag.to_ascii_uppercase(),
                                wo,
                                manual_method.to_ascii_uppercase()
                            )
                        } else {
                            format!(
                                "VERIFY {} DATUM ({})",
                                wo,
                                manual_method.to_ascii_uppercase()
                            )
                        };
                        moves.push(Move {
                            kind: "pause".into(),
                            a: Some(r4(a_deg)),
                            b: Some(r4(b_deg)),
                            c: Some(r4(c_deg)),
                            tx: Some(r4(w[0])),
                            ty: Some(r4(w[1])),
                            tz: Some(r4(w[2])),
                            work_plane: wp_label.clone(),
                            meta: json!({
                                "mode": "manual",
                                "work_offset": wo,
                                "manual_method": manual_method,
                                "tilted": tilted,
                                "plane_name": plane_tag,
                                "reason": reason,
                            }),
                            setup_title: setup.title.clone(),
                            step_index: step.index,
                            step_title: step.title.clone(),
                            op_kind: op.kind.clone(),
                            source_line: op.span.line,
                            ..Default::default()
                        });
                    }
                    continue;
                }

                if op.kind == "sampled_5axis" {
                    prev_short_link = None;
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
                        active_tool.as_deref(),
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
                    let tool_ref = prog.tools.get(&tname);
                    let ball_center_shift = tool_ref
                        .filter(|tf| resolve_length_ref(tf) == MillLengthRef::BallCenter)
                        .map(|tf| {
                            let tt = tf.get("type").and_then(EvalVal::as_str).unwrap_or("");
                            if tt == "ball_end_mill" {
                                q_or(tf.get("dia"), 10.0) * 0.5
                            } else if tt == "bull_nose_end_mill" {
                                q_or(tf.get("tip_rad"), 0.0)
                            } else {
                                0.0
                            }
                        })
                        .unwrap_or(0.0);

                    let mut rtcp_meta = json!({
                        "rtcp": true,
                        "feed_mode": feed_mode,
                    });
                    if let Some(cl) = prog_c_limits {
                        rtcp_meta["c_limits_deg"] = json!([r4(cl[0]), r4(cl[1])]);
                    }
                    if ball_center_shift > 1e-6 {
                        rtcp_meta["length_ref"] = json!("ball_center");
                        rtcp_meta["ball_center_shift_mm"] = json!(ball_center_shift);
                    }
                    moves.push(Move {
                        kind: "rtcp_on".into(),
                        tool_name: Some(tname.clone()),
                        meta: rtcp_meta,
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

                            let mut mv_meta = json!({
                                "rtcp": true,
                                "frn": frn,
                            });
                            let (px, py, pz) = if ball_center_shift > 1e-6 {
                                mv_meta["length_ref"] = json!("ball_center");
                                mv_meta["ball_center_shift_mm"] = json!(ball_center_shift);
                                (
                                    r4(nx + axis[0] * ball_center_shift),
                                    r4(ny + axis[1] * ball_center_shift),
                                    r4(nz + axis[2] * ball_center_shift),
                                )
                            } else {
                                (r4(nx), r4(ny), r4(nz))
                            };

                            moves.push(Move {
                                kind: mv_kind.to_string(),
                                x: Some(px),
                                y: Some(py),
                                z: Some(pz),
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
                                meta: mv_meta,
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
                    let ret_dist = retract_z + ball_center_shift;
                    let ret_pt = [
                        r4(last_pt[0] + last_axis[0] * ret_dist),
                        r4(last_pt[1] + last_axis[1] * ret_dist),
                        r4(last_pt[2] + last_axis[2] * ret_dist),
                    ];
                    let mut ret_meta = json!({ "rtcp": true, "retract": true });
                    if ball_center_shift > 1e-6 {
                        ret_meta["length_ref"] = json!("ball_center");
                        ret_meta["ball_center_shift_mm"] = json!(ball_center_shift);
                    }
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
                        meta: ret_meta,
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
                if wp_changed || active_tool.as_deref() != Some(tname.as_str()) {
                    prev_short_link = None;
                }
                if wp_changed {
                    emit_wp_cancel(
                        &mut moves,
                        &mut active_wp,
                        active_tool.as_deref(),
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
                    let mut wp_meta = json!({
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
                    });
                    if let Some(cl) = prog_c_limits {
                        wp_meta["c_limits_deg"] = json!([r4(cl[0]), r4(cl[1])]);
                    }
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
                        meta: wp_meta,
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

                // Lower single op in local work-plane coords via compiler_mill3 (reusing lookahead cache if available)
                let wp_depth_key = op_wp
                    .as_ref()
                    .map(|wp| wp.name.clone())
                    .unwrap_or_else(|| "__top_z".into());
                let cur_wp_deepest = *wp_deepest_cut_z.get(&wp_depth_key).unwrap_or(&0.0);
                let raw_local = match cached_next_local.take() {
                    Some((ci, mv)) if ci == flat_idx => mv,
                    _ => lower_single_op_local(prog, setup, step, op, cur_wp_deepest),
                };
                let mut updated_wp_deepest = cur_wp_deepest;
                for mv in &raw_local {
                    if matches!(
                        mv.kind.as_str(),
                        "linear"
                            | "arc_cw"
                            | "arc_ccw"
                            | "cycle_drill"
                            | "cycle_peck"
                            | "cycle_bore"
                            | "cycle_ream"
                            | "cycle_tap"
                            | "cycle_helix_thread"
                    ) {
                        if let Some(z) = mv.z {
                            updated_wp_deepest = updated_wp_deepest.min(z);
                        }
                    }
                }
                wp_deepest_cut_z.insert(wp_depth_key, updated_wp_deepest);
                let mut local_moves: Vec<Move> = raw_local
                    .into_iter()
                    .filter(|m| !matches!(m.kind.as_str(), "tool_change" | "spindle" | "coolant"))
                    .collect();

                // Check whether the immediately following op stays on the EXACT same work plane
                // with the EXACT same tool, zero rotary change, and an obstacle-free in-plane link path.
                let next_short_link_z: Option<f64> = if let Some(&(next_step, next_op)) = flat_ops.get(flat_idx + 1) {
                    if is_standard_3plus2_op(next_op)
                        && op_tool_name(next_op).as_deref() == Some(tname.as_str())
                        && wp_same(&op_wp, &next_op.work_plane)
                        && (op_spindle_rpm(prog, next_op, &tname) - rpm).abs() <= 0.5
                        && op_coolant(next_op) == cool
                    {
                        let next_raw = lower_single_op_local(prog, setup, next_step, next_op, updated_wp_deepest);
                        let next_start = op_local_start_xy(&next_raw);
                        cached_next_local = Some((flat_idx + 1, next_raw));
                        if let Some(next_lxy) = next_start {
                            let cur_end_lxy = op_local_end_xy(&local_moves);
                            let tool_rad = prog
                                .tools
                                .get(&tname)
                                .and_then(|tf| tf.get("dia"))
                                .and_then(EvalVal::as_qty)
                                .map(|q| q.value * 0.5)
                                .unwrap_or(5.0);
                            crate::surf3d_opt::compute_safe_in_plane_link_z(
                                origin,
                                u,
                                v,
                                w,
                                cur_end_lxy,
                                next_lxy,
                                op_z_top(op),
                                op_z_top(next_op),
                                clearance_z,
                                retract_z,
                                tool_rad,
                                stock_aabb.as_ref(),
                                &setup_keepouts,
                            )
                        } else {
                            None
                        }
                    } else {
                        None
                    }
                } else {
                    None
                };

                // Apply incoming in-plane short link from previous same-plane same-tool op:
                // skip redundant leading retract_z rapid and traverse directly at local clearance height.
                let (mut lx, mut ly, mut lz) = if let Some((plx, ply, in_link_z)) = prev_short_link.take() {
                    while let Some(first) = local_moves.first() {
                        if first.kind == "rapid"
                            && first.x.is_none()
                            && first.y.is_none()
                            && first.z.is_some_and(|zv| zv >= in_link_z - 1e-4)
                        {
                            local_moves.remove(0);
                        } else {
                            break;
                        }
                    }
                    if let Some(first) = local_moves.first_mut() {
                        if first.kind == "rapid" && (first.x.is_some() || first.y.is_some()) {
                            if first.z.is_some_and(|zv| zv > in_link_z + 1e-3) {
                                first.z = Some(in_link_z);
                            }
                            if let serde_json::Value::Object(ref mut m) = first.meta {
                                m.insert("in_plane_short_link".into(), json!(true));
                            } else {
                                first.meta = json!({ "in_plane_short_link": true });
                            }
                        }
                    }
                    (plx, ply, in_link_z)
                } else {
                    (0.0, 0.0, retract_z)
                };

                // Apply outgoing in-plane short link to the next same-plane same-tool op:
                // replace trailing full retract_z rapids with a clean lift to local_link_z.
                if let Some(out_link_z) = next_short_link_z {
                    while let Some(last) = local_moves.last() {
                        let is_trailing_retract = last.kind == "rapid"
                            && last.x.is_none()
                            && last.y.is_none()
                            && (last.op_kind == "setup_end"
                                || last.z.is_some_and(|zv| zv >= out_link_z - 1e-4));
                        if is_trailing_retract {
                            local_moves.pop();
                        } else {
                            break;
                        }
                    }
                    local_moves.push(Move {
                        kind: "rapid".into(),
                        z: Some(out_link_z),
                        meta: json!({
                            "retract": true,
                            "in_plane_short_link": true,
                        }),
                        op_kind: op.kind.clone(),
                        source_line: op.span.line,
                        ..Default::default()
                    });
                }

                for mut lm in local_moves {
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

                prev_short_link = next_short_link_z.map(|out_z| (lx, ly, out_z));
        }

        // Always cancel any active tilted work plane at end of setup!
        emit_wp_cancel(
            &mut moves,
            &mut active_wp,
            active_tool.as_deref(),
            &mut cur_global,
            &mut cur_axis,
            &mut cur_rotary,
            setup.steps.last().map(|s| s.index).unwrap_or(1),
            setup.steps.last().map(|s| s.title.as_str()).unwrap_or("End"),
            setup.span.line,
            &setup.title,
        );

        let mut datum_comments = Vec::new();
        if uses_phase3_ref {
            let anchor = resolve_datum_anchor(setup);
            let riser_h = setup
                .workholding
                .get("riser_height")
                .and_then(EvalVal::as_qty)
                .map(|q| q.value);
            let x0 = setup.datum.get("x_zero").and_then(EvalVal::as_str).unwrap_or("center");
            let y0 = setup.datum.get("y_zero").and_then(EvalVal::as_str).unwrap_or("center");
            let z0 = setup
                .datum
                .get("z_zero")
                .or_else(|| setup.datum.get("z0"))
                .and_then(EvalVal::as_str)
                .unwrap_or("top_of_part");
            let riser_part = match riser_h {
                Some(rh) if rh > 0.0 => format!(" | RISER HEIGHT: {rh:.1}MM"),
                _ => String::new(),
            };
            datum_comments.push(format!(
                "REF: DATUM {work_offset} | ANCHOR: {}{riser_part} | X0={} Y0={} Z0={}",
                anchor.header_label(),
                x0.to_ascii_uppercase(),
                y0.to_ascii_uppercase(),
                z0.to_ascii_uppercase()
            ));
        }

        setups.push(SetupMotion {
            index: setup.index,
            title: setup.title.clone(),
            orientation: setup.orientation.clone(),
            work_offset,
            work_offsets: Vec::new(),
            station_order: None,
            g52_shift: None,
            datum_comments,
            soft_jaw: None,
            flipped: false,
            setup_pause: None,
            moves,
        });
    }

    MotionPlan {
        program_name: prog.name.clone(),
        flavor: prog.flavor.clone(),
        material: prog.material.clone(),
        tools_used,
        tools_declared: prog.tools_declared.clone(),
        tool_declared_slots: prog.tool_declared_slots.clone(),
        setups,
    }
}

fn lower_single_op_local(
    prog: &ExpandedProgram,
    setup: &ExpandedSetup,
    step: &ExpandedStep,
    op: &ExpandedOp,
    initial_deepest_cut_z: f64,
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
        tools_declared: prog.tools_declared.clone(),
        tool_declared_slots: prog.tool_declared_slots.clone(),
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
                already_done: step.already_done,
                ops: vec![op.clone()],
                span: step.span,
            }],
            span: setup.span,
        }],
    };
    let sub_plan = compile_mill3_with_initial_cut_z(&sub_prog, PickupMode::Manual, initial_deepest_cut_z);
    sub_plan
        .setups
        .into_iter()
        .next()
        .map(|s| s.moves)
        .unwrap_or_default()
}
