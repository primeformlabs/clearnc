//! 3-Axis Milling flavor compiler: lowers validated ClearNC mill_3axis setups into MotionPlan.
//! Automatically preserves climb-milling traversal order across mirror_x / mirror_y transforms.

use std::collections::HashMap;
use std::f64::consts::PI;

use serde_json::json;

use crate::expander::{EvalVal, EvaluatedContour, ExpandedOp, ExpandedProgram, Transform2D};
use crate::motion::{MotionPlan, Move, SetupMotion};
use crate::units::Dimension;
use crate::validator::{parse_iso_metric, resolve_op_points};

pub fn compile_mill3(prog: &ExpandedProgram) -> MotionPlan {
    let (sx, sy, _) = stock_xyz(&prog.stock);
    let mut tools_used = Vec::new();
    let mut setups = Vec::new();

    for setup in &prog.setups {
        let retract_z = q_or(setup.safety.get("retract_z"), 25.0);
        let clearance_z = q_or(setup.safety.get("clearance_z"), 2.0);
        let cut_dir = setup.safety.get("cut_direction").and_then(EvalVal::as_str).unwrap_or("climb");

        let mut moves = Vec::new();
        let mut active_tool: Option<String> = None;

        for step in &setup.steps {
            for op in &step.ops {
                let base = Move {
                    setup_title: setup.title.clone(),
                    step_index: step.index,
                    step_title: step.title.clone(),
                    op_kind: op.kind.clone(),
                    source_line: op.span.line,
                    transform_label: op.transform.label.clone(),
                    ..Default::default()
                };

                if op.kind == "clamp_swap" {
                    let reason = op.fields.get("pause_reason").and_then(EvalVal::as_str).unwrap_or("Reposition strap clamps");
                    moves.push(Move { kind: "coolant".into(), coolant: Some("off".into()), ..base.clone() });
                    moves.push(Move { kind: "rapid".into(), z: Some(retract_z), ..base.clone() });
                    moves.push(Move { kind: "spindle".into(), spindle_dir: Some("stop".into()), ..base.clone() });
                    moves.push(Move { kind: "pause".into(), meta: json!({"reason": reason}), ..base });
                    continue;
                }

                let tool_name = op.fields.get("tool").and_then(EvalVal::as_str).unwrap_or("").to_string();
                let empty_tool = HashMap::new();
                let tool = prog.tools.get(&tool_name).unwrap_or(&empty_tool);
                if !tool_name.is_empty() && !tools_used.contains(&tool_name) {
                    tools_used.push(tool_name.clone());
                }

                if !tool_name.is_empty() && active_tool.as_deref() != Some(tool_name.as_str()) {
                    if active_tool.is_some() {
                        moves.push(Move { kind: "coolant".into(), coolant: Some("off".into()), ..base.clone() });
                        moves.push(Move { kind: "rapid".into(), z: Some(retract_z), ..base.clone() });
                    }
                    moves.push(Move { kind: "tool_change".into(), tool_name: Some(tool_name.clone()), ..base.clone() });
                    active_tool = Some(tool_name.clone());
                }

                // Spindle & coolant
                if let Some(sp) = op.fields.get("speed").and_then(EvalVal::as_qty) {
                    let rpm = if sp.dimension == Dimension::SpindleSpeed {
                        sp.value
                    } else {
                        let dia = q_or(tool.get("dia"), 10.0).max(0.5);
                        ((1000.0 * sp.value) / (PI * dia)).round()
                    };
                    moves.push(Move { kind: "spindle".into(), spindle_rpm: Some(rpm), spindle_dir: Some("cw".into()), ..base.clone() });
                }
                if let Some(c) = op.fields.get("coolant").and_then(EvalVal::as_str) {
                    moves.push(Move { kind: "coolant".into(), coolant: Some(c.into()), ..base.clone() });
                }

                let feed = mill_feed(op, tool);

                match op.kind.as_str() {
                    "face_mill" => {
                        let tdia = q_or(tool.get("dia"), 50.0);
                        let from_z = q_or(op.fields.get("from_z"), 1.0);
                        let to_z = q_or(op.fields.get("to_z"), 0.0);
                        let step_down = q_or(op.fields.get("step_down"), 1.0).max(0.1);
                        let step_y = (tdia * (q_or(op.fields.get("step_over"), 65.0) / 100.0)).max(1.0);
                        let x_left = -sx / 2.0 - tdia * 0.6;
                        let x_right = sx / 2.0 + tdia * 0.6;
                        let y_start = -sy / 2.0 + tdia * 0.25;
                        let y_end = sy / 2.0 - tdia * 0.25;
                        let mut z_cur = from_z;
                        while z_cur > to_z + 1e-6 {
                            let z_next = (z_cur - step_down).max(to_z);
                            let mut y = y_start;
                            let mut dir = 1.0;
                            moves.push(Move { kind: "rapid".into(), z: Some(retract_z), ..base.clone() });
                            moves.push(Move { kind: "rapid".into(), x: Some(x_left), y: Some(y), ..base.clone() });
                            moves.push(Move { kind: "rapid".into(), z: Some(z_next + clearance_z), ..base.clone() });
                            moves.push(Move { kind: "linear".into(), z: Some(z_next), feed: Some((feed * 4.0).round() / 10.0), feed_mode: Some("mm_min".into()), ..base.clone() });
                            loop {
                                let tx = if dir > 0.0 { x_right } else { x_left };
                                moves.push(Move { kind: "linear".into(), x: Some(tx), y: Some(y), z: Some(z_next), feed: Some(feed), feed_mode: Some("mm_min".into()), ..base.clone() });
                                if y >= y_end - 1e-6 {
                                    break;
                                }
                                y = (y + step_y).min(y_end);
                                dir = -dir;
                                moves.push(Move { kind: "linear".into(), x: Some(tx), y: Some(y), z: Some(z_next), feed: Some(feed), feed_mode: Some("mm_min".into()), ..base.clone() });
                            }
                            moves.push(Move { kind: "rapid".into(), z: Some(retract_z), ..base.clone() });
                            z_cur = z_next;
                        }
                    }
                    "pocket" | "rest_pocket" => {
                        if let Some(cont) = op.fields.get("boundary").and_then(EvalVal::as_str).and_then(|n| prog.contours.get(n)) {
                            let tdia = q_or(tool.get("dia"), 10.0);
                            let tr = tdia / 2.0;
                            let z_top = q_or(op.fields.get("z_top"), 0.0);
                            let z_bottom = q_or(op.fields.get("z_bottom"), -10.0);
                            let step_down = q_or(op.fields.get("step_down"), 3.0).max(0.1);
                            let leave_w = q_or(op.fields.get("leave_wall"), 0.0);
                            let leave_f = q_or(op.fields.get("leave_floor"), 0.0);
                            let plunge_feed = (feed * 3.5).round() / 10.0;
                            let pts = contour_polyline(cont, -(tr + leave_w), &op.transform, true, cut_dir);
                            if !pts.is_empty() {
                                let cx = pts.iter().map(|p| p.0).sum::<f64>() / (pts.len() as f64);
                                let cy = pts.iter().map(|p| p.1).sum::<f64>() / (pts.len() as f64);
                                let (use_helix, helix_r) = match op.fields.get("entry") {
                                    Some(EvalVal::Call { name, kwargs, .. }) if name == "helix" => {
                                        (true, q_or(kwargs.get("dia"), tdia * 0.8) / 2.0)
                                    }
                                    _ => (false, 0.0),
                                };
                                let target_bot = z_bottom + leave_f;
                                let mut z_cur = z_top;
                                while z_cur > target_bot + 1e-6 {
                                    let z_next = (z_cur - step_down).max(target_bot);
                                    moves.push(Move { kind: "rapid".into(), z: Some(retract_z), ..base.clone() });
                                    if use_helix && helix_r > 0.2 {
                                        moves.push(Move { kind: "rapid".into(), x: Some(cx + helix_r), y: Some(cy), ..base.clone() });
                                        moves.push(Move { kind: "rapid".into(), z: Some(z_cur + clearance_z), ..base.clone() });
                                        moves.push(Move {
                                            kind: "arc_ccw".into(),
                                            x: Some(cx + helix_r),
                                            y: Some(cy),
                                            z: Some(z_next),
                                            i: Some(-helix_r),
                                            j: Some(0.0),
                                            feed: Some(plunge_feed),
                                            feed_mode: Some("mm_min".into()),
                                            ..base.clone()
                                        });
                                    } else {
                                        moves.push(Move { kind: "rapid".into(), x: Some(pts[0].0), y: Some(pts[0].1), ..base.clone() });
                                        moves.push(Move { kind: "rapid".into(), z: Some(z_cur + clearance_z), ..base.clone() });
                                        moves.push(Move { kind: "linear".into(), z: Some(z_next), feed: Some(plunge_feed), feed_mode: Some("mm_min".into()), ..base.clone() });
                                    }
                                    for &(px, py) in &pts {
                                        moves.push(Move { kind: "linear".into(), x: Some(px), y: Some(py), z: Some(z_next), feed: Some(feed), feed_mode: Some("mm_min".into()), ..base.clone() });
                                    }
                                    moves.push(Move { kind: "linear".into(), x: Some(pts[0].0), y: Some(pts[0].1), z: Some(z_next), feed: Some(feed), feed_mode: Some("mm_min".into()), ..base.clone() });
                                    moves.push(Move { kind: "rapid".into(), z: Some(retract_z), ..base.clone() });
                                    z_cur = z_next;
                                }
                            }
                        }
                    }
                    "profile_outside" | "profile_inside" | "edge_break" | "slot" => {
                        let tdia = q_or(tool.get("dia"), 10.0);
                        let tr = tdia / 2.0;
                        let plunge_feed = (feed * 4.0).round() / 10.0;
                        let (z_top, z_bot, step_down, inside, offset) = if op.kind == "edge_break" {
                            let zf = q_or(op.fields.get("z_face"), 0.0);
                            let sz = q_or(op.fields.get("size"), 0.5);
                            let tip_r = q_or(tool.get("tip_rad"), 0.2);
                            let ins = op.fields.get("side").and_then(EvalVal::as_str) == Some("inside");
                            (zf, zf - (sz + 0.5), sz + 0.5, ins, if ins { -(tip_r + 0.5) } else { tip_r + 0.5 })
                        } else {
                            let zt = q_or(op.fields.get("z_top"), 0.0);
                            let zb = q_or(op.fields.get("z_bottom"), -10.0);
                            let sd = q_or(op.fields.get("step_down"), 5.0).max(0.1);
                            let lw = q_or(op.fields.get("leave_wall"), 0.0);
                            let ins = op.kind == "profile_inside";
                            (zt, zb, sd, ins, if ins { -(tr + lw) } else { tr + lw })
                        };

                        let (pts, closed) = match op.fields.get("path") {
                            Some(EvalVal::LinePath { start, end }) => {
                                let p1 = op.transform.apply_xy(start.0, start.1);
                                let p2 = op.transform.apply_xy(end.0, end.1);
                                (if op.transform.is_reflected() { vec![p2, p1] } else { vec![p1, p2] }, false)
                            }
                            _ => {
                                let cont = op.fields.get("contour").and_then(EvalVal::as_str).and_then(|n| prog.contours.get(n));
                                (cont.map(|c| contour_polyline(c, offset, &op.transform, inside, cut_dir)).unwrap_or_default(), true)
                            }
                        };
                        if !pts.is_empty() {
                            let mut z_cur = z_top;
                            while z_cur > z_bot + 1e-6 {
                                let z_next = (z_cur - step_down).max(z_bot);
                                moves.push(Move { kind: "rapid".into(), z: Some(retract_z), ..base.clone() });
                                moves.push(Move { kind: "rapid".into(), x: Some(pts[0].0), y: Some(pts[0].1), ..base.clone() });
                                moves.push(Move { kind: "rapid".into(), z: Some(z_cur + clearance_z), ..base.clone() });
                                moves.push(Move { kind: "linear".into(), z: Some(z_next), feed: Some(plunge_feed), feed_mode: Some("mm_min".into()), ..base.clone() });
                                for &(px, py) in &pts[1..] {
                                    moves.push(Move { kind: "linear".into(), x: Some(px), y: Some(py), z: Some(z_next), feed: Some(feed), feed_mode: Some("mm_min".into()), ..base.clone() });
                                }
                                if closed {
                                    moves.push(Move { kind: "linear".into(), x: Some(pts[0].0), y: Some(pts[0].1), z: Some(z_next), feed: Some(feed), feed_mode: Some("mm_min".into()), ..base.clone() });
                                }
                                moves.push(Move { kind: "rapid".into(), z: Some(retract_z), ..base.clone() });
                                z_cur = z_next;
                            }
                        }
                    }
                    "spot_drill" | "drill" | "countersink" | "ream" | "bore" | "tap" => {
                        let pts = resolve_op_points(op, prog);
                        if !pts.is_empty() {
                            let z_top = q_or(op.fields.get("z_top"), 0.0);
                            let depth = q_or(op.fields.get("depth"), 10.0);
                            let peck = q_or(op.fields.get("peck"), 0.0);
                            let r_plane = z_top + clearance_z;
                            let rpm = q_or(op.fields.get("speed"), 800.0);
                            let (ckind, use_feed, pitch_opt) = if op.kind == "tap" {
                                let spec = tool.get("spec").and_then(EvalVal::as_str).unwrap_or("M6x1.0");
                                let pitch = parse_iso_metric(spec).map(|(_, p)| p).unwrap_or(1.0);
                                ("cycle_tap", (rpm * pitch * 100.0).round() / 100.0, Some(pitch))
                            } else if peck > 0.0 {
                                ("cycle_peck", feed, None)
                            } else {
                                ("cycle_drill", feed, None)
                            };
                            moves.push(Move { kind: "rapid".into(), z: Some(retract_z), ..base.clone() });
                            for (px, py) in pts {
                                moves.push(Move { kind: "rapid".into(), x: Some(px), y: Some(py), ..base.clone() });
                                moves.push(Move {
                                    kind: ckind.into(),
                                    x: Some(px),
                                    y: Some(py),
                                    z: Some(z_top - depth),
                                    feed: Some(use_feed),
                                    feed_mode: Some("mm_min".into()),
                                    spindle_rpm: Some(rpm),
                                    meta: json!({
                                        "r_plane_mm": r_plane,
                                        "depth_mm": depth,
                                        "peck_mm": peck,
                                        "retract_z_mm": retract_z,
                                        "pitch_mm": pitch_opt,
                                    }),
                                    ..base.clone()
                                });
                            }
                            moves.push(Move { kind: "rapid".into(), z: Some(retract_z), ..base.clone() });
                        }
                    }
                    "level_rough" | "surface_finish" => {
                        let z_bot = q_or(op.fields.get("z_bottom"), -5.0);
                        moves.push(Move { kind: "rapid".into(), z: Some(retract_z), ..base.clone() });
                        moves.push(Move { kind: "rapid".into(), x: Some(-sx / 4.0), y: Some(-sy / 4.0), ..base.clone() });
                        moves.push(Move { kind: "linear".into(), z: Some(z_bot), feed: Some((feed * 4.0).round() / 10.0), feed_mode: Some("mm_min".into()), ..base.clone() });
                        moves.push(Move { kind: "linear".into(), x: Some(sx / 4.0), y: Some(sy / 4.0), z: Some(z_bot), feed: Some(feed), feed_mode: Some("mm_min".into()), ..base.clone() });
                        moves.push(Move { kind: "rapid".into(), z: Some(retract_z), ..base.clone() });
                    }
                    _ => {}
                }
            }
        }

        if !moves.is_empty() {
            let tail = Move {
                setup_title: setup.title.clone(),
                step_index: setup.steps.last().map(|s| s.index).unwrap_or(0),
                step_title: setup.steps.last().map(|s| s.title.clone()).unwrap_or_default(),
                op_kind: "setup_end".into(),
                source_line: setup.span.line,
                ..Default::default()
            };
            moves.push(Move { kind: "coolant".into(), coolant: Some("off".into()), ..tail.clone() });
            moves.push(Move { kind: "rapid".into(), z: Some(retract_z), ..tail.clone() });
            moves.push(Move { kind: "spindle".into(), spindle_dir: Some("stop".into()), ..tail });
        }

        setups.push(SetupMotion {
            index: setup.index,
            title: setup.title.clone(),
            orientation: setup.orientation.clone(),
            work_offset: format!("G{}", 53 + setup.index),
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

fn contour_polyline(
    cont: &EvaluatedContour,
    offset: f64,
    transform: &Transform2D,
    inside: bool,
    cut_dir: &str,
) -> Vec<(f64, f64)> {
    let mut pts = Vec::new();
    for it in &cont.items {
        if it.kind == "rect" {
            let (cx, cy) = tuple_xy(it.fields.get("center")).unwrap_or((0.0, 0.0));
            let (w, h) = tuple_xy(it.fields.get("size")).unwrap_or((40.0, 40.0));
            let hx = (w / 2.0 + offset).max(0.5);
            let hy = (h / 2.0 + offset).max(0.5);
            pts = vec![
                (cx - hx, cy - hy),
                (cx + hx, cy - hy),
                (cx + hx, cy + hy),
                (cx - hx, cy + hy),
            ];
        } else if it.kind == "circle" {
            let (cx, cy) = tuple_xy(it.fields.get("center")).unwrap_or((0.0, 0.0));
            let rad = (q_or(it.fields.get("dia"), 20.0) / 2.0 + offset).max(0.5);
            pts = (0..16)
                .map(|k| {
                    let a = 2.0 * PI * (k as f64) / 16.0;
                    (cx + rad * a.cos(), cy + rad * a.sin())
                })
                .collect();
        }
    }
    if pts.is_empty() {
        return pts;
    }
    let mut tpts: Vec<(f64, f64)> = pts.into_iter().map(|(x, y)| transform.apply_xy(x, y)).collect();
    let area2: f64 = (0..tpts.len())
        .map(|i| {
            let j = (i + 1) % tpts.len();
            tpts[i].0 * tpts[j].1 - tpts[j].0 * tpts[i].1
        })
        .sum();
    let is_ccw = area2 > 0.0;
    let want_ccw = if cut_dir == "climb" { inside } else { !inside };
    if is_ccw != want_ccw {
        tpts.reverse();
    }
    tpts
}

fn mill_feed(op: &ExpandedOp, tool: &HashMap<String, EvalVal>) -> f64 {
    if let Some(q) = op.fields.get("feed").and_then(EvalVal::as_qty) {
        if q.dimension == Dimension::FeedPerMin {
            return q.value;
        }
        if q.dimension == Dimension::FeedPerTooth {
            let flutes = q_or(tool.get("flutes"), 4.0);
            let rpm = q_or(op.fields.get("speed"), 4000.0);
            return (q.value * flutes * rpm * 10.0).round() / 10.0;
        }
    }
    600.0
}

fn stock_xyz(stock: &HashMap<String, EvalVal>) -> (f64, f64, f64) {
    if let Some(EvalVal::Tuple(t)) = stock.get("size") {
        if t.len() == 3 {
            return (
                t[0].as_qty().map(|q| q.value).unwrap_or(100.0),
                t[1].as_qty().map(|q| q.value).unwrap_or(100.0),
                t[2].as_qty().map(|q| q.value).unwrap_or(25.0),
            );
        }
    }
    (100.0, 100.0, 25.0)
}

fn tuple_xy(v: Option<&EvalVal>) -> Option<(f64, f64)> {
    if let Some(EvalVal::Tuple(t)) = v {
        if t.len() == 2 {
            return Some((t[0].as_qty()?.value, t[1].as_qty()?.value));
        }
    }
    None
}

fn q_or(v: Option<&EvalVal>, default: f64) -> f64 {
    v.and_then(EvalVal::as_qty).map(|q| q.value).unwrap_or(default)
}
