//! Lathe flavor compiler: lowers validated ClearNC lathe setups into neutral MotionPlan.

use std::f64::consts::PI;

use serde_json::json;

use crate::expander::{EvalVal, EvaluatedProfile, ExpandedOp, ExpandedProgram, ExpandedSetup};
use crate::lathe_path;
use crate::motion::{MotionPlan, Move, SetupMotion};
use crate::units::Dimension;
use crate::validator::{od_dia_at_z, parse_iso_metric};

pub fn compile_lathe(prog: &ExpandedProgram) -> MotionPlan {
    let stock_dia = q_or(prog.stock.get("dia"), 40.0);
    let mut tools_used = Vec::new();
    let mut setups = Vec::new();

    for setup in &prog.setups {
        let (si_dia, si_z) = match setup.safety.get("safe_index") {
            Some(EvalVal::Tuple(t)) if t.len() == 2 => (
                t[0].as_qty().map(|q| q.value).unwrap_or(stock_dia + 80.0),
                t[1].as_qty().map(|q| q.value).unwrap_or(50.0),
            ),
            _ => (stock_dia + 80.0, 50.0),
        };
        let clr_r = q_or(setup.safety.get("clearance_rad"), 2.0);
        let clr_z = q_or(setup.safety.get("clearance_z"), 2.0);
        let max_rpm = q_or(setup.safety.get("max_spindle"), 2500.0);
        let jaw_face_z = setup
            .workholding
            .get("jaw_face_z")
            .and_then(EvalVal::as_qty)
            .map(|q| q.value);
        let jaw_margin = q_or(setup.safety.get("jaw_margin"), 2.0);

        let mut moves = Vec::new();
        let mut active_tool: Option<String> = None;
        let mut turned_od_profile: Option<&EvaluatedProfile> = None;
        let mut turned_id_profile: Option<&EvaluatedProfile> = None;
        let mut drilled_bore_dia: f64 = q_or(prog.stock.get("id"), 0.0);

        for step in &setup.steps {
            for op in &step.ops {
                let tool_name = op.fields.get("tool").and_then(EvalVal::as_str).unwrap_or("").to_string();
                if !tool_name.is_empty() && !tools_used.contains(&tool_name) {
                    tools_used.push(tool_name.clone());
                }
                let base = Move {
                    setup_title: setup.title.clone(),
                    step_index: step.index,
                    step_title: step.title.clone(),
                    op_kind: op.kind.clone(),
                    source_line: op.span.line,
                    transform_label: op.transform.label.clone(),
                    ..Default::default()
                };

                if !tool_name.is_empty() && active_tool.as_deref() != Some(tool_name.as_str()) {
                    if active_tool.is_some() {
                        moves.push(Move { kind: "coolant".into(), coolant: Some("off".into()), ..base.clone() });
                        moves.push(Move { kind: "rapid".into(), dia: Some(si_dia), z: Some(si_z), ..base.clone() });
                    }
                    moves.push(Move { kind: "rapid".into(), dia: Some(si_dia), z: Some(si_z), ..base.clone() });
                    moves.push(Move { kind: "tool_change".into(), tool_name: Some(tool_name.clone()), ..base.clone() });
                    active_tool = Some(tool_name.clone());
                }

                // Spindle & coolant
                if let Some(sp) = op.fields.get("speed").and_then(EvalVal::as_qty) {
                    if sp.dimension == Dimension::SurfaceSpeed {
                        moves.push(Move {
                            kind: "spindle".into(),
                            surface_speed_m_min: Some(sp.value),
                            max_rpm: Some(max_rpm),
                            spindle_dir: Some("cw".into()),
                            ..base.clone()
                        });
                    } else if sp.dimension == Dimension::SpindleSpeed {
                        moves.push(Move {
                            kind: "spindle".into(),
                            spindle_rpm: Some(sp.value),
                            spindle_dir: Some("cw".into()),
                            ..base.clone()
                        });
                    }
                }
                if let Some(c) = op.fields.get("coolant").and_then(EvalVal::as_str) {
                    moves.push(Move { kind: "coolant".into(), coolant: Some(c.into()), ..base.clone() });
                }

                let (feed, fmode) = feed_args(op);

                match op.kind.as_str() {
                    "face" => {
                        let from_z = q_or(op.fields.get("from_z"), 1.0);
                        let to_z = q_or(op.fields.get("to_z"), 0.0);
                        let doc = q_or(op.fields.get("doc"), 1.0).max(0.1);
                        let start_dia = stock_dia + 2.0 * clr_r;
                        let mut z_cur = from_z;
                        while z_cur > to_z + 1e-6 {
                            let z_next = (z_cur - doc).max(to_z);
                            moves.push(Move { kind: "rapid".into(), dia: Some(start_dia), z: Some(z_next + clr_z), ..base.clone() });
                            moves.push(Move { kind: "rapid".into(), dia: Some(start_dia), z: Some(z_next), ..base.clone() });
                            moves.push(Move { kind: "linear".into(), dia: Some(-1.0), z: Some(z_next), feed: Some(feed), feed_mode: Some(fmode.clone()), ..base.clone() });
                            moves.push(Move { kind: "rapid".into(), dia: Some(start_dia), z: Some(z_next + clr_z), ..base.clone() });
                            z_cur = z_next;
                        }
                    }
                    "turn_rough" => {
                        if let Some(pname) = op.fields.get("profile").and_then(EvalVal::as_str) {
                            if let Some(prof) = prog.profiles.get(pname) {
                                turned_od_profile = Some(prof);
                                let doc = q_or(op.fields.get("doc"), 2.0).max(0.1);
                                let leave_dia = q_or(op.fields.get("leave_dia"), 0.4);
                                let leave_z = q_or(op.fields.get("leave_z"), 0.1);
                                let sampled = sample_profile_polyline(prof);
                                if sampled.len() >= 2 {
                                    let min_d = sampled
                                        .iter()
                                        .skip(1)
                                        .map(|&(_, d)| d)
                                        .filter(|&d| d > 1e-3)
                                        .reduce(f64::min)
                                        .unwrap_or(10.0)
                                        + leave_dia;
                                    let safe_od = stock_dia + 2.0 * clr_r;
                                    let z_prof_min = sampled
                                        .iter()
                                        .map(|&(z, _)| z)
                                        .fold(f64::INFINITY, f64::min);
                                    let mut z_back_clear = profile_finish_min_z(setup, prog, pname, prof)
                                        .map_or(z_prof_min, |zf| zf.min(z_prof_min));
                                    if let Some(jfz) = jaw_face_z {
                                        z_back_clear = z_back_clear.max(jfz + jaw_margin + 0.15);
                                    }

                                    // Collect intermediate horizontal step/flange diameters (+ leave_dia) so
                                    // coarse DOC steps never skip a flange or recessed valley plateau.
                                    let mut step_levels: Vec<f64> = Vec::new();
                                    for w in sampled.windows(2) {
                                        if (w[0].0 - w[1].0).abs() > 1e-4
                                            && (w[0].1 - w[1].1).abs() < 1e-3
                                            && w[0].1 > 1e-3
                                        {
                                            let lvl = w[0].1 + leave_dia;
                                            if lvl > min_d + 0.05 && lvl < stock_dia - 0.05 {
                                                step_levels.push(lvl);
                                            }
                                        }
                                    }
                                    step_levels.sort_by(|a, b| {
                                        b.partial_cmp(a).unwrap_or(std::cmp::Ordering::Equal)
                                    });
                                    step_levels.dedup_by(|a, b| (*a - *b).abs() < 0.05);

                                    let mut cur_d = stock_dia;
                                    let mut passes = 0;
                                    let mut at_safe_od = false;
                                    let mut at_front_clr_z = false;

                                    while cur_d > min_d + 1e-6 && passes < 200 {
                                        passes += 1;
                                        let nominal_next = (cur_d - 2.0 * doc).max(min_d);
                                        let next_d = step_levels
                                            .iter()
                                            .copied()
                                            .find(|&lvl| lvl < cur_d - 0.05 && lvl > nominal_next + 0.05)
                                            .unwrap_or(nominal_next);
                                        let target_d = next_d - leave_dia;
                                        let intervals = od_rough_z_intervals(
                                            &sampled,
                                            target_d,
                                            leave_z,
                                            z_back_clear,
                                        );
                                        for (idx_iv, &(z_right, z_left)) in intervals.iter().enumerate() {
                                            if z_right <= z_left + 0.05 {
                                                continue;
                                            }
                                            let is_front_open =
                                                idx_iv == 0 && z_right >= sampled[0].0 - leave_z - 0.5;
                                            if is_front_open {
                                                // Axis-separated safe return to front clearance plane:
                                                // never rapid diagonally across uncut flanges!
                                                if !at_front_clr_z {
                                                    if !at_safe_od {
                                                        moves.push(Move {
                                                            kind: "rapid".into(),
                                                            dia: Some(safe_od),
                                                            z: None,
                                                            ..base.clone()
                                                        });
                                                    }
                                                    moves.push(Move {
                                                        kind: "rapid".into(),
                                                        dia: Some(safe_od),
                                                        z: Some(clr_z),
                                                        ..base.clone()
                                                    });
                                                }
                                                moves.push(Move {
                                                    kind: "rapid".into(),
                                                    dia: Some(next_d),
                                                    z: Some(clr_z),
                                                    ..base.clone()
                                                });
                                                moves.push(Move {
                                                    kind: "linear".into(),
                                                    dia: Some(next_d),
                                                    z: Some(z_left),
                                                    feed: Some(feed),
                                                    feed_mode: Some(fmode.clone()),
                                                    ..base.clone()
                                                });
                                                let retract_d = (next_d + 2.0 * clr_r).min(safe_od);
                                                let retract_z = (z_left + clr_r).min(clr_z);
                                                moves.push(Move {
                                                    kind: "linear".into(),
                                                    dia: Some(retract_d),
                                                    z: Some(retract_z),
                                                    feed: Some(feed),
                                                    feed_mode: Some(fmode.clone()),
                                                    ..base.clone()
                                                });
                                                moves.push(Move {
                                                    kind: "rapid".into(),
                                                    dia: Some(retract_d),
                                                    z: Some(clr_z),
                                                    ..base.clone()
                                                });
                                                at_front_clr_z = true;
                                                at_safe_od = retract_d >= safe_od - 1e-4;
                                            } else {
                                                // Non-monotonic / behind-flange valley interval:
                                                // 1) retract radially to safe_od FIRST (never diagonal!)
                                                // 2) rapid axially along safe_od to z_right
                                                // 3) plunge radially at reduced feed, turn to z_left, pull out to safe_od
                                                if !at_safe_od {
                                                    moves.push(Move {
                                                        kind: "rapid".into(),
                                                        dia: Some(safe_od),
                                                        z: None,
                                                        ..base.clone()
                                                    });
                                                }
                                                let plunge_feed = (feed * 0.5 * 1000.0).round() / 1000.0;
                                                moves.push(Move {
                                                    kind: "rapid".into(),
                                                    dia: Some(safe_od),
                                                    z: Some(z_right),
                                                    ..base.clone()
                                                });
                                                moves.push(Move {
                                                    kind: "linear".into(),
                                                    dia: Some(next_d),
                                                    z: Some(z_right),
                                                    feed: Some(plunge_feed),
                                                    feed_mode: Some(fmode.clone()),
                                                    ..base.clone()
                                                });
                                                moves.push(Move {
                                                    kind: "linear".into(),
                                                    dia: Some(next_d),
                                                    z: Some(z_left),
                                                    feed: Some(feed),
                                                    feed_mode: Some(fmode.clone()),
                                                    ..base.clone()
                                                });
                                                let pull_z =
                                                    (z_left + clr_r.min((z_right - z_left) * 0.25))
                                                        .min(z_right);
                                                moves.push(Move {
                                                    kind: "linear".into(),
                                                    dia: Some(safe_od),
                                                    z: Some(pull_z),
                                                    feed: Some(feed),
                                                    feed_mode: Some(fmode.clone()),
                                                    ..base.clone()
                                                });
                                                at_safe_od = true;
                                                at_front_clr_z = false;
                                            }
                                        }
                                        cur_d = next_d;
                                    }
                                    if !at_safe_od {
                                        moves.push(Move {
                                            kind: "rapid".into(),
                                            dia: Some(safe_od),
                                            z: None,
                                            ..base.clone()
                                        });
                                    }
                                }
                            }
                        }
                    }
                    "turn_finish" => {
                        if let Some(prof) = op.fields.get("profile").and_then(EvalVal::as_str).and_then(|n| prog.profiles.get(n)) {
                            turned_od_profile = Some(prof);
                            // The insert's nose, not its imaginary tip, runs along the profile, its
                            // corner chamfers and fillets included (crate::lathe_path).
                            let tool_fields = prog.tools.get(&tool_name);
                            let is_right_hand = tool_fields
                                .and_then(|t| t.get("hand"))
                                .and_then(EvalVal::as_str)
                                .is_none_or(|h| h.eq_ignore_ascii_case("right"));
                            let nose_r = if is_right_hand {
                                tool_fields
                                    .and_then(|t| t.get("nose_rad"))
                                    .and_then(EvalVal::as_qty)
                                    .map(|q| q.value)
                                    .unwrap_or(0.0)
                            } else {
                                0.0
                            };
                            let segs = lathe_path::explicit(prof);
                            let path = lathe_path::nose_compensated(&segs, nose_r)
                                .or_else(|| lathe_path::nose_compensated(&segs, 0.0));
                            if let Some((start, path_moves)) = path {
                                let (d0, z0) = (2.0 * start.r, start.z);
                                let safe_od = stock_dia.max(d0) + 2.0 * clr_r;
                                // Safe axis-separated approach: radial clear to safe_od, axial to front face, radial to start
                                moves.push(Move { kind: "rapid".into(), dia: Some(safe_od), z: None, ..base.clone() });
                                moves.push(Move { kind: "rapid".into(), dia: Some(safe_od), z: Some(z0 + clr_z), ..base.clone() });
                                moves.push(Move { kind: "rapid".into(), dia: Some((d0 + 2.0 * clr_r).min(safe_od)), z: Some(z0 + clr_z), ..base.clone() });
                                moves.push(Move { kind: "linear".into(), dia: Some(d0), z: Some(z0), feed: Some(feed), feed_mode: Some(fmode.clone()), ..base.clone() });
                                for pm in &path_moves {
                                    let (kind, r) = match pm.arc {
                                        Some((rad, true)) => ("arc_cw", Some(rad)),
                                        Some((rad, false)) => ("arc_ccw", Some(rad)),
                                        None => ("linear", None),
                                    };
                                    moves.push(Move {
                                        kind: kind.into(),
                                        dia: Some(2.0 * pm.to.r),
                                        z: Some(pm.to.z),
                                        r,
                                        feed: Some(feed),
                                        feed_mode: Some(fmode.clone()),
                                        ..base.clone()
                                    });
                                }
                                let last = path_moves.last().map(|m| m.to).unwrap_or(start);
                                let retract_od = safe_od.max(2.0 * last.r + 2.0 * clr_r);
                                moves.push(Move { kind: "linear".into(), dia: Some(retract_od), z: Some(last.z), feed: Some(feed), feed_mode: Some(fmode.clone()), ..base.clone() });
                                moves.push(Move { kind: "rapid".into(), dia: Some(retract_od), z: Some(last.z + clr_z), ..base.clone() });
                            }
                        }
                    }
                    "bore_rough" => {
                        if let Some(prof) = op.fields.get("profile").and_then(EvalVal::as_str).and_then(|n| prog.profiles.get(n)) {
                            turned_id_profile = Some(prof);
                            let doc = q_or(op.fields.get("doc"), 1.0).max(0.1);
                            let leave_dia = q_or(op.fields.get("leave_dia"), 0.3);
                            if prof.segments.len() >= 2 {
                                let start_d = prof.segments.iter().map(|s| s.dia_mm).reduce(f64::min).unwrap_or(10.0);
                                let max_d = prof.segments.iter().map(|s| s.dia_mm).reduce(f64::max).unwrap_or(16.0) - leave_dia;
                                // The bore from its mouth at the front face inward, its chamfers and
                                // fillets cut in: each pass stops where the bore gets narrower.
                                let mut path = lathe_path::polyline(&lathe_path::explicit(prof));
                                if path.len() >= 2 && path[0].z < path[path.len() - 1].z {
                                    path.reverse();
                                }
                                for next_d in lathe_path::bore_pass_diameters(&path, start_d, max_d, doc, leave_dia) {
                                    let Some(z_end) = lathe_path::bore_reach(&path, (next_d + leave_dia) / 2.0) else {
                                        continue;
                                    };
                                    moves.push(Move { kind: "rapid".into(), dia: Some(next_d), z: Some(clr_z), ..base.clone() });
                                    moves.push(Move { kind: "linear".into(), dia: Some(next_d), z: Some(z_end), feed: Some(feed), feed_mode: Some(fmode.clone()), ..base.clone() });
                                    moves.push(Move { kind: "linear".into(), dia: Some((next_d - 2.0 * clr_r).max(0.0)), z: Some(z_end), feed: Some(feed), feed_mode: Some(fmode.clone()), ..base.clone() });
                                    moves.push(Move { kind: "rapid".into(), dia: Some((next_d - 2.0 * clr_r).max(0.0)), z: Some(clr_z), ..base.clone() });
                                }
                            }
                        }
                    }
                    "bore_finish" => {
                        if let Some(prof) = op.fields.get("profile").and_then(EvalVal::as_str).and_then(|n| prog.profiles.get(n)) {
                            turned_id_profile = Some(prof);
                            if let Some(first) = prof.segments.first() {
                                moves.push(Move { kind: "rapid".into(), dia: Some((first.dia_mm - 2.0 * clr_r).max(0.0)), z: Some(clr_z), ..base.clone() });
                                for seg in &prof.segments {
                                    moves.push(Move { kind: "linear".into(), dia: Some(seg.dia_mm), z: Some(seg.z_mm), feed: Some(feed), feed_mode: Some(fmode.clone()), ..base.clone() });
                                }
                                let last = prof.segments.last().unwrap();
                                moves.push(Move { kind: "rapid".into(), dia: Some((last.dia_mm - 2.0 * clr_r).max(0.0)), z: Some(clr_z), ..base.clone() });
                            }
                        }
                    }
                    "groove" => {
                        let z_start = q_or(op.fields.get("z_start"), -10.0) + op.transform.dz;
                        let width = q_or(op.fields.get("width"), 3.0);
                        let to_dia = q_or(op.fields.get("to_dia"), stock_dia - 6.0);
                        let tool_fields = prog.tools.get(&tool_name);
                        let tw = tool_fields.and_then(|t| t.get("width")).and_then(EvalVal::as_qty).map(|q| q.value).unwrap_or(3.0);
                        let peck = q_or(op.fields.get("peck"), 2.0).max(0.2);
                        let tool_type = tool_fields.and_then(|t| t.get("type")).and_then(EvalVal::as_str).unwrap_or("");
                        let side = op
                            .fields
                            .get("side")
                            .and_then(EvalVal::as_str)
                            .unwrap_or(if tool_type == "id_groove" { "id" } else { "od" });
                        let is_id = side == "id" || tool_type == "id_groove";
                        let mut stations = vec![z_start];
                        if width > tw + 0.05 {
                            let step_w = (tw * 0.75).max(0.5);
                            let mut cur_z = z_start - step_w;
                            let end_z = z_start - (width - tw);
                            while cur_z > end_z + 1e-6 {
                                stations.push(cur_z);
                                cur_z -= step_w;
                            }
                            stations.push(end_z);
                        }

                        if is_id {
                            // Internal (ID) groove: enter axially inside the existing bore at a
                            // safe clearance diameter strictly smaller than the entry throat,
                            // peck radially OUTWARD to `to_dia`, then exit axially back to `clr_z`.
                            let min_z_station = stations.iter().copied().fold(z_start, f64::min);
                            let mut throat_id = if let Some(prof) = turned_id_profile {
                                let sampled = sample_profile_polyline(prof);
                                let mut min_d = f64::INFINITY;
                                for &(z, d) in &sampled {
                                    if z >= min_z_station - 0.1 && z <= 0.1 && d > 1e-3 {
                                        min_d = min_d.min(d);
                                    }
                                }
                                if min_d.is_finite() {
                                    min_d
                                } else {
                                    drilled_bore_dia
                                }
                            } else {
                                drilled_bore_dia
                            };
                            if throat_id <= 1e-3 {
                                throat_id = (to_dia - 4.0).max(2.0);
                            }
                            let clr_gap = (2.0 * clr_r).min((throat_id - 1.0).max(0.4));
                            let safe_id_dia = (throat_id - clr_gap).max(0.5);
                            let local_id = throat_id.min(to_dia);

                            moves.push(Move { kind: "rapid".into(), dia: Some(safe_id_dia), z: Some(clr_z), ..base.clone() });
                            for z_pos in stations {
                                moves.push(Move { kind: "rapid".into(), dia: Some(safe_id_dia), z: Some(z_pos), ..base.clone() });
                                let mut cur_d = local_id;
                                if to_dia > cur_d + 1e-6 {
                                    while cur_d < to_dia - 1e-6 {
                                        let next_d = (cur_d + 2.0 * peck).min(to_dia);
                                        moves.push(Move { kind: "linear".into(), dia: Some(next_d), z: Some(z_pos), feed: Some(feed), feed_mode: Some(fmode.clone()), ..base.clone() });
                                        if next_d < to_dia - 1e-6 {
                                            let chip_retract = (next_d - 2.0).max(safe_id_dia);
                                            moves.push(Move { kind: "rapid".into(), dia: Some(chip_retract), z: Some(z_pos), ..base.clone() });
                                        }
                                        cur_d = next_d;
                                    }
                                } else {
                                    moves.push(Move { kind: "linear".into(), dia: Some(to_dia), z: Some(z_pos), feed: Some(feed), feed_mode: Some(fmode.clone()), ..base.clone() });
                                }
                                moves.push(Move { kind: "rapid".into(), dia: Some(safe_id_dia), z: Some(z_pos), ..base.clone() });
                            }
                            moves.push(Move { kind: "rapid".into(), dia: Some(safe_id_dia), z: Some(clr_z), ..base.clone() });
                        } else {
                            let local_od = od_dia_at_z(turned_od_profile, Some(z_start), stock_dia);
                            let start_dia = local_od + 2.0 * clr_r;
                            let safe_od_dia = (stock_dia + 2.0 * clr_r).max(start_dia);
                            for z_pos in stations {
                                moves.push(Move { kind: "rapid".into(), dia: Some(safe_od_dia), z: None, ..base.clone() });
                                moves.push(Move { kind: "rapid".into(), dia: None, z: Some(z_pos), ..base.clone() });
                                moves.push(Move { kind: "rapid".into(), dia: Some(start_dia), z: Some(z_pos), ..base.clone() });
                                let mut cur_d = local_od;
                                while cur_d > to_dia + 1e-6 {
                                    let next_d = (cur_d - 2.0 * peck).max(to_dia);
                                    moves.push(Move { kind: "linear".into(), dia: Some(next_d), z: Some(z_pos), feed: Some(feed), feed_mode: Some(fmode.clone()), ..base.clone() });
                                    moves.push(Move { kind: "rapid".into(), dia: Some((next_d + 2.0).min(start_dia)), z: Some(z_pos), ..base.clone() });
                                    cur_d = next_d;
                                }
                                moves.push(Move { kind: "rapid".into(), dia: Some(start_dia), z: Some(z_pos), ..base.clone() });
                            }
                        }
                    }
                    "thread" => {
                        let spec = op.fields.get("spec").and_then(EvalVal::as_str).unwrap_or("M20x1.5");
                        let (major, pitch) = parse_iso_metric(spec).unwrap_or((20.0, 1.5));
                        let tdepth = 0.6134 * pitch;
                        let z_start = q_or(op.fields.get("z_start"), 0.0);
                        let z_end = q_or(op.fields.get("z_end"), -20.0);
                        let first_pass = q_or(op.fields.get("first_pass"), 0.25).max(0.05);
                        let min_pass = q_or(op.fields.get("min_pass"), 0.05).max(0.02);
                        let spring = q_or(op.fields.get("spring_passes"), 2.0) as usize;
                        let mut depths: Vec<f64> = Vec::new();
                        let mut n = 1usize;
                        loop {
                            let mut d = (first_pass * (n as f64).sqrt()).min(tdepth);
                            if let Some(&prev) = depths.last() {
                                if d - prev < min_pass {
                                    d = (prev + min_pass).min(tdepth);
                                }
                            }
                            depths.push((d * 1000.0).round() / 1000.0);
                            if d >= tdepth - 1e-6 || n > 40 {
                                break;
                            }
                            n += 1;
                        }
                        for _ in 0..spring {
                            depths.push((tdepth * 1000.0).round() / 1000.0);
                        }
                        let lead_z = z_start + 2.0 * pitch;
                        moves.push(Move { kind: "rapid".into(), dia: Some(major + 2.0 * clr_r), z: Some(lead_z), ..base.clone() });
                        moves.push(Move {
                            kind: "cycle_thread".into(),
                            dia: Some(major - 2.0 * tdepth),
                            z: Some(z_end),
                            meta: json!({
                                "spec": spec,
                                "major_dia_mm": major,
                                "pitch_mm": pitch,
                                "z_start_mm": lead_z,
                                "z_end_mm": z_end,
                                "length_mm": (z_end - lead_z).abs(),
                                "passes": depths.len(),
                                "pass_depths_mm": depths,
                            }),
                            ..base.clone()
                        });
                        moves.push(Move { kind: "rapid".into(), dia: Some(major + 2.0 * clr_r), z: Some(lead_z + clr_z), ..base.clone() });
                    }
                    "center_drill" | "drill" | "ream" | "tap" => {
                        let depth = q_or(op.fields.get("depth"), 20.0);
                        let peck = q_or(op.fields.get("peck"), 0.0);
                        if matches!(op.kind.as_str(), "drill" | "ream") {
                            let td = prog.tools.get(&tool_name).and_then(|t| t.get("dia")).and_then(EvalVal::as_qty).map(|q| q.value).unwrap_or(0.0);
                            if td > 0.0 {
                                drilled_bore_dia = drilled_bore_dia.max(td);
                            }
                        }
                        let ckind = if peck > 0.0 {
                            "cycle_peck"
                        } else if op.kind == "tap" {
                            "cycle_tap"
                        } else {
                            "cycle_drill"
                        };
                        moves.push(Move { kind: "rapid".into(), dia: Some(0.0), z: Some(clr_z), ..base.clone() });
                        moves.push(Move {
                            kind: ckind.into(),
                            dia: Some(0.0),
                            z: Some(-depth),
                            feed: Some(feed),
                            feed_mode: Some(fmode.clone()),
                            meta: json!({"depth_mm": depth, "peck_mm": peck, "retract_z_mm": clr_z}),
                            ..base.clone()
                        });
                        moves.push(Move { kind: "rapid".into(), dia: Some(0.0), z: Some(clr_z), ..base.clone() });
                    }
                    "part_off" => {
                        let at_z = q_or(op.fields.get("at_z"), -50.0);
                        let to_dia = q_or(op.fields.get("to_dia"), 0.0);
                        let slow_below = q_or(op.fields.get("slow_feed_below"), 12.0);
                        let start_dia = stock_dia + 2.0 * clr_r;
                        moves.push(Move { kind: "rapid".into(), dia: Some(start_dia), z: Some(at_z), ..base.clone() });
                        if slow_below > to_dia {
                            moves.push(Move { kind: "linear".into(), dia: Some(slow_below), z: Some(at_z), feed: Some(feed), feed_mode: Some(fmode.clone()), ..base.clone() });
                            moves.push(Move { kind: "linear".into(), dia: Some(to_dia), z: Some(at_z), feed: Some((feed * 500.0).round() / 1000.0), feed_mode: Some(fmode.clone()), ..base.clone() });
                        } else {
                            moves.push(Move { kind: "linear".into(), dia: Some(to_dia), z: Some(at_z), feed: Some(feed), feed_mode: Some(fmode.clone()), ..base.clone() });
                        }
                        moves.push(Move { kind: "rapid".into(), dia: Some(start_dia), z: Some(at_z), ..base.clone() });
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
            moves.push(Move { kind: "rapid".into(), dia: Some(si_dia), z: Some(si_z), ..tail.clone() });
            moves.push(Move { kind: "spindle".into(), spindle_dir: Some("stop".into()), ..tail });
        }

        setups.push(SetupMotion {
            index: setup.index,
            title: setup.title.clone(),
            orientation: "Z".into(),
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

/// Sample a lathe profile (including arc segments) into `(z_mm, dia_mm)` vertices.
fn sample_profile_polyline(prof: &EvaluatedProfile) -> Vec<(f64, f64)> {
    let mut pts = Vec::new();
    for (i, seg) in prof.segments.iter().enumerate() {
        if i > 0 && seg.kind == "arc" {
            if let Some(rad) = seg.radius_mm {
                let prev = &prof.segments[i - 1];
                let p0 = (prev.z_mm, prev.dia_mm / 2.0);
                let p1 = (seg.z_mm, seg.dia_mm / 2.0);
                let cw = seg.direction.as_deref() != Some("ccw");
                let arc_pts = sample_zr_arc(p0, p1, rad, cw, 10);
                for (az, ar) in arc_pts.into_iter().skip(1) {
                    pts.push((az, ar * 2.0));
                }
                pts.push((seg.z_mm, seg.dia_mm));
                continue;
            }
        }
        pts.push((seg.z_mm, seg.dia_mm));
    }
    pts
}

fn sample_zr_arc(p0: (f64, f64), p1: (f64, f64), radius: f64, cw: bool, segs: usize) -> Vec<(f64, f64)> {
    let dz = p1.0 - p0.0;
    let dr = p1.1 - p0.1;
    let chord = (dz * dz + dr * dr).sqrt();
    let r = radius.abs().max(chord * 0.5);
    if chord < 1e-6 {
        return vec![p0];
    }
    let h = (r * r - 0.25 * chord * chord).max(0.0).sqrt();
    let mz = 0.5 * (p0.0 + p1.0);
    let mr = 0.5 * (p0.1 + p1.1);
    let uz = dz / chord;
    let ur = dr / chord;
    let sign = if cw { -1.0 } else { 1.0 };
    let cz = mz - sign * ur * h;
    let cr = mr + sign * uz * h;
    let a0 = (p0.1 - cr).atan2(p0.0 - cz);
    let a1 = (p1.1 - cr).atan2(p1.0 - cz);
    let mut sweep = a1 - a0;
    if cw {
        while sweep >= 0.0 {
            sweep -= 2.0 * PI;
        }
    } else {
        while sweep <= 0.0 {
            sweep += 2.0 * PI;
        }
    }
    (0..segs)
        .map(|k| {
            let ang = a0 + sweep * (k as f64) / (segs as f64);
            (cz + r * ang.cos(), (cr + r * ang.sin()).max(0.0))
        })
        .collect()
}

/// Compute the minimum Z coordinate reached by any subsequent `turn_finish` pass on `profile_name`
/// in this setup (accounting for tool-nose radius compensation on terminal back chamfers/tapers).
fn profile_finish_min_z(
    setup: &ExpandedSetup,
    prog: &ExpandedProgram,
    profile_name: &str,
    prof: &EvaluatedProfile,
) -> Option<f64> {
    let segs = lathe_path::explicit(prof);
    let mut min_z: Option<f64> = None;
    for st in &setup.steps {
        for op in &st.ops {
            if op.kind == "turn_finish"
                && op.fields.get("profile").and_then(EvalVal::as_str) == Some(profile_name)
            {
                let tname = op.fields.get("tool").and_then(EvalVal::as_str).unwrap_or("");
                let tool_fields = prog.tools.get(tname);
                let is_right_hand = tool_fields
                    .and_then(|t| t.get("hand"))
                    .and_then(EvalVal::as_str)
                    .is_none_or(|h| h.eq_ignore_ascii_case("right"));
                let nose_r = if is_right_hand {
                    tool_fields
                        .and_then(|t| t.get("nose_rad"))
                        .and_then(EvalVal::as_qty)
                        .map(|q| q.value)
                        .unwrap_or(0.0)
                } else {
                    0.0
                };
                if let Some((start, path_moves)) = lathe_path::nose_compensated(&segs, nose_r)
                    .or_else(|| lathe_path::nose_compensated(&segs, 0.0))
                {
                    min_z = Some(min_z.map_or(start.z, |cur| cur.min(start.z)));
                    for pm in &path_moves {
                        min_z = Some(min_z.map_or(pm.to.z, |cur| cur.min(pm.to.z)));
                    }
                }
            }
        }
    }
    min_z
}

/// Compute exact cutting Z intervals `(z_right, z_left)` (with `z_right > z_left`) where the OD
/// profile lies at or below `target_dia`, supporting non-monotonic / behind-flange valleys and
/// terminal back-chamfer clearance (`z_back_clear`).
fn od_rough_z_intervals(
    sampled: &[(f64, f64)],
    target_dia: f64,
    leave_z: f64,
    z_back_clear: f64,
) -> Vec<(f64, f64)> {
    if sampled.len() < 2 {
        return Vec::new();
    }
    let z_max = sampled.iter().map(|&(z, _)| z).fold(f64::NEG_INFINITY, f64::max);
    let z_min = sampled.iter().map(|&(z, _)| z).fold(f64::INFINITY, f64::min);
    if z_max <= z_min + 1e-6 {
        return Vec::new();
    }

    // Collect exact critical Z coordinates: all vertices plus exact target_dia crossings.
    let mut crit_z: Vec<f64> = Vec::with_capacity(sampled.len() * 2);
    for &(z, _) in sampled {
        crit_z.push(z);
    }
    for w in sampled.windows(2) {
        let (z0, d0) = w[0];
        let (z1, d1) = w[1];
        if (z1 - z0).abs() > 1e-6 && (d1 - d0).abs() > 1e-6 {
            let t = (target_dia - d0) / (d1 - d0);
            if t > 1e-5 && t < 1.0 - 1e-5 {
                crit_z.push(z0 + t * (z1 - z0));
            }
        }
    }
    crit_z.sort_by(|a, b| b.partial_cmp(a).unwrap_or(std::cmp::Ordering::Equal));
    crit_z.dedup_by(|a, b| (*a - *b).abs() < 1e-5);

    // Merge contiguous elementary sub-intervals where OD envelope <= target_dia.
    let mut raw: Vec<(f64, f64)> = Vec::new();
    for w in crit_z.windows(2) {
        let (z_hi, z_lo) = (w[0], w[1]);
        if z_hi <= z_lo + 1e-5 {
            continue;
        }
        let mid_z = 0.5 * (z_hi + z_lo);
        let prof_d = eval_polyline_dia_at_z(sampled, mid_z, true);
        if prof_d <= target_dia + 1e-5 {
            if let Some(last) = raw.last_mut() {
                if (last.1 - z_hi).abs() < 1e-4 {
                    last.1 = z_lo;
                    continue;
                }
            }
            raw.push((z_hi, z_lo));
        }
    }

    // Apply axial finish allowance (`leave_z`) strictly at internal material walls (not at the
    // open front face `z_max`, and extending open terminal rear cuts to `z_back_clear` only when
    // there is no rising vertical shoulder at `z_min`).
    let back_is_open = eval_polyline_dia_at_z(sampled, z_min, true) <= target_dia + 1e-5;
    let mut intervals = Vec::with_capacity(raw.len());
    for (zr_raw, zl_raw) in raw {
        let open_front = (zr_raw - z_max).abs() < 1e-3;
        let open_back = (zl_raw - z_min).abs() < 1e-3 && back_is_open;
        let zr = if open_front { zr_raw } else { zr_raw - leave_z };
        let zl = if open_back {
            z_back_clear.min(zl_raw)
        } else {
            zl_raw + leave_z
        };
        if zr > zl + 0.05 {
            intervals.push((zr, zl));
        }
    }
    intervals
}

fn eval_polyline_dia_at_z(sampled: &[(f64, f64)], z: f64, take_max: bool) -> f64 {
    let mut best: Option<f64> = None;
    for w in sampled.windows(2) {
        let (z0, d0) = w[0];
        let (z1, d1) = w[1];
        let lo = z0.min(z1);
        let hi = z0.max(z1);
        if z >= lo - 1e-6 && z <= hi + 1e-6 {
            let d = if (z1 - z0).abs() > 1e-6 {
                let t = ((z - z0) / (z1 - z0)).clamp(0.0, 1.0);
                d0 + t * (d1 - d0)
            } else if take_max {
                d0.max(d1)
            } else {
                d0.min(d1)
            };
            best = Some(match best {
                None => d,
                Some(b) => if take_max { b.max(d) } else { b.min(d) },
            });
        }
    }
    best.unwrap_or_else(|| sampled.last().map(|&(_, d)| d).unwrap_or(0.0))
}

fn feed_args(op: &ExpandedOp) -> (f64, String) {
    if let Some(q) = op.fields.get("feed").and_then(EvalVal::as_qty) {
        let mode = if q.dimension == Dimension::FeedPerRev { "mm_rev" } else { "mm_min" };
        return (q.value, mode.into());
    }
    (0.15, "mm_rev".into())
}

fn q_or(v: Option<&EvalVal>, default: f64) -> f64 {
    v.and_then(EvalVal::as_qty).map(|q| q.value).unwrap_or(default)
}
