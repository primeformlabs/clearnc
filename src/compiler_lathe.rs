//! Lathe flavor compiler: lowers validated ClearNC lathe setups into neutral MotionPlan.

use serde_json::json;

use crate::expander::{EvalVal, EvaluatedProfile, ExpandedOp, ExpandedProgram};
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

        let mut moves = Vec::new();
        let mut active_tool: Option<String> = None;
        let mut turned_od_profile: Option<&EvaluatedProfile> = None;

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
                        if let Some(prof) = op.fields.get("profile").and_then(EvalVal::as_str).and_then(|n| prog.profiles.get(n)) {
                            turned_od_profile = Some(prof);
                            let doc = q_or(op.fields.get("doc"), 2.0).max(0.1);
                            let leave_dia = q_or(op.fields.get("leave_dia"), 0.4);
                            let leave_z = q_or(op.fields.get("leave_z"), 0.1);
                            if prof.segments.len() >= 2 {
                                let min_d = prof.segments[1..].iter().map(|s| s.dia_mm).reduce(f64::min).unwrap_or(10.0) + leave_dia;
                                let mut cur_d = stock_dia;
                                let mut passes = 0;
                                while cur_d > min_d + 1e-6 && passes < 200 {
                                    passes += 1;
                                    let next_d = (cur_d - 2.0 * doc).max(min_d);
                                    let z_stop = profile_z_at_dia(prof, next_d - leave_dia) + leave_z;
                                    moves.push(Move { kind: "rapid".into(), dia: Some(cur_d + 2.0 * clr_r), z: Some(clr_z), ..base.clone() });
                                    moves.push(Move { kind: "rapid".into(), dia: Some(next_d), z: Some(clr_z), ..base.clone() });
                                    moves.push(Move { kind: "linear".into(), dia: Some(next_d), z: Some(z_stop), feed: Some(feed), feed_mode: Some(fmode.clone()), ..base.clone() });
                                    moves.push(Move { kind: "linear".into(), dia: Some(next_d + 2.0 * clr_r), z: Some(z_stop + clr_r), feed: Some(feed), feed_mode: Some(fmode.clone()), ..base.clone() });
                                    moves.push(Move { kind: "rapid".into(), dia: Some(cur_d + 2.0 * clr_r), z: Some(clr_z), ..base.clone() });
                                    cur_d = next_d;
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
                                moves.push(Move { kind: "rapid".into(), dia: Some(d0 + 2.0 * clr_r), z: Some(z0 + clr_z), ..base.clone() });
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
                                moves.push(Move { kind: "rapid".into(), dia: Some(2.0 * last.r + 2.0 * clr_r), z: Some(last.z + clr_z), ..base.clone() });
                            }
                        }
                    }
                    "bore_rough" => {
                        if let Some(prof) = op.fields.get("profile").and_then(EvalVal::as_str).and_then(|n| prog.profiles.get(n)) {
                            let doc = q_or(op.fields.get("doc"), 1.0).max(0.1);
                            let leave_dia = q_or(op.fields.get("leave_dia"), 0.3);
                            if prof.segments.len() >= 2 {
                                let start_d = prof.segments.iter().map(|s| s.dia_mm).reduce(f64::min).unwrap_or(10.0);
                                let max_d = prof.segments.iter().map(|s| s.dia_mm).reduce(f64::max).unwrap_or(16.0) - leave_dia;
                                let z_end = prof.segments.iter().map(|s| s.z_mm).reduce(f64::min).unwrap_or(-20.0);
                                let mut cur_d = start_d;
                                while cur_d < max_d - 1e-6 {
                                    let next_d = (cur_d + 2.0 * doc).min(max_d);
                                    moves.push(Move { kind: "rapid".into(), dia: Some(next_d), z: Some(clr_z), ..base.clone() });
                                    moves.push(Move { kind: "linear".into(), dia: Some(next_d), z: Some(z_end), feed: Some(feed), feed_mode: Some(fmode.clone()), ..base.clone() });
                                    moves.push(Move { kind: "linear".into(), dia: Some((next_d - 2.0 * clr_r).max(0.0)), z: Some(z_end), feed: Some(feed), feed_mode: Some(fmode.clone()), ..base.clone() });
                                    moves.push(Move { kind: "rapid".into(), dia: Some((next_d - 2.0 * clr_r).max(0.0)), z: Some(clr_z), ..base.clone() });
                                    cur_d = next_d;
                                }
                            }
                        }
                    }
                    "bore_finish" => {
                        if let Some(prof) = op.fields.get("profile").and_then(EvalVal::as_str).and_then(|n| prog.profiles.get(n)) {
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
                        let tw = prog.tools.get(&tool_name).and_then(|t| t.get("width")).and_then(EvalVal::as_qty).map(|q| q.value).unwrap_or(3.0);
                        let peck = q_or(op.fields.get("peck"), 2.0).max(0.2);
                        let local_od = od_dia_at_z(turned_od_profile, Some(z_start), stock_dia);
                        let start_dia = local_od + 2.0 * clr_r;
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

fn feed_args(op: &ExpandedOp) -> (f64, String) {
    if let Some(q) = op.fields.get("feed").and_then(EvalVal::as_qty) {
        let mode = if q.dimension == Dimension::FeedPerRev { "mm_rev" } else { "mm_min" };
        return (q.value, mode.into());
    }
    (0.15, "mm_rev".into())
}

fn profile_z_at_dia(prof: &EvaluatedProfile, dia_mm: f64) -> f64 {
    let mut z_far = prof.segments[0].z_mm;
    for seg in &prof.segments[1..] {
        if seg.dia_mm <= dia_mm + 1e-6 {
            z_far = z_far.min(seg.z_mm);
        } else {
            break;
        }
    }
    z_far
}

fn q_or(v: Option<&EvalVal>, default: f64) -> f64 {
    v.and_then(EvalVal::as_qty).map(|q| q.value).unwrap_or(default)
}
