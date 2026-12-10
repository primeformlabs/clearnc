//! Native 3-Axis Milling `engrave` (Single-Line Part-Number / Text Engraving)
//! and `t_slot` (Undercut T-Slot / Keyseat Milling) validation & toolpath compiler.

use std::collections::HashMap;

use serde_json::json;

use crate::diagnostics::ValidationReport;
use crate::expander::{EvalVal, ExpandedOp, ExpandedProgram, ExpandedSetup};
use crate::motion::Move;
use crate::units::Dimension;
use crate::vector_font::{layout_text, EngravedTextLayout, StrokePolyline};

fn q_val(v: Option<&EvalVal>, dims: &[Dimension]) -> Option<f64> {
    let q = v?.as_qty()?;
    if dims.contains(&q.dimension) {
        Some(q.value)
    } else {
        None
    }
}

fn eval_xy_tuple(v: Option<&EvalVal>) -> Option<(f64, f64)> {
    if let Some(EvalVal::Tuple(items)) = v {
        if items.len() >= 2 {
            let x = q_val(items.first(), &[Dimension::Length])?;
            let y = q_val(items.get(1), &[Dimension::Length])?;
            return Some((x, y));
        }
    }
    None
}

fn eval_xy_or_named_point(v: Option<&EvalVal>, prog: &ExpandedProgram) -> Option<(f64, f64)> {
    if let Some(xy) = eval_xy_tuple(v) {
        return Some(xy);
    }
    if let Some(name) = v.and_then(EvalVal::as_str) {
        if let Some(pts) = prog.points.get(name) {
            return pts.first().copied();
        }
    }
    if let Some(EvalVal::List(items)) = v {
        if let Some(first) = items.first() {
            return eval_xy_or_named_point(Some(first), prog);
        }
    }
    None
}

#[inline]
fn r3(v: f64) -> f64 {
    (v * 1000.0).round() / 1000.0
}

// ============================================================================
// FEATURE A: SINGLE-LINE TEXT ENGRAVING (`engrave`)
// ============================================================================

#[derive(Debug, Clone)]
pub struct EngraveSpec {
    pub text: String,
    pub at: (f64, f64),
    pub height_mm: f64,
    pub depth_mm: f64,
    pub z_face: f64,
    pub angle_deg: f64,
    pub align: String,
    pub spacing: f64,
}

pub fn parse_engrave_spec(op: &ExpandedOp, prog: &ExpandedProgram) -> Option<EngraveSpec> {
    let text = op.fields.get("text").and_then(EvalVal::as_str)?.to_string();
    let height_mm = q_val(op.fields.get("height"), &[Dimension::Length])?;
    let depth_mm = q_val(op.fields.get("depth"), &[Dimension::Length])?;
    let at = eval_xy_or_named_point(op.fields.get("at"), prog).unwrap_or((0.0, 0.0));
    let z_face = q_val(op.fields.get("z_face"), &[Dimension::Length])
        .or_else(|| q_val(op.fields.get("z_top"), &[Dimension::Length]))
        .unwrap_or(0.0);
    let angle_deg = q_val(op.fields.get("angle"), &[Dimension::Angle, Dimension::Count]).unwrap_or(0.0);
    let align = op
        .fields
        .get("align")
        .and_then(EvalVal::as_str)
        .unwrap_or("left")
        .to_ascii_lowercase();
    let spacing = q_val(op.fields.get("spacing"), &[Dimension::Count]).unwrap_or(1.0);
    Some(EngraveSpec {
        text,
        at,
        height_mm,
        depth_mm,
        z_face,
        angle_deg,
        align,
        spacing,
    })
}

/// Lay out `engrave` strokes and apply the active `op.transform` (`Transform2D`).
pub fn engrave_strokes_world(
    op: &ExpandedOp,
    prog: &ExpandedProgram,
) -> Option<(EngraveSpec, EngravedTextLayout)> {
    let spec = parse_engrave_spec(op, prog)?;
    let mut layout = layout_text(
        &spec.text,
        spec.height_mm,
        spec.spacing,
        &spec.align,
        spec.at,
        spec.angle_deg,
    );

    let mut min_x = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_y = f64::NEG_INFINITY;

    let mut transformed_strokes = Vec::with_capacity(layout.strokes.len());
    for st in layout.strokes {
        let pts: Vec<(f64, f64)> = st
            .points
            .into_iter()
            .map(|(x, y)| {
                let (tx, ty) = op.transform.apply_xy(x, y);
                min_x = min_x.min(tx);
                max_x = max_x.max(tx);
                min_y = min_y.min(ty);
                max_y = max_y.max(ty);
                (tx, ty)
            })
            .collect();
        transformed_strokes.push(StrokePolyline { points: pts });
    }
    layout.strokes = transformed_strokes;
    if min_x.is_finite() {
        layout.bounds = (min_x, max_x, min_y, max_y);
    } else {
        let (ax, ay) = op.transform.apply_xy(spec.at.0, spec.at.1);
        layout.bounds = (ax, ax, ay, ay);
    }
    Some((spec, layout))
}

/// Effective cutting diameter for `engrave` Vc/physics checks based on tip geometry and engraving depth.
pub fn engrave_effective_dia_mm(op: &ExpandedOp, tool: &HashMap<String, EvalVal>) -> f64 {
    let tdia = q_val(tool.get("dia"), &[Dimension::Length, Dimension::Diameter]).unwrap_or(6.0);
    let depth = q_val(op.fields.get("depth"), &[Dimension::Length]).unwrap_or(0.25).max(0.05);
    let ttype = tool.get("type").and_then(EvalVal::as_str).unwrap_or("");
    let eff = match ttype {
        "ball_end_mill" => {
            let r = (tdia * 0.5).max(0.25);
            let d = depth.min(r);
            2.0 * (d * (2.0 * r - d)).max(0.0).sqrt()
        }
        _ => {
            let default_ang = if ttype == "engraver" { 60.0 } else { 90.0 };
            let ang = q_val(tool.get("angle"), &[Dimension::Angle, Dimension::Count])
                .unwrap_or(default_ang)
                .clamp(15.0, 160.0);
            let tip_d = q_val(tool.get("tip_dia"), &[Dimension::Length, Dimension::Diameter])
                .or_else(|| q_val(tool.get("tip_rad"), &[Dimension::Length]).map(|r| r * 2.0))
                .unwrap_or(0.2);
            tip_d + 2.0 * depth * (ang * 0.5).to_radians().tan()
        }
    };
    eff.clamp(0.4, tdia.max(0.4))
}

pub fn validate_engrave_op(
    op: &ExpandedOp,
    prog: &ExpandedProgram,
    tool_name: &str,
    tool: &HashMap<String, EvalVal>,
    s_title: &str,
    st_title: &str,
    report: &mut ValidationReport,
) {
    let text_opt = op.fields.get("text").and_then(EvalVal::as_str);
    match text_opt {
        None => {
            report.add_error(
                "CNC-M17",
                "engrave_missing_text",
                "Operation 'engrave' requires a non-empty `text: \"...\"` string.",
                Some(op.span),
                Some(s_title),
                Some(st_title),
                Some("Add `text: \"PART-01\"` to the engrave operation."),
            );
        }
        Some(t) if t.trim().is_empty() => {
            report.add_error(
                "CNC-M17",
                "engrave_empty_text",
                "Operation 'engrave' has empty or whitespace-only `text`.",
                Some(op.span),
                Some(s_title),
                Some(st_title),
                Some("Provide at least one visible ASCII character in `text: \"...\"`."),
            );
        }
        Some(t) => {
            let bad: Vec<char> = t
                .chars()
                .filter(|&c| !crate::vector_font::is_supported_char(c))
                .collect();
            if !bad.is_empty() {
                let bad_str: String = bad.into_iter().collect();
                report.add_warning(
                    "CNC-M17",
                    "engrave_unsupported_chars",
                    format!(
                        "Operation 'engrave' contains unsupported character(s) '{bad_str}' which will be skipped as blank spaces."
                    ),
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    Some("Use supported ASCII characters: A-Z, 0-9, -, ., /, _, :, +, #, (, ), and space."),
                );
            }
        }
    }

    match q_val(op.fields.get("height"), &[Dimension::Length]) {
        Some(h) if h > 0.0 => {
            if h < 0.8 {
                report.add_warning(
                    "CNC-M17",
                    "engrave_very_small_height",
                    format!("Operation 'engrave' height ({h:.2}mm) is very small and may not be legible after machining."),
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    Some("Typical CNC part-number engraving uses height 3mm..12mm."),
                );
            }
        }
        _ => {
            report.add_error(
                "CNC-M17",
                "engrave_invalid_height",
                "Operation 'engrave' requires a positive length `height` (e.g. `height: 6mm`).",
                Some(op.span),
                Some(s_title),
                Some(st_title),
                Some("Specify `height: 6mm` (positive mm)."),
            );
        }
    }

    match q_val(op.fields.get("depth"), &[Dimension::Length]) {
        Some(d) if d > 0.0 => {
            if d > 1.5 {
                report.add_warning(
                    "CNC-M17",
                    "engrave_unusually_deep",
                    format!(
                        "Operation 'engrave' depth ({d:.2}mm) is unusually deep for single-pass engraving (> 1.5mm); risks tip breakage on '{tool_name}'."
                    ),
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    Some("Typical CNC engraving depth is 0.1mm..0.5mm (<= 1.5mm)."),
                );
            }
            if let Some(rc) = q_val(tool.get("reach"), &[Dimension::Length]) {
                if d > rc + 1e-4 {
                    report.add_error(
                        "CNC-M03",
                        "mill_depth_exceeds_reach",
                        format!("Engrave depth ({d:.2}mm) exceeds tool '{tool_name}' reach ({rc:.2}mm)."),
                        Some(op.span),
                        Some(s_title),
                        Some(st_title),
                        None,
                    );
                }
            }
        }
        _ => {
            report.add_error(
                "CNC-M17",
                "engrave_invalid_depth",
                "Operation 'engrave' requires a positive length `depth` (e.g. `depth: 0.25mm`).",
                Some(op.span),
                Some(s_title),
                Some(st_title),
                Some("Specify `depth: 0.25mm` (positive mm below z_face)."),
            );
        }
    }

    if let Some(at_v) = op.fields.get("at") {
        if eval_xy_or_named_point(Some(at_v), prog).is_none() {
            report.add_error(
                "CNC-M17",
                "engrave_invalid_at",
                "Operation 'engrave' field `at` must be an `(x mm, y mm)` coordinate tuple or named points block.",
                Some(op.span),
                Some(s_title),
                Some(st_title),
                Some("Example: `at: (0mm, 0mm)`."),
            );
        }
    }

    if let Some(align_v) = op.fields.get("align") {
        let ok = align_v
            .as_str()
            .is_some_and(|s| matches!(s.to_ascii_lowercase().as_str(), "left" | "center" | "centre" | "right"));
        if !ok {
            report.add_error(
                "CNC-M17",
                "engrave_invalid_align",
                format!(
                    "Operation 'engrave' has unknown align '{}'. Expected 'left', 'center', or 'right'.",
                    align_v.as_str().unwrap_or("<non-string>")
                ),
                Some(op.span),
                Some(s_title),
                Some(st_title),
                Some("Set `align: left`, `align: center`, or `align: right`."),
            );
        }
    }

    if let Some(sp_v) = op.fields.get("spacing") {
        match q_val(Some(sp_v), &[Dimension::Count]) {
            Some(s) if (0.1..=5.0).contains(&s) => {}
            _ => {
                report.add_error(
                    "CNC-M17",
                    "engrave_invalid_spacing",
                    "Operation 'engrave' field `spacing` must be a positive dimensionless multiplier between 0.1 and 5.0 (default 1.0).",
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    Some("Example: `spacing: 1.0` or `spacing: 1.15`."),
                );
            }
        }
    }

    if let Some(ang_v) = op.fields.get("angle") {
        if q_val(Some(ang_v), &[Dimension::Angle, Dimension::Count]).is_none() {
            report.add_error(
                "CNC-U01",
                "unit_mismatch",
                "Operation 'engrave' field `angle` must be an angle (e.g. `angle: 90deg`).",
                Some(op.span),
                Some(s_title),
                Some(st_title),
                None,
            );
        }
    }
}

#[allow(clippy::too_many_arguments)]
pub fn compile_engrave_op(
    moves: &mut Vec<Move>,
    base: &Move,
    op: &ExpandedOp,
    prog: &ExpandedProgram,
    retract_z: f64,
    clearance_z: f64,
    feed: f64,
) {
    let Some((spec, layout)) = engrave_strokes_world(op, prog) else {
        return;
    };
    if layout.strokes.is_empty() {
        return;
    }

    let z_cut = r3(spec.z_face - spec.depth_mm);
    let z_lift = r3(spec.z_face + clearance_z.min(2.0).max(0.5));
    let z_approach = r3((spec.z_face + clearance_z).max(clearance_z).max(z_lift).max(0.5));
    let can_rapid_between_strokes = z_lift >= clearance_z - 1e-6;

    let plunge_feed = q_val(op.fields.get("plunge_feed"), &[Dimension::FeedPerMin])
        .unwrap_or_else(|| (feed * 0.5).max(30.0));
    let pos_feed = (feed * 4.0).max(1200.0);

    let first_pt = layout.strokes[0].points[0];
    moves.push(Move {
        kind: "comment".into(),
        meta: json!({
            "text": format!(
                "ENGRAVE \"{}\" H={:.2}mm D={:.3}mm ({} strokes)",
                spec.text, spec.height_mm, spec.depth_mm, layout.strokes.len()
            )
        }),
        ..base.clone()
    });

    // Approach over first stroke at retract_z, then drop to safe approach Z
    moves.push(Move {
        kind: "rapid".into(),
        x: Some(r3(first_pt.0)),
        y: Some(r3(first_pt.1)),
        ..base.clone()
    });
    moves.push(Move {
        kind: "rapid".into(),
        z: Some(z_approach),
        ..base.clone()
    });
    if z_approach > z_lift + 0.05 {
        moves.push(Move {
            kind: "linear".into(),
            z: Some(z_lift),
            feed: Some(r3(pos_feed)),
            ..base.clone()
        });
    }

    for (idx, stroke) in layout.strokes.iter().enumerate() {
        if stroke.points.len() < 2 {
            continue;
        }
        let start = stroke.points[0];
        if idx > 0 {
            // Lift cleanly above engraved face
            moves.push(Move {
                kind: "rapid".into(),
                z: Some(z_lift),
                ..base.clone()
            });
            // Move to next stroke start (rapid when >= clearance_z; fast G01 when inside recessed pocket)
            if can_rapid_between_strokes {
                moves.push(Move {
                    kind: "rapid".into(),
                    x: Some(r3(start.0)),
                    y: Some(r3(start.1)),
                    ..base.clone()
                });
            } else {
                moves.push(Move {
                    kind: "linear".into(),
                    x: Some(r3(start.0)),
                    y: Some(r3(start.1)),
                    feed: Some(r3(pos_feed)),
                    ..base.clone()
                });
            }
        }

        // Smooth plunge into surface
        moves.push(Move {
            kind: "linear".into(),
            z: Some(z_cut),
            feed: Some(r3(plunge_feed)),
            ..base.clone()
        });

        // Trace polyline stroke at cutting feed
        let mut prev_x = r3(start.0);
        let mut prev_y = r3(start.1);
        for &(px, py) in &stroke.points[1..] {
            let rx = r3(px);
            let ry = r3(py);
            if (rx - prev_x).abs() < 1e-4 && (ry - prev_y).abs() < 1e-4 {
                continue;
            }
            moves.push(Move {
                kind: "linear".into(),
                x: Some(rx),
                y: Some(ry),
                feed: Some(r3(feed)),
                ..base.clone()
            });
            prev_x = rx;
            prev_y = ry;
        }
    }

    // Retract cleanly to retract_z after final stroke
    moves.push(Move {
        kind: "rapid".into(),
        z: Some(r3(retract_z)),
        ..base.clone()
    });
}

// ============================================================================
// FEATURE B: T-SLOT / UNDERCUT MILLING (`t_slot_cutter` + `t_slot`)
// ============================================================================

#[derive(Debug, Clone, Copy)]
pub struct TSlotToolDims {
    pub dia: f64,
    pub cut_width: f64,
    pub neck_dia: f64,
    pub reach: Option<f64>,
}

pub fn resolve_tslot_tool_dims(tool: &HashMap<String, EvalVal>) -> Option<TSlotToolDims> {
    let dia = q_val(tool.get("dia"), &[Dimension::Length, Dimension::Diameter])?;
    let cut_width = q_val(tool.get("cut_width"), &[Dimension::Length])
        .or_else(|| q_val(tool.get("flute_len"), &[Dimension::Length]))
        .or_else(|| q_val(tool.get("thickness"), &[Dimension::Length]))
        .unwrap_or((dia * 0.4).max(2.0));
    let neck_dia = q_val(tool.get("neck_dia"), &[Dimension::Length, Dimension::Diameter])
        .or_else(|| q_val(tool.get("shank_dia"), &[Dimension::Length, Dimension::Diameter]))
        .unwrap_or(dia * 0.55);
    let reach = q_val(tool.get("reach"), &[Dimension::Length])
        .or_else(|| q_val(tool.get("max_depth"), &[Dimension::Length]))
        .or_else(|| q_val(tool.get("max_reach"), &[Dimension::Length]));
    Some(TSlotToolDims {
        dia,
        cut_width,
        neck_dia,
        reach,
    })
}

#[derive(Debug, Clone, PartialEq)]
pub enum TSlotEntry {
    OpenEdge,
    PreBore {
        at: Option<(f64, f64)>,
        dia: Option<f64>,
    },
    Unsupported(String),
    Missing,
}

#[derive(Debug, Clone)]
pub struct TSlotSpec {
    pub from: (f64, f64),
    pub to: (f64, f64),
    pub z_top: f64,
    pub z_bottom: f64,
    pub slot_width: f64,
    pub neck_width: f64,
    pub entry: TSlotEntry,
    pub step_over: Option<f64>,
}

pub fn parse_tslot_entry(op: &ExpandedOp, prog: &ExpandedProgram) -> TSlotEntry {
    let explicit_at = eval_xy_or_named_point(op.fields.get("entry_at"), prog)
        .map(|(x, y)| op.transform.apply_xy(x, y));
    let explicit_dia = q_val(
        op.fields.get("entry_dia"),
        &[Dimension::Length, Dimension::Diameter],
    );

    match op.fields.get("entry") {
        None => TSlotEntry::Missing,
        Some(EvalVal::Call { name, kwargs, .. }) => match name.to_ascii_lowercase().as_str() {
            "open_edge" => TSlotEntry::OpenEdge,
            "pre_bore" | "pre_drill" => {
                let kw_at = eval_xy_or_named_point(kwargs.get("at"), prog)
                    .map(|(x, y)| op.transform.apply_xy(x, y));
                let kw_dia = q_val(kwargs.get("dia"), &[Dimension::Length, Dimension::Diameter]);
                TSlotEntry::PreBore {
                    at: kw_at.or(explicit_at),
                    dia: kw_dia.or(explicit_dia),
                }
            }
            other => TSlotEntry::Unsupported(other.to_string()),
        },
        Some(v) => match v.as_str().unwrap_or("").to_ascii_lowercase().as_str() {
            "open_edge" => TSlotEntry::OpenEdge,
            "pre_bore" | "pre_drill" => TSlotEntry::PreBore {
                at: explicit_at,
                dia: explicit_dia,
            },
            other => TSlotEntry::Unsupported(other.to_string()),
        },
    }
}

pub fn parse_tslot_spec(
    op: &ExpandedOp,
    prog: &ExpandedProgram,
    tool: Option<&HashMap<String, EvalVal>>,
) -> Option<TSlotSpec> {
    let (raw_from, raw_to) = if let (Some(f), Some(t)) = (
        eval_xy_or_named_point(op.fields.get("from"), prog),
        eval_xy_or_named_point(op.fields.get("to"), prog),
    ) {
        (f, t)
    } else if let (Some(c), Some(len)) = (
        eval_xy_or_named_point(op.fields.get("center"), prog),
        q_val(op.fields.get("length"), &[Dimension::Length]),
    ) {
        let ang = q_val(op.fields.get("angle"), &[Dimension::Angle, Dimension::Count])
            .unwrap_or(0.0)
            .to_radians();
        let half = 0.5 * len;
        let dx = half * ang.cos();
        let dy = half * ang.sin();
        ((c.0 - dx, c.1 - dy), (c.0 + dx, c.1 + dy))
    } else {
        return None;
    };

    let from = op.transform.apply_xy(raw_from.0, raw_from.1);
    let to = op.transform.apply_xy(raw_to.0, raw_to.1);

    let z_top = q_val(op.fields.get("z_top"), &[Dimension::Length]).unwrap_or(0.0);
    let z_bottom = q_val(op.fields.get("z_bottom"), &[Dimension::Length])
        .or_else(|| q_val(op.fields.get("depth"), &[Dimension::Length]).map(|d| z_top - d))?;

    let tool_dia = tool
        .and_then(|tf| q_val(tf.get("dia"), &[Dimension::Length, Dimension::Diameter]))
        .unwrap_or(0.0);
    let slot_width = q_val(op.fields.get("slot_width"), &[Dimension::Length]).unwrap_or(tool_dia);
    let neck_width = q_val(op.fields.get("neck_width"), &[Dimension::Length]).unwrap_or(0.0);
    let entry = parse_tslot_entry(op, prog);
    let step_over = q_val(op.fields.get("step_over"), &[Dimension::Length]);

    Some(TSlotSpec {
        from,
        to,
        z_top,
        z_bottom,
        slot_width,
        neck_width,
        entry,
        step_over,
    })
}

/// Stock XY bounding box `(min_x, max_x, min_y, max_y)` in setup-local centered coordinates.
pub fn stock_xy_bounds_for_setup(
    prog: &ExpandedProgram,
    setup: &ExpandedSetup,
) -> Option<(f64, f64, f64, f64)> {
    let raw_dims = if let Some(EvalVal::Tuple(t)) = prog.stock.get("size") {
        if t.len() >= 3 {
            let sx = q_val(t.first(), &[Dimension::Length])?;
            let sy = q_val(t.get(1), &[Dimension::Length])?;
            let sz = q_val(t.get(2), &[Dimension::Length])?;
            [sx, sy, sz]
        } else {
            return None;
        }
    } else if let Some(d) = q_val(
        prog.stock.get("dia").or_else(|| prog.stock.get("od")),
        &[Dimension::Length, Dimension::Diameter],
    ) {
        let h = q_val(
            prog.stock.get("height").or_else(|| prog.stock.get("length")),
            &[Dimension::Length],
        )
        .unwrap_or(d);
        [d, d, h]
    } else {
        return None;
    };

    let oris = crate::motion::resolve_setup_orientations(&prog.setups);
    let rot = oris
        .iter()
        .find(|o| o.setup_index == setup.index)
        .map(|o| o.rot)
        .unwrap_or([[1, 0, 0], [0, 1, 0], [0, 0, 1]]);
    let rot_inv = crate::motion::mat3i_transpose(rot);
    let mut local_dims = [0.0f64; 3];
    for r in 0..3 {
        let mut s = 0.0;
        for c in 0..3 {
            s += (rot_inv[r][c].abs() as f64) * raw_dims[c];
        }
        local_dims[r] = s;
    }
    Some((-0.5 * local_dims[0], 0.5 * local_dims[0], -0.5 * local_dims[1], 0.5 * local_dims[1]))
}

/// Signed distance from point `(x, y)` to the stock XY box:
/// positive = outside the stock box (air gap), 0.0 = on or inside the stock box.
fn dist_outside_stock_box(p: (f64, f64), box_xy: (f64, f64, f64, f64)) -> f64 {
    let (min_x, max_x, min_y, max_y) = box_xy;
    let dx = (min_x - p.0).max(0.0).max(p.0 - max_x);
    let dy = (min_y - p.1).max(0.0).max(p.1 - max_y);
    dx.hypot(dy)
}

/// Checks if extending past `end_pt` in outward unit direction `out_dir` by `dia/2 + 3mm`
/// clears the stock box so the cutter disk has >= `2.0mm` air clearance during vertical descent.
/// Returns the safe open-air approach point if reachable.
fn resolve_open_edge_approach(
    end_pt: (f64, f64),
    out_dir: (f64, f64),
    dia: f64,
    stock_box: Option<(f64, f64, f64, f64)>,
) -> Option<(f64, f64)> {
    let r = dia * 0.5;
    let nominal_ext = r + 3.0;
    let p_nom = (end_pt.0 + out_dir.0 * nominal_ext, end_pt.1 + out_dir.1 * nominal_ext);

    let Some(sbox) = stock_box else {
        return Some(p_nom);
    };

    let dist_nom = dist_outside_stock_box(p_nom, sbox);
    if dist_nom >= r + 2.0 - 0.15 {
        // If raw stock has small trim allowance (~1mm), push slightly further so actual gap >= 3.0mm
        let extra = (r + 3.0 - dist_nom).max(0.0);
        Some((p_nom.0 + out_dir.0 * extra, p_nom.1 + out_dir.1 * extra))
    } else {
        None
    }
}

fn dist_point_to_segment(p: (f64, f64), a: (f64, f64), b: (f64, f64)) -> f64 {
    let vx = b.0 - a.0;
    let vy = b.1 - a.1;
    let l2 = vx * vx + vy * vy;
    if l2 < 1e-12 {
        return (p.0 - a.0).hypot(p.1 - a.1);
    }
    let t = (((p.0 - a.0) * vx + (p.1 - a.1) * vy) / l2).clamp(0.0, 1.0);
    (a.0 + t * vx - p.0).hypot(a.1 + t * vy - p.1)
}

#[allow(clippy::too_many_arguments)]
pub fn validate_tslot_op(
    op: &ExpandedOp,
    prog: &ExpandedProgram,
    setup: &ExpandedSetup,
    tool_name: &str,
    tool: &HashMap<String, EvalVal>,
    drilled_holes: &HashMap<(i64, i64), (f64, f64, f64)>,
    circular_pockets: &HashMap<(i64, i64), (f64, f64)>,
    s_title: &str,
    st_title: &str,
    report: &mut ValidationReport,
) {
    let Some(td) = resolve_tslot_tool_dims(tool) else {
        report.add_error(
            "CNC-M18",
            "tslot_tool_missing_dia",
            format!("T-slot tool '{tool_name}' must declare positive `dia`."),
            Some(op.span),
            Some(s_title),
            Some(st_title),
            None,
        );
        return;
    };

    if td.neck_dia >= td.dia - 1e-4 {
        report.add_error(
            "CNC-M18",
            "invalid_tslot_cutter_geometry",
            format!(
                "T-slot cutter '{tool_name}' neck_dia ({:.2}mm) must be smaller than cutting head dia ({:.2}mm).",
                td.neck_dia, td.dia
            ),
            Some(op.span),
            Some(s_title),
            Some(st_title),
            Some("Set `neck_dia` strictly smaller than `dia` (e.g. dia: 18mm, neck_dia: 10mm)."),
        );
    }

    let Some(spec) = parse_tslot_spec(op, prog, Some(tool)) else {
        report.add_error(
            "CNC-M18",
            "tslot_missing_geometry",
            "Operation 't_slot' requires either `from` + `to` or `center` + `length`, plus `z_bottom` (or `depth`).",
            Some(op.span),
            Some(s_title),
            Some(st_title),
            Some("Specify `from: (-80mm, 0mm), to: (80mm, 0mm), z_top: 0mm, z_bottom: -14mm`."),
        );
        return;
    };

    let slot_len = (spec.to.0 - spec.from.0).hypot(spec.to.1 - spec.from.1);
    if slot_len < 1e-3 {
        report.add_error(
            "CNC-M18",
            "tslot_zero_length",
            "Operation 't_slot' has zero centerline length (`from` and `to` coincide).",
            Some(op.span),
            Some(s_title),
            Some(st_title),
            None,
        );
        return;
    }

    // 1. Validate slot_width >= tool.dia
    if spec.slot_width < td.dia - 1e-4 {
        report.add_error(
            "CNC-M18",
            "tslot_cutter_too_wide",
            format!(
                "T-slot cutter '{tool_name}' (Ø{:.2}mm) is wider than requested `slot_width` ({:.2}mm).",
                td.dia, spec.slot_width
            ),
            Some(op.span),
            Some(s_title),
            Some(st_title),
            Some("Use a smaller-diameter t_slot_cutter or increase `slot_width` to >= tool.dia."),
        );
    }

    // 2. Validate neck_width >= tool.neck_dia + 0.2mm (prevent neck rubbing upper throat walls)
    if op.fields.get("neck_width").is_none() || spec.neck_width <= 0.0 {
        report.add_error(
            "CNC-M18",
            "tslot_missing_neck_width",
            "Operation 't_slot' requires `neck_width` specifying the pre-milled upper throat width.",
            Some(op.span),
            Some(s_title),
            Some(st_title),
            Some("Specify `neck_width` >= tool `neck_dia + 0.2mm`."),
        );
    } else if spec.neck_width < td.neck_dia + 0.2 - 1e-4 {
        report.add_error(
            "CNC-M18",
            "tslot_neck_interference",
            format!(
                "T-slot `neck_width` ({:.2}mm) leaves insufficient clearance for '{tool_name}' neck_dia ({:.2}mm; requires >= {:.2}mm to prevent rubbing upper throat walls).",
                spec.neck_width,
                td.neck_dia,
                td.neck_dia + 0.2
            ),
            Some(op.span),
            Some(s_title),
            Some(st_title),
            Some("Widen the pre-milled upper throat (`neck_width >= neck_dia + 0.4mm`) or choose a T-slot cutter with a slimmer neck."),
        );
    }

    // 3. Validate Z depth, reach, and upper throat clearance for cutter head cut_width
    let total_depth = spec.z_top - spec.z_bottom;
    if total_depth <= 1e-4 {
        report.add_error(
            "CNC-M18",
            "tslot_invalid_depth",
            format!(
                "T-slot `z_bottom` ({:.2}mm) must be below `z_top` ({:.2}mm).",
                spec.z_bottom, spec.z_top
            ),
            Some(op.span),
            Some(s_title),
            Some(st_title),
            None,
        );
    } else {
        if let Some(rc) = td.reach {
            if total_depth > rc + 1e-4 {
                report.add_error(
                    "CNC-M18",
                    "tslot_exceeds_reach",
                    format!(
                        "T-slot depth ({:.2}mm from z_top {:.2}mm to z_bottom {:.2}mm) exceeds '{tool_name}' reach ({:.2}mm).",
                        total_depth, spec.z_top, spec.z_bottom, rc
                    ),
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    Some("Use a longer-reach t_slot_cutter or raise `z_bottom`."),
                );
            }
        }
        if total_depth < td.cut_width - 1e-4 {
            report.add_error(
                "CNC-M18",
                "tslot_insufficient_head_depth",
                format!(
                    "T-slot depth ({:.2}mm) is shallower than '{tool_name}' cutting head height `cut_width` ({:.2}mm); top of cutter head would protrude above `z_top`.",
                    total_depth, td.cut_width
                ),
                Some(op.span),
                Some(s_title),
                Some(st_title),
                Some("Lower `z_bottom` so `z_top - z_bottom >= cut_width` (leaving an overhanging upper lip)."),
            );
        } else if total_depth < td.cut_width + 0.5 {
            report.add_warning(
                "CNC-M18",
                "tslot_thin_upper_lip",
                format!(
                    "T-slot upper overhang lip thickness is only {:.2}mm (depth {:.2}mm vs cutter head {:.2}mm).",
                    total_depth - td.cut_width,
                    total_depth,
                    td.cut_width
                ),
                Some(op.span),
                Some(s_title),
                Some(st_title),
                Some("Ensure at least 1.0–2.0mm upper overhang thickness above the cutter head."),
            );
        }
    }

    // 4. Validate safe non-plunging entry (NEVER allow vertical plunge into solid metal!)
    let u = ((spec.to.0 - spec.from.0) / slot_len, (spec.to.1 - spec.from.1) / slot_len);
    let stock_box = stock_xy_bounds_for_setup(prog, setup);

    match &spec.entry {
        TSlotEntry::Missing => {
            report.add_error(
                "CNC-M18",
                "tslot_vertical_plunge_forbidden",
                format!(
                    "T-slot cutter '{tool_name}' cannot plunge vertically into solid metal; explicit `entry: open_edge` or `entry: pre_bore` is required."
                ),
                Some(op.span),
                Some(s_title),
                Some(st_title),
                Some("Set `entry: open_edge` (when the slot exits a stock edge) or `entry: pre_bore` with `entry_at` and `entry_dia >= tool.dia + 0.5mm`."),
            );
        }
        TSlotEntry::Unsupported(bad) => {
            report.add_error(
                "CNC-M18",
                "tslot_vertical_plunge_forbidden",
                format!(
                    "T-slot cutter '{tool_name}' forbids `entry: {bad}` — T-slot cutters must NEVER plunge vertically into solid metal."
                ),
                Some(op.span),
                Some(s_title),
                Some(st_title),
                Some("Use `entry: open_edge` or `entry: pre_bore` (with pre-drilled/bored hole >= tool.dia + 0.5mm)."),
            );
        }
        TSlotEntry::OpenEdge => {
            let from_open = resolve_open_edge_approach(spec.from, (-u.0, -u.1), td.dia, stock_box);
            let to_open = resolve_open_edge_approach(spec.to, u, td.dia, stock_box);
            if from_open.is_none() && to_open.is_none() {
                report.add_error(
                    "CNC-M18",
                    "tslot_open_edge_inside_stock",
                    format!(
                        "T-slot with `entry: open_edge` cannot plunge safely: neither `from` ({:.1}, {:.1})mm nor `to` ({:.1}, {:.1})mm opens outside the stock boundary by `dia/2 + 2mm` ({:.1}mm).",
                        spec.from.0,
                        spec.from.1,
                        spec.to.0,
                        spec.to.1,
                        td.dia * 0.5 + 2.0
                    ),
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    Some("Extend `from` or `to` to an open stock edge, or switch to `entry: pre_bore` with a pre-bored entry hole >= tool.dia + 0.5mm."),
                );
            }
        }
        TSlotEntry::PreBore { at, dia } => {
            let entry_pt = at.unwrap_or(spec.from);
            let seg_d = dist_point_to_segment(entry_pt, spec.from, spec.to);
            if seg_d > (spec.slot_width * 0.5 + 0.5) {
                report.add_error(
                    "CNC-M18",
                    "tslot_entry_off_centerline",
                    format!(
                        "T-slot `entry_at` ({:.1}, {:.1})mm lies {:.1}mm away from the T-slot centerline.",
                        entry_pt.0, entry_pt.1, seg_d
                    ),
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    Some("Place `entry_at` directly on the T-slot centerline (e.g. at `from` or `to`)."),
                );
            }

            let req_dia = td.dia + 0.5;
            // Match either explicit entry_dia or a preceding drilled/bored/circle-milled hole at entry_pt
            let mut found_dia: Option<f64> = *dia;
            if found_dia.is_none() {
                let mut best_prior: Option<f64> = None;
                for (&(kx, ky), &(hd, hdepth, _)) in drilled_holes {
                    let hx = (kx as f64) * 0.01;
                    let hy = (ky as f64) * 0.01;
                    if (hx - entry_pt.0).hypot(hy - entry_pt.1) <= 0.6 && hdepth >= total_depth - 0.25 {
                        best_prior = Some(best_prior.map_or(hd, |b| b.max(hd)));
                    }
                }
                for (&(kx, ky), &(pd, pdepth)) in circular_pockets {
                    let px = (kx as f64) * 0.01;
                    let py = (ky as f64) * 0.01;
                    if (px - entry_pt.0).hypot(py - entry_pt.1) <= 0.6 && pdepth >= total_depth - 0.25 {
                        best_prior = Some(best_prior.map_or(pd, |b| b.max(pd)));
                    }
                }
                found_dia = best_prior;
            }

            match found_dia {
                None => {
                    report.add_error(
                        "CNC-M18",
                        "tslot_missing_pre_bore",
                        format!(
                            "T-slot with `entry: pre_bore` at ({:.1}, {:.1})mm has no declared `entry_dia` and no preceding drilled/bored entry hole >= Ø{:.2}mm down to depth {:.2}mm.",
                            entry_pt.0, entry_pt.1, req_dia, total_depth
                        ),
                        Some(op.span),
                        Some(s_title),
                        Some(st_title),
                        Some("Pre-drill or circle-mill an entry bore >= tool.dia + 0.5mm at `entry_at` (or declare `entry_dia: ...`)."),
                    );
                }
                Some(ed) if ed < req_dia - 1e-4 => {
                    report.add_error(
                        "CNC-M18",
                        "tslot_pre_bore_too_small",
                        format!(
                            "T-slot `entry: pre_bore` hole diameter (Ø{:.2}mm) is smaller than required clearance Ø{:.2}mm (`tool.dia` {:.2}mm + 0.5mm) — cutter head would crash during vertical descent.",
                            ed, req_dia, td.dia
                        ),
                        Some(op.span),
                        Some(s_title),
                        Some(st_title),
                        Some("Increase the pre-bore entry hole diameter to at least `tool.dia + 0.5mm`."),
                    );
                }
                Some(_) => {}
            }
        }
    }
}

/// Extract sample XY points along a `t_slot` op for multi-stage workholding clamp clearance routing.
pub fn tslot_sample_points_world(
    op: &ExpandedOp,
    prog: &ExpandedProgram,
    tool: Option<&HashMap<String, EvalVal>>,
) -> Vec<(f64, f64)> {
    let Some(spec) = parse_tslot_spec(op, prog, tool) else {
        return Vec::new();
    };
    let len = (spec.to.0 - spec.from.0).hypot(spec.to.1 - spec.from.1);
    let steps = ((len / 5.0).ceil() as usize).clamp(2, 64);
    let mut pts = Vec::with_capacity(steps + 1);
    for i in 0..=steps {
        let t = (i as f64) / (steps as f64);
        pts.push((
            spec.from.0 + (spec.to.0 - spec.from.0) * t,
            spec.from.1 + (spec.to.1 - spec.from.1) * t,
        ));
    }
    pts
}

#[allow(clippy::too_many_arguments)]
pub fn compile_tslot_op(
    moves: &mut Vec<Move>,
    base: &Move,
    op: &ExpandedOp,
    prog: &ExpandedProgram,
    setup: &ExpandedSetup,
    tool: &HashMap<String, EvalVal>,
    retract_z: f64,
    clearance_z: f64,
    feed: f64,
) {
    let Some(td) = resolve_tslot_tool_dims(tool) else {
        return;
    };
    let Some(spec) = parse_tslot_spec(op, prog, Some(tool)) else {
        return;
    };
    let slot_len = (spec.to.0 - spec.from.0).hypot(spec.to.1 - spec.from.1);
    if slot_len < 1e-4 {
        return;
    }

    let z_bottom = r3(spec.z_bottom);
    let z_approach = r3((spec.z_top + clearance_z).max(clearance_z).max(0.5));
    let descend_feed = q_val(op.fields.get("plunge_feed"), &[Dimension::FeedPerMin])
        .unwrap_or_else(|| (feed * 1.5).max(120.0));

    let raw_u = ((spec.to.0 - spec.from.0) / slot_len, (spec.to.1 - spec.from.1) / slot_len);
    let stock_box = stock_xy_bounds_for_setup(prog, setup);

    let half_extra = ((spec.slot_width - td.dia) * 0.5).max(0.0);
    let max_lat_step = spec.step_over.unwrap_or((td.dia * 0.25).max(1.0)).max(0.2);
    let n_lat: usize = if half_extra > 1e-3 {
        (half_extra / max_lat_step).ceil().max(1.0) as usize
    } else {
        0
    };

    match &spec.entry {
        TSlotEntry::OpenEdge => {
            let from_app = resolve_open_edge_approach(spec.from, (-raw_u.0, -raw_u.1), td.dia, stock_box);
            let to_app = resolve_open_edge_approach(spec.to, raw_u, td.dia, stock_box);

            // Orient so `p_enter` is always an open-air approach end
            let (p_enter, p_far, far_is_open, u) = match (from_app, to_app) {
                (Some(fa), Some(ta)) => (fa, ta, true, raw_u),
                (Some(fa), None) => (fa, spec.to, false, raw_u),
                (None, Some(ta)) => (ta, spec.from, false, (-raw_u.0, -raw_u.1)),
                (None, None) => {
                    let ext = td.dia * 0.5 + 3.0;
                    (
                        (spec.from.0 - raw_u.0 * ext, spec.from.1 - raw_u.1 * ext),
                        spec.to,
                        false,
                        raw_u,
                    )
                }
            };
            // Left normal (+n): moving +u cuts +n wall in CLIMB (M03 CW)
            // Right normal (-n): moving -u cuts -n wall in CLIMB (M03 CW)
            let n_left = (-u.1, u.0);

            moves.push(Move {
                kind: "comment".into(),
                meta: json!({
                    "text": format!(
                        "T-SLOT OPEN_EDGE W={:.2}mm NECK={:.2}mm Z={:.2}mm ({})",
                        spec.slot_width,
                        spec.neck_width,
                        z_bottom,
                        if far_is_open { "THROUGH" } else { "BLIND" }
                    )
                }),
                ..base.clone()
            });

            // 1. Rapid in clear air to open-edge approach XY, then rapid Z to approach_z
            moves.push(Move {
                kind: "rapid".into(),
                x: Some(r3(p_enter.0)),
                y: Some(r3(p_enter.1)),
                ..base.clone()
            });
            moves.push(Move {
                kind: "rapid".into(),
                z: Some(z_approach),
                ..base.clone()
            });

            // 2. Feed down vertically in open air outside stock to z_bottom
            moves.push(Move {
                kind: "linear".into(),
                z: Some(z_bottom),
                feed: Some(r3(descend_feed)),
                ..base.clone()
            });

            // 3. Centerline pass
            moves.push(Move {
                kind: "linear".into(),
                x: Some(r3(p_far.0)),
                y: Some(r3(p_far.1)),
                feed: Some(r3(feed)),
                ..base.clone()
            });

            let mut at_enter = false;
            if n_lat > 0 {
                // Step out left/right in climb passes
                for k in 1..=n_lat {
                    let off = half_extra * (k as f64) / (n_lat as f64);
                    // Right wall (-n) climb pass moving p_far -> p_enter
                    if !at_enter {
                        moves.push(Move {
                            kind: "linear".into(),
                            x: Some(r3(p_far.0 - n_left.0 * off)),
                            y: Some(r3(p_far.1 - n_left.1 * off)),
                            feed: Some(r3(feed)),
                            ..base.clone()
                        });
                        moves.push(Move {
                            kind: "linear".into(),
                            x: Some(r3(p_enter.0 - n_left.0 * off)),
                            y: Some(r3(p_enter.1 - n_left.1 * off)),
                            feed: Some(r3(feed)),
                            ..base.clone()
                        });
                        // Shift in open air at p_enter to left wall (+n)
                        moves.push(Move {
                            kind: "linear".into(),
                            x: Some(r3(p_enter.0 + n_left.0 * off)),
                            y: Some(r3(p_enter.1 + n_left.1 * off)),
                            feed: Some(r3(feed)),
                            ..base.clone()
                        });
                        // Left wall (+n) climb pass moving p_enter -> p_far
                        moves.push(Move {
                            kind: "linear".into(),
                            x: Some(r3(p_far.0 + n_left.0 * off)),
                            y: Some(r3(p_far.1 + n_left.1 * off)),
                            feed: Some(r3(feed)),
                            ..base.clone()
                        });
                        // Return to centerline at p_far
                        moves.push(Move {
                            kind: "linear".into(),
                            x: Some(r3(p_far.0)),
                            y: Some(r3(p_far.1)),
                            feed: Some(r3(feed)),
                            ..base.clone()
                        });
                    }
                }
                if !far_is_open {
                    // Must return along centerline to open-air p_enter before retracting
                    moves.push(Move {
                        kind: "linear".into(),
                        x: Some(r3(p_enter.0)),
                        y: Some(r3(p_enter.1)),
                        feed: Some(r3(feed)),
                        ..base.clone()
                    });
                    at_enter = true;
                }
            } else if !far_is_open {
                // Single pass blind T-slot: retract horizontally along centerline back to open air
                moves.push(Move {
                    kind: "linear".into(),
                    x: Some(r3(p_enter.0)),
                    y: Some(r3(p_enter.1)),
                    feed: Some(r3(feed)),
                    ..base.clone()
                });
                at_enter = true;
            }
            let _ = at_enter;

            // 4. Pure vertical retract in open air
            moves.push(Move {
                kind: "rapid".into(),
                z: Some(r3(retract_z)),
                ..base.clone()
            });
        }
        TSlotEntry::PreBore { at, .. } => {
            let entry_pt = at.unwrap_or(spec.from);
            let n_left = (-raw_u.1, raw_u.0);

            moves.push(Move {
                kind: "comment".into(),
                meta: json!({
                    "text": format!(
                        "T-SLOT PRE_BORE AT ({:.2},{:.2}) W={:.2}mm NECK={:.2}mm Z={:.2}mm",
                        entry_pt.0, entry_pt.1, spec.slot_width, spec.neck_width, z_bottom
                    )
                }),
                ..base.clone()
            });

            // 1. Rapid over pre-bored entry hole at retract_z, drop rapid to approach_z
            moves.push(Move {
                kind: "rapid".into(),
                x: Some(r3(entry_pt.0)),
                y: Some(r3(entry_pt.1)),
                ..base.clone()
            });
            moves.push(Move {
                kind: "rapid".into(),
                z: Some(z_approach),
                ..base.clone()
            });

            // 2. Feed down cleanly into the pre-bored hole to z_bottom
            moves.push(Move {
                kind: "linear".into(),
                z: Some(z_bottom),
                feed: Some(r3(descend_feed)),
                ..base.clone()
            });

            // 3. Sweep full centerline (entry -> from if distinct, then from -> to)
            let d_from = (entry_pt.0 - spec.from.0).hypot(entry_pt.1 - spec.from.1);
            if d_from > 1e-3 {
                moves.push(Move {
                    kind: "linear".into(),
                    x: Some(r3(spec.from.0)),
                    y: Some(r3(spec.from.1)),
                    feed: Some(r3(feed)),
                    ..base.clone()
                });
            }
            moves.push(Move {
                kind: "linear".into(),
                x: Some(r3(spec.to.0)),
                y: Some(r3(spec.to.1)),
                feed: Some(r3(feed)),
                ..base.clone()
            });

            // Optional climb widening passes when slot_width > tool.dia
            for k in 1..=n_lat {
                let off = half_extra * (k as f64) / (n_lat as f64);
                // Right wall (-n) climb pass: to -> from
                moves.push(Move {
                    kind: "linear".into(),
                    x: Some(r3(spec.to.0 - n_left.0 * off)),
                    y: Some(r3(spec.to.1 - n_left.1 * off)),
                    feed: Some(r3(feed)),
                    ..base.clone()
                });
                moves.push(Move {
                    kind: "linear".into(),
                    x: Some(r3(spec.from.0 - n_left.0 * off)),
                    y: Some(r3(spec.from.1 - n_left.1 * off)),
                    feed: Some(r3(feed)),
                    ..base.clone()
                });
                // Left wall (+n) climb pass: from -> to
                moves.push(Move {
                    kind: "linear".into(),
                    x: Some(r3(spec.from.0 + n_left.0 * off)),
                    y: Some(r3(spec.from.1 + n_left.1 * off)),
                    feed: Some(r3(feed)),
                    ..base.clone()
                });
                moves.push(Move {
                    kind: "linear".into(),
                    x: Some(r3(spec.to.0 + n_left.0 * off)),
                    y: Some(r3(spec.to.1 + n_left.1 * off)),
                    feed: Some(r3(feed)),
                    ..base.clone()
                });
                // Return to centerline at to
                moves.push(Move {
                    kind: "linear".into(),
                    x: Some(r3(spec.to.0)),
                    y: Some(r3(spec.to.1)),
                    feed: Some(r3(feed)),
                    ..base.clone()
                });
            }

            // 4. Return along centerline to entry_pt before lifting out of the pre-bore
            if (entry_pt.0 - spec.to.0).hypot(entry_pt.1 - spec.to.1) > 1e-3 {
                moves.push(Move {
                    kind: "linear".into(),
                    x: Some(r3(entry_pt.0)),
                    y: Some(r3(entry_pt.1)),
                    feed: Some(r3(feed)),
                    ..base.clone()
                });
            }

            // 5. Feed straight up out of the pre-bored hole to z_approach, then rapid to retract_z
            moves.push(Move {
                kind: "linear".into(),
                z: Some(z_approach),
                feed: Some(r3(descend_feed)),
                ..base.clone()
            });
            moves.push(Move {
                kind: "rapid".into(),
                z: Some(r3(retract_z)),
                ..base.clone()
            });
        }
        TSlotEntry::Missing | TSlotEntry::Unsupported(_) => {}
    }
}
