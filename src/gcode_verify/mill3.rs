//! 3-Axis Milling G-Code Replay, Equivalence & Crash Verification.

use std::collections::{BTreeMap, HashMap};

use serde_json::json;

use crate::diagnostics::Severity;
use crate::expander::{EvalVal, ExpandedProgram, ExpandedSetup};
use crate::machines::{ControllerDialect, RigidTapStyle};
use crate::motion::{
    tooling_map_from_pockets, Mill3PostOptions, MotionPlan, Move, SetupMotion, SoftJawSpec,
    ToolSlot, ToolingMap,
};
use crate::simulate::{simulate_program_with_resolution, SimResolution, SimulationResult};
use crate::units::Dimension;
use crate::CompiledGcode;

use super::control_emu::EmulatedBlock;
use super::external::ControllerOffsetTable;
use super::fast_sim::{try_build_fast_gcode_simulation, ReplayFastPathFlags};
use super::lexer::{parse_gcode_line_with_syntax, DialectSyntax, ParsedLine};
use super::{
    build_compare_summary, build_slot_map, count_plan_cutting_moves, finalize_report, fmt_modal,
    is_cutting_seg_kind, parse_setup_key, parse_soft_jaw_key, parse_step_comment,
    prepare_gcode_simulation, q_val, r3, resolve_tool_name_slot, validate_mill_arc,
    GcodeDivergence, GcodeProgramSummary, GcodeVerificationReport, GcodeVerifyIssue,
    COMPARE_TOL_MM, MAX_COMPARE_DIVERGENCES, POS_TOL_MM,
};

#[derive(Debug, Clone)]
enum SiemensMcallCycle {
    Cycle81 {
        rtp: f64,
        rfp: f64,
        sdis: f64,
        dp: f64,
    },
    Cycle83 {
        rtp: f64,
        rfp: f64,
        sdis: f64,
        dp: f64,
        peck: f64,
        chip_break: bool,
    },
    Cycle84 {
        rtp: f64,
        rfp: f64,
        sdis: f64,
        dp: f64,
        pitch: f64,
        sst: f64,
    },
}

fn parse_cycle_arg_f64(args: &[String], idx: usize) -> Option<f64> {
    args.get(idx)
        .map(|s| s.trim())
        .filter(|s| !s.is_empty())
        .and_then(|s| s.parse::<f64>().ok())
}

#[derive(Debug, Clone)]
struct CrcReplayBlock {
    from: [f64; 3],
    to: [f64; 3],
    mode: i32, // 0=rapid, 1=linear, 2=arc_cw (NC), 3=arc_ccw (NC)
    i: Option<f64>,
    j: Option<f64>,
    r: Option<f64>,
    flip_arcs: bool,
    template: Move,
}

#[derive(Debug, Clone)]
struct CrcReplaySpan {
    side: i8, // +1 = G41 (left), -1 = G42 (right)
    offset_r: f64,
    entry_pos: [f64; 3],
    has_lead_out: bool,
    blocks: Vec<CrcReplayBlock>,
}

/// Resolve arc center `(cx, cy)` and radius `r` in XY plane for an NC G02/G03 block.
fn crc_arc_center_radius(
    x0: f64,
    y0: f64,
    x1: f64,
    y1: f64,
    cw: bool,
    i: Option<f64>,
    j: Option<f64>,
    r: Option<f64>,
) -> Option<(f64, f64, f64)> {
    if i.is_some() || j.is_some() {
        let cx = x0 + i.unwrap_or(0.0);
        let cy = y0 + j.unwrap_or(0.0);
        let rad = (x0 - cx).hypot(y0 - cy);
        if rad > 1e-5 {
            Some((cx, cy, rad))
        } else {
            None
        }
    } else if let Some(r_raw) = r {
        let dx = x1 - x0;
        let dy = y1 - y0;
        let chord = dx.hypot(dy);
        if chord < 1e-5 {
            return None;
        }
        let r_eff = r_raw.abs().max(chord * 0.5);
        let h = (r_eff * r_eff - 0.25 * chord * chord).max(0.0).sqrt();
        let left_c = (!cw && r_raw > 0.0) || (cw && r_raw < 0.0);
        let sign = if left_c { 1.0 } else { -1.0 };
        let cx = 0.5 * (x0 + x1) - sign * (dy / chord) * h;
        let cy = 0.5 * (y0 + y1) + sign * (dx / chord) * h;
        Some((cx, cy, r_eff))
    } else {
        None
    }
}

/// Compute `(start_tangent, end_tangent, start_offset_pt, end_offset_pt, arc_center_opt)` for an XY CRC block.
#[allow(clippy::type_complexity)]
fn crc_block_offset_geom(
    b: &CrcReplayBlock,
    side: i8,
    offset_r: f64,
) -> Option<([f64; 2], [f64; 2], [f64; 2], [f64; 2], Option<(f64, f64, f64)>)> {
    let s = side as f64;
    if matches!(b.mode, 2 | 3) {
        let cw = b.mode == 2;
        let (cx, cy, rad) = crc_arc_center_radius(
            b.from[0], b.from[1], b.to[0], b.to[1], cw, b.i, b.j, b.r,
        )?;
        let u0x = (b.from[0] - cx) / rad;
        let u0y = (b.from[1] - cy) / rad;
        let u1x = (b.to[0] - cx) / rad;
        let u1y = (b.to[1] - cy) / rad;
        // Tangent: CW -> (uy, -ux), CCW -> (-uy, ux)
        let (t0, t1) = if cw {
            ([u0y, -u0x], [u1y, -u1x])
        } else {
            ([-u0y, u0x], [-u1y, u1x])
        };
        // Normal n = (-s * ty, s * tx):
        // CW + G41 (+1) -> (+ux, +uy) outward; CW + G42 (-1) -> (-ux, -uy) inward
        // CCW + G41 (+1) -> (-ux, -uy) inward; CCW + G42 (-1) -> (+ux, +uy) outward
        let r_delta = if cw { s * offset_r } else { -s * offset_r };
        let r_comp = (rad + r_delta).max(0.0);
        let s_off = [cx + u0x * r_comp, cy + u0y * r_comp];
        let e_off = [cx + u1x * r_comp, cy + u1y * r_comp];
        Some((t0, t1, s_off, e_off, Some((cx, cy, r_comp))))
    } else {
        let dx = b.to[0] - b.from[0];
        let dy = b.to[1] - b.from[1];
        let len = dx.hypot(dy);
        if len < 1e-5 {
            return None;
        }
        let tx = dx / len;
        let ty = dy / len;
        let nx = -s * ty;
        let ny = s * tx;
        let s_off = [b.from[0] + nx * offset_r, b.from[1] + ny * offset_r];
        let e_off = [b.to[0] + nx * offset_r, b.to[1] + ny * offset_r];
        Some(([tx, ty], [tx, ty], s_off, e_off, None))
    }
}

/// Flush a buffered `G41`/`G42` .. `G40` cutter-radius compensation span into compensated cutter-center
/// `Move`s for closed-loop material & collision simulation.
fn flush_crc_span(span_opt: &mut Option<CrcReplaySpan>, sim_moves: &mut Vec<Move>) {
    let Some(span) = span_opt.take() else {
        return;
    };
    if span.blocks.is_empty() {
        return;
    }

    let n = span.blocks.len();
    let side = span.side;
    let offset_r = span.offset_r;

    // Identify lead-in (index 0), optional lead-out (index n-1 if has_lead_out && n >= 2), and contour range.
    let lead_out_idx = if span.has_lead_out && n >= 2 {
        Some(n - 1)
    } else {
        None
    };
    let contour_end = lead_out_idx.unwrap_or(n);

    // Find all XY-moving blocks inside the contour portion `1..contour_end`
    let mut contour_xy_indices: Vec<usize> = Vec::new();
    for idx in 1..contour_end {
        if crc_block_offset_geom(&span.blocks[idx], side, offset_r).is_some() {
            contour_xy_indices.push(idx);
        }
    }

    // Minimal case: no middle XY contour blocks (just 1 G41 block optionally followed by G40)
    if contour_xy_indices.is_empty() {
        let b0 = &span.blocks[0];
        if let Some((_, _, _, e_off, arc_opt)) = crc_block_offset_geom(b0, side, offset_r) {
            let mut m = b0.template.clone();
            m.x = Some(r3(e_off[0]));
            m.y = Some(r3(e_off[1]));
            m.z = Some(r3(b0.to[2]));
            if let Some((cx, cy, r_comp)) = arc_opt {
                if r_comp > 0.05 {
                    m.i = Some(r3(cx - span.entry_pos[0]));
                    m.j = Some(r3(cy - span.entry_pos[1]));
                    m.r = None;
                } else {
                    m.kind = "linear".into();
                    m.i = None;
                    m.j = None;
                    m.r = None;
                }
            }
            sim_moves.push(m);
        } else {
            sim_moves.push(b0.template.clone());
        }
        for idx in 1..contour_end {
            sim_moves.push(span.blocks[idx].template.clone());
        }
        if let Some(lo_idx) = lead_out_idx {
            sim_moves.push(span.blocks[lo_idx].template.clone());
        }
        return;
    }

    // Precompute offset geometry for every contour XY block
    #[derive(Clone)]
    struct OffsetSeg {
        block_idx: usize,
        t_start: [f64; 2],
        t_end: [f64; 2],
        s_off: [f64; 2],
        e_off: [f64; 2],
        arc: Option<(f64, f64, f64)>,
        corner_arc_after: Option<([f64; 2], [f64; 2], [f64; 2])>, // (vertex_center, from_pt, to_pt)
    }

    let mut segs: Vec<OffsetSeg> = Vec::with_capacity(contour_xy_indices.len());
    for &bidx in &contour_xy_indices {
        if let Some((t0, t1, s_off, e_off, arc)) =
            crc_block_offset_geom(&span.blocks[bidx], side, offset_r)
        {
            segs.push(OffsetSeg {
                block_idx: bidx,
                t_start: t0,
                t_end: t1,
                s_off,
                e_off,
                arc,
                corner_arc_after: None,
            });
        }
    }

    // Resolve interior corners (inside miter intersection vs outside Type-B corner arc)
    for k in 0..segs.len().saturating_sub(1) {
        let a_e = segs[k].e_off;
        let b_s = segs[k + 1].s_off;
        let gap = (b_s[0] - a_e[0]).hypot(b_s[1] - a_e[1]);
        if gap < 1e-3 {
            continue;
        }
        let ta = segs[k].t_end;
        let tb = segs[k + 1].t_start;
        let cross = ta[0] * tb[1] - ta[1] * tb[0];
        let turn = (side as f64) * cross;
        let vertex = [
            span.blocks[segs[k].block_idx].to[0],
            span.blocks[segs[k].block_idx].to[1],
        ];
        if turn > 1e-4 && segs[k].arc.is_none() && segs[k + 1].arc.is_none() {
            // Inside (concave) line-line corner: trim both segments to exact miter intersection
            let det = ta[0] * tb[1] - ta[1] * tb[0];
            if det.abs() > 1e-6 {
                let rx = b_s[0] - a_e[0];
                let ry = b_s[1] - a_e[1];
                let u = (rx * tb[1] - ry * tb[0]) / det;
                let mx = a_e[0] + u * ta[0];
                let my = a_e[1] + u * ta[1];
                if (mx - vertex[0]).hypot(my - vertex[1]) <= 4.0 * offset_r + 1.0 {
                    segs[k].e_off = [mx, my];
                    segs[k + 1].s_off = [mx, my];
                }
            }
        } else if turn < -1e-4 {
            // Outside (convex) corner: roll cutter around vertex in a radius-offset_r arc
            segs[k].corner_arc_after = Some((vertex, a_e, b_s));
        }
    }

    let mut seg_by_block: HashMap<usize, usize> = HashMap::new();
    for (si, seg) in segs.iter().enumerate() {
        seg_by_block.insert(seg.block_idx, si);
    }

    // 1. Emit lead-in (ramp-on) block 0 from entry_pos to segs[0].s_off
    let mut comp_xy = segs[0].s_off;
    {
        let b0 = &span.blocks[0];
        let mut m0 = b0.template.clone();
        m0.kind = if b0.mode == 0 { "rapid".into() } else { "linear".into() };
        m0.x = Some(r3(comp_xy[0]));
        m0.y = Some(r3(comp_xy[1]));
        m0.z = Some(r3(b0.to[2]));
        m0.i = None;
        m0.j = None;
        m0.r = None;
        sim_moves.push(m0);
    }

    // 2. Emit contour blocks (1..contour_end), preserving pure-Z moves at current compensated XY
    for idx in 1..contour_end {
        let b = &span.blocks[idx];
        if let Some(&si) = seg_by_block.get(&idx) {
            let seg = &segs[si];
            // If previous block ended slightly away from seg.s_off (e.g. non-tangent inside arc joint), bridge cleanly
            if (seg.s_off[0] - comp_xy[0]).hypot(seg.s_off[1] - comp_xy[1]) > 0.02 {
                let mut bridge = b.template.clone();
                bridge.kind = "linear".into();
                bridge.x = Some(r3(seg.s_off[0]));
                bridge.y = Some(r3(seg.s_off[1]));
                bridge.z = Some(r3(b.from[2]));
                bridge.i = None;
                bridge.j = None;
                bridge.r = None;
                sim_moves.push(bridge);
                comp_xy = seg.s_off;
            }

            let mut m = b.template.clone();
            m.x = Some(r3(seg.e_off[0]));
            m.y = Some(r3(seg.e_off[1]));
            m.z = Some(r3(b.to[2]));
            if let Some((cx, cy, r_comp)) = seg.arc {
                if r_comp > 0.05 {
                    m.i = Some(r3(cx - comp_xy[0]));
                    m.j = Some(r3(cy - comp_xy[1]));
                    m.r = None;
                } else {
                    m.kind = "linear".into();
                    m.i = None;
                    m.j = None;
                    m.r = None;
                }
            }
            sim_moves.push(m);
            comp_xy = seg.e_off;

            if let Some((vertex, _from_pt, to_pt)) = seg.corner_arc_after {
                let mut carc = b.template.clone();
                let cw_nc = side > 0;
                carc.kind = if cw_nc ^ b.flip_arcs {
                    "arc_cw".into()
                } else {
                    "arc_ccw".into()
                };
                carc.x = Some(r3(to_pt[0]));
                carc.y = Some(r3(to_pt[1]));
                carc.z = Some(r3(b.to[2]));
                carc.i = Some(r3(vertex[0] - comp_xy[0]));
                carc.j = Some(r3(vertex[1] - comp_xy[1]));
                carc.r = None;
                sim_moves.push(carc);
                comp_xy = to_pt;
            }
        } else {
            // Pure-Z move inside compensated contour: keep current compensated XY
            let mut mz = b.template.clone();
            mz.x = Some(r3(comp_xy[0]));
            mz.y = Some(r3(comp_xy[1]));
            mz.z = Some(r3(b.to[2]));
            mz.i = None;
            mz.j = None;
            mz.r = None;
            sim_moves.push(mz);
        }
    }

    // 3. Emit lead-out (G40 ramp-off) block back to uncompensated target
    if let Some(lo_idx) = lead_out_idx {
        let blo = &span.blocks[lo_idx];
        let mut mlo = blo.template.clone();
        mlo.kind = if blo.mode == 0 { "rapid".into() } else { "linear".into() };
        mlo.x = Some(r3(blo.to[0]));
        mlo.y = Some(r3(blo.to[1]));
        mlo.z = Some(r3(blo.to[2]));
        mlo.i = None;
        mlo.j = None;
        mlo.r = None;
        sim_moves.push(mlo);
    }
}

/// Parse ClearNC `(REF T.. <tool>: ... | WEAR G41 D05: START D=0.000)` or
/// `(REF T.. <tool>: ... | CTRL G41 D05: SET R=5.00)` header comments to learn
/// exact controller D-register radius values (0.0 for wear mode, R for controller mode).
fn parse_ref_crc_comment(
    comment: &str,
    d_reg_offsets: &mut HashMap<usize, f64>,
    tool_crc_offsets: &mut HashMap<String, f64>,
) {
    let up = comment.trim().to_ascii_uppercase();
    if !up.starts_with("REF ") {
        return;
    }
    // Extract tool name before ':' if present: `REF T02 ROUGH_12: ...`
    let tool_key = up
        .split_once(':')
        .and_then(|(left, _)| left.split_whitespace().last())
        .map(str::to_string);

    if let Some(pos) = up.find("WEAR G4") {
        let tail = &up[pos..];
        if tail.contains("START D=0") || tail.contains("START D WEAR=0") {
            if let Some(tk) = &tool_key {
                tool_crc_offsets.insert(tk.clone(), 0.0);
            }
            if let Some(d_pos) = tail.find(" D") {
                let digits: String = tail[d_pos + 2..]
                    .chars()
                    .take_while(|c| c.is_ascii_digit())
                    .collect();
                if let Ok(d_num) = digits.parse::<usize>() {
                    d_reg_offsets.insert(d_num, 0.0);
                }
            }
        }
    } else if let Some(pos) = up.find("CTRL G4") {
        let tail = &up[pos..];
        if let Some(r_pos) = tail.find("SET R=") {
            let num_s: String = tail[r_pos + 6..]
                .chars()
                .take_while(|c| c.is_ascii_digit() || *c == '.' || *c == '-')
                .collect();
            if let Ok(r_val) = num_s.parse::<f64>() {
                let r_abs = r_val.abs();
                if let Some(tk) = &tool_key {
                    tool_crc_offsets.insert(tk.clone(), r_abs);
                }
                if let Some(d_pos) = tail.find(" D") {
                    let digits: String = tail[d_pos + 2..]
                        .chars()
                        .take_while(|c| c.is_ascii_digit())
                        .collect();
                    if let Ok(d_num) = digits.parse::<usize>() {
                        d_reg_offsets.insert(d_num, r_abs);
                    }
                }
            }
        }
    }
}

#[derive(Debug, Clone)]
enum MillReplayEvent {
    ToolChange { line: usize, t: usize, h: Option<usize> },
    WorkOffset { line: usize, offset: String },
    Pause { line: usize },
    GuidedDatum { line: usize },
    ProbeOn { line: usize },
    ProbeOff { line: usize },
    ProbeMove { line: usize, x: f64, y: f64, z: f64 },
    ProbeCycle { line: usize, p_code: i32 },
    G68On { line: usize },
    G69Cancel { line: usize },
    Rapid { line: usize, x: f64, y: f64, z: f64 },
    Linear { line: usize, x: f64, y: f64, z: f64 },
    Arc { line: usize, cw: bool, x: f64, y: f64, z: f64 },
    Tap { line: usize, x: f64, y: f64, z: f64, r: f64 },
}

impl MillReplayEvent {
    fn line(&self) -> usize {
        match *self {
            Self::ToolChange { line, .. }
            | Self::WorkOffset { line, .. }
            | Self::Pause { line }
            | Self::GuidedDatum { line }
            | Self::ProbeOn { line }
            | Self::ProbeOff { line }
            | Self::ProbeMove { line, .. }
            | Self::ProbeCycle { line, .. }
            | Self::G68On { line }
            | Self::G69Cancel { line }
            | Self::Rapid { line, .. }
            | Self::Linear { line, .. }
            | Self::Arc { line, .. }
            | Self::Tap { line, .. } => line,
        }
    }
    fn label(&self) -> &'static str {
        match self {
            Self::ToolChange { .. } => "tool_change (M06)",
            Self::WorkOffset { .. } => "work_offset (G54-G59)",
            Self::Pause { .. } => "pause (M00)",
            Self::GuidedDatum { .. } => "guided_datum (G10 L2)",
            Self::ProbeOn { .. } => "probe_on (G65 P9832)",
            Self::ProbeOff { .. } => "probe_off (G65 P9833)",
            Self::ProbeMove { .. } => "probe_move (G65 P9810)",
            Self::ProbeCycle { .. } => "probe_cycle (G65)",
            Self::G68On { .. } => "coord_rotation (G68)",
            Self::G69Cancel { .. } => "coord_rotation_cancel (G69)",
            Self::Rapid { .. } => "rapid (G00)",
            Self::Linear { .. } => "linear (G01)",
            Self::Arc { cw: true, .. } => "arc_cw (G02)",
            Self::Arc { cw: false, .. } => "arc_ccw (G03)",
            Self::Tap { .. } => "rigid_tap (G84)",
        }
    }
}

pub fn verify_mill_gcode(
    prog: &ExpandedProgram,
    plan: &MotionPlan,
    gcode: &CompiledGcode,
    controller: &str,
    tooling_map: Option<&HashMap<String, usize>>,
    resolution: SimResolution,
) -> GcodeVerificationReport {
    let tmap = tooling_map.map(tooling_map_from_pockets);
    let opts = Mill3PostOptions {
        flip_arcs_on_neg_z: false,
        ..Default::default()
    };
    verify_mill_gcode_with_options(prog, plan, gcode, controller, tmap.as_ref(), &opts, resolution)
}

pub fn verify_mill_gcode_with_options(
    prog: &ExpandedProgram,
    plan: &MotionPlan,
    gcode: &CompiledGcode,
    controller: &str,
    tooling_map: Option<&ToolingMap>,
    opts: &Mill3PostOptions,
    resolution: SimResolution,
) -> GcodeVerificationReport {
    verify_mill_gcode_with_plan_sim(
        prog,
        plan,
        gcode,
        controller,
        tooling_map,
        opts,
        resolution,
        None,
    )
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn verify_mill_gcode_with_plan_sim(
    prog: &ExpandedProgram,
    plan: &MotionPlan,
    gcode: &CompiledGcode,
    controller: &str,
    tooling_map: Option<&ToolingMap>,
    opts: &Mill3PostOptions,
    resolution: SimResolution,
    plan_sim: Option<&SimulationResult>,
) -> GcodeVerificationReport {
    let slot_map = build_slot_map(plan, tooling_map);
    let all_tool_names: Vec<String> = prog.tools.keys().cloned().collect();

    let nc_map: BTreeMap<String, String> = match gcode {
        CompiledGcode::Setups(m) => m.clone(),
        CompiledGcode::Single(s) => {
            let mut m = BTreeMap::new();
            m.insert("setup_1".into(), s.clone());
            m
        }
    };

    let mut all_issues: Vec<GcodeVerifyIssue> = Vec::new();
    let mut all_divergences: Vec<GcodeDivergence> = Vec::new();
    let mut prog_summaries: Vec<GcodeProgramSummary> = Vec::new();
    let mut replayed_setups: Vec<SetupMotion> = Vec::new();
    let mut setup_key_by_idx: HashMap<usize, String> = HashMap::new();
    let mut setup_max_dev: HashMap<usize, f64> = HashMap::new();
    let mut setup_eq_errors: HashMap<usize, usize> = HashMap::new();
    let mut replay_flags: HashMap<usize, ReplayFastPathFlags> = HashMap::new();
    let mut total_replayed_moves = 0usize;
    let mut global_max_dev = 0.0f64;

    for (prog_key, nc_text) in &nc_map {
        if let Some(setup_idx) = parse_soft_jaw_key(prog_key) {
            let expected_setup = plan.setups.iter().find(|s| s.index == setup_idx);
            let sj_spec = expected_setup.and_then(|s| s.soft_jaw.as_ref());
            let (summary, mut issues) = verify_single_soft_jaw_program(
                prog_key,
                nc_text,
                controller,
                setup_idx,
                prog,
                sj_spec,
                &slot_map,
                &all_tool_names,
            );
            total_replayed_moves += summary.replayed_moves;
            global_max_dev = global_max_dev.max(summary.max_deviation_mm);
            prog_summaries.push(summary);
            all_issues.append(&mut issues);
            continue;
        }

        let setup_idx = parse_setup_key(prog_key).unwrap_or(1);
        setup_key_by_idx.insert(setup_idx, prog_key.clone());
        let expected_setup = plan.setups.iter().find(|s| s.index == setup_idx);
        let exp_setup = prog.setups.get(setup_idx.saturating_sub(1));

        let (summary, mut issues, mut divs, replayed_sm, flags) = replay_and_verify_mill_setup(
            prog_key,
            nc_text,
            controller,
            setup_idx,
            prog,
            exp_setup,
            expected_setup,
            &slot_map,
            &all_tool_names,
            opts,
        );
        replay_flags.insert(setup_idx, flags);
        total_replayed_moves += summary.replayed_moves;
        global_max_dev = global_max_dev.max(summary.max_deviation_mm);
        setup_max_dev
            .entry(setup_idx)
            .and_modify(|v| *v = v.max(summary.max_deviation_mm))
            .or_insert(summary.max_deviation_mm);
        *setup_eq_errors.entry(setup_idx).or_insert(0) += summary.equivalence_errors;
        prog_summaries.push(summary);
        all_issues.append(&mut issues);
        all_divergences.append(&mut divs);
        replayed_setups.push(replayed_sm);
    }

    replayed_setups.sort_by_key(|s| s.index);

    let replayed_plan = MotionPlan {
        program_name: plan.program_name.clone(),
        flavor: plan.flavor.clone(),
        material: plan.material.clone(),
        tools_used: plan.tools_used.clone(),
        tools_declared: plan.tools_declared.clone(),
        tool_declared_slots: plan.tool_declared_slots.clone(),
        setups: replayed_setups,
    };

    let gcode_sim = if !replayed_plan.setups.is_empty() && !prog.setups.is_empty() {
        let mut sim = plan_sim
            .and_then(|ps| {
                try_build_fast_gcode_simulation(
                    prog,
                    plan,
                    &replayed_plan,
                    ps,
                    resolution,
                    &prog_summaries,
                    &all_issues,
                    &all_divergences,
                    &replay_flags,
                )
            })
            .unwrap_or_else(|| simulate_program_with_resolution(prog, &replayed_plan, resolution));
        prepare_gcode_simulation(&mut sim, gcode, &setup_key_by_idx);
        for s in &sim.setups {
            let gc_cuts = s.segments.iter().filter(|seg| is_cutting_seg_kind(&seg.kind)).count();
            let pkey = setup_key_by_idx
                .get(&s.setup_index)
                .cloned()
                .unwrap_or_else(|| format!("setup_{}", s.setup_index));
            if let Some(ps) = prog_summaries.iter_mut().find(|p| p.program_key == pkey) {
                ps.gcode_cutting_segments = gc_cuts;
            }
        }
        for c in &sim.collisions {
            let pkey = setup_key_by_idx
                .get(&c.setup_index)
                .cloned()
                .unwrap_or_else(|| format!("setup_{}", c.setup_index));
            if let Some(ps) = prog_summaries.iter_mut().find(|p| p.program_key == pkey) {
                ps.sim_collisions += 1;
                ps.ok = false;
            }
            all_issues.push(GcodeVerifyIssue {
                code: "CNC-GC05".into(),
                severity: Severity::Error,
                rule: format!("gcode_{}", c.kind),
                program_key: pkey,
                gcode_line: c.source_line,
                message: format!("[G-code Replay {}] {}", c.code, c.message),
                hint: Some(
                    "Emitted G-code caused a simulated crash against stock, tool shank, or workholding."
                        .into(),
                ),
                setup_index: Some(c.setup_index),
                source_line: None,
            });
        }
        Some(sim)
    } else {
        None
    };

    let compare = Some(build_compare_summary(
        plan,
        gcode_sim.as_ref(),
        &setup_key_by_idx,
        &setup_max_dev,
        &setup_eq_errors,
        all_divergences,
    ));

    finalize_report(
        controller,
        &prog.flavor,
        total_replayed_moves,
        global_max_dev,
        prog_summaries,
        all_issues,
        compare,
        gcode_sim,
    )
}

struct MillParsedItem {
    line_no: usize,
    raw: String,
    pl: ParsedLine,
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn replay_and_verify_mill_blocks(
    program_key: &str,
    blocks: &[EmulatedBlock],
    total_source_lines: usize,
    controller: &str,
    setup_idx: usize,
    prog: &ExpandedProgram,
    exp_setup: Option<&ExpandedSetup>,
    expected_setup: Option<&SetupMotion>,
    slot_map: &HashMap<String, ToolSlot>,
    all_tool_names: &[String],
    opts: &Mill3PostOptions,
    offset_table: Option<&ControllerOffsetTable>,
    is_external: bool,
) -> (GcodeProgramSummary, Vec<GcodeVerifyIssue>, Vec<GcodeDivergence>, SetupMotion) {
    let items: Vec<MillParsedItem> = blocks
        .iter()
        .map(|b| MillParsedItem {
            line_no: b.source_gcode_line,
            raw: b.rendered_line.clone(),
            pl: b.parsed.clone(),
        })
        .collect();
    let (summary, issues, divs, sm, _flags) = replay_and_verify_mill_items(
        program_key,
        &items,
        total_source_lines.max(1),
        controller,
        setup_idx,
        prog,
        exp_setup,
        expected_setup,
        slot_map,
        all_tool_names,
        opts,
        offset_table,
        is_external,
    );
    (summary, issues, divs, sm)
}

#[allow(clippy::too_many_arguments)]
fn replay_and_verify_mill_setup(
    program_key: &str,
    nc_text: &str,
    controller: &str,
    setup_idx: usize,
    prog: &ExpandedProgram,
    exp_setup: Option<&ExpandedSetup>,
    expected_setup: Option<&SetupMotion>,
    slot_map: &HashMap<String, ToolSlot>,
    all_tool_names: &[String],
    opts: &Mill3PostOptions,
) -> (
    GcodeProgramSummary,
    Vec<GcodeVerifyIssue>,
    Vec<GcodeDivergence>,
    SetupMotion,
    ReplayFastPathFlags,
) {
    let mut issues: Vec<GcodeVerifyIssue> = Vec::new();
    let machine_profile = crate::machines::resolve_machine(controller);
    let dialect = machine_profile
        .as_ref()
        .map(|m| m.dialect)
        .unwrap_or(ControllerDialect::MitsubishiM80);
    let syntax = DialectSyntax::from_dialect(dialect);
    let lines: Vec<&str> = nc_text.lines().collect();
    let items: Vec<MillParsedItem> = lines
        .iter()
        .enumerate()
        .map(|(idx0, raw)| {
            let line_no = idx0 + 1;
            let pl = parse_gcode_line_with_syntax(
                line_no,
                raw,
                program_key,
                Some(setup_idx),
                syntax,
                &mut issues,
            );
            MillParsedItem {
                line_no,
                raw: (*raw).to_string(),
                pl,
            }
        })
        .collect();
    let (summary, mut replay_issues, divs, sm, flags) = replay_and_verify_mill_items(
        program_key,
        &items,
        lines.len(),
        controller,
        setup_idx,
        prog,
        exp_setup,
        expected_setup,
        slot_map,
        all_tool_names,
        opts,
        None,
        false,
    );
    issues.append(&mut replay_issues);
    let mut summary = summary;
    summary.modal_errors = issues
        .iter()
        .filter(|i| i.severity == Severity::Error && i.code != "CNC-GC04")
        .count();
    summary.ok = summary.modal_errors == 0 && summary.equivalence_errors == 0;
    (summary, issues, divs, sm, flags)
}

#[allow(clippy::too_many_arguments)]
fn replay_and_verify_mill_items(
    program_key: &str,
    items: &[MillParsedItem],
    total_source_lines: usize,
    controller: &str,
    setup_idx: usize,
    prog: &ExpandedProgram,
    exp_setup: Option<&ExpandedSetup>,
    expected_setup: Option<&SetupMotion>,
    slot_map: &HashMap<String, ToolSlot>,
    all_tool_names: &[String],
    opts: &Mill3PostOptions,
    offset_table: Option<&ControllerOffsetTable>,
    is_external: bool,
) -> (
    GcodeProgramSummary,
    Vec<GcodeVerifyIssue>,
    Vec<GcodeDivergence>,
    SetupMotion,
    ReplayFastPathFlags,
) {
    let mut issues: Vec<GcodeVerifyIssue> = Vec::new();
    let mut divergences: Vec<GcodeDivergence> = Vec::new();
    // Reconstruct the raw program text for the controller-compliance audit. The parsed
    // items retain their original source lines, so line numbers stay aligned whether we
    // came from a compiler-emitted program or an externally emulated one.
    let nc_text = items
        .iter()
        .map(|it| it.raw.as_str())
        .collect::<Vec<_>>()
        .join("\n");

    let expected_m00_moves: Vec<&Move> = expected_setup
        .map(|s| {
            s.moves
                .iter()
                .filter(|mv| match mv.kind.as_str() {
                    "pause" => {
                        let is_seed_probe = mv.meta["seed_kind"].as_str() == Some("operator_seed")
                            && mv.meta["mode"].as_str() == Some("probe");
                        let is_guided = mv.meta["mode"].as_str() == Some("guided_macro")
                            || mv.meta["guided_macro"].as_bool().unwrap_or(false);
                        !is_seed_probe && !is_guided
                    }
                    "inprocess_probe" => mv.meta["mode"].as_str().unwrap_or("manual") != "probe",
                    _ => false,
                })
                .collect()
        })
        .unwrap_or_default();
    let mut m00_cursor = 0usize;

    let retract_z = exp_setup
        .and_then(|s| q_val(s.safety.get("retract_z"), &[Dimension::Length]))
        .unwrap_or(25.0);
    let setup_has_clamp_swap = exp_setup.is_some_and(|s| {
        s.steps
            .iter()
            .any(|st| st.ops.iter().any(|op| op.kind == "clamp_swap"))
    });
    let orientation = expected_setup
        .map(|s| s.orientation.clone())
        .or_else(|| exp_setup.map(|s| s.orientation.clone()))
        .unwrap_or_else(|| "+Z".into());
    let flip_arcs = opts.flip_arcs_on_neg_z && orientation.trim() == "-Z";

    // Active corner G54/G55 XY origin shift (zero for stock_center)
    let (datum_shift_x, datum_shift_y) = exp_setup
        .map(|s| {
            let f = crate::datum_frame::resolve_mill3_xy_datum(prog, s);
            (f.shift_x, f.shift_y)
        })
        .unwrap_or((0.0, 0.0));

    // Half the stock's extent along this setup's own X/Y (a side setup sees a different face).
    let stock_half_xy: Option<(f64, f64)> = exp_setup
        .and_then(|s| crate::motion::setup_stock_dims(prog, s, None))
        .map(|(lx, ly, _)| (lx / 2.0, ly / 2.0))
        .or_else(|| match prog.stock.get("size") {
            Some(EvalVal::Tuple(t)) if t.len() == 3 => {
                let d = |i: usize| t[i].as_qty().map(|q| q.value).unwrap_or(100.0);
                let setup_rot = crate::motion::resolve_setup_orientations(&prog.setups)
                    .into_iter()
                    .find(|o| o.setup_index == setup_idx)
                    .map_or(crate::motion::MAT3I_IDENTITY, |o| o.rot);
                let (lx, ly, _) = crate::motion::setup_local_extents(setup_rot, (d(0), d(1), d(2)));
                Some((lx / 2.0, ly / 2.0))
            }
            _ => None,
        });

    let mut saw_o = false;
    let mut saw_siemens_header = false;
    let mut saw_okuma_header = false;
    let mut saw_m30 = false;
    let mut plane_g17 = is_external;
    let mut abs_g90 = is_external;
    let mut initial_work_offset: Option<String> = None;
    let mut active_work_offset: Option<String> = None;
    let mut observed_work_offsets: Vec<String> = Vec::new();
    let mut active_g52: [f64; 3] = [0.0, 0.0, 0.0];
    let mut observed_nonzero_g52: Option<[f64; 3]> = None;
    let mut saw_g52_cancel = false;
    let mut g68_active = false;
    let mut used_g68 = false;
    let mut g05_active = false;
    let mut probe_active = false;

    let mut active_tool_t: Option<usize> = None;
    let mut staged_tool_t: Option<usize> = None;
    let mut active_tool_name: Option<String> = None;
    let mut h_active = false;
    let mut spindle_on = false;
    let mut active_spindle_s: f64 = 0.0;
    let mut tsc_stopped_spindle: Option<i32> = None;
    let mut feed: Option<f64> = None;
    let mut motion_mode: Option<i32> = None;
    let mut m29_pending = false;
    let mut in_canned_cycle = false;
    let mut canned_return_g99 = false; // Modal ISO G98 (false, initial Z) vs G99 (true, R-plane)
    let mut active_iso_drill_cycle: Option<(i32, f64, f64, f64, f64)> = None; // (g_code, z_bot, r_plane, peck, initial_z)
    let mut active_siemens_mcall: Option<SiemensMcallCycle> = None;
    let mut okuma_g71_z: Option<f64> = None;
    let mut okuma_m53_active = false;
    let mut z_at_home = false;
    let mut any_non_home_z = false;

    // G41/G42/G40 + D cutter-radius compensation replay state
    let mut crc_side: i8 = 0; // 0 = G40, +1 = G41 (left), -1 = G42 (right)
    let mut crc_d_reg: Option<usize> = None;
    let mut crc_span: Option<CrcReplaySpan> = None;
    let mut used_nonzero_crc = false;
    let mut ref_d_offsets: HashMap<usize, f64> = HashMap::new();
    let mut ref_tool_crc_offsets: HashMap<String, f64> = HashMap::new();

    let machine_profile = crate::machines::resolve_machine_with_custom(controller);
    let dialect = machine_profile
        .as_ref()
        .map(|m| m.dialect)
        .unwrap_or(ControllerDialect::MitsubishiM80);
    let is_siemens = dialect == ControllerDialect::Siemens840d;
    let is_haas = dialect == ControllerDialect::HaasNgc;
    let is_syntec = dialect == ControllerDialect::SyntecMill;
    let is_brother = dialect == ControllerDialect::BrotherSpeedio;
    let is_okuma = dialect == ControllerDialect::OkumaOsp;
    // Okuma OSP defaults to machine parameter mm (G21 is optional on OSP-P300M/P500)
    let mut metric_g21 = is_okuma || is_external;
    let smoothing_lbl = match dialect {
        ControllerDialect::MazakEia => "G05 P2",
        ControllerDialect::Siemens840d => "CYCLE832",
        ControllerDialect::HaasNgc => "G187",
        ControllerDialect::BrotherSpeedio => "M298 / G05.1",
        ControllerDialect::OkumaOsp => "G131 Super-NURBS",
        _ => "G05 / G05.1",
    };
    let require_g52_cancel = !is_external
        && machine_profile
            .as_ref()
            .map(|m| m.options.emit_g52_reset)
            .unwrap_or(controller == "mitsubishi_m80");
    let tap_style = machine_profile
        .as_ref()
        .map(|m| m.options.rigid_tap_style)
        .unwrap_or_else(|| {
            if matches!(controller, "fanuc_mill" | "mazak_matrix_nexus2") {
                RigidTapStyle::FanucM29
            } else {
                RigidTapStyle::MitsubishiCommaR1
            }
        });

    let mut cur_x = 0.0f64;
    let mut cur_y = 0.0f64;
    let mut cur_z = retract_z;
    let mut haas_air_active = false;

    let mut cur_step_index = 1usize;
    let mut cur_step_title = String::from("G-code Replay");

    let mut events: Vec<MillReplayEvent> = Vec::new();
    let mut sim_moves: Vec<Move> = Vec::new();

    for item in items {
        let line_no = item.line_no;
        let raw = item.raw.as_str();
        let pl = &item.pl;

        if let Some((si, st)) = parse_step_comment(&pl.comments) {
            cur_step_index = si;
            cur_step_title = st;
        }
        for cmt in &pl.comments {
            parse_ref_crc_comment(cmt, &mut ref_d_offsets, &mut ref_tool_crc_offsets);
        }
        if pl.is_siemens_header {
            saw_siemens_header = true;
            continue;
        }
        if pl.is_okuma_header {
            saw_okuma_header = true;
            continue;
        }
        if is_siemens && pl.has_paren_comment {
            issues.push(GcodeVerifyIssue {
                code: "CNC-GC01".into(),
                severity: Severity::Error,
                rule: "gcode_syntax_error".into(),
                program_key: program_key.into(),
                gcode_line: line_no,
                message: "Parenthetical comment '(...)' is illegal in native Siemens SINUMERIK mode; use ';' comments.".into(),
                hint: Some("Replace '(...)' comments with semicolon '; ...' comments on Siemens SINUMERIK.".into()),
                setup_index: Some(setup_idx),
                source_line: None,
            });
        }
        if pl.is_macro_b {
            continue;
        }
        if pl.program_number.is_some() {
            saw_o = true;
        }
        if is_siemens && !pl.comments.is_empty() && line_no <= 3 {
            saw_siemens_header = true;
        }

        // Siemens native dialect forbidden ISO/Fanuc codes
        if is_siemens {
            if pl.has_g(21) || pl.has_g(20) {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "ISO unit code G21/G20 is invalid in native Siemens SINUMERIK mode (use G71/G70).".into(),
                    hint: Some("Emit G71 for metric mm on Siemens SINUMERIK 828D/840D.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if pl.has_g(43) || pl.has_g(49) {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Fanuc tool length offset G43/G49 is invalid in native Siemens SINUMERIK mode (use D1..D9 and D0).".into(),
                    hint: Some("Activate tool offsets with D1 after T.. M6 and cancel with D0 on Siemens SINUMERIK.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if pl.has_g(28) {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Fanuc reference return G28 is invalid in native Siemens SINUMERIK mode (use SUPA G00 Z0. D0).".into(),
                    hint: Some("Use SUPA G00 Z0. D0 for safe machine-coordinate Z retract on Siemens SINUMERIK.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if pl.has_m(29) {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Fanuc rigid tap sync M29 is invalid in native Siemens SINUMERIK mode (use MCALL CYCLE84).".into(),
                    hint: Some("Use native MCALL CYCLE84(...) + MCALL for rigid tapping on Siemens SINUMERIK.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
        }

        // Okuma OSP-M forbidden Fanuc codes
        if is_okuma {
            if pl.has_g(43) || pl.has_g(49) {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Fanuc tool length offset G43/G49 is invalid on Okuma OSP-M (use G56 H<n> and G53).".into(),
                    hint: Some("Activate Z tool length offset with G56 H<n> and cancel with G53 on Okuma OSP-M.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if pl.g_codes.iter().any(|g| matches!(g, 54 | 55 | 57 | 58 | 59))
                || pl.has_g_sub(54, 1)
            {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Fanuc work offset G54-G59 / G54.1 is invalid on Okuma OSP-M (use G15 H<n> for Work Coordinate System).".into(),
                    hint: Some("Use G15 H1..H200 for work coordinate systems on Okuma OSP-M.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if pl.has_g(84) {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Fanuc G84 rigid tap is invalid on Okuma OSP-M native profile (use G71 Z<ret> + G284 ... M53).".into(),
                    hint: Some("Emit G71 Z<ret> followed by G284 ... M53 and G80 on Okuma OSP-M.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if pl.has_m(29) {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Fanuc rigid tap sync M29 is invalid on Okuma OSP-M (G284 synchronizes natively without M29).".into(),
                    hint: Some("Remove M29 before G284 on Okuma OSP-M.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
        }

        // Brother Speedio forbidden codes & smoothing M298/M299
        if is_brother {
            if pl.has_m(29) {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Fanuc rigid tap sync M29 is invalid on Brother Speedio (use native G77/G78 without M29).".into(),
                    hint: Some("Remove M29 and use G99 G77 ... I<pitch> S<rpm> on Brother Speedio.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if pl.has_g(84) {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Fanuc G84 rigid tap is invalid on Brother Speedio native profile (use G77/G78 with I pitch and no F word).".into(),
                    hint: Some("Use Brother-native G77 (RH) or G78 (LH) synchronized tapping.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if pl.has_m(298) {
                match pl.l {
                    Some(0) => g05_active = false,
                    Some(l) if l > 0 => g05_active = true,
                    _ => {
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_unsafe_modal_state".into(),
                            program_key: program_key.into(),
                            gcode_line: line_no,
                            message: "Brother M298 High-Accuracy mode requires a non-negative L level (L0=off, L1..L7=on).".into(),
                            hint: Some("Emit M298 L0 to turn off or M298 L1..L7 to enable smoothing.".into()),
                            setup_index: Some(setup_idx),
                            source_line: None,
                        });
                    }
                }
                continue;
            }
            if pl.has_m(299) {
                g05_active = false;
                continue;
            }
        }

        if let Some(s) = pl.s {
            active_spindle_s = s;
        }
        // Do not overwrite cutting feedrate from Okuma G131 upper-feed limit or Brother G77/G78
        if let Some(f) = pl.f {
            if !(is_okuma && pl.has_g(131)) && !(is_brother && (pl.has_g(77) || pl.has_g(78))) {
                feed = Some(f);
            }
        }

        // Rigid tap M29 checks across ISO dialects
        if pl.has_m(29) {
            if is_haas {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "M29 rigid tap synchronization is invalid on Haas NGC; Haas uses native synchronous G84 directly.".into(),
                    hint: Some("Remove M29 before G84 on Haas NGC.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            } else if !is_siemens && !is_brother && !is_okuma {
                if pl.has_g(84) {
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_unsafe_modal_state".into(),
                        program_key: program_key.into(),
                        gcode_line: line_no,
                        message: "M29 rigid tap synchronization must be on its own standalone block immediately before G84 (cannot be merged onto the G84 line).".into(),
                        hint: Some("Emit M29 S<rpm> on a separate block immediately preceding G99 G84.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                m29_pending = true;
                spindle_on = true;
                tsc_stopped_spindle = None;
            }
        } else if is_syntec && m29_pending && !pl.has_g(84) && (!pl.g_codes.is_empty() || !pl.m_codes.is_empty() || pl.has_axis_word()) {
            // Syntec 21MA requires M29 immediately preceding G84 with no intervening NC blocks
            m29_pending = false;
        }

        if pl.has_m(3) || pl.has_m(4) {
            if probe_active {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Spindle start (M03/M04) issued while touch probe is active!".into(),
                    hint: Some("Turn off and unload the touch probe (G65 P9833 + M06) before starting spindle.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            spindle_on = true;
            tsc_stopped_spindle = None;
        }
        if pl.has_m(5) {
            spindle_on = false;
            active_spindle_s = 0.0;
            tsc_stopped_spindle = None;
        }
        // Haas NGC TSC spindle interlock: BOTH M88 and M89 stop the spindle!
        // Haas NGC Auto Air Gun: M83 on / M84 off (does NOT stop spindle, must cancel before M06/M30).
        if is_haas {
            if pl.has_m(88) {
                spindle_on = false;
                tsc_stopped_spindle = Some(88);
            }
            if pl.has_m(89) {
                spindle_on = false;
                tsc_stopped_spindle = Some(89);
            }
            if pl.has_m(83) {
                haas_air_active = true;
            }
            if pl.has_m(84) {
                haas_air_active = false;
            }
        }

        let is_prog_end = pl.has_m(30) || (is_okuma && pl.has_m(2));
        if is_prog_end {
            flush_crc_span(&mut crc_span, &mut sim_moves);
            crc_side = 0;
            saw_m30 = true;
            if is_haas && haas_air_active {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_haas_air_active".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Program ended (M30) while Haas M83 Auto Air Gun was still active (missing M84).".into(),
                    hint: Some("Emit M84 to shut off Haas Auto Air Gun before M30.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if in_canned_cycle {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Program ended (M30) while canned cycle G84 was still active (missing G80).".into(),
                    hint: Some("Emit G80 to cancel the tapping/drilling cycle before M30.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if active_siemens_mcall.is_some() {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Program ended (M30) while Siemens MCALL modal cycle was still active (missing bare MCALL cancel).".into(),
                    hint: Some("Cancel MCALL CYCLE81/83/84 with bare MCALL before M30.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if probe_active {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Program ended (M30) while touch probe remained active (missing G65 P9833).".into(),
                    hint: Some("Switch off probe with G65 P9833 before program end.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if g68_active {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Active G68 coordinate rotation was not cancelled with G69 before M30.".into(),
                    hint: Some("Always cancel G68 rotation with G69 before ending the setup.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if g05_active {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: format!("High-speed contour smoothing ({smoothing_lbl}) was not cancelled before M30."),
                    hint: Some("Always cancel high-speed smoothing (G05 P0, G05.1 Q0, G187, or CYCLE832()) before M30.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if !is_external && active_g52.iter().any(|&v| v.abs() > 1e-4) {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Active G52 shift was not cancelled with G52 X0. Y0. Z0. before M30.".into(),
                    hint: Some("Emit G52 X0. Y0. Z0. before M30.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if require_g52_cancel && !saw_g52_cancel {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Mitsubishi M80 program is missing G52 X0. Y0. Z0. safety cancel.".into(),
                    hint: Some("Emit G52 X0. Y0. Z0. at header and before M30 on Mitsubishi M80.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if spindle_on {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: if is_external { Severity::Warning } else { Severity::Error },
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Spindle was not stopped with M05 before M30.".into(),
                    hint: Some("Emit M05 before M30.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            continue;
        }

        // Siemens SUPA machine-coordinate safe home retract (`SUPA G00 Z0. D0`)
        if pl.has_siemens_keyword("SUPA") {
            if is_siemens {
                if let Some(d_val) = pl.d {
                    if d_val.round() as i32 == 0 {
                        h_active = false;
                    }
                }
            }
            if pl.z.is_some() {
                z_at_home = true;
                cur_z = retract_z;
            }
            continue;
        }

        // Siemens CYCLE832 high-speed contour smoothing & CYCLE982/971 tool-setter check
        if let Some((ref cname, ref cargs)) = pl.cycle_call {
            if cname == "CYCLE832" {
                let is_off = cargs.is_empty()
                    || cargs.get(1).is_some_and(|a| a.eq_ignore_ascii_case("_OFF"))
                    || cargs
                        .first()
                        .and_then(|a| a.parse::<f64>().ok())
                        .is_some_and(|v| v <= 0.0);
                g05_active = !is_off;
                continue;
            }
            if cname == "CYCLE982" || cname == "CYCLE971" {
                continue;
            }
            if cname == "CYCLE977" {
                let mvar = cargs
                    .first()
                    .and_then(|a| a.parse::<i32>().ok())
                    .unwrap_or(101);
                let p_code = if mvar == 101 || mvar == 102 { 9814 } else { 9812 };
                events.push(MillReplayEvent::ProbeCycle {
                    line: line_no,
                    p_code,
                });
                continue;
            }
        }
        if is_siemens
            && (pl.has_siemens_keyword("CYCLE982") || pl.has_siemens_keyword("CYCLE971"))
        {
            continue;
        }

        // Okuma CALL OO30 tool-setter check / CALL OO10 in-process probing cycle
        if is_okuma {
            let up = raw.trim_start().to_ascii_uppercase();
            if up.starts_with("CALL OO30") {
                continue;
            }
            if up.starts_with("CALL OO10") {
                let pmod = pl
                    .okuma_call
                    .as_ref()
                    .and_then(|(_, params)| {
                        params
                            .iter()
                            .find(|(k, _)| k == "PMOD")
                            .map(|(_, v)| v.round() as i32)
                    })
                    .unwrap_or(1);
                let p_code = if pmod == 1 || pmod == 2 { 9814 } else { 9812 };
                events.push(MillReplayEvent::ProbeCycle {
                    line: line_no,
                    p_code,
                });
                continue;
            }
        }

        // Optional stop M01 (manual tool verification)
        if pl.has_m(1) {
            continue;
        }

        // Siemens MCALL modal drilling/peck/rigid-tap cycle invocation or bare MCALL cancel
        if pl.has_siemens_keyword("MCALL") {
            if let Some((ref cname, ref cargs)) = pl.cycle_call {
                if g05_active {
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_unsafe_modal_state".into(),
                        program_key: program_key.into(),
                        gcode_line: line_no,
                        message: format!("Siemens modal cycle {cname} invoked while CYCLE832 smoothing is active."),
                        hint: Some("Cancel smoothing with CYCLE832() before MCALL CYCLE81/83/84.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if !abs_g90 || !metric_g21 || !plane_g17 {
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_unsafe_modal_state".into(),
                        program_key: program_key.into(),
                        gcode_line: line_no,
                        message: format!("Siemens modal cycle {cname} executed without G71/G17/G90 safety modes active."),
                        hint: None,
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if active_tool_t.is_none() || !h_active {
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_unsafe_modal_state".into(),
                        program_key: program_key.into(),
                        gcode_line: line_no,
                        message: format!("Siemens modal cycle {cname} executed without active D1..D9 cutting edge offset."),
                        hint: Some("Activate D1 after T.. M6 before calling Siemens machining cycles.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if !spindle_on {
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_unsafe_modal_state".into(),
                        program_key: program_key.into(),
                        gcode_line: line_no,
                        message: format!("Siemens modal cycle {cname} executed while spindle is stopped."),
                        hint: Some("Start spindle (S.. M03) before MCALL CYCLE81/83/84.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                match cname.as_str() {
                    "CYCLE81" => {
                        let rtp = parse_cycle_arg_f64(cargs, 0).unwrap_or(2.0);
                        let rfp = parse_cycle_arg_f64(cargs, 1).unwrap_or(0.0);
                        let sdis = parse_cycle_arg_f64(cargs, 2).unwrap_or(2.0).abs();
                        let dp = parse_cycle_arg_f64(cargs, 3)
                            .or_else(|| parse_cycle_arg_f64(cargs, 4).map(|dpr| rfp - dpr.abs()))
                            .unwrap_or(-5.0);
                        active_siemens_mcall = Some(SiemensMcallCycle::Cycle81 { rtp, rfp, sdis, dp });
                    }
                    "CYCLE83" => {
                        let rtp = parse_cycle_arg_f64(cargs, 0).unwrap_or(2.0);
                        let rfp = parse_cycle_arg_f64(cargs, 1).unwrap_or(0.0);
                        let sdis = parse_cycle_arg_f64(cargs, 2).unwrap_or(2.0).abs();
                        let dp = parse_cycle_arg_f64(cargs, 3)
                            .or_else(|| parse_cycle_arg_f64(cargs, 4).map(|dpr| rfp - dpr.abs()))
                            .unwrap_or(-10.0);
                        let peck = parse_cycle_arg_f64(cargs, 6)
                            .or_else(|| parse_cycle_arg_f64(cargs, 5).map(|fdep| (rfp - fdep).abs()))
                            .unwrap_or(3.0)
                            .max(0.5);
                        let chip_break = parse_cycle_arg_f64(cargs, 11)
                            .is_some_and(|v| v.round() as i32 == 0);
                        active_siemens_mcall = Some(SiemensMcallCycle::Cycle83 {
                            rtp,
                            rfp,
                            sdis,
                            dp,
                            peck,
                            chip_break,
                        });
                    }
                    "CYCLE84" => {
                        let rtp = parse_cycle_arg_f64(cargs, 0).unwrap_or(2.0);
                        let rfp = parse_cycle_arg_f64(cargs, 1).unwrap_or(0.0);
                        let sdis = parse_cycle_arg_f64(cargs, 2).unwrap_or(2.0).abs();
                        let dp = parse_cycle_arg_f64(cargs, 3)
                            .or_else(|| parse_cycle_arg_f64(cargs, 4).map(|dpr| rfp - dpr.abs()))
                            .unwrap_or(-10.0);
                        let mpit = parse_cycle_arg_f64(cargs, 7).filter(|v| v.abs() > 1e-6);
                        let pit = parse_cycle_arg_f64(cargs, 8).filter(|v| v.abs() > 1e-6);
                        let sst = parse_cycle_arg_f64(cargs, 10).unwrap_or(0.0);
                        if mpit.is_none() && pit.is_none() {
                            issues.push(GcodeVerifyIssue {
                                code: "CNC-GC02".into(),
                                severity: Severity::Error,
                                rule: "gcode_unsafe_modal_state".into(),
                                program_key: program_key.into(),
                                gcode_line: line_no,
                                message: "Siemens CYCLE84 rigid tap is missing a nonzero PIT or MPIT thread pitch.".into(),
                                hint: Some("Provide signed PIT (mm/rev) or MPIT (ISO thread size) in CYCLE84.".into()),
                                setup_index: Some(setup_idx),
                                source_line: None,
                            });
                        }
                        if sst <= 0.0 {
                            issues.push(GcodeVerifyIssue {
                                code: "CNC-GC02".into(),
                                severity: Severity::Error,
                                rule: "gcode_unsafe_modal_state".into(),
                                program_key: program_key.into(),
                                gcode_line: line_no,
                                message: "Siemens CYCLE84 rigid tap requires positive SST tapping spindle RPM (> 0).".into(),
                                hint: Some("Specify positive SST and SST1 spindle speeds in CYCLE84.".into()),
                                setup_index: Some(setup_idx),
                                source_line: None,
                            });
                        }
                        let pitch = pit.or(mpit).unwrap_or(1.0);
                        active_siemens_mcall = Some(SiemensMcallCycle::Cycle84 {
                            rtp,
                            rfp,
                            sdis,
                            dp,
                            pitch,
                            sst,
                        });
                    }
                    _ => {}
                }
            } else {
                // Bare `MCALL` cancels active modal cycle
                active_siemens_mcall = None;
            }
            continue;
        }

        let mut line_iso_wo: Option<String> = None;
        for &g in &pl.g_codes {
            match g {
                21 if !is_siemens => metric_g21 = true,
                71 if is_siemens => metric_g21 = true,
                17 => plane_g17 = true,
                90 => abs_g90 = true,
                91 => abs_g90 = false,
                49 => h_active = false,
                54..=59 if !is_okuma => line_iso_wo = Some(format!("G{g}")),
                80 => {
                    in_canned_cycle = false;
                    active_iso_drill_cycle = None;
                    okuma_g71_z = None;
                    okuma_m53_active = false;
                    motion_mode = Some(80);
                }
                98 => canned_return_g99 = false,
                99 => canned_return_g99 = true,
                0 | 1 | 2 | 3 | 81 | 82 | 83 | 84 | 77 | 78 | 284 | 274 => motion_mode = Some(g),
                _ => {}
            }
        }
        // Flush any open G41/G42 span on bare G40 (no axis words), tool change, or canned cycle entry
        if pl.has_g(40) && !pl.has_axis_word() {
            flush_crc_span(&mut crc_span, &mut sim_moves);
            crc_side = 0;
        }
        if pl.has_m(6) || pl.has_g(81) || pl.has_g(82) || pl.has_g(83) || pl.has_g(73) || pl.has_g(84) {
            flush_crc_span(&mut crc_span, &mut sim_moves);
            if pl.has_m(6) {
                crc_side = 0;
                crc_d_reg = None;
            }
        }
        if !is_okuma && pl.has_g_sub(54, 1) {
            if let Some(p_num) = pl.p.map(|v| v.round() as i64).filter(|&v| (1..=300).contains(&v)) {
                line_iso_wo = Some(format!("G54.1 P{p_num}"));
            } else {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Extended work offset G54.1 requires a valid P register (P1..P300).".into(),
                    hint: Some("Emit G54.1 P1..P6 for extended work coordinate offsets.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
        }
        if let Some(new_wo) = line_iso_wo {
            if !observed_work_offsets.contains(&new_wo) {
                observed_work_offsets.push(new_wo.clone());
            }
            if initial_work_offset.is_none() {
                initial_work_offset = Some(new_wo.clone());
            } else if active_work_offset.as_deref() != Some(new_wo.as_str()) {
                if in_canned_cycle || active_siemens_mcall.is_some() {
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_unsafe_modal_state".into(),
                        program_key: program_key.into(),
                        gcode_line: line_no,
                        message: format!(
                            "Work offset switch to {new_wo} issued while a canned drilling/tapping cycle is still active."
                        ),
                        hint: Some("Cancel canned cycles (G80 / MCALL) before switching work offsets.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if g05_active {
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_unsafe_modal_state".into(),
                        program_key: program_key.into(),
                        gcode_line: line_no,
                        message: format!(
                            "Work offset switch to {new_wo} issued while {smoothing_lbl} smoothing is still active."
                        ),
                        hint: Some("Cancel high-speed smoothing before switching work offsets.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                events.push(MillReplayEvent::WorkOffset {
                    line: line_no,
                    offset: new_wo.clone(),
                });
                sim_moves.push(Move {
                    kind: "work_offset_switch".into(),
                    work_offset: Some(new_wo.clone()),
                    meta: json!({ "work_offset": new_wo }),
                    setup_title: expected_setup.map(|s| s.title.clone()).unwrap_or_default(),
                    step_index: cur_step_index,
                    step_title: cur_step_title.clone(),
                    op_kind: "work_offset_switch".into(),
                    source_line: line_no,
                    gcode_line: Some(line_no),
                    ..Default::default()
                });
            }
            active_work_offset = Some(new_wo);
        }

        // Okuma OSP-M native work offset (`G15 H1..H200`), tool length (`G56 H..` / `G53`),
        // safe home (`G30 P1`), Super-NURBS (`G131`/`G130`), and canned-cycle return plane (`G71 Z..`)
        if is_okuma {
            if pl.has_g(15) {
                if let Some(h) = pl.h.filter(|&v| (1..=200).contains(&v)) {
                    let new_wo = crate::datum_frame::iso_wcs_from_okuma_h(h);
                    if !observed_work_offsets.contains(&new_wo) {
                        observed_work_offsets.push(new_wo.clone());
                    }
                    if initial_work_offset.is_none() {
                        initial_work_offset = Some(new_wo.clone());
                    } else if active_work_offset.as_deref() != Some(new_wo.as_str()) {
                        if in_canned_cycle {
                            issues.push(GcodeVerifyIssue {
                                code: "CNC-GC02".into(),
                                severity: Severity::Error,
                                rule: "gcode_unsafe_modal_state".into(),
                                program_key: program_key.into(),
                                gcode_line: line_no,
                                message: format!(
                                    "Okuma G15 H{h} work offset switch issued while a canned cycle is still active (missing G80)."
                                ),
                                hint: Some("Emit G80 before switching Okuma G15 H<n> work coordinate systems.".into()),
                                setup_index: Some(setup_idx),
                                source_line: None,
                            });
                        }
                        if g05_active {
                            issues.push(GcodeVerifyIssue {
                                code: "CNC-GC02".into(),
                                severity: Severity::Error,
                                rule: "gcode_unsafe_modal_state".into(),
                                program_key: program_key.into(),
                                gcode_line: line_no,
                                message: format!(
                                    "Okuma G15 H{h} work offset switch issued while {smoothing_lbl} is active (missing G130)."
                                ),
                                hint: Some("Cancel Super-NURBS with G130 before switching Okuma G15 H<n>.".into()),
                                setup_index: Some(setup_idx),
                                source_line: None,
                            });
                        }
                        events.push(MillReplayEvent::WorkOffset {
                            line: line_no,
                            offset: new_wo.clone(),
                        });
                        sim_moves.push(Move {
                            kind: "work_offset_switch".into(),
                            work_offset: Some(new_wo.clone()),
                            meta: json!({ "work_offset": new_wo }),
                            setup_title: expected_setup.map(|s| s.title.clone()).unwrap_or_default(),
                            step_index: cur_step_index,
                            step_title: cur_step_title.clone(),
                            op_kind: "work_offset_switch".into(),
                            source_line: line_no,
                            gcode_line: Some(line_no),
                            ..Default::default()
                        });
                    }
                    active_work_offset = Some(new_wo);
                } else {
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_unsafe_modal_state".into(),
                        program_key: program_key.into(),
                        gcode_line: line_no,
                        message: "Okuma G15 work coordinate system requires a valid positive H register (H1..H200).".into(),
                        hint: Some("Emit G15 H1..H200 to select a Work Coordinate System on Okuma OSP-M.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                continue;
            }
            if pl.has_g(56) {
                if let Some(h) = pl.h.filter(|&v| v > 0) {
                    h_active = true;
                    if let Some(MillReplayEvent::ToolChange { h: ev_h, .. }) = events.last_mut() {
                        if ev_h.is_none() {
                            *ev_h = Some(h as usize);
                        }
                    }
                } else {
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_unsafe_modal_state".into(),
                        program_key: program_key.into(),
                        gcode_line: line_no,
                        message: "Okuma G56 Z-axis tool length offset is missing a valid positive H register.".into(),
                        hint: Some("Emit G56 H<offset> immediately after T<tool> M06 on Okuma OSP-M.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                continue;
            }
            if pl.has_g(53) {
                h_active = false;
                continue;
            }
            if pl.has_g(30) {
                z_at_home = true;
                cur_z = retract_z;
                continue;
            }
            if pl.has_g(131) {
                if let Some(e_tol) = pl.e {
                    if e_tol <= 0.0 {
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_unsafe_modal_state".into(),
                            program_key: program_key.into(),
                            gcode_line: line_no,
                            message: "Okuma G131 Super-NURBS E tolerance must be strictly positive.".into(),
                            hint: None,
                            setup_index: Some(setup_idx),
                            source_line: None,
                        });
                    }
                }
                g05_active = true;
                continue;
            }
            if pl.has_g(130) {
                g05_active = false;
                continue;
            }
            if pl.has_g(71) {
                if let Some(z_ret) = pl.z {
                    okuma_g71_z = Some(z_ret);
                } else {
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_unsafe_modal_state".into(),
                        program_key: program_key.into(),
                        gcode_line: line_no,
                        message: "Okuma G71 canned-cycle return plane block is missing a Z<level> word.".into(),
                        hint: Some("Emit G71 Z<return_height> immediately before G284/G81/G83 on Okuma OSP-M.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                continue;
            }
        }

        // G10 L2 P.. datum write (Guided Macro B or two-hole probe)
        if pl.has_g(10) {
            if pl.l == Some(2) {
                events.push(MillReplayEvent::GuidedDatum { line: line_no });
            }
            continue;
        }

        // G68 / G69 coordinate rotation
        if pl.has_g(68) {
            g68_active = true;
            used_g68 = true;
            events.push(MillReplayEvent::G68On { line: line_no });
            continue;
        }
        if pl.has_g(69) {
            g68_active = false;
            events.push(MillReplayEvent::G69Cancel { line: line_no });
            continue;
        }

        // G65 Renishaw touch-probe macro cycles
        if pl.has_g(65) {
            let p_code = pl.p.map(|v| v.round() as i32).unwrap_or(0);
            if spindle_on {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: format!("Touch-probe macro G65 P{p_code} executed while spindle is spinning!"),
                    hint: Some("Stop spindle (M05) before activating or running any touch-probe macro.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            match p_code {
                9832 => {
                    probe_active = true;
                    events.push(MillReplayEvent::ProbeOn { line: line_no });
                }
                9833 => {
                    probe_active = false;
                    events.push(MillReplayEvent::ProbeOff { line: line_no });
                }
                9810 => {
                    if !probe_active {
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_unsafe_modal_state".into(),
                            program_key: program_key.into(),
                            gcode_line: line_no,
                            message: "Protected probe move G65 P9810 executed before probe-on (G65 P9832).".into(),
                            hint: None,
                            setup_index: Some(setup_idx),
                            source_line: None,
                        });
                    }
                    let nx = pl.x.unwrap_or(cur_x);
                    let ny = pl.y.unwrap_or(cur_y);
                    let nz = pl.z.unwrap_or(cur_z);
                    cur_x = nx;
                    cur_y = ny;
                    cur_z = nz;
                    z_at_home = false;
                    any_non_home_z = true;
                    events.push(MillReplayEvent::ProbeMove {
                        line: line_no,
                        x: nx,
                        y: ny,
                        z: nz,
                    });
                }
                9811 | 9812 | 9814 | 9823 | 9843 => {
                    if !probe_active {
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_unsafe_modal_state".into(),
                            program_key: program_key.into(),
                            gcode_line: line_no,
                            message: format!("Probe measurement G65 P{p_code} executed before probe-on (G65 P9832)."),
                            hint: None,
                            setup_index: Some(setup_idx),
                            source_line: None,
                        });
                    }
                    events.push(MillReplayEvent::ProbeCycle {
                        line: line_no,
                        p_code,
                    });
                }
                _ => {}
            }
            continue;
        }

        // G52 local coordinate shift (Siemens: programmable frame `TRANS X.. Y.. Z..`, bare `TRANS` cancels)
        if pl.has_g(52) || (is_siemens && pl.siemens_keywords.iter().any(|k| k == "TRANS")) {
            let sx = pl.x.unwrap_or(0.0);
            let sy = pl.y.unwrap_or(0.0);
            let sz = pl.z.unwrap_or(0.0);
            active_g52 = [sx, sy, sz];
            if sx.abs() <= 1e-4 && sy.abs() <= 1e-4 && sz.abs() <= 1e-4 {
                saw_g52_cancel = true;
            } else {
                observed_nonzero_g52 = Some(active_g52);
            }
            continue;
        }

        // G28 home return & G53 machine-coordinate safe Z home (Haas NGC; Okuma G53 handled above)
        if pl.has_g(28) || (!is_okuma && pl.has_g(53)) {
            if pl.z.is_some() {
                z_at_home = true;
                cur_z = retract_z;
            }
            continue;
        }

        // High-speed contour control smoothing:
        // - Mazak Matrix Nexus 2 / Syntec 21MA HPCC: G05 P2 / P10000 on, G05 P0 off
        // - FANUC AICC / Makino SGI.5 / Syntec 21MA: G05.1 Q1 [E..] on, G05.1 Q0 off
        // - Haas NGC: G187 P1/P2/P3 [E..] on, G187 (no P) off
        if pl.has_g(5) {
            let p_val = pl.p.map(|v| v.round() as i32).unwrap_or(0);
            g05_active = p_val > 0;
            continue;
        }
        if pl.has_g_sub(5, 1) {
            let q_val = pl.q.map(|v| v.round() as i32).unwrap_or(0);
            if let Some(e_tol) = pl.e {
                if e_tol <= 0.0 {
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_unsafe_modal_state".into(),
                        program_key: program_key.into(),
                        gcode_line: line_no,
                        message: "G05.1 E smoothing tolerance must be strictly positive.".into(),
                        hint: None,
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
            }
            g05_active = q_val > 0;
            continue;
        }
        if pl.has_g(187) {
            if let Some(e_tol) = pl.e {
                if e_tol <= 0.0 {
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_unsafe_modal_state".into(),
                        program_key: program_key.into(),
                        gcode_line: line_no,
                        message: "Haas G187 E corner-rounding tolerance must be strictly positive.".into(),
                        hint: None,
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
            }
            g05_active = pl.p.is_some();
            continue;
        }

        // G04 dwell
        if pl.has_g(4) {
            let valid_dwell = pl.x.is_some_and(|v| v >= 0.0) || pl.p.is_some_and(|v| v >= 0.0);
            if !valid_dwell {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "G04 dwell block is missing a non-negative X or P duration.".into(),
                    hint: None,
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            continue;
        }

        // G43 tool length offset (ISO/Fanuc/Haas/Mazak/Mitsubishi/Syntec/Brother; not Siemens/Okuma)
        if pl.has_g(43) && !(is_brother && pl.has_g(100)) {
            if !is_siemens && !is_okuma {
                if let Some(h) = pl.h.filter(|&v| v > 0) {
                    h_active = true;
                    if let Some(tbl) = offset_table {
                        if !tbl.h_lengths_mm.is_empty() && !tbl.h_lengths_mm.contains_key(&(h as usize)) {
                            issues.push(GcodeVerifyIssue {
                                code: "CNC-GC02".into(),
                                severity: Severity::Error,
                                rule: "gcode_missing_tool_offset".into(),
                                program_key: program_key.into(),
                                gcode_line: line_no,
                                message: format!("G43 H{h:02} length offset is not defined in controller offset table."),
                                hint: Some("Add a matching H offset entry in the external tool table.".into()),
                                setup_index: Some(setup_idx),
                                source_line: None,
                            });
                        }
                    }
                    if let Some(MillReplayEvent::ToolChange { h: ev_h, .. }) = events
                        .iter_mut()
                        .rev()
                        .find(|e| matches!(e, MillReplayEvent::ToolChange { .. }))
                    {
                        if ev_h.is_none() {
                            *ev_h = Some(h as usize);
                        }
                    }
                    if pl.z.is_none() && (!is_external || dialect == ControllerDialect::MitsubishiM80) {
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_standalone_g43_without_z".into(),
                            program_key: program_key.into(),
                            gcode_line: line_no,
                            message: "Standalone G43 H.. without a Z coordinate causes +Z soft-overtravel alarm on Mitsubishi M80 and ISO mills at Z home.".into(),
                            hint: Some("Position XY first, then combine G43 H<offset> with the Z approach on the same block (e.g. G00 G43 H05 Z30.).".into()),
                            setup_index: Some(setup_idx),
                            source_line: None,
                        });
                    }
                } else {
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_unsafe_modal_state".into(),
                        program_key: program_key.into(),
                        gcode_line: line_no,
                        message: "G43 tool length compensation is missing a valid positive H register.".into(),
                        hint: Some("Emit G00 G43 H<offset> Z<retract> after XY positioning.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
            }
            if pl.x.is_none() && pl.y.is_none() && pl.z.is_none() {
                continue;
            }
        }

        // Brother Speedio G100 concurrent ATC block
        if is_brother && pl.has_g(100) {
            if g68_active {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Tool change G100 issued while G68 coordinate rotation is still active (missing G69).".into(),
                    hint: Some("Cancel coordinate rotation with G69 before tool change, then restore G68 after tool change.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            let disallowed_m = pl
                .m_codes
                .iter()
                .copied()
                .find(|&m| !matches!(m, 3 | 4 | 8));
            if let Some(bm) = disallowed_m {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: format!("Brother G100 concurrent ATC block contains disallowed M{bm:02} code."),
                    hint: Some("Do not embed M00/M06/M29/M30 inside a Brother G100 concurrent ATC block.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if let Some(t_num) = pl.t.filter(|&v| v > 0).map(|v| v as usize) {
                active_tool_t = Some(t_num);
                let h_opt = pl.h.filter(|&v| v > 0).map(|v| v as usize);
                if let Some(hv) = h_opt {
                    if hv != t_num {
                        issues.push(GcodeVerifyIssue {
                            code: "CNC-GC02".into(),
                            severity: Severity::Error,
                            rule: "gcode_unsafe_modal_state".into(),
                            program_key: program_key.into(),
                            gcode_line: line_no,
                            message: format!("Brother G100 block has mismatched H{hv:02} vs T{t_num:02}."),
                            hint: Some("Match G43 H<n> with T<n> on Brother G100 concurrent ATC blocks.".into()),
                            setup_index: Some(setup_idx),
                            source_line: None,
                        });
                    }
                    h_active = true;
                } else {
                    h_active = false;
                }
                active_tool_name = offset_table
                    .and_then(|tbl| tbl.t_tool_names.get(&t_num).cloned())
                    .or_else(|| resolve_tool_name_slot(t_num, &pl.comments, slot_map, all_tool_names));
                events.push(MillReplayEvent::ToolChange {
                    line: line_no,
                    t: t_num,
                    h: h_opt,
                });
                if let (Some(nx), Some(ny)) = (pl.x, pl.y) {
                    cur_x = nx;
                    cur_y = ny;
                }
                if let Some(nz) = pl.z {
                    cur_z = nz;
                    z_at_home = false;
                }
            } else {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Brother G100 concurrent ATC block is missing a valid positive T<tool> number.".into(),
                    hint: Some("Specify T<tool> on every G100 concurrent ATC block.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            continue;
        }

        // Siemens standalone cutting edge offset activation (`D1`..`D9`) or cancel (`D0`)
        if is_siemens && pl.d.is_some() && !pl.has_m(6) {
            let d_int = pl.d.unwrap_or(0.0).round() as i32;
            if d_int == 0 {
                h_active = false;
            } else if (1..=9).contains(&d_int) {
                h_active = true;
                if let Some(MillReplayEvent::ToolChange { h: ev_h, .. }) = events.last_mut() {
                    if ev_h.is_none() {
                        *ev_h = Some(d_int as usize);
                    }
                }
            } else {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: format!("Invalid Siemens cutting edge offset D{d_int} (expected D0 or D1..D9)."),
                    hint: Some("Activate cutting edge offset with D1 after T.. M6.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if !pl.has_axis_word() && pl.g_codes.is_empty() && pl.m_codes.is_empty() {
                continue;
            }
        }

        // Pre-staged tool selection
        if pl.t.is_some() && !pl.has_m(6) {
            if let Some(t) = pl.t.filter(|&v| v > 0) {
                staged_tool_t = Some(t as usize);
            }
        }

        // M06 tool change
        if pl.has_m(6) {
            if probe_active {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Tool change M06 issued while touch probe remained active (missing G65 P9833).".into(),
                    hint: Some("Switch off probe with G65 P9833 before M06 tool change.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if g68_active {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Tool change M06 issued while G68 coordinate rotation is still active (missing G69).".into(),
                    hint: Some("Cancel coordinate rotation with G69 before M06, then re-apply G68 X0. Y0. R#189 after M06.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if active_siemens_mcall.is_some() {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Tool change M6 issued while Siemens MCALL modal cycle is still active (missing bare MCALL).".into(),
                    hint: Some("Cancel MCALL CYCLE81/83/84 with bare MCALL before M6.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
                active_siemens_mcall = None;
            }
            if is_haas && haas_air_active {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_haas_air_active".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Tool change M06 issued while Haas M83 Auto Air Gun is still active (missing M84).".into(),
                    hint: Some("Emit M84 to shut off Haas Auto Air Gun before M06.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if g05_active {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: format!("Tool change M06 issued while {smoothing_lbl} high-speed smoothing is still active."),
                    hint: Some("Cancel high-speed smoothing (G05 P0, G05.1 Q0, G187, or CYCLE832()) before M06.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            let allow_initial_external_atc =
                is_external && active_tool_t.is_none() && !any_non_home_z;
            if !z_at_home && !allow_initial_external_atc {
                let retract_hint = if is_siemens {
                    "SUPA G00 Z0. D0"
                } else if is_okuma {
                    "G30 P1"
                } else if is_haas {
                    "G53 G00 Z0. or G91 G28 Z0."
                } else {
                    "G91 G28 Z0."
                };
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: format!("Tool change M06 issued without preceding safe Z home retract ({retract_hint})."),
                    hint: Some(format!("Retract spindle to machine home with {retract_hint} before M06.")),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            let t_num = pl
                .t
                .filter(|&v| v > 0)
                .map(|v| v as usize)
                .or(staged_tool_t.take())
                .unwrap_or(0);
            if t_num == 0 {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Tool change M06 is missing a valid T<pocket> number.".into(),
                    hint: None,
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            } else {
                active_tool_t = Some(t_num);
                h_active = false;
                okuma_g71_z = None;
                let mut inline_d_h: Option<usize> = None;
                if is_siemens {
                    if let Some(d_val) = pl.d {
                        let d_int = d_val.round() as i32;
                        if (1..=9).contains(&d_int) {
                            h_active = true;
                            inline_d_h = Some(d_int as usize);
                        }
                    }
                }
                active_tool_name = offset_table
                    .and_then(|tbl| tbl.t_tool_names.get(&t_num).cloned())
                    .or_else(|| resolve_tool_name_slot(t_num, &pl.comments, slot_map, all_tool_names));
                events.push(MillReplayEvent::ToolChange {
                    line: line_no,
                    t: t_num,
                    h: inline_d_h,
                });
                sim_moves.push(Move {
                    kind: "tool_change".into(),
                    tool_name: active_tool_name.clone(),
                    setup_title: expected_setup.map(|s| s.title.clone()).unwrap_or_default(),
                    step_index: cur_step_index,
                    step_title: cur_step_title.clone(),
                    op_kind: "tool_change".into(),
                    source_line: line_no,
                    ..Default::default()
                });
            }
            continue;
        }

        // M00 operator pause / clamp swap / reclamp
        if pl.has_m(0) {
            if active_siemens_mcall.is_some() {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Program pause M00 issued while Siemens MCALL modal cycle is still active (missing bare MCALL).".into(),
                    hint: Some("Cancel MCALL CYCLE81/83/84 with bare MCALL before M00.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if g05_active {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: format!("Program pause M00 issued while {smoothing_lbl} high-speed smoothing is still active."),
                    hint: Some("Cancel high-speed smoothing before M00.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if !z_at_home {
                let retract_hint = if is_siemens { "SUPA G00 Z0. D0" } else { "G91 G28 Z0." };
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: format!("Program pause M00 issued without preceding safe Z retract ({retract_hint})."),
                    hint: Some("Always retract Z to home before pausing for operator action.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            events.push(MillReplayEvent::Pause { line: line_no });
            let reason = pl.comments.first().cloned().unwrap_or_else(|| "M00".into());
            let matched_exp = expected_m00_moves.get(m00_cursor).copied();
            m00_cursor += 1;
            let (pause_op_kind, pause_meta, pause_step_idx, pause_step_title) =
                if let Some(exp_mv) = matched_exp {
                    let mut m = exp_mv.meta.clone();
                    if let Some(obj) = m.as_object_mut() {
                        if !obj.contains_key("reason") {
                            obj.insert("reason".into(), json!(reason));
                        }
                    } else {
                        m = json!({ "reason": reason });
                    }
                    let st_idx = if cur_step_title == "G-code Replay" {
                        exp_mv.step_index
                    } else {
                        cur_step_index
                    };
                    let st_title = if cur_step_title == "G-code Replay" && !exp_mv.step_title.is_empty() {
                        exp_mv.step_title.clone()
                    } else {
                        cur_step_title.clone()
                    };
                    (exp_mv.op_kind.clone(), m, st_idx, st_title)
                } else {
                    let reason_u = reason.to_ascii_uppercase();
                    let step_u = cur_step_title.to_ascii_uppercase();
                    let is_non_swap_pause = reason_u.contains("PRE-CUT SETUP")
                        || reason_u.contains("LOCATE")
                        || reason_u.contains("RECLAMP")
                        || reason_u.contains("SIDE-FACE")
                        || reason_u.contains("RE-ORIENT");
                    let is_clamp_swap = reason_u.contains("CLAMP SWAP")
                        || step_u.contains("CLAMP SWAP")
                        || (!is_non_swap_pause
                            && (setup_has_clamp_swap || reason_u.contains("CLAMP") || step_u.contains("CLAMP")));
                    (
                        if is_clamp_swap { "clamp_swap".into() } else { "pause".into() },
                        json!({ "reason": reason }),
                        cur_step_index,
                        cur_step_title.clone(),
                    )
                };
            sim_moves.push(Move {
                kind: "pause".into(),
                setup_title: expected_setup.map(|s| s.title.clone()).unwrap_or_default(),
                step_index: pause_step_idx,
                step_title: pause_step_title,
                op_kind: pause_op_kind,
                source_line: line_no,
                gcode_line: Some(line_no),
                meta: pause_meta,
                ..Default::default()
            });
            continue;
        }

        // Brother Speedio native synchronized rigid tapping (`G77` RH / `G78` LH)
        if pl.has_g(77) || pl.has_g(78) {
            in_canned_cycle = true;
            if g05_active {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: format!("Brother rigid tap cycle G77/G78 executed while {smoothing_lbl} high-speed smoothing is active."),
                    hint: Some("Cancel smoothing with M298 L0 / M299 and G05.1 Q0 before G77/G78.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if pl.f.is_some() {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Brother G77/G78 rigid tap must NOT carry an F feed word (Brother synchronizes natively from S + I/J and alarms on F).".into(),
                    hint: Some("Remove the F word from G77/G78 and specify pitch with I<mm> (G21) or J<TPI> (G20).".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            let tap_s = pl.s.unwrap_or(active_spindle_s);
            if tap_s <= 0.0 {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Brother G77/G78 rigid tap requires an active positive spindle speed S > 0.".into(),
                    hint: Some("Command S<rpm> > 0 before or on the G77/G78 rigid tap block.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            let pitch_opt = pl.i.filter(|&v| v > 0.0).or_else(|| pl.j.filter(|&v| v > 0.0));
            if pitch_opt.is_none() {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Brother G77/G78 rigid tap is missing a positive pitch word (I<mm> in metric or J<TPI> in inch).".into(),
                    hint: Some("Specify thread pitch with I<pitch_mm> on G77/G78.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if !abs_g90 || !metric_g21 || !plane_g17 {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Brother G77/G78 rigid tap executed without G21/G17/G90 safety modes active.".into(),
                    hint: None,
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if !h_active {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Brother G77/G78 rigid tap executed without active G43 H.. tool length offset.".into(),
                    hint: None,
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }

            let tx = pl.x.unwrap_or(cur_x);
            let ty = pl.y.unwrap_or(cur_y);
            let tz = pl.z.unwrap_or(cur_z);
            let r_plane = pl.r.unwrap_or(cur_z);
            z_at_home = false;

            events.push(MillReplayEvent::Tap {
                line: line_no,
                x: tx,
                y: ty,
                z: tz,
                r: r_plane,
            });
            sim_moves.push(Move {
                kind: "cycle_tap".into(),
                x: Some(tx),
                y: Some(ty),
                z: Some(tz),
                feed: Some((tap_s * pitch_opt.unwrap_or(1.0)).max(1.0)),
                tool_name: active_tool_name.clone(),
                setup_title: expected_setup.map(|s| s.title.clone()).unwrap_or_default(),
                step_index: cur_step_index,
                step_title: cur_step_title.clone(),
                op_kind: "tap".into(),
                source_line: line_no,
                meta: json!({ "r_plane_mm": r_plane }),
                ..Default::default()
            });
            cur_x = tx;
            cur_y = ty;
            cur_z = r_plane;
            continue;
        }

        // Okuma OSP-M native synchronized rigid tapping (`G71 Z..` + `G284`/`G274` ... `M53`/`M54`)
        if pl.has_g(284) || pl.has_g(274) {
            in_canned_cycle = true;
            if g05_active {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: format!("Okuma rigid tap G284/G274 executed while {smoothing_lbl} smoothing is active."),
                    hint: Some("Cancel Super-NURBS with G130 before G284/G274.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if okuma_g71_z.is_none() {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Okuma G284/G274 synchronized tapping requires a preceding G71 Z<return_level> block.".into(),
                    hint: Some("Emit G71 Z<return_height> immediately before G284/G274 on Okuma OSP-M.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if !abs_g90 || !plane_g17 {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Okuma G284/G274 rigid tap executed without G17/G90 safety modes active.".into(),
                    hint: None,
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if !h_active {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Okuma G284/G274 rigid tap executed without active G56 H.. tool length offset.".into(),
                    hint: Some("Activate tool length offset with G56 H<n> after T.. M06 on Okuma OSP-M.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if feed.unwrap_or(0.0) <= 0.0 {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Okuma G284/G274 rigid tap has missing or zero feedrate F value.".into(),
                    hint: None,
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }

            let tx = pl.x.unwrap_or(cur_x);
            let ty = pl.y.unwrap_or(cur_y);
            let tz = pl.z.unwrap_or(cur_z);
            let r_plane = pl.r.unwrap_or(cur_z);
            z_at_home = false;

            events.push(MillReplayEvent::Tap {
                line: line_no,
                x: tx,
                y: ty,
                z: tz,
                r: r_plane,
            });
            sim_moves.push(Move {
                kind: "cycle_tap".into(),
                x: Some(tx),
                y: Some(ty),
                z: Some(tz),
                feed,
                tool_name: active_tool_name.clone(),
                setup_title: expected_setup.map(|s| s.title.clone()).unwrap_or_default(),
                step_index: cur_step_index,
                step_title: cur_step_title.clone(),
                op_kind: "tap".into(),
                source_line: line_no,
                meta: json!({ "r_plane_mm": r_plane }),
                ..Default::default()
            });
            cur_x = tx;
            cur_y = ty;
            cur_z = if pl.has_m(53) {
                okuma_g71_z.unwrap_or(r_plane)
            } else {
                r_plane
            };
            continue;
        }

        // ISO Canned Drilling / Peck Cycles (G81, G82, G83, G73)
        if pl.has_g(81) || pl.has_g(82) || pl.has_g(83) || pl.has_g(73) {
            let cyc_g = if pl.has_g(83) {
                83
            } else if pl.has_g(73) {
                73
            } else if pl.has_g(82) {
                82
            } else {
                81
            };
            in_canned_cycle = true;
            if g05_active {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: format!("Drilling cycle G{cyc_g} executed while {smoothing_lbl} high-speed smoothing is active."),
                    hint: Some("Cancel high-speed smoothing before canned cycles.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if !abs_g90 || !metric_g21 || !plane_g17 {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: format!("Drilling cycle G{cyc_g} executed without G21/G17/G90 safety modes active."),
                    hint: None,
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if !h_active {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: format!("Drilling cycle G{cyc_g} executed without active G43 H.. tool length offset."),
                    hint: None,
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if !spindle_on {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: format!("Drilling cycle G{cyc_g} executed while spindle is stopped."),
                    hint: Some("Start spindle (S.. M03) before drilling cycles.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if feed.unwrap_or(0.0) <= 0.0 {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: format!("Drilling cycle G{cyc_g} has missing or zero feedrate F value."),
                    hint: None,
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            let peck_q = pl.q.unwrap_or(0.0);
            if matches!(cyc_g, 73 | 83) && peck_q <= 0.0 {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: format!("Peck drilling cycle G{cyc_g} requires a strictly positive Q peck increment."),
                    hint: Some(format!("Provide positive Q<peck_mm> in G{cyc_g}.")),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            let tx = if abs_g90 { pl.x.unwrap_or(cur_x) } else { cur_x + pl.x.unwrap_or(0.0) };
            let ty = if abs_g90 { pl.y.unwrap_or(cur_y) } else { cur_y + pl.y.unwrap_or(0.0) };
            let tz = if abs_g90 { pl.z.unwrap_or(cur_z) } else { cur_z + pl.z.unwrap_or(0.0) };
            let r_plane = pl.r.unwrap_or(cur_z);
            let initial_z = active_iso_drill_cycle
                .map(|(_, _, _, _, iz)| iz)
                .unwrap_or(cur_z);
            if is_okuma {
                okuma_m53_active = pl.has_m(53);
            }
            let return_z = if canned_return_g99 {
                r_plane
            } else if is_okuma && okuma_m53_active {
                okuma_g71_z.unwrap_or(initial_z)
            } else {
                initial_z
            };
            z_at_home = false;
            active_iso_drill_cycle = Some((cyc_g, tz, r_plane, peck_q.max(0.5), initial_z));
            // If X/Y moved on the canned cycle block, rapid horizontally at cur_z first before dropping to R-plane
            if (tx - cur_x).hypot(ty - cur_y) > 1e-4 {
                events.push(MillReplayEvent::Rapid { line: line_no, x: tx, y: ty, z: cur_z });
                sim_moves.push(Move {
                    kind: "rapid".into(),
                    x: Some(tx),
                    y: Some(ty),
                    z: Some(cur_z),
                    tool_name: active_tool_name.clone(),
                    setup_title: expected_setup.map(|s| s.title.clone()).unwrap_or_default(),
                    step_index: cur_step_index,
                    step_title: cur_step_title.clone(),
                    op_kind: "rapid".into(),
                    source_line: line_no,
                    ..Default::default()
                });
            }
            events.push(MillReplayEvent::Rapid { line: line_no, x: tx, y: ty, z: r_plane });
            sim_moves.push(Move {
                kind: "rapid".into(),
                x: Some(tx),
                y: Some(ty),
                z: Some(r_plane),
                tool_name: active_tool_name.clone(),
                setup_title: expected_setup.map(|s| s.title.clone()).unwrap_or_default(),
                step_index: cur_step_index,
                step_title: cur_step_title.clone(),
                op_kind: "rapid".into(),
                source_line: line_no,
                ..Default::default()
            });
            if matches!(cyc_g, 73 | 83) {
                let peck = peck_q.max(0.5);
                let mut z_cur = r_plane;
                while z_cur > tz + 1e-6 {
                    let z_next = (z_cur - peck).max(tz);
                    let retract_step_z = if cyc_g == 73 && z_next > tz + 1e-6 {
                        (z_next + 0.5).min(r_plane)
                    } else {
                        r_plane
                    };
                    events.push(MillReplayEvent::Linear { line: line_no, x: tx, y: ty, z: z_next });
                    events.push(MillReplayEvent::Rapid { line: line_no, x: tx, y: ty, z: retract_step_z });
                    sim_moves.push(Move {
                        kind: "linear".into(),
                        x: Some(tx),
                        y: Some(ty),
                        z: Some(z_next),
                        feed,
                        tool_name: active_tool_name.clone(),
                        setup_title: expected_setup.map(|s| s.title.clone()).unwrap_or_default(),
                        step_index: cur_step_index,
                        step_title: cur_step_title.clone(),
                        op_kind: "drill".into(),
                        source_line: line_no,
                        ..Default::default()
                    });
                    sim_moves.push(Move {
                        kind: "rapid".into(),
                        x: Some(tx),
                        y: Some(ty),
                        z: Some(retract_step_z),
                        tool_name: active_tool_name.clone(),
                        setup_title: expected_setup.map(|s| s.title.clone()).unwrap_or_default(),
                        step_index: cur_step_index,
                        step_title: cur_step_title.clone(),
                        op_kind: "rapid".into(),
                        source_line: line_no,
                        ..Default::default()
                    });
                    z_cur = z_next;
                }
            } else {
                events.push(MillReplayEvent::Linear { line: line_no, x: tx, y: ty, z: tz });
                events.push(MillReplayEvent::Rapid { line: line_no, x: tx, y: ty, z: r_plane });
                sim_moves.push(Move {
                    kind: "linear".into(),
                    x: Some(tx),
                    y: Some(ty),
                    z: Some(tz),
                    feed,
                    tool_name: active_tool_name.clone(),
                    setup_title: expected_setup.map(|s| s.title.clone()).unwrap_or_default(),
                    step_index: cur_step_index,
                    step_title: cur_step_title.clone(),
                    op_kind: "drill".into(),
                    source_line: line_no,
                    ..Default::default()
                });
                sim_moves.push(Move {
                    kind: "rapid".into(),
                    x: Some(tx),
                    y: Some(ty),
                    z: Some(r_plane),
                    tool_name: active_tool_name.clone(),
                    setup_title: expected_setup.map(|s| s.title.clone()).unwrap_or_default(),
                    step_index: cur_step_index,
                    step_title: cur_step_title.clone(),
                    op_kind: "rapid".into(),
                    source_line: line_no,
                    ..Default::default()
                });
            }
            if (return_z - r_plane).abs() > 1e-4 {
                sim_moves.push(Move {
                    kind: "rapid".into(),
                    x: Some(tx),
                    y: Some(ty),
                    z: Some(return_z),
                    tool_name: active_tool_name.clone(),
                    setup_title: expected_setup.map(|s| s.title.clone()).unwrap_or_default(),
                    step_index: cur_step_index,
                    step_title: cur_step_title.clone(),
                    op_kind: "rapid".into(),
                    source_line: line_no,
                    ..Default::default()
                });
            }
            cur_x = tx;
            cur_y = ty;
            cur_z = return_z;
            continue;
        }

        // Modal XY continuation inside active ISO G81/G82/G83/G73 cycle (supports G98/G99 switching per hole)
        if let Some((cyc_g, mut tz, mut r_plane, mut peck, initial_z)) = active_iso_drill_cycle {
            let only_retract_g = pl.g_codes.iter().all(|g| matches!(g, 98 | 99));
            if only_retract_g && pl.m_codes.is_empty() && (pl.x.is_some() || pl.y.is_some()) {
                if let Some(new_z) = pl.z {
                    tz = if abs_g90 { new_z } else { cur_z + new_z };
                }
                if let Some(new_r) = pl.r {
                    r_plane = new_r;
                }
                if let Some(new_q) = pl.q {
                    if new_q > 0.0 {
                        peck = new_q.max(0.5);
                    }
                }
                active_iso_drill_cycle = Some((cyc_g, tz, r_plane, peck, initial_z));
                let return_z = if canned_return_g99 {
                    r_plane
                } else if is_okuma && okuma_m53_active {
                    okuma_g71_z.unwrap_or(initial_z)
                } else {
                    initial_z
                };
                let tx = if abs_g90 { pl.x.unwrap_or(cur_x) } else { cur_x + pl.x.unwrap_or(0.0) };
                let ty = if abs_g90 { pl.y.unwrap_or(cur_y) } else { cur_y + pl.y.unwrap_or(0.0) };
                events.push(MillReplayEvent::Rapid { line: line_no, x: tx, y: ty, z: cur_z });
                sim_moves.push(Move {
                    kind: "rapid".into(),
                    x: Some(tx),
                    y: Some(ty),
                    z: Some(cur_z),
                    tool_name: active_tool_name.clone(),
                    setup_title: expected_setup.map(|s| s.title.clone()).unwrap_or_default(),
                    step_index: cur_step_index,
                    step_title: cur_step_title.clone(),
                    op_kind: "rapid".into(),
                    source_line: line_no,
                    ..Default::default()
                });
                events.push(MillReplayEvent::Rapid { line: line_no, x: tx, y: ty, z: r_plane });
                sim_moves.push(Move {
                    kind: "rapid".into(),
                    x: Some(tx),
                    y: Some(ty),
                    z: Some(r_plane),
                    tool_name: active_tool_name.clone(),
                    setup_title: expected_setup.map(|s| s.title.clone()).unwrap_or_default(),
                    step_index: cur_step_index,
                    step_title: cur_step_title.clone(),
                    op_kind: "rapid".into(),
                    source_line: line_no,
                    ..Default::default()
                });
                if matches!(cyc_g, 73 | 83) {
                    let mut z_cur = r_plane;
                    while z_cur > tz + 1e-6 {
                        let z_next = (z_cur - peck).max(tz);
                        let retract_step_z = if cyc_g == 73 && z_next > tz + 1e-6 {
                            (z_next + 0.5).min(r_plane)
                        } else {
                            r_plane
                        };
                        events.push(MillReplayEvent::Linear { line: line_no, x: tx, y: ty, z: z_next });
                        events.push(MillReplayEvent::Rapid { line: line_no, x: tx, y: ty, z: retract_step_z });
                        sim_moves.push(Move {
                            kind: "linear".into(),
                            x: Some(tx),
                            y: Some(ty),
                            z: Some(z_next),
                            feed,
                            tool_name: active_tool_name.clone(),
                            setup_title: expected_setup.map(|s| s.title.clone()).unwrap_or_default(),
                            step_index: cur_step_index,
                            step_title: cur_step_title.clone(),
                            op_kind: "drill".into(),
                            source_line: line_no,
                            ..Default::default()
                        });
                        sim_moves.push(Move {
                            kind: "rapid".into(),
                            x: Some(tx),
                            y: Some(ty),
                            z: Some(retract_step_z),
                            tool_name: active_tool_name.clone(),
                            setup_title: expected_setup.map(|s| s.title.clone()).unwrap_or_default(),
                            step_index: cur_step_index,
                            step_title: cur_step_title.clone(),
                            op_kind: "rapid".into(),
                            source_line: line_no,
                            ..Default::default()
                        });
                        z_cur = z_next;
                    }
                } else {
                    events.push(MillReplayEvent::Linear { line: line_no, x: tx, y: ty, z: tz });
                    events.push(MillReplayEvent::Rapid { line: line_no, x: tx, y: ty, z: r_plane });
                    sim_moves.push(Move {
                        kind: "linear".into(),
                        x: Some(tx),
                        y: Some(ty),
                        z: Some(tz),
                        feed,
                        tool_name: active_tool_name.clone(),
                        setup_title: expected_setup.map(|s| s.title.clone()).unwrap_or_default(),
                        step_index: cur_step_index,
                        step_title: cur_step_title.clone(),
                        op_kind: "drill".into(),
                        source_line: line_no,
                        ..Default::default()
                    });
                    sim_moves.push(Move {
                        kind: "rapid".into(),
                        x: Some(tx),
                        y: Some(ty),
                        z: Some(r_plane),
                        tool_name: active_tool_name.clone(),
                        setup_title: expected_setup.map(|s| s.title.clone()).unwrap_or_default(),
                        step_index: cur_step_index,
                        step_title: cur_step_title.clone(),
                        op_kind: "rapid".into(),
                        source_line: line_no,
                        ..Default::default()
                    });
                }
                if (return_z - r_plane).abs() > 1e-4 {
                    sim_moves.push(Move {
                        kind: "rapid".into(),
                        x: Some(tx),
                        y: Some(ty),
                        z: Some(return_z),
                        tool_name: active_tool_name.clone(),
                        setup_title: expected_setup.map(|s| s.title.clone()).unwrap_or_default(),
                        step_index: cur_step_index,
                        step_title: cur_step_title.clone(),
                        op_kind: "rapid".into(),
                        source_line: line_no,
                        ..Default::default()
                    });
                }
                cur_x = tx;
                cur_y = ty;
                cur_z = return_z;
                continue;
            }
        }

        // Rigid tapping cycle (G84)
        if pl.has_g(84) {
            in_canned_cycle = true;
            if g05_active {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: format!("Rigid tap cycle G84 executed while {smoothing_lbl} high-speed smoothing is active."),
                    hint: Some("Cancel high-speed smoothing before canned cycles.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if !abs_g90 || !metric_g21 || !plane_g17 {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Rigid tap cycle G84 executed without G21/G17/G90 safety modes active.".into(),
                    hint: None,
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if !h_active {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Rigid tap cycle G84 executed without active G43 H.. tool length offset.".into(),
                    hint: None,
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if is_haas && !spindle_on {
                let reason = match tsc_stopped_spindle {
                    Some(m) => format!("Haas M{m} stopped the spindle; restart spindle with S.. M03/M04 before G84."),
                    None => "Start spindle (S.. M03) before rigid tap G84.".into(),
                };
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: format!("Rigid tap cycle G84 executed while spindle is stopped. {reason}"),
                    hint: Some("Emit S<rpm> M03 after M88/M89 before cutting or tapping on Haas NGC.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if tap_style == RigidTapStyle::FanucM29 && !m29_pending {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Rigid tap G84 is missing preceding standalone M29 S.. spindle synchronization.".into(),
                    hint: Some("Emit standalone M29 S<rpm> immediately before G84 on Fanuc, Mazak EIA, and Syntec 21MA controllers.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if tap_style == RigidTapStyle::MitsubishiCommaR1 && pl.has_comma_word('R').is_none() {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Mitsubishi M80 rigid tap G84 is missing ',R1' rigid sync word.".into(),
                    hint: Some("Include ,R1 on G84 blocks for Mitsubishi M80 rigid tapping.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if feed.unwrap_or(0.0) <= 0.0 {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: "Rigid tap G84 has missing or zero feed/pitch F value.".into(),
                    hint: None,
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            m29_pending = false;

            let tx = pl.x.unwrap_or(cur_x);
            let ty = pl.y.unwrap_or(cur_y);
            let tz = pl.z.unwrap_or(cur_z);
            let r_plane = pl.r.unwrap_or(cur_z);
            let initial_z = cur_z;
            let return_z = if canned_return_g99 { r_plane } else { initial_z };
            z_at_home = false;

            if (tx - cur_x).hypot(ty - cur_y) > 1e-4 {
                sim_moves.push(Move {
                    kind: "rapid".into(),
                    x: Some(tx),
                    y: Some(ty),
                    z: Some(cur_z),
                    tool_name: active_tool_name.clone(),
                    setup_title: expected_setup.map(|s| s.title.clone()).unwrap_or_default(),
                    step_index: cur_step_index,
                    step_title: cur_step_title.clone(),
                    op_kind: "rapid".into(),
                    source_line: line_no,
                    ..Default::default()
                });
            }
            events.push(MillReplayEvent::Tap {
                line: line_no,
                x: tx,
                y: ty,
                z: tz,
                r: r_plane,
            });
            sim_moves.push(Move {
                kind: "cycle_tap".into(),
                x: Some(tx),
                y: Some(ty),
                z: Some(tz),
                feed,
                tool_name: active_tool_name.clone(),
                setup_title: expected_setup.map(|s| s.title.clone()).unwrap_or_default(),
                step_index: cur_step_index,
                step_title: cur_step_title.clone(),
                op_kind: "tap".into(),
                source_line: line_no,
                meta: json!({
                    "r_plane_mm": r_plane,
                    "retract_z_mm": initial_z,
                    "return_plane": if canned_return_g99 { "G99" } else { "G98" }
                }),
                ..Default::default()
            });
            if (return_z - r_plane).abs() > 1e-4 {
                sim_moves.push(Move {
                    kind: "rapid".into(),
                    x: Some(tx),
                    y: Some(ty),
                    z: Some(return_z),
                    tool_name: active_tool_name.clone(),
                    setup_title: expected_setup.map(|s| s.title.clone()).unwrap_or_default(),
                    step_index: cur_step_index,
                    step_title: cur_step_title.clone(),
                    op_kind: "rapid".into(),
                    source_line: line_no,
                    ..Default::default()
                });
            }
            cur_x = tx;
            cur_y = ty;
            cur_z = return_z;
            continue;
        }

        // Standard motion blocks: G00, G01, G02, G03 (and Siemens MCALL hole execution blocks)
        // Bare modal-setting headers like `G00 G17 G21 G40 G49 G80 G90 G94` have no axis words and do not emit motion.
        let is_motion_g = pl.g_codes.iter().any(|g| matches!(g, 0 | 1 | 2 | 3));
        let has_motion_target = pl.has_axis_word()
            || (pl.g_codes.iter().any(|g| matches!(g, 2 | 3))
                && (pl.i.is_some() || pl.j.is_some() || pl.r.is_some() || pl.cr.is_some()));
        if has_motion_target && (is_motion_g || matches!(motion_mode, Some(0 | 1 | 2 | 3))) {
            let mode = pl
                .g_codes
                .iter()
                .rev()
                .find(|g| matches!(g, 0 | 1 | 2 | 3))
                .copied()
                .or(motion_mode)
                .unwrap_or(0);

            if let Some(ref cyc) = active_siemens_mcall {
                let is_hole_xy_pos = mode == 0 && (pl.x.is_some() || pl.y.is_some()) && pl.z.is_none();
                if is_hole_xy_pos {
                    let next_x = if abs_g90 { pl.x.unwrap_or(cur_x) } else { cur_x + pl.x.unwrap_or(0.0) };
                    let next_y = if abs_g90 { pl.y.unwrap_or(cur_y) } else { cur_y + pl.y.unwrap_or(0.0) };
                    events.push(MillReplayEvent::Rapid {
                        line: line_no,
                        x: next_x,
                        y: next_y,
                        z: cur_z,
                    });
                    sim_moves.push(Move {
                        kind: "rapid".into(),
                        x: Some(next_x),
                        y: Some(next_y),
                        z: Some(cur_z),
                        tool_name: active_tool_name.clone(),
                        setup_title: expected_setup.map(|s| s.title.clone()).unwrap_or_default(),
                        step_index: cur_step_index,
                        step_title: cur_step_title.clone(),
                        op_kind: "rapid".into(),
                        source_line: line_no,
                        ..Default::default()
                    });

                    match *cyc {
                        SiemensMcallCycle::Cycle81 { rtp, rfp, sdis, dp } => {
                            if feed.unwrap_or(0.0) <= 0.0 {
                                issues.push(GcodeVerifyIssue {
                                    code: "CNC-GC02".into(),
                                    severity: Severity::Error,
                                    rule: "gcode_unsafe_modal_state".into(),
                                    program_key: program_key.into(),
                                    gcode_line: line_no,
                                    message: "Siemens CYCLE81 hole executed with missing or zero feedrate F.".into(),
                                    hint: Some("Command positive F<feed> before MCALL CYCLE81.".into()),
                                    setup_index: Some(setup_idx),
                                    source_line: None,
                                });
                            }
                            let r_plane = rfp + sdis;
                            events.push(MillReplayEvent::Rapid { line: line_no, x: next_x, y: next_y, z: r_plane });
                            events.push(MillReplayEvent::Linear { line: line_no, x: next_x, y: next_y, z: dp });
                            events.push(MillReplayEvent::Rapid { line: line_no, x: next_x, y: next_y, z: rtp });

                            sim_moves.push(Move {
                                kind: "rapid".into(),
                                x: Some(next_x),
                                y: Some(next_y),
                                z: Some(r_plane),
                                tool_name: active_tool_name.clone(),
                                setup_title: expected_setup.map(|s| s.title.clone()).unwrap_or_default(),
                                step_index: cur_step_index,
                                step_title: cur_step_title.clone(),
                                op_kind: "rapid".into(),
                                source_line: line_no,
                                ..Default::default()
                            });
                            sim_moves.push(Move {
                                kind: "linear".into(),
                                x: Some(next_x),
                                y: Some(next_y),
                                z: Some(dp),
                                feed,
                                tool_name: active_tool_name.clone(),
                                setup_title: expected_setup.map(|s| s.title.clone()).unwrap_or_default(),
                                step_index: cur_step_index,
                                step_title: cur_step_title.clone(),
                                op_kind: "drill".into(),
                                source_line: line_no,
                                ..Default::default()
                            });
                            sim_moves.push(Move {
                                kind: "rapid".into(),
                                x: Some(next_x),
                                y: Some(next_y),
                                z: Some(rtp),
                                tool_name: active_tool_name.clone(),
                                setup_title: expected_setup.map(|s| s.title.clone()).unwrap_or_default(),
                                step_index: cur_step_index,
                                step_title: cur_step_title.clone(),
                                op_kind: "rapid".into(),
                                source_line: line_no,
                                ..Default::default()
                            });
                            cur_z = rtp;
                        }
                        SiemensMcallCycle::Cycle83 { rtp, rfp, sdis, dp, peck, chip_break } => {
                            if feed.unwrap_or(0.0) <= 0.0 {
                                issues.push(GcodeVerifyIssue {
                                    code: "CNC-GC02".into(),
                                    severity: Severity::Error,
                                    rule: "gcode_unsafe_modal_state".into(),
                                    program_key: program_key.into(),
                                    gcode_line: line_no,
                                    message: "Siemens CYCLE83 peck hole executed with missing or zero feedrate F.".into(),
                                    hint: Some("Command positive F<feed> before MCALL CYCLE83.".into()),
                                    setup_index: Some(setup_idx),
                                    source_line: None,
                                });
                            }
                            let r_plane = rfp + sdis;
                            events.push(MillReplayEvent::Rapid { line: line_no, x: next_x, y: next_y, z: r_plane });
                            sim_moves.push(Move {
                                kind: "rapid".into(),
                                x: Some(next_x),
                                y: Some(next_y),
                                z: Some(r_plane),
                                tool_name: active_tool_name.clone(),
                                setup_title: expected_setup.map(|s| s.title.clone()).unwrap_or_default(),
                                step_index: cur_step_index,
                                step_title: cur_step_title.clone(),
                                op_kind: "rapid".into(),
                                source_line: line_no,
                                ..Default::default()
                            });
                            let mut z_cur = r_plane;
                            while z_cur > dp + 1e-6 {
                                let z_next = (z_cur - peck).max(dp);
                                let retract_step_z = if chip_break && z_next > dp + 1e-6 {
                                    (z_next + 0.5).min(r_plane)
                                } else {
                                    r_plane
                                };
                                events.push(MillReplayEvent::Linear { line: line_no, x: next_x, y: next_y, z: z_next });
                                events.push(MillReplayEvent::Rapid { line: line_no, x: next_x, y: next_y, z: retract_step_z });
                                sim_moves.push(Move {
                                    kind: "linear".into(),
                                    x: Some(next_x),
                                    y: Some(next_y),
                                    z: Some(z_next),
                                    feed,
                                    tool_name: active_tool_name.clone(),
                                    setup_title: expected_setup.map(|s| s.title.clone()).unwrap_or_default(),
                                    step_index: cur_step_index,
                                    step_title: cur_step_title.clone(),
                                    op_kind: "drill".into(),
                                    source_line: line_no,
                                    ..Default::default()
                                });
                                sim_moves.push(Move {
                                    kind: "rapid".into(),
                                    x: Some(next_x),
                                    y: Some(next_y),
                                    z: Some(retract_step_z),
                                    tool_name: active_tool_name.clone(),
                                    setup_title: expected_setup.map(|s| s.title.clone()).unwrap_or_default(),
                                    step_index: cur_step_index,
                                    step_title: cur_step_title.clone(),
                                    op_kind: "rapid".into(),
                                    source_line: line_no,
                                    ..Default::default()
                                });
                                z_cur = z_next;
                            }
                            cur_z = rtp;
                        }
                        SiemensMcallCycle::Cycle84 { rtp, rfp, sdis, dp, pitch, sst } => {
                            let r_plane = rfp + sdis;
                            events.push(MillReplayEvent::Rapid { line: line_no, x: next_x, y: next_y, z: r_plane });
                            events.push(MillReplayEvent::Tap {
                                line: line_no,
                                x: next_x,
                                y: next_y,
                                z: dp,
                                r: r_plane,
                            });
                            sim_moves.push(Move {
                                kind: "rapid".into(),
                                x: Some(next_x),
                                y: Some(next_y),
                                z: Some(r_plane),
                                tool_name: active_tool_name.clone(),
                                setup_title: expected_setup.map(|s| s.title.clone()).unwrap_or_default(),
                                step_index: cur_step_index,
                                step_title: cur_step_title.clone(),
                                op_kind: "rapid".into(),
                                source_line: line_no,
                                ..Default::default()
                            });
                            sim_moves.push(Move {
                                kind: "cycle_tap".into(),
                                x: Some(next_x),
                                y: Some(next_y),
                                z: Some(dp),
                                feed: Some((sst * pitch.abs()).max(1.0)),
                                tool_name: active_tool_name.clone(),
                                setup_title: expected_setup.map(|s| s.title.clone()).unwrap_or_default(),
                                step_index: cur_step_index,
                                step_title: cur_step_title.clone(),
                                op_kind: "tap".into(),
                                source_line: line_no,
                                meta: json!({ "r_plane_mm": r_plane }),
                                ..Default::default()
                            });
                            cur_z = rtp;
                        }
                    }

                    cur_x = next_x;
                    cur_y = next_y;
                    z_at_home = false;
                    continue;
                } else {
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_unsafe_modal_state".into(),
                        program_key: program_key.into(),
                        gcode_line: line_no,
                        message: format!("Non-hole motion G{mode:02} issued while Siemens MCALL modal cycle is still active (missing bare MCALL cancel)."),
                        hint: Some("Cancel MCALL CYCLE81/83/84 with bare MCALL before issuing non-hole motion.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
            }

            if in_canned_cycle {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: format!("Motion G{mode:02} issued while canned cycle G84 is still active (missing G80)."),
                    hint: Some("Cancel canned cycles with G80 before issuing G00/G01/G02/G03.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }

            if !abs_g90 {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: format!("Motion G{mode:02} executed in incremental G91 mode (missing G90 after G28)."),
                    hint: Some("Restore G90 absolute positioning immediately after G91 G28 Z0.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }

            let next_x = if abs_g90 { pl.x.unwrap_or(cur_x) } else { cur_x + pl.x.unwrap_or(0.0) };
            let next_y = if abs_g90 { pl.y.unwrap_or(cur_y) } else { cur_y + pl.y.unwrap_or(0.0) };
            let next_z = if abs_g90 { pl.z.unwrap_or(cur_z) } else { cur_z + pl.z.unwrap_or(0.0) };

            if pl.z.is_some() {
                z_at_home = false;
                any_non_home_z = true;
            }

            if mode == 0 && probe_active && pl.z.is_some() && next_z < cur_z - 1e-4 {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "probe_unprotected_rapid_plunge".into(),
                    program_key: program_key.into(),
                    gcode_line: line_no,
                    message: format!(
                        "Unprotected G00 rapid Z plunge ({cur_z:.3} -> {next_z:.3}mm) while touch probe is active!"
                    ),
                    hint: Some("Use G65 P9810 protected positioning or switch probe off (G65 P9833) first.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }

            if mode != 0 {
                if probe_active {
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_unsafe_modal_state".into(),
                        program_key: program_key.into(),
                        gcode_line: line_no,
                        message: format!("Cutting move G{mode:02} issued while touch probe is active!"),
                        hint: None,
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if !metric_g21 || !plane_g17 {
                    let hdr_codes = if is_siemens { "G71/G17" } else { "G21/G17" };
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_unsafe_modal_state".into(),
                        program_key: program_key.into(),
                        gcode_line: line_no,
                        message: format!("Cutting move G{mode:02} executed before {hdr_codes} safety header."),
                        hint: None,
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if active_tool_t.is_none() || !h_active {
                    let (off_lbl, off_hint) = if is_siemens {
                        ("D1..D9 cutting edge offset", "Activate cutting edge offset (D1) after T.. M6 before cutting on Siemens SINUMERIK.")
                    } else if is_okuma {
                        ("G56 H.. tool length offset", "Activate Z tool length compensation (G56 H..) after tool change before cutting on Okuma OSP-M.")
                    } else {
                        ("G43 tool length offset", "Activate tool length compensation (G43 H..) after tool change before cutting.")
                    };
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_unsafe_modal_state".into(),
                        program_key: program_key.into(),
                        gcode_line: line_no,
                        message: format!("Cutting move G{mode:02} executed without active {off_lbl}."),
                        hint: Some(off_hint.into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if !spindle_on {
                    let msg = if let Some(m_code) = tsc_stopped_spindle {
                        format!(
                            "Cutting move G{mode:02} executed while spindle is stopped after Haas M{m_code} (TSC interlock stops spindle; re-issue S.. M03/M04)."
                        )
                    } else {
                        format!("Cutting move G{mode:02} executed while spindle is stopped.")
                    };
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_unsafe_modal_state".into(),
                        program_key: program_key.into(),
                        gcode_line: line_no,
                        message: msg,
                        hint: Some("Start spindle (S.. M03) before any feed/arc cut.".into()),
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
                if feed.unwrap_or(0.0) <= 0.0 {
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC02".into(),
                        severity: Severity::Error,
                        rule: "gcode_unsafe_modal_state".into(),
                        program_key: program_key.into(),
                        gcode_line: line_no,
                        message: format!("Cutting move G{mode:02} has missing or zero feedrate F."),
                        hint: None,
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
            }

            if mode == 2 || mode == 3 {
                validate_mill_arc(
                    line_no,
                    program_key,
                    setup_idx,
                    cur_x,
                    cur_y,
                    next_x,
                    next_y,
                    pl.i,
                    pl.j,
                    pl.r.or(pl.cr),
                    &mut issues,
                );
            }

            match mode {
                0 => events.push(MillReplayEvent::Rapid { line: line_no, x: next_x, y: next_y, z: next_z }),
                1 => events.push(MillReplayEvent::Linear { line: line_no, x: next_x, y: next_y, z: next_z }),
                2 | 3 => events.push(MillReplayEvent::Arc {
                    line: line_no,
                    cw: mode == 2,
                    x: next_x,
                    y: next_y,
                    z: next_z,
                }),
                _ => {}
            }

            let tool_type = active_tool_name
                .as_deref()
                .and_then(|n| prog.tools.get(n))
                .and_then(|tf| tf.get("type"))
                .and_then(EvalVal::as_str)
                .unwrap_or("");
            let tool_r = active_tool_name
                .as_deref()
                .and_then(|n| prog.tools.get(n))
                .and_then(|tf| q_val(tf.get("dia"), &[Dimension::Length, Dimension::Diameter]))
                .unwrap_or(10.0)
                / 2.0;

            let near_stock_edge = stock_half_xy.is_some_and(|(hx, hy)| {
                (next_x - datum_shift_x).abs() >= (hx - tool_r - 2.0)
                    || (next_y - datum_shift_y).abs() >= (hy - tool_r - 2.0)
            });

            let op_kind = if mode == 0 {
                "rapid"
            } else if matches!(tool_type, "flat_end_mill" | "ball_end_mill") {
                if near_stock_edge || cur_step_title.to_ascii_uppercase().contains("OUTER") {
                    "profile_outside"
                } else {
                    "pocket"
                }
            } else if matches!(tool_type, "twist_drill" | "spot_drill") {
                "drill"
            } else if tool_type == "thread_mill" {
                "thread_mill"
            } else if tool_type == "face_mill" {
                "face_mill"
            } else if tool_type == "chamfer_mill" {
                "edge_break"
            } else {
                "cut"
            };

            let sim_kind = match mode {
                0 => "rapid",
                1 => "linear",
                2 => if flip_arcs { "arc_ccw" } else { "arc_cw" },
                3 => if flip_arcs { "arc_cw" } else { "arc_ccw" },
                _ => "linear",
            };

            // Skip simulating probe-stylus retract rapids as cutter rapids
            let is_probe_tool = tool_type == "touch_probe" || tool_type == "probe";
            let non_jaw_side_move = op_kind == "profile_outside"
                && expected_setup.is_some_and(|s| {
                    s.moves.iter().any(|m| {
                        m.step_index == cur_step_index
                            && m.meta["non_jaw_sides"].as_bool().unwrap_or(false)
                            && m.x.is_some_and(|mx| (mx - next_x).abs() <= tool_r + 6.0)
                    })
                });
            if !is_probe_tool {
                let raw_move = Move {
                    kind: sim_kind.into(),
                    x: Some(next_x),
                    y: Some(next_y),
                    z: Some(next_z),
                    i: pl.i,
                    j: pl.j,
                    r: pl.r.or(pl.cr),
                    feed,
                    tool_name: active_tool_name.clone(),
                    setup_title: expected_setup.map(|s| s.title.clone()).unwrap_or_default(),
                    step_index: cur_step_index,
                    step_title: cur_step_title.clone(),
                    op_kind: op_kind.into(),
                    source_line: line_no,
                    meta: if non_jaw_side_move {
                        json!({ "non_jaw_sides": true })
                    } else {
                        serde_json::Value::Null
                    },
                    ..Default::default()
                };

                // Track G41/G42/G40 + D cutter-radius compensation for closed-loop cutter-center simulation
                let line_crc_cmd: Option<i8> = if pl.has_g(41) {
                    Some(1)
                } else if pl.has_g(42) {
                    Some(-1)
                } else if pl.has_g(40) {
                    Some(0)
                } else {
                    None
                };
                if !is_siemens {
                    if let Some(d_raw) = pl.d {
                        crc_d_reg = Some(d_raw.round().max(0.0) as usize);
                    }
                }

                let resolve_crc_radius = |d_reg: Option<usize>| -> f64 {
                    if d_reg == Some(0) {
                        return 0.0;
                    }
                    // 1. Explicit external ControllerOffsetTable FIRST (decoupled from REF comments)
                    if let Some(tbl) = offset_table {
                        if let Some(d_num) = d_reg {
                            if let Some(&r_ext) = tbl.d_radii_mm.get(&d_num) {
                                return r_ext.max(0.0);
                            }
                        }
                        if let Some(tn) = active_tool_name.as_deref() {
                            if let Some(r_ext) = tbl
                                .t_tool_names
                                .iter()
                                .find(|(_, n)| n.eq_ignore_ascii_case(tn))
                                .and_then(|(t_num, _)| tbl.d_radii_mm.get(t_num).copied())
                            {
                                return r_ext.max(0.0);
                            }
                        }
                        return tool_r.max(0.0);
                    }
                    // 2. Fallback to ClearNC REF header annotation when no external table is provided
                    if let Some(d_num) = d_reg {
                        if let Some(&r_ref) = ref_d_offsets.get(&d_num) {
                            return r_ref;
                        }
                    }
                    if let Some(tn) = active_tool_name.as_deref() {
                        if let Some(&r_ref) = ref_tool_crc_offsets.get(&tn.to_ascii_uppercase()) {
                            return r_ref;
                        }
                        // 2. Program tool/op declared comp_mode: wear => controller D register is 0.000 nominal
                        let tool_is_wear = prog
                            .tools
                            .get(tn)
                            .and_then(|tf| tf.get("comp_mode"))
                            .and_then(EvalVal::as_str)
                            .is_some_and(|m| m.eq_ignore_ascii_case("wear"));
                        let step_op_is_wear = exp_setup
                            .and_then(|es| es.steps.iter().find(|s| s.index == cur_step_index))
                            .is_some_and(|st| {
                                st.ops.iter().any(|op| {
                                    op.fields
                                        .get("comp_mode")
                                        .and_then(EvalVal::as_str)
                                        .is_some_and(|m| m.eq_ignore_ascii_case("wear"))
                                })
                            });
                        let step_op_is_ctrl = exp_setup
                            .and_then(|es| es.steps.iter().find(|s| s.index == cur_step_index))
                            .is_some_and(|st| {
                                st.ops.iter().any(|op| {
                                    op.fields
                                        .get("comp_mode")
                                        .and_then(EvalVal::as_str)
                                        .is_some_and(|m| m.eq_ignore_ascii_case("controller"))
                                })
                            });
                        if (tool_is_wear || step_op_is_wear) && !step_op_is_ctrl {
                            return 0.0;
                        }
                    }
                    if d_reg == Some(0) {
                        return 0.0;
                    }
                    // 3. Look up tool diameter by matching D register in slot_map, else active tool radius
                    if let Some(d_num) = d_reg {
                        let d_tool = slot_map
                            .iter()
                            .find(|(_, sl)| sl.d_offset() == d_num)
                            .map(|(k, _)| k.as_str());
                        if let Some(d_tn) = d_tool {
                            if let Some(dia) = prog
                                .tools
                                .get(d_tn)
                                .and_then(|tf| q_val(tf.get("dia"), &[Dimension::Length, Dimension::Diameter]))
                            {
                                return (dia * 0.5).max(0.0);
                            }
                        }
                    }
                    tool_r.max(0.0)
                };

                let crc_block = CrcReplayBlock {
                    from: [cur_x, cur_y, cur_z],
                    to: [next_x, next_y, next_z],
                    mode,
                    i: pl.i,
                    j: pl.j,
                    r: pl.r.or(pl.cr),
                    flip_arcs,
                    template: raw_move.clone(),
                };

                match line_crc_cmd {
                    Some(new_side) if new_side != 0 => {
                        if let (Some(tbl), Some(d_num)) = (offset_table, crc_d_reg) {
                            if d_num > 0 && !tbl.d_radii_mm.is_empty() && !tbl.d_radii_mm.contains_key(&d_num) {
                                issues.push(GcodeVerifyIssue {
                                    code: "CNC-GC02".into(),
                                    severity: Severity::Error,
                                    rule: "gcode_missing_tool_offset".into(),
                                    program_key: program_key.into(),
                                    gcode_line: line_no,
                                    message: format!("G41/G42 D{d_num:02} diameter offset is not defined in controller offset table."),
                                    hint: Some("Add a matching D offset entry in the external tool table.".into()),
                                    setup_index: Some(setup_idx),
                                    source_line: None,
                                });
                            }
                        }
                        if crc_side != 0 && crc_side != new_side {
                            flush_crc_span(&mut crc_span, &mut sim_moves);
                        }
                        crc_side = new_side;
                        let offset_r = resolve_crc_radius(crc_d_reg);
                        if offset_r > 1e-4 {
                            used_nonzero_crc = true;
                            if let Some(ref mut sp) = crc_span {
                                sp.blocks.push(crc_block);
                            } else {
                                crc_span = Some(CrcReplaySpan {
                                    side: new_side,
                                    offset_r,
                                    entry_pos: [cur_x, cur_y, cur_z],
                                    has_lead_out: false,
                                    blocks: vec![crc_block],
                                });
                            }
                        } else {
                            flush_crc_span(&mut crc_span, &mut sim_moves);
                            sim_moves.push(raw_move);
                        }
                    }
                    Some(0) => {
                        if let Some(ref mut sp) = crc_span {
                            sp.has_lead_out = true;
                            sp.blocks.push(crc_block);
                            flush_crc_span(&mut crc_span, &mut sim_moves);
                        } else {
                            sim_moves.push(raw_move);
                        }
                        crc_side = 0;
                    }
                    _ => {
                        if let Some(ref mut sp) = crc_span {
                            sp.blocks.push(crc_block);
                        } else {
                            sim_moves.push(raw_move);
                        }
                    }
                }
            }

            cur_x = next_x;
            cur_y = next_y;
            cur_z = next_z;
        }
    }

    flush_crc_span(&mut crc_span, &mut sim_moves);

    if !is_external {
        if is_siemens {
            if !saw_siemens_header && !saw_o {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC01".into(),
                    severity: Severity::Error,
                    rule: "gcode_syntax_error".into(),
                    program_key: program_key.into(),
                    gcode_line: 1,
                    message: "Siemens SINUMERIK program is missing a '%_N_..._MPF' or ';' header.".into(),
                    hint: None,
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
        } else if is_okuma {
            if !saw_okuma_header && !saw_o {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC01".into(),
                    severity: Severity::Error,
                    rule: "gcode_syntax_error".into(),
                    program_key: program_key.into(),
                    gcode_line: 1,
                    message: "Okuma OSP program is missing a '$<NAME>.MIN%' or O<number> header.".into(),
                    hint: None,
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
        } else if !saw_o {
            issues.push(GcodeVerifyIssue {
                code: "CNC-GC01".into(),
                severity: Severity::Error,
                rule: "gcode_syntax_error".into(),
                program_key: program_key.into(),
                gcode_line: 1,
                message: "G-code program is missing an O<number> program header.".into(),
                hint: None,
                setup_index: Some(setup_idx),
                source_line: None,
            });
        }
    }
    if !saw_m30 {
        let end_code = if is_okuma { "M02" } else { "M30" };
        if is_external {
            if probe_active {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: total_source_lines.max(1),
                    message: "Program ended while touch probe remained active (missing G65 P9833).".into(),
                    hint: Some("Switch off probe with G65 P9833 before program end.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            if g68_active {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC02".into(),
                    severity: Severity::Error,
                    rule: "gcode_unsafe_modal_state".into(),
                    program_key: program_key.into(),
                    gcode_line: total_source_lines.max(1),
                    message: "Active G68 coordinate rotation was not cancelled with G69 before program end.".into(),
                    hint: Some("Cancel G68 rotation with G69 before program end.".into()),
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
        } else {
            issues.push(GcodeVerifyIssue {
                code: "CNC-GC01".into(),
                severity: Severity::Error,
                rule: "gcode_syntax_error".into(),
                program_key: program_key.into(),
                gcode_line: total_source_lines.max(1),
                message: format!("G-code program is missing an {end_code} program-end block."),
                hint: None,
                setup_index: Some(setup_idx),
                source_line: None,
            });
        }
    }

    super::append_controller_compliance_issues(
        &nc_text,
        dialect,
        program_key,
        Some(setup_idx),
        &mut issues,
    );

    let modal_errors = issues.iter().filter(|i| i.severity == Severity::Error).count();

    let mut max_dev = 0.0f64;
    let eq_start = issues.len();
    if let Some(exp) = expected_setup {
        let exp_wo = opts
            .work_offsets
            .get(&exp.index)
            .map(String::as_str)
            .unwrap_or(exp.work_offset.as_str());
        if initial_work_offset.as_deref() != Some(exp_wo) {
            issues.push(GcodeVerifyIssue {
                code: "CNC-GC04".into(),
                severity: Severity::Error,
                rule: "gcode_motion_mismatch".into(),
                program_key: program_key.into(),
                gcode_line: 1,
                message: format!(
                    "Work offset mismatch: G-code selected {:?}, expected '{}'.",
                    initial_work_offset, exp_wo
                ),
                hint: Some("Verify setup work_offset and post-processor work offset overrides.".into()),
                setup_index: Some(setup_idx),
                source_line: None,
            });
        }

        let exp_g52 = opts.g52_shifts.get(&exp.index).copied().or(exp.g52_shift);
        match (exp_g52, observed_nonzero_g52) {
            (Some(e), Some(o)) => {
                let d = ((e[0] - o[0]).powi(2) + (e[1] - o[1]).powi(2) + (e[2] - o[2]).powi(2)).sqrt();
                max_dev = max_dev.max(d);
                if d > POS_TOL_MM {
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC04".into(),
                        severity: Severity::Error,
                        rule: "gcode_motion_mismatch".into(),
                        program_key: program_key.into(),
                        gcode_line: 1,
                        message: format!(
                            "G52 shift mismatch: G-code used ({:.3}, {:.3}, {:.3}), expected ({:.3}, {:.3}, {:.3}).",
                            o[0], o[1], o[2], e[0], e[1], e[2]
                        ),
                        hint: None,
                        setup_index: Some(setup_idx),
                        source_line: None,
                    });
                }
            }
            (Some(e), None) if e.iter().any(|v| v.abs() > 1e-4) => {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC04".into(),
                    severity: Severity::Error,
                    rule: "gcode_motion_mismatch".into(),
                    program_key: program_key.into(),
                    gcode_line: 1,
                    message: format!(
                        "Expected G52 X{:.3} Y{:.3} Z{:.3} shift was missing from emitted G-code.",
                        e[0], e[1], e[2]
                    ),
                    hint: None,
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            (None, Some(o)) => {
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC04".into(),
                    severity: Severity::Error,
                    rule: "gcode_motion_mismatch".into(),
                    program_key: program_key.into(),
                    gcode_line: 1,
                    message: format!(
                        "Unexpected G52 shift ({:.3}, {:.3}, {:.3}) found in G-code.",
                        o[0], o[1], o[2]
                    ),
                    hint: None,
                    setup_index: Some(setup_idx),
                    source_line: None,
                });
            }
            _ => {}
        }

        let expected_events = expand_expected_mill_events(
            exp,
            retract_z,
            slot_map,
            is_siemens,
            is_okuma,
            !is_siemens && !is_okuma,
            flip_arcs,
        );
        max_dev = max_dev.max(compare_mill_events(
            program_key,
            setup_idx,
            &expected_events,
            &events,
            &mut issues,
            &mut divergences,
        ));
    }
    let equivalence_errors = issues[eq_start..]
        .iter()
        .filter(|i| i.severity == Severity::Error)
        .count();

    let plan_cutting_segments = expected_setup.map(count_plan_cutting_moves).unwrap_or(0);
    let gcode_cutting_segments = sim_moves
        .iter()
        .filter(|m| super::is_cutting_move_kind(&m.kind))
        .count();

    let summary = GcodeProgramSummary {
        program_key: program_key.to_string(),
        kind: "mill_setup".into(),
        setup_index: Some(setup_idx),
        ok: modal_errors == 0 && equivalence_errors == 0,
        total_lines: total_source_lines,
        replayed_moves: events.len(),
        modal_errors,
        equivalence_errors,
        sim_collisions: 0,
        part_gouges: 0,
        max_deviation_mm: r3(max_dev),
        plan_cutting_segments,
        gcode_cutting_segments,
        matched: equivalence_errors == 0 && max_dev <= COMPARE_TOL_MM && divergences.is_empty(),
    };

    for mv in &mut sim_moves {
        if mv.gcode_line.is_none() && mv.source_line > 0 {
            mv.gcode_line = Some(mv.source_line);
        }
    }

    if let Some(exp_sm) = expected_setup {
        let precarve: Vec<Move> = exp_sm
            .moves
            .iter()
            .filter(|m| m.meta["already_done"].as_bool() == Some(true))
            .cloned()
            .collect();
        if !precarve.is_empty() {
            let mut combined = precarve;
            combined.append(&mut sim_moves);
            sim_moves = combined;
        }
    }

    let replayed_sm = SetupMotion {
        index: setup_idx,
        title: expected_setup
            .map(|s| s.title.clone())
            .unwrap_or_else(|| format!("Setup {setup_idx}")),
        orientation,
        work_offset: initial_work_offset
            .or(active_work_offset)
            .unwrap_or_else(|| "G54".into()),
        work_offsets: if observed_work_offsets.len() >= 2 {
            observed_work_offsets
        } else {
            Vec::new()
        },
        station_order: expected_setup.and_then(|s| s.station_order.clone()),
        g52_shift: observed_nonzero_g52,
        datum_comments: Vec::new(),
        soft_jaw: None,
        flipped: false,
        setup_pause: None,
        engagement_opt: None,
        moves: sim_moves,
    };

    let flags = ReplayFastPathFlags {
        used_nonzero_crc,
        used_g68,
        used_external: false,
        raw_max_dev_mm: max_dev,
    };
    (summary, issues, divergences, replayed_sm, flags)
}

#[allow(clippy::too_many_arguments)]
fn verify_single_soft_jaw_program(
    program_key: &str,
    nc_text: &str,
    controller: &str,
    setup_idx: usize,
    prog: &ExpandedProgram,
    sj_spec: Option<&SoftJawSpec>,
    slot_map: &HashMap<String, ToolSlot>,
    all_tool_names: &[String],
) -> (GcodeProgramSummary, Vec<GcodeVerifyIssue>) {
    let dummy_opts = Mill3PostOptions {
        flip_arcs_on_neg_z: false,
        ..Default::default()
    };

    let expected_sm = sj_spec.map(|sj| {
        let mut moves = Vec::new();
        moves.push(Move {
            kind: "tool_change".into(),
            tool_name: sj.tool_name.clone().or_else(|| Some("SOFT_JAW_EM".into())),
            ..Default::default()
        });
        if !sj.pocket_points.is_empty() {
            let mut z_cur = 0.0;
            let z_bot = -sj.pocket_depth_mm.abs();
            let step_down = sj.step_down_mm.max(0.2);
            while z_cur > z_bot + 1e-6 {
                let z_next = (z_cur - step_down).max(z_bot);
                let p0 = sj.pocket_points[0];
                moves.push(Move { kind: "rapid".into(), z: Some(sj.retract_z_mm), ..Default::default() });
                moves.push(Move { kind: "rapid".into(), x: Some(p0.0), y: Some(p0.1), ..Default::default() });
                moves.push(Move { kind: "rapid".into(), z: Some(z_cur + sj.clearance_z_mm), ..Default::default() });
                moves.push(Move { kind: "linear".into(), z: Some(z_next), ..Default::default() });
                for &(px, py) in &sj.pocket_points[1..] {
                    moves.push(Move {
                        kind: "linear".into(),
                        x: Some(px),
                        y: Some(py),
                        z: Some(z_next),
                        ..Default::default()
                    });
                }
                moves.push(Move {
                    kind: "linear".into(),
                    x: Some(p0.0),
                    y: Some(p0.1),
                    z: Some(z_next),
                    ..Default::default()
                });
                moves.push(Move { kind: "rapid".into(), z: Some(sj.retract_z_mm), ..Default::default() });
                z_cur = z_next;
            }
        }
        SetupMotion {
            index: setup_idx,
            title: format!("Soft Jaws Setup {setup_idx}"),
            orientation: "+Z".into(),
            work_offset: "G54".into(),
            work_offsets: Vec::new(),
            station_order: None,
            flipped: false,
            setup_pause: None,
            g52_shift: None,
            datum_comments: Vec::new(),
            soft_jaw: None,
            engagement_opt: None,
            moves,
        }
    });

    let mut effective_slot_map = slot_map.clone();
    if let Some(sj) = sj_spec {
        let tname = sj.tool_name.as_deref().unwrap_or("SOFT_JAW_EM");
        effective_slot_map
            .entry(tname.to_string())
            .or_insert_with(|| ToolSlot::simple(1));
    }

    let detected_wo = nc_text
        .lines()
        .find_map(|l| {
            let t = l.trim();
            if matches!(t, "G54" | "G55" | "G56" | "G57" | "G58" | "G59") {
                Some(t.to_string())
            } else {
                None
            }
        })
        .unwrap_or_else(|| "G54".into());
    let expected_sm_fixed = expected_sm.map(|mut sm| {
        sm.work_offset = detected_wo;
        sm
    });

    let (mut summary, issues, _divs, _replayed, _flags) = replay_and_verify_mill_setup(
        program_key,
        nc_text,
        controller,
        setup_idx,
        prog,
        None,
        expected_sm_fixed.as_ref(),
        &effective_slot_map,
        all_tool_names,
        &dummy_opts,
    );
    summary.kind = "mill_soft_jaw".into();
    (summary, issues)
}

fn expand_expected_mill_events(
    setup: &SetupMotion,
    retract_z: f64,
    slot_map: &HashMap<String, ToolSlot>,
    is_siemens: bool,
    is_okuma: bool,
    defer_g43_xy_first: bool,
    flip_arcs: bool,
) -> Vec<MillReplayEvent> {
    let mut out = Vec::new();
    let mut cx = 0.0f64;
    let mut cy = 0.0f64;
    let mut cz = retract_z;
    let mut mx: Option<String> = None;
    let mut my: Option<String> = None;
    let mut mz: Option<String> = None;
    let mut pending_g43 = false;
    let mut skip_next_xy = false;
    let mut cur_wo = setup.work_offset.clone();

    for (mv_idx, mv) in setup.moves.iter().enumerate() {
        if mv.meta["already_done"].as_bool() == Some(true) {
            continue;
        }
        if skip_next_xy {
            skip_next_xy = false;
            continue;
        }
        match mv.kind.as_str() {
            "work_offset_switch" => {
                mx = None;
                my = None;
                mz = None;
                if let Some(wo) = mv
                    .work_offset
                    .as_deref()
                    .or_else(|| mv.meta["work_offset"].as_str())
                {
                    if wo != cur_wo {
                        cur_wo = wo.to_string();
                        out.push(MillReplayEvent::WorkOffset {
                            line: mv.source_line,
                            offset: cur_wo.clone(),
                        });
                    }
                }
            }
            "tool_change" => {
                let tn = mv.tool_name.as_deref().unwrap_or("TOOL");
                let slot = slot_map.get(tn).copied().unwrap_or_else(|| ToolSlot::simple(1));
                cz = retract_z;
                mx = None;
                my = None;
                mz = None;
                pending_g43 = defer_g43_xy_first;
                out.push(MillReplayEvent::ToolChange {
                    line: mv.source_line,
                    t: slot.tool_number,
                    h: if is_siemens { Some(1) } else { Some(slot.h_offset()) },
                });
            }
            "pause" => {
                cz = retract_z;
                mx = None;
                my = None;
                mz = None;
                if mv.meta["seed_kind"].as_str() == Some("operator_seed")
                    && mv.meta["mode"].as_str() == Some("probe")
                {
                    // Operator seed bootstrap emits `#3006=1` + `#121/#122` Macro B lines (no M00 / G10 L2).
                } else if mv.meta["mode"].as_str() == Some("guided_macro")
                    || mv.meta["guided_macro"].as_bool().unwrap_or(false)
                {
                    let two_feat = mv.meta["two_feature_mode"].as_bool().unwrap_or(false);
                    let g68_act = mv.meta["g68_active"].as_bool().unwrap_or(false);
                    out.push(MillReplayEvent::GuidedDatum { line: mv.source_line });
                    if two_feat || g68_act {
                        out.push(MillReplayEvent::G68On { line: mv.source_line });
                    }
                } else {
                    out.push(MillReplayEvent::Pause { line: mv.source_line });
                }
            }
            "probe" => {
                mx = None;
                my = None;
                mz = None;
                let cycle = mv.meta["probe_cycle"].as_str().unwrap_or("visual");
                match cycle {
                    "on" => {
                        if pending_g43 {
                            pending_g43 = false;
                            let z_safe = mv.z.unwrap_or(25.0);
                            cz = z_safe;
                            mz = Some(fmt_modal(z_safe));
                            out.push(MillReplayEvent::Rapid {
                                line: mv.source_line,
                                x: cx,
                                y: cy,
                                z: cz,
                            });
                        }
                        out.push(MillReplayEvent::ProbeOn { line: mv.source_line });
                    }
                    "off" => {
                        out.push(MillReplayEvent::ProbeOff { line: mv.source_line });
                        if let Some(z) = mv.z {
                            cz = z;
                            out.push(MillReplayEvent::Rapid {
                                line: mv.source_line,
                                x: cx,
                                y: cy,
                                z: cz,
                            });
                        }
                    }
                    "protected" | "protected_xy" => {
                        cx = mv.x.unwrap_or(cx);
                        cy = mv.y.unwrap_or(cy);
                        cz = mv.z.unwrap_or(cz);
                        out.push(MillReplayEvent::ProbeMove {
                            line: mv.source_line,
                            x: cx,
                            y: cy,
                            z: cz,
                        });
                    }
                    "coarse_outer" | "rect_web" | "rect_pocket" => {
                        out.push(MillReplayEvent::ProbeCycle { line: mv.source_line, p_code: 9812 });
                        out.push(MillReplayEvent::ProbeCycle { line: mv.source_line, p_code: 9812 });
                    }
                    "bore" | "boss" | "two_hole_a" => {
                        out.push(MillReplayEvent::ProbeCycle { line: mv.source_line, p_code: 9814 });
                    }
                    "two_hole_b" => {
                        out.push(MillReplayEvent::ProbeCycle { line: mv.source_line, p_code: 9814 });
                        out.push(MillReplayEvent::GuidedDatum { line: mv.source_line });
                        out.push(MillReplayEvent::G68On { line: mv.source_line });
                    }
                    "slot_center" => {
                        out.push(MillReplayEvent::ProbeCycle { line: mv.source_line, p_code: 9812 });
                    }
                    "arc_three_point" => {
                        out.push(MillReplayEvent::ProbeCycle { line: mv.source_line, p_code: 9823 });
                    }
                    "edge_angle" | "slot_angle" => {
                        out.push(MillReplayEvent::ProbeCycle { line: mv.source_line, p_code: 9843 });
                        out.push(MillReplayEvent::G68On { line: mv.source_line });
                    }
                    "two_slots_a" => {
                        out.push(MillReplayEvent::ProbeCycle { line: mv.source_line, p_code: 9812 });
                        out.push(MillReplayEvent::ProbeCycle { line: mv.source_line, p_code: 9812 });
                    }
                    "two_slots_b" => {
                        out.push(MillReplayEvent::ProbeCycle { line: mv.source_line, p_code: 9812 });
                        out.push(MillReplayEvent::GuidedDatum { line: mv.source_line });
                    }
                    "x_web" => {
                        out.push(MillReplayEvent::ProbeCycle { line: mv.source_line, p_code: 9812 });
                        out.push(MillReplayEvent::ProbeCycle { line: mv.source_line, p_code: 9811 });
                    }
                    "end_wall" => {
                        out.push(MillReplayEvent::ProbeCycle { line: mv.source_line, p_code: 9811 });
                        out.push(MillReplayEvent::ProbeCycle { line: mv.source_line, p_code: 9811 });
                    }
                    "surface_z" | "shelf_z" | "parallels_z" => {
                        out.push(MillReplayEvent::ProbeCycle { line: mv.source_line, p_code: 9811 });
                    }
                    _ => {}
                }
            }
            "check_tool" | "optional_stop" => {
                mx = None;
                my = None;
                mz = None;
            }
            "inprocess_probe" => {
                mx = None;
                my = None;
                mz = None;
                let mode = mv.meta["mode"].as_str().unwrap_or("manual");
                if mode != "probe" {
                    cz = retract_z;
                    out.push(MillReplayEvent::Pause { line: mv.source_line });
                } else {
                    let feat = crate::inprocess_probe::ProbeFeatureKind::parse(
                        mv.meta["feature"].as_str().unwrap_or("bore"),
                    )
                    .unwrap_or(crate::inprocess_probe::ProbeFeatureKind::Bore);
                    let is_internal = mv.meta["internal"]
                        .as_bool()
                        .unwrap_or_else(|| feat.is_internal());
                    let p_code = feat.renishaw_p_code();
                    let px = mv.x.unwrap_or(cx);
                    let py = mv.y.unwrap_or(cy);
                    let z_depth = mv.meta["z_depth_mm"].as_f64().or(mv.z).unwrap_or(-4.0);
                    let z_safe = mv.meta["z_safe_mm"].as_f64().unwrap_or(2.0);
                    let rz = mv.meta["retract_z_mm"].as_f64().unwrap_or(retract_z);

                    if is_siemens || is_okuma {
                        cx = px;
                        cy = py;
                        out.push(MillReplayEvent::Rapid {
                            line: mv.source_line,
                            x: cx,
                            y: cy,
                            z: cz,
                        });
                        cz = if is_siemens && is_internal { z_depth } else { z_safe };
                        out.push(MillReplayEvent::Rapid {
                            line: mv.source_line,
                            x: cx,
                            y: cy,
                            z: cz,
                        });
                        out.push(MillReplayEvent::ProbeCycle {
                            line: mv.source_line,
                            p_code,
                        });
                        cz = rz;
                        out.push(MillReplayEvent::Rapid {
                            line: mv.source_line,
                            x: cx,
                            y: cy,
                            z: cz,
                        });
                    } else {
                        if pending_g43 {
                            pending_g43 = false;
                            cz = rz;
                            out.push(MillReplayEvent::Rapid {
                                line: mv.source_line,
                                x: cx,
                                y: cy,
                                z: cz,
                            });
                        }
                        out.push(MillReplayEvent::ProbeOn { line: mv.source_line });
                        cx = px;
                        cy = py;
                        out.push(MillReplayEvent::ProbeMove {
                            line: mv.source_line,
                            x: cx,
                            y: cy,
                            z: cz,
                        });
                        cz = if is_internal { z_depth } else { z_safe };
                        out.push(MillReplayEvent::ProbeMove {
                            line: mv.source_line,
                            x: cx,
                            y: cy,
                            z: cz,
                        });
                        out.push(MillReplayEvent::ProbeCycle {
                            line: mv.source_line,
                            p_code,
                        });
                        cz = rz;
                        out.push(MillReplayEvent::ProbeMove {
                            line: mv.source_line,
                            x: cx,
                            y: cy,
                            z: cz,
                        });
                        out.push(MillReplayEvent::ProbeOff { line: mv.source_line });
                        out.push(MillReplayEvent::Rapid {
                            line: mv.source_line,
                            x: cx,
                            y: cy,
                            z: cz,
                        });
                    }
                    cz = retract_z;
                }
            }
            "inprocess_probe_end" => {
                mx = None;
                my = None;
                mz = None;
                cz = retract_z;
            }
            "g69_cancel" => {
                mx = None;
                my = None;
                mz = None;
                out.push(MillReplayEvent::G69Cancel { line: mv.source_line });
            }
            "g68_restore" => {
                mx = None;
                my = None;
                mz = None;
                out.push(MillReplayEvent::G68On { line: mv.source_line });
            }
            "rapid" => {
                if pending_g43 && mv.z.is_some() && mv.x.is_none() && mv.y.is_none() {
                    if let Some(next_mv) = setup.moves.get(mv_idx + 1) {
                        if next_mv.kind == "rapid"
                            && next_mv.z.is_none()
                            && (next_mv.x.is_some() || next_mv.y.is_some())
                            && next_mv.step_index == mv.step_index
                            && next_mv.step_title == mv.step_title
                        {
                            cx = next_mv.x.unwrap_or(cx);
                            cy = next_mv.y.unwrap_or(cy);
                            if let Some(x) = next_mv.x { mx = Some(fmt_modal(x)); }
                            if let Some(y) = next_mv.y { my = Some(fmt_modal(y)); }
                            out.push(MillReplayEvent::Rapid {
                                line: next_mv.source_line,
                                x: cx,
                                y: cy,
                                z: cz,
                            });
                            cz = mv.z.unwrap_or(cz);
                            mz = mv.z.map(fmt_modal);
                            out.push(MillReplayEvent::Rapid {
                                line: mv.source_line,
                                x: cx,
                                y: cy,
                                z: cz,
                            });
                            pending_g43 = false;
                            skip_next_xy = true;
                            continue;
                        }
                    }
                    cz = mv.z.unwrap_or(cz);
                    mz = mv.z.map(fmt_modal);
                    out.push(MillReplayEvent::Rapid {
                        line: mv.source_line,
                        x: cx,
                        y: cy,
                        z: cz,
                    });
                    pending_g43 = false;
                    continue;
                }
                if pending_g43 && mv.z.is_some() {
                    pending_g43 = false;
                }
                let fx = mv.x.map(fmt_modal);
                let fy = mv.y.map(fmt_modal);
                let fz = mv.z.map(fmt_modal);
                let changed = fx.as_ref().is_some_and(|s| mx.as_deref() != Some(s.as_str()))
                    || fy.as_ref().is_some_and(|s| my.as_deref() != Some(s.as_str()))
                    || fz.as_ref().is_some_and(|s| mz.as_deref() != Some(s.as_str()));
                if changed {
                    cx = mv.x.unwrap_or(cx);
                    cy = mv.y.unwrap_or(cy);
                    cz = mv.z.unwrap_or(cz);
                    if let Some(s) = fx { mx = Some(s); }
                    if let Some(s) = fy { my = Some(s); }
                    if let Some(s) = fz { mz = Some(s); }
                    out.push(MillReplayEvent::Rapid {
                        line: mv.source_line,
                        x: cx,
                        y: cy,
                        z: cz,
                    });
                }
            }
            "linear" => {
                let fx = mv.x.map(fmt_modal);
                let fy = mv.y.map(fmt_modal);
                let fz = mv.z.map(fmt_modal);
                let changed = mv.meta.get("crc").is_some()
                    || fx.as_ref().is_some_and(|s| mx.as_deref() != Some(s.as_str()))
                    || fy.as_ref().is_some_and(|s| my.as_deref() != Some(s.as_str()))
                    || fz.as_ref().is_some_and(|s| mz.as_deref() != Some(s.as_str()));
                if changed {
                    cx = mv.x.unwrap_or(cx);
                    cy = mv.y.unwrap_or(cy);
                    cz = mv.z.unwrap_or(cz);
                    if let Some(s) = fx { mx = Some(s); }
                    if let Some(s) = fy { my = Some(s); }
                    if let Some(s) = fz { mz = Some(s); }
                    out.push(MillReplayEvent::Linear {
                        line: mv.source_line,
                        x: cx,
                        y: cy,
                        z: cz,
                    });
                }
            }
            "arc_cw" | "arc_ccw" => {
                cx = mv.x.unwrap_or(cx);
                cy = mv.y.unwrap_or(cy);
                cz = mv.z.unwrap_or(cz);
                if let Some(x) = mv.x { mx = Some(fmt_modal(x)); }
                if let Some(y) = mv.y { my = Some(fmt_modal(y)); }
                if let Some(z) = mv.z { mz = Some(fmt_modal(z)); }
                out.push(MillReplayEvent::Arc {
                    line: mv.source_line,
                    cw: (mv.kind == "arc_cw") ^ flip_arcs,
                    x: cx,
                    y: cy,
                    z: cz,
                });
            }
            "cycle_drill" => {
                let r_plane = mv.meta["r_plane_mm"].as_f64().unwrap_or(2.0);
                let ret_z = mv.meta["retract_z_mm"].as_f64().unwrap_or(r_plane);
                let use_g99 = mv.meta["return_plane"].as_str() == Some("G99");
                let siemens_high = mv.meta["next_hop_obstructed"].as_bool() == Some(true);
                let z_bot = mv.z.unwrap_or(-5.0);
                out.push(MillReplayEvent::Rapid { line: mv.source_line, x: cx, y: cy, z: r_plane });
                out.push(MillReplayEvent::Linear { line: mv.source_line, x: cx, y: cy, z: z_bot });
                out.push(MillReplayEvent::Rapid { line: mv.source_line, x: cx, y: cy, z: r_plane });
                cz = if is_siemens {
                    if siemens_high { ret_z.max(r_plane) } else { r_plane }
                } else if use_g99 {
                    r_plane
                } else {
                    ret_z
                };
                mx = None;
                my = None;
                mz = None;
            }
            "cycle_peck" => {
                let r_plane = mv.meta["r_plane_mm"].as_f64().unwrap_or(2.0);
                let ret_z = mv.meta["retract_z_mm"].as_f64().unwrap_or(r_plane);
                let use_g99 = mv.meta["return_plane"].as_str() == Some("G99");
                let siemens_high = mv.meta["next_hop_obstructed"].as_bool() == Some(true);
                let z_bot = mv.z.unwrap_or(-10.0);
                let peck = mv.meta["peck_mm"].as_f64().unwrap_or(3.0).max(0.5);
                let chip_break = crate::cycle_opt::peck_mode_from_move(mv) == crate::cycle_opt::PeckMode::ChipBreak;
                out.push(MillReplayEvent::Rapid { line: mv.source_line, x: cx, y: cy, z: r_plane });
                let mut z_cur = r_plane;
                while z_cur > z_bot + 1e-6 {
                    let z_next = (z_cur - peck).max(z_bot);
                    let retract_step_z = if chip_break && z_next > z_bot + 1e-6 {
                        (z_next + 0.5).min(r_plane)
                    } else {
                        r_plane
                    };
                    out.push(MillReplayEvent::Linear { line: mv.source_line, x: cx, y: cy, z: z_next });
                    out.push(MillReplayEvent::Rapid { line: mv.source_line, x: cx, y: cy, z: retract_step_z });
                    z_cur = z_next;
                }
                cz = if is_siemens {
                    if siemens_high { ret_z.max(r_plane) } else { r_plane }
                } else if use_g99 {
                    r_plane
                } else {
                    ret_z
                };
                mx = None;
                my = None;
                mz = None;
            }
            "cycle_tap" => {
                let r_plane = mv.meta["r_plane_mm"].as_f64().unwrap_or(2.0);
                let ret_z = mv.meta["retract_z_mm"].as_f64().unwrap_or(r_plane);
                let siemens_high = mv.meta["next_hop_obstructed"].as_bool() == Some(true);
                let z_bot = mv.z.unwrap_or(-10.0);
                out.push(MillReplayEvent::Rapid { line: mv.source_line, x: cx, y: cy, z: r_plane });
                out.push(MillReplayEvent::Tap {
                    line: mv.source_line,
                    x: cx,
                    y: cy,
                    z: z_bot,
                    r: r_plane,
                });
                cz = if is_siemens && siemens_high {
                    ret_z.max(r_plane)
                } else {
                    r_plane
                };
                mx = None;
                my = None;
                mz = None;
            }
            _ => {}
        }
    }
    out
}

fn compare_mill_events(
    program_key: &str,
    setup_idx: usize,
    expected: &[MillReplayEvent],
    actual: &[MillReplayEvent],
    issues: &mut Vec<GcodeVerifyIssue>,
    divergences: &mut Vec<GcodeDivergence>,
) -> f64 {
    let mut max_dev = 0.0f64;
    let n = expected.len().min(actual.len());
    let mut reported = 0usize;
    const MAX_MISMATCH_ISSUES: usize = 8;

    for idx in 0..n {
        if reported >= MAX_MISMATCH_ISSUES {
            break;
        }
        match (&expected[idx], &actual[idx]) {
            (
                MillReplayEvent::ToolChange { t: et, h: eh, line: src_ln },
                MillReplayEvent::ToolChange { t: at, h: ah, line: gc_ln },
            ) => {
                if et != at || (*eh).is_some() && eh != ah {
                    reported += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC04".into(),
                        severity: Severity::Error,
                        rule: "gcode_motion_mismatch".into(),
                        program_key: program_key.into(),
                        gcode_line: *gc_ln,
                        message: format!(
                            "Tool/offset mismatch: G-code called T{at:02}/H{:?}, expected T{et:02}/H{:?}.",
                            ah, eh
                        ),
                        hint: Some("Check tooling register assignments in post-processor.".into()),
                        setup_index: Some(setup_idx),
                        source_line: Some(*src_ln),
                    });
                }
            }
            (
                MillReplayEvent::WorkOffset { offset: eo, line: src_ln },
                MillReplayEvent::WorkOffset { offset: ao, line: gc_ln },
            ) => {
                if eo != ao {
                    reported += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC04".into(),
                        severity: Severity::Error,
                        rule: "gcode_motion_mismatch".into(),
                        program_key: program_key.into(),
                        gcode_line: *gc_ln,
                        message: format!(
                            "Work offset switch mismatch: G-code switched to '{ao}', expected '{eo}'."
                        ),
                        hint: Some("Verify multi-vise station work offset sequence in post-processor.".into()),
                        setup_index: Some(setup_idx),
                        source_line: Some(*src_ln),
                    });
                }
            }
            (MillReplayEvent::Pause { .. }, MillReplayEvent::Pause { .. })
            | (MillReplayEvent::GuidedDatum { .. }, MillReplayEvent::GuidedDatum { .. })
            | (MillReplayEvent::ProbeOn { .. }, MillReplayEvent::ProbeOn { .. })
            | (MillReplayEvent::ProbeOff { .. }, MillReplayEvent::ProbeOff { .. })
            | (MillReplayEvent::G68On { .. }, MillReplayEvent::G68On { .. })
            | (MillReplayEvent::G69Cancel { .. }, MillReplayEvent::G69Cancel { .. }) => {}
            (
                MillReplayEvent::ProbeCycle { p_code: ep, line: src_ln },
                MillReplayEvent::ProbeCycle { p_code: ap, line: gc_ln },
            ) => {
                if ep != ap {
                    reported += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC04".into(),
                        severity: Severity::Error,
                        rule: "gcode_motion_mismatch".into(),
                        program_key: program_key.into(),
                        gcode_line: *gc_ln,
                        message: format!("Probe macro mismatch: G-code emitted P{ap}, expected P{ep}."),
                        hint: None,
                        setup_index: Some(setup_idx),
                        source_line: Some(*src_ln),
                    });
                }
            }
            (
                MillReplayEvent::ProbeMove { x: ex, y: ey, z: ez, line: src_ln },
                MillReplayEvent::ProbeMove { x: ax, y: ay, z: az, line: gc_ln },
            )
            | (
                MillReplayEvent::Rapid { x: ex, y: ey, z: ez, line: src_ln },
                MillReplayEvent::Rapid { x: ax, y: ay, z: az, line: gc_ln },
            )
            | (
                MillReplayEvent::Linear { x: ex, y: ey, z: ez, line: src_ln },
                MillReplayEvent::Linear { x: ax, y: ay, z: az, line: gc_ln },
            ) => {
                let d = ((ex - ax).powi(2) + (ey - ay).powi(2) + (ez - az).powi(2)).sqrt();
                max_dev = max_dev.max(d);
                if d > COMPARE_TOL_MM && divergences.len() < MAX_COMPARE_DIVERGENCES {
                    divergences.push(GcodeDivergence {
                        setup_index: setup_idx,
                        program_key: program_key.into(),
                        gcode_line: *gc_ln,
                        position_xyz: [r3(*ax), r3(*ay), r3(*az)],
                        deviation_mm: r3(d),
                        reason: format!("{} endpoint diverged by {:.3}mm", actual[idx].label(), d),
                    });
                }
                if d > POS_TOL_MM {
                    reported += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC04".into(),
                        severity: Severity::Error,
                        rule: "gcode_motion_mismatch".into(),
                        program_key: program_key.into(),
                        gcode_line: *gc_ln,
                        message: format!(
                            "{} endpoint diverged by {:.3}mm: G-code ({:.3}, {:.3}, {:.3}) vs ClearNC ({:.3}, {:.3}, {:.3}).",
                            actual[idx].label(),
                            d,
                            ax,
                            ay,
                            az,
                            ex,
                            ey,
                            ez
                        ),
                        hint: Some("Verify post-processor coordinate emission against ClearNC motion plan.".into()),
                        setup_index: Some(setup_idx),
                        source_line: Some(*src_ln),
                    });
                }
            }
            (
                MillReplayEvent::Arc { cw: ecw, x: ex, y: ey, z: ez, line: src_ln },
                MillReplayEvent::Arc { cw: acw, x: ax, y: ay, z: az, line: gc_ln },
            ) => {
                if ecw != acw {
                    if divergences.len() < MAX_COMPARE_DIVERGENCES {
                        divergences.push(GcodeDivergence {
                            setup_index: setup_idx,
                            program_key: program_key.into(),
                            gcode_line: *gc_ln,
                            position_xyz: [r3(*ax), r3(*ay), r3(*az)],
                            deviation_mm: r3(((ex - ax).powi(2) + (ey - ay).powi(2) + (ez - az).powi(2)).sqrt()),
                            reason: format!(
                                "Arc direction mismatch: {} vs expected {}",
                                if *acw { "G02" } else { "G03" },
                                if *ecw { "G02" } else { "G03" }
                            ),
                        });
                    }
                    reported += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC04".into(),
                        severity: Severity::Error,
                        rule: "gcode_motion_mismatch".into(),
                        program_key: program_key.into(),
                        gcode_line: *gc_ln,
                        message: format!(
                            "Arc direction mismatch: G-code emitted {}, expected {}.",
                            if *acw { "G02 (CW)" } else { "G03 (CCW)" },
                            if *ecw { "G02 (CW)" } else { "G03 (CCW)" }
                        ),
                        hint: None,
                        setup_index: Some(setup_idx),
                        source_line: Some(*src_ln),
                    });
                }
                let d = ((ex - ax).powi(2) + (ey - ay).powi(2) + (ez - az).powi(2)).sqrt();
                max_dev = max_dev.max(d);
                if d > COMPARE_TOL_MM && divergences.len() < MAX_COMPARE_DIVERGENCES {
                    divergences.push(GcodeDivergence {
                        setup_index: setup_idx,
                        program_key: program_key.into(),
                        gcode_line: *gc_ln,
                        position_xyz: [r3(*ax), r3(*ay), r3(*az)],
                        deviation_mm: r3(d),
                        reason: format!("Arc endpoint diverged by {:.3}mm", d),
                    });
                }
                if d > POS_TOL_MM {
                    reported += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC04".into(),
                        severity: Severity::Error,
                        rule: "gcode_motion_mismatch".into(),
                        program_key: program_key.into(),
                        gcode_line: *gc_ln,
                        message: format!(
                            "Arc endpoint diverged by {:.3}mm: G-code ({:.3}, {:.3}, {:.3}) vs ClearNC ({:.3}, {:.3}, {:.3}).",
                            d, ax, ay, az, ex, ey, ez
                        ),
                        hint: None,
                        setup_index: Some(setup_idx),
                        source_line: Some(*src_ln),
                    });
                }
            }
            (
                MillReplayEvent::Tap { x: ex, y: ey, z: ez, r: er, line: src_ln },
                MillReplayEvent::Tap { x: ax, y: ay, z: az, r: ar, line: gc_ln },
            ) => {
                let d = ((ex - ax).powi(2) + (ey - ay).powi(2) + (ez - az).powi(2)).sqrt();
                let dr = (er - ar).abs();
                max_dev = max_dev.max(d).max(dr);
                if d.max(dr) > COMPARE_TOL_MM && divergences.len() < MAX_COMPARE_DIVERGENCES {
                    divergences.push(GcodeDivergence {
                        setup_index: setup_idx,
                        program_key: program_key.into(),
                        gcode_line: *gc_ln,
                        position_xyz: [r3(*ax), r3(*ay), r3(*az)],
                        deviation_mm: r3(d.max(dr)),
                        reason: format!("Rigid tap G84 diverged by {:.3}mm", d.max(dr)),
                    });
                }
                if d > POS_TOL_MM || dr > POS_TOL_MM {
                    reported += 1;
                    issues.push(GcodeVerifyIssue {
                        code: "CNC-GC04".into(),
                        severity: Severity::Error,
                        rule: "gcode_motion_mismatch".into(),
                        program_key: program_key.into(),
                        gcode_line: *gc_ln,
                        message: format!(
                            "Rigid tap G84 mismatch: G-code Z{:.3} R{:.3} at ({:.2},{:.2}) vs ClearNC Z{:.3} R{:.3}.",
                            az, ar, ax, ay, ez, er
                        ),
                        hint: None,
                        setup_index: Some(setup_idx),
                        source_line: Some(*src_ln),
                    });
                }
            }
            (e, a) => {
                reported += 1;
                issues.push(GcodeVerifyIssue {
                    code: "CNC-GC04".into(),
                    severity: Severity::Error,
                    rule: "gcode_motion_mismatch".into(),
                    program_key: program_key.into(),
                    gcode_line: a.line(),
                    message: format!(
                        "Motion sequence mismatch at move #{}: G-code emitted {}, expected {}.",
                        idx + 1,
                        a.label(),
                        e.label()
                    ),
                    hint: Some("Emitted G-code move order or motion type does not match compiled ClearNC plan.".into()),
                    setup_index: Some(setup_idx),
                    source_line: Some(e.line()),
                });
                break;
            }
        }
    }

    if expected.len() != actual.len() && reported == 0 {
        let last_line = actual.last().map(MillReplayEvent::line).unwrap_or(1);
        issues.push(GcodeVerifyIssue {
            code: "CNC-GC04".into(),
            severity: Severity::Error,
            rule: "gcode_motion_mismatch".into(),
            program_key: program_key.into(),
            gcode_line: last_line,
            message: format!(
                "Motion count mismatch: G-code replayed {} move(s), expected {} from ClearNC motion plan.",
                actual.len(),
                expected.len()
            ),
            hint: Some("Post-processor dropped or injected extra motion blocks.".into()),
            setup_index: Some(setup_idx),
            source_line: None,
        });
    }

    max_dev
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{compile_program_full, validate_source};
    use std::path::PathBuf;

    fn read_example(name: &str) -> String {
        let p = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("examples")
            .join(name);
        std::fs::read_to_string(p).expect("read example")
    }

    fn compile_mill3_fixture(src: &str, controller: &str) -> (ExpandedProgram, MotionPlan, BTreeMap<String, String>) {
        let (_, exp_opt) = validate_source(src);
        let exp = exp_opt.expect("valid example");
        let (opt_prog, _) = crate::optimizer::optimize_program(&exp, Some(true));
        let plan = crate::compiler_mill3::compile_mill3(&opt_prog);
        let (nc_map, _) = crate::post_mill3::post_mill3(&plan, controller, None, 1001)
            .unwrap_or_else(|e| panic!("post_mill3 failed for {controller}: {e}"));
        (opt_prog, plan, nc_map)
    }

    #[test]
    fn wave1_all_new_mill3_machines_compile_simulate_and_verify_cleanly() {
        let new_ids = [
            "haas_vf4ss",
            "dmg_mori_cmx600v",
            "dmg_mori_cmx600v_siemens",
            "siemens_828d_mill",
            "bfw_bmv45_plus",
            "bfw_bmv60_plus",
            "jyoti_px20",
            "ace_micromatic_mcv450",
            "lmw_jv55",
            "syntec_21ma_vmc",
        ];

        for id in new_ids {
            let m = crate::machines::resolve_machine_for_flavor(id, "mill_3axis")
                .unwrap_or_else(|e| panic!("machine '{id}' missing: {e}"));
            crate::machines::validate_machine_profile(&m)
                .unwrap_or_else(|errs| panic!("machine '{id}' invalid: {errs:?}"));
            assert_eq!(m.certification, crate::machines::CertificationTier::ControllerVerified);
        }

        let src = read_example("sensor_bracket_mill3.cnc");
        for id in new_ids {
            let res = compile_program_full(&src, Some(id), None, None, Some(true), Some("standard"));
            assert!(
                res.ok,
                "Wave 1 machine '{id}' failed compilation:\n{}",
                res.validation.format_human()
            );
            let sim = res.simulation.as_ref().expect("sim");
            assert_eq!(sim.collision_count, 0, "machine '{id}' had sim collisions: {:?}", sim.collisions);
            let gcv = res.gcode_verification.as_ref().expect("gcv");
            assert!(
                gcv.ok && gcv.sim_collisions_total == 0 && gcv.part_gouges_total == 0,
                "machine '{id}' failed verification: {:?}",
                gcv.issues
            );
            assert!(gcv.max_deviation_mm <= 0.005, "machine '{id}' deviation too high: {}", gcv.max_deviation_mm);

            let nc = match res.gcode.as_ref().expect("gcode") {
                CompiledGcode::Setups(m) => m.values().cloned().collect::<Vec<_>>().join("\n"),
                CompiledGcode::Single(s) => s.clone(),
            };
            match id {
                "dmg_mori_cmx600v_siemens" | "siemens_828d_mill" => {
                    assert!(nc.contains("%_N_"), "{id} must emit %_N_..._MPF header");
                    assert!(nc.contains("G71"), "{id} must emit Siemens G71 metric");
                    assert!(!nc.contains("G21"), "{id} must NOT emit Fanuc G21");
                    assert!(!nc.contains("G43"), "{id} must NOT emit Fanuc G43");
                    assert!(nc.contains("SUPA G00 Z0. D0"), "{id} must emit SUPA G00 Z0. D0");
                    assert!(nc.contains(" M6 ; "), "{id} must emit T.. M6 ; comment");
                    assert!(nc.contains("\nD1\n"), "{id} must activate D1 cutting edge offset");
                    assert!(nc.contains("CYCLE832(0.01, _FINISH, 1)"), "{id} must emit CYCLE832 ON");
                    assert!(nc.contains("CYCLE832()"), "{id} must emit CYCLE832() OFF");
                    assert!(nc.contains("MCALL CYCLE81("), "{id} must emit MCALL CYCLE81");
                    assert!(nc.contains("MCALL CYCLE83("), "{id} must emit MCALL CYCLE83");
                    assert!(nc.contains("MCALL CYCLE84("), "{id} must emit MCALL CYCLE84");
                    assert!(nc.contains("\nMCALL\n"), "{id} must cancel MCALL");
                }
                "syntec_21ma_vmc" => {
                    assert!(nc.contains("G05.1 Q1"), "Syntec 21MA must emit G05.1 Q1 smoothing");
                    assert!(nc.contains("G05.1 Q0"), "Syntec 21MA must cancel G05.1 Q0");
                    assert!(nc.contains("M29 S800\nG99 G84"), "Syntec 21MA must emit standalone M29 before G84");
                }
                "haas_vf4ss" => {
                    assert!(nc.contains("G53 G00 Z0."), "Haas VF-4SS must emit G53 G00 Z0. safe home");
                    assert!(nc.contains("G187 P2"), "Haas VF-4SS must emit G187 P2");
                    assert!(nc.contains("G99 G84"), "Haas VF-4SS must emit direct G84");
                    assert!(!nc.contains("M29 "), "Haas VF-4SS must NOT emit M29");
                }
                _ => {
                    assert!(nc.contains("G05.1 Q1"), "{id} must emit FANUC AICC G05.1 Q1");
                    assert!(nc.contains("M29 S"), "{id} must emit standalone M29 S..");
                }
            }
        }
    }

    #[test]
    fn siemens_3axis_defect_injection_catches_all_safety_violations() {
        let src = read_example("sensor_bracket_mill3.cnc");
        let (opt_prog, plan, nc_map) = compile_mill3_fixture(&src, "siemens_828d_mill");

        // 1. G43 H01 leaked into Siemens 3-axis
        let mut leaked_g43 = nc_map.clone();
        leaked_g43.insert(
            "setup_1".into(),
            nc_map["setup_1"].replacen("D1\n", "G43 H01\nD1\n", 1),
        );
        let rep = verify_mill_gcode(
            &opt_prog,
            &plan,
            &CompiledGcode::Setups(leaked_g43),
            "siemens_828d_mill",
            None,
            SimResolution::Standard,
        );
        assert!(!rep.ok);
        assert!(
            rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("G43")),
            "Expected G43 leak error, got: {:?}",
            rep.issues
        );

        // 2. Parenthetical (COMMENT) leaked into Siemens 3-axis
        let mut leaked_paren = nc_map.clone();
        leaked_paren.insert(
            "setup_1".into(),
            nc_map["setup_1"].replacen("; STEP 1:", "(ILLEGAL PAREN COMMENT)\n; STEP 1:", 1),
        );
        let rep = verify_mill_gcode(
            &opt_prog,
            &plan,
            &CompiledGcode::Setups(leaked_paren),
            "siemens_828d_mill",
            None,
            SimResolution::Standard,
        );
        assert!(!rep.ok);
        assert!(
            rep.issues.iter().any(|i| i.code == "CNC-GC01" && i.message.contains("Parenthetical")),
            "Expected paren comment error, got: {:?}",
            rep.issues
        );

        // 3. T1 M6 without D1 before cutting
        let mut missing_d1 = nc_map.clone();
        missing_d1.insert(
            "setup_1".into(),
            nc_map["setup_1"].replacen("\nD1\n", "\n", 1),
        );
        let rep = verify_mill_gcode(
            &opt_prog,
            &plan,
            &CompiledGcode::Setups(missing_d1),
            "siemens_828d_mill",
            None,
            SimResolution::Standard,
        );
        assert!(!rep.ok);
        assert!(
            rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("D1..D9")),
            "Expected missing D1 error, got: {:?}",
            rep.issues
        );

        // 4. MCALL CYCLE81 missing closing bare MCALL
        let mut missing_mcall_off = nc_map.clone();
        missing_mcall_off.insert(
            "setup_1".into(),
            nc_map["setup_1"].replacen("\nMCALL\n", "\n", 1),
        );
        let rep = verify_mill_gcode(
            &opt_prog,
            &plan,
            &CompiledGcode::Setups(missing_mcall_off),
            "siemens_828d_mill",
            None,
            SimResolution::Standard,
        );
        assert!(!rep.ok);
        assert!(
            rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("MCALL")),
            "Expected uncancelled MCALL error, got: {:?}",
            rep.issues
        );

        // 5. CYCLE832 left active into MCALL CYCLE84 or M30
        let mut uncancelled_832 = nc_map.clone();
        uncancelled_832.insert(
            "setup_1".into(),
            nc_map["setup_1"].replace("\nCYCLE832()\n", "\n"),
        );
        let rep = verify_mill_gcode(
            &opt_prog,
            &plan,
            &CompiledGcode::Setups(uncancelled_832),
            "siemens_828d_mill",
            None,
            SimResolution::Standard,
        );
        assert!(!rep.ok);
        assert!(
            rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("CYCLE832")),
            "Expected uncancelled CYCLE832 error, got: {:?}",
            rep.issues
        );

        // 6. CYCLE84 missing pitch (PIT & MPIT both empty)
        let mut bad_c84 = nc_map.clone();
        bad_c84.insert(
            "setup_1".into(),
            nc_map["setup_1"].replacen(", 0., 3, , 1., 0., 800., 800.)", ", 0., 3, , , 0., 800., 800.)", 1),
        );
        let rep = verify_mill_gcode(
            &opt_prog,
            &plan,
            &CompiledGcode::Setups(bad_c84),
            "siemens_828d_mill",
            None,
            SimResolution::Standard,
        );
        assert!(!rep.ok);
        assert!(
            rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("PIT or MPIT")),
            "Expected CYCLE84 missing pitch error, got: {:?}",
            rep.issues
        );
    }

    #[test]
    fn syntec_21ma_defect_injection_catches_g05_and_merged_m29() {
        let src = read_example("sensor_bracket_mill3.cnc");
        let (opt_prog, plan, nc_map) = compile_mill3_fixture(&src, "syntec_21ma_vmc");

        // 1. G05 P10000 left active into G84 / M30
        let mut g05_left_on = nc_map.clone();
        g05_left_on.insert(
            "setup_1".into(),
            nc_map["setup_1"].replacen("G05.1 Q1 (SYNTEC HSHP SMOOTHING ON)", "G05 P10000", 1)
                .replace("G05.1 Q0 (CANCEL SYNTEC HSHP SMOOTHING)\n", ""),
        );
        let rep = verify_mill_gcode(
            &opt_prog,
            &plan,
            &CompiledGcode::Setups(g05_left_on),
            "syntec_21ma_vmc",
            None,
            SimResolution::Standard,
        );
        assert!(!rep.ok);
        assert!(
            rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("smoothing")),
            "Expected uncancelled G05 P10000 error, got: {:?}",
            rep.issues
        );

        // 2. M29 merged onto G84 block
        let mut merged_m29 = nc_map.clone();
        merged_m29.insert(
            "setup_1".into(),
            nc_map["setup_1"].replacen("M29 S800\nG99 G84", "M29 S800 G99 G84", 1),
        );
        let rep = verify_mill_gcode(
            &opt_prog,
            &plan,
            &CompiledGcode::Setups(merged_m29),
            "syntec_21ma_vmc",
            None,
            SimResolution::Standard,
        );
        assert!(!rep.ok);
        assert!(
            rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("standalone block")),
            "Expected merged M29+G84 error, got: {:?}",
            rep.issues
        );
    }

    #[test]
    fn haas_tsc_m88_m89_spindle_interlock_post_and_defect_injection() {
        // Test through-spindle coolant ordering on Haas NGC (M88 before S.. M03, M89 on off)
        let tsc_src = read_example("sensor_bracket_mill3.cnc")
            .replacen("coolant:     flood", "coolant:     through_spindle", 1);

        for ctrl in ["haas_vf2ss", "haas_vf4ss"] {
            let res = compile_program_full(&tsc_src, Some(ctrl), None, None, Some(true), Some("standard"));
            assert!(
                res.ok,
                "Haas TSC compile failed for {ctrl}:\n{}",
                res.validation.format_human()
            );
            let gcv = res.gcode_verification.as_ref().expect("gcv");
            assert!(
                gcv.ok && gcv.sim_collisions_total == 0,
                "Haas TSC verify failed for {ctrl}: {:?}",
                gcv.issues
            );
            let nc = match res.gcode.as_ref().expect("gcode") {
                CompiledGcode::Setups(m) => m["setup_1"].clone(),
                CompiledGcode::Single(s) => s.clone(),
            };
            assert!(
                nc.contains("M88 (THROUGH-SPINDLE COOLANT ON)\nS8000 M03"),
                "{ctrl} must emit M88 BEFORE S8000 M03:\n{nc}"
            );
            assert!(
                nc.contains("M89 (THROUGH-SPINDLE COOLANT OFF)"),
                "{ctrl} must emit M89 when turning off active TSC"
            );
        }

        // Defect injections on Haas NGC
        let (opt_prog, plan, nc_map) = compile_mill3_fixture(&tsc_src, "haas_vf4ss");

        // 1. M88 AFTER S8000 M03 without restarting spindle -> caught!
        let mut m88_after_s = nc_map.clone();
        m88_after_s.insert(
            "setup_1".into(),
            nc_map["setup_1"].replacen(
                "M88 (THROUGH-SPINDLE COOLANT ON)\nS8000 M03",
                "S8000 M03\nM88 (THROUGH-SPINDLE COOLANT ON)",
                1,
            ),
        );
        let rep = verify_mill_gcode(
            &opt_prog,
            &plan,
            &CompiledGcode::Setups(m88_after_s),
            "haas_vf4ss",
            None,
            SimResolution::Standard,
        );
        assert!(!rep.ok);
        assert!(
            rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("Haas M88")),
            "Expected Haas M88 spindle-stop interlock error, got: {:?}",
            rep.issues
        );

        // 2. M89 mid-cut without restarting spindle -> caught!
        let mut m89_before_cut = nc_map.clone();
        m89_before_cut.insert(
            "setup_1".into(),
            nc_map["setup_1"].replacen("G01 ", "M89\nG01 ", 1),
        );
        let rep = verify_mill_gcode(
            &opt_prog,
            &plan,
            &CompiledGcode::Setups(m89_before_cut),
            "haas_vf4ss",
            None,
            SimResolution::Standard,
        );
        assert!(!rep.ok);
        assert!(
            rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("Haas M89")),
            "Expected Haas M89 spindle-stop interlock error, got: {:?}",
            rep.issues
        );

        // 3. M29 injected before G84 on Haas NGC -> caught!
        let mut injected_m29 = nc_map.clone();
        injected_m29.insert(
            "setup_1".into(),
            nc_map["setup_1"].replacen("G99 G84", "M29 S800\nG99 G84", 1),
        );
        let rep = verify_mill_gcode(
            &opt_prog,
            &plan,
            &CompiledGcode::Setups(injected_m29),
            "haas_vf4ss",
            None,
            SimResolution::Standard,
        );
        assert!(!rep.ok);
        assert!(
            rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("M29")),
            "Expected Haas M29 rejection error, got: {:?}",
            rep.issues
        );
    }

    #[test]
    fn siemens_and_syntec_pass_across_all_eight_mill3_examples_in_manual_mode() {
        let mill_examples = [
            "sensor_bracket_mill3.cnc",
            "clamp_swap_plate_mill3.cnc",
            "drive_shaft_op2_flats.cnc",
            "bearing_plate_two_sided_mill3.cnc",
            "curved_arm_two_hole_g68_mill3.cnc",
            "curved_link_dowel_pins_mill3.cnc",
            "large_plate_strap_g68_mill3.cnc",
            "manifold_flush_wall_mill3.cnc",
        ];
        for file in mill_examples {
            let src = read_example(file);
            for ctrl in ["siemens_828d_mill", "syntec_21ma_vmc", "haas_vf4ss"] {
                let res = compile_program_full(&src, Some(ctrl), None, None, Some(true), Some("standard"));
                assert!(
                    res.ok,
                    "{file} on {ctrl} failed:\n{}",
                    res.validation.format_human()
                );
                let gcv = res.gcode_verification.expect("gcv");
                assert!(
                    gcv.ok && gcv.sim_collisions_total == 0 && gcv.part_gouges_total == 0,
                    "{file} on {ctrl} failed gcode_verify: {:?}",
                    gcv.issues
                );
            }
        }
    }

    #[test]
    fn wave2_all_eight_new_mill3_machines_compile_simulate_and_verify_cleanly() {
        let new_ids = [
            "brother_speedio_s700xd1",
            "okuma_genos_m560v",
            "makino_a51nx",
            "bfw_bmv45_plus_siemens",
            "bfw_bmv60_plus_siemens",
            "jyoti_px20_siemens",
            "lmw_jv55_siemens",
            "ace_micromatic_mcv450_m80",
        ];

        for id in new_ids {
            let m = crate::machines::resolve_machine_for_flavor(id, "mill_3axis")
                .unwrap_or_else(|e| panic!("Wave 2 machine '{id}' missing: {e}"));
            crate::machines::validate_machine_profile(&m)
                .unwrap_or_else(|errs| panic!("Wave 2 machine '{id}' invalid: {errs:?}"));
            assert_eq!(m.certification, crate::machines::CertificationTier::ControllerVerified);
            if id == "okuma_genos_m560v" {
                assert_eq!(m.file_extension(), ".min");
            } else if id.ends_with("_siemens") {
                assert_eq!(m.file_extension(), ".mpf");
            } else {
                assert_eq!(m.file_extension(), ".nc");
            }
            if id == "brother_speedio_s700xd1" {
                assert_eq!(m.kinematics.y_travel_mm, 450.0, "Brother S700Xd1 Y travel must be 450 mm");
            }
            if id == "makino_a51nx" {
                assert_eq!(m.kinematics.archetype, "hmc_4axis_b");
                assert_eq!(m.kinematics.b_limits_deg, Some([-360.0, 360.0]));
            }
        }

        let src = read_example("sensor_bracket_mill3.cnc");
        for id in new_ids {
            let res = compile_program_full(&src, Some(id), None, None, Some(true), Some("standard"));
            assert!(
                res.ok,
                "Wave 2 machine '{id}' failed compilation:\n{}",
                res.validation.format_human()
            );
            let sim = res.simulation.as_ref().expect("sim");
            assert_eq!(sim.collision_count, 0, "machine '{id}' had sim collisions: {:?}", sim.collisions);
            let gcv = res.gcode_verification.as_ref().expect("gcv");
            assert!(
                gcv.ok && gcv.sim_collisions_total == 0 && gcv.part_gouges_total == 0,
                "machine '{id}' failed verification: {:?}",
                gcv.issues
            );
            assert!(gcv.max_deviation_mm <= 0.005, "machine '{id}' deviation too high: {}", gcv.max_deviation_mm);

            let nc = match res.gcode.as_ref().expect("gcode") {
                CompiledGcode::Setups(m) => m.values().cloned().collect::<Vec<_>>().join("\n"),
                CompiledGcode::Single(s) => s.clone(),
            };
            match id {
                "brother_speedio_s700xd1" => {
                    assert!(nc.contains("M298 L0"), "Brother must emit M298 L0 header reset");
                    assert!(nc.contains("M298 L2"), "Brother must emit M298 L2 smoothing ON");
                    assert!(nc.contains("M299"), "Brother must emit M299 smoothing cancel");
                    assert!(nc.contains("M06 T01"), "Brother must emit M06 T.. tool change");
                    assert!(nc.contains("G99 G77"), "Brother must emit G99 G77 native rigid tap");
                    assert!(!nc.contains("M29 "), "Brother must NOT emit M29");
                    assert!(!nc.contains("G84"), "Brother must NOT emit G84");
                    for line in nc.lines().filter(|l| l.contains("G77")) {
                        assert!(line.contains("I1."), "Brother G77 must include I<pitch>: {line}");
                        assert!(line.contains("S800"), "Brother G77 must include S<rpm>: {line}");
                        assert!(!line.contains(" F"), "Brother G77 must NEVER emit F word: {line}");
                    }
                }
                "okuma_genos_m560v" => {
                    assert!(nc.contains("$SENSOR_BRACKET_VMC_S1.MIN%"), "Okuma must emit $...MIN% header");
                    assert!(nc.contains("G15 H1"), "Okuma must emit G15 H1 work offset");
                    assert!(nc.contains("G56 H01"), "Okuma must emit G56 H.. tool length offset");
                    assert!(nc.contains("G53"), "Okuma must emit G53 tool length cancel");
                    assert!(nc.contains("G30 P1"), "Okuma must emit G30 P1 safe home");
                    assert!(nc.contains("G131 "), "Okuma must emit G131 Super-NURBS ON");
                    assert!(nc.contains("G130"), "Okuma must emit G130 Super-NURBS OFF");
                    assert!(nc.contains("G71 Z"), "Okuma must emit G71 Z.. return plane");
                    assert!(nc.contains("G284 "), "Okuma must emit G284 synchronized tap");
                    assert!(nc.contains("M53"), "Okuma G284 must emit M53 return-to-G71");
                    assert!(nc.contains("\nM02\n"), "Okuma must emit M02 program end");
                    assert!(!nc.contains("G43 "), "Okuma must NOT emit Fanuc G43");
                    assert!(!nc.contains("G54"), "Okuma must NOT emit Fanuc G54 WCS");
                    assert!(!nc.contains("G84"), "Okuma must NOT emit Fanuc G84");
                    assert!(!nc.contains("M29 "), "Okuma must NOT emit Fanuc M29");
                }
                "makino_a51nx" => {
                    assert!(nc.contains("G05.1 Q1"), "Makino a51nx must emit SGI.5 G05.1 Q1");
                    assert!(nc.contains("G05.1 Q0"), "Makino a51nx must cancel G05.1 Q0");
                    assert!(nc.contains("M29 S"), "Makino a51nx must emit M29 rigid tap");
                }
                "ace_micromatic_mcv450_m80" => {
                    assert!(nc.contains("G52 X0. Y0. Z0."), "Ace MCV-450 M80 must emit G52 safety reset");
                    assert!(nc.contains(",R1"), "Ace MCV-450 M80 must emit ,R1 rigid tap");
                }
                _ => {
                    assert!(nc.contains("%_N_"), "{id} must emit %_N_..._MPF header");
                    assert!(nc.contains("G71"), "{id} must emit Siemens G71");
                    assert!(nc.contains("SUPA G00 Z0. D0"), "{id} must emit SUPA G00 Z0. D0");
                    assert!(nc.contains("CYCLE832("), "{id} must emit CYCLE832");
                    assert!(nc.contains("MCALL CYCLE84("), "{id} must emit MCALL CYCLE84");
                }
            }
        }

        // Verify Okuma M51/M50 TSC coolant emission
        let tsc_src = src.replacen("coolant:     flood", "coolant:     through_spindle", 1);
        let tsc_res = compile_program_full(&tsc_src, Some("okuma_genos_m560v"), None, None, Some(true), Some("standard"));
        assert!(tsc_res.ok, "Okuma TSC compile failed");
        let tsc_nc = match tsc_res.gcode.as_ref().expect("gcode") {
            CompiledGcode::Setups(m) => m["setup_1"].clone(),
            CompiledGcode::Single(s) => s.clone(),
        };
        assert!(tsc_nc.contains("M51 (THROUGH-SPINDLE COOLANT ON)"), "Okuma OSP-M must emit M51 for TSC ON");
        assert!(tsc_nc.contains("M50 (THROUGH-SPINDLE COOLANT OFF)"), "Okuma OSP-M must emit M50 for TSC OFF");
    }

    #[test]
    fn brother_speedio_defect_injection_rejects_f_word_m29_missing_pitch_and_m298_leak() {
        let src = read_example("sensor_bracket_mill3.cnc");
        let (opt_prog, plan, nc_map) = compile_mill3_fixture(&src, "brother_speedio_s700xd1");

        // 1. F word injected on G77 -> MUST REJECT (Brother syntax alarm!)
        let mut g77_with_f = nc_map.clone();
        g77_with_f.insert(
            "setup_1".into(),
            nc_map["setup_1"].replacen("I1. S800", "I1. F800. S800", 1),
        );
        let rep = verify_mill_gcode(
            &opt_prog,
            &plan,
            &CompiledGcode::Setups(g77_with_f),
            "brother_speedio_s700xd1",
            None,
            SimResolution::Standard,
        );
        assert!(!rep.ok);
        assert!(
            rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("F feed word")),
            "Expected Brother G77 F-word rejection, got: {:?}",
            rep.issues
        );

        // 2. M29 injected before G77 -> MUST REJECT
        let mut injected_m29 = nc_map.clone();
        injected_m29.insert(
            "setup_1".into(),
            nc_map["setup_1"].replacen("G99 G77", "M29 S800\nG99 G77", 1),
        );
        let rep = verify_mill_gcode(
            &opt_prog,
            &plan,
            &CompiledGcode::Setups(injected_m29),
            "brother_speedio_s700xd1",
            None,
            SimResolution::Standard,
        );
        assert!(!rep.ok);
        assert!(
            rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("M29")),
            "Expected Brother M29 rejection, got: {:?}",
            rep.issues
        );

        // 3. Missing I/J pitch word on G77 -> MUST REJECT
        let mut missing_pitch = nc_map.clone();
        missing_pitch.insert(
            "setup_1".into(),
            nc_map["setup_1"].replacen("I1. S800", "S800", 1),
        );
        let rep = verify_mill_gcode(
            &opt_prog,
            &plan,
            &CompiledGcode::Setups(missing_pitch),
            "brother_speedio_s700xd1",
            None,
            SimResolution::Standard,
        );
        assert!(!rep.ok);
        assert!(
            rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("pitch word")),
            "Expected Brother G77 missing pitch error, got: {:?}",
            rep.issues
        );

        // 4. Missing S > 0 (stopped spindle & no S on G77) -> MUST REJECT
        let mut missing_s = nc_map.clone();
        missing_s.insert(
            "setup_1".into(),
            nc_map["setup_1"].replacen("G99 G77", "M05\nG99 G77", 1).replacen("I1. S800", "I1.", 1),
        );
        let rep = verify_mill_gcode(
            &opt_prog,
            &plan,
            &CompiledGcode::Setups(missing_s),
            "brother_speedio_s700xd1",
            None,
            SimResolution::Standard,
        );
        assert!(!rep.ok);
        assert!(
            rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("S > 0")),
            "Expected Brother G77 missing S > 0 error, got: {:?}",
            rep.issues
        );

        // 5. M298 L2 left active into G77 / M06 / M30 (M299 removed) -> MUST REJECT
        let mut uncancelled_m298 = nc_map.clone();
        uncancelled_m298.insert(
            "setup_1".into(),
            nc_map["setup_1"].replace("M299 (CANCEL BROTHER HIGH-ACCURACY MODE)\n", ""),
        );
        let rep = verify_mill_gcode(
            &opt_prog,
            &plan,
            &CompiledGcode::Setups(uncancelled_m298),
            "brother_speedio_s700xd1",
            None,
            SimResolution::Standard,
        );
        assert!(!rep.ok);
        assert!(
            rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("M298")),
            "Expected uncancelled Brother M298 error, got: {:?}",
            rep.issues
        );

        // 6. Fanuc G84 leaked into Brother native profile -> MUST REJECT
        let mut leaked_g84 = nc_map.clone();
        leaked_g84.insert(
            "setup_1".into(),
            nc_map["setup_1"].replacen("G99 G77", "G99 G84", 1),
        );
        let rep = verify_mill_gcode(
            &opt_prog,
            &plan,
            &CompiledGcode::Setups(leaked_g84),
            "brother_speedio_s700xd1",
            None,
            SimResolution::Standard,
        );
        assert!(!rep.ok);
        assert!(
            rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("G84")),
            "Expected Brother G84 rejection, got: {:?}",
            rep.issues
        );
    }

    #[test]
    fn okuma_osp_3axis_defect_injection_rejects_fanuc_leaks_g131_and_missing_g71() {
        let src = read_example("sensor_bracket_mill3.cnc");
        let (opt_prog, plan, nc_map) = compile_mill3_fixture(&src, "okuma_genos_m560v");

        // 1. Fanuc G43 H01 leaked into Okuma OSP-M -> MUST REJECT
        let mut leaked_g43 = nc_map.clone();
        leaked_g43.insert(
            "setup_1".into(),
            nc_map["setup_1"].replacen("G56 H01", "G43 H01", 1),
        );
        let rep = verify_mill_gcode(
            &opt_prog,
            &plan,
            &CompiledGcode::Setups(leaked_g43),
            "okuma_genos_m560v",
            None,
            SimResolution::Standard,
        );
        assert!(!rep.ok);
        assert!(
            rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("G43")),
            "Expected Okuma G43 leak rejection, got: {:?}",
            rep.issues
        );

        // 2. Fanuc G54 WCS leaked into Okuma OSP-M -> MUST REJECT
        let mut leaked_g54 = nc_map.clone();
        leaked_g54.insert(
            "setup_1".into(),
            nc_map["setup_1"].replacen("G15 H1 (OKUMA WORK COORDINATE SYSTEM)", "G54", 1),
        );
        let rep = verify_mill_gcode(
            &opt_prog,
            &plan,
            &CompiledGcode::Setups(leaked_g54),
            "okuma_genos_m560v",
            None,
            SimResolution::Standard,
        );
        assert!(!rep.ok);
        assert!(
            rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("G54-G59")),
            "Expected Okuma G54 WCS leak rejection, got: {:?}",
            rep.issues
        );

        // 3. Fanuc G84 leaked into Okuma OSP-M -> MUST REJECT
        let mut leaked_g84 = nc_map.clone();
        leaked_g84.insert(
            "setup_1".into(),
            nc_map["setup_1"].replacen("G284 ", "G84 ", 1),
        );
        let rep = verify_mill_gcode(
            &opt_prog,
            &plan,
            &CompiledGcode::Setups(leaked_g84),
            "okuma_genos_m560v",
            None,
            SimResolution::Standard,
        );
        assert!(!rep.ok);
        assert!(
            rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("G84")),
            "Expected Okuma G84 rejection, got: {:?}",
            rep.issues
        );

        // 4. G284 without preceding G71 Z.. return plane -> MUST REJECT
        let mut missing_g71 = nc_map.clone();
        missing_g71.insert(
            "setup_1".into(),
            nc_map["setup_1"].replacen("G71 Z2.\nG284 ", "G284 ", 1),
        );
        let rep = verify_mill_gcode(
            &opt_prog,
            &plan,
            &CompiledGcode::Setups(missing_g71),
            "okuma_genos_m560v",
            None,
            SimResolution::Standard,
        );
        assert!(!rep.ok);
        assert!(
            rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("G71 Z")),
            "Expected Okuma missing G71 Z error, got: {:?}",
            rep.issues
        );

        // 5. G131 Super-NURBS left active into G284 / M06 / M02 (G130 removed) -> MUST REJECT
        let mut uncancelled_g131 = nc_map.clone();
        uncancelled_g131.insert(
            "setup_1".into(),
            nc_map["setup_1"].replace("G130 (CANCEL OKUMA SUPER-NURBS)\n", ""),
        );
        let rep = verify_mill_gcode(
            &opt_prog,
            &plan,
            &CompiledGcode::Setups(uncancelled_g131),
            "okuma_genos_m560v",
            None,
            SimResolution::Standard,
        );
        assert!(!rep.ok);
        assert!(
            rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("G131")),
            "Expected Okuma uncancelled G131 error, got: {:?}",
            rep.issues
        );

        // 6. Missing G56 H.. before cutting -> MUST REJECT
        let mut missing_g56 = nc_map.clone();
        missing_g56.insert(
            "setup_1".into(),
            nc_map["setup_1"].replacen("G56 H01\n", "", 1),
        );
        let rep = verify_mill_gcode(
            &opt_prog,
            &plan,
            &CompiledGcode::Setups(missing_g56),
            "okuma_genos_m560v",
            None,
            SimResolution::Standard,
        );
        assert!(!rep.ok);
        assert!(
            rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("G56 H")),
            "Expected Okuma missing G56 H error, got: {:?}",
            rep.issues
        );
    }

    #[test]
    fn brother_and_okuma_pass_across_all_eight_mill3_examples_in_manual_mode() {
        let mill_examples = [
            "sensor_bracket_mill3.cnc",
            "clamp_swap_plate_mill3.cnc",
            "drive_shaft_op2_flats.cnc",
            "bearing_plate_two_sided_mill3.cnc",
            "curved_arm_two_hole_g68_mill3.cnc",
            "curved_link_dowel_pins_mill3.cnc",
            "large_plate_strap_g68_mill3.cnc",
            "manifold_flush_wall_mill3.cnc",
        ];
        for file in mill_examples {
            let src = read_example(file);
            for ctrl in ["brother_speedio_s700xd1", "okuma_genos_m560v", "makino_a51nx"] {
                let res = compile_program_full(&src, Some(ctrl), None, None, Some(true), Some("standard"));
                assert!(
                    res.ok,
                    "{file} on {ctrl} failed:\n{}",
                    res.validation.format_human()
                );
                let gcv = res.gcode_verification.expect("gcv");
                assert!(
                    gcv.ok && gcv.sim_collisions_total == 0 && gcv.part_gouges_total == 0,
                    "{file} on {ctrl} failed gcode_verify: {:?}",
                    gcv.issues
                );
            }
        }
    }

    #[test]
    fn g68_bracketed_around_m06_in_probe_and_guided_modes_and_leak_rejected() {
        for file in ["curved_arm_two_hole_g68_mill3.cnc", "large_plate_strap_g68_mill3.cnc"] {
            let src = read_example(file);
            let (vrep, exp_opt) = crate::validate_source(&src);
            assert!(vrep.ok(), "{file} validation failed: {}", vrep.format_human());
            let exp = exp_opt.unwrap();
            let (opt_prog, _) = crate::optimizer::optimize_program(&exp, Some(true));

            for (pickup_label, pickup_mode) in [
                ("probe", crate::compiler_mill3::PickupMode::Probe),
                ("guided_macro", crate::compiler_mill3::PickupMode::GuidedMacro),
            ] {
                let plan = crate::compiler_mill3::compile_mill3_with_pickup_mode(
                    &opt_prog,
                    pickup_mode,
                );
                for ctrl in ["mitsubishi_m80", "fanuc_mill"] {
                    let (nc_map, _) =
                        crate::post_mill3::post_mill3(&plan, ctrl, None, 1001).unwrap();
                    let s2 = nc_map.get("setup_2").expect("setup_2");
                    assert!(
                        s2.contains("G68 X0. Y0. R#189 (RESTORE COORD ROTATION)"),
                        "{file} ({pickup_label}/{ctrl}) missing G68 restore after M06:\n{s2}"
                    );
                    let clean = verify_mill_gcode(
                        &opt_prog,
                        &plan,
                        &CompiledGcode::Setups(nc_map.clone()),
                        ctrl,
                        None,
                        SimResolution::Standard,
                    );
                    assert!(
                        clean.ok,
                        "{file} ({pickup_label}/{ctrl}) failed verify_mill_gcode: {:?}",
                        clean.issues
                    );

                    // Removing first G69 (before M06) must trigger M06-with-active-G68 error
                    let mut leaked = nc_map.clone();
                    leaked.insert(
                        "setup_2".into(),
                        s2.replacen("G69 (CANCEL COORD ROTATION)\n", "", 1),
                    );
                    let rep = verify_mill_gcode(
                        &opt_prog,
                        &plan,
                        &CompiledGcode::Setups(leaked),
                        ctrl,
                        None,
                        SimResolution::Standard,
                    );
                    assert!(!rep.ok, "{file} ({pickup_label}/{ctrl}) should reject leaked G68 across M06");
                    assert!(
                        rep.issues
                            .iter()
                            .any(|i| i.code == "CNC-GC02" && i.message.contains("M06") && i.message.contains("G68")),
                        "{file} ({pickup_label}/{ctrl}) expected M06+G68 error, got: {:?}",
                        rep.issues
                    );
                }
            }
        }
    }

    #[test]
    fn defect_haas_air_blast_m83_left_active_at_tool_change_and_m30_rejected() {
        let src = r#"
clearnc v1

program "Haas_Air_Blast_Defect" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6"
  author:   test
}

stock {
  form: block
  size: (80mm, 60mm, 20mm)
}

tools {
  tool em_10 { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 20mm, reach: 32mm, center_cutting: true }
  tool em_6  { type: flat_end_mill, dia: 6mm,  flutes: 3, flute_len: 16mm, reach: 30mm, center_cutting: true }
}

contour pkt1 {
  rect center: (0mm, 0mm), size: (34mm, 22mm), corner_rad: 4mm
}

contour pkt2 {
  circle center: (0mm, 0mm), dia: 14mm
}

setup "Op 1 - Air Blast" (axis: +Z) {
  workholding {
    type:      vise
    grip_z:    5mm
    jaw_top_z: -15mm
  }
  datum {
    x_zero: stock_center
    y_zero: stock_center
    z_zero: finished_top_face
  }
  safety {
    retract_z:     25mm
    clearance_z:   2mm
    cut_direction: climb
  }
  step "Pocket 1 air" {
    pocket {
      tool:      em_10
      boundary:  pkt1
      z_top:     0mm
      z_bottom:  -3mm
      step_down: 3mm
      speed:     9000 rpm
      feed:      1200 mm/min
      coolant:   air
    }
  }
  step "Pocket 2 air" {
    pocket {
      tool:      em_6
      boundary:  pkt2
      z_top:     -3mm
      z_bottom:  -6mm
      step_down: 3mm
      speed:     10000 rpm
      feed:      1000 mm/min
      coolant:   air
    }
  }
}
"#;
        let (vrep, exp_opt) = crate::validate_source(src);
        assert!(vrep.ok(), "validation failed: {}", vrep.format_human());
        let exp = exp_opt.unwrap();
        let (opt_prog, _) = crate::optimizer::optimize_program(&exp, Some(true));
        let plan = crate::compiler_mill3::compile_mill3(&opt_prog);
        let (nc_map, _) = crate::post_mill3::post_mill3(&plan, "haas_vf2", None, 1001).unwrap();
        let s1 = nc_map.get("setup_1").expect("setup_1");
        assert!(s1.contains("M83 (AIR BLAST ON)") && s1.contains("M84 (AIR BLAST OFF)"));

        let clean = verify_mill_gcode(
            &opt_prog,
            &plan,
            &CompiledGcode::Setups(nc_map.clone()),
            "haas_vf2",
            None,
            SimResolution::Standard,
        );
        assert!(clean.ok, "clean Haas air blast program failed: {:?}", clean.issues);

        // Defect 1: strip first M84 before T02 M06 tool change
        let mut leaked_tc = nc_map.clone();
        leaked_tc.insert("setup_1".into(), s1.replacen("M84 (AIR BLAST OFF)\n", "", 1));
        let rep_tc = verify_mill_gcode(
            &opt_prog,
            &plan,
            &CompiledGcode::Setups(leaked_tc),
            "haas_vf2",
            None,
            SimResolution::Standard,
        );
        assert!(!rep_tc.ok, "M83 left active across M06 must be rejected");
        assert!(
            rep_tc.issues.iter().any(|i| i.code == "CNC-GC02" && i.rule == "gcode_haas_air_active"),
            "expected gcode_haas_air_active on M06, got: {:?}",
            rep_tc.issues
        );

        // Defect 2: strip ALL M84 so M83 is still active at M30
        let mut leaked_m30 = nc_map.clone();
        leaked_m30.insert("setup_1".into(), s1.replace("M84 (AIR BLAST OFF)\n", ""));
        let rep_m30 = verify_mill_gcode(
            &opt_prog,
            &plan,
            &CompiledGcode::Setups(leaked_m30),
            "haas_vf2",
            None,
            SimResolution::Standard,
        );
        assert!(!rep_m30.ok, "M83 left active at M30 must be rejected");
        assert!(
            rep_m30
                .issues
                .iter()
                .any(|i| i.code == "CNC-GC02" && i.rule == "gcode_haas_air_active" && i.message.contains("M30")),
            "expected gcode_haas_air_active on M30, got: {:?}",
            rep_m30.issues
        );
    }
}

