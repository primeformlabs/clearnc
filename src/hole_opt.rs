//! Shortest-Path Hole Ordering & Smart Clamp/Boss-Aware Low-Plane Hopping (`G99` vs `G98`).
//!
//! Pure, deterministic optimization helpers isolated from the main 3-axis compiler:
//! 1. Nearest-Neighbor + 2-Opt open-path (Hamiltonian path) hole ordering for multi-hole
//!    operations (`>= 3` holes) across `spot_drill`, `drill`, `countersink`, `ream`, `bore`,
//!    `tap`, and `thread_mill`, honoring `tool_order: strict`, `step (order: strict)`, and
//!    op-level `order: strict`.
//! 2. Exact 2D swept-segment obstacle clearance checking (inflated by `tool_radius + margin`)
//!    against active workholding clamps (`clamp`, `polygon_clamp`), vise jaws (`jaw_top_z`),
//!    uncut stock top, and raised pocket islands / bosses above `r_plane`, while enforcing
//!    `r_plane >= clearance_z` to strictly satisfy the Lean 4 `RAPID_LATERAL_BELOW_CLEARANCE`
//!    safety invariant.

use std::collections::{HashMap, HashSet};

use crate::expander::{EvalVal, ExpandedOp, ExpandedProgram, ExpandedSetup, ExpandedStep};
use crate::geom2d::{
    contour_to_polygon, parse_eval_vertices, point_in_polygon, polygon_bounds, tessellate_loop,
    DEFAULT_ARC_SEGS,
};
use crate::motion::Move;
use crate::units::Dimension;

/// Radial XY safety buffer (mm) added to `tool_radius` when checking whether a low-plane
/// hole-to-hole rapid clears clamps, vise jaws, or raised bosses/islands.
pub const HOLE_HOP_XY_MARGIN_MM: f64 = 2.0;

/// Vertical Z safety buffer (mm) required between `r_plane` and the top of any obstacle
/// or uncut stock surface before permitting a low-plane (`G99`) hop.
pub const HOLE_HOP_Z_MARGIN_MM: f64 = 0.5;

/// Extra radial XY safety buffer (mm) added on top of `clamp_clearance` for low-plane (`G99`)
/// canned-cycle rapids passing alongside active workholding clamps (Issue #45 Bug #2: prevents
/// skimming clamp noses with < 1 mm margin during long cross-plate rapid traverses).
pub const HOLE_HOP_CLAMP_SKIM_BUFFER_MM: f64 = 1.5;

/// A 2.5D obstacle (strap/toe/polygon clamp or raised boss/island) in setup XY coordinates.
#[derive(Debug, Clone)]
pub struct HoleObstacle {
    pub name: String,
    pub x_min: f64,
    pub x_max: f64,
    pub y_min: f64,
    pub y_max: f64,
    pub z_top: f64,
    /// True when this obstacle originated from `workholding.keep_out` clamps.
    pub is_clamp: bool,
    /// Optional exact 2D polygon boundary (for `polygon_clamp` or island/boss contours).
    pub polygon: Option<Vec<(f64, f64)>>,
}

/// Setup-scoped obstacle & stock-top tracker for smart low-plane (`G99`) vs high-retract (`G98`)
/// hole linking.
#[derive(Debug, Clone, Default)]
pub struct HoleClearanceContext {
    pub obstacles: Vec<HoleObstacle>,
    pub active_clamps: HashSet<String>,
    pub jaw_top_z: Option<f64>,
    pub stock_top_z: f64,
    /// Active `rough_visual` safety margin (mm) inflated onto clamp obstacles.
    pub visual_margin_mm: f64,
    /// Declared `workholding.clamp_clearance` (mm), floored at `HOLE_HOP_XY_MARGIN_MM`.
    pub clamp_clearance_mm: f64,
    /// True when the setup uses automatic multi-stage workholding (`workholding.stages`).
    pub is_multistage: bool,
    /// Completed split `face_mill` stage plans encountered before the target op:
    /// `(to_z, completed_stage_index, plan)` so Stage 1A holes in already-faced zones can use `G99`.
    pub partial_face_mills: Vec<(f64, usize, crate::workholding_stages::FaceMillStagePlan)>,
}

/// Canned-cycle return plane mode chosen for a hole.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HoleReturnMode {
    /// Return to low `r_plane` (`G99`) for unobstructed low-plane hopping.
    LowPlaneG99,
    /// Return to full `retract_z` (`G98` initial plane) to clear obstacles or finish an op.
    HighRetractG98,
}

impl HoleReturnMode {
    pub fn as_gcode(self) -> &'static str {
        match self {
            Self::LowPlaneG99 => "G99",
            Self::HighRetractG98 => "G98",
        }
    }
}

/// Per-hole link plan produced by [`plan_hole_hops`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HoleHopPlan {
    /// `G99` (return to R-plane) or `G98` (return to initial `retract_z` plane).
    pub return_mode: HoleReturnMode,
    /// When true, emit an explicit `rapid(z = retract_z)` right after this hole (closing any
    /// active `G99` cycle via `G80` and lifting cleanly above obstacles before moving to the
    /// next hole's XY).
    pub emit_retract_after: bool,
    /// True when the hop from this hole to the next hole is blocked by an obstacle (clamp,
    /// vise jaw, raised island/boss, uncut stock, or `r_plane < clearance_z`).
    pub next_hop_obstructed: bool,
}

fn q_len(val: Option<&EvalVal>) -> Option<f64> {
    let q = val?.as_qty()?;
    if matches!(q.dimension, Dimension::Length | Dimension::Diameter) {
        Some(q.value)
    } else {
        None
    }
}

impl HoleClearanceContext {
    /// Build initial setup obstacle context from `workholding` (clamps, vise jaws),
    /// pocket `islands`, raised `profile_outside` / external `thread_mill` bosses, and
    /// initial stock top height.
    pub fn from_setup(prog: &ExpandedProgram, setup: &ExpandedSetup) -> Self {
        let mut obstacles = Vec::new();
        let mut active_clamps = HashSet::new();

        // Determine initial stock top Z before any facing pass in this setup (including raised multi-stage stock).
        let mut initial_stock_top_z = q_len(setup.workholding.get("_ms_max_initial_stock_z"))
            .unwrap_or(0.0)
            .max(0.0);
        for st in &setup.steps {
            for op in &st.ops {
                if op.kind == "face_mill" {
                    if let Some(fz) = q_len(op.fields.get("from_z")) {
                        if fz > initial_stock_top_z {
                            initial_stock_top_z = fz;
                        }
                    }
                    if let Some(EvalVal::List(items)) = op.fields.get("stage_z") {
                        for it in items {
                            if let EvalVal::Call { kwargs, .. } = it {
                                if !kwargs.get("skip").and_then(EvalVal::as_bool).unwrap_or(false) {
                                    if let Some(fz) = q_len(kwargs.get("from_z")) {
                                        if fz > initial_stock_top_z {
                                            initial_stock_top_z = fz;
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }

        // 1. Workholding clamps (`keep_out: [clamp(...), polygon_clamp(...)]`)
        if let Some(EvalVal::List(items)) = setup.workholding.get("keep_out") {
            for it in items {
                if let EvalVal::Call { name, kwargs, .. } = it {
                    if name != "clamp" && name != "polygon_clamp" {
                        continue;
                    }
                    let cname = kwargs
                        .get("name")
                        .and_then(EvalVal::as_str)
                        .unwrap_or("clamp")
                        .to_string();
                    let z_top = q_len(kwargs.get("z_top")).unwrap_or(16.0);
                    if let Some(poly_val) = kwargs.get("polygon").or_else(|| kwargs.get("points")) {
                        let verts = parse_eval_vertices(Some(poly_val), kwargs.get("bulges"));
                        let pts = tessellate_loop(&verts, DEFAULT_ARC_SEGS);
                        if let Some((x0, x1, y0, y1)) = polygon_bounds(&pts) {
                            active_clamps.insert(cname.clone());
                            obstacles.push(HoleObstacle {
                                name: cname,
                                x_min: x0,
                                x_max: x1,
                                y_min: y0,
                                y_max: y1,
                                z_top,
                                is_clamp: true,
                                polygon: Some(pts),
                            });
                            continue;
                        }
                    }
                    let center = match kwargs.get("center") {
                        Some(EvalVal::Tuple(t)) if t.len() >= 2 => {
                            match (q_len(t.first()), q_len(t.get(1))) {
                                (Some(cx), Some(cy)) => Some((cx, cy)),
                                _ => None,
                            }
                        }
                        _ => None,
                    };
                    let size = match kwargs.get("size") {
                        Some(EvalVal::Tuple(t)) if t.len() >= 2 => {
                            match (q_len(t.first()), q_len(t.get(1))) {
                                (Some(sx), Some(sy)) => Some((sx.abs(), sy.abs())),
                                _ => None,
                            }
                        }
                        _ => None,
                    };
                    if let (Some((cx, cy)), Some((sx, sy))) = (center, size) {
                        active_clamps.insert(cname.clone());
                        obstacles.push(HoleObstacle {
                            name: cname,
                            x_min: cx - sx * 0.5,
                            x_max: cx + sx * 0.5,
                            y_min: cy - sy * 0.5,
                            y_max: cy + sy * 0.5,
                            z_top,
                            is_clamp: true,
                            polygon: None,
                        });
                    }
                }
            }
        }

        let jaw_top_z = q_len(setup.workholding.get("jaw_top_z"));

        // 2. Raised pocket islands and raised bosses in this setup
        let mut seen_contours: HashSet<(String, i64)> = HashSet::new();
        for st in &setup.steps {
            for op in &st.ops {
                if matches!(op.kind.as_str(), "pocket" | "rest_pocket") {
                    let pz_top = q_len(op.fields.get("z_top")).unwrap_or(0.0);
                    if let Some(EvalVal::List(isl_list)) = op.fields.get("islands") {
                        for iv in isl_list {
                            if let Some(iname) = iv.as_str() {
                                let key = (iname.to_string(), (pz_top * 1000.0).round() as i64);
                                if seen_contours.insert(key) {
                                    if let Some(cont) = prog.contours.get(iname) {
                                        if let Some(pts) = contour_to_polygon(cont) {
                                            if let Some((x0, x1, y0, y1)) = polygon_bounds(&pts) {
                                                obstacles.push(HoleObstacle {
                                                    name: format!("island:{iname}"),
                                                    x_min: x0,
                                                    x_max: x1,
                                                    y_min: y0,
                                                    y_max: y1,
                                                    z_top: pz_top,
                                                    is_clamp: false,
                                                    polygon: Some(pts),
                                                });
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    }
                } else if op.kind == "profile_outside" {
                    let bz_top = q_len(op.fields.get("z_top")).unwrap_or(0.0);
                    if bz_top > 0.01 {
                        if let Some(cname) = op
                            .fields
                            .get("contour")
                            .or_else(|| op.fields.get("path"))
                            .and_then(EvalVal::as_str)
                        {
                            let key = (cname.to_string(), (bz_top * 1000.0).round() as i64);
                            if seen_contours.insert(key) {
                                if let Some(cont) = prog.contours.get(cname) {
                                    if let Some(pts) = contour_to_polygon(cont) {
                                        if let Some((x0, x1, y0, y1)) = polygon_bounds(&pts) {
                                            obstacles.push(HoleObstacle {
                                                name: format!("boss:{cname}"),
                                                x_min: x0,
                                                x_max: x1,
                                                y_min: y0,
                                                y_max: y1,
                                                z_top: bz_top,
                                                is_clamp: false,
                                                polygon: Some(pts),
                                            });
                                        }
                                    }
                                }
                            }
                        }
                    }
                } else if op.kind == "thread_mill" {
                    let is_outside = op
                        .fields
                        .get("side")
                        .and_then(EvalVal::as_str)
                        .is_some_and(|s| {
                            matches!(s.trim().to_ascii_lowercase().as_str(), "outside" | "od" | "external")
                        });
                    if is_outside {
                        let bz_top = q_len(op.fields.get("z_top")).unwrap_or(0.0);
                        let boss_r = op
                            .fields
                            .get("spec")
                            .and_then(EvalVal::as_str)
                            .and_then(crate::thread_mill::parse_thread_mill_spec)
                            .map(|s| s.major_dia_mm * 0.5)
                            .unwrap_or(10.0);
                        for (bx, by) in crate::validator::resolve_op_points(op, prog) {
                            obstacles.push(HoleObstacle {
                                name: format!("thread_boss({bx:.1},{by:.1})"),
                                x_min: bx - boss_r,
                                x_max: bx + boss_r,
                                y_min: by - boss_r,
                                y_max: by + boss_r,
                                z_top: bz_top,
                                is_clamp: false,
                                polygon: None,
                            });
                        }
                    }
                }
            }
        }

        let visual_margin_mm = crate::datum_frame::rough_visual_margin_mm(setup).max(0.0);
        let clamp_clearance_mm = q_len(setup.workholding.get("clamp_clearance"))
            .unwrap_or(HOLE_HOP_XY_MARGIN_MM)
            .max(HOLE_HOP_XY_MARGIN_MM);
        let is_multistage =
            crate::workholding_stages::extract_stage_config_for_setup(setup).is_some();

        Self {
            obstacles,
            active_clamps,
            jaw_top_z,
            stock_top_z: initial_stock_top_z,
            visual_margin_mm,
            clamp_clearance_mm,
            is_multistage,
            partial_face_mills: Vec::new(),
        }
    }

    /// Build the obstacle & stock-top context at `(step_index, op_idx_in_step)` inside `setup`,
    /// replaying any preceding `face_mill`, `clamp_swap`, and `reclamp` operations so that
    /// faced stock height and released clamps are accurately reflected.
    pub fn for_setup_at(
        prog: &ExpandedProgram,
        setup: &ExpandedSetup,
        target_step_index: usize,
        target_op_idx: usize,
    ) -> Self {
        let mut ctx = Self::from_setup(prog, setup);
        let ms_cfg = crate::workholding_stages::extract_stage_config_for_setup(setup);
        let (eff_sx, eff_sy) = if ms_cfg.is_some() {
            crate::workholding_stages::effective_setup_stock_xy(prog, setup)
        } else {
            (0.0, 0.0)
        };
        let cut_dir = setup
            .safety
            .get("cut_direction")
            .and_then(EvalVal::as_str)
            .unwrap_or("climb");
        for st in &setup.steps {
            for (idx, op) in st.ops.iter().enumerate() {
                if st.index == target_step_index && idx >= target_op_idx {
                    return ctx;
                }
                if op.kind == "face_mill" {
                    let to_z = q_len(op.fields.get("to_z")).unwrap_or(0.0);
                    let is_final_stage = op
                        .fields
                        .get("_ms_emit_cad")
                        .and_then(EvalVal::as_bool)
                        .unwrap_or(true);
                    if is_final_stage {
                        ctx.on_face_mill(to_z);
                    } else if let (Some(s_idx), Some(ref cfg)) = (
                        op.fields
                            .get("_ms_stage_index")
                            .and_then(EvalVal::as_qty)
                            .map(|q| q.value.round() as usize),
                        &ms_cfg,
                    ) {
                        let tname = op.fields.get("tool").and_then(EvalVal::as_str).unwrap_or("");
                        if let Some(tool) = prog.tools.get(tname) {
                            let plan_to_z =
                                q_len(op.fields.get("_ms_plan_to_z")).unwrap_or(to_z);
                            let bounds = crate::workholding_stages::face_mill_boundary_bounds(
                                prog, op, cut_dir,
                            );
                            let layout =
                                crate::workholding_stages::compute_face_mill_pass_layout_in_bounds(
                                    op, tool, eff_sx, eff_sy, cut_dir, bounds,
                                );
                            let plan =
                                crate::workholding_stages::plan_face_mill_stages_in_bounds(
                                    cfg,
                                    eff_sx,
                                    eff_sy,
                                    tool,
                                    plan_to_z,
                                    &layout.pass_ys,
                                    layout.ae_each,
                                    layout.x_left,
                                    layout.x_right,
                                    layout.is_one_way,
                                    cut_dir,
                                    bounds,
                                );
                            ctx.partial_face_mills.push((to_z, s_idx, plan));
                        }
                    }
                } else if op.kind == "clamp_swap" {
                    let rel = match op.fields.get("release_clamps") {
                        Some(EvalVal::List(items)) => Some(
                            items
                                .iter()
                                .filter_map(|v| v.as_str().map(str::to_string))
                                .collect::<Vec<_>>(),
                        ),
                        _ => None,
                    };
                    ctx.on_clamp_swap(rel.as_deref());
                    if let Some(EvalVal::List(inst_items)) = op.fields.get("install_clamps") {
                        for it in inst_items {
                            if let EvalVal::Call { name, kwargs, .. } = it {
                                if name != "clamp" && name != "polygon_clamp" {
                                    continue;
                                }
                                let cname = kwargs
                                    .get("name")
                                    .and_then(EvalVal::as_str)
                                    .unwrap_or("clamp")
                                    .to_string();
                                let z_top = q_len(kwargs.get("z_top")).unwrap_or(16.0);
                                if let Some(poly_val) = kwargs.get("polygon").or_else(|| kwargs.get("points")) {
                                    let verts = parse_eval_vertices(Some(poly_val), kwargs.get("bulges"));
                                    let pts = tessellate_loop(&verts, DEFAULT_ARC_SEGS);
                                    if let Some((x0, x1, y0, y1)) = polygon_bounds(&pts) {
                                        ctx.active_clamps.insert(cname.clone());
                                        ctx.obstacles.push(HoleObstacle {
                                            name: cname,
                                            x_min: x0,
                                            x_max: x1,
                                            y_min: y0,
                                            y_max: y1,
                                            z_top,
                                            is_clamp: true,
                                            polygon: Some(pts),
                                        });
                                        continue;
                                    }
                                }
                                let center = match kwargs.get("center") {
                                    Some(EvalVal::Tuple(t)) if t.len() >= 2 => {
                                        match (q_len(t.first()), q_len(t.get(1))) {
                                            (Some(cx), Some(cy)) => Some((cx, cy)),
                                            _ => None,
                                        }
                                    }
                                    _ => None,
                                };
                                let size = match kwargs.get("size") {
                                    Some(EvalVal::Tuple(t)) if t.len() >= 2 => {
                                        match (q_len(t.first()), q_len(t.get(1))) {
                                            (Some(sx), Some(sy)) => Some((sx.abs(), sy.abs())),
                                            _ => None,
                                        }
                                    }
                                    _ => None,
                                };
                                if let (Some((cx, cy)), Some((sx, sy))) = (center, size) {
                                    ctx.active_clamps.insert(cname.clone());
                                    ctx.obstacles.push(HoleObstacle {
                                        name: cname,
                                        x_min: cx - sx * 0.5,
                                        x_max: cx + sx * 0.5,
                                        y_min: cy - sy * 0.5,
                                        y_max: cy + sy * 0.5,
                                        z_top,
                                        is_clamp: true,
                                        polygon: None,
                                    });
                                }
                            }
                        }
                    }
                } else if op.kind == "reclamp" {
                    if let Some(EvalVal::List(items)) = op
                        .fields
                        .get("release")
                        .or_else(|| op.fields.get("release_clamps"))
                    {
                        let rel: Vec<String> = items
                            .iter()
                            .filter_map(|v| v.as_str().map(str::to_string))
                            .collect();
                        if !rel.is_empty() {
                            ctx.on_clamp_swap(Some(&rel));
                        }
                    }
                }
            }
            if st.index == target_step_index {
                break;
            }
        }
        ctx
    }

    /// Update current stock top Z after a `face_mill` operation finishes.
    pub fn on_face_mill(&mut self, to_z: f64) {
        if to_z < self.stock_top_z {
            self.stock_top_z = to_z;
        }
    }

    /// Update active clamps when a `clamp_swap` or `reclamp` operation executes.
    pub fn on_clamp_swap(&mut self, release_clamps: Option<&[String]>) {
        match release_clamps {
            Some(names) => {
                for n in names {
                    self.active_clamps.remove(n);
                }
            }
            None => {
                self.active_clamps.clear();
            }
        }
    }

    /// Compute the effective remaining stock top Z along segment `p1 -> p2`, lowering from
    /// global `stock_top_z` whenever a completed split `face_mill` stage already faced the
    /// entire hop corridor (with radius `r_check`) down to a lower `to_z`.
    fn effective_stock_top_z_along_segment(
        &self,
        p1: (f64, f64),
        p2: (f64, f64),
        r_check: f64,
    ) -> f64 {
        let mut z_top = self.stock_top_z;
        if self.partial_face_mills.is_empty() {
            return z_top;
        }
        let seg_len = (p2.0 - p1.0).hypot(p2.1 - p1.1);
        let steps = ((seg_len / 2.0).ceil() as usize).clamp(1, 200);
        for (fm_to_z, completed_stage, plan) in &self.partial_face_mills {
            if *fm_to_z >= z_top - 1e-6 {
                continue;
            }
            let mut all_faced = true;
            for i in 0..=steps {
                let t = (i as f64) / (steps as f64);
                let x = p1.0 + (p2.0 - p1.0) * t;
                let y = p1.1 + (p2.1 - p1.1) * t;
                if !plan.is_point_faced_by_stage(x, y, r_check, *completed_stage) {
                    all_faced = false;
                    break;
                }
            }
            if all_faced {
                z_top = z_top.min(*fm_to_z);
            }
        }
        z_top
    }

    /// Check whether a horizontal low-plane rapid from `p1` to `p2` at height `r_plane` is
    /// 100% unobstructed and Lean 4 compliant, accounting for full tool/shank/holder envelope
    /// at `Z = r_plane`, active `rough_visual` margin, and Stage 1A faced-zone readiness.
    ///
    /// When `check_all_declared_clamps` is `true` (single-stage `G00`-linked cycles where
    /// `certify.rs` checks all declared setup `keep_out` boxes on `G00` moves), even clamps
    /// released by a prior manual `clamp_swap` are conservatively respected. In multi-stage
    /// setups (`is_multistage == true`), `certify.rs` tracks per-stage clamps, so only active
    /// stage clamps and permanent fixtures apply.
    #[allow(clippy::too_many_arguments)]
    pub fn is_hop_unobstructed(
        &self,
        p1: (f64, f64),
        p2: (f64, f64),
        r_plane: f64,
        retract_z: f64,
        clearance_z: f64,
        tool_radius: f64,
        tool: Option<&HashMap<String, EvalVal>>,
        check_all_declared_clamps: bool,
    ) -> bool {
        // 1. Lean 4 `RAPID_LATERAL_BELOW_CLEARANCE` invariant: lateral rapid height must be >= clearance_z.
        if r_plane < clearance_z - 1e-6 {
            return false;
        }
        // 2. If r_plane is already at or above retract_z, low-plane hopping saves nothing.
        if r_plane >= retract_z - 0.1 {
            return false;
        }
        // 3. Never traverse laterally below or skimming uncut stock top (honoring faced zones in Stage 1A).
        let eff_stock_top_z = self.effective_stock_top_z_along_segment(
            p1,
            p2,
            tool_radius.max(0.0) + HOLE_HOP_XY_MARGIN_MM,
        );
        if r_plane < eff_stock_top_z + HOLE_HOP_Z_MARGIN_MM - 1e-6 {
            return false;
        }
        // 4. Vise jaws rising above r_plane block low-plane hopping.
        if let Some(jtz) = self.jaw_top_z {
            if jtz >= r_plane - HOLE_HOP_Z_MARGIN_MM {
                return false;
            }
        }

        for obs in &self.obstacles {
            if obs.is_clamp && !check_all_declared_clamps && !self.active_clamps.contains(&obs.name)
            {
                continue;
            }
            if obs.z_top < r_plane - HOLE_HOP_Z_MARGIN_MM {
                continue;
            }
            let base_margin = if obs.is_clamp {
                self.clamp_clearance_mm.max(HOLE_HOP_XY_MARGIN_MM)
                    + self.visual_margin_mm
                    + HOLE_HOP_CLAMP_SKIM_BUFFER_MM
            } else {
                HOLE_HOP_XY_MARGIN_MM
            };
            let fallback_r = tool_radius.max(0.0) + base_margin;
            let r_eff = if let Some(t) = tool {
                crate::workholding_stages::effective_radial_margin(
                    t,
                    r_plane,
                    obs.z_top,
                    base_margin,
                )
                .unwrap_or(fallback_r)
                .max(fallback_r)
            } else {
                fallback_r
            };
            if segment_hits_obstacle(p1, p2, r_eff, obs) {
                return false;
            }
        }
        true
    }

    /// Compute the tightest net radial clearance (in mm above `clamp_clearance`) between
    /// horizontal traverse `p1 -> p2` at height `r_plane` and any active clamp rising above
    /// `r_plane`. Used by `validator.rs` to warn when a drill traverse passes within `< 1.0mm`
    /// over `clamp_clearance` (Issue #45 Bug #2).
    pub fn tightest_active_clamp_margin_mm(
        &self,
        p1: (f64, f64),
        p2: (f64, f64),
        r_plane: f64,
        tool_radius: f64,
        tool: Option<&HashMap<String, EvalVal>>,
    ) -> Option<(String, f64)> {
        let mut worst: Option<(String, f64)> = None;
        for obs in &self.obstacles {
            if !obs.is_clamp || !self.active_clamps.contains(&obs.name) {
                continue;
            }
            if obs.z_top < r_plane - HOLE_HOP_Z_MARGIN_MM {
                continue;
            }
            let env_r = tool
                .and_then(|t| {
                    crate::workholding_stages::effective_radial_margin(t, r_plane, obs.z_top, 0.0)
                })
                .unwrap_or(tool_radius.max(0.0))
                .max(tool_radius.max(0.0));
            let seg_dist = segment_distance_to_obstacle(p1, p2, obs);
            let net_over_cc = seg_dist - env_r - self.clamp_clearance_mm - self.visual_margin_mm;
            if worst.as_ref().is_none_or(|(_, w)| net_over_cc < *w) {
                worst = Some((obs.name.clone(), net_over_cc));
            }
        }
        worst
    }
}

fn segment_distance_to_obstacle(p1: (f64, f64), p2: (f64, f64), obs: &HoleObstacle) -> f64 {
    let seg_len = (p2.0 - p1.0).hypot(p2.1 - p1.1);
    let steps = ((seg_len / 2.0).ceil() as usize).clamp(4, 240);
    let mut min_d = f64::INFINITY;
    for i in 0..=steps {
        let t = (i as f64) / (steps as f64);
        let x = p1.0 + (p2.0 - p1.0) * t;
        let y = p1.1 + (p2.1 - p1.1) * t;
        let dx = if x < obs.x_min {
            obs.x_min - x
        } else if x > obs.x_max {
            x - obs.x_max
        } else {
            0.0
        };
        let dy = if y < obs.y_min {
            obs.y_min - y
        } else if y > obs.y_max {
            y - obs.y_max
        } else {
            0.0
        };
        let d = dx.hypot(dy);
        if d < min_d {
            min_d = d;
        }
    }
    min_d
}

/// Returns `true` if the user explicitly opted out of hole reordering at the program, setup,
/// step, or operation level (`tool_order: strict` or `order: strict`).
pub fn is_hole_order_strict(
    prog: &ExpandedProgram,
    setup: &ExpandedSetup,
    step: &ExpandedStep,
    op: &ExpandedOp,
) -> bool {
    if prog.tool_order.as_deref() == Some("strict") {
        return true;
    }
    if setup
        .safety
        .get("tool_order")
        .and_then(EvalVal::as_str)
        == Some("strict")
    {
        return true;
    }
    if step.order.as_deref() == Some("strict") {
        return true;
    }
    if op
        .fields
        .get("order")
        .and_then(EvalVal::as_str)
        .is_some_and(|s| s.eq_ignore_ascii_case("strict"))
    {
        return true;
    }
    false
}

/// Inspect the emitted move list backward until the most recent tool change or pause barrier
/// to recover the current active tool's last XY position (or `None` for a fresh tool).
pub fn last_tool_xy_since_change(moves: &[Move]) -> Option<(f64, f64)> {
    let mut lx: Option<f64> = None;
    let mut ly: Option<f64> = None;
    for mv in moves.iter().rev() {
        if matches!(
            mv.kind.as_str(),
            "tool_change" | "pause" | "probe" | "inprocess_probe" | "inprocess_probe_end"
        ) {
            break;
        }
        if lx.is_none() {
            lx = mv.x;
        }
        if ly.is_none() {
            ly = mv.y;
        }
        if let (Some(x), Some(y)) = (lx, ly) {
            return Some((x, y));
        }
    }
    None
}

#[inline]
fn dist_sq(a: (f64, f64), b: (f64, f64)) -> f64 {
    let dx = a.0 - b.0;
    let dy = a.1 - b.1;
    dx * dx + dy * dy
}

#[inline]
fn dist(a: (f64, f64), b: (f64, f64)) -> f64 {
    dist_sq(a, b).sqrt()
}

/// Compute total open-path XY rapid travel distance across `pts`, optionally including the
/// entry leg from `prior_xy` to `pts[0]`.
pub fn total_xy_travel(pts: &[(f64, f64)], prior_xy: Option<(f64, f64)>) -> f64 {
    if pts.is_empty() {
        return 0.0;
    }
    let mut total = 0.0;
    if let Some(p0) = prior_xy {
        total += dist(p0, pts[0]);
    }
    for w in pts.windows(2) {
        total += dist(w[0], w[1]);
    }
    total
}

fn order_cost(pts: &[(f64, f64)], order: &[usize], prior_xy: Option<(f64, f64)>) -> f64 {
    if order.is_empty() {
        return 0.0;
    }
    let mut total = 0.0;
    if let Some(p0) = prior_xy {
        total += dist(p0, pts[order[0]]);
    }
    for w in order.windows(2) {
        total += dist(pts[w[0]], pts[w[1]]);
    }
    total
}

/// Optimize visit order for multi-hole operations (`>= 3` holes) using Nearest-Neighbor
/// seeded from the hole closest to `prior_xy` (or index 0 when `prior_xy` is `None`),
/// refined with deterministic open-path 2-Opt swaps.
///
/// Preserves the exact original order when `strict` is true, when `pts.len() < 3`, or when
/// the input order is already optimal (within `1e-4` mm).
pub fn optimize_hole_order(
    pts: &[(f64, f64)],
    prior_xy: Option<(f64, f64)>,
    strict: bool,
) -> Vec<(f64, f64)> {
    let n = pts.len();
    if strict || n < 3 {
        return pts.to_vec();
    }

    // 1. Choose start hole: closest to prior_xy if known, else first hole (index 0).
    let start_idx = if let Some(p0) = prior_xy {
        let mut best_i = 0usize;
        let mut best_d2 = dist_sq(p0, pts[0]);
        for (i, &p) in pts.iter().enumerate().skip(1) {
            let d2 = dist_sq(p0, p);
            if d2 + 1e-9 < best_d2 {
                best_d2 = d2;
                best_i = i;
            }
        }
        best_i
    } else {
        0
    };

    // 2. Greedy Nearest-Neighbor tour (deterministic tie-break on lower original index).
    let mut visited = vec![false; n];
    let mut order = Vec::with_capacity(n);
    order.push(start_idx);
    visited[start_idx] = true;

    for _ in 1..n {
        let cur = pts[*order.last().unwrap()];
        let mut best_j = usize::MAX;
        let mut best_d2 = f64::INFINITY;
        for (j, &p) in pts.iter().enumerate() {
            if visited[j] {
                continue;
            }
            let d2 = dist_sq(cur, p);
            if d2 + 1e-9 < best_d2 {
                best_d2 = d2;
                best_j = j;
            }
        }
        if best_j == usize::MAX {
            break;
        }
        visited[best_j] = true;
        order.push(best_j);
    }

    // 3. Deterministic open-path 2-Opt refinement (bounded for safety on massive arrays).
    if n <= 2000 {
        const MAX_PASSES: usize = 200;
        const EPS: f64 = 1e-6;
        for _ in 0..MAX_PASSES {
            let mut improved = false;
            for i in 0..n - 1 {
                for j in (i + 1)..n {
                    // Reversing [0..=n-1] without a fixed prior_xy only flips the path with equal length.
                    if i == 0 && j == n - 1 && prior_xy.is_none() {
                        continue;
                    }
                    let old_left = if i == 0 {
                        prior_xy.map_or(0.0, |p0| dist(p0, pts[order[0]]))
                    } else {
                        dist(pts[order[i - 1]], pts[order[i]])
                    };
                    let old_right = if j + 1 < n {
                        dist(pts[order[j]], pts[order[j + 1]])
                    } else {
                        0.0
                    };
                    let new_left = if i == 0 {
                        prior_xy.map_or(0.0, |p0| dist(p0, pts[order[j]]))
                    } else {
                        dist(pts[order[i - 1]], pts[order[j]])
                    };
                    let new_right = if j + 1 < n {
                        dist(pts[order[i]], pts[order[j + 1]])
                    } else {
                        0.0
                    };

                    if new_left + new_right + EPS < old_left + old_right {
                        order[i..=j].reverse();
                        improved = true;
                    }
                }
            }
            if !improved {
                break;
            }
        }
    }

    // 4. Only reorder if strictly shorter than the original user order.
    let orig_order: Vec<usize> = (0..n).collect();
    let orig_cost = order_cost(pts, &orig_order, prior_xy);
    let opt_cost = order_cost(pts, &order, prior_xy);
    if opt_cost + 1e-4 < orig_cost {
        order.into_iter().map(|i| pts[i]).collect()
    } else {
        pts.to_vec()
    }
}

/// Plan per-hole `G99` (low R-plane hop) vs `G98` (high `retract_z` plane) linking across a
/// sequence of hole coordinates, guaranteeing:
/// - Unobstructed consecutive hops with `r_plane >= clearance_z` stay low at `r_plane` (`G99`).
/// - Any hop obstructed by a clamp, vise jaw, raised island/boss, uncut stock, or
///   `r_plane < clearance_z` lifts cleanly to `retract_z` (`G98` or `G80` + `G00 Z<retract_z>`).
/// - Single-hole ops and the end of every op retract safely to `retract_z`.
#[allow(clippy::too_many_arguments)]
pub fn plan_hole_hops(
    pts: &[(f64, f64)],
    is_tap: bool,
    ctx: &HoleClearanceContext,
    r_plane: f64,
    retract_z: f64,
    clearance_z: f64,
    tool_radius: f64,
    tool: Option<&HashMap<String, EvalVal>>,
) -> Vec<HoleHopPlan> {
    let n = pts.len();
    if n == 0 {
        return Vec::new();
    }

    // In multi-stage setups (`workholding.stages`), released earlier-stage clamps are physically
    // removed before the next stage begins (and certify.rs tracks stage_keep_outs), so `cycle_tap`
    // must only respect currently active clamps & permanent fixtures.
    let check_all_declared = is_tap && !ctx.is_multistage;

    let hop_clear: Vec<bool> = (0..n.saturating_sub(1))
        .map(|i| {
            ctx.is_hop_unobstructed(
                pts[i],
                pts[i + 1],
                r_plane,
                retract_z,
                clearance_z,
                tool_radius,
                tool,
                check_all_declared,
            )
        })
        .collect();

    let mut plan = Vec::with_capacity(n);

    if is_tap {
        for i in 0..n {
            let has_next = i + 1 < n;
            let clear_next = has_next && hop_clear[i];
            if has_next && clear_next {
                plan.push(HoleHopPlan {
                    return_mode: HoleReturnMode::LowPlaneG99,
                    emit_retract_after: false,
                    next_hop_obstructed: false,
                });
            } else if has_next {
                plan.push(HoleHopPlan {
                    return_mode: HoleReturnMode::HighRetractG98,
                    emit_retract_after: true,
                    next_hop_obstructed: true,
                });
            } else {
                plan.push(HoleHopPlan {
                    return_mode: HoleReturnMode::HighRetractG98,
                    emit_retract_after: false,
                    next_hop_obstructed: false,
                });
            }
        }
        return plan;
    }

    // Modal ISO drilling / peck cycles (G81 / G82 / G83):
    // Track whether the spindle is currently inside a G99 run (at Z = r_plane) or at initial retract_z.
    let mut in_g99_run = false;
    for i in 0..n {
        let has_next = i + 1 < n;
        let clear_next = has_next && hop_clear[i];

        if !in_g99_run {
            if clear_next {
                plan.push(HoleHopPlan {
                    return_mode: HoleReturnMode::LowPlaneG99,
                    emit_retract_after: false,
                    next_hop_obstructed: false,
                });
                in_g99_run = true;
            } else {
                plan.push(HoleHopPlan {
                    return_mode: HoleReturnMode::HighRetractG98,
                    emit_retract_after: false,
                    next_hop_obstructed: has_next && !clear_next,
                });
            }
        } else if clear_next {
            plan.push(HoleHopPlan {
                return_mode: HoleReturnMode::LowPlaneG99,
                emit_retract_after: false,
                next_hop_obstructed: false,
            });
        } else {
            // End of G99 run (either next hop is obstructed or this is the final hole).
            plan.push(HoleHopPlan {
                return_mode: HoleReturnMode::LowPlaneG99,
                emit_retract_after: has_next,
                next_hop_obstructed: has_next,
            });
            in_g99_run = false;
        }
    }

    plan
}

/// Check whether two consecutive hole operations in the same step have identical cycle
/// parameters and can be coalesced for unified shortest-path ordering & modal hopping
/// (e.g. from `apply grid`, `apply bolt_circle`, or `apply mirror_x, mirror_y`).
pub fn can_coalesce_hole_ops(a: &ExpandedOp, b: &ExpandedOp) -> bool {
    if a.kind != b.kind || a.span.line != b.span.line {
        return false;
    }
    if !matches!(
        a.kind.as_str(),
        "spot_drill" | "drill" | "countersink" | "ream" | "bore" | "circle_mill" | "tap" | "thread_mill"
    ) {
        return false;
    }
    // Never coalesce ops that publish datum tags (preserve exact per-op datum tracking).
    for op in [a, b] {
        if op.fields.contains_key("datum_tag") || op.fields.contains_key("datum_tags") {
            return false;
        }
    }
    // Compare all non-point fields for exact equivalence.
    let same_str = |k: &str| {
        a.fields.get(k).and_then(EvalVal::as_str) == b.fields.get(k).and_then(EvalVal::as_str)
    };
    let same_bool = |k: &str| {
        a.fields.get(k).and_then(EvalVal::as_bool) == b.fields.get(k).and_then(EvalVal::as_bool)
    };
    let same_qty = |k: &str| match (
        a.fields.get(k).and_then(EvalVal::as_qty),
        b.fields.get(k).and_then(EvalVal::as_qty),
    ) {
        (None, None) => true,
        (Some(qa), Some(qb)) => qa.dimension == qb.dimension && (qa.value - qb.value).abs() < 1e-6,
        _ => false,
    };

    let common_keys_str = ["tool", "coolant", "depth_ref", "order", "peck_mode", "spec", "side", "hand", "direction", "comp_mode"];
    let common_keys_qty = [
        "z_top", "z_face", "z_bottom", "depth", "peck", "dwell", "speed", "feed", "passes",
        "dia", "csk_dia", "hole_dia", "tip_offset", "max_step", "angle",
        "pilot_dia", "step_down", "step_over", "leave_wall", "finish_feed", "finish_step_down", "finish_speed",
    ];
    let common_keys_bool = ["through", "spring_pass", "finish_pass"];

    common_keys_str.iter().all(|k| same_str(k))
        && common_keys_qty.iter().all(|k| same_qty(k))
        && common_keys_bool.iter().all(|k| same_bool(k))
}

/* ==================== 2D Swept-Segment vs Obstacle Geometry ==================== */

fn segment_hits_aabb(
    p1: (f64, f64),
    p2: (f64, f64),
    x_min: f64,
    x_max: f64,
    y_min: f64,
    y_max: f64,
) -> bool {
    let mut t_min = 0.0_f64;
    let mut t_max = 1.0_f64;

    let check_axis = |p0: f64, d: f64, b_min: f64, b_max: f64, t_lo: &mut f64, t_hi: &mut f64| -> bool {
        if d.abs() < 1e-12 {
            p0 >= b_min && p0 <= b_max
        } else {
            let inv = 1.0 / d;
            let mut t1 = (b_min - p0) * inv;
            let mut t2 = (b_max - p0) * inv;
            if t1 > t2 {
                std::mem::swap(&mut t1, &mut t2);
            }
            *t_lo = t_lo.max(t1);
            *t_hi = t_hi.min(t2);
            *t_lo <= *t_hi
        }
    };

    check_axis(p1.0, p2.0 - p1.0, x_min, x_max, &mut t_min, &mut t_max)
        && check_axis(p1.1, p2.1 - p1.1, y_min, y_max, &mut t_min, &mut t_max)
}

fn point_to_segment_dist_sq(p: (f64, f64), a: (f64, f64), b: (f64, f64)) -> f64 {
    let dx = b.0 - a.0;
    let dy = b.1 - a.1;
    let len_sq = dx * dx + dy * dy;
    if len_sq < 1e-18 {
        return dist_sq(p, a);
    }
    let t = (((p.0 - a.0) * dx + (p.1 - a.1) * dy) / len_sq).clamp(0.0, 1.0);
    let proj = (a.0 + t * dx, a.1 + t * dy);
    dist_sq(p, proj)
}

fn orient2d(a: (f64, f64), b: (f64, f64), c: (f64, f64)) -> f64 {
    (b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0)
}

fn on_segment(a: (f64, f64), b: (f64, f64), p: (f64, f64)) -> bool {
    p.0 >= a.0.min(b.0) - 1e-9
        && p.0 <= a.0.max(b.0) + 1e-9
        && p.1 >= a.1.min(b.1) - 1e-9
        && p.1 <= a.1.max(b.1) + 1e-9
}

fn segments_intersect(a1: (f64, f64), a2: (f64, f64), b1: (f64, f64), b2: (f64, f64)) -> bool {
    let o1 = orient2d(a1, a2, b1);
    let o2 = orient2d(a1, a2, b2);
    let o3 = orient2d(b1, b2, a1);
    let o4 = orient2d(b1, b2, a2);

    if (o1 > 1e-9 && o2 < -1e-9 || o1 < -1e-9 && o2 > 1e-9)
        && (o3 > 1e-9 && o4 < -1e-9 || o3 < -1e-9 && o4 > 1e-9)
    {
        return true;
    }
    if o1.abs() <= 1e-9 && on_segment(a1, a2, b1) {
        return true;
    }
    if o2.abs() <= 1e-9 && on_segment(a1, a2, b2) {
        return true;
    }
    if o3.abs() <= 1e-9 && on_segment(b1, b2, a1) {
        return true;
    }
    if o4.abs() <= 1e-9 && on_segment(b1, b2, a2) {
        return true;
    }
    false
}

fn segment_to_segment_dist_sq(
    a1: (f64, f64),
    a2: (f64, f64),
    b1: (f64, f64),
    b2: (f64, f64),
) -> f64 {
    if segments_intersect(a1, a2, b1, b2) {
        return 0.0;
    }
    point_to_segment_dist_sq(a1, b1, b2)
        .min(point_to_segment_dist_sq(a2, b1, b2))
        .min(point_to_segment_dist_sq(b1, a1, a2))
        .min(point_to_segment_dist_sq(b2, a1, a2))
}

fn segment_hits_obstacle(p1: (f64, f64), p2: (f64, f64), r_eff: f64, obs: &HoleObstacle) -> bool {
    // Fast inflated-AABB check (exact & slightly conservative at corners for rectangular clamps).
    if !segment_hits_aabb(
        p1,
        p2,
        obs.x_min - r_eff,
        obs.x_max + r_eff,
        obs.y_min - r_eff,
        obs.y_max + r_eff,
    ) {
        return false;
    }
    let Some(ref poly) = obs.polygon else {
        return true;
    };
    if poly.len() < 3 {
        return true;
    }
    if point_in_polygon(p1.0, p1.1, poly) || point_in_polygon(p2.0, p2.1, poly) {
        return true;
    }
    let r2 = r_eff * r_eff;
    for i in 0..poly.len() {
        let a = poly[i];
        let b = poly[(i + 1) % poly.len()];
        if segment_to_segment_dist_sq(p1, p2, a, b) <= r2 {
            return true;
        }
    }
    false
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nn_plus_2opt_dramatically_shortens_scrambled_grid() {
        // Scrambled 12-hole (4x3) grid with long cross-plate jumps
        let scrambled = vec![
            (-60.0, -30.0),
            (60.0, 30.0),
            (-20.0, -30.0),
            (20.0, 30.0),
            (60.0, -30.0),
            (-60.0, 30.0),
            (20.0, -30.0),
            (-20.0, 30.0),
            (-60.0, 0.0),
            (60.0, 0.0),
            (-20.0, 0.0),
            (20.0, 0.0),
        ];
        let before = total_xy_travel(&scrambled, None);
        let opt = optimize_hole_order(&scrambled, None, false);
        let after = total_xy_travel(&opt, None);

        assert_eq!(opt.len(), scrambled.len());
        // Optimal 4x3 grid (spacing 40x30): 3*30 + 3*40 = 210? Wait: 11 edges minimum = 8*30 + 3*40 = 360 or 9*40 + 2*30 = 420.
        assert!(
            after < before * 0.50,
            "Expected >= 50% rapid distance reduction: before={before:.1}mm, after={after:.1}mm"
        );
    }

    #[test]
    fn strict_mode_preserves_exact_order() {
        let pts = vec![(0.0, 0.0), (100.0, 100.0), (5.0, 0.0), (95.0, 100.0)];
        let out = optimize_hole_order(&pts, None, true);
        assert_eq!(out, pts);
    }

    #[test]
    fn clamp_between_holes_forces_high_retract_while_clear_hops_stay_g99() {
        let mut ctx = HoleClearanceContext::default();
        ctx.active_clamps.insert("mid_strap".into());
        ctx.obstacles.push(HoleObstacle {
            name: "mid_strap".into(),
            x_min: -12.0,
            x_max: 12.0,
            y_min: -30.0,
            y_max: 30.0,
            z_top: 18.0,
            is_clamp: true,
            polygon: None,
        });

        let pts = vec![(-60.0, 0.0), (-30.0, 0.0), (30.0, 0.0), (60.0, 0.0)];
        let plan = plan_hole_hops(&pts, false, &ctx, 2.0, 30.0, 2.0, 4.0, None);
        assert_eq!(plan.len(), 4);
        // H0 -> H1: unobstructed -> G99
        assert_eq!(plan[0].return_mode, HoleReturnMode::LowPlaneG99);
        assert!(!plan[0].emit_retract_after);
        // H1 -> H2: crosses mid_strap -> end G99 run and emit explicit high retract!
        assert_eq!(plan[1].return_mode, HoleReturnMode::LowPlaneG99);
        assert!(plan[1].emit_retract_after);
        assert!(plan[1].next_hop_obstructed);
        // H2 -> H3: unobstructed -> G99
        assert_eq!(plan[2].return_mode, HoleReturnMode::LowPlaneG99);
        assert!(!plan[2].emit_retract_after);
        // H3: final hole -> trailing op retract handles lift to retract_z
        assert_eq!(plan[3].return_mode, HoleReturnMode::LowPlaneG99);
        assert!(!plan[3].emit_retract_after);
    }

    #[test]
    fn deep_pocket_r_plane_below_clearance_forces_g98() {
        let ctx = HoleClearanceContext::default();
        let pts = vec![(-20.0, 0.0), (20.0, 0.0), (20.0, 20.0)];
        // r_plane = -8.0 < clearance_z = 2.0 -> MUST force G98!
        let plan = plan_hole_hops(&pts, false, &ctx, -8.0, 30.0, 2.0, 4.0, None);
        assert!(plan.iter().all(|h| h.return_mode == HoleReturnMode::HighRetractG98));
    }
}
